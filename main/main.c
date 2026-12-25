#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_console.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#include "sd_protocol_defs.h"
#include "soc/sdmmc_struct.h"
#include "ff.h"
#include "diskio_impl.h"
#include "diskio_sdmmc.h"

#define SECTOR_SIZE 512U
#define TEST_SECTORS 16384U
#define MAX_CHUNK_SECTORS 16U

#define SD_POWER_GPIO 4
#define SD_BUS_WIDTH 4
#define SD_MAX_FREQ_KHZ_DEFAULT 1000
#define SD_CMD_TIMEOUT_MS 1000U
#define SD_WRITE_TIMEOUT_MS 5000U

/* Runtime SDMMC max frequency in kHz; change with 'freq <khz>' without reflashing. */
static int g_max_freq_khz = SD_MAX_FREQ_KHZ_DEFAULT;

/* Runtime GPIO drive capability (0=weak .. 3=strongest, ESP-IDF default on P4 is 3).
 * Change with 'drv [0|1|2|3]' without reflashing. */
static int g_drive_cap = GPIO_DRIVE_CAP_3;
static volatile bool g_d3_fix_active = false;

/* Default false because cclk_always_on=true broke post-init commands on SD01G;
 * toggle at runtime with 'cclk on|off' for comparison testing. */
static bool g_cclk_always_on = false;

/* Default manual CMD12 (clears hardware send_auto_stop on CMD25 via linker wrap).
 * Toggle at runtime with 'stop manual|auto'. */
static bool g_manual_cmd12 = true;
static volatile bool g_wrap_clear_auto_stop = false;
static volatile uint32_t g_auto_stop_cleared = 0;

extern esp_err_t __real_sd_host_slot_start_command(void *slot, sdmmc_hw_cmd_t cmd, uint32_t arg);

esp_err_t __wrap_sd_host_slot_start_command(void *slot, sdmmc_hw_cmd_t cmd, uint32_t arg)
{
    /* sd_host_slot_set_bus_width() re-configures D3 (GPIO42) to drv=3/no-pullup on
     * every transaction, so re-apply D3 pull-up and configured drive cap here. */
    if (g_d3_fix_active && !cmd.update_clk_reg) {
        gpio_pullup_en(GPIO_NUM_42);
        if (g_drive_cap != GPIO_DRIVE_CAP_3) {
            gpio_set_drive_capability(GPIO_NUM_42, (gpio_drive_cap_t)g_drive_cap);
        }
    }
    if (g_wrap_clear_auto_stop && cmd.cmd_index == MMC_WRITE_BLOCK_MULTIPLE && cmd.send_auto_stop) {
        cmd.send_auto_stop = 0;
        ++g_auto_stop_cleared;
    }
    return __real_sd_host_slot_start_command(slot, cmd, arg);
}

static FATFS fs;
static FIL file;
static sdmmc_card_t card;

static const uint32_t s_au_size_kb[16] = {
    0, 16, 32, 64, 128, 256, 512, 1024,
    2048, 4096, 8192, 12288, 16384, 24576, 32768, 65536
};

static uint32_t get_bits_le(const uint32_t *words, unsigned start, unsigned len)
{
    unsigned word_idx = start / 32U;
    unsigned shift = start % 32U;
    uint32_t mask = (len >= 32U) ? 0xFFFFFFFFU : ((1U << len) - 1U);
    uint32_t val = words[word_idx] >> shift;
    if (shift + len > 32U) {
        val |= words[word_idx + 1U] << (32U - shift);
    }
    return val & mask;
}

static void flip_be_words(const uint32_t *src_be, uint32_t *dst_le, size_t n_words)
{
    for (size_t i = 0; i < n_words; ++i) {
        dst_le[n_words - 1U - i] = __builtin_bswap32(src_be[i]);
    }
}

static bool sd_bus_init_freq(sdmmc_host_t *host, bool cclk_always_on, int max_freq_khz, bool *host_ready)
{
    *host_ready = false;
    gpio_config_t power = { .pin_bit_mask = 1ULL << SD_POWER_GPIO, .mode = GPIO_MODE_OUTPUT };
    esp_err_t e = gpio_config(&power);
    if (e != ESP_OK || (e = gpio_set_level(SD_POWER_GPIO, 0)) != ESP_OK) {
        printf("power error 0x%x\n", (unsigned)e);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    *host = (sdmmc_host_t)SDMMC_HOST_DEFAULT();
    host->slot = SDMMC_HOST_SLOT_0;
    host->max_freq_khz = max_freq_khz;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = SD_BUS_WIDTH;
    slot.clk = 43;
    slot.cmd = 44;
    slot.d0 = 39;
    slot.d1 = 40;
    slot.d2 = 41;
    slot.d3 = 42;
    slot.cd = 45;
    slot.flags = SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    e = host->init();
    if (e != ESP_OK) goto esp_fail;
    *host_ready = true;
    e = sdmmc_host_init_slot(host->slot, &slot);
    if (e == ESP_OK) e = sdmmc_card_init(host, &card);
    if (e != ESP_OK) goto esp_fail;

    /* Re-enable internal pull-up on D3 (GPIO42) cleared during non-UHS-I init,
     * and apply configured drive capability to CLK/CMD/D0..D3. */
    static const gpio_num_t sd_pins[] = {
        GPIO_NUM_43, GPIO_NUM_44, GPIO_NUM_39, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42
    };
    esp_err_t pe = gpio_pullup_en(GPIO_NUM_42);
    if (pe != ESP_OK) {
        printf("D3 pullup_en failed: 0x%x (%s)\n", (unsigned)pe, esp_err_to_name(pe));
    }
    for (size_t i = 0; i < sizeof(sd_pins) / sizeof(sd_pins[0]); ++i) {
        esp_err_t de = gpio_set_drive_capability(sd_pins[i], (gpio_drive_cap_t)g_drive_cap);
        if (de != ESP_OK) {
            printf("set_drive_cap GPIO%d=%d failed: 0x%x (%s)\n",
                   (int)sd_pins[i], g_drive_cap, (unsigned)de, esp_err_to_name(de));
        }
    }
    g_d3_fix_active = true;
    gpio_drive_cap_t rb_clk = GPIO_DRIVE_CAP_DEFAULT, rb_d3 = GPIO_DRIVE_CAP_DEFAULT;
    gpio_get_drive_capability(GPIO_NUM_43, &rb_clk);
    gpio_get_drive_capability(GPIO_NUM_42, &rb_d3);
    printf("GPIO cfg: D3_pullup=on (err=0x%x), drv=%d (readback CLK=%d D3=%d)\n",
           (unsigned)pe, g_drive_cap, (int)rb_clk, (int)rb_d3);

    /* Apply after sdmmc_card_init() because ACMD41 toggles cclk_always_on back to false. */
    if (cclk_always_on) {
        e = sdmmc_host_set_cclk_always_on(host->slot, true);
        if (e != ESP_OK) {
            printf("set_cclk_always_on(true) failed: 0x%x (%s)\n", (unsigned)e, esp_err_to_name(e));
            return false;
        }
        printf("Experiment A: cclk_always_on=true (enabled on slot %d)\n", host->slot);
    } else {
        puts("cclk_always_on=false (default low-power clock gating)");
    }
    return true;

esp_fail:
    printf("SD initialization error 0x%x (%s)\n", (unsigned)e, esp_err_to_name(e));
    return false;
}

static bool sd_bus_init(sdmmc_host_t *host, bool cclk_always_on, bool *host_ready)
{
    return sd_bus_init_freq(host, cclk_always_on, g_max_freq_khz, host_ready);
}

static bool sd_bus_deinit(const sdmmc_host_t *host, bool host_ready)
{
    g_d3_fix_active = false;
    bool ok = true;
    if (host_ready) {
        esp_err_t e = (host->flags & SDMMC_HOST_FLAG_DEINIT_ARG)
                          ? host->deinit_p(host->slot)
                          : host->deinit();
        if (e != ESP_OK) {
            printf("host deinit error 0x%x\n", (unsigned)e);
            ok = false;
        }
    }
    esp_err_t e = gpio_set_level(SD_POWER_GPIO, 1);
    if (e != ESP_OK) {
        printf("power off error 0x%x\n", (unsigned)e);
        ok = false;
    }
    return ok;
}

static esp_err_t sd_send_acmd(const sdmmc_card_t *c, sdmmc_command_t *cmd)
{
    sdmmc_command_t app_cmd = {
        .opcode = MMC_APP_CMD,
        .arg = MMC_ARG_RCA((uint32_t)c->rca),
        .flags = SCF_CMD_AC | SCF_RSP_R1,
        .timeout_ms = SD_CMD_TIMEOUT_MS,
    };
    esp_err_t err = sdmmc_host_do_transaction(c->host.slot, &app_cmd);
    if (err != ESP_OK) return err;
    if (app_cmd.error != ESP_OK) return app_cmd.error;
    if (!(app_cmd.response[0] & MMC_R1_APP_CMD)) return ESP_ERR_NOT_SUPPORTED;
    if (cmd->timeout_ms == 0) cmd->timeout_ms = SD_CMD_TIMEOUT_MS;
    err = sdmmc_host_do_transaction(c->host.slot, cmd);
    if (err != ESP_OK) return err;
    return cmd->error;
}

static esp_err_t sd_read_raw_register(const sdmmc_card_t *c, bool is_acmd,
                                      uint32_t opcode, uint32_t arg,
                                      size_t nbytes, uint32_t *out_le)
{
    void *dma_buf = heap_caps_malloc(nbytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!dma_buf) return ESP_ERR_NO_MEM;
    size_t alloc_size = heap_caps_get_allocated_size(dma_buf);
    memset(dma_buf, 0, alloc_size);

    sdmmc_command_t cmd = {
        .opcode = opcode,
        .arg = arg,
        .data = dma_buf,
        .datalen = nbytes,
        .buflen = alloc_size,
        .blklen = nbytes,
        .flags = SCF_CMD_ADTC | SCF_CMD_READ | SCF_RSP_R1,
        .timeout_ms = SD_CMD_TIMEOUT_MS,
    };
    esp_err_t err;
    if (is_acmd) {
        err = sd_send_acmd(c, &cmd);
    } else {
        err = sdmmc_host_do_transaction(c->host.slot, &cmd);
        if (err == ESP_OK) err = cmd.error;
    }
    if (err == ESP_OK) {
        flip_be_words((const uint32_t *)dma_buf, out_le, nbytes / sizeof(uint32_t));
    }
    heap_caps_free(dma_buf);
    return err;
}

static const char *sd_spec_version_str(uint32_t spec, uint32_t spec3, uint32_t spec4, uint32_t specx)
{
    if (spec == 0) return "1.0x";
    if (spec == 1) return "1.10";
    if (spec == 2) {
        if (!spec3) return "2.00";
        if (specx == 0) return spec4 ? "4.xx" : "3.0x";
        if (specx == 1) return "5.xx";
        if (specx == 2) return "6.xx";
        if (specx == 3) return "7.xx";
        if (specx == 4) return "8.xx";
        if (specx == 5) return "9.xx";
        return "2.00+ (unknown specx)";
    }
    return "unknown";
}

static const char *sd_speed_class_str(uint32_t v)
{
    switch (v) {
    case 0: return "Class 0 (none / <2 MB/s)";
    case 1: return "Class 2 (2 MB/s)";
    case 2: return "Class 4 (4 MB/s)";
    case 3: return "Class 6 (6 MB/s)";
    case 4: return "Class 10 (10 MB/s)";
    default: return "Reserved/Unknown";
    }
}

static const char *sd_uhs_grade_str(uint32_t v)
{
    switch (v) {
    case 0: return "U0 (less than 10 MB/s)";
    case 1: return "U1 (10 MB/s)";
    case 3: return "U3 (30 MB/s)";
    default: return "Reserved/Unknown";
    }
}

static const char *sd_access_mode_name(uint32_t mode)
{
    switch (mode) {
    case 0: return "DS / SDR12 (25 MHz, 12.5 MB/s @ 4-bit)";
    case 1: return "HS / SDR25 (50 MHz, 25 MB/s @ 4-bit)";
    case 2: return "SDR50 (100 MHz, 50 MB/s @ 4-bit)";
    case 3: return "SDR104 (208 MHz, 104 MB/s @ 4-bit)";
    case 4: return "DDR50 (50 MHz DDR, 50 MB/s @ 4-bit)";
    default: return "Other/Reserved";
    }
}

static void print_sd_card_details(const sdmmc_card_t *c, const sdmmc_host_t *host, bool cclk_always_on)
{
    puts("==================== SD CARD INFO ====================");
    sdmmc_card_print_info(stdout, c);

    puts("\n--- [Host & Bus] ---");
    int cur_width = 1 << c->log_bus_width;
    if (!c->is_mmc && !c->is_sdio) {
        cur_width = (c->ssr.cur_bus_width == 2) ? 4 : 1;
    }
    double real_mhz = c->real_freq_khz / 1000.0;
    double bw_mbs = (double)c->real_freq_khz * cur_width * (c->is_ddr ? 2 : 1) / (8.0 * 1000.0);
    printf("Slot                 : %d\n", host->slot);
    printf("Host max freq        : %d kHz (%.2f MHz)\n", host->max_freq_khz, host->max_freq_khz / 1000.0);
    printf("Card negotiated max  : %" PRIu32 " kHz (%.2f MHz)\n", c->max_freq_khz, c->max_freq_khz / 1000.0);
    printf("Real working clock   : %d kHz (%.3f MHz)\n", c->real_freq_khz, real_mhz);
    printf("Configured width     : %d-bit (active=%d-bit, DDR=%s, UHS-I=%s)\n",
           SD_BUS_WIDTH, cur_width, c->is_ddr ? "yes" : "no", c->is_uhs1 ? "yes" : "no");
    printf("Theoretical bus BW   : %.2f MB/s (at current clock & width)\n", bw_mbs);
    printf("cclk_always_on       : %s\n", cclk_always_on ? "true" : "false");

    puts("\n--- [Type & OCR] ---");
    const char *card_type = "Unknown";
    if (c->is_sdio) {
        card_type = "SDIO";
    } else if (c->is_mmc) {
        card_type = "MMC/eMMC";
    } else if ((c->ocr & SD_OCR_SDHC_CAP) == 0) {
        card_type = "SDSC (<=2 GiB, byte-addressed)";
    } else if ((uint64_t)c->csd.capacity * (uint64_t)c->csd.sector_size > 32ULL * 1024ULL * 1024ULL * 1024ULL) {
        card_type = "SDXC (>32 GiB, block-addressed)";
    } else {
        card_type = "SDHC (2..32 GiB, block-addressed)";
    }
    printf("Card type            : %s\n", card_type);
    printf("RCA                  : 0x%04x\n", (unsigned)c->rca);
    printf("OCR                  : 0x%08" PRIx32 " (HCS=%u XPC=%u S18A=%u",
           c->ocr,
           (unsigned)!!(c->ocr & SD_OCR_SDHC_CAP),
           (unsigned)!!(c->ocr & SD_OCR_XPC),
           (unsigned)!!(c->ocr & SD_OCR_S18_RA));
    if (c->ocr & SD_OCR_VOL_MASK) {
        unsigned lo = 27, hi = 36;
        for (unsigned b = 15; b <= 23; ++b) {
            if (c->ocr & (1U << b)) { lo = 12 + b; break; }
        }
        for (unsigned b = 23; b >= 15; --b) {
            if (c->ocr & (1U << b)) { hi = 13 + b; break; }
        }
        printf(", Vdd=%u.%u-%u.%uV", lo / 10, lo % 10, hi / 10, hi % 10);
    }
    puts(")");

    puts("\n--- [CID] ---");
    char oid_a = (char)((c->cid.oem_id >> 8) & 0xff);
    char oid_b = (char)(c->cid.oem_id & 0xff);
    if (oid_a < 32 || oid_a > 126) oid_a = '.';
    if (oid_b < 32 || oid_b > 126) oid_b = '.';
    int mdt_year = 2000 + ((c->cid.date >> 4) & 0xff);
    int mdt_month = c->cid.date & 0x0f;
    printf("Product name (PNM)   : %s\n", c->cid.name);
    printf("Manufacturer ID (MID): 0x%02x\n", c->cid.mfg_id);
    printf("OEM ID (OID)         : 0x%04x ('%c%c')\n", c->cid.oem_id, oid_a, oid_b);
    printf("Product rev (PRV)    : %d.%d (raw 0x%02x)\n",
           (c->cid.revision >> 4) & 0x0f, c->cid.revision & 0x0f, c->cid.revision);
    printf("Serial number (PSN)  : 0x%08x (%u)\n", (unsigned)c->cid.serial, (unsigned)c->cid.serial);
    printf("Mfg date (MDT)       : %04d-%02d (raw 0x%03x)\n", mdt_year, mdt_month, c->cid.date);

    puts("\n--- [Capacity & CSD] ---");
    uint64_t total_sectors = (uint64_t)c->csd.capacity;
    uint64_t sector_size = (uint64_t)c->csd.sector_size;
    uint64_t total_bytes = total_sectors * sector_size;
    int csd_ver_human = c->is_mmc ? c->csd.csd_ver : (c->csd.csd_ver + 1);
    int read_bl_bytes = (c->csd.read_block_len >= 0 && c->csd.read_block_len < 31)
                            ? (1 << c->csd.read_block_len) : 0;
    printf("CSD version          : v%d (raw=%d)\n", csd_ver_human, c->csd.csd_ver);
    printf("Total sectors        : %" PRIu64 "\n", total_sectors);
    printf("Sector size          : %" PRIu64 " bytes\n", sector_size);
    printf("Read block length    : %d bytes (2^%d)\n", read_bl_bytes, c->csd.read_block_len);
    printf("Capacity             : %" PRIu64 " bytes (%.2f MiB, %.3f GiB, %.3f GB)\n",
           total_bytes,
           (double)total_bytes / (1024.0 * 1024.0),
           (double)total_bytes / (1024.0 * 1024.0 * 1024.0),
           (double)total_bytes / 1000000000.0);
    printf("CSD TRAN_SPEED       : %.2f MHz (%d Hz)\n", c->csd.tr_speed / 1000000.0, c->csd.tr_speed);
    printf("Command classes (CCC): 0x%03x [", (unsigned)c->csd.card_command_class);
    for (int cls = 0; cls <= 11; ++cls) {
        if (c->csd.card_command_class & (1 << cls)) printf("%d ", cls);
    }
    puts("]");
    printf("CCC flags            : basic=%d read=%d write=%d erase=%d wp=%d lock=%d app=%d switch=%d\n",
           !!(c->csd.card_command_class & SD_CSD_CCC_BASIC),
           !!(c->csd.card_command_class & SD_CSD_CCC_BR),
           !!(c->csd.card_command_class & SD_CSD_CCC_BW),
           !!(c->csd.card_command_class & SD_CSD_CCC_ERASE),
           !!(c->csd.card_command_class & SD_CSD_CCC_WP),
           !!(c->csd.card_command_class & SD_CSD_CCC_LC),
           !!(c->csd.card_command_class & SD_CSD_CCC_AS),
           !!(c->csd.card_command_class & SD_CSD_CCC_SWITCH));

    if (c->is_mmc || c->is_sdio) {
        puts("======================================================");
        return;
    }

    puts("\n--- [SCR (ACMD51)] ---");
    uint32_t scr_le[2] = {0};
    esp_err_t e = sd_read_raw_register(c, true, SD_APP_SEND_SCR, 0, 8, scr_le);
    if (e == ESP_OK) {
        uint32_t scr_struct = get_bits_le(scr_le, 60, 4);
        uint32_t sd_spec = get_bits_le(scr_le, 56, 4);
        uint32_t erase_stat = get_bits_le(scr_le, 55, 1);
        uint32_t sd_sec = get_bits_le(scr_le, 52, 3);
        uint32_t bus_w = get_bits_le(scr_le, 48, 4);
        uint32_t sd_spec3 = get_bits_le(scr_le, 47, 1);
        uint32_t ex_sec = get_bits_le(scr_le, 43, 4);
        uint32_t sd_spec4 = get_bits_le(scr_le, 42, 1);
        uint32_t sd_specx = get_bits_le(scr_le, 38, 4);
        uint32_t cmd23 = get_bits_le(scr_le, 33, 1);
        uint32_t cmd20 = get_bits_le(scr_le, 32, 1);
        printf("Raw SCR              : %08" PRIx32 " %08" PRIx32 "\n", scr_le[1], scr_le[0]);
        printf("SCR struct           : %" PRIu32 "\n", scr_struct);
        printf("SD Physical Spec     : v%s (spec=%" PRIu32 " spec3=%" PRIu32 " spec4=%" PRIu32 " specx=%" PRIu32 ")\n",
               sd_spec_version_str(sd_spec, sd_spec3, sd_spec4, sd_specx),
               sd_spec, sd_spec3, sd_spec4, sd_specx);
        printf("Supported bus widths : 0x%" PRIx32 " (%s%s%s)\n",
               bus_w,
               (bus_w & SCR_SD_BUS_WIDTHS_1BIT) ? "1-bit " : "",
               (bus_w & SCR_SD_BUS_WIDTHS_4BIT) ? "4-bit " : "",
               (!bus_w) ? "none" : "");
        printf("Data after erase     : %" PRIu32 " (all 0x%s)\n", erase_stat, erase_stat ? "FF" : "00");
        printf("SD security / ex_sec : %" PRIu32 " / %" PRIu32 "\n", sd_sec, ex_sec);
        printf("CMD23 (SET_BLK_CNT)  : %s\n", cmd23 ? "SUPPORTED" : "not supported");
        printf("CMD20 (SPEED_CLASS)  : %s\n", cmd20 ? "SUPPORTED" : "not supported");
    } else {
        printf("Failed to read raw SCR (0x%x %s); cached: sd_spec=%u bus_width=0x%x erase_mem_state=%u\n",
               (unsigned)e, esp_err_to_name(e),
               (unsigned)c->scr.sd_spec, (unsigned)c->scr.bus_width, (unsigned)c->scr.erase_mem_state);
    }

    puts("\n--- [Supported Speed Modes (CMD6 CHECK, read-only)] ---");
    if (c->scr.sd_spec >= SCR_SD_SPEC_VER_1_10 && (c->csd.card_command_class & SD_CSD_CCC_SWITCH)) {
        uint32_t sf_le[16] = {0};
        /* mode=0 (Check), group 1=0 (no change query), groups 2..6=0xF */
        uint32_t arg = 0x00FFFFF0U;
        e = sd_read_raw_register(c, false, MMC_SWITCH, arg, 64, sf_le);
        if (e == ESP_OK) {
            uint32_t i_max = get_bits_le(sf_le, 496, 16);
            uint32_t g1_sup = get_bits_le(sf_le, 400, 16);
            uint32_t g1_sel = get_bits_le(sf_le, 376, 4);
            uint32_t ver = get_bits_le(sf_le, 368, 8);
            printf("SWITCH_FUNC resp ver : %" PRIu32 "\n", ver);
            printf("Max current (check)  : %" PRIu32 " mA\n", i_max);
            printf("Group1 support mask  : 0x%04" PRIx32 "\n", g1_sup);
            for (uint32_t m = 0; m <= 4; ++m) {
                if (g1_sup & (1U << m)) {
                    printf("  - [bit %" PRIu32 "] %s\n", m, sd_access_mode_name(m));
                }
            }
            printf("Selected access mode : %" PRIu32 " (%s)\n", g1_sel, sd_access_mode_name(g1_sel));
        } else {
            printf("CMD6 CHECK failed: 0x%x (%s)\n", (unsigned)e, esp_err_to_name(e));
        }
    } else {
        puts("CMD6 SWITCH_FUNC not supported by this card (SD v1.0x or CCC class 10 absent)");
    }

    puts("\n--- [SSR / SD Status (ACMD13)] ---");
    uint32_t ssr_le[16] = {0};
    e = sd_read_raw_register(c, true, SD_APP_SD_STATUS, 0, 64, ssr_le);
    if (e == ESP_OK) {
        uint32_t dat_bus_w = get_bits_le(ssr_le, 510, 2);
        uint32_t secured = get_bits_le(ssr_le, 509, 1);
        uint32_t sd_card_type = get_bits_le(ssr_le, 480, 16);
        uint32_t prot_area = get_bits_le(ssr_le, 448, 32);
        uint32_t speed_class = get_bits_le(ssr_le, 440, 8);
        uint32_t perf_move = get_bits_le(ssr_le, 432, 8);
        uint32_t au_idx = get_bits_le(ssr_le, 428, 4);
        uint32_t erase_size_au = get_bits_le(ssr_le, 408, 16);
        uint32_t erase_timeout = get_bits_le(ssr_le, 402, 6);
        uint32_t erase_offset = get_bits_le(ssr_le, 400, 2);
        uint32_t uhs_grade = get_bits_le(ssr_le, 396, 4);
        uint32_t uhs_au_idx = get_bits_le(ssr_le, 392, 4);
        uint32_t video_class = get_bits_le(ssr_le, 384, 8);
        uint32_t app_perf = get_bits_le(ssr_le, 336, 4);
        uint32_t discard_sup = get_bits_le(ssr_le, 313, 1);
        uint32_t fule_sup = get_bits_le(ssr_le, 312, 1);
        uint32_t au_kb = s_au_size_kb[au_idx];
        uint32_t uhs_au_kb = s_au_size_kb[uhs_au_idx];
        printf("Current bus width    : %s (raw=%" PRIu32 ")\n",
               (dat_bus_w == 2) ? "4-bit" : (dat_bus_w == 0 ? "1-bit" : "reserved"), dat_bus_w);
        printf("SD card type         : 0x%04" PRIx32 " (%s), secured=%" PRIu32 "\n",
               sd_card_type,
               sd_card_type == 0 ? "Regular R/W" : (sd_card_type == 1 ? "ROM" : (sd_card_type == 2 ? "OTP" : "Other")),
               secured);
        printf("Protected area size  : %" PRIu32 " bytes\n", prot_area);
        printf("Speed class          : %s (raw=0x%02" PRIx32 ")\n", sd_speed_class_str(speed_class), speed_class);
        printf("UHS speed grade      : %s (raw=0x%" PRIx32 ")\n", sd_uhs_grade_str(uhs_grade), uhs_grade);
        printf("Video speed class    : V%" PRIu32 "%s\n", video_class, video_class == 0 ? " (none)" : "");
        printf("App perf class       : %s (raw=0x%" PRIx32 ")\n",
               app_perf == 1 ? "A1" : (app_perf == 2 ? "A2" : (app_perf == 0 ? "none" : "reserved")), app_perf);
        printf("Performance move     : %" PRIu32 " MB/s%s\n", perf_move,
               perf_move == 0xff ? " (infinity)" : (perf_move == 0 ? " (not defined)" : ""));
        printf("AU size              : %" PRIu32 " KiB (UHS AU=%" PRIu32 " KiB)\n", au_kb, uhs_au_kb);
        printf("Erase size           : %" PRIu32 " AU (%" PRIu64 " KiB)\n",
               erase_size_au, (uint64_t)erase_size_au * au_kb);
        printf("Erase timeout/offset : %" PRIu32 " s / %" PRIu32 " s\n", erase_timeout, erase_offset);
        printf("Discard / FULE       : %s / %s\n",
               discard_sup ? "yes" : "no", fule_sup ? "yes" : "no");
    } else {
        printf("Failed to read raw SSR (0x%x %s); cached: width=%u AU=%u KiB erase=%u AU discard=%u fule=%u\n",
               (unsigned)e, esp_err_to_name(e),
               (unsigned)(c->ssr.cur_bus_width ? 4 : 1),
               (unsigned)c->ssr.alloc_unit_kb,
               (unsigned)c->ssr.erase_size_au,
               (unsigned)c->ssr.discard_support,
               (unsigned)c->ssr.fule_support);
    }
    puts("======================================================");
}

static uint8_t pattern(uint32_t sector, unsigned offset, unsigned pass)
{
    uint32_t x = sector * 0x9e3779b9U + offset * 0x85ebca6bU + pass * 0xc2b2ae35U;
    x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15;
    return (uint8_t)x;
}

typedef struct {
    uint64_t calls;
    int64_t sum_us, min_us, max_us;
} io_stats_t;

static void record_io(io_stats_t *stats, int64_t duration)
{
    if (!stats->calls || duration < stats->min_us) stats->min_us = duration;
    if (duration > stats->max_us) stats->max_us = duration;
    stats->sum_us += duration;
    ++stats->calls;
}

static void print_stats(const char *phase, const io_stats_t *stats, uint32_t sectors)
{
    double mib = (double)sectors * SECTOR_SIZE / (1024.0 * 1024.0);
    printf("%s successful_calls=%" PRIu64 " sectors=%" PRIu32
           " speed=%.3f MiB/s min/avg/max=%.3f/%.3f/%.3f ms (I/O time only)\n",
           phase, stats->calls, sectors, stats->sum_us ? mib * 1000000.0 / stats->sum_us : 0.0,
           stats->min_us / 1000.0, stats->calls ? (double)stats->sum_us / stats->calls / 1000.0 : 0.0,
           stats->max_us / 1000.0);
}

static esp_err_t sd_send_cmd13(const sdmmc_card_t *c, uint32_t *out_status)
{
    sdmmc_command_t cmd = {
        .opcode = MMC_SEND_STATUS,
        .arg = MMC_ARG_RCA((uint32_t)c->rca),
        .flags = SCF_CMD_AC | SCF_RSP_R1,
        .timeout_ms = SD_CMD_TIMEOUT_MS,
    };
    esp_err_t err = sdmmc_host_do_transaction(c->host.slot, &cmd);
    if (err != ESP_OK) return err;
    if (cmd.error != ESP_OK) return cmd.error;
    if (out_status) *out_status = cmd.response[0];
    return ESP_OK;
}

static bool sd_is_tran_ready(uint32_t status)
{
    return (status & MMC_R1_READY_FOR_DATA) &&
           (((status >> 9) & 0x0fU) == 4U); /* 4 = TRAN */
}

static const char *sd_card_state_name(uint32_t status)
{
    static const char *const names[] = {
        "IDLE", "READY", "IDENT", "STBY", "TRAN", "DATA", "RCV", "PRG", "DIS"
    };
    uint32_t st = (status >> 9) & 0x0fU;
    return (st < sizeof(names) / sizeof(names[0])) ? names[st] : "RSVD";
}

static esp_err_t sd_wait_tran_ready(const sdmmc_card_t *c, uint32_t *io_status, uint32_t timeout_ms)
{
    int64_t t0 = esp_timer_get_time();
    uint32_t period_us = 100U;
    const uint32_t max_period_us = (uint32_t)portTICK_PERIOD_MS * 1000U;
    while (!sd_is_tran_ready(*io_status)) {
        if ((uint64_t)(esp_timer_get_time() - t0) > (uint64_t)timeout_ms * 1000ULL) {
            return ESP_ERR_TIMEOUT;
        }
        if (period_us < max_period_us) {
            esp_rom_delay_us(period_us);
            period_us *= 2U;
            if (period_us > max_period_us) period_us = max_period_us;
        } else {
            vTaskDelay(1);
        }
        esp_err_t err = sd_send_cmd13(c, io_status);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

static esp_err_t manual_cmd25_write(const sdmmc_card_t *c, const void *src,
                                    uint64_t start_block, unsigned block_count,
                                    uint32_t *out_cmd12_cnt)
{
    size_t nbytes = (size_t)block_count * SECTOR_SIZE;
    uint32_t arg = (c->ocr & SD_OCR_SDHC_CAP)
                       ? (uint32_t)start_block
                       : (uint32_t)(start_block * SECTOR_SIZE);

    sdmmc_command_t wcmd = {
        .opcode = MMC_WRITE_BLOCK_MULTIPLE,
        .arg = arg,
        .data = (void *)src,
        .datalen = nbytes,
        .buflen = nbytes,
        .blklen = SECTOR_SIZE,
        .flags = SCF_CMD_ADTC | SCF_RSP_R1,
        .timeout_ms = SD_WRITE_TIMEOUT_MS,
    };

    g_wrap_clear_auto_stop = true;
    int64_t t_w0 = esp_timer_get_time();
    esp_err_t wret = sdmmc_host_do_transaction(c->host.slot, &wcmd);
    int64_t w_us = esp_timer_get_time() - t_w0;
    g_wrap_clear_auto_stop = false;
    esp_err_t werr = (wret != ESP_OK) ? wret : wcmd.error;

    /* Always issue manual CMD12 after open-ended CMD25. */
    sdmmc_command_t scmd = {
        .opcode = MMC_STOP_TRANSMISSION,
        .arg = 0,
        .flags = SCF_CMD_AC | SCF_RSP_R1B | SCF_WAIT_BUSY,
        .timeout_ms = SD_WRITE_TIMEOUT_MS,
    };
    int64_t t_s0 = esp_timer_get_time();
    esp_err_t sret = sdmmc_host_do_transaction(c->host.slot, &scmd);
    int64_t s_us = esp_timer_get_time() - t_s0;
    esp_err_t serr = (sret != ESP_OK) ? sret : scmd.error;
    if (out_cmd12_cnt) ++(*out_cmd12_cnt);

    uint32_t status = 0;
    esp_err_t r13 = sd_send_cmd13(c, &status);
    esp_err_t wait_err = (r13 == ESP_OK) ? sd_wait_tran_ready(c, &status, SD_WRITE_TIMEOUT_MS) : r13;

    if (werr != ESP_OK || serr != ESP_OK || wait_err != ESP_OK) {
        printf("MANUAL_CMD12 diag LBA=%" PRIu64 "..%" PRIu64 " count=%u\n",
               start_block, start_block + block_count - 1, block_count);
        printf("  CMD25: err=0x%x (%s) rsp=0x%08" PRIx32 " elapsed=%.3f ms\n",
               (unsigned)werr, esp_err_to_name(werr), wcmd.response[0], w_us / 1000.0);
        printf("  CMD12: err=0x%x (%s) rsp=0x%08" PRIx32 " elapsed=%.3f ms\n",
               (unsigned)serr, esp_err_to_name(serr), scmd.response[0], s_us / 1000.0);
        printf("  CMD13: init_err=0x%x wait_err=0x%x (%s) status=0x%08" PRIx32
               " (state=%s ready=%u com_crc=%u)\n",
               (unsigned)r13, (unsigned)wait_err, esp_err_to_name(wait_err), status,
               sd_card_state_name(status),
               (unsigned)!!(status & MMC_R1_READY_FOR_DATA),
               (unsigned)!!(status & (1U << 23)));
        if (werr != ESP_OK) return werr;
        if (serr != ESP_OK) return serr;
        return wait_err;
    }
    return ESP_OK;
}

static bool run_pass(uint64_t start, unsigned chunk, uint8_t *buf)
{
    io_stats_t writes = {0}, reads = {0};
    /* Keep every request the same size, including the 9-sector test. */
    uint32_t total = (TEST_SECTORS / chunk) * chunk;
    uint32_t cmd12_sent = 0;
    g_auto_stop_cleared = 0;
    bool use_manual = g_manual_cmd12 && (chunk > 1);
    int64_t next_progress = esp_timer_get_time() + 1000000;
    printf("Starting chunk=%u: write CMD%u (%s)/read CMD%u, total=%" PRIu32
           " sectors, unused tail=%" PRIu32 "; write then read/verify\n",
           chunk, chunk == 1 ? 24 : 25,
           chunk == 1 ? "single" : (use_manual ? "manual-CMD12" : "auto-CMD12"),
           chunk == 1 ? 17 : 18, total, TEST_SECTORS - total);
    for (uint32_t pos = 0; pos < total; pos += chunk) {
        for (unsigned s = 0; s < chunk; ++s)
            for (unsigned b = 0; b < SECTOR_SIZE; ++b)
                buf[s * SECTOR_SIZE + b] = pattern(pos + s, b, chunk);
        int64_t t = esp_timer_get_time();
        esp_err_t e = use_manual
                          ? manual_cmd25_write(&card, buf, start + pos, chunk, &cmd12_sent)
                          : sdmmc_write_sectors(&card, buf, (size_t)(start + pos), chunk);
        int64_t now = esp_timer_get_time(), duration = now - t;
        if (e != ESP_OK) {
            printf("WRITE error request LBA=%" PRIu64 "..%" PRIu64
                   " count=%u elapsed=%.3f ms code=0x%x (%s)\n",
                   start + pos, start + pos + chunk - 1, chunk, duration / 1000.0,
                   (unsigned)e, esp_err_to_name(e));
            if (use_manual) {
                printf("manual_cmd12 stats: auto_stop_cleared=%" PRIu32 " cmd12_sent=%" PRIu32 "\n",
                       (uint32_t)g_auto_stop_cleared, cmd12_sent);
            }
            print_stats("WRITE partial", &writes, pos);
            return false;
        }
        record_io(&writes, duration);
        if (now >= next_progress) {
            printf("WRITE progress %" PRIu32 "/%" PRIu32 " sectors\n", pos + chunk, total);
            next_progress = now + 1000000;
        }
    }
    if (use_manual) {
        printf("manual_cmd12 stats: auto_stop_cleared=%" PRIu32 " cmd12_sent=%" PRIu32 "\n",
               (uint32_t)g_auto_stop_cleared, cmd12_sent);
    }
    print_stats("WRITE complete", &writes, total);
    next_progress = esp_timer_get_time() + 1000000;
    for (uint32_t pos = 0; pos < total; pos += chunk) {
        memset(buf, 0, chunk * SECTOR_SIZE);
        int64_t t = esp_timer_get_time();
        esp_err_t e = sdmmc_read_sectors(&card, buf, (size_t)(start + pos), chunk);
        int64_t now = esp_timer_get_time(), duration = now - t;
        if (e != ESP_OK) {
            printf("READ error request LBA=%" PRIu64 "..%" PRIu64
                   " count=%u elapsed=%.3f ms code=0x%x (%s)\n",
                   start + pos, start + pos + chunk - 1, chunk, duration / 1000.0,
                   (unsigned)e, esp_err_to_name(e));
            print_stats("READ partial", &reads, pos);
            return false;
        }
        record_io(&reads, duration);
        for (unsigned s = 0; s < chunk; ++s) {
            for (unsigned b = 0; b < SECTOR_SIZE; ++b) {
                uint8_t expected = pattern(pos + s, b, chunk), actual = buf[s * SECTOR_SIZE + b];
                if (actual != expected) {
                    printf("MISMATCH LBA=%" PRIu64 " byte=%u expected=%02x actual=%02x\n",
                           start + pos + s, b, expected, actual);
                    return false;
                }
            }
        }
        if (now >= next_progress) {
            printf("READ verified %" PRIu32 "/%" PRIu32 " sectors\n", pos + chunk, total);
            next_progress = now + 1000000;
        }
    }
    print_stats("READ complete", &reads, total);
    printf("PASS chunk=%u sectors\n", chunk);
    return true;
}

static bool run_sd_test(unsigned chunk)
{
    bool passed = false;
    char path[24];
    snprintf(path, sizeof(path), "0:/SDT%02u.BIN", chunk);
    sdmmc_host_t host = {0};
    bool host_ready = false, disk_registered = false, mounted = false, opened = false;
    BYTE drive = 0xff;
    uint8_t *buf = NULL;
    FRESULT r;
    esp_err_t e;
    if (!sd_bus_init(&host, g_cclk_always_on, &host_ready)) goto done;
    sdmmc_card_print_info(stdout, &card);
    if (card.csd.sector_size != SECTOR_SIZE || card.csd.capacity <= 0) {
        puts("Unsupported card sector size/capacity"); goto done;
    }
    e = ff_diskio_get_drive(&drive);
    if (e != ESP_OK || drive != 0) { puts("Drive 0 unavailable; abort"); goto done; }
    ff_diskio_register_sdmmc(drive, &card); disk_registered = true;
    r = f_mount(&fs, "0:", 1);
    if (r != FR_OK) { printf("mount error %d; never format\n", r); goto done; }
    mounted = true;
#if FF_MAX_SS != FF_MIN_SS
    if (fs.ssize != SECTOR_SIZE) { puts("Unsupported filesystem sector size"); goto done; }
#else
    if (FF_MAX_SS != SECTOR_SIZE) { puts("Unsupported filesystem sector size"); goto done; }
#endif
    if (fs.fs_type != FS_FAT12 && fs.fs_type != FS_FAT16 && fs.fs_type != FS_FAT32) {
        puts("Only FAT12/16/32 supported"); goto done;
    }
    printf("Creating %s; existing files are never overwritten\n", path);
    r = f_open(&file, path, FA_WRITE | FA_CREATE_NEW);
    if (r != FR_OK) { printf("create-new error %d (existing file is never replaced)\n", r); goto done; }
    opened = true;
    r = f_expand(&file, (FSIZE_t)TEST_SECTORS * SECTOR_SIZE, 1);
    if (r != FR_OK) { printf("contiguous allocation failed %d; file retained\n", r); goto done; }
    r = f_sync(&file);
    if (r != FR_OK) { printf("sync failed %d\n", r); goto done; }
    r = f_close(&file); opened = false;
    if (r != FR_OK) { printf("close after allocation failed %d\n", r); goto done; }
    /* Read-only seeks must not extend a damaged cluster chain. */
    r = f_open(&file, path, FA_READ);
    if (r != FR_OK) { printf("reopen for chain verification failed %d\n", r); goto done; }
    opened = true;
    uint64_t cluster_bytes = (uint64_t)fs.csize * SECTOR_SIZE;
    uint64_t count = cluster_bytes ? ((uint64_t)TEST_SECTORS * SECTOR_SIZE + cluster_bytes - 1) / cluster_bytes : 0;
    uint64_t first = file.obj.sclust;
    if (!count || first < 2 || first + count > fs.n_fatent || file.obj.objsize != (FSIZE_t)TEST_SECTORS * SECTOR_SIZE) {
        puts("Invalid cluster bounds or file size"); goto done;
    }
    /* Verify the actual chain, not only the f_expand contiguous-allocation promise. */
    for (uint64_t i = 0; i < count; ++i) {
        r = f_lseek(&file, (FSIZE_t)(i * cluster_bytes + 1));
        if (r != FR_OK || file.clust != first + i) {
            printf("Cluster chain error at index %" PRIu64 " FatFs=%d\n", i, r); goto done;
        }
    }
    uint64_t start = (uint64_t)fs.database + (first - 2) * fs.csize;
    uint64_t end = start + TEST_SECTORS;
    uint64_t data_end = (uint64_t)fs.database + (uint64_t)(fs.n_fatent - 2) * fs.csize;
    if (start < fs.database || end < start || end > data_end || end > (uint64_t)card.csd.capacity || end > SIZE_MAX) {
        puts("Physical bounds invalid"); goto done;
    }
    r = f_close(&file); opened = false;
    if (r != FR_OK) { printf("close failed %d\n", r); goto done; }
    r = f_mount(NULL, "0:", 0);
    if (r != FR_OK) { printf("unmount failed %d\n", r); goto done; }
    mounted = false;
    ff_diskio_unregister(drive); disk_registered = false;
    buf = heap_caps_malloc(MAX_CHUNK_SECTORS * SECTOR_SIZE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!buf) { puts("DMA buffer allocation failed"); goto done; }
    if (!card.host.check_buffer_alignment ||
        !card.host.check_buffer_alignment(card.host.slot, buf, chunk * SECTOR_SIZE)) {
        puts("DMA buffer unsuitable for direct transfers; refusing possible request splitting");
        goto done;
    }
    printf("Testing ONLY LBA=%" PRIu64 "..%" PRIu64 " (file retained)\n", start, end - 1);
    if (!run_pass(start, chunk, buf)) goto done;
    passed = true;
    puts("Test passed; file retained. Power off before removal.");
done:
    if (opened) { r = f_close(&file); if (r != FR_OK) printf("cleanup close error %d\n", r); }
    if (mounted) { r = f_mount(NULL, "0:", 0); if (r != FR_OK) printf("cleanup unmount error %d\n", r); }
    if (disk_registered) ff_diskio_unregister(drive);
    free(buf);
    if (!sd_bus_deinit(&host, host_ready)) passed = false;
    puts("Stopped; no automatic deletion. Inspect card before reuse.");
    return passed;
}

static int cmd_info(int argc, char **argv)
{
    (void)argv;
    if (argc != 1) {
        puts("Usage: info");
        return 1;
    }
    sdmmc_host_t host = {0};
    bool host_ready = false;
    /* Always use default clock gating for read-only info queries. */
    bool ok = sd_bus_init(&host, false, &host_ready);
    if (ok) {
        print_sd_card_details(&card, &host, false);
    }
    if (!sd_bus_deinit(&host, host_ready)) ok = false;
    puts("Card powered off (read-only info query complete).");
    return ok ? 0 : 1;
}

static int cmd_cclk(int argc, char **argv)
{
    if (argc == 1) {
        printf("cclk_always_on=%s (for 'test'; 'info' always uses false)\n",
               g_cclk_always_on ? "true" : "false");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "on") == 0) {
        g_cclk_always_on = true;
    } else if (argc == 2 && strcmp(argv[1], "off") == 0) {
        g_cclk_always_on = false;
    } else {
        puts("Usage: cclk [on|off]");
        return 1;
    }
    printf("cclk_always_on=%s (takes effect on next 'test')\n",
           g_cclk_always_on ? "true" : "false");
    return 0;
}

static int cmd_freq(int argc, char **argv)
{
    if (argc == 1) {
        printf("max_freq_khz=%d (%.2f MHz)\n", g_max_freq_khz, g_max_freq_khz / 1000.0);
        return 0;
    }
    if (argc != 2) {
        puts("Usage: freq [400..40000]");
        return 1;
    }
    char *end = NULL;
    long v = strtol(argv[1], &end, 10);
    if (!end || *end != '\0' || v < 400 || v > 40000) {
        puts("Invalid frequency; choose integer kHz in 400..40000 (e.g. freq 1000, freq 5000, freq 10000)");
        return 1;
    }
    g_max_freq_khz = (int)v;
    printf("max_freq_khz=%d (%.2f MHz; takes effect on next 't' or 'info')\n",
           g_max_freq_khz, g_max_freq_khz / 1000.0);
    return 0;
}

static int cmd_drv(int argc, char **argv)
{
    if (argc == 1) {
        printf("drive_cap=%d (0=weak, 1=stronger, 2=medium, 3=strongest [IDF default])\n", g_drive_cap);
        return 0;
    }
    if (argc != 2 || strlen(argv[1]) != 1 || argv[1][0] < '0' || argv[1][0] > '3') {
        puts("Usage: drv [0|1|2|3]");
        return 1;
    }
    g_drive_cap = argv[1][0] - '0';
    printf("drive_cap=%d (takes effect on next 't' or 'info')\n", g_drive_cap);
    return 0;
}

static int cmd_clean(int argc, char **argv)
{
    (void)argv;
    if (argc != 1) {
        puts("Usage: clean");
        return 1;
    }
    static const char *const files[] = {
        "0:/SDT01.BIN", "0:/SDT02.BIN", "0:/SDT04.BIN",
        "0:/SDT08.BIN", "0:/SDT09.BIN", "0:/SDT16.BIN",
    };
    sdmmc_host_t host = {0};
    bool host_ready = false, disk_registered = false, mounted = false;
    BYTE drive = 0xff;
    bool ok = false;
    int removed = 0;

    puts("clean: using safe bus 4-bit @ 1000 kHz, cclk_always_on=false");
    if (!sd_bus_init_freq(&host, false, 1000, &host_ready)) goto done;
    esp_err_t e = ff_diskio_get_drive(&drive);
    if (e != ESP_OK || drive != 0) {
        puts("Drive 0 unavailable; abort");
        goto done;
    }
    ff_diskio_register_sdmmc(drive, &card);
    disk_registered = true;
    FRESULT r = f_mount(&fs, "0:", 1);
    if (r != FR_OK) {
        printf("mount error %d; never format\n", r);
        goto done;
    }
    mounted = true;

    ok = true;
    for (size_t i = 0; i < sizeof(files) / sizeof(files[0]); ++i) {
        r = f_unlink(files[i]);
        if (r == FR_OK) {
            printf("  removed: %s\n", files[i]);
            ++removed;
        } else if (r == FR_NO_FILE) {
            printf("  absent : %s\n", files[i]);
        } else {
            printf("  error %d: %s\n", r, files[i]);
            ok = false;
        }
    }
    printf("clean done: removed %d file(s)\n", removed);

done:
    if (mounted) {
        FRESULT ur = f_mount(NULL, "0:", 0);
        if (ur != FR_OK) { printf("cleanup unmount error %d\n", ur); ok = false; }
    }
    if (disk_registered) ff_diskio_unregister(drive);
    if (!sd_bus_deinit(&host, host_ready)) ok = false;
    return ok ? 0 : 1;
}

static int cmd_stop(int argc, char **argv)
{
    if (argc == 1) {
        printf("stop mode: %s\n", g_manual_cmd12 ? "manual (CMD25 send_auto_stop=0 + CMD12)" : "auto (ESP-IDF default)");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "manual") == 0) {
        g_manual_cmd12 = true;
    } else if (argc == 2 && strcmp(argv[1], "auto") == 0) {
        g_manual_cmd12 = false;
    } else {
        puts("Usage: stop [manual|auto]");
        return 1;
    }
    printf("stop mode: %s\n", g_manual_cmd12 ? "manual (CMD25 send_auto_stop=0 + CMD12)" : "auto (ESP-IDF default)");
    return 0;
}

static int cmd_test(int argc, char **argv)
{
    static bool failure_latched;
    bool valid_args = (argc == 2) ||
                      (argc == 5 && strcmp(argv[2], "ERASE") == 0 &&
                       strcmp(argv[3], "TEST") == 0 && strcmp(argv[4], "CARD") == 0);
    if (!valid_args) {
        puts("Usage: t <1|2|4|8|9|16>");
        return 1;
    }
    unsigned chunk = 0;
    const unsigned allowed[] = {1, 2, 4, 8, 9, 16};
    for (size_t i = 0; i < sizeof(allowed) / sizeof(allowed[0]); ++i) {
        char value[4];
        snprintf(value, sizeof(value), "%u", allowed[i]);
        if (strcmp(argv[1], value) == 0) chunk = allowed[i];
    }
    if (!chunk) {
        puts("Invalid count; choose 1, 2, 4, 8, 9, or 16. No card access.");
        return 1;
    }
    if (failure_latched) {
        puts("Previous test failed. Inspect the card and reset before another attempt.");
        return 1;
    }
    if (!run_sd_test(chunk)) {
        failure_latched = true;
        return 1;
    }
    return 0;
}

void app_main(void)
{
    esp_log_level_set("SD_HOST", ESP_LOG_INFO);
    esp_log_level_set("SD_TRANS", ESP_LOG_INFO);
    esp_log_level_set("sdmmc_cmd", ESP_LOG_INFO);
    esp_log_level_set("sdmmc_common", ESP_LOG_INFO);

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    config.prompt = "sd-test> ";
    config.task_stack_size = 8192;
    config.max_cmdline_length = 128;

#if CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM
    esp_console_dev_uart_config_t hw = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&hw, &config, &repl));
#elif CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    esp_console_dev_usb_serial_jtag_config_t hw = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw, &config, &repl));
#else
#error "Select UART or USB Serial/JTAG as the primary console"
#endif
    const esp_console_cmd_t info = {
        .command = "info",
        .help = "Read-only: show SD card parameters (capacity, sectors, speeds, SCR, SSR)",
        .func = &cmd_info,
    };
    const esp_console_cmd_t cclk = {
        .command = "cclk",
        .help = "Toggle cclk_always_on for 'test': cclk [on|off]",
        .func = &cmd_cclk,
    };
    const esp_console_cmd_t freq = {
        .command = "freq",
        .help = "SDMMC max freq in kHz: freq [400..40000] (default: 1000)",
        .func = &cmd_freq,
    };
    const esp_console_cmd_t drv = {
        .command = "drv",
        .help = "SDMMC GPIO drive cap: drv [0|1|2|3] (default: 3, IDF default)",
        .func = &cmd_drv,
    };
    const esp_console_cmd_t clean = {
        .command = "clean",
        .help = "Delete only test files 0:/SDT{01,02,04,08,09,16}.BIN (safe 1 MHz)",
        .func = &cmd_clean,
    };
    const esp_console_cmd_t stop = {
        .command = "stop",
        .help = "CMD25 stop mode: stop [manual|auto] (default: manual)",
        .func = &cmd_stop,
    };
    const esp_console_cmd_t short_test = {
        .command = "t",
        .help = "Run test (disposable card only): t <1|2|4|8|9|16>",
        .func = &cmd_test,
    };
    const esp_console_cmd_t test = {
        .command = "test",
        .help = "Alias for 't': test <1|2|4|8|9|16>",
        .func = &cmd_test,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&info));
    ESP_ERROR_CHECK(esp_console_cmd_register(&cclk));
    ESP_ERROR_CHECK(esp_console_cmd_register(&freq));
    ESP_ERROR_CHECK(esp_console_cmd_register(&drv));
    ESP_ERROR_CHECK(esp_console_cmd_register(&clean));
    ESP_ERROR_CHECK(esp_console_cmd_register(&stop));
    ESP_ERROR_CHECK(esp_console_cmd_register(&short_test));
    ESP_ERROR_CHECK(esp_console_cmd_register(&test));
    ESP_ERROR_CHECK(esp_console_register_help_command());
    printf("Config: stop=%s, cclk_always_on=%s, drv=%d, D3_pullup=on, log=INFO, bus=%d-bit @ %d kHz\n",
           g_manual_cmd12 ? "manual-CMD12" : "auto-CMD12",
           g_cclk_always_on ? "true" : "false", g_drive_cap, SD_BUS_WIDTH, g_max_freq_khz);
    puts("Commands: t <1|2|4|8|9|16> | clean | freq [khz] | drv [0|1|2|3] | stop [manual|auto] | cclk [on|off] | info");
    puts("WARNING: disposable test card ONLY. FAT metadata and a new 8 MiB file will be written.");
    puts("Existing test file prevents overwrite; no formatting. Example: t 2");
#if CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM
    puts("Input uses primary UART console; secondary USB Serial/JTAG is output-only.");
#endif
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
