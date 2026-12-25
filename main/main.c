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
#include "ff.h"
#include "diskio_impl.h"
#include "diskio_sdmmc.h"

#define SECTOR_SIZE 512U
#define TEST_SECTORS 16384U
#define MAX_CHUNK_SECTORS 16U

static FATFS fs;
static FIL file;
static sdmmc_card_t card;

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

static bool run_pass(uint64_t start, unsigned chunk, uint8_t *buf)
{
    io_stats_t writes = {0}, reads = {0};
    /* Keep every request the same size, including the 9-sector test. */
    uint32_t total = (TEST_SECTORS / chunk) * chunk;
    int64_t next_progress = esp_timer_get_time() + 1000000;
    printf("Starting chunk=%u: write CMD%u/read CMD%u, total=%" PRIu32
           " sectors, unused tail=%" PRIu32 "; write then read/verify\n",
           chunk, chunk == 1 ? 24 : 25, chunk == 1 ? 17 : 18, total, TEST_SECTORS - total);
    for (uint32_t pos = 0; pos < total; pos += chunk) {
        for (unsigned s = 0; s < chunk; ++s)
            for (unsigned b = 0; b < SECTOR_SIZE; ++b)
                buf[s * SECTOR_SIZE + b] = pattern(pos + s, b, chunk);
        int64_t t = esp_timer_get_time();
        esp_err_t e = sdmmc_write_sectors(&card, buf, (size_t)(start + pos), chunk);
        int64_t now = esp_timer_get_time(), duration = now - t;
        if (e != ESP_OK) {
            printf("WRITE error request LBA=%" PRIu64 "..%" PRIu64
                   " count=%u elapsed=%.3f ms code=0x%x (%s)\n",
                   start + pos, start + pos + chunk - 1, chunk, duration / 1000.0,
                   (unsigned)e, esp_err_to_name(e));
            print_stats("WRITE partial", &writes, pos);
            return false;
        }
        record_io(&writes, duration);
        if (now >= next_progress) {
            printf("WRITE progress %" PRIu32 "/%" PRIu32 " sectors\n", pos + chunk, total);
            next_progress = now + 1000000;
        }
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
    gpio_config_t power = { .pin_bit_mask = 1ULL << 4, .mode = GPIO_MODE_OUTPUT };
    esp_err_t e = gpio_config(&power);
    if (e != ESP_OK || (e = gpio_set_level(4, 0)) != ESP_OK) { printf("power error 0x%x\n", (unsigned)e); return false; }
    vTaskDelay(pdMS_TO_TICKS(50));
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0; host.max_freq_khz = 10000;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1; slot.clk = 43; slot.cmd = 44;
    slot.d0 = 39; slot.d1 = 40; slot.d2 = 41; slot.d3 = 42; slot.cd = 45;
    slot.flags = SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    bool host_ready = false, disk_registered = false, mounted = false, opened = false;
    BYTE drive = 0xff;
    uint8_t *buf = NULL;
    FRESULT r;
    e = host.init();
    if (e != ESP_OK) goto esp_fail;
    host_ready = true;
    e = sdmmc_host_init_slot(host.slot, &slot);
    if (e == ESP_OK) e = sdmmc_card_init(&host, &card);
    if (e != ESP_OK) goto esp_fail;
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
    goto done;
esp_fail:
    printf("SD initialization error 0x%x (%s)\n", (unsigned)e, esp_err_to_name(e));
done:
    if (opened) { r = f_close(&file); if (r != FR_OK) printf("cleanup close error %d\n", r); }
    if (mounted) { r = f_mount(NULL, "0:", 0); if (r != FR_OK) printf("cleanup unmount error %d\n", r); }
    if (disk_registered) ff_diskio_unregister(drive);
    free(buf);
    if (host_ready) {
        e = (host.flags & SDMMC_HOST_FLAG_DEINIT_ARG) ? host.deinit_p(host.slot) : host.deinit();
        if (e != ESP_OK) { printf("host deinit error 0x%x\n", (unsigned)e); passed = false; }
    }
    e = gpio_set_level(4, 1);
    if (e != ESP_OK) { printf("power off error 0x%x\n", (unsigned)e); passed = false; }
    puts("Stopped; no automatic deletion. Inspect card before reuse.");
    return passed;
}

static int cmd_test(int argc, char **argv)
{
    static bool failure_latched;
    if (argc != 5 || strcmp(argv[2], "ERASE") != 0 ||
        strcmp(argv[3], "TEST") != 0 || strcmp(argv[4], "CARD") != 0) {
        puts("No card access. Usage: test <1|2|4|8|9|16> ERASE TEST CARD");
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
    esp_log_level_set("SD_HOST", ESP_LOG_DEBUG);
    esp_log_level_set("SD_TRANS", ESP_LOG_DEBUG);
    esp_log_level_set("sdmmc_cmd", ESP_LOG_DEBUG);
    esp_log_level_set("sdmmc_common", ESP_LOG_DEBUG);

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
    const esp_console_cmd_t test = {
        .command = "test",
        .help = "Disposable card only: test <1|2|4|8|9|16> ERASE TEST CARD",
        .func = &cmd_test,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&test));
    ESP_ERROR_CHECK(esp_console_register_help_command());
    puts("WARNING: disposable test card ONLY. FAT metadata and a new 8 MiB file will be written.");
    puts("Existing test file prevents overwrite; no formatting. Example: test 2 ERASE TEST CARD");
#if CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM
    puts("Input uses primary UART console; secondary USB Serial/JTAG is output-only.");
#endif
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
