# ESP32-P4 SDMMC 稳定性测试（独立工程）

> **注意：仅使用可丢弃、无任何有价值数据的测试卡。** FAT 元数据、新文件和文件数据都会被写入；断电、损坏的文件系统、卡故障、固件缺陷或控制器错误仍可能破坏整卡。代码不格式化、不覆盖现有文件，也不能保证异常卡或硬件故障不会波及其他区域。不要用生产卡，不要同时让其他设备或程序访问卡。

## 问题背景与排查报告（供开发板 Issue 参考）

### 1. 问题现象

在 ESP32-P4 DevKit v1.1（`ESPP4-A` 模组）上配置 **USB MSC（TF 卡模拟 U 盘）** 时发现：
- **小容量写入正常**；
- **大容量 / 多块连续写入（`CMD25`）必现失败**，表现为写数据阶段 CRC 错误或超时，并导致卡进入异常状态阻塞约 `5 s`：
  - `SD_TRANS: process_data_status: error 0x109 (status=00000080)`（`DCRC`，数据 CRC 错误）
  - `SD_TRANS: process_data_status: error 0x107 (status=00008008)`（`HTO`/数据超时）
  - `sdmmc_cmd: sdmmc_send_cmd_num_of_written_blocks: sdmmc_send_app_cmd returned 0x107`
  - `sdmmc_cmd: sdmmc_write_sectors_dma: sdmmc_send_cmd returned 0x109, status 0x800d00`（`RCV` 状态异常）
  - 单次出错耗时约 `5.17 s`（如 `WRITE error request LBA=1214..1215 count=2 elapsed=5175.098 ms code=0x109 (ESP_ERR_INVALID_CRC)`）。

为排除 USB 协议栈（TinyUSB / CherryUSB）和文件系统干扰，独立构建了本工程，直接对已分配的 8 MiB 连续空间做多块原始扇区写入与逐字节读回校验。

### 2. 测试环境

- **开发板 / 模组**：`ESPP4-A` / `ESP32-P4 DevKit v1.1`（芯片 rev v3.2）
- **SDK**：ESP-IDF `v6.0.3-1092-gf86abd56421-dirty`
- **接口与引脚**：SDMMC Slot 0（4-bit），`CLK=GPIO43`、`CMD=GPIO44`、`D0–D3=GPIO39–42`、`CD=GPIO45`、`PWR=GPIO4`（低有效），内部上拉，默认 `10 MHz`
- **测试卡**：2009-08 东芝 `SD01G`（SDSC，CSD v1，`922 MiB`，SD v2.00，Class 4，支持 DS/HS，**不支持 `CMD23`**）
- **注**：核对原理图后确认 `ESPP4-A` 无线芯片占用 Slot 1（`GPIO14~19` + `GPIO54`），与 TF 卡 Slot 0 无引脚冲突。

### 3. 对照测试、分支与日志记录

| 阶段 / 分支 | Commit | 测试条件 | 日志路径 | 关键结果 |
|---|---|---|---|---|
| 基线（`main` 历史） | `aedd177` | 4-bit, `10 MHz`, `drv=3`, `auto-CMD12` | `log/log..20261225133435.txt` (`t 2`)<br>`log/log..20261225133602.txt` (`t 4`)<br>`log/log..20261225133711.txt` (`t 8`)<br>`log/log..20261225133914.txt` (`t 16`) | 全部失败：报 `0x109 (DCRC)` / `0x107 (TIMEOUT)`，`status 0x800d00`，单次阻塞 `~5175 ms` |
| **`exp/1bit`** 分支 | `5c60318` | **1-bit**, `10 MHz`, `drv=3`, `auto-CMD12` | `log/log..20261225134745.txt` (`t 2`)<br>`log/log..20261225135010.txt` (`t 4`)<br>`log/log..20261225135133.txt` (`t 8`) | 仍然失败：`t 2` 写 152 次、`t 4` 写 64 次、`t 8` 写 1 次后均报 `0x107 (ESP_ERR_TIMEOUT)` |
| **`exp/low-freq`** 分支 | `a8a36f3` | 4-bit, **`1 MHz`**, `drv=3`, `auto-CMD12` | `log/log..20261225135504.txt` (`t 2`)<br>`log/log..20261225135624.txt` (`t 4`)<br>`log/log..20261225135734.txt` (`t 8`)<br>`log/log..20261225135850.txt` (`t 16`) | 仍然失败：`t 2` 127 次、`t 4` 62 次、`t 8` 60 次、`t 16` 122 次后均报 `0x109 (ESP_ERR_INVALID_CRC)`，阻塞 `~5156 ms` |
| `main`（验证 `manual-CMD12`） | `d3c4507` | 4-bit, `10 MHz` / `1 MHz`, `drv=3`, `manual-CMD12` | `log/log..20261225143449.txt`（该 commit 历史中） | `10 MHz` 下 `t 2`/`t 4` 通过，`t 8`/`t 16` 仍首包挂；`1 MHz` 下 `t 4`/`t 8`/`t 16` 通过 |
| `main`（降低驱动力） | `03ec59a` | 4-bit, `2 / 5 / 10 MHz`, **`drv=0`**, `manual-CMD12`, `D3_pullup=on` | `log/log..20261225150550.txt`<br>`log/log..20261225151127.txt` | `drv=3` + 仅开 `D3` 上拉在 `2 MHz` 仍第 3 包挂；改为 **`drv=0`** 后在 `2/5/10 MHz` 下 `t 8`/`t 16` 均全量通过 |
| **`main`（最终验证）** | `23709e4` | 4-bit, **`10 MHz`**, **`drv=0`**, **`auto-CMD12`**, `D3_pullup=on` | [`log/log..20261225151801.txt`](log/log..20261225151801.txt) | **`t 8` PASS**（写 `1.466 MiB/s` / 读 `3.072 MiB/s`），**`t 16` PASS**（写 `1.999 MiB/s` / 读 `3.689 MiB/s`），逐字节校验 0 错误 |

> 历史分支的日志可通过 `git checkout exp/1bit`、`git checkout exp/low-freq` 或 `git show aedd177:log/<文件名>` 查看。

#### 不同配置汇总对比（4-bit，`cclk_always_on=false`）

| 配置 | 频率 | `t 2` (1 KiB) | `t 4` (2 KiB) | `t 8` (4 KiB) | `t 16` (8 KiB) |
|---|---|---:|---:|---:|---:|
| `drv=3` + `auto-CMD12`（ESP-IDF 默认） | 10 MHz | ❌ 固定死在 127 | ❌ 固定死在 62 | ❌ 首包挂 | ❌ 首包挂 |
| `drv=3` + `auto-CMD12` | 1 MHz | ❌ 固定死在 127 | ❌ 固定死在 62 | ❌ 60 次后挂 | ❌ 122 次后挂 |
| `drv=3` + `manual-CMD12` | 10 MHz | ✅ PASS | ✅ PASS | ❌ 首包挂 | ❌ 首包挂 |
| `drv=3` + `manual-CMD12` + `D3_pullup=on` | 2 MHz | — | — | ❌ 第 3 包挂 | — |
| `drv=3` + `manual-CMD12` | 1 MHz | — | ✅ PASS | ✅ PASS | ✅ PASS |
| **`drv=0` + `manual-CMD12` + `D3_pullup=on`** | **2 / 5 / 10 MHz** | — | — | ✅ PASS (0.399 / 3.076 MiB/s) | ✅ PASS (0.836 / 3.685 MiB/s) |
| **`drv=0` + `auto-CMD12` + `D3_pullup=on`** | **10 MHz** | *待补测* | *待补测* | ✅ **PASS (1.466 / 3.072 MiB/s)** | ✅ **PASS (1.999 / 3.689 MiB/s)** |

### 4. 最终根因分析

1. **主因：ESP-IDF 默认最强引脚驱动（`GPIO_DRIVE_CAP_3`）叠加底板 TF 卡电路余量不足**
   - ESP-IDF 默认在 `configure_pin_iomux()` 中将 ESP32-P4 的 `CLK/CMD/D0~D3` 全部设为最强驱动 `GPIO_DRIVE_CAP_3`（`drv=3`）；
   - 对照原理图 `ESP32-P4_DevKit_v1.1.pdf`，TF 卡外围存在以下薄弱点：
     - `VDD33`（`Q1 SI2301` PMOS 后端）仅有一颗 `100 nF` 去耦电容（`C14`），**无大容量储能电容**；
     - 总线上拉电阻 `R13~R18` 为 **`51 kΩ`**（偏弱，推荐 `10 kΩ`）；
     - `SD_CLK`（`GPIO43`）**无串联阻尼电阻**，且 `CLK/CMD/D0~D3/DET` 同时分叉引出到 `JP2` 排针（增加 stub 走线电容）；
   - 在 `drv=3` 下，过陡的边沿会造成过冲/振铃/串扰及同时翻转电流尖峰（电源/地弹），触发写数据阶段的 `DCRC (0x80)`、`HTO` 等错误。
2. **其他排查发现**
   - ESP-IDF 的 `sd_host_slot_set_bus_width()`（`sd_host_sdmmc.c`）在 4/8-bit 模式下**每次事务**都会重新配置 `D3 (GPIO42)`，清掉其内部上拉并把驱动强度重置回 `drv=3`；
   - 在 `drv=3` 触发异常时，硬件 `auto-CMD12` 更易让卡停留在 `RCV (0x800d00)` 并阻塞 5 秒超时（`manual-CMD12` 能干净恢复）；但将驱动力降为 `drv=0` 消除电气根因后，原生 `auto-CMD12` 同样稳定通过且写入速度提高 2.4～3.7 倍；
   - `cclk_always_on=true` 在 `SD01G` 上会导致初始化后的第一条命令立即失败（`0x107` / `0x108`），应保持 `false`。

### 5. 解决办法与验证结果

**软件规避方案（无需改硬件、无需改 ESP-IDF 源码）：**
1. 保持原生 `auto-CMD12` 与 `cclk_always_on=false`；
2. 初始化后将 Slot 0 的 `CLK/CMD/D0~D3`（`GPIO43/44/39~42`）驱动能力降为 **`GPIO_DRIVE_CAP_0`**，并开启 `D3 (GPIO42)` 内部上拉；
3. 在组件 `CMakeLists.txt` 中通过链接参数 `-Wl,--wrap=sd_host_slot_set_bus_width` 拦截该函数，仅在原函数返回成功后恢复 Slot 0 的 `D3 (GPIO42)` 内部上拉和 `GPIO_DRIVE_CAP_0`（不触碰 Slot 1 WiFi/BLE）。

**应用层（USB MSC）8 MiB `O_DIRECT` 写入 + SHA-256 读回校验结果（10 MHz，`auto-CMD12`，`drv=0`）：**
- **TinyUSB（`USB_demo`）**：写 **`2.20 MiB/s`**（3.641 s）/ 读 **`2.96 MiB/s`**（2.699 s）—— ✅ **PASS**
- **CherryUSB（`USB_demo_cherry`）**：写 **`2.19 MiB/s`**（3.653 s）/ 读 **`3.05 MiB/s`**（2.621 s）—— ✅ **PASS**

### 6. 对下一版硬件的改进建议

1. 在 `C14`（`TF1 VDD` ↔ `GND`）并联 `10–22 µF` 陶瓷储能电容，增强写入电流瞬态支撑；
2. 将 `R13–R17` 总线上拉电阻由 `51 kΩ` 调整为 `10 kΩ`；
3. 在 `SD_CLK`（`GPIO43`）靠近主控端串联 `22–33 Ω` 阻尼电阻；
4. 若不需要复用，减少 `CLK/CMD/D0–D3` 分叉引出至 `JP2` 排针的 stub 长度。

---

## 复现工程：硬件与运行

依据原 `USB_demo/components/USB/storage/usb_storage.c`：SD 电源 GPIO4 低有效；SDMMC slot 0，4-bit，CLK 43、CMD 44、D0–D3 39–42、CD 45，内部上拉，10 MHz。请自行核对实际板子和外部上拉。工程没有 USB MSC，也不通过 USB 共享卡；控制台使用 UART 默认配置，需要支持换行的串口终端。

使用与原工程兼容的 ESP-IDF 环境，在本目录执行 `idf.py build`、`idf.py -p <串口> flash monitor`。请先审查代码并确认板级连线。准备已存在 FAT12/16/32 文件系统的测试卡（非 512 字节扇区和 exFAT 被拒绝）；本程序不创建分区或格式化。等待 `sd-test>` 提示符后，输入例如 `test 2 ERASE TEST CARD` 并回车，才会初始化卡、创建文件并测试。可选块数为 1、2、4、8、9、16；无效命令不访问卡。成功后可输入另一组命令；失败后本次启动锁定，不自动重试，需先检查测试卡并复位。输入后不得拔插或让其他设备访问。

交互使用 ESP-IDF `esp_console` REPL，默认主控制台为 UART0，波特率 115200（当前板卡日志显示 GPIO38/37）。务必连接主 UART 对应的串口：若 USB Serial/JTAG 被配置成 secondary console，它只能输出日志，不能接收命令。也可以在 `idf.py menuconfig` 的 `Component config → ESP System Settings → Channel for console output` 中选择 USB Serial/JTAG 作为主控制台，然后重新编译烧录；实际连接方式请以硬件为准。控制台不存储命令历史到 SD 卡。

烧录会覆盖板上现有引导程序、分区表和应用程序；请确认能重新编译并烧录原工程后再操作。默认 Flash 大小按原工程设为 16 MB，请先核对实际硬件。恢复时在原工程目录重新烧录原固件；如板上有其他重要 Flash 数据，先做好相应备份。

每次命令新建独立的 8 MiB 文件，例如 2 扇区为根目录 `SDT02.BIN`、16 扇区为 `SDT16.BIN`；使用 `FA_CREATE_NEW`，同名文件存在时退出，绝不覆盖。旧版本的 `SDTEST.BIN` 不会被新程序修改或删除。每组都需要足够的 8 MiB 连续空闲空间；`f_expand`、sync、簇链逐项验证、close、卸载任一步失败均不进行原始扇区测试。文件保持分配，使用 FatFs 的绝对数据区地址、起始簇及簇大小计算范围，并检查文件系统及卡容量边界。

每次命令只测试指定块数：先连续写，再连续读取校验。为确保每次请求长度相同，9 扇区模式测试 16380 个扇区，文件尾部 4 扇区不使用；其余模式测试全部 16384 个扇区。每组使用独立新文件，因此不保证 LBA 相同。任一读写失败或失配立即停止；错误调用报告整个请求 LBA 范围（具体失败扇区未知）、大小、错误码和总耗时，校验失配报告 LBA、字节偏移、期望/实际值。失败调用耗时包括驱动内部可能进行的错误恢复。

约每秒在一次调用完成后报告进度；如果某次驱动调用阻塞，期间不会打印进度。成功调用统计最小/平均/最大耗时和速度，速度仅计算调用耗时，不计生成及校验时间。读回不等于掉电后数据持久性测试，也不能覆盖整卡。本程序不读取 SDMMC 原始中断/寄存器状态；底层驱动错误日志仍正常输出。

缓冲区使用内部 DMA 内存，并在测试前检查所选传输长度是否可由主机直接使用；不满足则中止，避免驱动因缓冲区不适用而自动拆分请求。内部 DMA 描述符的分段仍由驱动和硬件处理。

## 停止和清理

失败或结束均保留文件，不自动重试或删除。文件创建、分配、关闭可能写入 FAT 元数据；清理阶段的关闭也可能尝试刷出缓存，失败应视为文件系统可能损坏。确认设备停止并断电后取卡，在可信电脑上检查文件系统；确认文件确为本测试生成且不再需要时，再手动删除相应 `SDTxx.BIN`，不要误删同名用户文件。若文件系统受损，按测试卡可丢弃原则处置；不要继续测试有问题的卡。串口日志记录 LBA、错误及速度；重跑同一组前需手动处理上次文件。

当前版本新增了 `clean` 命令（安全模式下仅删除 `0:/SDT{01,02,04,08,09,16}.BIN`，不格式化、不动其他文件），以及简写测试命令 `t <1|2|4|8|9|16>`、`info`、`freq [khz]`、`drv [0|1|2|3]`、`stop [manual|auto]`、`cclk [on|off]`。日志等级当前配置为 `INFO`。
