# ESP32-S31 USB Dongle — Bootloader、SD 卡功能与 ESP-IDF v6.1.1 SDK 问题技术说明文档

> **适用硬件**：`ESP32S31_USB_DONGLE V1.0`（`ESP32-S31NRV16` + 16 MB Octal PSRAM + 8 MB QSPI Flash `P25Q64SH` + USB 2.0 OTG_HS + 4-bit TF 卡槽 + `GPIO3` `SK6812MINI-HS`）  
> **适用工具链**：Windows 本机 ESP-IDF `v6.1.1`（`esp_tinyusb 2.4.0` / `tinyusb 0.21.0~6`）  
> **关联工程目录**：`esp32s31_audio_dev/` 下的 `esp32s31_bootloader`、`esp32s31_usb_card_reader`、`esp32s31_demo_app`（以及后续的 `esp32s31_usb_audio` 等用户程序）  
> **默认 SD 策略**：所有工程默认使用 **3.3V 40 MHz 4-bit（`HS40` → `DS20 4-bit` → `DS20 1-bit`）**，1.8V UHS-I 仅作按需手动测速/评估档位。

---

## 1. 硬件平台与关键电气约束速查

| 子系统 | 引脚 / 器件 | 关键说明 |
| :--- | :--- | :--- |
| **主控与存储** | `ESP32-S31NRV16` + `P25Q64SH` (8 MB) | 双核 RISC-V，片内封装 16 MB 1.8V Octal PSRAM，外挂 8 MB QSPI Flash（DIO 80 MHz） |
| **USB 2.0 OTG_HS** | Pin 44 / 45（USB-A 公头直连） | 高速 480 Mbps；`USB_SERIAL_JTAG` (`GPIO33/34`) 未引出，日常调试与烧录统一走 OTG_HS |
| **TF / MicroSD (Slot 0)** | `CLK=IO25`, `CMD=IO24`, `D0=IO20`, `D1=IO21`, `D2=IO22`, `D3=IO23` | 卡供电 `VDD` 直连 `3V3`；**外部上拉电阻 `R5~R9`（10 kΩ）不焊**，固件必须启用 `SDMMC_SLOT_FLAG_INTERNAL_PULLUP`（片内约 45 kΩ 上拉） |
| **状态灯** | `U5` `SK6812MINI-HS`（GRB）→ `GPIO3` | RMT 驱动，软件限幅 `<= 20%` 亮度，避免 3.3V 瞬态尖峰 |
| **无物理按键 / 救砖** | `GPIO61`（BOOT）上拉 `R10`，焊盘 `R1 (NC)` 到 GND | 仅首次空片装机或极端情况需短接 `R1` 进片内 ROM USBHS 下载；正常使用依靠 Bootloader 四重防变砖 |
| **串口焊盘** | 背面 `UART0` (`GPIO58/59`) | 日常无需飞线；读卡器工程已内置 `RTC_NOINIT` 崩溃捕获，可直接经 USB CDC 读出 `PANIC` 日志 |
| **整机实测功耗** | USB 串联电流表实测 | 3.3V 40 MHz 下 128 MB 连续读写全程峰值仅 **0.08 A（80 mA）**，3.3V 电源余量充足 |

---

## 2. USB IAP Bootloader 详细说明（`esp32s31_bootloader`）

### 2.1 双阶架构与 8 MB Flash 分区表

为了做到**原生兼容任意标准 ESP-IDF 用户程序**（包括后续的 USB 声卡、音频 DSP、蓝牙音频等工程，完全不改链接脚本、直接刷 `idf.py build` 生成的 `.bin`），系统采用「薄定制二阶 Bootloader + 常驻 `factory` USB IAP App + 3 个用户 OTA 槽位」架构：

```text
0x002000 ┌────────────────────────────┐  24 KB   定制二阶 Bootloader (bootloader_start.c)
0x008000 ├────────────────────────────┤   4 KB   分区表 (partitions.csv)
0x009000 ├────────────────────────────┤  20 KB   nvs         (参数存储)
0x00E000 ├────────────────────────────┤   4 KB   boot_flag   (3 秒双插拔防变砖位翻转日志)
0x00F000 ├────────────────────────────┤   8 KB   otadata     (ESP-IDF 双份安全 OTA 切换区)
0x020000 ├────────────────────────────┤ 1024 KB  factory     (常驻 USB IAP Bootloader，硬保护禁擦写)
0x120000 ├────────────────────────────┤ 2048 KB  ota_0       (用户程序槽位 0，如 USB 读卡器)
0x320000 ├────────────────────────────┤ 2048 KB  ota_1       (用户程序槽位 1，如 USB 声卡)
0x520000 ├────────────────────────────┤ 2048 KB  ota_2       (用户程序槽位 2，备用/对比固件)
0x720000 └────────────────────────────┘  896 KB  storage     (无 TF 卡时 MSC/固件库内部 FAT 回退区)
```

> **重要约定**：所有挂靠本 Bootloader 运行的用户工程，必须共用同一份 `partitions.csv`、相同的 RTC 保留区大小（`0x20`）以及 `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`（详见第 3 节）。

### 2.2 无按键 Dongle 四重防变砖机制

启动决策全部在薄二阶 Bootloader（`bootloader_components/main/bootloader_start.c`）与共享模块（`components/s31_iap_shared/s31_iap_boot.c`）中完成，优先级从高到低如下：

1. **第一重（最高优先级）：RTC Retain 内存 Cookie 软跳转（零 Flash 擦写）**
   - 用户程序调用 `s31_iap_reboot_to_loader()` 写入 `S31_RTC_CMD_ENTER_IAP`（Magic `0x53314941` + 反码校验）后执行 `esp_restart()`，二阶 Bootloader 消费后直接启动 `factory` IAP。
   - Factory IAP 启动用户槽位时写入 `S31_RTC_CMD_BOOT_SLOT` + 目标槽号，直达指定 `ota_x`。
2. **第二重：3 秒内连续插拔两次强制进 IAP（`boot_flag @ 0x00E000`）**
   - 利用 NOR Flash 只能 `1 → 0` 单调写位的特性，将 4 KB 划分为 1024 个 32 位日志字（满 1024 次冷上电才擦除一次扇区）：
     - `0xFFFFFFFF` (`UNUSED`) → 冷启动进入用户程序前追加写入 `0xFFFFFF00` (`ARMED`)；
     - 用户程序稳定运行满 3 秒后，`s31_iap_client_start(3000)` 定时器将同一地址原位写为 `0xFFFF0000` (`DISARMED`)；
     - 若上电 3 秒内拔掉重插（或用户程序刚启动就死机/跑飞），下次上电检测到末尾仍是 `ARMED`，二阶 Bootloader 立即将其写为 `0x00000000` (`CONSUMED`) 并**强制进入 `factory` IAP**。
   - 正常使用下（未触发双插拔），冷上电**零延迟直启**当前激活的 `ota_x` 用户程序。
3. **第三重：ESP-IDF 原生 OTA 崩溃自动回滚**
   - 经 IAP 新刷入的固件标记为 `ESP_OTA_IMG_PENDING_VERIFY`。若固件在 `s31_iap_client_start(3000)` 确认有效前发生 `PANIC` / 看门狗重启，二阶 Bootloader 会自动将该槽位标记为无效并回滚到上一个有效分区或 `factory` IAP。
4. **第四重：硬件终极兜底**
   - 若二阶 Bootloader 或分区表本身被损坏，插 USB 前短接焊盘 `R1`（将 `GPIO61` 拉低至 `GND`）即可进入片内 ROM USBHS 下载模式，用 `esptool --no-stub` 重新全片恢复。

### 2.3 Bootloader USB 2.0 HS 复合接口与协议

Factory IAP 枚举为 **`VID 0x1209 / PID 0x31B0`**（高速 480 Mbps 三合一复合设备，Windows 10/11 全免驱）：

| 接口 | 类别 | 端点 (HS 512B) | 功能 |
| :--- | :--- | :--- | :--- |
| **IF0** | Vendor Bulk + **MS OS 2.0 WinUSB** | `EP1 OUT (0x01)` / `EP1 IN (0x81)` | 高速二进制 IAP 协议通道，DeviceInterfaceGUID：`{7E2A91B4-4F62-4C31-A8D5-E31B00000001}` |
| **IF1 / IF2** | CDC-ACM | `EP2 IN` / `EP3 OUT/IN` | 交互式虚拟串口控制台（无需专用上位机也能管理槽位与 TF 卡刷机） |
| **IF3** | USB MSC | `EP4 OUT` / `EP4 IN` | 受控 U 盘模式（优先挂 TF 卡，无卡回退内部 896 KB `storage` FAT 分区；默认归属 MCU 防止与 PC 并发写损坏 FAT） |

#### WinUSB IAP 二进制帧协议（`s31_iap_proto.h`）
- **公共帧头（16 字节，小端）**：`magic[2] = "S3"` | `op`（应答时 `op | 0x80`）| `seq` | `arg0`（请求参数 / 应答状态码 `s31_iap_status_t`）| `arg1`（长度/辅助参数 / 结果值）| `len`（负载字节数，最大 `4096`）| `hdr_flags`。
- **支持的操作码**：
  - `0x01 OP_INFO`：查询运行模式（`FACTORY_IAP=1` / `USER_APP=2`）、Flash/PSRAM 容量、当前槽位、TF/MSC 状态、App 名称与版本；
  - `0x02 OP_SLOT_LIST`：列出 `factory` 与 `ota_0..2` 的偏移、大小、OTA 状态、工程名、版本、构建时间、ELF SHA-256 前缀；
  - `0x03 OP_BEGIN` / `0x04 OP_WRITE` / `0x05 OP_COMMIT`：带完整 **IEEE CRC32 + 可选 SHA-256 + ESP 镜像头校验**的分包写入与提交（`factory` 槽受硬保护返回 `S31_ST_PROTECTED`）；
  - `0x06 OP_SELECT_SLOT` / `0x07 OP_ERASE_SLOT` / `0x08 OP_RUN`：切换默认启动槽、擦除槽位、立即重启进入指定槽；
  - `0x09 OP_LOADER`：请求从用户程序软重启回 `FACTORY_IAP`（**用户程序共享同一 WinUSB GUID 时可实现全自动无感刷机**）；
  - `0x10 OP_TF_LIST` / `0x11 OP_TF_FLASH` / `0x12 OP_MSC_CTRL`：列出 TF 卡 `/fw/*.bin`、离线从卡内刷写到指定 `ota_x`、切换 MSC 归属（PC U 盘 vs MCU 访问）。

### 2.4 Bootloader CDC 控制台命令与 RGB 灯语

#### CDC 命令行（如 `COM72`）
| 命令 | 作用 |
| :--- | :--- |
| `info` / `slots` | 查看芯片、内存、存储后端（`sdmmc_4bit_3v3` 或 `internal_fat`）与各槽位固件摘要 |
| `select <0..2>` / `erase <0..2>` | 切换默认启动槽 / 擦除用户槽 |
| `run [0..2]` | 启动指定（或当前默认）用户槽位 |
| `msc usb` / `msc app` | 将存储介质切换给 PC（U 盘模式拷贝固件）或切回 MCU（供 `tf list / tf flash` 读取） |
| `tf list` / `tf flash <file> <slot>` | 扫描 `/fwstore` 与 `/fwstore/fw` 下的 `.bin`，计算全文件 CRC32 校验后刷入 `ota_<slot>` |
| `reboot` | 软重启保持在 Factory IAP |

#### `GPIO3` SK6812MINI-HS 灯语速查
| 模块 | 灯效 | 含义 |
| :--- | :--- | :--- |
| Bootloader | 彩虹扫色 | 启动初始化中 |
| Bootloader | 暖琥珀色慢呼吸 | 等待 USB 主机枚举 |
| Bootloader | **极光青 ↔ 深蓝慢呼吸** | **Factory IAP 就绪待机** |
| Bootloader | 蓝 → 青白快闪 | 正在通过 USB IAP / TF 卡写入 Flash |
| Bootloader | 翠绿双闪 / 红色双闪 | 操作成功 / 出错 |
| 读卡器 App | 暖琥珀慢呼吸 | 未检测到 TF 卡 |
| 读卡器 App | **青蓝色呼吸** | **3.3V 模式就绪（默认 40 MHz / 20 MHz）** |
| 读卡器 App | 翠绿色呼吸 | 1.8V UHS-I 模式就绪（手动切换后） |
| Demo App | 翠绿 (`ota_0`) / 紫 (`ota_1`) / 暖金 (`ota_2`) | 直观区分当前运行在哪个 OTA 槽位 |

### 2.5 装机与日常刷机常用命令

1. **首次空片装机（或更新 Bootloader 本身时，仅此场景需短接 `R1`）**：
   ```powershell
   # 先用本地封装脚本编译 Bootloader
   powershell -NoProfile -ExecutionPolicy Bypass -File "$env:USERPROFILE\.gemini\config\plugins\embedded-hardware-kit\skills\esp-idf-local\scripts\Invoke-Idf.ps1" -Action build -Project "C:\Users\lishuo\Desktop\Vscode\Embedded\esp-idf\esp32s31_audio_dev\esp32s31_bootloader" -Target esp32s31

   # 短接 R1 插上电脑进入 ROM USBHS 下载模式（假设串口为 COM70），擦除 boot_flag 并烧录 4 个基础镜像
   $py = "C:\Users\lishuo\.codex\toolchains\idf-tools-v6\python_env\idf6.1_py3.12_env\Scripts\python.exe"
   & $py -m esptool --chip esp32s31 -p COM70 --no-stub erase-region 0xE000 0x1000
   Set-Location "C:\Users\lishuo\Desktop\Vscode\Embedded\esp-idf\esp32s31_audio_dev\esp32s31_bootloader\build-esp32s31"
   & $py -m esptool --chip esp32s31 -p COM70 -b 460800 --before default-reset --after hard-reset --no-stub write-flash "@flash_args"
   ```
2. **日常刷写用户程序（完全免拆机、免按键、自动切 IAP 再自动启动）**：
   ```powershell
   # 方式 A：零依赖 Python CLI（实测 470 KB 固件约 32 秒完成写入+CRC32+提交）
   python esp32s31_bootloader\tools\s31_iap_cli.py info
   python esp32s31_bootloader\tools\s31_iap_cli.py slots
   python esp32s31_bootloader\tools\s31_iap_cli.py flash <你的工程>\build-esp32s31\<app>.bin --slot 1 --run
   python esp32s31_bootloader\tools\s31_iap_cli.py run 0
   python esp32s31_bootloader\tools\s31_iap_cli.py loader

   # 方式 B：原生 Windows 图形/命令行单文件工具（支持拖拽 .bin）
   .\esp32s31_bootloader\host\dist\ESP32S31_IAP_Tool.exe
   ```

---

## 3. 新用户程序（如 USB 声卡 / 音频工程）接入 Bootloader 指南

后续开发 `esp32s31_usb_audio`（UAC2 USB 声卡）或其他调试固件时，按以下 3 步配置即可无缝融入多槽位管理与防变砖体系：

### 第 1 步：`CMakeLists.txt` 与 `sdkconfig.defaults` 必配项
- 工程根 `CMakeLists.txt` 加入共享组件路径：
  ```cmake
  set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../esp32s31_bootloader/components")
  ```
- `main/CMakeLists.txt` 的 `REQUIRES` 加入 `s31_iap_shared`、`app_update`。
- `sdkconfig.defaults` 必须与 Bootloader 保持一致的 Flash/分区表/RTC 配置：
  ```ini
  CONFIG_IDF_TARGET="esp32s31"
  CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y
  CONFIG_ESPTOOLPY_FLASHSIZE="8MB"
  CONFIG_ESPTOOLPY_FLASHMODE_DIO=y
  CONFIG_ESPTOOLPY_FLASHFREQ_80M=y

  CONFIG_PARTITION_TABLE_CUSTOM=y
  CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="../esp32s31_bootloader/partitions.csv"
  CONFIG_PARTITION_TABLE_OFFSET=0x8000
  CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y
  CONFIG_BOOTLOADER_RESERVE_RTC_MEM=y
  CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC=y
  CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE=0x20
  CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_IN_CRC=n
  ```

### 第 2 步：`app_main()` 开头加 1 行防变砖确认
```c
#include "s31_iap_boot.h"

void app_main(void)
{
    /* 运行满 3 秒自动取消 OTA 回滚并解除 3 秒双插拔武装 */
    ESP_ERROR_CHECK(s31_iap_client_start(3000));
    /* ... 初始化你的 USB 声卡 / I2S / DSP 任务 ... */
}
```

### 第 3 步：（可选但强烈推荐）给 USB 声卡增加“免插拔一键回 IAP”入口
- **方案 A（最省事）**：即便用户程序完全不实现 WinUSB/CDC 接口，只要在**上电 3 秒内拔插两次 USB**，就能强制进 Bootloader 刷机。
- **方案 B（开发体验最佳）**：在 UAC2 复合描述符里挂一个轻量级 Vendor Bulk 接口（复用同一个 MS OS 2.0 WinUSB GUID `{7E2A91B4-4F62-4C31-A8D5-E31B00000001}`）或 CDC 调试口；收到 `S31_OP_LOADER`（或串口指令 `iap`）时，先卸载 USB 驱动再调用 `s31_iap_reboot_to_loader()`：
  ```c
  tinyusb_driver_uninstall();
  vTaskDelay(pdMS_TO_TICKS(50));
  s31_iap_reboot_to_loader();
  ```
  之后在 PC 上一条 `s31_iap_cli.py flash ... --slot 1 --run` 即可**全程不用手碰板子**完成编译→自动切 IAP→烧录→自动启动新固件。参考模板见 `esp32s31_demo_app/main/demo_main.c` 与 `esp32s31_usb_card_reader/main/usb_reader.c`。

---

## 4. SD 卡子系统与读卡器工程说明（`esp32s31_usb_card_reader`）

### 4.1 为什么默认锁定 **3.3V 40 MHz** 档位？

结合在 #2 板上的全量实测，结论非常明确：
1. **3.3V 40 MHz（`SD_MODE_AUTO` 默认）兼顾速度、零误码与极致兼容性**：
   - 自动按 **`3.3V HS 40 MHz 4-bit → 3.3V DS 20 MHz 4-bit → 3.3V DS 20 MHz 1-bit`** 分级探测：高速 32 GB 卡自动跑 40 MHz，老旧 512 MB 低速卡自动降级 20 MHz，均无需人工干预。
   - **硬件数据超时窗口宽裕**：ESP32-S31 的 24 位 `SDMMC.tmout` 计数器在 40 MHz 下最大可达 **`419.4 ms`**（而在 100 MHz 下会缩短至 **`167.8 ms`**），能从容扛住老卡/高频擦写 FAT 区的内部 ECC 读重试（例如实测 `SD16G` 卡 `LBA 8264` 单扇区读耗时高达 `78.6 ms`、连续读重试超 `168 ms`）。
   - **足够覆盖调试与音频场景**：3.3V 40 MHz 裸 SDIO 读取高达 **17.90 MB/s**，Windows 端到端 USBHS 读卡器读取 **10.13 MB/s**、写入 **7.07~7.98 MB/s**，远高于高码率无损 PCM/DSD 音频录制或日志转储所需带宽（例如 192 kHz / 32-bit 双声道仅需 `1.54 MB/s`）。
2. **1.8V UHS-I 保留为手动按需评估档位**：
   - 板上不焊 `R5~R9` 时，可通过 CDC 输入 `mode sdr50` 手动切到 **1.8V 100 MHz SDR50**（裸 SDIO 最高 **40.36 MB/s**）。
   - 注意 SD 规范规定卡一旦执行 `CMD11` 锁入 1.8V 后，必须给卡断电（重新插拔 USB 或重插卡）才能切回 3.3V。

### 4.2 实测性能与完整性数据汇总（Board #2）

#### A. Windows `D:\` 端到端 USBHS MSC 实测（`FILE_FLAG_NO_BUFFERING | FILE_FLAG_WRITE_THROUGH`）
| SD 卡 | 总线模式 | 测试大小 | 顺序写 | 顺序读 | SHA-256 校验 | USB 峰值电流 |
| :--- | :--- |---:|---:|---:|---|---:|
| 512 MB 低速卡 (`APPSD`) | 3.3V 20 MHz 4-bit | 16 MB | 3.91 MB/s | 6.81 MB/s | **PASS (0 误码)** | — |
| 32 GB 卡 #1 (`SD16G`) | **3.3V 40 MHz 4-bit** | 128 MB | 7.07 MB/s | 9.96 MB/s | **PASS (0 误码)** | **0.08 A** |
| 32 GB 卡 #2 (`SD`，健康新卡) | **3.3V 40 MHz 4-bit** | 64 MB | 3.47 MB/s | 10.52 MB/s | **PASS (0 误码)** | — |
| 32 GB 卡 #2 (`SD`，健康新卡) | **1.8V 100 MHz SDR50** | **64 MB** | **9.24 MB/s** | **15.13 MB/s** | **PASS (0 误码)** | — |

#### B. ESP32-S31 裸 SDIO 全频段扫频（32 GB 卡健康区，内部 SRAM vs 16 MB Octal PSRAM DMA）
| 档位命令 | 电压 / 实际时钟 | 4 KB | 16 KB | 32 KB | 64 KB | **128 KB (SRAM)** | **128 KB (PSRAM)** |
| :--- | :--- |---:|---:|---:|---:|---:|---:|
| `ds20` (512 MB 卡) | 3.3V / 20.0 MHz | 5.64 | 8.14 | 8.78 | 9.15 | **9.34 MB/s** | **9.33 MB/s** |
| **`hs40`（默认）** | **3.3V / 40.0 MHz** | 4.86 | 11.14 | 14.78 | 16.74 | **17.89 MB/s** | **17.90 MB/s** |
| `sdr12` | 1.8V / 25.0 MHz | 4.09 | 8.08 | 9.97 | 10.91 | **11.45 MB/s** | **11.46 MB/s** |
| `uhs40` | 1.8V / 40.0 MHz | 4.76 | 10.96 | 14.61 | 16.61 | **17.83 MB/s** | **17.84 MB/s** |
| `sdr25` | 1.8V / 44.4 MHz | 4.50 | 11.04 | 15.32 | 17.87 | **19.44 MB/s** | **19.45 MB/s** |
| `uhs80` | 1.8V / 80.0 MHz | 5.44 | 15.43 | 23.61 | 29.20 | **33.11 MB/s** | **33.15 MB/s** |
| `sdr50` | 1.8V / 100.0 MHz | 5.82 | 17.25 | 27.57 | 35.00 | **40.36 MB/s** | **40.31 MB/s** |

> **关键发现**：ESP32-S31 片内 16 MB Octal PSRAM 直接作为 SDMMC DMA 缓冲时，**几乎零性能损耗**（`40.31 vs 40.36 MB/s`、`17.90 vs 17.89 MB/s`），非常适合后续音频工程直接在 PSRAM 开大环形缓冲录放。

### 4.3 读卡器工程 CDC 调试命令速查（`VID 0x1209 / PID 0x31B2`）

| 命令 | 说明 |
| :--- | :--- |
| `info` | 显示 USB 速率（HS 480M/FS 12M）、当前槽位、上次复位原因、SD 卡容量/位宽/频率/电压；若发生过崩溃会自动附带 `RTC_NOINIT` 崩溃日志 |
| `bench [MB]` / `bench_sram [MB]` / `bench_psram [MB]` | 无损裸 SDIO 读速扫频（4/16/32/64/128 KB），自动先卸载 MSC、测完再重新挂回 |
| `bench_rw [MB]` | 安全写速测试：先将卡尾 256 KB 备份至 PSRAM，测 32/64 KB 突发写速后原样写回并做 CRC32 完整性校验 |
| `rsec <lba> [cnt] [reps]` | 精准单扇区/连续区间读延迟诊断，输出总速率、最大单次耗时、触发最大延迟的 LBA 与数据 CRC32（定位慢块/坏块利器） |
| `rtest` | 快速读取 MBR（`LBA 0`）、打印分区表起止 LBA，并连续跑 20 次 `CMD18` 验证总线健康 |
| `mode <auto\|hs40\|ds20\|1bit\|sdr12\|uhs40\|sdr25\|uhs60\|uhs80\|sdr50> [noattach]` | 手动切换速率/电压档位；加 `noattach` 仅初始化 SD 不挂 Windows MSC |
| `diag` / `diag2` | 引脚浮空/上拉/下拉电平体检（用于排查 TF 卡座虚焊，如之前抓出 #1 板 `DAT0` 虚焊）及深度寄存器转储 |
| `paniclog [clear]` | 读取或清除 `RTC_NOINIT`（LP RAM）里截获的上一次 `PANIC` 崩溃详情与 RISC-V 异常帧 |
| `eject` / `mount` / `reprobe` | 弹出/挂载 Windows 盘符，或热插拔换卡后重新探测 |
| `iap` / `loader` | 安全卸载 MSC 与 USB PHY 后一键软重启回 Factory IAP |

---

## 5. ESP-IDF v6.1.1（ESP32-S31）SDK 已知问题与工程规避清单

> **原则**：不直接修改本机 `C:\Users\lishuo\.codex\toolchains\esp-idf-v6.1.1` 源码目录，所有规避措施均封装在项目自身代码中（目前 `esp32s31_usb_card_reader/main/sd_card_mgr.c` 与 `esp32s31_bootloader/main/tf_firmware.c` 均已完成同步）。今后任何新工程若要使用 ESP32-S31 的 SDMMC，**必须照搬以下第 1~4 条规避措施**。

### 问题 1（严重 — 必现 PANIC）：SDMMC DMA 描述符 ISR 重填环下标取模 Bug
- **IDF 源码位置**：`components/esp_driver_sdmmc/src/sd_trans_sdmmc.c` 第 127、133 行；`include/esp_private/sd_host_private.h` 第 55 行。
- **根因**：
  - 驱动默认仅分配 `SD_HOST_SDMMC_DMA_DESC_CNT = 4` 个 DMA 描述符（每段最大 `4092 B`，总计 `16,368 B`）。
  - 一旦单次 SD 读写超过 `16 KB`（如 TinyUSB MSC 的 32 KB FIFO、FatFS 大簇读写或 32/64/128 KB 测速），中断 ISR 会调用 `sd_host_fill_dma_descriptors(slot, free_desc)` 续填描述符。
  - 该函数内误写为 `((next + 1) % num_desc)`（即对本次空闲个数 `free_desc` 取模，而非对总描述符数 `slot->ctlr->dma_desc_num` 取模），当 `free_desc < dma_desc_num` 时下标瞬间错位，覆盖仍在 DMA 传输中的描述符，直接触发 `assert(!desc->owned_by_idmac)` 导致 **`Reset: PANIC (4)` 重启**。
- **工程规避方案**（`main/CMakeLists.txt` 需在 `REQUIRES` 中添加 `esp_mm`）：
  在 `sdmmc_host_init_slot()` 之后、`sdmmc_card_init()` 之前，将控制器的 `dma_desc_num` 扩容到 **64 个（单次覆盖 `261,888 B > 256 KB`）**，令所有 `<= 256 KB` 的读写一次性填完，完全绕开有 Bug 的 ISR 重填分支：
  ```c
  #include "esp_private/sd_host_private.h"
  extern sd_host_slot_handle_t sdmmc_get_slot_handle(int slot_id);

  sd_host_slot_handle_t slot_hdl = sdmmc_get_slot_handle(host.slot);
  if (slot_hdl) {
      sd_host_sdmmc_slot_t *slot_ctx = __containerof(slot_hdl, sd_host_sdmmc_slot_t, drv);
      sd_host_sdmmc_ctlr_t *ctlr = slot_ctx->ctlr;
      if (ctlr && ctlr->dma_desc_num < 64) {
          sdmmc_desc_t *big_desc = heap_caps_calloc(64, sizeof(sdmmc_desc_t), SD_HOST_SDMMC_DMA_ALLOC_CAPS);
          if (big_desc) {
              free(ctlr->dma_desc);
              ctlr->dma_desc = big_desc;
              ctlr->dma_desc_num = 64;
          }
      }
  }
  ```

### 问题 2（严重 — 瞬断 PSRAM 导致芯片重启）：释放片上 LDO 1 会关闭 16 MB Octal PSRAM 供电
- **IDF 源码位置**：`components/esp_hal_pmu/esp32s31/include/hal/ldo_ll.h` 第 160~169 行。
- **根因**：
  - ESP32-S31 上 `ldo_chan_id = 1` 映射到底层 `ldo_unit = 0`，而 `ldo_ll_enable(0, enable)` 的实现是直接操作 **`PMU.psram_cfg.psram_xpd = enable`**！
  - 在开启了 `CONFIG_SPIRAM=y`（16 MB 片内 1.8V Octal PSRAM）的工程中，如果按传统 ESP32-P4 例程调用 `sd_pwr_ctrl_new_on_chip_ldo()`，一旦探测失败或重新初始化调用 `sd_pwr_ctrl_del_on_chip_ldo()`，就会把 `psram_xpd` 置 `0`，**瞬间切断 PSRAM 电源导致系统崩溃重启**。
- **工程规避方案**：
  - **绝对不要**在开启 PSRAM 的 ESP32-S31 工程中调用 `sd_pwr_ctrl_new_on_chip_ldo` / `sd_pwr_ctrl_del_on_chip_ldo`。
  - 始终保持 `host.pwr_ctrl_handle = NULL` 并调用 `sdmmc_ll_switch_io_power_control_src(SDMMC_LL_IO_POWER_CONTROL_SRC_INTERNAL)`；3.3V 模式下 IO 域保持 3.3V，1.8V UHS-I 模式下硬件会在 `CMD11` 时通过 `PMU.vdd_sdio_cfg` 自动复用已由系统开启并校准好的 1.8V PSRAM LDO。

### 问题 3（中 — 降频失灵）：`sdmmc_ll_set_clock_div()` 的 `reg_sdio_hs_mode` 粘滞不清零
- **IDF 源码位置**：`components/esp_hal_sd/esp32s31/include/hal/sdmmc_ll.h` 第 285~299 行。
- **根因**：
  - 当分频因子 `div == 1`（例如尝试 SDR104）时，函数将 `HP_SYS_CLKRST.sdio_host_ctrl0.reg_sdio_hs_mode = 1`；但之后回退到 `div > 1`（如 100/40/20 MHz 或 400 kHz 探测时钟）时，`if (div > 1)` 分支**忘记把 `reg_sdio_hs_mode` 清回 `0`**，导致后续所有低速模式时钟相位错乱、无法识别卡。
- **工程规避方案**：
  - 每次 `sdmmc_host_init()` 之前显式清零：
    ```c
    #include "soc/hp_sys_clkrst_struct.h"
    HP_SYS_CLKRST.sdio_host_ctrl0.reg_sdio_hs_mode = 0;
    ```

### 问题 4（中 — 超时窗口短且超时后总线锁死）：24 位 `SDMMC.tmout` 过短 + 超时未发 `CMD12` 触发 `HLE`
- **IDF 源码位置**：
  - `components/esp_driver_sdmmc/src/sd_host_sdmmc.c` 第 634~636 行（默认仅按 `data_timeout_ms = 100` 写入 `SDMMC.tmout`）；
  - `components/sdmmc/sdmmc_cmd.c` 第 740~750 行（多块读 `CMD18` 发生 `DTO` 超时后未发送 `CMD12 STOP_TRANSMISSION`）。
- **现象与根因**：
  - `SDMMC.tmout.data_timeout` 为 24 位卡时钟计数器，最大值 `0xFFFFFF`：40 MHz 下上限 **419.4 ms**，100 MHz 下上限仅 **167.8 ms**；默认 100 ms 更短。
  - 若 SD 卡局部存在老化慢块（如实测 `SD16G` 卡 `LBA 8264` ECC 重试 > 168 ms），一旦触发 `DTO`（`0x107`），卡仍停留在 `DATA` 态（`R1 = 0x00000b00`），而驱动未发 `CMD12` 复位状态机，随后发出的命令会收到 `0x00400b00`（`ILLEGAL_COMMAND`）甚至触发主机 `HLE (0x00001000)` 硬件命令寄存器锁死。
- **工程规避方案**：
  1. 默认工作在 **3.3V 40 MHz**，并在 `sdmmc_card_init()` 之后显式将硬件超时拉满到最大 `0xFFFFFF`（419.4 ms）：
     ```c
     sdmmc_ll_set_data_timeout(&SDMMC, 0xFFFFFFu);
     ```
  2. 若应用层遇到超时错误，建议通过重新 `deinit + init` 恢复状态机，避免在卡滞留 `DATA` 态时继续下发命令。

### 问题 5（轻 — API 限制与芯片支持边界）：
1. **50 MHz 仅限 DDR50**（`components/sdmmc/sdmmc_common.c:399-401`）：`sdmmc_fix_host_flags()` 硬性规定 `max_freq_khz == 50000` 时必须带 `SDMMC_HOST_FLAG_DDR`，否则报 `DDR is not selected`。若测试 1.8V SDR25，需传入 `48000 kHz`（实得 44.4 MHz）。
2. **ESP32-S31 UHS-I 支持范围**：当前 ESP-IDF v6.1.1 中 ESP32-S31 仅启用了 `SDMMC_LL_SDR50_SUPPORTED = 1`（最高 100 MHz SDR50）；`SDR104` 与 `DDR50` 宏尚未开启。
3. **非整除频率每次事务重配时钟**（`components/esp_driver_sdmmc/src/sd_trans_sdmmc.c:505`）：当目标频率 `freq_hz/1000` 与 `real_freq_khz` 不相等时（如 `48000` vs `44444`），每次读写前都会重新执行一次 `sd_host_slot_set_card_clk()`（并把 `tmout` 重置回 100 ms）。**选 40 MHz (`40000`) 或 20 MHz (`20000`) 恰好能被 160 MHz 时钟源整除，完全不触发此分支**，这也是推荐默认使用 **3.3V 40 MHz** 的又一工程原因！
4. **`esp_tinyusb 2.4.0` Kconfig 提示**：`sdkconfig.defaults` 中的 `CONFIG_TINYUSB_TASK_PRIORITY` 在 `esp_tinyusb 2.4.0` 已不再作为独立 Kconfig 符号存在（编译时仅打一行无害 `NOTE`，不影响构建）。

---

## 6. 实用排错与后续操作备忘

- **把更新后的 Bootloader 刷进板子（可选）**：
  - 本次已将 `3.3V 40 MHz + 内部上拉 + 64 DMA 描述符` 补丁同步进 `esp32s31_bootloader/main/tf_firmware.c`。
  - 注意：`factory` 分区在 USB IAP 中受写保护（防刷坏变砖），因此日常无需重刷 Bootloader；只有当你需要**在 Bootloader 模式下不焊 `R5~R9` 读取 TF 卡里的 `.bin` 离线刷机**时，才需要短接一次 `R1` 用 `esptool` 更新 `factory`（`0x20000`）。
- **无 UART0 飞线抓取崩溃日志的方法**：
  - 参考 `esp32s31_usb_card_reader/main/panic_capture.c`（利用链接参数 `-Wl,--wrap=esp_panic_handler` 将异常帧和 `panic_print_*` 文本写入 `RTC_NOINIT_ATTR` LP RAM 缓冲），重启后通过 USB CDC 即可零飞线读出完整 `PANIC` 原因与寄存器地址；后续写 USB 声卡驱动时也可直接复用该组件排查音频中断或 DMA 崩溃。
- **常见快速排错**：
  - **插拔板子没进用户程序而是进了极光青呼吸灯（Bootloader）**：检查是否 3 秒内插拔了两次，或用户程序未在 3 秒内调用 `s31_iap_client_start(3000)` 导致触发防变砖保护；运行 `s31_iap_cli.py slots` 可一目了然看到各槽位状态。
  - **换卡后识别不到**：确认新卡未物理损坏；在读卡器串口执行 `diag` 可检查 `GPIO20~25` 的浮空/上拉/下拉电平，快速区分是卡问题还是 TF 卡座虚焊。
