# ESP32-S31 USB IAP Bootloader & Multi-Slot Firmware Manager

专为 **`ESP32S31_USB_DONGLE V1.0`**（`ESP32-S31NRV16` + 16 MB Octal PSRAM + 8 MB QSPI Flash `P25Q64SH` + USB 2.0 OTG_HS + 4-bit 3.3 V TF 卡槽 + `GPIO3` `SK6812MINI-HS`）设计的 **ESP-IDF v6.1.1 原生 USB IAP Bootloader 与多槽位固件管理器**。

## 核心特性

- **原生兼容任意标准 ESP-IDF 用户程序**：采用「薄定制二阶 Bootloader (`0x2000`, 22.5 KB) + 常驻 `factory` USB IAP App (`0x20000`, 1 MB) + 3 个 2 MB 用户槽位 (`ota_0/1/2`)」，用户程序无需改链接脚本，任意 `idf.py build` 生成的 `.bin` 均可直接下载、校验、切换与运行。
- **USB 2.0 OTG_HS (480 Mbps) 免驱三合一复合设备**（`VID 0x1209 / PID 0x31B0`）：
  - **IF0（高速 IAP 通道）**：Vendor Bulk（HS 512 B）+ **MS OS 2.0 描述符自动绑定 WinUSB**（Windows 10/11 免装驱动，`GUID {7E2A91B4-4F62-4C31-A8D5-E31B00000001}`）。
  - **IF1/2（CDC-ACM 控制台）**：免驱虚拟串口交互命令行（`help / info / slots / select / erase / run / tf list / tf flash / msc usb|app / reboot`）。
  - **IF3（受控 MSC + 4-bit 3.3 V TF 卡固件库）**：优先挂载 4-bit SDMMC Slot 0（`GPIO20~25`，严格保持 3.3 V 不开 1.8 V LDO），无卡时自动回退到内部 `storage` FAT 分区；支持从 `/fw/*.bin` 离线刷入目标槽位，并可通过命令切换 PC U 盘模式与 MCU 访问模式。
- **无物理按键 Dongle 四重防变砖**：
  1. **零延迟直启**：正常上电秒进当前激活的 `ota_x` 用户程序。
  2. **APP 软指令一键回 IAP**：用户程序调用 `s31_iap_reboot_to_loader()` 写 RTC Cookie + `boot_flag` 后软复位回 `factory`。
  3. **ESP-IDF OTA 崩溃自动回滚**：新刷固件处于 `PENDING_VERIFY`，若崩溃未调用 `s31_iap_client_start(3000)` 确认有效，下次重启自动回退。
  4. **3 秒内连续插拔两次强制进 IAP**：利用 4 KB `boot_flag` 分区 NOR Flash 单调位翻转日志（1024 次冷启动才擦除一次），冷上电 3 秒内拔掉重插即强进 `factory` IAP（终极兜底仍支持短接 `R1` 将 `GPIO61` 拉低进片内 ROM USBHS 下载）。

## 8 MB Flash 分区表（`partitions.csv`）

| 分区 | Type/SubType | 偏移 | 大小 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| *(bootloader)* | — | `0x002000` | 24 KB | 定制二阶 Bootloader |
| *(part table)* | — | `0x008000` | 4 KB | 分区表 |
| `nvs` | `data/nvs` | `0x009000` | 20 KB | 参数存储 |
| `boot_flag` | `data/0x40` | `0x00E000` | 4 KB | 3 秒连续插拔防变砖位翻转日志 |
| `otadata` | `data/ota` | `0x00F000` | 8 KB | ESP-IDF 双份安全 OTA 切换元数据 |
| `factory` | `app/factory` | `0x020000` | 1024 KB | 常驻 USB IAP Bootloader（IAP 硬保护不可擦写） |
| `ota_0` | `app/ota_0` | `0x120000` | 2048 KB | 用户程序槽位 0 |
| `ota_1` | `app/ota_1` | `0x320000` | 2048 KB | 用户程序槽位 1 |
| `ota_2` | `app/ota_2` | `0x520000` | 2048 KB | 用户程序槽位 2 |
| `storage` | `data/fat` | `0x720000` | 896 KB | 无 TF 卡时的内置 FAT/MSC 回退区 |

## 首次装机（仅首次需短接 `R1` 进 ROM USBHS 下载）

1. 插上电脑前短接 `R1`（`GPIO61` 拉低至 `GND`），插入 PC USB-A 口后松开 `R1`，系统会枚举出 ESP32-S31 ROM USB-CDC 串口（如 `COMxx`）。
2. 在 `build-esp32s31` 目录执行一次初装烧录（写入二阶 Bootloader + 分区表 + `otadata` + `factory`）：
   ```powershell
   python -m esptool --chip esp32s31 -p COMxx -b 460800 --before default-reset --after hard-reset --no-stub write-flash "@flash_args"
   ```
3. 重新上电后即进入 `ESP32-S31 USB IAP Bootloader`（极光青呼吸灯），之后日常开发全部通过 USB 免拆机刷写用户程序。

## 上位机与日常刷机

- **原生 Windows 单文件图形/命令行工具**：直接双击 `host\dist\ESP32S31_IAP_Tool.exe`（支持拖拽 `.bin`、多槽位管理与一键切 IAP/MSC），或命令行调用：
  ```powershell
  .\host\dist\ESP32S31_IAP_Tool.exe --info
  .\host\dist\ESP32S31_IAP_Tool.exe --slots
  .\host\dist\ESP32S31_IAP_Tool.exe --flash ..\esp32s31_demo_app\build-esp32s31\esp32s31_demo_app.bin --slot 0 --run
  .\host\dist\ESP32S31_IAP_Tool.exe --loader
  ```
- **零依赖 Python CLI**：
  ```powershell
  python tools\s31_iap_cli.py info
  python tools\s31_iap_cli.py slots
  python tools\s31_iap_cli.py flash ..\esp32s31_demo_app\build-esp32s31\esp32s31_demo_app.bin --slot 0 --run
  python tools\s31_iap_cli.py msc usb
  ```

## 用户程序如何接入（仅 1 行代码）

1. 在用户工程 `CMakeLists.txt` 加入：`set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../esp32s31_bootloader/components")`
2. 在用户 `main/CMakeLists.txt` 的 `REQUIRES` 中加入 `s31_iap_shared`，并在 `app_main()` 开头调用：
   ```c
   #include "s31_iap_boot.h"
   s31_iap_client_start(3000); /* 稳定运行 3 秒后自动确认 OTA 有效并解除双插拔武装 */
   ```
3. 需要软件一键回 Bootloader 时，先停掉自身 USB PHY，再调用 `s31_iap_reboot_to_loader();`（参考同级工程 `..\esp32s31_demo_app\main\demo_main.c`）。
