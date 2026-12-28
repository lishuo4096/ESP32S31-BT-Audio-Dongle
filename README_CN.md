# ESP32-S31 双模全编解码高清蓝牙音频适配器（TX / RX / IAP 固件）

[English](README.md) | 简体中文

**基于单颗 ESP32-S31（双核 RISC-V + 16 MB PSRAM + USB HS 480M）的开源高清蓝牙音频 Dongle 固件：集成经典蓝牙 A2DP + BLE Audio（LE Audio TWS 双耳立体声）双模协议栈、最高 96 kHz / 24-bit 全 9 种编解码收发套件、9 模块 Cytomic TPT-SVF 浮点 DSP V2.3 引擎以及免拆 WinUSB IAP 引导程序。**

> **配套 Windows 原生桌面控制上位机：** [ESP32S31-Audio-Studio](https://github.com/lishuo4096/ESP32S31-Audio-Studio)（实时可视化 DSP 调音台、全编码/码率精调、LE Audio 双模一键开关、托盘电量监控与一键免拆升级，缩入托盘仅占 ~3.5 MB 内存）。

<p align="center">
  <img src="docs/PCB实拍.jpg" alt="ESP32-S31 USB Audio Dongle 硬件实拍" width="680"/>
</p>

---

## ✨ 核心亮点

### 1. 经典蓝牙 A2DP + BLE Audio 5.2 双模全编解码
- **全 9 种音频编解码器（TX 发射端 + RX 接收端双向闭环）**——全部 Bluedroid 栈扩展（7-SEP 共存、CTKD 跨传输密钥修补、零 Role Switch 混合回连引擎）均隔离在工程局部 `bluedroid_patch/` 内，**零侵入全局 ESP-IDF v6.1.1 SDK**：
  - **LDAC**：44.1 / 48 / 96 kHz · 24-bit，支持在线热切 HQ（990k / 909k）/ SQ（660k）/ MQ（330k）
  - **LHDC-V5**：44.1 / 48 / 96 kHz · 24-bit，支持 256k / 320k / 400k / 500k / 900k / 1000k / ABR（`auto`）实时切换，标准 20 ms 帧节奏
  - **aptX HD / aptX / aptX LL**：44.1 / 48 kHz（aptX HD 支持 24-bit）
  - **AAC-LC（FDK-AAC）**：44.1 / 48 kHz，支持类 *Alternative A2DP Driver* 的 **24–320 kbps 任意码率 CBR/VBR 热切换 + `force` 突破耳机 SEP 标称码率上限**（带 L2CAP MTU 自动保护）
  - **SBC / SBC-XQ**：自定义 Bitpool（2–76），支持 Joint Stereo 与 Dual-Channel XQ（~600 kbps）
  - **BLE Audio（LE Audio 5.2）**：标准 **LC3**（48 kHz，7.5 / 10 ms）与 **LC3plus-HR**（48 / 96 kHz · 24-bit，5 / 10 ms，最高 480 kbps）
- **真无线（TWS）2-CIS 协调器（TX）与安卓秒出开关双模接收端（RX）**
  - TX 支持 **双 BLE ACL + 统一 2-CIS CIG** 同步双耳推流（基于 `sdu_ref_time` 锚点对齐，实测左右耳偏移 **`0.000 ms`**），支持 CSIS/SIRK/RSI 自动寻副耳 + NVS 副耳缓存极速二次建链 + 双向 **BLE VCP** 音量同步（已在 Redmi Buds 5 Pro / Buds 8 Pro 等商业 TWS 耳机实测双耳立体声）。
  - RX 实现完整 BR/EDR Secure Connections + **CTKD** + `PACS / ASCS / CAS / TMAS / VCS` 与 30–50 ms 快速扩展广播，安卓手机连接后**秒出原生「低功耗蓝牙音频」开关**。
- **商业耳机深度兼容工程**
  - **AVRCP 1.6 双向绝对音量 ↔ Windows 11 UAC2 FU2**：基于实测 Windows 11 15 点 `IAudioEndpointVolume` 对数曲线建立反映射表，彻底解决商业蓝牙适配器普遍存在的“系统音量 5% 就震耳欲聋”畸变，且蓝牙链路保持 **0 dB 满幅数字透传** + 建流初期防大音量冲击保护。
  - **AVRCP → USB HID 媒体键透传**（播放/暂停、切歌、音量）。
  - **耳机电量读取**：优先走 **BLE GATT BAS（`0x180F`/`0x2A19`）**，不支持时自动降级至被动 **HFP AG**（解析 `AT+XAPL`/`AT+IPHONEACCEV`/`AT+BIEV`/`AT+CSRBAT`，永不开 SCO 降音质）。
  - **NVS 8 设备记忆列表**：支持 CoD 设备类别识别与持久化编码能力掩码 `cap_mask`（即便耳机主动回连仅报 1 个 SEP 也能安全切编码）。

### 2. 模块化浮点音频 DSP V2.3 引擎（TX & RX 共用）
运行在 Core 0 纯标量 RV32F（`IRAM_ATTR` 块级流水，96 kHz 典型耗时仅 **`91–152 us / 1 ms`**；关闭总开关时零开销位精确直通）：
- 最多 **8 个可自由拖拽排序与多实例复制的槽位**，内置 **9 大专业音频模块**：
  1. **10 段参数均衡（`S31_MOD_PEQ`）**：全系升级 **Cytomic TPT-SVF**（8 种滤波形态，支持多 PEQ 块叠加至 20+ 段），消除 float32 在 96 kHz 低频段的极点量化底噪与实时拖参拉链噪。
  2. **Waves MaxxBass 风格心理声学虚拟低音（`S31_MOD_VBASS`）**：在干声次声波 HPF 之前提取完整超低频 → 2 阶 TPT-SVF LPF → **包络归一化非线性谐波发生器**（小音量不丢低频、大动态不轰头，按自然泛音比例合成 2/3/4 次谐波）→ 2 阶 TPT-SVF 带通 `[1.15·fc .. 3.8·fc]` 滤除直流、基频与 400 Hz 以上浑浊杂音。
  3. **真实音量联动 ISO-226 动态等响度（`S31_MOD_LOUDNESS`）**：实时接收 Windows FU2 / AVRCP / BLE VCP 播放音量反馈，小音量夜间听音平滑抬升 95 Hz / 9.5 kHz 搁架、大音量自动回落平直。
  4. **多段分频 DRC（`S31_MOD_DRC`）**：全频 / 2 分频 / 3 分频，支持 **Butterworth 12 dB/oct** 与 **Linkwitz-Riley 24 dB/oct**（3 段内置 TPT-SVF 全通相位对齐）。
  5. **True-RMS 软拐点压缩器（`S31_MOD_COMP`）**：零 `sqrtf()` 真均方根检波 + 3 阶 minimax `log2/exp2`（`< 0.006 dB` 精度）。
  6. **1.5 ms 真前瞻峰值限幅器（`S31_MOD_LIMITER`）**：仅占 2.6 KB DRAM 的静态前瞻延迟池（`144 samples @ 96 kHz`）+ 峰值保持窗 + 平滑前瞻起音，实现 **0.00 dB 零过冲**。
  7. **BS2B 耳机自然交叉馈送（`S31_MOD_CROSSFEED`）**
  8. **谐波激励器（`S31_MOD_EXCITER`）**（电子管偶次 / 磁带奇次 / 高频空气感）
  9. **增益 / 左右平衡 / M-S 立体声宽度 / 单声道合并 / 反相（`S31_MOD_GAIN`）**
- **无爆音保存到 Flash**：执行 `nvs_commit()` 前后自动 8 ms 淡出 → 静音保持 → 15 ms 淡入，消除 SPI Flash 写锁导致的破音且不断链。

### 3. 发烧级 USB 音频管线与双核架构
- **USB 2.0 High-Speed 480 Mbps 复合设备**（乐鑫 `VID 0x303A`，TX `PID 0x7001` / RX `PID 0x7002`，按芯片 UID 自动派发唯一序列号）：
  - **TX**：UAC2 播放（44.1 / 48 / 88.2 / 96 kHz，16/24/32-bit 异步反馈）+ UAC2 麦克风（48 kHz）+ HID 媒体键 + CDC-ACM 命令行 + MS OS 2.0 免驱 WinUSB 控制通道。
  - **RX**：UAC2 **真异步 IN 采集**（44.1 / 48 / 88.2 / 96 kHz · 24-bit，±1500 ppm PI 闭环变长包，同采样率彻底旁路 ASRC）+ CDC-ACM 命令行 + WinUSB 控制通道。
- **两级混合高精度重采样（TX）**：
  - Stage 1：**71-tap Half-Band Kaiser FIR**（`β=9.5`，通带 ±0.0011 dB，阻带 −96.6 dB，每声道仅 18 次对称 FMA）；
  - Stage 2：**64 相位 × 24-tap Kaiser 多相 FIR**（`β=8.2`，表仅 6.1 KB）+ 相位线性插值，AAC 编码下 Core 1 占用直降 24%。
- **360 MHz 零加压稳超频 + 40 MHz 无 SOF 自动熄灯低功耗**：
  - 原厂电压 `HP_DBIAS=28` 实测稳跑 **360 MHz**（Core 0 负责蓝牙栈 + USB + DSP，Core 1 专职编解码，满载结温 48–54 ℃）；
  - 主机停发 USB SOF 时自动关闭 RGB 灯效并无毛刺切至 **XTAL 40 MHz**，唤醒 2 us 内瞬时恢复 360 MHz，免插拔。
- **免拆 Factory WinUSB IAP 引导程序（`VID 0x1209 / PID 0x31B0`）**：
  - 8 MB Flash 划出 **双 3 MB OTA 大槽位（`ota_0` / `ota_1`）**，支持双插防砖恢复、`RTC_NOINIT` 崩溃现场捕获（`paniclog`）与软件直进原厂 ROM USB 下载模式（`romdl`）。

---

## 📊 真实音乐端到端回环实测（TX → RX，360 MHz）

基于真实摇滚曲目高潮段（逃跑计划《一万次悲伤》1:43–2:26，WASAPI Exclusive 24-bit 实录，完整评测见 [docs/REAL_MUSIC_CODEC_BENCHMARK.md](docs/REAL_MUSIC_CODEC_BENCHMARK.md)）：

| 编码模式 | 采样率 / 码率 | 综合听感评分 | AW Bark-LSD | 左右声道偏移 | RX 错误 / 断音 |
|---|---|---:|---:|---:|---:|
| **LHDC-V5 HQ** | 96 kHz / 900 kbps | **100.0** | 0.00 dB | 0.000 ms | 0 / 0 |
| **LHDC-V5 SQ** | 48 kHz / 500 kbps | **99.9** | 0.02 dB | 0.000 ms | 0 / 0 |
| **BLE LC3plus-HR (2 CIS)** | 96 kHz / 400 kbps (24-bit) | **99.6** | 0.04 dB | **0.000 ms** | 0 / 0 |
| **LDAC HQ** | 48 kHz / 909 kbps | **98.6** | 0.11 dB | 0.000 ms | 0 / 0 |
| **aptX HD** | 48 kHz / 576 kbps (24-bit) | **98.6** | 0.12 dB | 0.000 ms | 0 / 0 |
| **BLE LC3 (2 CIS)** | 48 kHz / 192 kbps | **98.4** | 0.14 dB | **0.000 ms** | 0 / 0 |
| **AAC-LC CBR** | 48 kHz / 320 kbps | **98.3** | 0.14 dB | 0.000 ms | 0 / 0 |
| **SBC-XQ (Dual-Ch)** | 48 kHz / ~600 kbps | **98.2** | 0.15 dB | 0.000 ms | 0 / 0 |
| **LDAC HQ** | 96 kHz / 990 kbps | **96.9** | 0.21 dB | 0.000 ms | 0 / 0 |

---

## 📁 仓库结构

```text
ESP32S31-BT-Audio-Dongle/
├── esp32s31_a2dp_ble_tx/      # TX 发射端固件（USB 音频 -> Classic A2DP / BLE Audio TWS + DSP V2.3）
├── esp32s31_a2dp_ble_rx/      # RX 接收端固件（Classic A2DP / BLE Audio 服务端 -> USB 真异步采集 + DSP V2.3）
├── esp32s31_bootloader/       # Factory WinUSB IAP 引导程序 v1.1.0（双 3 MB OTA 槽位）+ tools/s31_iap_cli.py
├── lib/codec/                 # 自包含第三方编解码源码（保留本地 LHDC/LDAC 解码补丁）
│   ├── fdk-aac/               # AAC-LC 编解码器
│   ├── libldac/ & libldacdec/ # LDAC 编码器与 24-bit 浮点解码器
│   ├── LHDC-V5-Encoder/ & LHDC-V5-Decoder/
│   ├── libopenaptx/           # aptX / aptX HD / aptX LL
│   ├── liblc3/                # BLE Audio LC3 与 LC3plus-HR
│   └── libsbc/                # SBC / SBC-XQ
└── docs/
    ├── DEV_DEBUG_LOG.md       # 完整开发与兼容性踩坑归档（含早期 [PRE-001]~[PRE-014] 及全部 [FIXED/OPEN]）
    ├── REAL_MUSIC_CODEC_BENCHMARK.md
    ├── SERIAL_CLI_COMMANDS.md # 完整串口 CLI 命令手册
    ├── ESP32S31_BOOTLOADER_SDMMC_SDK_GUIDE.md
    └── 硬件情况说明.md         # 硬件引脚与板卡说明
```

---

## 🛠️ 编译与烧录

### 环境要求
- **ESP-IDF v6.1.1+**（支持 `esp32s31` 目标，TinyUSB 与 `led_strip` 由 ESP-IDF Component Manager 自动拉取）。
- 硬件平台：ESP32-S31 + 8 MB Flash + 16 MB PSRAM + USB HS PHY + SK6812/WS2812 指示灯（详见 [docs/硬件情况说明.md](docs/硬件情况说明.md)）。

### 编译固件
```bash
# 1. 编译 TX 固件
cd esp32s31_a2dp_ble_tx
idf.py -B build-esp32s31 set-target esp32s31
idf.py -B build-esp32s31 build

# 2. 编译 RX 固件
cd ../esp32s31_a2dp_ble_rx
idf.py -B build-esp32s31 set-target esp32s31
idf.py -B build-esp32s31 build

# 3. （仅首次裸板刷机需要）编译 Factory IAP Bootloader
cd ../esp32s31_bootloader
idf.py -B build-esp32s31 set-target esp32s31
idf.py -B build-esp32s31 build
```

### 免拆 USB IAP 刷写固件
可直接从 [Releases](https://github.com/lishuo4096/ESP32S31-BT-Audio-Dongle/releases) 下载预编译 `.bin`，在 **[ESP32-S31 Audio Studio](https://github.com/lishuo4096/ESP32S31-Audio-Studio)** 的「系统设置 → 固件升级」中一键刷写，或通过命令行刷写：

```bash
# 让运行中的 TX (0x7001) 或 RX (0x7002) 软重启进入 Factory IAP (0x31B0)
python esp32s31_bootloader/tools/s31_iap_cli.py --pid 0x7001 loader

# 写入 3 MB ota_0 槽位并立即启动
python esp32s31_bootloader/tools/s31_iap_cli.py --pid 0x31B0 flash --slot 0 --run esp32s31_a2dp_ble_tx.bin
```

> **提示**：使用 CLI 烧录时请勿让两块 ESP32-S31 同时处于 `0x31B0` IAP 模式。

---

## 📜 开源协议与致谢

- 本项目自研固件代码、Bluedroid 局部补丁、DSP V2.3 引擎及 Factory IAP Bootloader 采用 [MIT License](LICENSE) 开源。
- `lib/codec/` 下的第三方编解码库均完整保留各自上游开源协议（`LICENSE` / `COPYING`）：
  - [libldac](https://github.com/wdv4758h/libldac) (Apache-2.0) · [libldacdec](https://github.com/hegdi/libldacdec) (MIT)
  - [fdk-aac](https://github.com/mstorsjo/fdk-aac) (Fraunhofer FDK-AAC) · [liblc3](https://github.com/google/liblc3) (Apache-2.0)
  - [libopenaptx](https://github.com/pali/libopenaptx) (LGPL-2.1) · [libsbc](https://github.com/google/libsbc) (LGPL-2.1)
  - [LHDC-V5-Encoder](https://github.com/WillyBilly06/LHDC-V5-Encoder) · [LHDC-V5-Decoder](https://github.com/WillyBilly06/LHDC-V5-Decoder)
