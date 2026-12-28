# ESP32-S31 Dual-Mode Hi-Res Bluetooth Audio Dongle (TX / RX / IAP)

English | [简体中文](README_CN.md)

**Open-source, single-chip ESP32-S31 USB-C Hi-Res Bluetooth Audio Dongle firmware featuring Classic A2DP + BLE Audio (LE Audio TWS) dual-mode operation, a complete 9-codec encoder/decoder suite up to 96 kHz / 24-bit, a real-time 9-module Cytomic TPT-SVF floating-point DSP engine, and a driverless WinUSB IAP bootloader.**

> **Quick Try on Your Own ESP32-S31 Module:** This repository is currently a **firmware-only project**. Simply flash the prebuilt firmware (or build from source) onto any ESP32-S31 module / development board with USB OTG High-Speed (8 MB Flash + 16 MB PSRAM) to immediately evaluate the full USB Bluetooth Audio Dongle experience. *(Dedicated open-source hardware PCB v2.0 is currently in prototyping and will be released separately.)*
>
> **Companion Windows Desktop Control App:** [ESP32S31-Audio-Studio](https://github.com/lishuo4096/ESP32S31-Audio-Studio) (real-time visual DSP rack, codec/bitrate control, LE Audio toggle, battery tray icon, and one-click firmware updater).

---

## ✨ Core Features

### 1. Dual-Mode Bluetooth Audio (Classic A2DP + BLE Audio 5.2 TWS)
- **Full 9-Codec Suite (TX Source & RX Sink)** — All Bluedroid extensions (`7-SEP` simultaneous registration, CTKD RPA/NVS fixes, zero-Role-Switch hybrid reconnect) are isolated in project-local `bluedroid_patch/` without touching global ESP-IDF v6.1.1 SDK sources:
  - **LDAC**: 44.1 / 48 / 96 kHz, 24-bit, live switchable HQ (990k/909k) / SQ (660k) / MQ (330k)
  - **LHDC-V5**: 44.1 / 48 / 96 kHz, 24-bit, live switchable 256k / 320k / 400k / 500k / 900k / 1000k / ABR (`auto`), standard 20 ms framing
  - **aptX HD / aptX / aptX LL**: 44.1 / 48 kHz (24-bit for aptX HD)
  - **AAC-LC (FDK-AAC)**: 44.1 / 48 kHz, **live hot-switchable 24–320 kbps CBR/VBR + `force` override** (breaks headset nominal SEP bitrate cap while staying L2CAP MTU-safe)
  - **SBC / SBC-XQ**: Custom Bitpool (2–76), Joint Stereo & Dual-Channel XQ (~600 kbps)
  - **BLE Audio (LE Audio 5.2)**: Standard **LC3** (48 kHz, 7.5/10 ms) & **LC3plus-HR** (48 / 96 kHz 24-bit, 5/10 ms, up to 480 kbps)
- **True Wireless Stereo (TWS) 2-CIS Coordinator (TX) & Dual-Mode Android BAP Server (RX)**
  - TX supports simultaneous **dual BLE ACL + unified 2-CIS CIG** (`FL`/`FR` synchronized to `0.000 ms` L-R skew), CSIS/SIRK/RSI & NVS-cached sibling auto-pairing, and bidirectional **BLE VCP** volume sync (verified on commercial TWS earbuds including Redmi Buds 5 Pro & Redmi Buds 8 Pro).
  - RX implements full BR/EDR Secure Connections + **CTKD** + `PACS / ASCS / CAS / TMAS / VCS` with 30–50 ms fast Extended Advertising — Android phones display the native **"LE Audio" toggle immediately** upon pairing.
- **Commercial Headset Compatibility Engineering**
  - Bidirectional **AVRCP 1.6 Absolute Volume ↔ Windows 11 UAC2 FU2** with an empirically measured 15-point inverse logarithmic curve (fixing the notorious "5% volume is deafening" issue on Windows Bluetooth dongles) + 0 dB digital passthrough + anti-blast startup volume guard.
  - AVRCP → USB **HID Consumer Control** media key passthrough (Play/Pause, Next, Prev, Volume).
  - Headset battery reporting via **BLE GATT BAS (`0x180F`/`0x2A19`)** priority with passive **HFP AG** (`AT+XAPL`/`AT+IPHONEACCEV`/`AT+BIEV`/`AT+CSRBAT`) fallback.
  - NVS 8-device memory with CoD icon classification & persisted `cap_mask` (safe codec switching even when headsets reconnect as AVDTP Initiator reporting only 1 SEP).

### 2. Modular Floating-Point Audio DSP V2.3 Engine (TX & RX Shared)
Runs in IRAM on Core 0 scalar RV32F (`avg ~91–152 us @ 96 kHz` per 1 ms block; `master_enable=0` guarantees bit-perfect 0-overhead passthrough):
- **Up to 8 freely reorderable & duplicatable effect slots** across **9 studio-grade modules**:
  1. **10-Band Parametric EQ (`S31_MOD_PEQ`)**: **Cytomic TPT-SVF** across all 8 filter types (Peak, LowShelf, HighShelf, LPF, HPF, BPF, Notch, AllPass) — zero float32 low-frequency quantization noise at 96 kHz and zipper-free live sweeps.
  2. **Waves MaxxBass-Style Virtual Bass (`S31_MOD_VBASS`)**: Pre-HPF mono sub-bass extraction → 2nd-order TPT-SVF LPF → **envelope-normalized non-linear harmonic generator** (2nd/3rd/4th harmonics with compressed envelope leveling) → 2nd-order TPT-SVF bandpass `[1.15·fc .. 3.8·fc]` + optional dry subsonic protection HPF.
  3. **Volume-Linked ISO-226 Dynamic Loudness (`S31_MOD_LOUDNESS`)**: Real-time playback volume feedback from USB FU2 / AVRCP / BLE VCP dynamically drives zipper-free TPT-SVF low/high shelves.
  4. **Multi-Band DRC (`S31_MOD_DRC`)**: Full-band, 2-Band, or 3-Band with **Butterworth 12 dB/oct** or **Linkwitz-Riley 24 dB/oct** (with TPT-SVF allpass phase alignment), per-band Pregain/Threshold/Ratio/Attack/Release/Knee/Makeup.
  5. **True-RMS Soft-Knee Compressor (`S31_MOD_COMP`)**: Zero-`sqrtf` exact RMS detector with 3rd-order minimax `log2/exp2` (`< 0.006 dB` accuracy).
  6. **1.5 ms True Lookahead Peak Limiter (`S31_MOD_LIMITER`)**: Compact 2.6 KB static delay pool (`144 samples @ 96 kHz`) + peak-hold window + smooth lookahead attack ramp -> **0.00 dB overshoot**.
  7. **BS2B Headphone Crossfeed (`S31_MOD_CROSSFEED`)**
  8. **Harmonic Exciter (`S31_MOD_EXCITER`)** (Tube Even / Tape Odd / High-Freq Air)
  9. **Gain / L-R Balance / M-S Stereo Width / Mono Fold / Polarity (`S31_MOD_GAIN`)**
- **Click-Free NVS Flash Save**: Smooth 8 ms fade-out → silence hold during SPI flash cache lock → 15 ms fade-in prevents crackles on both A2DP and 10 ms BLE ISO streams.

### 3. Audiophile USB Audio Pipeline & Dual-Core Architecture
- **USB High-Speed 480 Mbps Composite Device** (`VID 0x303A`, `PID 0x7001` TX / `PID 0x7002` RX, unique chip-UID serial):
  - **TX**: UAC2 Playback (44.1 / 48 / 88.2 / 96 kHz, 16/24/32-bit, Async Feedback) + UAC2 Mic (48 kHz) + HID Consumer + CDC-ACM CLI + MS OS 2.0 WinUSB Bulk Control.
  - **RX**: UAC2 True Async IN Capture (44.1 / 48 / 88.2 / 96 kHz, 24-bit, ±1500 ppm PI clock tracking — bypasses ASRC completely on matched rates) + CDC-ACM CLI + WinUSB Bulk Control.
- **Two-Stage Hybrid High-Precision Resampler (TX)**:
  - Stage 1: **71-tap Half-Band Kaiser FIR** (`β=9.5`, ±0.0011 dB passband, −96.6 dB stopband, 18 symmetric FMAs/ch).
  - Stage 2: **64-phase × 24-tap Kaiser Polyphase FIR** (`β=8.2`, 6.1 KB table) + linear phase interpolation with single bulk ring pull per frame.
- **360 MHz Zero-Overvolt CPLL Overclock + 40 MHz USB Suspend Low-Power**:
  - Verified stable at `360 MHz` (`HP_DBIAS=28`, die 48–54 °C), Core 0 handles BT stack + USB + DSP, Core 1 handles Audio Codec exclusively.
  - Automatic **40 MHz XTAL low-power + RGB LED off** upon USB Suspend (no SOF), waking back to 360 MHz in 2 us on resume — no unplugging required.
- **Driverless Factory USB IAP Bootloader (`VID 0x1209 / PID 0x31B0`)**:
  - 8 MB Flash with **dual 3 MB OTA slots (`ota_0` / `ota_1`)**, double-plug anti-brick recovery, `RTC_NOINIT` panic crash capture (`paniclog`), and software entry into ROM USB download mode (`romdl`).

---

## 📊 Real-Music Dual-End CPU & DSP Load Benchmark (360 MHz, Full DSP ON)

Measured live on TX ↔ RX loopback playing real dense rock music (*Escape Plan — 10,000 Sorrows*, WASAPI Exclusive 24-bit, **both TX & RX running full DSP V2.3 simultaneously**: 10-band active Cytomic TPT-SVF PEQ + Waves MaxxBass + Harmonic Exciter + 1.5 ms Lookahead Limiter):

| Codec (Heaviest Mode) | Rate / Bitrate | TX Core 0 / Core 1 | TX Codec / DSP (1 ms) | RX Core 0 / Core 1 | RX Codec | Die Temp (TX / RX) |
|---|---|---:|---:|---:|---:|---:|
| **LDAC HQ** | 96 kHz / 990 kbps | `65.8% / 61.3%` | `0.72 ms` / `0.36 ms` | `25.5% / 20.0%` | `0.35 ms` | `53.2 / 46.5 °C` |
| **LHDC-V5 HQ** | 96 kHz / 900 kbps | `65.6% / 62.6%` | `2.61 ms` / `0.27 ms` | `28.9% / 39.9%` | `1.36 ms` | `56.2 / 47.5 °C` |
| **AAC-LC CBR (Force)** | 48 kHz / 320 kbps | `30.2% / 44.3%` | `7.93 ms` / `0.10 ms` | `12.5% / 48.5%` | `9.30 ms` | `52.2 / 46.5 °C` |
| **BLE LC3 (2 CIS)** | 48 kHz / 192 kbps | `35.5% / 42.5%` | `3.00 ms` / `0.10 ms` | `21.4% / 18.6%` | `1.02 ms` | `47.2 / 42.5 °C` |
| **BLE LC3plus-HR (2 CIS)** | 96 kHz / 400 kbps | `51.4% / 53.0%` | `3.73 ms` / `0.22 ms` | `22.0% / 17.2%*` | `1.21 ms*` | `50.2 / 44.5 °C` |

> **Architecture Note:** On TX, Core 0 handles the BT stack + USB Audio + DSP V2.3 while Core 1 runs the audio encoder exclusively, leaving **34%–70% dual-core headroom** even at 96 kHz with full DSP active (`0` TX drops / `0` RX decode errors across LDAC, LHDC-V5, AAC, and BLE LC3).  
> `*` On RX, `BLE LC3plus-HR 96 kHz` decodes in `1.21 ms` (`17.2%` Core 1) when its decoder stack stays in internal SRAM; with full dual-mode + DSP buffers simultaneously active on RX, the 96 kHz decoder stack spills to PSRAM (optimization planned for next release). Full audio quality measurements are archived in [docs/REAL_MUSIC_CODEC_BENCHMARK.md](docs/REAL_MUSIC_CODEC_BENCHMARK.md).

---

## 📁 Repository Layout

```text
ESP32S31-BT-Audio-Dongle/
├── esp32s31_a2dp_ble_tx/      # TX Transmitter firmware (USB Audio -> Classic A2DP / BLE Audio TWS + DSP)
├── esp32s31_a2dp_ble_rx/      # RX Receiver firmware (Classic A2DP / BLE Audio Server -> USB Async Capture + DSP)
├── esp32s31_bootloader/       # Factory WinUSB IAP Bootloader v1.1.0 (dual 3 MB OTA slots) + tools/s31_iap_cli.py
├── lib/codec/                 # Self-contained third-party codec sources (incl. local LHDC/LDAC decoder patches)
│   ├── fdk-aac/               # AAC-LC encoder & decoder
│   ├── libldac/ & libldacdec/ # LDAC encoder & 24-bit float decoder
│   ├── LHDC-V5-Encoder/ & LHDC-V5-Decoder/
│   ├── libopenaptx/           # aptX / aptX HD / aptX LL
│   ├── liblc3/                # BLE Audio LC3 & LC3plus-HR
│   └── libsbc/                # SBC / SBC-XQ
└── docs/
    ├── DEV_DEBUG_LOG.md       # Complete engineering & compatibility troubleshooting log ([PRE-001]..[FIXED/OPEN])
    ├── REAL_MUSIC_CODEC_BENCHMARK.md
    ├── SERIAL_CLI_COMMANDS.md # Full USB CDC CLI command manual
    ├── ESP32S31_BOOTLOADER_SDMMC_SDK_GUIDE.md
    └── 硬件情况说明.md         # Hardware pinout & board notes
```

---

## 🛠️ Build & Flash Guide

### Prerequisites
- **ESP-IDF v6.1.1+** with `esp32s31` target support (`idf.py --list-targets` includes `esp32s31`).
- Any **ESP32-S31 module / dev board** with 8 MB Flash, 16 MB PSRAM, and USB OTG High-Speed port (status RGB LED is optional). Flash the firmware directly to quickly evaluate the USB Audio Dongle on your own ESP32-S31 board.

### Build Firmware
```bash
# 1. Build TX Firmware
cd esp32s31_a2dp_ble_tx
idf.py -B build-esp32s31 set-target esp32s31
idf.py -B build-esp32s31 build

# 2. Build RX Firmware
cd ../esp32s31_a2dp_ble_rx
idf.py -B build-esp32s31 set-target esp32s31
idf.py -B build-esp32s31 build

# 3. (Initial bring-up only) Build Factory IAP Bootloader
cd ../esp32s31_bootloader
idf.py -B build-esp32s31 set-target esp32s31
idf.py -B build-esp32s31 build
```

### Driverless USB IAP Flashing (After Bootloader Installed)
You can flash prebuilt `.bin` images from [Releases](https://github.com/lishuo4096/ESP32S31-BT-Audio-Dongle/releases) directly inside **[ESP32-S31 Audio Studio](https://github.com/lishuo4096/ESP32S31-Audio-Studio)** (Settings → Firmware Update), or via CLI:

```bash
# Reboot running TX (0x7001) or RX (0x7002) into Factory IAP (0x31B0)
python esp32s31_bootloader/tools/s31_iap_cli.py --pid 0x7001 loader

# Flash TX (or RX) binary into 3 MB ota_0 slot and boot immediately
python esp32s31_bootloader/tools/s31_iap_cli.py --pid 0x31B0 flash --slot 0 --run esp32s31_a2dp_ble_tx.bin
```

> **Note:** Never put two ESP32-S31 boards into `0x31B0` Factory IAP mode simultaneously during CLI flashing.

---

## 📜 Licenses & Third-Party Acknowledgments

- Firmware application code, Bluedroid patches, DSP V2.3 engine, and Factory IAP Bootloader are licensed under the [MIT License](LICENSE).
- Third-party codec libraries in `lib/codec/` retain their respective upstream open-source licenses (`LICENSE` / `COPYING` preserved in each directory):
  - [libldac](https://github.com/wdv4758h/libldac) (Apache-2.0) · [libldacdec](https://github.com/hegdi/libldacdec) (MIT)
  - [fdk-aac](https://github.com/mstorsjo/fdk-aac) (Fraunhofer FDK-AAC) · [liblc3](https://github.com/google/liblc3) (Apache-2.0)
  - [libopenaptx](https://github.com/pali/libopenaptx) (LGPL-2.1) · [libsbc](https://github.com/google/libsbc) (LGPL-2.1)
  - [LHDC-V5-Encoder](https://github.com/WillyBilly06/LHDC-V5-Encoder) · [LHDC-V5-Decoder](https://github.com/WillyBilly06/LHDC-V5-Decoder)
