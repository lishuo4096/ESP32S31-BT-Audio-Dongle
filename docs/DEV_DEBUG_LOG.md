# ESP32-S31 USB Audio Dongle 开发与长期调试日志

> 维护范围：`esp32s31_a2dp_ble_tx`（TX，`VID 0x303A / PID 0x7001`，原 `0x31B4`）、`esp32s31_a2dp_ble_rx`（RX，`VID 0x303A / PID 0x7002`，原 `0x31B6`）、`esp32s31_bootloader`（`VID 0x1209 / PID 0x31B0` WinUSB IAP）、`esp32s31_host_app`（Windows 原生 WebView2 上位机）。  
> 约束：所有 Bluedroid 栈补丁均隔离在工程 `components/bt_ldac*_ext/bluedroid_patch/` 下，不修改全局 ESP-IDF SDK 源码；烧录时严禁两块板同时进入 `0x31B0` IAP 模式。

---

## 零、早期开发与底层兼容性踩坑档案（2026-12-15 ~ 2026-12-21，建档前回溯）

> 本节纯记录 `DEV_DEBUG_LOG.md` 建档前（硬件 Bring-up → UAC2 声卡 → 7 编码 Classic A2DP → 360 MHz 超频 → BLE Audio 5.2 双模阶段）已踩过并彻底解决的底层硬件、协议栈与兼容性坑位，防止后续重构或移植再次踩坑。

### [PRE-001] RISC-V GCC 默认无符号 `char` 导致 `libldac` 负值查找表静默出错
- **现象**：将 `libldac` 首次引入 ESP32-S31（RISC-V）编译时，`gaa_nlnn_shift_ldac` 等负值查表触发 `-Werror=type-limits`（若强行屏蔽告警会在运行时产生错误的比特分配与严重失真）。
- **根因**：RISC-V ABI 默认 `char` 为 `unsigned char`，而 Sony `libldac` 源码隐式假定 `char` 有符号。
- **避坑**：在 `codec_ldac` 组件的 `CMakeLists.txt` 必须显式添加 `-fsigned-char`。

### [PRE-002] Bluedroid 厂商私有编码 RTP Payload Type 溢出 7 位范围
- **现象**：工程内扩展 `ESP_A2D_MCT_NON_A2DP (0xFF)`（LDAC / LHDC-V5 / aptX 系列）时，发包 RTP 头异常导致对端无法解包。
- **根因**：ESP-IDF 原生 `bta_av_aact.c` 构造 RTP PT 时写死 `0x60 | p_scb->codec_type`，当 `codec_type = 0xFF` 时结果 `0xFF` 覆盖了 RTP Marker 位（bit 7）。
- **避坑**：在工程局部补丁 `bta_av_aact.c` 中将动态 Payload Type 钳位至合法 7 位范围（`96..127`）。

### [PRE-003] Bluedroid 外部编码默认仅支持 3 个 SEP，无法 7 编码共存
- **现象**：默认 `BT_A2DP_SEP_NUM_MAX = 3` 仅能同时注册 LDAC / AAC / SBC，加入 LHDC-V5 / aptX-HD / aptX / aptX-LL 时注册报错或结构溢出。
- **避坑**：在不修改全局 ESP-IDF 源码的前提下，于工程局部 `bt_ldac*_ext` 补丁注入 `AVDT_NUM_SEPS=7`、`BTA_AV_MAX_SEPS=7`、`AVDT_NUM_TC_TBL=10`、`AVDT_CODEC_SIZE=20`，实现 7 编码同时注册与在线热切。

### [PRE-004] 硬件射频排查经验（A/B 换板 + 100% 官方例程对照）
- **现象**：首块开发板刷入 TX 固件后 `scan 10` 始终返回 `0 devices cached`，直连 1MORE 与 Omni Audio Station 均超时。
- **定位**：构建 100% ESP-IDF 官方 `a2dp_sink_stream`（零自定义补丁）固件，在两块硬件板卡上做 A/B 对照，瞬间排除软件栈问题并锁定第一块板子的 2.4 GHz 射频硬件焊点/匹配故障；修复两块板后双板均可满速收发。

### [PRE-005] Windows 44.1 kHz 10 ms 整周期单点掉零 Pop 音（TinyUSB HS 流控与阈值截断）
- **现象**：双板直连录回波形在 44.1 kHz 下偶发规律 Pop 音（48 kHz 下较少），掉零毛刺精确落在 `xx.xx0 s`（Windows 音频引擎 10 ms 周期）且正弦波未丢帧。
- **根因**：
  1. 开启 `CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL=1` 在 Windows UAC2 44.1 kHz 非整数帧/ms 节奏下引入周期性单点掉零；
  2. TinyUSB HS `FIFO_COUNT` 整数除法 `((max_value - nominal) / fifo_threshold / 8)` 在 `fifo_threshold > 2048` 时于 44.1 kHz 下截断为 `0`，造成微帧丢包。
- **避坑**：关闭 `CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL`，并将 OUT SW FIFO 阈值控制在 `<= 2048 B`（目标水位 `1728 B`），彻底消除 44.1/48 kHz Pop 音。

### [PRE-006] RX 侧 FDK-AAC `TT_MP4_RAW` 包尾残留字节导致跨包爆音与零段
- **现象**：RX 接收 AAC-LC 时出现规律爆音（`peak=32613`）与零段，而 LDAC/SBC 正常。
- **根因**：Bluedroid 剥离 A2DP LATM 头后包尾可能残留字节对齐填充，FDK-AAC 在 `TT_MP4_RAW` 模式下会把残余字节带入下一包导致比特流偏移错位。
- **避坑**：在 `audio_decoder_pipeline.c` 每包解码前后显式调用 `AAC_TPDEC_CLEAR_BUFFER` 清空内部比特流缓存。

### [PRE-007] 线性插值 ASRC 成为端到端 THD+N 瓶颈，改 UAC2 真异步 IN 端点直通
- **现象**：早期 TX/RX 均使用线性插值 ASRC，实测端到端 LDAC 96 kHz HQ 仅 −72 dBc @ 1 kHz、−30.6 dBc @ 15 kHz，且高频混叠明显。
- **修复**：`libldacdec` 扩展 24/32-bit 浮点直出 `ldacDecodeS32()`；RX 改为标准 **UAC2 Async IN** 端点，同采样率完全旁路 ASRC，由 PI 闭环（±1500 ppm）动态发送 `N-1 / N / N+1` 帧对齐蓝牙时钟；端到端 THD+N 跃升 +28 至 +72 dB（LDAC 48k HQ 达 `-106.5 dBc`，aptX-HD 达 `-103.0 dBc`，频偏归零）。

### [PRE-008] ESP32-S31 USB HS ISR 中严禁使用 FPU 浮点指令
- **现象**：RX 在跨采样率 Catmull-Rom 插值中引入 `float` 运算，启动录音瞬间触发 `Abort: ERROR: Coprocessors must not be used in ISRs!` 重启。
- **避坑**：ESP-IDF RISC-V 中断上下文默认不保存 FPU 寄存器上下文；所有在 USB OTGHS ISR 内运行的音频搬运/插值回调必须使用纯整数（`int32_t / int64_t`）实现。

### [PRE-009] `uxTaskGetSystemState()` 与 `portENTER_CRITICAL` 4 ms 忙等导致 USB 微断/卡死
- **现象**：
  1. `cpu_prof` 后台任务每 1 s 调用 `uxTaskGetSystemState()`（FreeRTOS SMP 跨核挂起调度器），在录音波形中制造精确 1.000 s 间隔的微断毛刺（后续在上位机轮询阶段演变为 100 bpm Pop）；
  2. `cpu_oc_measure_mhz()` 在关中断临界区内忙等 4 ms，屏蔽 Core 0 上 2 级优先级的 USB OTGHS 中断达 32 个微帧，直接卡死 TinyUSB 端点。
- **避坑**：高频轮询 CPU 负载一律改用无锁 `vTaskGetInfo(IDLE0/1, pdFALSE, eReady)`（耗时 `< 0.5 us`）；测频严禁关中断忙等，改为仅在起止读取 `mcycle` 与 `esp_timer_get_time()` 差值。

### [PRE-010] `uac2_cli` 任务栈溢出与 360 MHz 零加压稳定超频验证
- **现象**：早期加入浮点 `%.1f` 格式化与双核任务快照后，320 MHz 默认主频下执行 `cpu` 触发 `RTC_NOINIT` 栈保护溢出 16 字节（`6144 B` 栈见底）；扩大至 `8192 B` 根除。
- **超频与射频底噪结论**：ESP32-S31 CPLL 在原厂默认电压（`HP_DBIAS=28`）下零加压稳跑 **360 MHz**（`MEM=180 / SYS=120 / APB=60 MHz`），双板全编码实测零丢包、零崩溃，片内结温 48–54 ℃；实测 400 MHz 对比 360 MHz 未见 LNA 射频底噪抬升，综合散热与余量固化 360 MHz 为默认主频。

### [PRE-011] Windows 11 UAC2 FU2 ↔ AVRCP 绝对音量对数映射畸变（“音量 5% 即震耳”）
- **现象**：开启 UAC2 Feature Unit（`-63.5..0 dB`）与 AVRCP 绝对音量（`0..127`）1:1 线性映射后，商业耳机（1MORE / GX60 等）舒适听音位全挤在 Windows 音量 5%~10% 区间（实测 5% 即对应 `-47.5 dB -> 32/127`，与 QCC5181 商业 Dongle 同病）。
- **根因**：Windows `IAudioEndpointVolume` 对 UAC2 dB 范围自动套用了非线性感知对数曲线。
- **修复**：实测本机 Windows 11 15 点 `IAudioEndpointVolume` 曲线并建立分段逆映射表（`bt_a2dp_avrc_vol_to_q8` / `bt_a2dp_q8_to_avrc_vol`），使 Windows 0–100% 滑块与耳机听感音量恢复自然线性，同时保持蓝牙 0 dB 数字满幅透传。

### [PRE-012] `liblc3` 任务栈放 PSRAM 导致解码暴慢 14.5× 与双模音频流并发冲突
- **现象**：BLE Audio 初版跑通时，RX 的 `ble_lc3_rx` 单任务吃掉 **94.6% Core 1**（`9.62 ms / 10 ms`），同时波形每秒出现 ~86 次跳变与持续 PLC。
- **根因**：
  1. `ble_lc3_rx` 任务栈分配在外部 PSRAM，导致 `liblc3` 栈上 MDCT/FFT 数组疯狂 Cache Miss；将 64 KB 环形缓冲迁往 PSRAM、把 `ble_lc3_rx` 栈迁回内部 SRAM 后，单帧解码耗时瞬间从 **`9.62 ms` 暴降至 `0.66 ms`**（LC3plus-HR 96k 仅 `1.21 ms`）；
  2. RX 自动回连 Classic A2DP 后，BLE Audio 与 Classic LDAC 同时往单一 UAC2 Capture 环写入；加入 TX/RX 双向音频流互斥仲裁后零跳变。

### [PRE-013] 商业耳机（1MORE / Buds 5 Pro）L2CAP 拥塞（`queue overflow: 28`）与 `ACLU_TX_BUF_NB` 不足
- **现象**：初版双模 TX 连自研 RX 满速正常，但连真实商业耳机时即便 357 kbps SBC 也持续刷 `BT_L2CAP: l2cab is_cong_cback_context` 与 `audio tx queue overflow: 28`，实际吞吐被卡死在 ~180 kbps。
- **根因**：BR/EDR `CONFIG_BT_CTRL_BR_EDR_ACLU_TX_BUF_NB` 默认缓冲过小，叠加商业耳机切 Slave 角色时的轮询延迟，触发 L2CAP 持续反压。
- **修复**：将 `CONFIG_BT_CTRL_BR_EDR_ACLU_TX_BUF_NB` 扩至 `10`，并确保高码率链路以 Master 角色运行，拥塞彻底归零。

### [PRE-014] 48 kHz LDAC HQ 比 96 kHz LDAC HQ 更高 CPU 占用的原因记录
- **现象**：实测 `LDAC 48 kHz HQ (909 kbps)` 的编码 CPU 消耗略高于 `LDAC 96 kHz HQ (990 kbps)`。
- **机理**：`libldac` 在 48 kHz 下帧长 128 样本（`2.67 ms`），96 kHz 下帧长 256 样本（同样 `2.67 ms`，每秒均为 375 帧），但 48 kHz 档位单样本比特预算翻倍且高频子带能量分布更密集，触发更多轮次的比特分配与熵编码迭代，属 `libldac` 算法固有特性而非异常。

---

## 一、当前固件基线状态（2026-12-28 v1.0 Release）

| 模块 | 状态 | 关键能力 / 参数 |
|---|---|---|
| **Bootloader / IAP** | 稳定冻结 | 8 MB Flash，双 3 MB OTA 槽位（`ota_0` / `ota_1`），支持免拆 WinUSB IAP 升级与 `RTC_NOINIT` 崩溃现场保存（`paniclog`） |
| **主频与供电** | 稳定 | `CPLL = 360 MHz`（`MEM=180 / SYS=120 / APB=60 MHz`, `dbias=28`），真实摇滚满载实测芯片温度 TX 48–54 ℃ / RX 45–49 ℃ |
| **RX 固件 (`0x31B6`)** | **✅ 已合入全项修复并烧录 `ota_0`** (`2,510,656 B`, CRC32 `0x5EB00DBE`) | UAC2 96 kHz/24-bit 线路采集；Classic A2DP 全编码 + 自动回连；双模 SC + CTKD + LE Audio BAP Server；已修复 `[OPEN-014/015]`、`[FEAT-002]`（`volmode`），以及本轮根除 `[OPEN-018/019]`（`bta_av_co_sync_cur_codec` 在 `open/start` 同步 `codec_cfg` + `decode_lhdcv5_packet` 2 字节头精确解析）与 `[OPEN-020]`（BLE 2-CIS 改用 `info->ts` 时间戳配对） |
| **TX 固件 (`0x31B4`)** | **✅ 已合入「常开可连接 + 高码率按需 Master 弹回」混合模式 + 建流防爆音 + Core 0 DSP 并烧录 `ota_0`** (`2,517,776 B`, CRC32 `0xA334BA86`) | 全编码（LDAC / LHDC-V5 / aptX-HD/aptX/aptX-LL / AAC 24–320k CBR/VBR / SBC-XQ / BLE LC3 & LC3plus-HR）；彻底绕开 S31 预览版控制器 Role Switch 双缺陷（零 Role Switch）并兼顾秒级回连体验：默认 `ESP_BT_CONNECTABLE`（GX60/H1i 等中低码率 AAC/SBC 耳机实测 1~2 秒秒连即播零弹回），仅在 LDAC/LHDC 高码率耳机以 `role=SLAVE` 连入时自动触发按需 Master 接管（临时关 `CONNECTABLE` 防碰撞 + `600 ms` 优雅拆 Slave ACL + `2.5 s` 短超时 4 次重试）；建流防爆音已双耳机实测通过；TWS 双耳立体声 + **BLE VCP 双向音量同步** + NVS 持久化 `cap_mask`；Core 0 `IRAM_ATTR` 块级 FPU DSP；`vTaskGetInfo(IDLE0/1)` 零停顿 CPU 采样；配套上位机 `ESP32S31_Audio_Studio.exe` |

### 参考测试设备档案

| 设备名称 | 芯片/角色 | MAC 地址 | 备注 |
|---|---|---|---|
| ESP32S31 USB Dongle TX | ESP32-S31 (Source / BAP Client) | `1C:29:04:D0:07:79` | `PID 0x31B4` / `COM80` |
| ESP32S31 USB Dongle RX | ESP32-S31 (Sink / BAP Server) | `1C:29:04:D0:E5:C3` | `PID 0x31B6` / `COM81` |
| 华为畅享 70 Ultra | Android 双模手机 | `E4:AA:E4:BE:16:8C` | 支持 Classic + BLE LC3（不支持 LC3plus），已验证 RX 秒出开关与稳定播放 |
| Omni Audio Station | Qualcomm QCC3095 双模参考台机 | `90:15:64:63:B1:35` | `COM83` (CH340)；已验证 TX SC+CTKD 与 2-CIS LC3 零错推流（1540 SDUs） |
| 1MORE BT ANC PRO | LDAC / AAC / SBC 耳机 | `9C:97:89:55:3A:2B` | 60 s 无连接自动待机；支持 AVRCP 绝对音量；主动回连时作为 AVDTP Initiator |
| Redmi Buds 5 Pro | LHDC-V5 / AAC / BLE TWS | 副/左 `48:73:CB:D0:F9:23`<br>主/右 `48:73:CB:EA:73:73` | **2026-12-25 实测 BLE LC3 单耳出声成功！**（`1 CIS mono 48k/10ms/96kbps`，`ASE #0 lat=100 ms`，验证 `[OPEN-009]` 修复有效）；双耳广播 `[ASCS CAS TMAS PACS BASS RSI] ctx=0x2430fff` |
| Baseus Bowie H1i | LHDC-V3 (`0x053A/0x4C33`) / AAC / SBC | `41:AA:00:A4:4E:35` | 不支持 LHDC-V5（`0x4C35`）；AAC 44.1 kHz 128 kbps 传输与 AVRCP 绝对音量均稳定 |
| MECHENCNIKE GX60 | AAC (48 kHz) / SBC 游戏耳机 | `50:40:17:00:01:F3` | 从 44.1 kHz 耳机切换至 GX60 主动回连 AAC 48 kHz 时复现 `[OPEN-005]` 音调偏低 |
| Redmi Buds 8 Pro | LHDC-V5 (`44.1/48/96/192k`) / LHDC-V3/V4 (`0x053A/0x4C33`) / MIHC (`0x038F/0x4D31`) / AAC / SBC / BLE TWS | 主耳 `9C:CD:42:CC:52:56`<br>副耳 `9C:CD:42:CB:F8:FF` | **AAC 与 LHDC-V5 均实测正常**；双耳均为 `type=0` 公有地址独立广播完整 LE Audio 标签 `[ASCS CAS TMAS PACS CSIS BASS RSI] ctx=0x1fff1fff`，复现 `[OPEN-006]` 与 `[OPEN-007]` |

---

## 二、已解决重大技术问题归档

### [FIXED-001] RX 安卓双模 CTKD 丢配对与 LE Audio 开关不显示 / 延迟
- **现象**：手机配对 RX 后无「低功耗蓝牙」开关，或切换开关时三次失败并丢失配对；修复后开关出现仍有 1~2 秒延迟。
- **根因**：
  1. 原未启用 BR/EDR Secure Connections（`sc_en=false`），无法触发 CTKD；
  2. ESP-IDF Bluedroid 在 CTKD RPA 解析与 NVS BLE 绑定键保存路径存在缺陷（`btm_ble.c` / `smp_utils.c`）；
  3. 扩展广播间隔过慢（`120~160 ms`），导致安卓 BLE ACL 连接滞后于经典蓝牙约 2.1 s。
- **修复**：启用 `bd_cfg.sc_en = true`、合入工程本地 `btm_ble.c` & `smp_utils.c` 补丁、补齐 CoD Bit 14 (`0x004000`) 与 `TMAS / CAS / ASCS / PACS / VCS` 广播，并将广播间隔缩至 `30~50 ms`。
- **验证**：2026-12-22 用户实测手机连接后**秒出低功耗蓝牙开关**，LC3 播放稳定。

### [FIXED-002] TX 连接 Omni Audio Station (QCC3095) 推流 LC3 时控制器死锁 / TWDT 重启
- **现象**：TX 通过 `codec lc3` 连上 QCC3095 并进入 `[BLE] STREAMING LC3 @ 48000 Hz, 10000 us, 192 kbps (2 CIS)` 后瞬间卡死（早期无 TWDT Panic 时 USB 彻底无响应；开启 TWDT Panic 后 5 秒自动重启）。
- **根因（经反汇编 `0x400bed30..0x400bedde` 确认）**：
  1. 原代码在 `btc_task` 的 `uc_discover_cb` 回调内并发发起经典蓝牙 ACL 断连与 BLE 2-CIS CIG 创建；
  2. **ESP32-S31 蓝牙控制器 `libble_controller` (`cisCent`) 调度器数论缺陷**：原 BLE ACL 连接间隔设为 `30 ms`（`24 × 1.25 ms`），恰好是 `10 ms` ISO 间隔的整数倍。当初始 `CIG_anchor - ACL_anchor = 3902 us < 5000 us` 时，控制器在搜索有效窗口 `[5000, 10000] us` 时每步同时推进 `30 ms`，导致相位差恒定为 `3902 us` 陷入死循环。
- **修复**：
  1. 在开启 BLE 连接前由 CLI 线程先断开经典蓝牙 ACL 并等待进入 `IDLE`；
  2. 将 BLE ACL 间隔改为与 `5 / 7.5 / 10 ms` 互质的 **`33.75 ms`（`27 × 1.25 ms`）**（`gcd(33.75, 10) = 1.25 ms`，至多 4 步收敛）；
  3. 在 `stream_configured_cb` 中遵守对端 ASE 上报的 `pd_min..pd_max` / `latency` 约束；
  4. 开启 `CONFIG_ESP_TASK_WDT_PANIC=y`，异常时保存现场至 `RTC_NOINIT` 并自恢复 USB。
- **验证**：360 MHz 下实测 Omni Audio Station 2-CIS LC3 推流 `1540 SDUs`、`err=0, late=0, lead=19575 us`、`enc=2487/10000 us`，零重启，且可一键切回 Classic A2DP。

### [FIXED-003] TX 1MORE BT ANC PRO 切换 AAC 100% 失败
- **根因**：1MORE 主动回连时 TX 为 AVDTP Acceptor，`bta_av_co_audio_disc_res()` 提前返回且 `bta_av_co_audio_getconfig()` 命中首个 SEP（LDAC）后截断后续发现；同时 1MORE 拒绝带内跨 SEP `AVDT_Reconfig`（`status=6`）。
- **修复**：允许 Acceptor 侧完成全部 SEP 发现；AAC 参数按对端能力交集协商；新增带内重配失败自动断链并携带目标编码重连兜底。

### [FIXED-004] TX Redmi Buds 5 Pro LHDC-V5 256k 仍明显卡顿
- **根因**：原编码器配置为 `LHDC_ENC_INTERVAL_10MS`（100 pkt/s）且强制置位 `BT_LHDCV5_FEAT_LL`，在 TWS 转发链路下触发 L2CAP 持续拥塞。
- **修复**：改为标准 `LHDC_ENC_INTERVAL_20MS`、清除强制 `BT_LHDCV5_FEAT_LL`、预留 8 B MTU 余量。

### [FIXED-005] TX 1MORE 主动回连时触发 ESP32-S31 BR/EDR 控制器 Role Switch PANIC 重启循环
- **现象**：1MORE BT ANC PRO 主动回连 TX 时，频繁出现连上瞬间串口掉线重启 → 耳机再次自动回连 → 再次崩溃重启的死循环。
- **现场取证（`COM80` `paniclog` + `riscv32-esp-elf-addr2line`）**：
  - `Captured RTC_NOINIT Panic Log (count=4)`, `Core 0 Store access fault`, `MTVAL=0x00000000`, `MEPC=0x2f00c394`
  - 精确调用链：`r_co_assert_info` ← `r_bt_time_sub` ← `olc_acl_rsw_req` ← `r_olc_acl_rsw_slot_offset_get_inner` ← `r_olm_lmp_rs_accepted`
- **根因**：1MORE 主动回连时以 ACL Master 建链；`btc_av.c:1969/1976` 在 `BTA_AvEnable()` 中启用了 `BTA_AV_FEAT_MASTER`，导致 `bta_av_link_role_ok()` 强制发起 `BTM_SwitchRole(MASTER)`；当耳机接受 Role Switch（`LMP_role_switch_accepted`）后，ESP32-S31 闭源 BR/EDR 控制器 `olc_acl_rsw` 计算 slot offset 时在 `r_bt_time_sub` 命中内部断言空指针写入触发 PANIC，重启 2 秒后耳机再次以 Master 自动回连，形成重启死循环。
- **精确根因（经反汇编 `esp32s31_a2dp_ble_tx.elf` 彻底破译）**：
  - 按原崩溃栈 `RA` 偏移精确定位至 `olc_acl_rsw_req` 指令 `0x401161b6..0x401161ce`（`olc_acl_rsw.c` 第 819 行）：`lbu a2, 71(s2); beqz a2; jalr r_co_assert_info`；
  - 扫描 `olc_acl_enc_config` 确认 `acl` 结构体偏移 `71` 正是 **`acl->enc_mode`（`0=未加密, 1=E0, 2=AES-CCM`）**！
  - 此前 `l2c_link_hci_conn_req()` 默认以 `HCI_ROLE_SLAVE` 接收耳机主动回连，待鉴权并开启加密（`enc_mode=2`）后，`BTA_AV_FEAT_MASTER` 才在 A2DP Open 时发起 `BTM_SwitchRole(MASTER)`，撞上 S31 闭源控制器 **`ASSERT(acl->enc_mode == 0)`** 触发 PANIC 循环重启；而若完全不做 Role Switch，1MORE 等耳机作为 ACL Master 无法稳定轮询 Slave→Master 高码率 LDAC 会自行卡死重启。
- **终极合规修复（100% 符合蓝牙核心规范）**：
  1. `components/bt_ldac_ext/bluedroid_patch/btc_av.c`：`BTA_AvEnable()` 保持移除 `BTA_AV_FEAT_MASTER`（禁止加密后发 Role Switch），配合 `BTA_DM_LINK_POLICY_SETTINGS=0x0004` 同步禁止对端在加密后反向切角色；
  2. `components/bt_ldac_ext/bluedroid_patch/l2c_link.c`：在 `l2c_link_hci_conn_req()` 收到入站连接请求时直接将 `p_lcb->link_role = HCI_ROLE_MASTER` 并发送标准 **`HCI_Accept_Connection_Request(bd_addr, HCI_ROLE_MASTER)`** —— 此时链路尚未鉴权加密（**`acl->enc_mode == 0`**），100% 满足 S31 控制器断言且全行业耳机原生兼容，无需任何拒接/踢断/弹回；
  3. 同步修复 `main/bt_a2dp_mgr.c` 中 A2DP 建流初期 1~3 秒 0 dB 爆音问题：断连及 A2DP `Media STARTED` 尚未完成 AVRCP 绝对音量握手时恢复 Windows UAC2 数字衰减；AVRCP 确认支持 `RN_VOLUME_CHANGE` 时先下发 `SET_ABSOLUTE_VOLUME` 同步当前 Windows 音量，待收到耳机 `SET_ABSOLUTE_VOLUME_RSP` 确认后再切 0 dB 直通。
- **验证**：`esp32s31_a2dp_ble_tx.bin`（`2,513,920 B`, CRC32 `0x1F2871B9`）烧录 TX `ota_0`；重启 6 秒内 **GX60 主动自动回连一次成功**：实测日志 `Connected: MACHENIKE GX60 ... role=MASTER`，`AVRCP CT=1 TG=1 AbsVol=1`，`AAC 48 kHz pkts_ok=942, retries=0, drops=0, missed_uf=0`，`paniclog` 为空；待 1MORE 同步复核。

---

## 三、待观测 / 开放问题追踪（Open Issues）

### [OPEN-001] TX 1MORE 主动重连时偶发连续重启 / 串口掉线循环
- **发现时间**：2026-12-22 13:50
- **状态**：`✅ 已修复并烧录（2026-12-24，待 1MORE 耳机实测复核）`
- **现象描述**：1MORE 耳机主动回连 TX 时，连续 6 次出现 USB 串口掉线又恢复、耳机断连后又主动回连再次断连，第 7 次后恢复稳定播放（`LDAC @ 96000 Hz, SQ 660k`，`die=59.2 C`）。
- **现场取证（`COM80` `paniclog` + `addr2line`）**：
  - `Captured RTC_NOINIT Panic Log (count=6)`, `Core=0 Exc=4 Addr=0x40063e70 Abort=1`
  - 反解调用栈：
    ```text
    0x40063e70: osi_mutex_global_unlock (esp-idf/components/bt/common/osi/mutex.c:110)
    0x40075f6a: bta_av_co_audio_peer_supports_codec (bta_av_co.c:1851)
    0x400767a8: bta_av_co_audio_set_pref_mcc        (bta_av_co.c:2333)
    0x40026054: btc_a2d_src_set_pref_mcc            (btc_av.c:2412)
    0x4001d1ca: btc_thread_handler                  (btc_task.c:309)
    ```
  - 此时 `caps` 显示 `Peer Sink SEPs (1): SEID 3: LDAC`（1MORE 作为 AVDTP Initiator 主动回连，直接向 TX 下发 `AVDT_SetConfig(SEID 3)`，未经过 Initiator 侧 `AVDT_Discover` 枚举其它 SEP）。
- **精确根因（ESP-IDF Bluedroid 在 `CONFIG_BT_A2DP_USE_EXTERNAL_CODEC=y` 下的原生重入死锁/递归锁 Bug）**：
  1. `bta_av_co_audio_set_pref_mcc()` 在 `bta_av_co.c:2325` 先获取了**非递归全局互斥锁** `osi_mutex_global_lock()`；
  2. 随后在 `bta_av_co.c:2333` 持锁调用 `bta_av_co_audio_peer_supports_codec()`；
  3. 当对端 `p_peer->snks` 未在首个 `cur_seid` 命中目标编解码（如 1MORE 主动回连仅缓存 1 个 SEP，或 `codec_pref` 与当前 `cur_seid` 不一致），函数在 `bta_av_co.c:1847` / `1851` 迭代 `cur_seid++` 并调用 **`bta_av_co_audio_codec_reset()`**；
  4. 而 `bta_av_co_audio_codec_reset()` 内部**再次调用了 `osi_mutex_global_lock()` / `osi_mutex_global_unlock()`**，在 `btc_task` 上造成互斥锁重入异常/自死锁，触发 `Abort=1` 重启；
  5. 重启后 1MORE 自动回连，若再次触发 `set_pref_mcc`（例如 USB 采样率跟随或记忆编码恢复）便形成重启循环，直到某次跳过/直接命中 `p_peer->p_snk` 分支（`bta_av_co.c:2328`）不再进入 `peer_supports_codec()` 才稳定下来。
- **下次改代码时的修复方案（仅需改 `bta_av_co.c` 约 10 行）**：
  1. 拆分内部无锁版本 `bta_av_co_audio_codec_reset_unlocked()`，供已持有 `osi_mutex_global_lock()` 的 `bta_av_co_audio_peer_supports_codec()`（`1847 / 1851`）与 `bta_av_co_audio_peer_src_supports_codec()`（`1874` 等）调用，彻底消除嵌套锁重入；
  2. （可选增强）在 1MORE 作为 Initiator 主动回连后，`bt_a2dp_mgr.c` 若检测到 `caps` 仅 1 个 SEP 且正在播放，不急于在建链瞬间发 `set_pref_mcc`。
- **当前临时规避建议（不改代码）**：使用 1MORE 时，尽量由 TX 侧主动 `connect` 或保持 Windows 播放采样率与当前 LDAC 96 kHz 一致，避免 1MORE 主动回连瞬间触发 `set_pref_mcc` 切码/切采样率。

### [OPEN-002] RX 端 LHDC-V5 96 kHz 解码存在部分帧报错
- **发现时间**：2026-12-21（TX ↔ RX 回归测试）
- **状态**：`低优先级观测中`
- **现象描述**：TX 推送 `440 Hz` 测试音时，LHDC-V5 48 kHz 在 RX 端 `frames=1356, errors=0` 完全正常，但 96 kHz 下出现 `frames=430, errors=671`（单包长度 565 B，疑似 96 kHz 模式下帧尾字节余量导致 `decode_lhdcv5_packet` 的 `while (off + 2 <= src_len)` 多解一次）。

### [OPEN-003] TX 从 BLE Audio 切回 Classic 指定编码（如 `codec aac`）时首连仍按默认优先级进 LDAC
- **发现时间**：2026-12-21
- **状态**：`✅ 已修复并烧录（2026-12-24，`bt_a2dp_mgr_connect_with_codec()` 建链前预装目标编码）`
- **现象描述**：在 BLE LC3 状态下执行 `codec aac`，TX 自动断 BLE 并回连 Classic A2DP，但建链首包未提前写入 `bt_a2dp_ext_set_next_connect_pref`，因此先连上默认最高优先级 LDAC，需再输一次 `codec aac` 切换。

### [OPEN-004] TX 切换对端不支持的编码时缺少前置拦截，直接下发重配并撞上 `[OPEN-001]` 死锁重启
- **发现时间**：2026-12-22 18:55
- **状态**：`✅ 已修复并烧录（2026-12-24，前置 SEP 拦截返回 ESP_ERR_NOT_SUPPORTED 保播放 + 底层锁重入根除）`
- **现象描述**：连接 **Baseus Bowie H1i**（`41:AA:00:A4:4E:35`，其 SEP 为 `SBC`、`AAC` 与 `NON_A2DP VID=0x053A CID=0x4C33` 即 **LHDC-V3**，非 LHDC-V5 `0x4C35`）时，输入 `codec lhdc` 未提示不支持，而是触发卡死重启；AAC 传输与绝对音量本身非常稳定。
- **现场取证**：`COM80` `paniclog` 计数由 `count=6` 增至 **`count=7`**，栈帧再次精确指向 `0x40075f6a`（`bta_av_co_audio_peer_supports_codec:1851`）← `0x400767a8`（`bta_av_co_audio_set_pref_mcc:2333`）——**与 `[OPEN-001]` 是同一处非递归锁重入死锁**！
- **逻辑缺陷与下次修复方案**：
  1. **底层必修（`[OPEN-001]`）**：修复 `bta_av_co.c` 持锁调用 `bta_av_co_audio_codec_reset()` 的嵌套锁问题，确保任何不匹配查询都安全返回 `FALSE` 而绝不死锁重启；
  2. **应用层前置拦截（`bt_a2dp_mgr.c`）**：在 `bt_a2dp_mgr_set_codec()` 暂停音频/调用 Bluedroid **之前**，先核对已缓存的对端 SEP 列表（当 `caps` 已完整获取时）。若对端不支持请求编码（例如在 LHDC-V3 耳机上请求 LHDC-V5），**直接返回 `ESP_ERR_NOT_SUPPORTED` 并打印对端支持的编码列表，当前播放不断音、不触发重连兜底**；
  3. **附带优化**：在 `caps` 打印中顺便识别并友好标注 `LHDC-V3 (0x053A/0x4C33)` / `LHDC-V4` / `aptX Adaptive (0x00D7/0x00AD)` 等非本机支持的私有编码名称，一眼看清版本差异。

### [OPEN-005] 耳机主动回连 AAC 48 kHz 时稳定出现音乐音调偏低（约 -8.1% / 降 1.5 半音）与音频错位
- **发现时间**：2026-12-22 21:22（21:41 追加实验彻底证实）
- **状态**：`✅ 已修复并烧录（2026-12-24，`bta_av_co_audio_open/getconfig/set_pref_mcc` 全路径同步 `codec_cfg`，待 GX60 主动回连实测复核）`
- **复现路径**：
  - 无论是否先连过其他 44.1 kHz 耳机，甚至**拔插 TX 彻底冷启动、或重启耳机**后，只要 **MECHENCNIKE GX60** 作为 **AVDTP Initiator 主动回连 TX**（协商 `AAC @ 48000 Hz`），播放音乐必然音调偏低、无断音但持续错位；
  - 只有在 `forget all` 后**由 TX 侧主动发起 `connect` 建链**，音调才立刻恢复正常。
- **现场取证（`COM80` `stats` + 源码核对）**：
  - `stats` 显示 `Encoder: AAC (48000 Hz, br=105750)`（说明 FDK-AAC 编码器确实按 GX60 的 `48000 Hz` 在编码），且无新增崩溃（`paniclog` 仍为旧的 `count=7`）。
- **精确根因（`bta_av_co.c` 冷启动默认 44.1 kHz 且 Acceptor 侧未更新 `bta_av_co_cb.codec_cfg`，导致 AAC LATM 头恒为 44.1 kHz！）**：
  1. Bluedroid 默认 AAC 配置 [bta_av_co.c:134-143](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/components/bt_ldac_ext/bluedroid_patch/bta_av_co.c#L134-L143)（`btc_av_m24_default_config`）固定为 **`44100 Hz`**（即便冷启动断电重启，默认也是 `44100 Hz`）。
  2. 每当耳机主动回连 TX（TX 作 `AVDT_TSEP_SRC` Acceptor）并下发 `AVDT_SetConfig(AAC @ 48000 Hz)` 时，进入 [bta_av_co.c:1205-1220](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/components/bt_ldac_ext/bluedroid_patch/bta_av_co.c#L1205-L1220)：
     - 代码把新配置写进了 `codec_cfg_setconfig`，但**仅在 `t_local_sep == AVDT_TSEP_SNK` 时才同步写入 `bta_av_co_cb.codec_cfg`**，对 `AVDT_TSEP_SRC`（TX 端）**从未更新 `bta_av_co_cb.codec_cfg`**！
  3. 应用层 `ESP_A2D_AUDIO_CFG_EVT` 收到的是 GX60 的 `48000 Hz`，因此 `run_aac_loop` 按 **`48000 Hz`** 编码；
  4. 但发包路径 [btc_av.c:2484 & 2501](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/components/bt_ldac_ext/bluedroid_patch/btc_av.c#L2484-L2505) 每帧调用 `bta_av_co_get_cur_codec_info()` 读取的仍是**默认的 `44100 Hz`**，在每个 RTP 包的 **LATM `StreamMuxConfig` 头里写入了 `44.1 kHz` 采样率索引**！
  5. GX60 按 LATM 头的 `44100 Hz` 时钟播放 `48000 Hz` 的编码样本，播放速度变为 `44100 / 48000 = 0.91875×`，必然表现为**精确降调约 1.47 个半音（音调偏低）+ 缓冲缓慢错位**；
  6. 而 `forget all` 后由 **TX 主动 `connect`** 时走的是 Initiator 侧 `bta_av_co_audio_getconfig()`，该路径会正确把 `48000 Hz` 写入 `bta_av_co_cb.codec_cfg`，因此 LATM 头与编码采样率一致、音调立刻正常。
- **下次修复方案（极简，同时根除 SBC/AAC/Vendor 全部编码的 Acceptor 侧配置不同步隐患）**：
  - 在 `bta_av_co.c` 的 `bta_av_co_audio_setconfig()`（及 `bta_av_co_audio_open()`）中，当 `AVDT_TSEP_SRC` 接受对端 `SetConfig` 且不重配直接开流时，同步将 `p_codec_info` 与对应 `codec_id` 写入 `bta_av_co_cb.codec_cfg`。
- **当前临时规避建议（不改代码）**：使用 48 kHz AAC 耳机（如 GX60）时，无需 `forget all`，只需在串口执行 `disconnect` 后再由 TX 主动 `connect <MAC或序号>`（让 TX 做 Initiator 建链），音调即可恢复正常。

### [OPEN-006] `ble connect` 对无响应目标无超时保护且 100% 占空比发起扫描，导致 BLE 与经典蓝牙双双无法连接
- **发现时间**：2026-12-23 13:28
- **状态**：`✅ 已修复并上机实测通过（2026-12-24：50% 占空比 + 10s 超时回 IDLE 并恢复 CONNECTABLE）`
- **现场实证（`COM80` 未破坏现场读取）**：
  - `ble status`：`State : CONNECTING | Connected=0 (hdl=65535) | Scan=0`（永久卡死在 `CONNECTING` 态！）
  - `paniclog`：`No panic log captured`（无重启崩溃，纯状态机+射频占满死锁）
  - `bonds`：保留 `[BR 0] 9C:CD:42:CC:52:56`，无 Buds 8 Pro 的 `[LE]` 绑定键
  - `ble list` 抓到两只独立广播的公有地址耳机：
    ```text
    [0] 9C:CD:42:CB:F8:FF (type=0) RSSI=-29 [ASCS CAS TMAS PACS CSIS BASS RSI] ctx=0x1fff1fff "REDMI Buds 8 Pro"
    [1] 9C:CD:42:CC:52:56 (type=0) RSSI=-29 [ASCS CAS TMAS PACS CSIS BASS RSI] ctx=0x1fff1fff "REDMI Buds 8 Pro"
    ```
- **复现路径**：Redmi Buds 8 Pro 处于 A2DP 连接时重置耳机 → `ble scan` 搜到两个设备 → 执行 `ble connect 0` 后仅见 `[A2DP] Disconnected`，随后既无 BLE 连接回报也无超时退出，此后不仅 `ble connect` 全部连不上，连经典蓝牙也变成“能搜到但连不上”。
- **精确根因（代码 [bt_le_audio_tx.c:1570-1618](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/bt_le_audio_tx.c#L1570-L1618)）**：
  1. **100% 占空比永久 Initiating 饿死单射频 BTDM**：`bt_le_audio_tx_connect_addr()` 配置了 `.scan_interval = 16, .scan_window = 16`（100% 射频占空比！），并调用 `esp_ble_gattc_aux_open()`，但**没有连接超时定时器（Connect Timeout）**，也未在失败/超时时取消发起（`esp_ble_gattc_close` / `cancel_create_conn`）。当耳机重置或 TWS 的 RPA 随机地址已轮换失效时，BLE 控制器永远停留在 100% 占空比的 Initiating 状态，把单射频时间片占满，导致后续 BLE 连接与经典蓝牙 Page 建链全部饿死失败；
  2. **BR/EDR 可连接性未恢复**：`bt_le_audio_tx_connect_addr()` 在发起前关闭了经典蓝牙 Page Scan（`ESP_BT_NON_CONNECTABLE`），但仅在 `ble_enc_task` 结束时才恢复为 `CONNECTABLE`，若 BLE 建链失败或未进入推流，经典蓝牙将一直停在 `NON_CONNECTABLE`（耳机无法主动回连）；
  3. **耳机重置后的旧 Link Key 冲突**：直接重置耳机后，TX NVS 中仍保留旧的 BR/EDR 绑定密钥（`9C:CD:42:CC:52:56`），经典蓝牙回连易被耳机以 `Key Missing` 拒连，需在 `AUTH_CMPL` 鉴权失败时自动清旧键或提示 `unpair`。
- **下次修复方案**：
  1. 将 BLE Initiating 扫描参数改为非满占空比（例如 `scan_interval=48, scan_window=24`，50% 占空比）；
  2. 为 `BLE_AUDIO_STATE_CONNECTING` 增加 **8~10 秒连接超时定时器**：超时自动取消 `aux_open`、状态复位 `IDLE`、并立即恢复 `esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE)`；
  3. `ble disconnect` 在 `CONNECTING` 状态下也支持强行中止挂起的建链；
  4. BR/EDR `ESP_BT_GAP_AUTH_CMPL_EVT` 收到 `Key Missing / Auth Fail` 时自动删除失效绑定键以便免手动 `clearbond` 重配。
- **当前临时规避建议（不改代码）**：若已陷入该锁死态，拔插重启 TX 即可解除；重置耳机后记得先 `unpair <MAC>` 或 `clearbond` 再重新配对。

### [OPEN-007] 真无线（TWS）双耳独立 BLE Audio 广播（CSIS/RSI）适配需求
- **发现时间**：2026-12-23 13:28
- **状态**：`✅ 已实现并烧录 TX ota_0（2026-12-25：支持双 ACL + 统一 2-CIS CIG + CSIP/SIRK/RSI/OUI 自动寻副耳 + ble connect <i0> <i1> 手动双连 + 7s 单耳回退；单设备 2-CIS 零偏移已验证，待用户用 Redmi Buds 8 Pro / Buds 5 Pro 实测双耳立体声）`
- **现象描述**：Redmi Buds 8 Pro（及同系 Redmi Buds 5 Pro）在 `ble scan` 时搜出**两只耳机独立广播**（真无线 CSIS 协同耳机组，左右耳各带独立地址/RPA 与 1 路单声道 Sink ASE），而非像 Omni Audio Station / RX 那样单地址暴露 2 路 Sink ASE；因此经典蓝牙连上后直接 `codec lc3` 尝试连经典蓝牙公有 MAC 会双模切换失败。
- **后续方向**：先记录 `ble list` 抓到的两只耳机的 `type / [ASCS CAS CSIS RSI] / ctx` 信息；后续需支持 **2 路 BLE ACL 同时连接左右耳（每耳 1 路 Mono CIS 归入同一个 2-CIS CIG）** + 基于 CSIS SIRK/RSI 的自动配对识别。

### [OPEN-008] BLE Audio 推流态执行 `ble disconnect` 触发空指针解引用崩溃重启（`bt_bap_remove_iso_data_path`）
- **发现时间**：2026-12-23 13:42
- **状态**：`✅ 已修复并上机实测通过（2026-12-24：620 SDU 推流中直接断链 235 ms 优雅释放、零崩溃、`paniclog` 为空）`
- **现象描述**：Redmi Buds 8 Pro 处于 `[BLE] STREAMING LC3 @ 48000 Hz, 10000 us, 192 kbps (2 CIS)` 时，执行 `ble disconnect`，TX 立即触发 `Load access fault` 崩溃并重启。
- **现场取证（`COM80` `paniclog` + `addr2line`）**：
  - `Core=0 Exc=4 Addr=0x4012865c Abort=0 | Reason: Load access fault | MCAUSE=0x5 | MTVAL=0x00000060`
  - 反解调用栈：
    ```text
    0x4012865c: bt_bap_remove_iso_data_path           <-- 空指针 +0x60 偏移解引用！
    0x4012d20c: unicast_client_ep_set_status          (bap_unicast_client.c)
    0x4012e34c: unicast_client_ep_set_local_idle_state
    0x4012e388: unicast_client_reset
    0x4012e58c: unicast_client_disconnected
    0x40088a20: bt_le_acl_conn_disconnected_listener  (conn.c:660)
    ```
- **精确根因（断链清理顺序冲突 / 过早清零 `stream` 结构体）**：
  1. `bt_le_audio_tx_disconnect()`（[bt_le_audio_tx.c:1685-1696](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/bt_le_audio_tx.c#L1685-L1696)）在 CIS 仍在 `STREAMING` 时直接调用 `esp_ble_gap_disconnect()` 强断 ACL，未先走 `bt_le_audio_tx_stream_stop()`（ASCS Release）；
  2. ACL 断开回调链（`bt_le_acl_conn_disconnected_listener`）按监听器链表顺序分发：先进入应用层 `iso_gap_app_cb(ACL_DISCONNECT)` 调用 `reset_streams_keep_eps(true)`，将 `s_group` 删除并把 **`s_sinks[i].stream` 整块 `memset` 清零**；
  3. 紧接着同一条链表调用协议栈内部 `unicast_client_disconnected()` → `unicast_client_ep_set_local_idle_state()` → `bt_bap_remove_iso_data_path()`，解引用刚被应用层清零的 `stream->iso`（偏移 `0x60`）瞬间触发 `Load access fault`！
- **下次修复方案**：
  1. `bt_le_audio_tx_disconnect()` 在流处于活跃态时，先执行 `bt_le_audio_tx_stream_stop()` 等待 ASCS Release / CIS 释放（最多 ~500 ms）后再调用 `esp_ble_gap_disconnect()`；
  2. `iso_gap_app_cb(ACL_DISCONNECT)` 中**严禁**同步 `memset(&s_sinks[i].stream, 0, ...)` 或立即 `unicast_group_delete()`（此时协议栈监听器尚未跑完），改为只重置应用层状态标志，延迟到全部断开事件完成或下次建链前再清零/删除旧 `s_group`。

### [OPEN-009] Redmi Buds 8 Pro BLE Audio 报 `STREAMING (2 CIS)` 却无声音（根因已 100% 锁定：`enc=0, sdus_ok=0`）及 TX 缺失 VCP/MCP
- **发现时间**：2026-12-23 13:42（13:57 通过 `ble status` 彻底锁定根因）
- **状态**：`✅ 已修复并烧录 TX ota_0（2026-12-25：Buds 5 Pro 单耳出声已验证；Buds 8 Pro 单耳 0x0802/0x0401 改为 has_fl ^ has_fr 判定 + 1-CIS 失败兜底，待用户连 Buds 8 Pro 复测）`
- **现象与关键取证（`ble status`）**：
  - 连接单只副耳 `9C:CD:42:CB:F8:FF` 后串口打印 `[BLE] STREAMING LC3 @ 48000 Hz, 10000 us, 192 kbps (2 CIS)`，但实查 `ble status` 显示：
    ```text
    State      : READY | Connected=1 (hdl=0) | Scan=0
    Peer       : 9C:CD:42:CB:F8:FF (REDMI Buds 8 Pro) | ASE=2 | LC3=1 LC3plus=0
    Active CIS : 2 CIS | LC3 @ 48000 Hz, 10.0 ms, 120 B/ch (120 B/SDU, 192 kbps)
    TX Stats   : enc=0 sdus_ok=0 err=0 late=0 lead=0 us | enc=0/0 us (budget 10000 us) | usb=0
    ```
  - 先输 `ble stream stop` 后未再触发 `[OPEN-008]` 崩溃（反向验证 `[OPEN-008]` 根因无误），随后耳机侧主动断开 BLE ACL（单耳空闲省电断连，属 TWS 耳机正常行为）。
- **精确根因（单耳单声道 TWS 被强配了 2 路 CIS，导致编码器任务根本未启动！）**：
  1. `bt_le_audio_tx.c:958` 的 `uc_location_cb()` 只打印了 `Peer location` 但**没有保存对端实际声道数**；
  2. `start_stream_configuration()`（`bt_le_audio_tx.c:755`）仅按 `sink_ep_count >= 2` 盲目设 `s_target_cis_cnt = 2`（为单只耳机强配 `FL` + `FR` 2 路 CIS），而 Buds 8 Pro 单耳虽然有 2 个 ASE（例如媒体 + 通话/备用），物理上只接受 1 路匹配自身声道位置的 CIS；
  3. 当仅 **CIS #0** 成功进入 `STREAMING` 时，`stream_started_cb()`（`bt_le_audio_tx.c:837`）见 `idx == 0` 就提前误打印了 `[BLE] STREAMING ... (2 CIS)`，但紧接着 `maybe_start_iso_encoder()`（`bt_le_audio_tx.c:418`）判断 `started_cnt (1) < s_target_cis_cnt (2)` 直接返回；随后 CIS #1 失败/断开将状态拉回 `READY`——**`ble_enc_task` 从头到尾根本没启动，所以 `enc=0, sdus_ok=0` 完全静音**！
- **下次修复方案**：
  1. 在 `uc_location_cb()` 记录 `peer_snk_location` 与单耳声道数 `ch_cnt = esp_ble_audio_get_chan_count(loc)`；
  2. 当对端为单声道（`ch_cnt == 1`，如单只 TWS 耳机）时，只配置 **1 路 Mono CIS**（`loc = peer_snk_location`, `sdu_bytes = fbytes`），即可立刻单耳出声；
  3. 修正 `stream_started_cb()`：仅当 `ble_enc_task` 真正启动后才打印 `[BLE] STREAMING`；
  4. 结合 `[OPEN-007]`（双 ACL + CSIS 双耳同步进同一 2-CIS CIG）与 **VCP/VCS + MCP/GMCS** 实现完整 TWS LE Audio 立体声与音量/按键控制。

### [OPEN-010] Redmi Buds 8 Pro 在 LHDC-V5 900 kbps 下突发卡顿，降档至 500k/320k 恢复流畅（非 CPU 瓶颈，属 `mtu=666` 2-DH5 空口饱和）
- **发现时间**：2026-12-23 14:08
- **状态**：`⚡ 已支持 lhdc auto (ABR) 与 codec lhdc 500 简写解析（2026-12-24）；900k 复杂乐段编码耗时尖峰优化留作后续性能专项`
- **现场取证（`COM80` `info / stats / cpu`）**：
  - 连接：`9C:CD:42:CC:52:56 (REDMI Buds 8 Pro)`, **`mtu = 666`**（对比 1MORE / Omni 的 `mtu=882` 与 RX 的 `mtu=995`，Buds 8 Pro 媒体通道 L2CAP MTU 仅 `666 B`）
  - 编码与丢包：`LHDC-V5 @ 96000 Hz, br=320000`（`frames=45212, avg=2441 us, max=28818 us / budget 5000 us = 48.8%`），`A2DP TX: pkts_ok=19053, retries=1226, drops=1191`（丢包率约 `~5.9%`；`max=28818 us` 为发送重传阻塞导致）
  - 双核负载（360 MHz）：**`Core 0 = 20.7%`, `Core 1 = 55.5%`, `Total = 38.1%`, `die = 54.2 C`**（`a2dp_enc 47.7%`, `btdm 9.4%`）——**明确排除 CPU 算力瓶颈**。
  - 无新增崩溃（`paniclog` 仍为上次 `[OPEN-008]` 记录）。
- **精确机理分析**：
  1. **900 kbps 在 `mtu=666` 下退化为 200 包/秒的 2-DH5 空口极限**：单帧 5 ms 为 `562.5 B`，2 帧 `1125 B > 658 B (mtu_eff)`，被迫 1 帧/包（**200 pkt/s，每 5 ms 一包**）；每包加 RTP/L2CAP/LHDC 头共 `~583 B`，占满一个 2-DH5 5-slot 时隙（往返 `3.75 ms`），单向空口占用已达 **75%**，叠加 TWS 主副耳转发与 2.4 GHz 轻微干扰即刻触发 L2CAP 队列溢出（`drops=1191`）；
  2. **降档至 500k / 320k 后空口减半**：500k（`312.5 B/帧`）可拼 2 帧/包（100 pkt/s），320k（`200 B/帧`）可拼 3 帧/包（67 pkt/s），空口占用降至 30%~37%，立刻恢复顺畅；
  3. **附带发现**：当前 `info` 显示 `br=320000` 而非 `500000`，后续顺手核查 `lhdc 500` 与 `codec lhdc 500` 参数解析（两参数格式易把 `500` 当采样率）以及 `lhdcv5_enc` 在 `mtu=658` 下是否触发了码率钳位，并在未来增加 **LHDC 自适应降码率（ABR / `LHDC_QUALITY_AUTO`）或根据 `mtu <= 680` 自动推荐 500k/ABR**。
- **14:24 追加实测证实（900k 歌曲段差异根因 = 编码器最坏耗时尖峰 + 200 pkt/s 队列突发双重叠加）**：
  - 忘记重配后 Buds 8 Pro 的 `mtu` 仍稳定为 **`666`**（确认为耳机端固定特性）；
  - 实时运行 **`LHDC-V5 @ 96000 Hz / 900 kbps`** 抓取到关键数据：`Core 0 = 38.9%`（`BTU_TASK 14.8%`, `btdm 15.5%`）、`Core 1 = 68.9%`（`a2dp_enc 59.1%`）、`die = 67.2 C`、`avg = 2690 us`、**`max = 29006 us`（单帧 5 ms 预算内最坏飙升至 29 ms，超预算 5.8×！）**，`drops` 继续累积至 `2318 / 120950`（新增段约 `1.1%` 丢包）。
  - 证实用户直觉正确：**LHDC-V5 码率分配与算术编码耗时高度依赖乐曲频谱复杂度**——人声/钢琴等稀疏乐段编码仅 `~2.2–2.7 ms`（不超 5 ms 预算），900k 可流畅播；而鼓点/镲片/大动态复杂乐段（尤其 96 kHz 高频能量丰富时）会同时触发编码器耗时尖峰（`max` 飙至 `29 ms`）与追赶突发发包，叠加上 `mtu=666` 下 200 pkt/s 的 10 槽 ACL 队列极限，立刻引发卡顿。后续可同时从两方向优化：① 核查 `lhdcv5_enc` 热点函数是否全开 `-O3` + 关键表放 IRAM/DRAM 及限制码率控制最大迭代次数；② 适度加大 `CONFIG_BT_CTRL_BR_EDR_ACLU_TX_BUF_NB` 并支持 LHDC ABR。

### [OPEN-011] `forget all` 未同步清除 Bluedroid 底层绑定键（`bonds`），导致耳机重置/重配后 `connect` 失败
- **发现时间**：2026-12-23 17:19
- **状态**：`✅ 已修复并烧录（2026-12-24：`forget` 联动清 BR/EDR+BLE 密钥，且 GAP 鉴权失败自动清陈旧密钥）`
- **现象描述**：此前已执行 `forget all`，随后重连 `MACHENIKE GX60`（`50:40:17:00:01:F3`）能搜到但 `connect 0` 失败；手动 `unpair 50:40:17:00:01:F3` 后再 `connect 0` 立刻成功（且 `AC_INT=6, HID=5, pt_rx=5` 音量与按键均正常）。
- **精确根因（非耳机冲突，属 CLI 语义割裂）**：
  - 当前 `forget <MAC|all>` **仅清空应用层记忆列表 `s_mem_devs`**，不会调用 Bluedroid 删除底层配对密钥；实查 `bonds` 可见 `forget all` 后 6 条 BR/EDR 密钥与 3 条 BLE 密钥仍全部留在 NVS 中（须用 `unpair` 或 `clearbond` 才会真删）；
  - 当耳机侧密钥失效/重进配对态时，TX 用旧 Link Key 鉴权被拒。
- **下次修复方案**：
  1. 统一语义：`forget <MAC|all>` 同步调用 `esp_bt_gap_remove_bond_device()` 与 `esp_ble_remove_bond_device()`，与手机/Windows“忘记此设备”行为完全一致；
  2. 在 `ESP_BT_GAP_AUTH_CMPL_EVT` 鉴权失败（如 `Key Missing`）时自动清理旧密钥或自动重试一次新配对。

### [OPEN-012] BLE 连接未进入推流就断开后，TX 未恢复经典蓝牙 `ESP_BT_CONNECTABLE`（导致后续耳机无法主动回连）
- **发现时间**：2026-12-23 17:19
- **状态**：`✅ 已修复并上机实测通过（2026-12-24：超时/失败/断连/停流全路径恢复 ESP_BT_CONNECTABLE）`
- **现象描述**：Redmi Buds 8 Pro 关机重开后未能自动回连 TX（会正常自动回连手机）；但 TX 主动 `connect` 其他耳机（如 GX60）正常。
- **精确根因（[bt_le_audio_tx.c:1590](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/bt_le_audio_tx.c#L1590) & `401`）**：
  1. 此前测试 `ble connect 0` 时，`bt_le_audio_tx_connect_addr()` 主动关闭了经典蓝牙 Page Scan（`esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE)`）；
  2. 整个工程里**仅在 `ble_enc_task` 退出时（line 401）才恢复 `ESP_BT_CONNECTABLE`**！由于 Buds 8 Pro 撞上 `[OPEN-009]` 导致 `ble_enc_task` 从未启动，随后 `ble stream stop` / `ACL_DISCONNECT` 退出后，**TX 的经典蓝牙 Page Scan 一直停留在 `NON_CONNECTABLE` 状态**（TX 主动对外 `connect` 正常，但任何耳机都无法主动 Page 回连 TX，直到 TX 重启）；
  3. 附加观测点：后续重启 TX（确保 `CONNECTABLE` 开启）后再验证一次 Buds 8 Pro 是否会主动回连仅支持 A2DP（未开 HFP AG）的 TX，以确认是否需为部分 TWS 耳机补一个轻量 HFP AG SDP/连接桩。
- **下次修复方案**：在 `iso_gap_app_cb(ACL_DISCONNECT)`、`bt_le_audio_tx_disconnect()`、连接失败/超时回调以及 `bt_le_audio_tx_stream_stop()` 中**一律恢复 `ESP_BT_CONNECTABLE`**。

### [OPEN-013] AAC 码率控制局限与“看似未落地”原因（`64k` 下限钳位 + 默认 VBR 映射 + 对端 `max_br` 封顶 + 非热生效）
- **发现时间**：2026-12-23 20:09
- **状态**：`✅ 已修复并烧录（2026-12-24：下限放宽至 24 kbps、默认 CBR、`aac <kbps> [cbr|vbr] [force]` 实时热重建编码器不断链）`
- **现象描述**：在 MACHENIKE GX60 上测试 `aac 320` 与 `aac 1` 时听感无明显区别，怀疑 AAC 码率未真正落地；同时追问采样率失配（`[OPEN-005]`）为何在恒定降调的同时会伴随偶发音频错位。
- **源码核实（[audio_encoder_pipeline.c:695-740](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/audio_encoder_pipeline.c#L695-L740) & [uac2_console.c:754-764](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/uac2_console.c#L754-L764)）**：
  1. **非热生效**：`aac <kbps> [cbr|vbr]` 仅保存偏好参数，不会像 `ldac`/`lhdc` 那样实时改编码器，必须随后再执行 `codec aac` 重启编码循环才会生效；
  2. **对端 SEP 上限封顶**：GX60 自身 M24 SEP 声明的最大码率仅为 **`131072 bps`（~131 kbps）**，line 700 强制 `bitrate = min(bitrate, cfg->bitrate_bps)`，因此 `aac 320` 在 GX60 上被截断到 `131 kbps`（无法突破耳机声明上限）；
  3. **硬下限 `64 kbps` + 默认 VBR 档位覆盖**：line 704 硬钳位 `if (bitrate < 64000u) bitrate = 64000u`（`aac 1` 直接被拉到 `64k`）；且 `aac 1` 不带 `cbr` 时默认走 **VBR**，line 724 将其映射为 FDK-AAC **`VBR mode 1`**（立体声 48 kHz 实产约 `80–110 kbps`，且 VBR 分支根本不调用 `AACENC_BITRATE`），与 GX60 的 `131k -> VBR mode 2`（实产约 `105 kbps`）码率几乎重叠，故听感无差异！
- **下次改进方案（对齐 Alternative A2DP Driver 体验）**：
  1. 放宽下限至 `24–32 kbps`，默认或提供明确的 CBR/VBR 切换，并在 `stats` 中同时打印实际模式（`CBR/VBR-mX`）与实时瞬时码率；
  2. 支持 `aac <kbps> [cbr|vbr]` 实时触发热生效（或无缝重初始化 FDK-AAC 编码器，无需手动再输 `codec aac`）；
  3. 增加可选的 `force` / 上位机“强制覆盖耳机声明码率上限（仅受 L2CAP MTU 约束）”开关，满足类似 Alternative A2DP Driver 在 131k 耳机上强拉 256k/320k 的调校需求。

### [OPEN-014] RX 与安卓手机空闲/静置期间无操作发生双模断连，且当前 `COM81` 未输出断连 HCI Reason
- **发现时间**：2026-12-24 23:35
- **状态**：`✅ 已落地并实机验证（2026-12-25：RX 新增 events 32 条环形事件日志与 [EVT] 串口实时推送，已完整捕获 BR/BLE reason=0x13/0x116）`
- **现场取证（`COM81` `info / stats / ble status / paniclog`）**：
  - RX 已连续稳定运行约 **7.83 小时**（`cap_frames=2706624771 @ 96 kHz`），累计接收 LDAC `1.5 GB`（`errors=0, drops=0`），`FreeHeap=92903 B`、`die=45.5 C`、**`paniclog` 为空**；
  - 核查源码确认 RX 固件内部没有任何自动断连调用；断连时 A2DP (`conn=0`) 与 BLE (`conn=0, adv_act=1`) 均已断开；
  - 断连原因可能为手机侧主动断连（`0x13`）或链路监督超时（`0x08`），但当前 `bt_a2dp_sink_app.c:215` 与 `bt_le_audio_rx.c:925` 仅用 `ESP_LOGI` 输出到 UART0 焊盘，**未转发至 `COM81` 串口**，无法直接判读具体 `reason` 码。
- **下次改进方案**：在 RX 增加 `rx_cli_log()` 异步事件转发及最近 32 条连接/断连环形记录（`events` 命令），记录 BR/EDR 与 BLE 的 `ACL_DISCONNECT reason=0xXX`、时间戳及 `L2CAP/BAP` 状态变化，便于区分手机踢断（`0x13`）与射频超时（`0x08`）。

### [OPEN-015] RX 在 Classic LDAC 96 kHz 播放期间被 BLE 48 kHz 接入并断开后，后端采样率滞留在 48 kHz 导致半速降八度与持续噼啪声
- **发现时间**：2026-12-25 00:12
- **状态**：`✅ 已修复并实机验证（2026-12-25：BLE 停流自动恢复 A2DP 采样率 + STARTED 复同步 + 切采样率自动清环形缓冲）`
- **现象与现场取证（`COM81` `info` + `stats`）**：
  - `info`：`A2DP Sink: conn=1 stream=1 codec=LDAC rate=96000 Hz`（手机正常推流 LDAC 96 kHz，`rx_frames` 实测按 `96,228 Hz` 写入环形缓冲）；
  - `stats`：`BT RX: codec=LDAC a2dp_rate=48000 Hz`（后端 ASRC 采样率错停在 `48000 Hz`！）、`Audio Ring: used=63032 B (爆满), trim=1500 ppm (顶满), rx_overruns` 每秒飙升 **+519 次**！
  - 结果：ASRC 把 96 kHz PCM 当成 48 kHz 做 2× 上采样至 96 kHz USB，导致**精确半速（降一个八度）+ 每秒 500+ 次环形缓冲溢出噼啪声**。
- **精确根因（[bt_le_audio_rx.c:693-705](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/bt_le_audio_rx.c#L693-L705) & [bt_a2dp_sink_app.c:280-291](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/bt_a2dp_sink_app.c#L280-L291)）**：
  1. 此前 TX 回归测试短连 RX 的 BLE LC3 48 kHz 时，`bt_le_audio_rx.c:693` 调用 `audio_backend_a2dp_rx_set_rate(48000)` 覆盖了全局 `s_a2dp_rate_hz`；
  2. BLE 停止后，`refresh_active_stream_state()` 仅处理了 `if (!a2dp.streaming)`，在 `a2dp.streaming == true` 时**漏掉了恢复 `audio_backend_a2dp_rx_set_rate(a2dp.sample_rate_hz)`**；
  3. 同时 `bt_a2dp_sink_app.c` 在 `ESP_A2D_AUDIO_STATE_EVT(STARTED)` 也未重新同步 `s_a2dp_rate_hz`，且当 Classic A2DP 正在流式播放时未拒绝或互斥第三方 BLE 抢占采样率。
- **修复方案（极简）**：
  1. `bt_le_audio_rx.c:702` 的 `else` 分支补充：`else if (a2dp.sample_rate_hz >= 8000u) { audio_backend_a2dp_rx_set_rate(a2dp.sample_rate_hz); }`；
  2. `bt_a2dp_sink_app.c` 的 `ESP_A2D_AUDIO_STATE_EVT(STARTED)` 也同步调用 `audio_backend_a2dp_rx_set_rate(s_st.sample_rate_hz)`；
  3. （更稳健）`audio_backend_a2dp_rx_set_rate()` 切采样率时自动置 `s_reset_req = true` 清空旧缓冲残留。

### [OPEN-016] TX 在 GX60 切 `aac 320` 时掉入 `FACTORY_IAP (0x31B0)` 的硬件欠压/双重置分析 & AAC 热切双实例峰值内存优化
- **发现时间**：2026-12-25 00:26
- **状态**：`根因已确认为硬件欠压/掉电双复位（非软件 Panic）；顺手记录 2 处软件加固点`
- **取证结果**：
  1. 从 `0x31B0` 切回 `ota_0` 后核查 `COM80` `paniclog` 为空（且 `nm` 证实 `esp32s31_bootloader.elf` 的 `_rtc_bss_start == _rtc_bss_end == 0x2e000000`，不会覆盖 `0x2e000000` 处的 `s_pcap`），排除软件异常/Abort/TWDT 崩溃；
  2. 核查 [bootloader_start.c:83](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_bootloader/bootloader_components/main/bootloader_start.c#L83) 与 [s31_iap_boot.c:164-183](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_bootloader/components/s31_iap_shared/s31_iap_boot.c#L164-L183)：`ota_0` 启动 3 秒后已解除 `S31_BF_ARMED`，之后软件崩溃不会重新置位 `S31_BF_ARMED`（永远不会进 IAP）；唯一途径是连续 3 秒内触发 2 次 **`RESET_REASON_CHIP_POWER_ON` 或 `RESET_REASON_SYS_BROWN_OUT`**（供电瞬间跌落 / USB 接触松动 / `CONFIG_ESP_BROWNOUT_DET_LVL=7` 最高灵敏度欠压阈值在 360 MHz + 蓝牙发射 + FDK-AAC 瞬时电流尖峰下触发欠压复位，且重启后约 2.1 s 蓝牙 `phy_init` 电流尖峰再次欠压触发防砖双插保护进 IAP）。
  3. 同步自查两处软件侧隐患留待下次加固：① `run_aac_loop()` 热切码率时先 `open_aac_encoder(&h_new)` 后 `aacEncClose(&h_aac)`，瞬时双实例占内存过高，应改为先关闭旧实例再开新实例；② `info` 与启动日志增加打印 `esp_reset_reason()`，便于下次一眼区分 `BROWNOUT` 与 `POWERON`。

### [OPEN-017] AAC 热切码率（如 `aac 256` / `aac 320`）触发 Core 1 TWDT 看门狗 5 秒超时重启（100% 软件根因锁定！）
- **发现时间**：2026-12-25 00:43
- **状态**：`✅ 已修复并实机验证（2026-12-25：-O3 + >96k 关 Afterburner + 热切先关后开 + 50 ms 保底让出；真实摇滚实测 AAC 320k/256k/128k 均稳定在 7.9–8.7 ms / 21.3 ms 预算内，连续热切零重启、`paniclog` 为空）`
- **现场取证（`COM80` `paniclog` + `addr2line`）**：
  - `00:43:00.740` 在 Buds 8 Pro（`AAC @ 44.1k, 163840 bps`）执行 `aac 256`，精确 **7.0 秒后**（`5s TWDT + ~2s 重启`）`COM80` 掉线重连；
  - `paniclog` 完整捕获：`Core=1 Exc=4 Addr=0x4016d290 Abort=1`，寄存器 `A0/T0/T1/T2 = 0x5007xxxx / 0x5009xxxx`（全部位于 **PSRAM**！）；
  - `addr2line` 精确定位在 `dit_fft()` (`fft_rad2.cpp:258`) ← `fft()` ← `mdct_block()` ← `FDKaacEnc_Transform_Real()` ← `FDKaacEnc_BlockSwitching()`（Core 1 `a2dp_enc` 编码循环内）。
- **精确根因（三因叠加）**：
  1. **热切先开后关导致 FDK-AAC 挤进慢速 PSRAM**：`run_aac_loop()` 先调用 `open_aac_encoder(&h_new)` 再 `aacEncClose(&h_aac)`，旧实例占着内部 SRAM，新实例被 `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384` 挤进 **PSRAM (`0x5007xxxx`)**，FFT/MDCT 速度骤降 2~3×；
  2. **`AACENC_AFTERBURNER = 1` 在高码率白烧 2× 算力**：叠加 PSRAM 减速后单帧编码耗时超过 `21.3~23.2 ms` 帧预算；
  3. **超时无兜底 `vTaskDelay(1)` 饿死 Core 1 `IDLE1`**：一旦 `dt >= frame_us`（或 `numOutBytes > mtu_budget` 丢包分支），`next_tx_us <= now` 导致循环一次也不休眠，Core 1 Priority 10 连续 100% 霸占 5 秒触发 `TWDT PANIC` 重启！
  4. **重启后短暂连不上 Buds 8 Pro 并非密钥损坏**：`log` 证实重启后耳机旧链路（`hdl=0x802, role=1`）仍处于半开回连竞争态（`rs_disc_pending=1`, `BTA_AV_OPEN_EVT::FAILED status: 5`），约 20 秒后 `supv_to (rsn 0x8)` 超时释放即可直接重连，无需 `unpair`。
- **2026-12-25 17:32 追加实证（单实例冷启默认 AAC 163k CBR 也撞上同一 TWDT！）**：
  - 拔插冷启后未敲 `aac 256`（仅单实例 `163840 bps CBR`），连 Buds 8 Pro 播放真实音乐 28 秒后再次卡顿重启；
  - `COM80` `paniclog` 同样捕获 `Core=1 Abort=1 MEPC=0x4016cfaa (dit_fft)`，寄存器 `A0=0x5003e998` 仍在 **PSRAM**！
  - 证实即便**单实例**，`CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384` 也会在首次创建时把 FDK-AAC 大于 16 KB 的工作数组放入 PSRAM，加上上一版把默认模式从 VBR 改为 **CBR + `AACENC_AFTERBURNER=1`**（且 `codec_fdk_aac` 仅开了 `-O2`），真实复杂音乐下直接突破 `23.2 ms` 帧预算触发 5 秒 TWDT 重启！
  - 同步确认 `codec lc3` 失败原因：`log` 显示 `bonds` 中 `BLE=0`（经典蓝牙配对 Buds 8 Pro 时未衍生出 BLE LTK，且 BR/EDR ACL `hdl=0x802` 仍停留在 Sniff 态），BLE 建链后 `esp_ble_set_encryption()` 触发 `BT_SMP: FOR LE SC` 失败导致本端以 `reason=0x16` 主动断开（需耳机进配对态做一次 `ble scan` + `ble connect` 完成 BLE 绑定）。
- **修复方案（`audio_encoder_pipeline.c` + `codec_fdk_aac/CMakeLists.txt`）**：
  1. `AACENC_AFTERBURNER` 仅在低码率（`<= 96 kbps`）开启，高码率关闭（音质无损、算力直接减半）并将 `codec_fdk_aac` 提至 `-O3`；
  2. 热切改为**先 `aacEncClose(&h_aac)` 再 `open_aac_encoder(&h_aac)`**，并优先将关键 FDK 缓冲/大分配留在内部 SRAM（或验证 `-O3 + AFTERBURNER=0` 后真实音乐耗时压至 `< 10 ms`）；
  3. 在 `run_aac_loop` / `run_ldac_loop` / `run_lhdcv5_loop` 中加入保底让出（距上次 `vTaskDelay` 超过 `50 ms` 强制 `vTaskDelay(1)`），彻底杜绝 Core 1 TWDT 误杀重启。

### [FEAT-002] RX 端支持可选的数字音量增益控制（响应手机 AVRCP 绝对音量与 BLE VCS 音量）
- **提出时间**：2026-12-24 23:35
- **状态**：`✅ 已实现并烧录 RX ota_0（2026-12-25：volmode <bypass|dsp> 已持久化 NVS，bypass 0 dB 直通实测 gain=0.00 dB）`

### [OPEN-018] TX `AAC 48k 320k CBR` 在复杂摇滚峰值单帧超过 A2DP MTU 导致周期性丢帧（`tx_drops=17`）
- **发现时间**：2026-12-25（真实摇滚《一万次悲伤》回环实测发现）
- **状态**：`✅ 已修复并实机验证（2026-12-25：TX drops=0、RX errors=0、dropouts=0，听感评分 37.6 → 98.3，AW Bark-LSD = 0.14 dB）`
- **现象与根因**：
  1. TX 端：48 kHz 1024 采样单帧均值 `853 B`，摇滚瞬态峰值下 FDK-AAC bit-reservoir 突发单帧超过 `mtu_eff ≈ 970 B` 触发丢帧；
  2. RX 端（复测连带定位）：`bta_av_co.c` 的 `bta_av_co_audio_open()` 忽略了 `p_codec_info`（`UNUSED(p_codec_info)`），当快速切换编码触发 `CLOSE + SET_CONFIG + OPEN` 竞态时，`bta_av_co_cb.codec_cfg.id` 滞留在 `BTC_AV_CODEC_LDAC`，导致 `btc_a2dp_sink_handle_inc_media()` 误剥离 AAC LATM 首字节。
- **修复与实机验证**：
  - TX `audio_encoder_pipeline.c`（`open_aac_encoder`）在 CBR 模式下将 `AACENC_PEAK_BITRATE` 钳位至 `max_br_for_mtu`（`safe_mtu_bytes = mtu_budget - 12`）；
  - RX `bta_av_co.c` 新增 `bta_av_co_sync_cur_codec()` 并在 `bta_av_co_audio_open()` 与 `bta_av_co_audio_start()` 双路径同步 `codec_cfg`；
  - 摇滚回归实测：`TX pkts_ok=339, retries=0, drops=0`、`RX frames=366, errors=0`、`Score = 98.3`、`AW Bark-LSD = 0.14 dB`、`dropouts = 0`、`RTT = 189.5 ms`。

### [OPEN-019] RX `LHDC-V5 48k 500k` 3 帧拼包在多编码长跑后出现解码报错（`errors=597`）
- **发现时间**：2026-12-25（真实摇滚回环实测发现）
- **状态**：`✅ 已修复并实机验证（2026-12-25：LHDC 48k 500k 0.0 → 99.9 分 / 0 错；LHDC 96k 900k 93.3 → 100.0 分 / 0 错）`
- **根因**：与 `[OPEN-018]` RX 侧同源！RX `bta_av_co_audio_open()` 未同步 `bta_av_co_cb.codec_cfg`，在高速编码切换后 `codec_cfg.id` 仍为 `LDAC`，导致 `btc_a2dp_sink_handle_inc_media()` 错剥 LHDC 媒体载荷首字节 `hdr[0]`；同时 `audio_decoder_pipeline.c` 中 `decode_lhdcv5_packet()` 对 2 字节头 `[hdr0, seq]` 的拼包与分片路径解析不够严谨。
- **修复与实机验证**：
  - RX `bta_av_co.c` 在 `open/start` 均调用 `bta_av_co_sync_cur_codec()`；
  - RX `audio_decoder_pipeline.c` 重写 `decode_lhdcv5_packet()`：默认严格剥离 2 字节媒体头 `[hdr0, seq]`，并通过 `lhdcv5_frames_fit_exact()` 做精确帧链校验（兼容 1 字节头对端自动回退）；
  - 摇滚回归实测：`LHDC-V5 48k 500k` `RX frames=1566, errors=0, Score = 99.9, AW Bark-LSD = 0.02 dB, dropouts = 0`；`LHDC-V5 96k 900k` `RX frames=1561, errors=0, Score = 100.0, AW Bark-LSD = 0.00 dB, dropouts = 0`。

### [OPEN-020] BLE 2-CIS `LC3plus 96k` 出现精确 1 帧（`10.000 ms` / `960 samples`）左右声道相对偏移
- **发现时间**：2026-12-25（真实摇滚回环实测首次捕获，1 kHz 正弦波因周期为 1 ms 整除 10 ms 无法检出！）
- **状态**：`✅ 已修复并实机验证（2026-12-25：TX+RX 闭环 CIG 锚点对齐后，LC3plus 96k 与 LC3 48k 左右声道偏移均锁定为 0 samples / 0.000 ms，LC3plus 96k 评分 76.3 → 99.6）`
- **根因（双端叠加）**：
  1. **RX 侧**：CIS #0 与 CIS #1 建立相差 ~244 ms，各 CIS 的 `info->seq_num` 独立计数存在 24 帧偏移，不能按 `seq_num` 配对，必须按共享 CIG 锚点时间戳 `info->ts` 配对；
  2. **TX 侧**：起流瞬间两个 CIS 独立入队，可能落在相邻两个 CIG 事件（相差精确 `10.000 ms`），且若无闭环校准会永久保持 1 帧相位差。
- **修复与实机验证**：
  - RX `bt_le_audio_rx.c` 改为以 CIG 锚点时间戳 `info->ts`（容差 `±s_dec_dur_us / 2`，无 ts 时退化到 `esp_timer_get_time()`）对 CIS #0 / CIS #1 精确配对后交错写入立体声环形缓冲；
  - TX `bt_le_audio_tx.c` 在 `stream_sent_cb()` 与 `ble_enc_task()` 跟踪两路 CIS 的 `sdu_ref_time` 与逻辑帧号 `frame_id = done_cnt + skipped`；若实测 `|ref_diff| > period_us / 2`，自动跳过滞后路 1 个排队 SDU（保持 `seq_num` 连续）将双路锁定至同一 CIG 事件；
  - 摇滚回归实测：
    - `BLE LC3plus-HR 96k 400k (2 CIS)`：`L lag = 48204 samp (102.125 ms, corr=+0.99981)`，`R lag = 48204 samp (102.125 ms, corr=+0.99983)`，**`L-R skew = 0 samples (0.000 ms)`**，`Score = 99.6`（原 `76.3`），`AW Bark-LSD = 0.06 dB`，`side_diff = 0.00 dB`，`dropouts = 0`；
    - `BLE LC3 48k 192k (2 CIS)`：`L lag = 24288 samp (106.000 ms)`，`R lag = 24288 samp (106.000 ms)`，**`L-R skew = 0 samples (0.000 ms)`**，`Score = 98.4`（原 `97.7`），`AW Bark-LSD = 0.24 dB`，`dropouts = 0`；
    - 推流中直接 `ble disconnect` 压力测试：TX/RX 均零崩溃、`paniclog` 为空。

### [FEAT-001] 增强 `caps` 协议识别：对本机不支持的私有 A2DP 编码也显示真实协议型号（供 CLI 与上位机 UI 使用）
- **提出时间**：2026-12-23 13:28
- **状态**：`✅ 已实现并烧录（2026-12-24：已覆盖 LHDC-V3/V4/V2、LLAC、MIHC、aptX Adaptive、SSC/SSC-UHQ、L2HC、Opus）`
- **需求说明**：当前对未实现编解码的 `NON_A2DP (type=0xFF)` 仅打印原始 `VID/CID`，建议在 `caps` 与未来上位机协议中映射为易读型号并标注 `(unsupported)`，覆盖实测已见与主流私有编码：
  - `VID=0x053A / CID=0x4C33` (`3A050000 / 334C`) → **`LHDC-V3/V4`**（Savitech；可进一步按 CIE 字节区分 V3 / V4 / LLAC）
  - `VID=0x053A / CID=0x4C32` → **`LHDC-V2`**；`0x4C34` → **`LLAC`**
  - `VID=0x038F / CID=0x4D31` (`8F030000 / 314D`) → **`MIHC`**（小米私有高码率编码）
  - `VID=0x00D7 / CID=0x00AD` (`D7000000 / AD00`) → **`aptX Adaptive`**（Qualcomm，已在 Omni Audio Station 观测到）
  - `VID=0x0075 / CID=0x0103` → **`Samsung Scalable (SSC)`**；`0x0104` → **`Samsung Seamless (SSC-UHQ)`**
  - `VID=0x053A / CID=0x4C35` → 已支持 **`LHDC-V5`**（顺手在 `SF` 打印里补齐 `192k` 显示，已在 Buds 8 Pro 观测到 `SF=0x35`）
  - `VID=0x027D`（Huawei）→ **`L2HC`**；`VID=0x00E0 / CID=0x0001` → **`Opus`**

---

## 四、调试日志追加记录

### 2026-12-22 13:55 — `[OPEN-001]` 取证完成，根因 100% 锁定
- 成功读取 `COM80` 现场：当时 TX 已稳定在 `1MORE BT ANC PRO`（`LDAC @ 96000 Hz, SQ 660k`，已连续编码 `659,045` 帧，`die=59.2 C`），`RTC_NOINIT` 捕获到 **`count=6`** 次重启。
- `addr2line` 反解精确定位到 `bta_av_co_audio_set_pref_mcc()`（`bta_av_co.c:2325` 持锁）→ `bta_av_co_audio_peer_supports_codec()`（`bta_av_co.c:1851`）→ `bta_av_co_audio_codec_reset()` 嵌套重入 `osi_mutex_global_lock/unlock()`（`mutex.c:110`）导致的 `Abort=1`。
- 已将完整证据、机理与最小修复方案记入 `[OPEN-001]`，按要求本轮不改代码，继续长期观测。

### 2026-12-22 18:56 — 记录 `[OPEN-004]`（Baseus Bowie H1i 切不支持编码复现同源死锁）
- 实测读取 `COM80` 确认 **Baseus Bowie H1i**（`41:AA:00:A4:4E:35`）的 `SEID 4` 为 `VID=0x053A / CID=0x4C33`（**LHDC-V3**，非 V5 `0x4C35`），当前 `AAC @ 44100 Hz, 128 kbps` 与 AVRCP 绝对音量运行稳定（`die=54.2 C`）。
- `paniclog` 计数 `count=6 -> 7`，栈帧 `0x40075f6a <- 0x400767a8` 证实与 `[OPEN-001]` 完全同源（无匹配 SEP 时 `bta_av_co.c:1851` 持锁重入 `osi_mutex_global_lock`），同时登记应用层缺少“切不支持编码前置校验直接拒切保播放”的逻辑缺口为 `[OPEN-004]`。

### 2026-12-22 21:25 — 记录 `[OPEN-005]`（跨耳机切换主动回连 AAC 音调偏低根因锁定）
- 读取 `COM80` 确认无新增重启（`paniclog` 仍为 `count=7`），`stats` 显示编码器实际运行在 `AAC (48000 Hz)`。
- 核对 `bta_av_co.c:1205-1220` 与 `btc_av.c:2484-2501` 锁定 100% 根因：Bluedroid 冷启动默认的 `btc_av_m24_default_config` 即为 `44.1 kHz`；TX 作 `AVDT_TSEP_SRC` Acceptor 接受 GX60 的 `AAC 48 kHz` `SetConfig` 时未更新 `bta_av_co_cb.codec_cfg`，导致即便冷启动断电重启，只要耳机主动回连，LATM 头依然被写成 `44.1 kHz` 而编码器按 `48 kHz` 编码（`44.1/48 = 0.91875×` 降调）。用户随后验证“拔插 TX / 重启耳机无效、`forget all` 后由 TX 主动连回来即正常”，与该机理 100% 吻合。已更新归档至 `[OPEN-005]`。

### 2026-12-23 13:28 — 记录 Redmi Buds 8 Pro 实测（`[OPEN-006]`、`[OPEN-007]`、`[FEAT-001]`）
- **正向验证**：Redmi Buds 8 Pro（`9C:CD:42:CC:52:56`）实测 **AAC 与 LHDC-V5 均播放正常**（验证此前 LHDC-V5 20 ms 修复有效）。
- **异常记录（已 100% 现场实证）**：成功读取 `COM80` 未破坏现场，证实 `ble status` 永久卡死在 **`State : CONNECTING (hdl=65535)`**、`paniclog` 为空；`ble list` 完整抓到 Buds 8 Pro 两只耳机均为 `type=0` 公有地址（`9C:CD:42:CB:F8:FF` 与 `9C:CD:42:CC:52:56`）且带全套 `[ASCS CAS TMAS PACS CSIS BASS RSI] ctx=0x1fff1fff` 标签，同时在 `bonds` 中补全了 GX60 地址 `50:40:17:00:01:F3`。已完整更新至 `[OPEN-006]` 与 `[OPEN-007]`。
- **新特性归档**：登记 `[FEAT-001]`，支持在 `caps` 与未来 UI 中友好显示 `LHDC-V3/V4`、`MIHC`、`aptX Adaptive` 等未支持私有编码名称。

### 2026-12-23 13:43 — 记录 `[OPEN-008]`（`ble disconnect` 空指针崩溃根因锁定）与 `[OPEN-009]`（Buds 8 Pro BLE 无声及 VCP/MCP 缺失）
- 用户在拔插 + `forget all` 后成功通过 `ble connect` 与 Redmi Buds 8 Pro 完成 BLE 绑定（`[LE 0] 9C:CD:42:CC:52:56 key_mask=0x03`）并进入 `STREAMING LC3 @ 48000 Hz, 10000 us, 192 kbps (2 CIS)`，但耳机无声音、按键无效，执行 `ble disconnect` 崩溃重启。
- 读取 `COM80` `paniclog` 并用 `addr2line` 精确定位到 `bt_bap_remove_iso_data_path`（`Load access fault`, `MTVAL=0x60`）：应用层 `iso_gap_app_cb(ACL_DISCONNECT)` 抢在 `unicast_client_disconnected()` 之前将 `s_sinks[i].stream` `memset` 清零导致空指针解引用。已归档至 `[OPEN-008]` 与 `[OPEN-009]`。

### 2026-12-23 13:58 — `[OPEN-009]` 根因彻底锁定（`ble status` 证实 `enc=0, sdus_ok=0`）
- 用户按建议执行 `ble status` 证实状态为 `READY`、`enc=0, sdus_ok=0`，且先执行 `ble stream stop` 确实不再崩溃（反向验证 `[OPEN-008]`）。
- 100% 确认静音原因：单只 Buds 8 Pro 耳机虽暴露 `ASE=2`，但物理仅支持单耳 1 路 CIS；CIS #0 起来后误打 `[BLE] STREAMING`，CIS #1 失败导致 `started_cnt (1) < s_target_cis_cnt (2)`，`ble_enc_task` 从未启动；`ble stream stop` 释放流后耳机因空闲省电主动断开 BLE ACL。已更新至 `[OPEN-009]`。

### 2026-12-23 14:09 — 记录 `[OPEN-010]`（Buds 8 Pro LHDC-V5 900k 卡顿现场取证）
- 抓取 `COM80` 完整指标：`mtu=666`、`Core0=20.7% / Core1=55.5%`、`avg=2441 us (48.8%)`、`die=54.2 C`、`pkts_ok=19053, retries=1226, drops=1191`。
- 排除 CPU 瓶颈，确认为 `mtu=666` 下 900k 退化为 200 pkt/s（5 ms/包）导致 2-DH5 空口饱和与 TWS 转发丢包；降档至 500k/320k 拼 2~3 帧/包后空口压力减半恢复流畅。已归档至 `[OPEN-010]`。

### 2026-12-23 14:25 — `[OPEN-010]` 追加 900k 实时对比（证实“不同乐段卡顿差异”确与编码尖峰相关）
- 忘记重配后 Buds 8 Pro `mtu` 仍为 `666`；900k 96 kHz 实测 `Core 0=38.9% / Core 1=68.9%`、`die=67.2 C`、`avg=2690 us`、**`max=29006 us`**（单帧超 5 ms 预算 5.8×），`drops=2318`。证实复杂乐段触发 LHDC-V5 编码耗时尖峰 + 200 pkt/s 空口队列突发的双重叠加效应，已更新至 `[OPEN-010]`。

### 2026-12-23 17:20 — 记录 `[OPEN-011]`（`forget all` 未清底层绑定）与 `[OPEN-012]`（BLE 退出未恢复 BR/EDR `CONNECTABLE`）
- 读取 `COM80` 确认 GX60（`50:40:17:00:01:F3`）在 `unpair` 重连后工作正常（`AAC @ 48000 Hz`, `AC_INT=6, HID=5, pt_rx=5`, `die=50.2 C`），且 `bonds` 仍保留全部 6 条 BR/EDR 与 3 条 BLE 密钥，证实并非耳机冲突，而是 `forget all` 仅清记忆列表未清底层绑定（`[OPEN-011]`）。
- 同时定位到 Buds 8 Pro 无法主动回连的直接代码原因：此前 `ble connect` 关闭了经典蓝牙 `CONNECTABLE`，而 `ble_enc_task` 未启动导致 `ACL_DISCONNECT` 后未恢复 Page Scan（`[OPEN-012]`）。已全部归档。

### 2026-12-23 20:10 — 记录 `[OPEN-013]`（AAC 码率限制与 VBR 映射核实）与 `[OPEN-005]` 周期性错位机理解析
- 核实 `audio_encoder_pipeline.c:695-740`：确认 `aac 320` 在 GX60 上被耳机 SEP 上限 `131072 bps` 截断，且 `aac 1` 被硬下限 `64k` + 默认 `VBR mode 1`（实产 ~80–110 kbps）覆盖，外加 `aac` 命令当前非热生效，解释了听感无差异的原因。已登记优化项 `[OPEN-013]`。

### 2026-12-24 23:36 — 记录 RX 端 `[OPEN-014]`（静置断连取证）与 `[FEAT-002]`（RX 数字音量控制开关）
- 读取 `COM81` 确认 RX 连续运行 7.83 小时零崩溃（`paniclog` 为空、`FreeHeap=92903 B`、`die=45.5 C`、`LDAC errors=0`），且固件无主动断连代码，排除 RX 崩溃/主动踢断；同时记录因 `COM81` 缺少 `ACL_DISCONNECT reason` 转发无法区分手机踢断（`0x13`）与射频超时（`0x08`），登记 `[OPEN-014]`。
- 证实 RX 已正常接收手机 36 次 AVRCP 绝对音量调节（`vol=25/127`），但当前刻意保持 0 dB 直通未做 PCM 增益，登记 `[FEAT-002]`（`volmode <bypass|dsp>`）。

### 2026-12-24 23:55 — TX 全量 Bug 修复合入、烧录 `ota_0` 并完成首轮上机回归验证
- **代码改动（共 6 个文件，增量编译零警告，`esp32s31_a2dp_ble_tx.bin` = `0x247270` 字节，已通过 WinUSB IAP 写入 TX `ota_0`，未动 RX）**：
  - `components/bt_ldac_ext/bluedroid_patch/bta_av_co.c`：拆分 `bta_av_co_audio_codec_reset_unlocked()` 根除 `[OPEN-001]`；在 `bta_av_co_audio_open()`、`getconfig()`、`set_pref_mcc()` 全路径同步 `bta_av_co_cb.codec_cfg` 根除 `[OPEN-005]`。
  - `main/bt_a2dp_mgr.{h,c}`：新增 `bt_a2dp_mgr_connect_with_codec()`（`[OPEN-003]`）、不支持编码前置 SEP 拦截（`[OPEN-004]`）、LHDC `AUTO`（`idx=13`）（`[OPEN-010]`）、GAP 鉴权失败自动删旧键（`[OPEN-011]`）、AAC 24–320k 默认 CBR + `force` + 热生效触发（`[OPEN-013]`）。
  - `main/audio_encoder_pipeline.{h,c}`：支持 `audio_encoder_pipeline_set_aac_params()` 运行中无缝重开 FDK-AAC，支持 24–320 kbps CBR/VBR 与 `force` 突破对端 SEP 标称码率上限（仍受 MTU 保护）。
  - `main/uac2_console.c`：落地 `[FEAT-001]`（`caps` 厂商编码友好名称）、`forget` 联动清理 BR/EDR+BLE 密钥、`lhdc auto` 与 `codec lhdc 500` 简写、`aac <24..320> [cbr|vbr] [force]`。
  - `main/bt_le_audio_tx.c`：发起扫描改为 50% 占空比（`48/24`）+ 10s 连接超时并全路径恢复 `ESP_BT_CONNECTABLE`（`[OPEN-006/012]`）；`ble disconnect` 先释放 BAP/CIS 再断 ACL 且 `ACL_DISCONNECT` 延迟 150 ms 清理流结构（`[OPEN-008]`）；按 `uc_location_cb` 单声道识别单耳 TWS 走 1-CIS Mono 编码，且仅在 `ble_enc_task` 启动后打印 `[BLE] STREAMING`（`[OPEN-009]`）。
- **上机回归实测（`COM80`）**：
  - `[OPEN-006/012]` **PASS**：`ble connect 00:11:22:33:44:55` 精确在 10 s 触发 `[BLE] Connect timeout (10 s) -> IDLE (Classic BT connectable restored)` 并回到 `IDLE`。
  - `[OPEN-008]` **PASS**：TX 连 RX 进入 `BLE LC3 (2 CIS)` 推流 `620 SDUs (err=0, late=0, lead=13270 us)` 后直接执行 `codec aac 48000` 触发 `ble disconnect`，日志完整记录 235 ms 内依次停编码 → 释放 SNK #0/#1 → 断 CIS #0/#1 → 断 ACL，**零崩溃、`paniclog` 为空**。
  - 注：本次回归时 RX 正连着用户手机播放 LDAC 96k、Omni 离线，故经典 A2DP 侧的 `[OPEN-001/004/005/009/013]` 实耳复核已就绪，用户打开手头耳机即可直接体验验证。


### 2026-12-25 19:20 — TX & RX 修复全部烧录验证 + 真实音乐（《一万次悲伤》1:43–2:26）13 档全编码 CPU 与人耳听感评测
- **TX 修复与烧录（`esp32s31_a2dp_ble_tx.bin` = `2,465,808 B`, CRC32 `0x990812CB` -> `ota_0`）**：
  - `[OPEN-017]` **PASS**：`codec_fdk_aac` 升级 `-O3`、`>96 kbps` 关闭 `AACENC_AFTERBURNER`、热切改为先关后开、全 5 路经典编码循环加入 50 ms 保底 `vTaskDelay(1)`；真实摇滚实测 `AAC 48k 320k/256k/128k CBR` 编码耗时骤降至 **`7.91–8.70 ms`**（峰值 `<= 10.17 ms / 21.33 ms` 预算），连续热切零重启、`paniclog` 为空。
  - `[OPEN-009]` **已烧录待 Buds 8 Pro 复测**：单耳检测改为 `loc_ch == 1 || (has_fl != has_fr)` 通吃 Buds 8 Pro 左右耳（`0x0401`/`0x0802`），并增加 CIS #1 失败时自动回退 1-CIS 保流与 `info` 复位原因显示。
- **RX 修复与烧录（`esp32s31_a2dp_ble_rx.bin` = `2,509,328 B`, CRC32 `0x1575C9FB` -> `ota_0`）**：
  - `[OPEN-015]` **PASS**：BLE 停流自动恢复 Classic A2DP 采样率、`STARTED` 复同步、切采样率自动清空环形缓冲；
  - `[OPEN-014]` **PASS**：新增 32 条带时间戳与 HCI Reason 的 `events` 日志与 `[EVT]` 串口实时推送（实测完整捕获全部 32 条切换与 `reason=0x13/0x116`）；
  - `[FEAT-002]` **PASS**：新增 NVS 持久化 `volmode <bypass|dsp>` 开关（`bypass` 模式实测 `gain=0.00 dB` 直通）。
- **真实音乐 13 档全编码回环实测（事件驱动 WASAPI Exclusive 24-bit，`discont=0`，完整报告见 `docs/REAL_MUSIC_CODEC_BENCHMARK.md`）**：
  - 全程 13 档一次跑通，TX/RX `paniclog` 均为空，满载芯片温度 TX `48.2–54.2 ℃` / RX `46.5–48.5 ℃`；
  - **高分梯队（几乎透明）**：`LDAC 48k HQ (98.6)`、`aptX-HD (98.6)`、`aptX (98.6)`、`SBC bp53 (98.6)`、`SBC-XQ 600k (98.2)`、`BLE LC3 48k 192k (97.7)`、`AAC 48k 256k CBR (97.6)`、`LDAC 96k HQ (96.9)`、`AAC 128k CBR (95.0)`、`LHDC-V5 96k 900k (93.3)`；
  - **真实音乐新揪出 3 个正弦波测不出的隐患（已登记）**：`[OPEN-018]` AAC 320k CBR 峰值单帧超 A2DP MTU 丢 17 帧；`[OPEN-019]` RX `LHDC-V5 48k 500k` 多编码长跑后 3 帧拼包解码报错（`FreeHeap min=1960 B`）；`[OPEN-020]` RX 2-CIS `BLE LC3plus 96k` 左右声道精确相差 1 帧（`10.000 ms / 960 samples`）。

### 2026-12-25 23:55 — `[OPEN-018/019/020]` 全项彻底修复与真实摇滚复测全绿 + `[OPEN-007]` BLE Audio TWS 双耳协同框架落地
- **TX 固件更新（`esp32s31_a2dp_ble_tx.bin` = `2,481,456 B` -> `ota_0`）**：
  - `main/audio_encoder_pipeline.c`：`open_aac_encoder()` CBR 下钳位 `AACENC_PEAK_BITRATE` 至 `max_br_for_mtu`，根除 `[OPEN-018]`；
  - `sdkconfig.defaults` / `sdkconfig`：开启 `CONFIG_BT_ACL_CONNECTIONS=3` 与 `CONFIG_BT_CSIP_SET_COORDINATOR`（含加密 SIRK 支持）；
  - `main/bt_le_audio_tx.{h,c}` + `main/uac2_console.c`：落地 `[OPEN-007]` 双耳 TWS 立体声协调器（双 BLE ACL + 统一 2-CIS CIG + `FL`/`FR` 声道精确分流 + CSIP/SIRK/RSI & OUI 自动配副耳 + `ble connect <idx0> [idx1]` 手动双连 + 7 s 单耳回退），并加入基于 `sdu_ref_time` 的双 CIS 闭环 CIG 锚点同步根除 TX 侧 `[OPEN-020]`。
- **RX 固件更新（`esp32s31_a2dp_ble_rx.bin` = `2,510,656 B`, CRC32 `0x5EB00DBE` -> `ota_0`）**：
  - `components/bt_ldac_rx_ext/bluedroid_patch/bta_av_co.c`：新增 `bta_av_co_sync_cur_codec()` 并在 `open/start` 同步 `codec_cfg`，根除快速切编码时残留 `LDAC` 导致错剥 AAC/LHDC 首字节的深层竞态；
  - `main/audio_decoder_pipeline.c`：规范 `decode_lhdcv5_packet()` 2 字节媒体头解析与 `lhdcv5_frames_fit_exact()` 精确校验；
  - `main/bt_le_audio_rx.c`：将 2-CIS 左右声道配对由 `seq_num` 改为 CIG 锚点时间戳 `info->ts` 配对，根除 RX 侧 `[OPEN-020]`。
- **真实摇滚回归实测（`《一万次悲伤》` WASAPI Exclusive 24-bit，`discont=0`，360 MHz，完整对比表见 `docs/REAL_MUSIC_CODEC_BENCHMARK.md` 第四节）**：
  - `AAC 48k 320k CBR`：`37.6 → 98.3`（`TX drops=0, RX errors=0, dropouts=0, AW Bark-LSD=0.14 dB`）；
  - `LHDC-V5 96k 900k`：`93.3 → 100.0`（`RX errors=0, dropouts=0, AW Bark-LSD=0.00 dB`）；
  - `LHDC-V5 48k 500k`：`0.0 → 99.9`（`RX frames=1566, errors=0, dropouts=0, AW Bark-LSD=0.02 dB`）；
  - `BLE LC3plus-HR 96k 400k (2 CIS)`：`76.3 → 99.6`，**`L-R skew = 0 samples (0.000 ms)`**（原 `960 samples / 10.000 ms`），`side_diff = 0.00 dB`；
  - `BLE LC3 48k 192k (2 CIS)`：`97.7 → 98.4`，**`L-R skew = 0 samples (0.000 ms)`**；
  - 推流中直接 `ble disconnect`：TX/RX `paniclog` 均为空。

### 2026-12-26 13:08 — 阶段 0+1+2 全线落地：TX BLE TWS 完善 & VCP 音量同步 + Core 1 浮点 DSP 引擎 + 原生 Windows 上位机 `ESP32S31_Audio_Studio.exe`
- **商业 TWS 耳机双耳 BLE Audio 实测里程碑**：
  - **Redmi Buds 5 Pro**：`ble connect 0` 一次自动 CSIS 寻副耳（`size=2, rank=1`）并进入 `2 CIS TWS stereo` 播放成功；
  - **Redmi Buds 8 Pro**：`ble connect 0 1` 成功建立 `Peer #0 (56 Right) + Peer #1 (FF Left)` 2-CIS TWS 立体声，连续实测 `113,026 SDUs (~9.4 min)` 零错零迟（`err=0, late=0, lead=10644 us, die=50.2 C`）；同时日志定位到单命令 `ble connect 0` 先连副耳 `FF (rank=2)` 时主耳 `56` 返回 `HCI 0x1e` 以及耳机调音量触发 `drop notif, handle 0x4402`（未注册 VCP Client）。
- **TX 固件阶段 0+1 升级（`esp32s31_a2dp_ble_tx.bin` = `2,511,472 B`, CRC32 `0x891D560B` -> `ota_0`，空闲内部堆 `190.5 KB`，`paniclog` 为空）**：
  - **阶段 0（BLE TWS & VCP）**：开启 `CONFIG_BT_VCP_VOL_CTLR=y`，推流 350 ms 后自动发现双耳 VCS，将耳机端音量/静音变更镜像同步至双耳并推送至 Windows `FU2`，同时 Windows 滑块反向同步至双耳且保持 0 dB 直通；新增 CSIS 缓存未命中 3 s 自动补扫、按 `rank=1` 主耳优先排 `CIS #0`、`HCI 0x1e` 单次重试兜底；
  - **阶段 1（Core 1 FPU 实时 DSP + WinUSB 协议）**：新增 `main/audio_dsp.{h,c}`（`-O3` 硬件 FPU，挂接 `pull_pcm_s32` 统一覆盖 Classic 与 BLE 全编码，支持 10 段自定义 Biquad EQ、虚拟低音、人声/高频谐波激励、防削波软限幅器、4 模块自由调序、零爆音双缓冲切换、Bypass 零开销直通、NVS 掉电持久化与实时 L/R 峰值/GR 遥测）；扩展 `main/s31_ctrl_proto.h` 与 `uac2_console.c` 支持 `0x2B..0x4F` 全套 WinUSB 二进制控制/DSP 帧与 `dsp` 串口命令。
- **阶段 2（原生 Windows 白底黑字可视化上位机）**：
  - 工程目录：`esp32s31_host_app/`，MinGW-w64 `g++ 16.1.0` 静态编译单文件 [ESP32S31_Audio_Studio.exe](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_host_app/ESP32S31_Audio_Studio.exe)（**`779.7 KB`**，实机常驻私有内存 **`28.79 MB`**，零运行库依赖）；
  - 直连 WinUSB Bulk 接口（与 `COM80` 串口互不抢占！），提供 **蓝牙连接与编码精调**（含记忆设备类别、AAC 24–320k CBR/VBR/Force、SBC-XQ、LDAC/LHDC/BLE 参数）、**Direct2D 60 fps 可视化 10 段 Biquad EQ + 虚拟低音/激励/调序/预设/NVS 保存**、**WinUSB 免拆固件管理与升级** 三大页面；
  - 实机自检：`OP_INFO / OP_BT_STATUS / OP_BLE_STATUS / OP_SYS_TELEM / OP_DSP_GET / OP_DSP_SET / OP_DSP_SAVE` 全项 100% PASS。

### 2026-12-26 15:48 — 根除 100 bpm 规律 POP 音 + Core 0 IRAM 块级 DSP 4× 提速 + NVS 记忆编码能力表 + 上位机 EQ 实时提交
- **100 bpm 规律 POP 音根除（`missed_uf: 1475 → 0`）**：
  - 根因：`S31_OP_SYS_TELEM` 轮询路径调用 `cpu_prof_measure_window()` → `uxTaskGetSystemState()` 触发双核调度停顿；
  - 修复：`cpu_prof.c` 新增 `cpu_prof_get_fast_snapshot()`，直接用 `vTaskGetInfo(IDLE0/1, pdFALSE, eReady)` 读取空闲任务 1 us 计数（耗时 `< 0.5 us`、无 `vTaskSuspendAll()`）；实机开启上位机轮询 + 96 kHz/24-bit 推流 `164,286` USB ISO 微帧包，**`missed_uf = 0`**！
- **DSP 搬迁至 Core 0 + `IRAM_ATTR` 块级 FPU 重构**：
  - `audio_dsp.c` 改为 `IRAM_ATTR` 块级寄存器流水 + 无除法多项式软削波，并从 Core 1 搬迁至 Core 0 `audio_encoder_pipeline_push_usb_pcm()`（`uac_pump`）入流侧执行；
  - 实机 96 kHz 全开 **EQ + 虚拟低音 + 谐波激励 + 限幅器** 测得仅 **`avg=152 us / max=154 us`（每 1 ms 仅占 Core 0 `15.2%`，Core 1 占用 `0.0%`）**，360 MHz 下 96 kHz LDAC 990k HQ + 满载 DSP 双核均稳压 70% 以下。
- **NVS 记忆编码能力表 & Acceptor 1-SEP 安全切编码**：
  - `bt_mem_dev_t` 新增 `cap_mask`（零结构体扩容），持久化首次配对发现的完整编码列表；耳机主动回连仅报 1 SEP 时按 NVS `cap_mask` 校验，并跳过注定失败的带内重配直接走 TX 主动重连切换至目标编码。
- **上位机 EQ 实时生效修复**：
  - `eq_canvas.cpp` / `main_window.cpp` 在 `WM_LBUTTONUP` / `TB_ENDTRACK` / 滚轮 / 右键强制立即提交，拖动 EQ 时自动启用 DSP 总开关，且采样率对齐 Core 0 实际 `dsp_rate_hz`；单文件 **`781.1 KB`**，实机常驻私有内存 **`28.74 MB`**。

### 2026-12-26 18:14 — `[FIXED-005]` 反汇编彻底破译 S31 控制器 `enc_mode==0` 断言，改用标准加密前 `HCI_Accept_Connection_Request(MASTER)` + 修复建流初期音量爆音
- **反汇编破案**：对照崩溃调用栈精确反汇编 `olc_acl_rsw_req` 与 `olc_acl_enc_config`，确认 S31 控制器第 819 行断言 `acl->enc_mode == 0`（偏移 `71`）。原 `BTA_AV_FEAT_MASTER` 在加密后发起 Role Switch 必然撞断；而非标拒接（`0x0D`）会触发对端 Page Collision（`0x0409 Cmd Disallowed` / `0x0b Conn Exists`）并破坏 GX60 自动回连。
- **终极修改**：
  - `bluedroid_patch/l2c_link.c`：移除拒接钩子，在 `l2c_link_hci_conn_req()` 入站瞬间（未加密、`enc_mode == 0`）直接走标准 `HCI_Accept_Connection_Request(bd_addr, HCI_ROLE_MASTER)` 完成主从切换；
  - `main/bt_a2dp_mgr.c`：清理所有非标拒接/弹回逻辑；新增 `restore_usb_digital_volume()`，在断连、A2DP 刚 `STARTED` 且 AVRCP 未就绪、AVRCP 断开时保持 Windows 数字衰减，待 AVRCP `SET_ABSOLUTE_VOLUME_RSP` 确认后再切 0 dB 直通，根除建流初期大音量冲击。
- **烧录与实测**：`esp32s31_a2dp_ble_tx.bin`（`2,513,920 B`, CRC32 `0x1F2871B9`）刷入 TX `ota_0`；重启瞬间 **GX60 主动自动回连一次通过**，日志实证 `role=MASTER`、`AVRCP CT=1 TG=1 AbsVol=1`、`pkts_ok=942, retries=0, drops=0, missed_uf=0`、`paniclog` 为空。

### 2026-12-26 18:43 — `[FIXED-005]` 终极收官：商业 Dongle「纯主动 Master 模式 + 2.5 s 多设备轮询自动回连引擎」落地 + 建流防爆音双耳机实测通过
- **实测确认**：
  - 用户已实测确认 **GX60 与 1MORE 建流初期的“大音量冲击”彻底修复**；
  - 1MORE 加密前 `HCI_Accept_Connection_Request(MASTER)` 实测暴露 S31 预览版控制器（Orca BR/EDR `[57b4495]`）第二处 Role Switch 缺陷：`OLC: supv_to:64 / rsw instant passed!` 后泄漏 LMP 进程槽（`OLM_PROC: r_olm_proc_alloc malloc proc failed!`）导致 `Media START failed (ack=1)` 假死。
- **终极工程方案（零触发 `olc_acl_rsw`）**：
  - `bluedroid_patch/l2c_link.c`：还原标准角色判断；
  - `main/bt_a2dp_mgr.{h,c}` & `main/bt_le_audio_tx.{h,c}` & `main/uac2_console.c`：
    1. 默认扫描模式改为 `ESP_BT_NON_CONNECTABLE / NON_DISCOVERABLE`（并统一收口 `bt_le_audio_tx.c` 全部 9 处扫描模式恢复至 `bt_a2dp_mgr_restore_scan_mode()`），彻底禁止耳机反向 Page 触发 S31 控制器 Role Switch；
    2. 新增主动 Master 自动回连引擎（`BT_AUTORECONN_CYCLE` 默认轮询最近 3 台记忆耳机、`BT_AUTORECONN_LAST` 仅最近 1 台、`BT_AUTORECONN_OFF` 关闭，NVS 持久化，命令行 `autoreconn <cycle|last|off|resume>`）；
    3. 后台轮询使用 `esp_bt_gap_set_page_timeout(0x0FA0)`（2.50 s 短超时）加速多耳机切换，静默不刷屏；手动 `disconnect` 自动暂停不抢占，手动 `connect` 无缝抢占后台回连，BLE 活跃/扫描期间自动退让。
- **烧录与自检**：`esp32s31_a2dp_ble_tx.bin`（`2,516,320 B`, CRC32 `0x6F737BD2`）刷入 TX `ota_0`，`COM80` 验证 `AutoReconn=CYCLE (2.5s page timeout)`、`360 MHz` / `48.2 ℃` / `FreeHeap=184.1 KB` / `paniclog` 为空，上位机已重启。

### 2026-12-26 19:08 — `[FIXED-005]` 升级为「常开 `CONNECTABLE`（零 Role Switch）+ 高码率 LDAC/LHDC 按需 Master 弹回」混合模式
- **纯主动模式实测复盘**：在 `NON_CONNECTABLE` 下，GX60 开机后前 ~85 秒持续主动 Page TX 而不开 Page Scan，导致 TX 连续 17 次 `PAGE_TIMEOUT`，直到 ~1 分钟后 GX60 切回 Page Scan 才在 1.25 s 连上；1MORE 待机仅 60 s 更难命中。
- **混合模式实现（`main/bt_a2dp_mgr.c`）**：
  1. 恢复默认 `ESP_BT_CONNECTABLE`（零 Role Switch，永不触发 S31 控制器两处 `olc_acl_rsw` Bug），`autoreconn` 默认切为 `OFF`（NVS 键 `ar_mode2`，随时可手动开启）；
  2. **AAC / SBC / aptX 耳机（GX60 / H1i 等）**：开机 1~2 秒直连即播，零弹回、零等待；
  3. **LDAC / LHDC-V5 高码率耳机（1MORE 等）以 `role=SLAVE` 连入时**：抑制推流 → 临时切 `NON_CONNECTABLE` 防 Page 碰撞 → 等 `600 ms` 优雅断 A2DP + 拆 Slave ACL → 按 `2.5 s` 短超时最多 4 次重试（`500/800/1200/1600 ms`）以原生 Master 反向回连 → 完成后自动恢复 `CONNECTABLE`。
- **烧录与双耳机实测闭环（✅ PASS）**：`esp32s31_a2dp_ble_tx.bin`（`2,517,776 B`, CRC32 `0xA334BA86`）刷入 TX `ota_0`；
  - **GX60**：重启 6 秒内秒连即播（`AAC 48k, AVRCP CT=1 TG=1 AbsVol=1, pkts_ok=206, retries=0, drops=0`，零弹回）；
  - **1MORE**：实测 `256.0 s` 以 `role=SLAVE` 连入 → `600 ms` 优雅断链（零 `alarm_set` 报错）→ `258.28 s` 第 `1/4` 次回拨仅 **`0.35 s`** 接通 → `259.23 s` 切换为 **`role=MASTER`** 并完整扫出 **6 SEP** + **LDAC 96 kHz 990k HQ** + **AVRCP 双向绝对音量 `51/127 (-13.5 dB)`**，实测 `pkts_ok=33,633, retries=0, drops=3`，`paniclog` 为空！

### 2026-12-26 19:46 — 统一模块化 DSP V2 引擎（TX + RX）与 WebView2 Fluent 浅色上位机上线
- **模块化槽位制 DSP V2 引擎（TX / RX 共用 `audio_dsp.{h,c}` + `s31_ctrl_proto.h`）**：
  - 统一 `s31_dspv2_cfg_t`（`1,424 B`，`S31_OP_DSPV2_GET/SET/SAVE = 0x50..0x52`，WinUSB 缓冲扩至 `2048 B`），支持 **8 个自由拖拽重排与可复制（多实例）槽位**，包含全部 **8 种音频模块**：
    1. `PEQ`（10 段参数均衡 × 8 种滤波形态，支持多 PEQ 块串联叠加至 20+ 段）
    2. `Gain / M-S`（模块增益、左右平衡、M/S 立体声宽度、单声道合并、L/R 反相）
    3. `BS2B Crossfeed`（Bauer 耳机自然交叉馈送，内置 Default / CMoy / Jan Meier 预设）
    4. `Virtual Bass`（心理声学虚拟低音 + 次声波保护高通 HPF）
    5. `Harmonic Exciter`（电子管偶次 / 磁带奇次 / 高频空气感三模式谐波激励）
    6. `Auto-Loudness`（Fletcher-Munson 小音量动态等响度补偿）
    7. `RMS Compressor`（软拐点压缩器 / 夜间收听模式，带 `comp_gr_x10` 实时衰减表头）
    8. `Peak Limiter`（包络防削波限幅器，带 `lim_gr_x10` 实时衰减表头）
  - UID 匹配状态保留保证拖拽/调参无爆音，`master_enable=0` 时 0 dB 零拷贝直通；NVS 键 `s31_dsp/cfg_v2` 掉电保存，向下兼容 V1 `0x40..0x42`。
- **TX & RX 固件构建与 TX 实机验证（✅ PASS）**：
  - **TX**（`esp32s31_a2dp_ble_tx.bin`, `2,523,920 B`, CRC32 `0x3F110D1B`）：刷入 `ota_0` 实测 `DSPV2_GET/SET` 1,424 B 闭环成功，实测 **双 PEQ（20 段）+ 限幅器 @ 96 kHz** 运行仅 `avg=43 us / max=73 us`，`Core0=1.9% / Core1=3.2% @ 360 MHz, Die=44.2 °C`，`paniclog` 为空；新增 `S31_OP_CLI_EXEC (0x4F)` 文本回显；
  - **RX**（`esp32s31_a2dp_ble_rx.bin`, `2,531,456 B`）：已接入 `audio_backend_a2dp_rx_push_pcm()`（同时覆盖 Classic 7-Codec 与 BLE LC3/LC3plus）、移植零停顿 `cpu_prof_get_fast_snapshot()`、新增 WinUSB `0x2F` 遥测、`0x50..0x52` DSP V2、`0x58/0x59` RX 状态与控制及 `dsp` CLI；待用户插入 RX 后可在上位机一键 IAP 刷入。
- **WebView2 Fluent 浅色上位机（`esp32s31_host_app/ESP32S31_Audio_Studio.exe`, `2,983 KB`）**：
  - 采用 Alternative A2DP Driver 风格浅灰侧栏（`#F3F3F3` + `#0067C0` 指示条）+ 纯白主内容区，支持 **TX (`0x31B4`) / RX (`0x31B6`) / IAP (`0x31B0`) 多设备热切换**；
  - 线性模块化 DSP 机架支持拖拽重排、复制、删除、单块旁路、高 DPI Canvas 实时 EQ 拖拽（含多 PEQ 叠加总响应橙色虚线）、AutoEQ 文本粘贴、JSON 导出/导入、实时表头与一键 NVS 保存；
  - **系统托盘真销毁 WebView2 实测**：窗口打开时 6 个 `msedgewebview2.exe` 进程占用 `381.93 MB WS`；点击关闭 `X` 缩入托盘后 **WebView2 子进程数归零（`0 个 / 0 MB`）**，主进程工作集降至 **`3.43 MB`**，且单击托盘图标可正常唤醒重建界面。

### 2026-12-26 22:45 — 多段分频 DRC + USB 无 SOF 低功耗熄灯 + 落雪风无边框扁平 UI/UX 全面重构（v2.1）
- **新增限频 / 多段动态范围压缩器 (`S31_MOD_DRC = 9`, TX & RX 同步)**：
  - 复用 `s31_dspv2_slot_t.p.raw[160]`（`116 B <= 160 B`，零协议扩容），支持 **全频 / 2 分频 / 3 分频** 三模式，支持 **Butterworth 12 dB/oct（互补零失真求和）** 与 **Linkwitz-Riley 24 dB/oct（3 段含低频全通相位对齐）**，每频段独立 `Pregain / Threshold / Ratio (1..100:1) / Attack / Release / Knee / Makeup / Bypass`；
  - **TX 实机 96 kHz 压测**：启用 PEQ + Limiter + **3 分频 Linkwitz-Riley 24 dB/oct DRC** 总 DSP 耗时仅 **`169 / 172 us`**（每 1 ms 仅占 Core 0 `16.9%`），`paniclog` 为空；TX (`2,529,200 B`, CRC32 `0x693EC389`) 已烧入 `ota_0`，RX (`2,536,288 B`) 零报错编好待一键刷入。
- **USB 无 SOF 熄灯 + 40 MHz 低功耗模式（TX & RX 同步 `cpu_oc.{h,c}` + `uac2_led.{h,c}` + `uac2_device.c`）**：
  - `tud_suspend_cb()` 停发 SOF 经 `500 ms` 防抖（或未枚举超 `6 s`）后自动熄灭 SK6812MINI-HS RGB LED，并将 CPU/MEM/SYS/APB 无毛刺切换至 `XTAL 40 MHz`（USB HS PHY / BBPLL 保持在线）；主机恢复 SOF（`tud_resume_cb` / `tud_mount_cb`）后 `2 us` 内瞬时恢复 `360 MHz` 与灯效，彻底免插拔。
- **落雪音乐风无边框扁平 WebView2 上位机重构（`ESP32S31_Audio_Studio.exe`, `2,963.5 KB`）**：
  - **无边框浅色顶栏**：`WS_POPUP | WS_THICKFRAME` + Windows 11 原生圆角/阴影 + 拖拽标题栏 + 四边/四角隐形缩放（最小 `860×600`），实测 `NativeCaption=False`；关闭缩入托盘后 `Child_WV2=0`、主进程工作集 **`3.39 MB`**；
  - **5 视图极窄 Navigation Rail（`60 px`）**：① **设备选择**（带阻尼弹性回正微交互卡片）② **蓝牙与编码**（二级已配对列表 + 右键遗忘 + `+` 配对弹窗 + 统一双模 LE Audio 过渡切换开关）③ **DSP 机架**（去箭头悬停复制/删除卡片 + `•••` 折叠菜单 + 未保存小红点 + 带 85%/95% 阈值预警与悬停详情的 CPU/DSP 余量条 + **全部 9 个模块矢量可视化图**，含 DRC 传输曲线 + 实时工作点 + 竖向 GR 表）④ **CLI 控制台**（收纳手动 BLE ASCS 调试）⑤ **系统设置**（中/英无刷新切换、落雪薄荷/晨雾蓝/极简石墨三主题、托盘行为、IAP 升级）。

### 2026-12-27 00:12 — TX 双核均衡（`uac_pump` 迁回 Core 0）+ BLE TWS 极速建链 + 上位机最大化与多模式 UI 精修
- **双模 LE Audio 里程碑**：用户实测在 **Redmi Buds 5 Pro** 上直接通过上位机一键「低功耗蓝牙音频」开关成功切换至 **TWS 双耳立体声（`2 CIS · LC3 48.0k · 192 kbps`）** 正常播放！
- **TX 固件双核均衡与 BLE 极速建链（`esp32s31_a2dp_ble_tx.bin`, `2,529,936 B`, CRC32 `0x9B28961A` -> `ota_0`）**：
  - `uac2_device.c`：`uac_audio_pump_task`（96 kHz PCM 搬运 + 模块化 DSP V2）正式从 Core 1 迁回 **Core 0**（栈扩至 `8192 B`），实测空载 `Core0=4.7% / Core1=0.0%`，彻底消除 Core 1 满载倒挂；
  - `bt_le_audio_tx.c`：初始互质连接间隔缩至 `7..11`（`8.75–13.75 ms`，GATT 发现提速 3–4×）、扫描占空比提至 `87.5%/92%`、新增 **NVS 持久化 TWS 副耳配对缓存（`s31_ble/tws_pairs`）**（二次切双模直接跳过 CSIS 与 3 s 副耳扫描），A2DP 断开衔接缩短至 `40 ms`。
- **上位机细节修复（`ESP32S31_Audio_Studio.exe`, `2,986.5 KB`）**：
  - `main_webview.cpp`：`WM_GETMINMAXINFO` 按当前显示器 `rcWork` 精确约束最大化矩形，实测 `MAX_RECT = WORK_AREA = 1707×1019`（完整保留底部 `48 px` Windows 任务栏，彻底不遮挡）并同步切换最大化/还原图标；
  - `ui/index.html`：修复 `LDAC 实时码率档位` 在非 LDAC 场景下常驻问题（仅选中或运行 LDAC 时显示）；LE Audio 激活时编码区自动切为 `LC3 / LC3plus` 面板且「断开连接」自动调用 BLE 断开。


### [2026-12-27] 统一 USB 身份（VID 0x303A / PID 0x7001/0x7002）、耳机电量托盘显示、无爆音 Flash 保存、UI 枚举与 BLE 双模切换修复
- **统一 USB 身份与唯一序列号**：
  - TX 迁移至乐鑫 `VID=0x303A / PID=0x7001`（Product=`ESP32S31 USB Dongle TX`，Serial=`S31TX-<UID>`），RX 迁移至 `VID=0x303A / PID=0x7002`（Product=`ESP32S31 USB Dongle RX Capture`，Serial=`S31RX-<UID>`）；Factory IAP Bootloader 保持 `VID=0x1209 / PID=0x31B0` 不变。
  - 上位机 [s31_usb_link.cpp](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_host_app/s31_usb_link.cpp) 改为严格按 VID/PID 过滤并通过 `WinUsb_GetDescriptor(USB_STRING_DESCRIPTOR_TYPE, iProduct)` 读取真实 USB 产品名，同型多设备自动追加 `#1`/`#2` 后缀，顶栏仅展示真实设备名，PID 仅在「设备选择」页展示。
- **修复 UI 编码枚举错位 & AAC Force 自动弹回**：
  - 根因定位：`ui/index.html` 中 `CLASSIC_CODECS` 与 `<select id="codecSel">` 将 `SBC/LHDC V5/aptX HD/aptX/aptX LL` 索引错位，导致点击 LHDC V5/aptX HD 失败及 CLI 切换 LHDC 显示为 aptX HD；已严格对齐固件 `bt_codec_kind_t`（`0=Auto, 1=LDAC, 2=AAC, 3=SBC, 4=LHDCV5, 5=aptX HD, 6=aptX, 7=aptX LL`）。
  - 修复 `aacVbr`/`aacForce` 勾选后未立即下发被 600 ms 轮询覆盖回 OFF 的问题，同时在固件 [uac2_console.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/uac2_console.c) 中用编码器实时码率回报 `bt_bitrate_bps`，AAC Force 切换后真实码率实时刷新。
- **Flash 保存无爆音淡出/静音/淡入**：
  - TX & RX [audio_dsp.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/audio_dsp.c) 在 `audio_dsp_v2_save_nvs()` 执行 `nvs_commit()` 前后加入 8 ms 线性淡出 → 静音保持 → 15 ms 淡入，消除 SPI Flash 写锁期间约 100 ms 破音且不断链。
- **耳机电量读取（BLE GATT BAS 优先 + HFP AG 降级）与托盘悬停展示**：
  - [bt_le_audio_tx.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/bt_le_audio_tx.c) 走 `bt_gatt_discover`/`bt_gatt_read` 读取标准 BLE GATT BAS（`0x180F`/`0x2A19`）；[bt_a2dp_mgr.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/bt_a2dp_mgr.c) 启用被动 HFP AG SLC 解析 `AT+XAPL`/`AT+IPHONEACCEV`/`AT+XEVENT=BATTERY`/`AT+BIEV=2`/`AT+CSRBAT`（永不开 SCO）；上位机系统托盘悬停提示自动显示 `<耳机名> XX%`，不支持时自动隐藏。
- **Omni Audio Station / Redmi Buds 8 Pro BLE 双模切换修复**：
  - 实测发现旧固件 `interval_min=7 (8.75 ms)` + `Resolving list full (RL=4)` + 未扫描直接 `CTKD-public` 连接导致 QCC3095 Omni 与 Buds 8 Pro 切换失败并触发 `TASK_WDT`；已调宽至 `12..16 (15..20 ms)`、提高 `CONFIG_BT_LE_LL_RESOLV_LIST_SIZE=5` 并增加旧 BLE 绑定自动淘汰、双模切换未命中缓存时先断 A2DP 等待 250 ms 再执行 2.5 s 快速主动扫描捕获真实 BLE 地址与类型。
- **UI 视觉升级**：
  - 编码能力与 DSP 输出节点全部改为纯黑白高对比度 Logo（Questyle 风格）；DSP 信号链左侧展示实时 Windows 电脑名 + `USB` 标注，右侧展示当前耳机名 + 黑白编码 Logo + `BT 5.4`/`LE Audio` 标注；「保存到 NVS」更名为「保存到 Flash」。
- **实机验证**：
  - TX（`esp32s31_a2dp_ble_tx.bin` `2.51 MB`）已通过 WinUSB IAP 写入 `ota_0`，确认以 `VID=0x303A / PID=0x7001`、序列号 `S31TX-1C2904FFFED0`（`COM87`）正常枚举、OTA 回滚已确认取消、WinUSB 控制通道与 `ESP32S31_Audio_Studio.exe`（`3048.7 KB`）连接正常；RX（`esp32s31_a2dp_ble_rx.bin` `2.42 MB`）已编译就绪待插入 RX 板后升级。


### 2026-12-27 21:40 — 两级混合高精度重采样（Core 1 降耗 24% + 释放 39 KB 内部 SRAM）与 DSP V2.3 专业算法全面升级（TPT-SVF + MaxxBass + ISO-226 音量联动 + 1.5 ms 真前瞻限幅器）
- **两级混合高精度重采样与内部 SRAM 回收（TX `audio_encoder_pipeline.c`，用户实机截图验测通过）**：
  - Stage 1（`usb_rate >= 1.5 * bt_rate`）：71-tap Half-Band Kaiser FIR（`β=9.5`，每声道仅 18 次对称 FMA，`0..20 kHz` 纹波 `±0.0011 dB`，`30..48 kHz` 阻带 `-96.6 dB`）；
  - Stage 2：64 相位 × 24-tap Kaiser 多相 FIR（`β=8.2, fc=0.460`，表仅 6.1 KB）+ 相位线性插值，合并为每帧单次批量 Ring 拉取（锁次数骤降 2000×）；
  - 39.2 KB 冷 BSS（`s_log_ring` 32 KB、`s_vnd_rx/tx` 4 KB、`s_scan_devs` 2.5 KB、`s_cfg` 1.4 KB、`s_sine_lut` 1 KB）迁移至 PSRAM（`EXT_RAM_BSS_ATTR`），AAC 编码时不再触底 455 B；
  - **用户实机截图实测**：Core 1 占用 **`86.1% → 62.0%`**（**-24.1%**），AAC 编码耗时 **`11,757 us → 8,815 us`**（**-25%**），Core 0 **`34.6%`**，芯片温度 `53.2 ℃`。
- **DSP V2.3 核心算法升级（TX & RX 双端同步 `audio_dsp.{h,c}`，零协议破坏、保持 `s31_dspv2_cfg_t` 1424 B 完全兼容）**：
  1. **Cytomic TPT-SVF 全链路替换**：10 段 PEQ（全部 8 种形态）、动态等响度高低架、MaxxBass 滤波与多段 DRC 分频/全通相位对齐全部升级为 Cytomic TPT-SVF，彻底消除 float32 DF-II 在 96 kHz 低频（20–50 Hz）的极点量化底噪与实时拖参拉链噪（zipper noise）；
  2. **Waves MaxxBass 风格包络归一化虚拟低音（`S31_MOD_VBASS`）**：干声可选 2 阶次声波保护 HPF；在干声 HPF 之前提取完整单声道超低频 → 2 阶 TPT-SVF LPF → 4 ms/75 ms 包络跟踪归一化非线性谐波发生器（2/3/4 次谐波恒定比例合成 + 动态包络压缩防浑浊）→ 2 阶 TPT-SVF 带通整形 `[1.15*fc .. 3.8*fc]` 滤除直流、基频与 400 Hz 以上浑浊杂音；
  3. **真实音量联动 ISO-226 动态等响度（`S31_MOD_LOUDNESS`）**：新增 `audio_dsp_set_playback_volume_db()`，TX 接入 `uac2_device.c`（统筹 Windows FU2 / AVRCP / BLE VCP），RX 接入 `audio_backend_a2dp_rx.c`（统筹 AVRCP TG / BLE VCS），随实时听音音量无拉链噪动态调节 95 Hz / 9.5 kHz 搁架补偿；
  4. **高精度动态处理 + 1.5 ms 真前瞻峰值限幅器**：升级 3 阶 IEEE-754 minimax `fast_log2f / fast_exp2f`（`< 0.006 dB` 精度、纯 IRAM 无分支无 libm 停顿）；`S31_MOD_COMP` 改用零 `sqrtf` 的真 RMS 能量检波（`3.0103 * log2(env_sq)`）；`S31_MOD_LIMITER` 引入仅占 2.6 KB DRAM 的静态 1.5 ms 前瞻延迟池（`144 samples @ 96 kHz`）+ 峰值保持窗 + 平滑前瞻起音斜坡，实现 **0.00 dB 零瞬态过冲**。
- **双端编译与 TX 实机验证（✅ PASS）**：
  - TX（`esp32s31_a2dp_ble_tx.bin`, `2,643,040 B`, CRC32 `0xB9268614`）与 RX（`esp32s31_a2dp_ble_rx.bin`, `2,544,608 B`）均零告警通过；
  - TX 已通过免拆 USB IAP 刷入 `ota_0`，`COM87` 启动日志确认 `Modular DSP V2.3 ready (TPT-SVF + MaxxBass + 1.5ms Lookahead)`，空闲内部 SRAM **`188,899 B`（184.5 KB）**、`paniclog` 为空；
  - **96 kHz 实机压测**：开启 MaxxBass + 1.5 ms 真前瞻限幅器实测总 DSP 耗时仅 **`avg=91 us / max=106 us`**（占 Core 0 仅 `9.1%`，Core 0 总占用 `15.1%`，Core 1 `0.1%`，温度 `48.2 ℃`）。

### 2026-12-28 17:55 — 修复 Xiaomi Speaker-0995 切 LHDC-V5 触发 Core 0 `TASK_WDT` 死循环重启与 Master 接管后电量丢失
- **问题现象（用户真机反馈）**：连接 `Xiaomi Speaker-0995`（`50:4F:3B:9A:BD:E1`，`SEID 4: LHDC-V5 SF=0x30 [44.1k 48k], B10=0x24 [仅 16-bit、最高 500 kbps]`）后：① 无论是 UI 还是 CLI 切换 `codec lhdc` 均直接触发 Core 0 看门狗重启；② 与 `DaiLing G4` 不同，该音箱未能显示 HFP 电量。
- **根因定位（`addr2line` 解码 `RTC_NOINIT` Panic Log + 实时日志铁证）**：
  1. **Core 0 死循环（`MEPC=0x40027958`, `Reset: TASK_WDT (6)`）**：`execute_pending_reconfig()` 与 `bt_a2dp_mgr_connect_with_codec()` 此前硬编码下发 LHDC-V5 `96 kHz / 24-bit` 偏好，被仅支持 `48 kHz / 16-bit` 的 `Xiaomi Speaker-0995` 拒配；随后 Bluedroid `bta_av_co_audio_peer_supports_codec()` 在未匹配对端 SEP 时递增 `cur_seid++` 并调用 `bta_av_co_audio_codec_reset_unlocked()`，而后者看到 `codec_pref_cfg` 仍有效又将 `cur_seid` 重置回本地 LHDC SEP 索引（`3 -> 4 -> 3 -> 4...`），导致 Core 0 `btc_task` 永久死循环直至 5 秒 WDT 复位；
  2. **Master 接管降级 + 电量消失**：`Xiaomi Speaker-0995` 初始主动连入 TX（Slave）时走的是 LHDC-V5 且已通过被动 HFP AG 上报 **`[HFP-AG] Peer battery -> 100%`**；随后 TX 为高码率编码执行 Master 接管断链重连，但此前接管未携带原编码偏好（导致回连优先命中 SEID 1 降级为 AAC），且被动 HFP AG 在 TX 作为主动 Initiator 时不会主动发起 SLC，致使音箱不再上报电量。
- **修复内容**：
  - [bta_av_co.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/components/bt_ldac_ext/bluedroid_patch/bta_av_co.c)：在 `bta_av_co_audio_peer_supports_codec()` 中当显式 `codec_pref_cfg.id != BTC_AV_CODEC_NONE` 且对端无匹配 SEP 时立即 `return FALSE`（不再进入 `codec_reset_unlocked()` 乒乓循环），并在 `peer_supports_codec` 与 `peer_src_supports_codec` 双函数补充 `iter++ < BTA_AV_MAX_SEPS` 硬上限；
  - [bt_a2dp_mgr.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_tx/main/bt_a2dp_mgr.c)：新增 `build_lhdcv5_info_for_peer()` / `build_ldac_info_for_peer()` 按对端真实 SEP 取采样率 / 位深（24/16-bit）/ 最高码率上限（`max_br`）交集；在 `apply_negotiated_cfg()` 中将 LHDC 编码器初始档位按对端 `max_br` 钳位（500k 音箱自动落 500 kbps）；Master 接管（`MGR_EVT_HB_BOUNCE`）保存并透传原协商编码；A2DP 建链 1.5 s 后若 HFP SLC 尚未被动建立则主动调用一次 `esp_hf_ag_slc_connect()` 获取电量（全程零 SCO）。
- **实机验证（`esp32s31_a2dp_ble_tx.bin` `2,644,096 B`, CRC32 `0x39A43B05` -> `ota_0`，✅ PASS）**：
  - `Xiaomi Speaker-0995` 接入后自动完成 Master 接管并直接锁定 **`LHDC-V5 @ 48000 Hz, 16-bit, 500000 bps (role=MASTER)`**；
  - 1.5 s 后触发 `Proactive HFP AG SLC connect (battery probe): ESP_OK` → 立即收到 **`[HFP-AG] Peer battery -> 100%`**；
  - 连续实测 `codec aac` ↔ `codec lhdc` 及超范围压测 `codec lhdc 96000` 均秒级成功返回 `Codec reconfig status=0` 并安全钳位至 `48 kHz / 16-bit / 500 kbps`，`paniclog` 为空。

### 2026-12-30 13:55 — RX 移植 SigmaDSP 6 点 5 阶 Lagrange ASRC + 256 KB 缓冲 + 抗饱和 DPLL，并修复上位机 `RX_CODECS` 错位
- **问题现象（用户实机截图与反馈）**：
  1. RX 连接手机（`E4:AA:E4:BE:16:8C`）跑 LDAC 96 kHz 时，上位机错显示为 `AAC · 96.0 kHz`；
  2. 正常播放时 `trim_ppm` 在 `-250 ~ +250 ppm` 剧烈震荡；出现 Pop 或点一次「保存到 Flash」后 `trim_ppm` 飙升并长期卡在 `+1000 ~ +1340 ppm`，偶发 Pop。
- **根因定位（`COM88` 10 秒精密时钟标定 + 源码剖析）**：
  1. **上位机编码表错位**：[ui/index.html](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_host_app/ui/index.html#L1241) 的 `RX_CODECS` 与 `getLiveRackIoInfo()` 的 RX `map` 均多塞了 `'None'` 导致索引右移 1 位（且 `aptX`/`aptX HD` 顺序相反），把 RX 固件的 `RX_CODEC_LDAC (2)` 错查为 `AAC`；
  2. **USB 零丢包，真凶是欠阻尼 PI（`ζ = 0.055`）+ 64 KB 浅 Ring + 118 ms Flash 写锁**：实测 USB 微帧速率 `7999.33 uframes/s`（`cap_short=0`），但旧版 PI 环无低通且 `Kp=10, Ki=8.33/s`（阻尼比仅 `0.055`，20× 欠阻尼震荡）；`RX_RING_BYTES=64 KB`（96 kHz 满仓仅 85 ms，目标水位 32 ms）扛不住手机 ±25 ms 蓝牙抖动与 `nvs_commit()` 约 118 ms Flash 擦写停顿，触发 `rx_overruns` / `cap_underruns` Pop 且积压数据导致 DPLL 长时间顶格追赶。
- **修复内容**：
  - [audio_backend_a2dp_rx.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/audio_backend_a2dp_rx.c) / [audio_backend_a2dp_rx.h](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/audio_backend_a2dp_rx.h)：
    - 将音频 Ring 扩容至 **`256 KB`（Octal PSRAM，96 kHz 满仓 `341 ms`，目标水位 `64 ms`）**，新增 `8 KB` 内部 SRAM USB 输出缓冲与 Core 1 `rx_asrc` 任务（由 USB ISR 驱动同步于 USB SOF 时钟，**ISR 全整型零 FPU `< 2 us`**）；
    - 移植 `esp32s31_sigmadsp` 的 **IRAM 6 点 5 阶 Lagrange 多项式插值核（`interp6_lagrange_f32`）** + 块内线性步长斜坡，全时吸收 ±2000 ppm 蓝牙时钟漂移，USB Capture 固定发送精确标称包长（96 kHz/24-bit 恒定 `72 B/uframe`）；
    - DPLL 升级为 **1.5 s EMA 低通 + 临界阻尼 `ζ = 1.02` 抗饱和 PI（`Kp=25 ppm/ms, Ki=0.15 ppm/(ms·s)`）**；
    - 接入 [audio_dsp.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/audio_dsp.c) `audio_dsp_v2_save_nvs()`：写 Flash 期间冻结 DPLL，并在解除静音前于静音窗内裁剪超出 64 ms 的积压段，零爆音、零延迟暴涨、零 ppm 飙升；
    - [rx_console.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/rx_console.c) 更新 `ring_cap_b=262144` 并新增 `asrc [on|off]` CLI 调试开关。
  - [ui/index.html](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_host_app/ui/index.html)：同步对齐 `RX_CODECS` 与 DSP 机架 RX 编码映射表，重编 `ESP32S31_Audio_Studio.exe`（`3055 KB`）及便携包（`810.8 KB`）。
- **实机验证（`esp32s31_a2dp_ble_rx.bin` `2,548,672 B` -> `ota_0`，`COM88` + 手机 LDAC 96 kHz，✅ PASS）**：
  - 稳态 `trim` 收敛至 **`-3 ~ +4 ppm`**（相比旧版 `±250 ppm` 压降 ~60×），`USB IN FF` 恒定 **`72..72 B`**；
  - 实测 96 kHz LDAC + 6 点 Lagrange ASRC：**Core 0 `19.5%` / Core 1 `50.0%`（总 `34.7%`）**；
  - 在线执行 `dsp save` 写 Flash 全程 **`rx_overruns = 0`、`cap_underruns = 0`、`paniclog` 为空**，水位保持 `52.5 ~ 63.8 ms`，`trim` 无 `+1000 ppm` 飙升。

### 2026-12-30 14:39 — RX ASRC 升级为「条件 71-tap Half-Band + 64×24 Kaiser 多相 Sinc」+ 回收 44 KB 内部 SRAM + Core 0 双核解耦
- **动机**：6 点 5 阶 Lagrange 在 44.1/48 kHz 高频段（17–20 kHz）存在 `-1.2 ~ -2.0 dB` 滚降与仅 `-35 ~ -55 dB` 镜像抑制，且缺乏降采样抗混叠低通。
- **架构升级（[audio_backend_a2dp_rx.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/audio_backend_a2dp_rx.c)、[CMakeLists.txt](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/CMakeLists.txt)、[rx_console.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/rx_console.c)、[audio_ring.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/audio_ring.c)）**：
  - **Stage 1（条件 2× Half-Band 抽取，`src_rate >= 1.5 * dst_rate` 自动激活）**：71-tap Half-Band Kaiser FIR（`β=9.5`，每声道仅 18 次对称 FMA，`0..20 kHz` 纹波 `±0.001 dB`，阻带 `<= -96.6 dB`）；
  - **Stage 2（统一连续比 Kaiser 多相 Sinc）**：`64 相位 × 24-tap`（`fc=0.452, β=8.4`，6.1 KB 系数表常驻高速内部 SRAM）+ 双点积输出端相位线性插值 + 块内逐样本步长斜坡，开启 `-O3` + IRAM；全频段 `0..20 kHz` 纹波 `< ±0.008 dB`，高频阻带 `<= -92 dB`；
  - **内部 SRAM 回收（+44.3 KB）**：将 `rx_console.c` 的 39 KB 冷缓冲（`s_log_ring` 32 KB、`s_evt_ring` 3 KB、`s_vnd_rx/tx` 4 KB）与 `s_hb_buf/s_raw_lr` 迁入 PSRAM，彻底避免 `libldacdec` 回退 PSRAM（实测曾导致解码从 469 us 暴跌至 5,212 us）；
  - **双核解耦**：`rx_asrc` 任务迁至空闲的 **Core 0（prio 12）**，`audio_ring.c` 补齐 `__sync_synchronize()` 硬件内存屏障，Core 1 专跑编解码与 USB ISR 零抢占。
- **实机验证（`esp32s31_a2dp_ble_rx.bin` `2,552,832 B` -> `ota_0`，`COM88` LDAC 96 kHz / 24-bit，✅ PASS）**：
  - 空闲内部 SRAM **`78,951 B`（最低 `44,040 B`）**，比之前翻倍；
  - LDAC 96 kHz 解码降至 **`avg = 267 us / max = 655 us`（仅占预算 `10.0%`，`errors=0, drops=0`）**；
  - `64×24` 多相 Sinc ASRC @ 96 kHz 立体声实测 **`avg = 317 us / ms`**（Core 0 仅占 ~31.7%），**`rx_overruns = 0`、`underruns = 0`**、`USB IN FF` 恒定 **`72..72 B`**、芯片温度 `45.5 ℃`、`paniclog` 为空。

### 2026-12-30 15:15 — 独立封装零依赖可复用 `s31_asrc.{h,c}`（Q28 定点相位 + 4× 双累加器 + 采样率自适应阶数），96 kHz ASRC 耗时暴降 4.5× 至 `70 us`（`7.0%`）
- **可复用独立库（[s31_asrc.h](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/s31_asrc.h)、[s31_asrc.c](file:///C:/Users/lishuo/Desktop/Vscode/Embedded/esp-idf/esp32s31_audio_dev/esp32s31_a2dp_ble_rx/main/s31_asrc.c)）**：
  - 纯 C11 零 SDK/RTOS 依赖，同时提供 `s32 interleaved` 与 `f32 planar` 接口，可直接复制到 `esp32s31_sigmadsp` 等后续工程复用；
  - **Stage 1（自动触发）**：`src_rate >= 1.5 * dst_rate` 时启用 71-tap Half-Band 2× 抽取（`β=9.5`，`±0.0011 dB`，阻带 `-96.6 dB`），全栈局部缓冲零 PSRAM 往返；
  - **Stage 2（采样率自适应 Kaiser 多相 Sinc，总表仅 11.4 KB 常驻内部 SRAM）**：
    - `dst_rate <= 50 kHz`（44.1/48 kHz）：`64×32`（`fc=0.472, β=8.4`，`18 kHz = -0.0002 dB`、`20 kHz = -0.19 dB`、`28 kHz` 镜像 `-93.9 dB`）；
    - `dst_rate > 50 kHz`（88.2/96 kHz）：`64×12`（`fc=0.420, β=8.5`，`20 kHz = -0.0041 dB`、`24 kHz = -0.077 dB`、`76 kHz` 镜像 `-108.7 dB`）；
  - **RISC-V 单精度 FPU 极致优化**：内循环彻底消除 `double` 软浮点（改纯 32 位 `Q28` 整型相位 + 步长斜坡），双累加器 `4×` 展开打满 `fmadd.s` 流水线。
- **实机验证（`esp32s31_a2dp_ble_rx.bin` `2,556,160 B` -> `ota_0`，`COM88` 手机 LDAC 96 kHz / 24-bit，✅ PASS）**：
  - **ASRC 单毫秒耗时**：从 **`317 us`（`31.7%`）暴降至 `70 ~ 73 us`（仅占 Core 0 `7.0%`！加速 4.5×）**；
  - **LDAC 96 kHz 解码**：`avg = 309 us / max = 678 us`（预算 `11.5%`，`errors=0, drops=0`）；
  - **内存与稳定性**：空闲内部 SRAM **`68,915 B`**（最低 `33,980 B`），在线 `dsp save` 写 Flash 全程 **`rx_overruns = 0`、`cap_underruns = 0`、`USB IN FF = 72..72 B`、`paniclog` 为空**，水位稳居 `50.5 ~ 75.7 ms`。
