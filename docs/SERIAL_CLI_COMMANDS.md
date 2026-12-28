# ESP32-S31 A2DP 双板串口命令手册

本文档对应以下两个固件的 USB CDC 控制台：

| 板卡 | 工程 | USB VID:PID | Windows 设备名 | 当前测试机 COM |
| --- | --- | --- | --- | --- |
| 发射端 TX（USB 声卡 → 蓝牙发射） | `esp32s31_a2dp_ble_tx` | `1209:31B4` | `ESP32-S31 UAC2 Audio` | `COM75` |
| 接收端 RX（蓝牙接收 → USB 录音） | `esp32s31_a2dp_ble_rx` | `1209:31B6` | `ESP32-S31 A2DP RX Capture` | `COM79` |
| IAP 刷机模式（两块板共用） | `esp32s31_bootloader` | `1209:31B0` | `ESP32-S31 IAP Bulk` | 不固定 |

> [!NOTE]
> COM 号由 Windows 分配，换 USB 口或换电脑后可能变化。可在 PowerShell 执行
> `Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match 'VID_1209' }` 按 PID 查看。

## 1. 连接方式

- 这是 USB CDC 虚拟串口，波特率设置不影响通信，任意值均可（常用 115200 8N1）。
- 每条命令以回车 `\r` 或换行 `\n` 结束；支持退格键删除。
- 打开串口后会打印 `Console ready. Type 'help'.`，提示符为 `> `。
- 推荐工具：VS Code Serial Monitor、PuTTY、MobaXterm、SSCOM 等。同一时刻只能有一个程序占用该 COM 口。

## 2. 发射端 TX 命令（`esp32s31_a2dp_ble_tx`）

### 2.1 基础与诊断

| 命令 | 说明 |
| --- | --- |
| `help` / `?` | 显示命令列表 |
| `info` | 固件名与运行槽位、Flash/PSRAM、USB 挂载状态与 UAC2 播放格式、本机蓝牙地址、A2DP 连接/媒体状态、音源；已连接时显示对端地址、MTU、延迟、编码格式/采样率/码率、LDAC 档位、AVRCP 音量 |
| `stats` | USB ISO 收包/丢微帧、PCM 环形缓冲占用与上溢/下溢、编码器类型/帧数/平均与最大耗时、A2DP 发包成功/重试/丢弃计数 |
| `stats reset` | 清零上述统计计数 |
| `rf` | PHY 版本、射频校准版本、BR/EDR 发射功率范围 |
| `log` | 打印内存中缓存的 ESP_LOG 日志 |
| `log clear` | 清空缓存日志 |
| `paniclog` | 查看上次异常复位时保存在 RTC_NOINIT 内存中的崩溃现场 |
| `paniclog clear` | 清除崩溃现场记录 |

### 2.2 蓝牙搜索、连接与配对

| 命令 | 说明 |
| --- | --- |
| `scan` | 开始经典蓝牙搜索，默认 8 秒 |
| `scan <秒>` | 指定搜索时长，范围 1~60 秒 |
| `scan stop` | 停止搜索 |
| `list` | 列出已搜索到的设备：序号、MAC、RSSI、COD、是否音频设备 `[AUDIO]`、名称 |
| `connect <序号>` | 连接 `list` 中对应序号的设备 |
| `connect <MAC>` | 按地址连接，支持 `1C:29:04:D0:E5:C3` 或 `1C-29-04-D0-E5-C3` |
| `disconnect` | 断开当前 A2DP 连接 |
| `paired` | 列出已绑定（配对过）的设备 |
| `unpair <MAC>` | 删除指定设备的绑定信息 |
| `unpair all` | 删除全部绑定信息 |
| `disc on` / `disc off` | 打开/关闭本机经典蓝牙可被发现 |

### 2.3 编码格式与音频流

| 命令 | 说明 |
| --- | --- |
| `caps` | 显示对端 Sink 支持的编码能力（LDAC / AAC / SBC / 其他厂商编码及其采样率位） |
| `codec auto` | 自动选择（优先级 LDAC → AAC → SBC，取双方都支持的最高项） |
| `codec ldac [采样率] [hq\|sq\|mq]` | 强制 LDAC，例如 `codec ldac 96000 hq` |
| `codec aac [采样率]` | 强制 AAC-LC，例如 `codec aac 48000` |
| `codec sbc [采样率]` | 强制 SBC，例如 `codec sbc 44100` |
| `ldac hq` / `ldac sq` / `ldac mq` | 运行中实时切换 LDAC 质量档位（高/标准/连接优先） |
| `stream start` | 开始推送音频流 |
| `stream stop` | 暂停音频流（A2DP Suspend） |
| `source usb` | 音源切换为电脑 USB 声卡播放的声音 |
| `source tone` | 音源切换为板内 440 Hz 测试正弦波（不依赖电脑播放，适合排查链路） |
| `vol <0~127>` | 设置 AVRCP 绝对音量 |

采样率参数支持 `44100` / `48000` / `88200` / `96000`，也可简写为 `44` / `48` / `88` / `96`。
实际生效的采样率还取决于对端 `caps` 中支持的项；AAC 与 SBC 通常只支持 44.1k / 48k。

### 2.4 系统

| 命令 | 说明 |
| --- | --- |
| `iap` / `loader` | 重启进入 Factory USB IAP 刷机模式（USB PID 变为 `31B0`） |
| `reboot` | 软重启 |

## 3. 接收端 RX 命令（`esp32s31_a2dp_ble_rx`）

| 命令 | 说明 |
| --- | --- |
| `help` / `?` | 显示命令列表 |
| `info` | 固件与槽位、内存、USB 挂载、UAC2 录音端点状态（是否激活/采样率/位深/静音）、本机蓝牙地址、A2DP Sink 状态（可发现/已连接/推流中/当前编码/采样率）、对端地址 |
| `stats` | 蓝牙收包数与字节数、解码器帧数/错误/丢包/平均与最大耗时、音频环形缓冲占用/上溢/时钟微调 ppm、USB 录音帧数与欠载计数、USB IN FIFO 状态 |
| `rf` | PHY 版本、射频校准版本、BR/EDR 发射功率范围 |
| `log` / `log clear` | 查看/清空缓存日志 |
| `disc on` / `disc off` | 打开/关闭可被发现（未连接时默认可被发现，设备名 `ESP_SPEAKER`） |
| `paniclog` / `paniclog clear` | 查看/清除异常复位现场 |
| `iap` / `loader` | 重启进入 IAP 刷机模式 |
| `reboot` | 软重启 |

RX 端没有连接命令，由 TX 端或手机主动连接它；编码格式由发起方协商，RX 同时支持 LDAC / AAC-LC / SBC。

## 4. 常用操作示例

### 4.1 TX 搜索并连接蓝牙耳机

先让耳机进入配对状态，然后在 TX 串口输入：

```text
scan 10
list
connect 0
info
```

`connect` 后等待 2~5 秒，`info` 中出现 `A2DP Link : CONNECTED` 即为成功。

### 4.2 查看耳机能力并切换编码

```text
caps
codec ldac 96000 hq
info
codec aac 48000
codec sbc 48000
codec auto
```

### 4.3 双板自测（TX 发、RX 收）

```text
# TX 串口
connect 1C:29:04:D0:E5:C3
source tone
codec ldac 96000 hq
stream start
stats

# RX 串口
info
stats
```

此时在电脑录音设备 `ESP32-S31 A2DP RX Capture` 上可录到 440 Hz 正弦波。
改回电脑播放：TX 输入 `source usb`，并把电脑默认播放设备设为 `ESP32-S31 UAC2 Audio`。

### 4.4 进入刷机模式

```text
iap
```

> [!WARNING]
> 两块板同时插在一台电脑上时，不要让两块板同时处于 IAP 模式（`PID 31B0`），否则刷机工具无法区分目标板。
> 请一次只让一块板进入 IAP，刷完重启回应用后再处理另一块。
