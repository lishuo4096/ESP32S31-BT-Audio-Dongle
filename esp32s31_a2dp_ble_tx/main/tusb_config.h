/*
 * TinyUSB configuration - ESP32-S31 96 kHz / 24-bit UAC2 + CDC + WinUSB
 */
#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- Common ---------------- */
#define CFG_TUSB_OS                         OPT_OS_FREERTOS
#define CFG_TUSB_DEBUG                      0

#define CFG_TUD_ENABLED                     1
#define CFG_TUSB_RHPORT0_MODE               OPT_MODE_DEVICE
#define CFG_TUD_MAX_SPEED                   OPT_MODE_HIGH_SPEED
#define CFG_TUD_ENDPOINT0_SIZE              64

/* ---------------- Device classes: AUDIO + HID + CDC + VENDOR ---------------- */
#define CFG_TUD_AUDIO                       1
#define CFG_TUD_CDC                         1
#define CFG_TUD_VENDOR                      1
#define CFG_TUD_MSC                         0
#define CFG_TUD_HID                         1
#define CFG_TUD_MIDI                        0
#define CFG_TUD_HID_EP_BUFSIZE              16

/* ---------------- UAC2 full-duplex (Play OUT + FB + AC INT + Mic Cap IN) ---------------- */
#define CFG_TUD_AUDIO_ENABLE_EP_OUT         1
#define CFG_TUD_AUDIO_ENABLE_EP_IN          1
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP    1
#define CFG_TUD_AUDIO_ENABLE_INTERRUPT_EP   1
#define CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL    1

#define CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_RX          2
#define CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX          2
#define CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_RX  3
#define CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX  3
#define CFG_TUD_AUDIO_FUNC_1_RESOLUTION_RX          24
#define CFG_TUD_AUDIO_FUNC_1_RESOLUTION_TX          24
#define CFG_TUD_AUDIO_FUNC_1_MAX_SAMPLE_RATE        96000

/* FS 48 kHz 24-bit max packet = (48 + 1) * 2 ch * 3 B = 294 B (covers HS 96 kHz uframe 78 B) */
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX          294
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX           294

/* 20 * 294 B = 5880 B (~10.2 ms @ 96 kHz / 24-bit stereo) */
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ       (294 * 20)
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ        (294 * 20)

/* Enough for GET_RANGE with up to 8 discrete rates (2 + 8 * 12 = 98 bytes) */
#define CFG_TUD_AUDIO_FUNC_1_CTRL_BUF_SZ            128

/* ---------------- CDC-ACM Console ---------------- */
#define CFG_TUD_CDC_RX_BUFSIZE              512
#define CFG_TUD_CDC_TX_BUFSIZE              2048
#define CFG_TUD_CDC_EP_BUFSIZE              512

/* ---------------- Vendor WinUSB IAP ---------------- */
#define CFG_TUD_VENDOR_RX_BUFSIZE           1024
#define CFG_TUD_VENDOR_TX_BUFSIZE           1024
#define CFG_TUD_VENDOR_EPSIZE               512

#ifdef __cplusplus
}
#endif

#endif /* TUSB_CONFIG_H_ */
