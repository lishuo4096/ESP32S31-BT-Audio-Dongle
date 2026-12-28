/*
 * UAC2 + CDC-ACM + WinUSB Composite USB Configuration Constants
 *
 * Adapted for ESP32-S31 Bluetooth A2DP RX Capture-only Dongle:
 *   - Capture-only up to 96 kHz / 24-bit (16-bit & 24-bit alternate settings)
 *   - Supports 44.1 / 48 / 88.2 / 96 kHz (HS) and 44.1 / 48 kHz (FS)
 *   - Keeps CDC-ACM console & WinUSB IAP (EP 0x01 / 0x81) compatible with s31_iap_cli.py
 */
#pragma once

#include <stdint.h>
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- USB Interface Numbers ---------------- */
enum {
    UAC2_ITF_AC        = 0,
    UAC2_ITF_AS_CAP    = 1,
    UAC2_ITF_CDC_COMM  = 2,
    UAC2_ITF_CDC_DATA  = 3,
    UAC2_ITF_VENDOR    = 4,
    UAC2_ITF_TOTAL     = 5,
};

/* ---------------- AudioControl Entity IDs (Unique Namespace) ---------------- */
#define UAC2_ENTITY_CAP_CLK     0x05u
#define UAC2_ENTITY_CAP_OT      0x06u
#define UAC2_ENTITY_CAP_IT      0x07u
#define UAC2_ENTITY_CAP_FU      0x08u

/* ---------------- USB Endpoints (EP 1..6 within S31 DIEPTXF1..7) ---------------- */
#define UAC2_EP_VENDOR_OUT      0x01u   /* WinUSB IAP Bulk OUT */
#define UAC2_EP_VENDOR_IN       0x81u   /* WinUSB IAP Bulk IN */

#define UAC2_EP_PLAY_OUT        0x02u   /* Iso Async OUT (Host -> Device) */
#define UAC2_EP_PLAY_FB         0x83u   /* Iso Explicit Feedback IN (Device -> Host) */
#define UAC2_EP_CAP_IN          0x84u   /* Iso Async IN (Device -> Host, no feedback EP) */

#define UAC2_EP_CDC_NOTIF       0x85u   /* CDC Notification INT IN */
#define UAC2_EP_CDC_OUT         0x06u   /* CDC Data Bulk OUT */
#define UAC2_EP_CDC_IN          0x86u   /* CDC Data Bulk IN */

#define UAC2_VENDOR_REQ_MS_OS20 0x20u

/* ---------------- Audio Channel & Alternate Settings (Max 24-bit) ---------------- */
#define UAC2_AUDIO_CHANNELS     2u

enum {
    UAC2_ALT_OFF   = 0,
    UAC2_ALT_24BIT = 1,
    UAC2_ALT_16BIT = 2,
    UAC2_ALT_COUNT = 3,
};

/* ---------------- Sample Rates & Packet Budgets (Max 96 kHz / 24-bit) ---------------- */
#define UAC2_MAX_RATE_HS        96000u
#define UAC2_MAX_RATE_FS        48000u
#define UAC2_DEFAULT_RATE       48000u
#define UAC2_DEFAULT_BIT_DEPTH  24u

/*
 * FS 48 kHz 1 ms packet max = (48 + 1) * 2 ch * 3 B = 294 B (24-bit) / 196 B (16-bit)
 * HS 96 kHz 125 us uframe max = (12 + 1) * 2 ch * 3 B = 78 B (<= 294 B)
 */
#define UAC2_MPS_24BIT          294u
#define UAC2_MPS_16BIT          196u

#define UAC2_FB_MPS_HS          4u
#define UAC2_FB_MPS_FS          3u
#define UAC2_FB_BINTERVAL_HS    4u      /* 2^(4-1) = 8 uframes = 1 ms */
#define UAC2_FB_BINTERVAL_FS    1u      /* 2^(1-1) = 1 frame   = 1 ms */

/* ---------------- Feature Unit Volume Ranges (Q8.8 dB) ---------------- */
#define UAC2_PLAY_VOL_MIN_Q8    ((int16_t)(-96 * 256))  /* -96.0 dB */
#define UAC2_PLAY_VOL_MAX_Q8    ((int16_t)0)            /*   0.0 dB */
#define UAC2_PLAY_VOL_RES_Q8    ((int16_t)128)          /*   0.5 dB */

#define UAC2_CAP_VOL_MIN_Q8     ((int16_t)(-12 * 256))  /* -12.0 dB */
#define UAC2_CAP_VOL_MAX_Q8     ((int16_t)(24 * 256))   /* +24.0 dB */
#define UAC2_CAP_VOL_RES_Q8     ((int16_t)128)          /*   0.5 dB */

#ifdef CONFIG_UAC2_CAPTURE_AS_MIC
#define UAC2_TERM_TYPE_CAP_IN   0x0201u /* Microphone */
#define UAC2_FUNC_CATEGORY      0x02u   /* Microphone */
#else
#define UAC2_TERM_TYPE_CAP_IN   0x0603u /* Line Connector */
#define UAC2_FUNC_CATEGORY      0x08u   /* I/O Box */
#endif

#ifdef __cplusplus
}
#endif
