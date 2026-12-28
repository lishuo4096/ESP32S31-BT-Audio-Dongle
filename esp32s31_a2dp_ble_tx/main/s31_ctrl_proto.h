/*
 * ESP32-S31 USB Audio Dongle WinUSB Control & Modular DSP V2 Protocol
 *
 * Shares the 16-byte 'S3' header (s31_iap_hdr_t) on WinUSB interface
 * (GUID {7E2A91B4-4F62-4C31-A8D5-E31B00000001}) alongside Bootloader IAP opcodes.
 * Shared verbatim across TX firmware, RX firmware, and Windows Host App (C++20).
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#define S31_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define S31_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

typedef enum {
    /* Classic BT A2DP / AVRCP / HID (0x20..0x2F) */
    S31_OP_BT_STATUS     = 0x20, /* -> s31_ctrl_bt_status_t */
    S31_OP_BT_SCAN       = 0x21, /* arg0 = duration_sec (0 = stop) */
    S31_OP_BT_SCAN_LIST  = 0x22, /* -> arg1 = count, payload = count * s31_ctrl_scan_entry_t */
    S31_OP_BT_MEM_LIST   = 0x23, /* -> arg1 = count, payload = count * s31_ctrl_mem_entry_t */
    S31_OP_BT_CONNECT    = 0x24, /* payload = 6B bda (if len==6) OR arg0 = scan index */
    S31_OP_BT_DISCONNECT = 0x25, /* disconnect active A2DP sink */
    S31_OP_BT_SET_CODEC  = 0x26, /* arg0 = codec|(eqmid<<8), arg1 = rate_hz */
    S31_OP_BT_SET_VOL    = 0x27, /* arg0 = vol(0..127), arg1 bit0 = sync_to_windows_fu2 */
    S31_OP_BT_HID_KEY    = 0x28, /* arg0 = 16-bit HID Consumer usage code */
    S31_OP_BT_FORGET     = 0x29, /* payload = 6B bda (if len==6) OR arg0=0xFFFFFFFF clear all */
    S31_OP_BT_CPU_LOAD   = 0x2A, /* -> s31_ctrl_cpu_load_t */
    S31_OP_BT_SET_AAC    = 0x2B, /* arg0 = bitrate_bps, arg1 = (vbr?1:0)|(force?2:0) */
    S31_OP_BT_SET_SBC    = 0x2C, /* arg0 = bitpool | (dual_ch << 8) */
    S31_OP_BT_SET_LHDC   = 0x2D, /* arg0 = quality_idx (3..8, 13=auto) */
    S31_OP_BT_CAPS       = 0x2E, /* -> ASCII text summary of peer sink SEPs */
    S31_OP_SYS_TELEM     = 0x2F, /* -> s31_ctrl_sys_telem_t */

    /* BLE Audio BAP Unicast Client / TWS / VCP (0x30..0x3F) */
    S31_OP_BLE_STATUS     = 0x30, /* -> s31_ctrl_ble_status_t */
    S31_OP_BLE_SCAN       = 0x31, /* arg0 = duration_sec (0 = stop) */
    S31_OP_BLE_SCAN_LIST  = 0x32, /* -> arg1 = count, payload = count * s31_ctrl_ble_scan_entry_t */
    S31_OP_BLE_CONNECT    = 0x33, /* arg0=idx0, arg1=idx1(0xFFFF=auto-mate) OR payload=7B/14B (bda+type) */
    S31_OP_BLE_DISCONNECT = 0x34, /* disconnect BLE Audio peers */
    S31_OP_BLE_SET_CODEC  = 0x35, /* arg0 = codec|(dur_code<<8)|(kbps<<16), arg1 = rate_hz */
    S31_OP_BLE_SET_VOL    = 0x36, /* arg0 = vol(0..255), arg1 = mute(0/1) */

    /* Legacy DSP V1 (0x40..0x42) & CLI Exec (0x4F) */
    S31_OP_DSP_GET        = 0x40, /* -> s31_dsp_config_t (legacy V1 compat) */
    S31_OP_DSP_SET        = 0x41, /* payload = s31_dsp_config_t (legacy V1 compat) */
    S31_OP_DSP_SAVE       = 0x42, /* arg0: 0=save NVS, 1=reset flat defaults, 2=reload NVS */
    S31_OP_CLI_EXEC       = 0x4F, /* payload = ASCII CLI command string */

    /* Modular Slot-Based DSP V2 (0x50..0x55) — shared by BOTH TX and RX */
    S31_OP_DSPV2_GET      = 0x50, /* -> s31_dspv2_cfg_t (1424 B) */
    S31_OP_DSPV2_SET      = 0x51, /* payload = s31_dspv2_cfg_t (1424 B, live click-free apply) */
    S31_OP_DSPV2_SAVE     = 0x52, /* arg0: 0=save NVS, 1=reset defaults, 2=reload NVS */

    /* RX Sink Specific Control & Status (0x58..0x59) */
    S31_OP_RX_CTRL        = 0x58, /* arg0: 0=volmode(arg1=0/1), 1=disc(0/1), 2=autoreconn(0/1), 3=disconnect, 4=reconn_last */
    S31_OP_RX_STATUS      = 0x59, /* -> s31_ctrl_rx_status_t */
} s31_ctrl_opcode_t;

typedef struct __attribute__((packed)) {
    uint8_t  link_state;
    uint8_t  media_state;
    uint8_t  active_codec;
    uint8_t  ldac_eqmid;
    uint8_t  scanning;
    uint8_t  avrc_connected;
    uint8_t  avrc_abs_vol;
    uint8_t  avrc_vol;
    uint8_t  usb_mounted;
    uint8_t  usb_hs;
    uint8_t  usb_play_active;
    uint8_t  usb_play_mute;
    int16_t  usb_play_vol_q8;
    uint16_t audio_mtu;
    uint32_t bt_rate_hz;
    uint32_t bt_bitrate_bps;
    uint32_t usb_play_rate_hz;
    uint32_t peer_cod;
    uint32_t hid_reports_sent;
    uint32_t ac_int_sent;
    uint32_t avrc_pt_rx_count;
    uint8_t  peer_bda[6];
    uint8_t  avrc_tg_connected;
    uint8_t  peer_battery_pct; /* 0..100, 0xFF = unknown/unsupported */
    char     peer_name[64];
} s31_ctrl_bt_status_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_bt_status_t) == 116u, "s31_ctrl_bt_status_t size mismatch");

typedef struct __attribute__((packed)) {
    uint8_t  bda[6];
    int8_t   rssi;
    uint8_t  is_audio;
    uint32_t cod;
    char     name[64];
} s31_ctrl_scan_entry_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_scan_entry_t) == 76u, "s31_ctrl_scan_entry_t size mismatch");

typedef struct __attribute__((packed)) {
    uint8_t  bda[6];
    uint8_t  pref_codec;
    uint8_t  pref_eqmid;
    uint32_t pref_rate_hz;
    uint32_t cod;
    char     name[64];
} s31_ctrl_mem_entry_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_mem_entry_t) == 80u, "s31_ctrl_mem_entry_t size mismatch");

typedef struct __attribute__((packed)) {
    uint16_t core0_pct_x10;
    uint16_t core1_pct_x10;
    uint16_t total_pct_x10;
    uint16_t reserved;
    uint32_t enc_avg_us;
    uint32_t enc_max_us;
    uint32_t frame_budget_us;
    uint32_t free_internal_b;
    uint32_t free_psram_b;
} s31_ctrl_cpu_load_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_cpu_load_t) == 28u, "s31_ctrl_cpu_load_t size mismatch");

typedef struct __attribute__((packed)) {
    uint16_t core0_pct_x10;
    uint16_t core1_pct_x10;
    uint16_t total_pct_x10;
    int16_t  die_temp_x10;
    uint16_t cpu_mhz;
    uint8_t  aac_vbr;
    uint8_t  aac_force;
    uint32_t aac_pref_bitrate;
    uint8_t  sbc_bitpool;
    uint8_t  sbc_dual_ch;
    uint8_t  lhdc_quality;
    uint8_t  dsp_active;
    uint32_t enc_avg_us;
    uint32_t enc_max_us;
    uint32_t frame_budget_us;
    uint32_t dsp_avg_us;
    uint32_t dsp_max_us;
    uint32_t dsp_rate_hz;
    int16_t  peak_in_l_x10;
    int16_t  peak_in_r_x10;
    int16_t  peak_out_l_x10;
    int16_t  peak_out_r_x10;
    int16_t  lim_gr_x10;
    int16_t  comp_gr_x10;     /* 0.1 dB compressor gain reduction (<= 0) */
    uint32_t free_internal_b;
    uint32_t free_psram_b;
    uint32_t tx_pkts_ok;
    uint32_t tx_drops;
    uint32_t ring_used_b;
    uint32_t ring_cap_b;
} s31_ctrl_sys_telem_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_sys_telem_t) == 80u, "s31_ctrl_sys_telem_t size mismatch");

typedef struct __attribute__((packed)) {
    uint8_t  state;
    uint8_t  scanning;
    uint8_t  connected;
    uint8_t  tws_stereo;
    uint8_t  peer2_connected;
    uint8_t  peer_has_lc3;
    uint8_t  peer_has_lc3plus;
    uint8_t  sink_ep_count;
    uint8_t  active_cis_count;
    uint8_t  pref_codec;
    uint8_t  active_codec;
    uint8_t  usb_feeding;
    uint8_t  vcp_active;
    uint8_t  vcp_vol;
    uint8_t  vcp_mute;
    uint8_t  peer_battery_pct; /* 0..100, 0xFF = unknown/unsupported */
    uint16_t conn_handle;
    uint16_t peer2_conn_handle;
    uint32_t pref_rate_hz;
    uint32_t pref_frame_us;
    uint32_t pref_bitrate_bps;
    uint32_t active_rate_hz;
    uint32_t active_frame_us;
    uint32_t active_bitrate_bps;
    uint32_t enc_avg_us;
    uint32_t enc_max_us;
    uint32_t tx_sdus_err;
    uint32_t tx_sdus_late;
    int32_t  tx_lead_us;
    uint32_t tx_sdus_ok_lo;
    uint8_t  peer_addr_msb[6];
    uint8_t  peer2_addr_msb[6];
    char     peer_name[40];
    char     peer2_name[40];
} s31_ctrl_ble_status_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_ble_status_t) == 160u, "s31_ctrl_ble_status_t size mismatch");

typedef struct __attribute__((packed)) {
    uint8_t  addr_msb[6];
    uint8_t  addr_type;
    int8_t   rssi;
    uint8_t  lea_flags;
    uint8_t  has_ascs;
    uint8_t  has_rsi;
    uint8_t  reserved;
    uint32_t audio_contexts;
    char     name[40];
} s31_ctrl_ble_scan_entry_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_ble_scan_entry_t) == 56u, "s31_ctrl_ble_scan_entry_t size mismatch");

/* ---------------- RX Sink Rich Status (128 B) ---------------- */
typedef struct __attribute__((packed)) {
    uint8_t  classic_connected;
    uint8_t  classic_streaming;
    uint8_t  classic_codec;    /* rx_codec_kind_t */
    uint8_t  discoverable;
    uint8_t  auto_reconnect;
    uint8_t  vol_dsp_mode;     /* 0=0dB bypass, 1=DSP gain */
    uint8_t  avrc_vol;         /* 0..127 */
    uint8_t  ble_streaming;
    uint8_t  ble_connected;
    uint8_t  ble_is_lc3plus;
    uint8_t  ble_cis_count;
    uint8_t  usb_cap_active;
    uint32_t bt_rate_hz;
    uint32_t usb_cap_rate_hz;
    uint32_t ble_rate_hz;
    uint32_t ble_frame_us;
    int32_t  asrc_trim_ppm;
    uint32_t rx_frames_lo;
    uint32_t rx_errors;
    uint8_t  peer_bda[6];
    uint8_t  own_bda[6];
    char     peer_name[64];
    uint8_t  reserved[12];
} s31_ctrl_rx_status_t;

S31_STATIC_ASSERT(sizeof(s31_ctrl_rx_status_t) == 128u, "s31_ctrl_rx_status_t size mismatch");

/* ---------------- Legacy DSP V1 Struct (416 B, backward compat) ---------------- */
#define S31_DSP_CFG_MAGIC       0x31505344u /* "DSP1" */
#define S31_DSP_CFG_VER         1u
#define S31_DSP_EQ_BANDS        10u
#define S31_DSP_MOD_COUNT       4u

typedef enum {
    S31_DSP_MOD_EQ      = 0,
    S31_DSP_MOD_VBASS   = 1,
    S31_DSP_MOD_EXCITER = 2,
    S31_DSP_MOD_LIMITER = 3,
} s31_dsp_mod_id_t;

typedef enum {
    S31_BQ_PEAKING   = 0,
    S31_BQ_LOWSHELF  = 1,
    S31_BQ_HIGHSHELF = 2,
    S31_BQ_LOWPASS   = 3,
    S31_BQ_HIGHPASS  = 4,
    S31_BQ_BANDPASS  = 5,
    S31_BQ_NOTCH     = 6,
    S31_BQ_ALLPASS   = 7,
} s31_bq_type_t;

typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  type;       /* s31_bq_type_t */
    uint16_t reserved;
    float    freq_hz;    /* 20..20000 */
    float    gain_db;    /* -18..+18 */
    float    q;          /* 0.2..16.0 */
    float    b0;
    float    b1;
    float    b2;
    float    a1;
    float    a2;
} s31_dsp_biquad_band_t;

S31_STATIC_ASSERT(sizeof(s31_dsp_biquad_band_t) == 36u, "s31_dsp_biquad_band_t size mismatch");

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  version;
    uint8_t  master_enable;
    uint8_t  order[S31_DSP_MOD_COUNT];
    uint8_t  eq_enable;
    uint8_t  vbass_enable;
    uint8_t  exciter_enable;
    uint8_t  limiter_enable;
    uint16_t reserved0;
    float    preamp_db;
    uint32_t coeff_rate_hz;
    float    vbass_cutoff_hz;
    float    vbass_drive;
    float    vbass_mix;
    float    exciter_freq_hz;
    float    exciter_drive;
    float    exciter_mix;
    float    limiter_ceil_db;
    float    reserved_f[1];
    s31_dsp_biquad_band_t bands[S31_DSP_EQ_BANDS];
} s31_dsp_config_t;

S31_STATIC_ASSERT(sizeof(s31_dsp_config_t) == 416u, "s31_dsp_config_t size mismatch");

/* ---------------- Modular Slot-Based DSP V2 Configuration (1424 B) ---------------- */
#define S31_DSPV2_MAGIC         0x32505344u /* "DSP2" */
#define S31_DSPV2_VER           2u
#define S31_DSPV2_MAX_SLOTS     8u
#define S31_DSPV2_PEQ_BANDS     10u

typedef enum {
    S31_MOD_NONE      = 0,
    S31_MOD_PEQ       = 1, /* 10-band Parametric EQ (duplicatable across slots!) */
    S31_MOD_GAIN      = 2, /* Preamp + L/R Balance + M/S Stereo Width + Mono + Polarity */
    S31_MOD_CROSSFEED = 3, /* BS2B / Bauer Headphone Natural Crossfeed */
    S31_MOD_VBASS     = 4, /* Psychoacoustic Virtual Bass + Subsonic HPF */
    S31_MOD_EXCITER   = 5, /* Harmonic Exciter (Tube Even / Tape Odd / Air Bright) */
    S31_MOD_LOUDNESS  = 6, /* Dynamic Fletcher-Munson Auto-Loudness Contour */
    S31_MOD_COMP      = 7, /* Soft-Knee RMS Compressor / Night Mode */
    S31_MOD_LIMITER   = 8, /* Envelope Anti-Clip Peak Limiter */
    S31_MOD_DRC       = 9, /* Full-Band / 2-Band / 3-Band Crossover Dynamic Range Compressor */
} s31_dspv2_mod_type_t;

typedef struct __attribute__((packed)) {
    float    pregain_db;   /* -18..+18 dB */
    float    thresh_db;    /* -60..0 dB */
    float    ratio;        /* 1.0..100.0 (100 = brickwall) */
    float    attack_ms;    /* 0.5..200 ms */
    float    release_ms;   /* 10..1500 ms */
    float    knee_db;      /* 0..12 dB */
    float    makeup_db;    /* 0..18 dB */
    uint8_t  enabled;      /* 0/1 */
    uint8_t  rsv[3];
} s31_drc_band_t;

S31_STATIC_ASSERT(sizeof(s31_drc_band_t) == 32u, "s31_drc_band_t size mismatch");

typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  type;       /* s31_bq_type_t (0..7) */
    uint16_t reserved;
    float    freq_hz;    /* 20..20000 */
    float    gain_db;    /* -18..+18 */
    float    q;          /* 0.2..16.0 */
} s31_dspv2_band_t;

S31_STATIC_ASSERT(sizeof(s31_dspv2_band_t) == 16u, "s31_dspv2_band_t size mismatch");

typedef struct __attribute__((packed)) {
    uint8_t  type;       /* s31_dspv2_mod_type_t */
    uint8_t  enabled;    /* 0=bypass, 1=active */
    uint8_t  uid;        /* Stable slot ID (1..255) for UI drag & duplicate */
    uint8_t  flags;      /* Reserved / mode flags */
    char     label[12];  /* UTF-8 / ASCII short block title */
    union {
        struct __attribute__((packed)) {
            s31_dspv2_band_t bands[S31_DSPV2_PEQ_BANDS]; /* 160 B */
        } peq;
        struct __attribute__((packed)) {
            float    gain_db;     /* -24..+12 dB */
            float    balance;     /* -1.0 (L) .. 0.0 .. +1.0 (R) */
            float    width;       /* 0.0 (mono) .. 1.0 (normal) .. 2.0 (wide) */
            uint8_t  mono_fold;   /* 0/1 */
            uint8_t  invert_l;    /* 0/1 */
            uint8_t  invert_r;    /* 0/1 */
            uint8_t  rsv;
        } gain;
        struct __attribute__((packed)) {
            float    cutoff_hz;   /* 500..1000 Hz */
            float    feed_db;     /* 1.0..9.5 dB */
            uint8_t  preset;      /* 0=Custom, 1=Default(700/4.5), 2=CMoy(700/6.0), 3=JMeier(650/9.5) */
            uint8_t  rsv[3];
        } crossfeed;
        struct __attribute__((packed)) {
            float    cutoff_hz;   /* 40..180 Hz */
            float    drive;       /* 0.0..2.0 */
            float    mix;         /* 0.0..1.0 */
            float    subsonic_hz; /* 0 (off) or 15..60 Hz */
        } vbass;
        struct __attribute__((packed)) {
            float    freq_hz;     /* 1500..12000 Hz */
            float    drive;       /* 0.0..2.0 */
            float    mix;         /* 0.0..1.0 */
            uint8_t  mode;        /* 0=Tube(Even), 1=Tape(Odd), 2=Air(Bright) */
            uint8_t  rsv[3];
        } exciter;
        struct __attribute__((packed)) {
            float    strength;    /* 0.0..1.0 */
            float    ref_db;      /* -40..0 dB (listening volume reference) */
            float    bass_max_db; /* 0..12 dB */
            float    treb_max_db; /* 0..8 dB */
        } loudness;
        struct __attribute__((packed)) {
            float    thresh_db;   /* -40..0 dB */
            float    ratio;       /* 1.0..12.0 */
            float    attack_ms;   /* 1..100 ms */
            float    release_ms;  /* 20..500 ms */
            float    makeup_db;   /* 0..18 dB */
            float    knee_db;     /* 0..12 dB */
        } comp;
        struct __attribute__((packed)) {
            float    ceil_db;     /* -6..0 dB */
            float    release_ms;  /* 10..300 ms */
            uint8_t  soft_mode;   /* 1=soft cubic+env, 0=brickwall env */
            uint8_t  rsv[3];
        } limiter;
        struct __attribute__((packed)) {
            uint8_t        mode;         /* 0=Full Band, 1=2-Band, 2=3-Band */
            uint8_t        xover_order;  /* 0=Butterworth 12dB/oct, 1=Linkwitz-Riley 24dB/oct */
            uint8_t        active_band;  /* UI selected band 0..2 */
            uint8_t        rsv0;
            float          xover_f1_hz;  /* 60..2000 Hz (default 220) */
            float          xover_q1;     /* 0.5..2.0 (default 0.707) */
            float          xover_f2_hz;  /* 800..12000 Hz (default 2500) */
            float          xover_q2;     /* 0.5..2.0 (default 0.707) */
            s31_drc_band_t band[3];      /* Low/Full, Mid/High, High (96 B; total 116 B <= 160 B) */
        } drc;
        uint8_t raw[160];
    } p;
} s31_dspv2_slot_t;

S31_STATIC_ASSERT(sizeof(s31_dspv2_slot_t) == 176u, "s31_dspv2_slot_t size mismatch");

typedef struct __attribute__((packed)) {
    uint32_t         magic;          /* S31_DSPV2_MAGIC */
    uint8_t          version;        /* S31_DSPV2_VER */
    uint8_t          master_enable;  /* 0=bit-perfect bypass, 1=active */
    uint8_t          slot_count;     /* 0..S31_DSPV2_MAX_SLOTS */
    uint8_t          reserved0;
    float            preamp_db;      /* Global preamp -18..+12 dB */
    uint32_t         sample_rate_hz; /* Last active processing rate */
    s31_dspv2_slot_t slots[S31_DSPV2_MAX_SLOTS];
} s31_dspv2_cfg_t;

S31_STATIC_ASSERT(sizeof(s31_dspv2_cfg_t) == 1424u, "s31_dspv2_cfg_t size mismatch");

#ifdef __cplusplus
}
#endif
