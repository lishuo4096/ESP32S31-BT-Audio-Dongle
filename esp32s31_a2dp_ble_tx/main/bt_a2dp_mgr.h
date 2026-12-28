/*
 * Bluetooth Classic GAP / A2DP Source / AVRCP Controller Manager
 *
 * - Registers 3 Source SEPs: LDAC (SEID 0), AAC (SEID 1), SBC (SEID 2)
 * - Discovery cache + CLI-driven scan / connect / disconnect / bond management
 * - Dynamic codec & sample-rate reconfiguration (LDAC 44.1/48/88.2/96k, AAC, SBC)
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_a2dp_api.h"
#include "esp_bt_defs.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BT_SCAN_MAX_DEVICES     32u
#define BT_MEM_MAX_DEVICES      8u
#define BT_DEV_NAME_MAX_LEN     64u

/* Bitmask of codecs known to be supported by a remembered peer (persisted in NVS) */
#define BT_CAP_SBC              (1u << 0)
#define BT_CAP_AAC              (1u << 1)
#define BT_CAP_LDAC             (1u << 2)
#define BT_CAP_LHDCV5           (1u << 3)
#define BT_CAP_APTX_HD          (1u << 4)
#define BT_CAP_APTX             (1u << 5)
#define BT_CAP_APTX_LL          (1u << 6)

typedef enum {
    BT_CODEC_AUTO = 0,
    BT_CODEC_LDAC,
    BT_CODEC_AAC,
    BT_CODEC_SBC,
    BT_CODEC_LHDCV5,
    BT_CODEC_APTX_HD,
    BT_CODEC_APTX,
    BT_CODEC_APTX_LL,
} bt_codec_kind_t;

typedef enum {
    BT_LDAC_EQMID_HQ = 0,   /* 990 / 909 kbps */
    BT_LDAC_EQMID_SQ = 1,   /* 660 / 606 kbps */
    BT_LDAC_EQMID_MQ = 2,   /* 330 / 303 kbps */
} bt_ldac_eqmid_t;

typedef enum {
    BT_LINK_IDLE = 0,
    BT_LINK_CONNECTING,
    BT_LINK_CONNECTED,
    BT_LINK_DISCONNECTING,
} bt_link_state_t;

typedef enum {
    BT_MEDIA_IDLE = 0,
    BT_MEDIA_STARTING,
    BT_MEDIA_STARTED,
    BT_MEDIA_STOPPING,
} bt_media_state_t;

typedef struct {
    bool          valid;
    esp_bd_addr_t bda;
    char          name[BT_DEV_NAME_MAX_LEN];
    int8_t        rssi;
    uint32_t      cod;
    bool          is_audio;
} bt_scan_dev_t;

typedef struct {
    uint8_t       valid;
    uint8_t       pref_codec;    /* bt_codec_kind_t */
    uint8_t       pref_eqmid;    /* bt_ldac_eqmid_t */
    uint8_t       cap_mask;      /* BT_CAP_* bitmask persisted from full SEP discovery */
    uint32_t      pref_rate_hz;
    uint32_t      cod;
    esp_bd_addr_t bda;
    char          name[BT_DEV_NAME_MAX_LEN];
} bt_mem_dev_t;

typedef struct {
    bool              initialized;
    bool              scanning;
    bt_link_state_t   link_state;
    bt_media_state_t  media_state;
    esp_bd_addr_t     peer_bda;
    char              peer_name[BT_DEV_NAME_MAX_LEN];
    uint32_t          peer_cod;
    esp_a2d_conn_hdl_t conn_hdl;
    uint16_t          audio_mtu;
    uint16_t          delay_tenth_ms;

    bt_codec_kind_t   active_codec;
    uint32_t          sample_rate_hz;
    uint8_t           channels;
    uint32_t          bitrate_bps;
    bt_ldac_eqmid_t   ldac_eqmid;
    uint8_t           lhdc_quality;     /* LHDC_QUALITY_* index (default 7 = 900k) */
    uint8_t           lhdc_bit_depth;   /* 16 or 24 */
    uint32_t          aac_pref_bitrate; /* 24000..320000 bps */
    bool              aac_pref_vbr;     /* true=VBR, false=CBR */
    bool              aac_pref_force;   /* true=override peer SEP max bitrate (capped to MTU) */
    uint8_t           sbc_pref_bitpool; /* 2..76 */
    bool              sbc_pref_dual_ch; /* true=Dual-Channel (SBC-XQ), false=Joint Stereo */

    /* Negotiated detail snapshots for encoder setup */
    uint8_t           ldac_cm_bit;
    esp_a2d_cie_m24_t aac_cie;
    esp_a2d_cie_sbc_t sbc_cie;

    bool              avrc_connected;
    bool              avrc_tg_connected;
    bool              avrc_abs_vol_supported;
    uint8_t           avrc_vol; /* 0..127 */
    uint8_t           peer_battery_pct; /* 0..100, 0xFF = unknown */
    uint32_t          avrc_pt_rx_count;
} bt_a2dp_status_t;

typedef void (*bt_mgr_event_log_cb_t)(const char *msg);

/**
 * @brief Register optional callback to echo async BT status lines to CDC console.
 */
void bt_a2dp_mgr_set_log_cb(bt_mgr_event_log_cb_t cb);

/**
 * @brief Initialize NVS, Classic BT Controller, Bluedroid, GAP, AVRCP CT, and A2DP Source (3 SEPs).
 */
esp_err_t bt_a2dp_mgr_init(void);

esp_err_t bt_a2dp_mgr_scan_start(uint8_t duration_sec);
esp_err_t bt_a2dp_mgr_scan_stop(void);
esp_err_t bt_a2dp_mgr_set_discoverable(bool enable);
void      bt_a2dp_mgr_restore_scan_mode(void);

typedef enum {
    BT_AUTORECONN_OFF   = 0, /* Manual connect only */
    BT_AUTORECONN_LAST  = 1, /* Active Master auto-reconnect to most-recent headset */
    BT_AUTORECONN_CYCLE = 2, /* Active Master round-robin top 3 remembered headsets (default) */
} bt_autoreconn_mode_t;

esp_err_t            bt_a2dp_mgr_set_autoreconn_mode(bt_autoreconn_mode_t mode);
bt_autoreconn_mode_t bt_a2dp_mgr_get_autoreconn_mode(void);
const char          *bt_autoreconn_mode_str(bt_autoreconn_mode_t mode);
void                 bt_a2dp_mgr_pause_autoreconn(bool pause);
bool                 bt_a2dp_mgr_is_autoreconn_paused(void);
size_t    bt_a2dp_mgr_get_scan_results(bt_scan_dev_t *out_list, size_t max_items);
size_t    bt_a2dp_mgr_get_remembered(bt_mem_dev_t *out_list, size_t max_items);
uint8_t   bt_a2dp_mgr_get_peer_cap_mask(const esp_bd_addr_t bda);
esp_err_t bt_a2dp_mgr_forget_remembered(const esp_bd_addr_t bda);

esp_err_t bt_a2dp_mgr_connect(const esp_bd_addr_t bda);
esp_err_t bt_a2dp_mgr_connect_with_codec(const esp_bd_addr_t bda, bt_codec_kind_t codec,
                                         uint32_t rate_hz, bt_ldac_eqmid_t eqmid);
esp_err_t bt_a2dp_mgr_connect_index(size_t idx);
esp_err_t bt_a2dp_mgr_disconnect(void);

esp_err_t bt_a2dp_mgr_stream_start(void);
esp_err_t bt_a2dp_mgr_stream_stop(void);

esp_err_t bt_a2dp_mgr_set_codec(bt_codec_kind_t codec, uint32_t rate_hz, bt_ldac_eqmid_t eqmid);
esp_err_t bt_a2dp_mgr_set_ldac_eqmid(bt_ldac_eqmid_t eqmid);
esp_err_t bt_a2dp_mgr_set_lhdc_quality(uint8_t quality_idx);
esp_err_t bt_a2dp_mgr_set_aac_params(uint32_t bitrate_bps, bool vbr, bool force);
esp_err_t bt_a2dp_mgr_set_sbc_params(uint8_t bitpool, bool dual_ch);
esp_err_t bt_a2dp_mgr_set_volume(uint8_t vol_0_127);
bool      bt_a2dp_mgr_is_abs_vol_active(void);
int16_t   bt_a2dp_avrc_vol_to_q8(uint8_t vol_0_127);
uint8_t   bt_a2dp_q8_to_avrc_vol(int16_t vol_q8, bool mute);

void      bt_a2dp_mgr_notify_usb_play(bool active, uint32_t usb_rate_hz);
void      bt_a2dp_mgr_notify_source_tone(bool tone_active);
void      bt_a2dp_mgr_get_status(bt_a2dp_status_t *out);

const char *bt_codec_kind_str(bt_codec_kind_t codec);
const char *bt_ldac_eqmid_str(bt_ldac_eqmid_t eqmid);
const char *bt_lhdc_quality_str(uint8_t quality_idx);
const char *bt_cod_category_str(uint32_t cod);

#ifdef __cplusplus
}
#endif
