/*
 * Bluetooth Classic GAP / A2DP Source / AVRCP Controller Manager
 */

#include "bt_a2dp_mgr.h"
#include "audio_encoder_pipeline.h"
#include "bt_a2dp_ldac_ext.h"
#include "bt_le_audio_tx.h"
#include "uac2_config.h"
#include "uac2_device.h"
#include "uac2_led.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_avrc_api.h"
#include "esp_attr.h"
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#if CONFIG_BT_HFP_AG_ENABLE
#include "esp_hf_ag_api.h"
#endif
#if CONFIG_BT_BLE_ENABLED
#include "esp_gap_ble_api.h"
#endif
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "bt_mgr";

#define BT_LOCAL_DEVICE_NAME        "ESP32S31 USB Dongle TX"
#define APP_RC_CT_TL_GET_CAPS       0
#define APP_RC_CT_TL_RN_VOL_CHG     1
#define APP_RC_CT_TL_SET_ABS_VOL    2

/* HID Consumer Control Usage Codes (HUT 0x0C) */
#define HID_CONSUMER_PLAY_PAUSE     0x00CDu
#define HID_CONSUMER_STOP           0x00B7u
#define HID_CONSUMER_SCAN_NEXT      0x00B5u
#define HID_CONSUMER_SCAN_PREV      0x00B6u
#define HID_CONSUMER_VOL_UP         0x00E9u
#define HID_CONSUMER_VOL_DOWN       0x00EAu
#define HID_CONSUMER_MUTE           0x00E2u

#define MGR_EVT_CHECK_STREAM        (1u << 0)
#define MGR_EVT_DO_RECONFIG         (1u << 1)
#define MGR_EVT_STOP_STREAM         (1u << 2)
#define MGR_EVT_RECONF_RECONNECT    (1u << 3)
#define MGR_EVT_HB_BOUNCE           (1u << 4)

static portMUX_TYPE s_mgr_mux = portMUX_INITIALIZER_UNLOCKED;
static bt_a2dp_status_t s_st;
static EXT_RAM_BSS_ATTR bt_scan_dev_t s_scan_devs[BT_SCAN_MAX_DEVICES];
static size_t s_scan_cnt = 0;

#define BT_MEM_NVS_NS       "bt_mem"
#define BT_MEM_NVS_KEY      "list_v1"
#define BT_AR_NVS_KEY       "ar_mode2"
#define BT_MEM_BLOB_MAGIC   0x53314D31u /* "S1M1" */

/* Page timeout units = 0.625 ms:
 *   0x0FA0 = 4000 slots = 2.50 s (fast Master auto-reconnect round-robin)
 *   0x2000 = 8192 slots = 5.12 s (standard manual connect) */
#define BT_PAGE_TOUT_AUTORECONN  0x0FA0u
#define BT_PAGE_TOUT_NORMAL      0x2000u
#define BT_AUTORECONN_MAX_CYCLE  3u

typedef struct {
    uint32_t     magic;
    uint32_t     count;
    bt_mem_dev_t items[BT_MEM_MAX_DEVICES];
} bt_mem_blob_t;

static bt_mem_dev_t s_mem_devs[BT_MEM_MAX_DEVICES];
static size_t s_mem_cnt = 0;

static bt_mgr_event_log_cb_t s_log_cb = NULL;
static TaskHandle_t s_mgr_task = NULL;

static bool s_pending_connect = false;
static esp_bd_addr_t s_pending_bda = { 0 };
static bool s_want_stream = false;
static bool s_usb_play_active = false;
static bool s_tone_active = false;
static bool s_cfg_ready = false;
static uint32_t s_usb_rate_hz = 48000u;

typedef struct {
    bool            pending;
    bool            resume_after;
    bt_codec_kind_t codec;
    uint32_t        rate_hz;
    bt_ldac_eqmid_t eqmid;
} bt_reconfig_req_t;

static bt_reconfig_req_t s_reconf = { 0 };
static bool          s_reconf_in_flight = false;
static bool          s_reconf_fb_armed = false;
static esp_bd_addr_t s_reconf_fb_bda = { 0 };
static bt_codec_kind_t s_reconf_fb_codec = BT_CODEC_AUTO;
static uint8_t       s_reconf_fb_btc_id = 0u;
static uint8_t       s_reconf_fb_info[20] = { 0 };
static esp_avrc_rn_evt_cap_mask_t s_avrc_rn_cap = { 0 };

/* Hybrid Smart Reconnect & Conditional High-Bitrate Master Takeover:
 * - Default scan mode is ESP_BT_CONNECTABLE (zero Role Switch, so S31's preview
 *   olc_acl_rsw bugs are never hit!). Mid/low-bitrate headsets (GX60/H1i AAC/SBC)
 *   connect in ~1.2 s and stream immediately without bouncing.
 * - High-bitrate LDAC/LHDC headsets (e.g. 1MORE) that auto-reconnect as ACL Master
 *   (TX=SLAVE) choke on Slave->Master LDAC 96k; TX smoothly bounces ONLY those links:
 *   temporarily sets NON_CONNECTABLE (prevents page collision), waits 600 ms, drops
 *   the Slave ACL cleanly, and pages back as native Master (2.5 s timeout, up to 4 tries). */
static volatile bool          s_discoverable = false;
static bt_autoreconn_mode_t   s_ar_mode = BT_AUTORECONN_OFF;
static volatile bool          s_ar_paused = false;
static volatile bool          s_ar_in_flight = false;
static size_t                 s_ar_idx = 0u;
static int64_t                s_ar_next_try_us = 0;
static bool                   s_preempt_connect = false;
static esp_bd_addr_t          s_preempt_bda = { 0 };

typedef enum {
    HB_PHASE_IDLE = 0,
    HB_PHASE_DROP,
    HB_PHASE_PAGE,
} hb_bounce_phase_t;

#define HB_BOUNCE_MAX_TRIES   4u
static volatile bool          s_hb_bounce_active = false;
static volatile hb_bounce_phase_t s_hb_bounce_phase = HB_PHASE_IDLE;
static volatile bool          s_hb_bounce_acl_down = false;
static uint8_t                s_hb_bounce_retry = 0u;
static esp_bd_addr_t          s_hb_bounce_bda = { 0 };
static int64_t                s_hb_bounce_last_us = 0;
static esp_bd_addr_t          s_hb_bounce_last_bda = { 0 };
static uint8_t                s_hb_bounce_btc_id = 0u;
static uint8_t                s_hb_bounce_info[20] = { 0 };

#if CONFIG_BT_HFP_AG_ENABLE
/* Proactive HFP AG SLC battery probe: when TX initiates A2DP (manual connect or
 * Master takeover), many speakers/headsets wait for AG to open HFP SLC before sending
 * AT+XAPL / AT+IPHONEACCEV / AT+BIEV battery reports. Zero SCO audio is ever opened. */
static volatile bool          s_hfp_slc_conn = false;
static volatile int64_t       s_hfp_probe_due_us = 0;
static esp_bd_addr_t          s_hfp_probe_bda = { 0 };
#endif

static void ar_load_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(BT_MEM_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = (uint8_t)BT_AUTORECONN_OFF;
        if (nvs_get_u8(h, BT_AR_NVS_KEY, &v) == ESP_OK && v <= (uint8_t)BT_AUTORECONN_CYCLE) {
            s_ar_mode = (bt_autoreconn_mode_t)v;
        }
        nvs_close(h);
    }
}

static void ar_save_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(BT_MEM_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        (void)nvs_set_u8(h, BT_AR_NVS_KEY, (uint8_t)s_ar_mode);
        (void)nvs_commit(h);
        nvs_close(h);
    }
}

const char *bt_autoreconn_mode_str(bt_autoreconn_mode_t mode)
{
    switch (mode) {
    case BT_AUTORECONN_OFF:   return "OFF";
    case BT_AUTORECONN_LAST:  return "LAST";
    case BT_AUTORECONN_CYCLE: return "CYCLE";
    default:                  return "?";
    }
}

void bt_a2dp_mgr_restore_scan_mode(void)
{
    if (!s_st.initialized) {
        return;
    }
    if (s_hb_bounce_active) {
        (void)esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    } else if (s_discoverable) {
        (void)esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    } else {
        (void)esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    }
}

esp_err_t bt_a2dp_mgr_set_autoreconn_mode(bt_autoreconn_mode_t mode)
{
    if (mode > BT_AUTORECONN_CYCLE) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mgr_mux);
    s_ar_mode = mode;
    if (mode != BT_AUTORECONN_OFF) {
        s_ar_paused = false;
        s_ar_idx = 0u;
        s_ar_next_try_us = esp_timer_get_time() + 500000LL;
    }
    portEXIT_CRITICAL(&s_mgr_mux);
    ar_save_nvs();
    return ESP_OK;
}

bt_autoreconn_mode_t bt_a2dp_mgr_get_autoreconn_mode(void)
{
    return s_ar_mode;
}

void bt_a2dp_mgr_pause_autoreconn(bool pause)
{
    portENTER_CRITICAL(&s_mgr_mux);
    s_ar_paused = pause;
    if (!pause) {
        s_ar_next_try_us = esp_timer_get_time() + 600000LL;
    }
    portEXIT_CRITICAL(&s_mgr_mux);
}

bool bt_a2dp_mgr_is_autoreconn_paused(void)
{
    return s_ar_paused;
}

static void restore_usb_digital_volume(void)
{
    int16_t q8 = 0;
    bool mute = false;
    uac2_device_get_play_vol(&q8, &mute);
    const audio_volume_state_t vol = { .mute = mute, .volume_q8_8_db = q8 };
    audio_encoder_pipeline_set_usb_volume(&vol);
}

static void mgr_log(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    ESP_LOGI(TAG, "%s", buf);
    if (s_log_cb) {
        s_log_cb(buf);
    }
}

static char *bda_to_str(const esp_bd_addr_t bda, char *out, size_t len)
{
    if (out == NULL || len < 18u) {
        return NULL;
    }
    snprintf(out, len, "%02X:%02X:%02X:%02X:%02X:%02X",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    return out;
}

const char *bt_codec_kind_str(bt_codec_kind_t codec)
{
    switch (codec) {
    case BT_CODEC_AUTO:    return "AUTO";
    case BT_CODEC_LDAC:    return "LDAC";
    case BT_CODEC_LHDCV5:  return "LHDC-V5";
    case BT_CODEC_APTX_HD: return "aptX-HD";
    case BT_CODEC_APTX:    return "aptX";
    case BT_CODEC_APTX_LL: return "aptX-LL";
    case BT_CODEC_AAC:     return "AAC";
    case BT_CODEC_SBC:     return "SBC";
    default:               return "NONE";
    }
}

const char *bt_lhdc_quality_str(uint8_t quality_idx)
{
    switch (quality_idx) {
    case 3:  return "256k";
    case 4:  return "320k";
    case 5:  return "400k";
    case 6:  return "500k";
    case 7:  return "900k";
    case 8:  return "1000k";
    case 13: return "AUTO";
    default: return "auto";
    }
}

static uint32_t lhdc_quality_to_bps(uint8_t quality_idx)
{
    switch (quality_idx) {
    case 3:  return 256000u;
    case 4:  return 320000u;
    case 5:  return 400000u;
    case 6:  return 500000u;
    case 7:  return 900000u;
    case 8:  return 1000000u;
    case 13: return 900000u;
    default: return 900000u;
    }
}

const char *bt_ldac_eqmid_str(bt_ldac_eqmid_t eqmid)
{
    switch (eqmid) {
    case BT_LDAC_EQMID_HQ: return "HQ (990/909k)";
    case BT_LDAC_EQMID_SQ: return "SQ (660/606k)";
    case BT_LDAC_EQMID_MQ: return "MQ (330/303k)";
    default:               return "?";
    }
}

const char *bt_cod_category_str(uint32_t cod)
{
    if (cod == 0u) {
        return "Unknown";
    }
    const uint32_t major = (cod >> 8) & 0x1Fu;
    const uint32_t minor = (cod >> 2) & 0x3Fu;
    switch (major) {
    case 0x04u: /* Audio / Video */
        switch (minor) {
        case 0x01u: return "Headset";
        case 0x02u: return "Hands-free";
        case 0x04u: return "Microphone";
        case 0x05u: return "Speaker";
        case 0x06u: return "Headphones";
        case 0x07u: return "Portable Audio";
        case 0x08u: return "Car Audio";
        case 0x09u: return "Set-top Box";
        case 0x0Au: return "HiFi Audio";
        default:    return "Audio/Video";
        }
    case 0x01u: return "Computer";
    case 0x02u: return "Phone";
    case 0x05u: return "Peripheral";
    case 0x07u: return "Wearable";
    default:    return "Other";
    }
}

static void mem_load_nvs(void)
{
    nvs_handle_t h = 0;
    if (nvs_open(BT_MEM_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    bt_mem_blob_t blob;
    size_t sz = sizeof(blob);
    if (nvs_get_blob(h, BT_MEM_NVS_KEY, &blob, &sz) == ESP_OK &&
        sz == sizeof(blob) &&
        blob.magic == BT_MEM_BLOB_MAGIC &&
        blob.count <= BT_MEM_MAX_DEVICES) {
        portENTER_CRITICAL(&s_mgr_mux);
        memcpy(s_mem_devs, blob.items, sizeof(s_mem_devs));
        s_mem_cnt = (size_t)blob.count;
        portEXIT_CRITICAL(&s_mgr_mux);
    }
    nvs_close(h);
}

static void mem_save_nvs(void)
{
    bt_mem_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = BT_MEM_BLOB_MAGIC;
    portENTER_CRITICAL(&s_mgr_mux);
    blob.count = (uint32_t)s_mem_cnt;
    memcpy(blob.items, s_mem_devs, sizeof(s_mem_devs));
    portEXIT_CRITICAL(&s_mgr_mux);

    nvs_handle_t h = 0;
    if (nvs_open(BT_MEM_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_blob(h, BT_MEM_NVS_KEY, &blob, sizeof(blob)) == ESP_OK) {
            nvs_commit(h);
        }
        nvs_close(h);
    }
}

static uint8_t codec_kind_to_cap_bit(bt_codec_kind_t c)
{
    switch (c) {
    case BT_CODEC_SBC:     return BT_CAP_SBC;
    case BT_CODEC_AAC:     return BT_CAP_AAC;
    case BT_CODEC_LDAC:    return BT_CAP_LDAC;
    case BT_CODEC_LHDCV5:  return BT_CAP_LHDCV5;
    case BT_CODEC_APTX_HD: return BT_CAP_APTX_HD;
    case BT_CODEC_APTX:    return BT_CAP_APTX;
    case BT_CODEC_APTX_LL: return BT_CAP_APTX_LL;
    default:               return 0u;
    }
}

static uint8_t compute_live_seps_cap_mask(size_t *out_sep_cnt)
{
    bt_a2dp_peer_sep_info_t seps[BT_A2DP_MAX_PEER_SEPS];
    const size_t n = bt_a2dp_ldac_get_peer_seps(seps, BT_A2DP_MAX_PEER_SEPS);
    if (out_sep_cnt) *out_sep_cnt = n;
    uint8_t mask = 0u;
    for (size_t i = 0; i < n; i++) {
        if (seps[i].vendor_id == BT_VENDOR_LDAC) mask |= BT_CAP_LDAC;
        else if (seps[i].vendor_id == BT_VENDOR_LHDCV5) mask |= BT_CAP_LHDCV5;
        else if (seps[i].vendor_id == BT_VENDOR_APTX_HD) mask |= BT_CAP_APTX_HD;
        else if (seps[i].vendor_id == BT_VENDOR_APTX) mask |= BT_CAP_APTX;
        else if (seps[i].vendor_id == BT_VENDOR_APTX_LL) mask |= BT_CAP_APTX_LL;
        if (seps[i].codec_type == ESP_A2D_MCT_M24) mask |= BT_CAP_AAC;
        if (seps[i].codec_type == ESP_A2D_MCT_SBC) mask |= BT_CAP_SBC;
    }
    return mask;
}

uint8_t bt_a2dp_mgr_get_peer_cap_mask(const esp_bd_addr_t bda)
{
    if (bda == NULL) return 0u;
    uint8_t mask = 0u;
    portENTER_CRITICAL(&s_mgr_mux);
    for (size_t i = 0; i < s_mem_cnt; i++) {
        if (memcmp(s_mem_devs[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
            mask = s_mem_devs[i].cap_mask;
            break;
        }
    }
    portEXIT_CRITICAL(&s_mgr_mux);
    return mask;
}

static void mem_upsert_device(const esp_bd_addr_t bda, const char *name, uint32_t cod,
                              bt_codec_kind_t codec, uint32_t rate_hz, bt_ldac_eqmid_t eqmid)
{
    if (bda == NULL) {
        return;
    }
    size_t sep_cnt = 0u;
    uint8_t discovered_mask = compute_live_seps_cap_mask(&sep_cnt) | codec_kind_to_cap_bit(codec);
    bt_mem_dev_t entry;
    memset(&entry, 0, sizeof(entry));

    portENTER_CRITICAL(&s_mgr_mux);
    int found = -1;
    for (size_t i = 0; i < s_mem_cnt; i++) {
        if (memcmp(s_mem_devs[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
            found = (int)i;
            entry = s_mem_devs[i];
            break;
        }
    }
    entry.valid = 1u;
    memcpy(entry.bda, bda, ESP_BD_ADDR_LEN);
    if (name != NULL && name[0] != '\0') {
        snprintf(entry.name, sizeof(entry.name), "%s", name);
    }
    if (cod != 0u) {
        entry.cod = cod;
    }
    if (codec != BT_CODEC_AUTO) {
        entry.pref_codec = (uint8_t)codec;
    }
    if (rate_hz != 0u) {
        entry.pref_rate_hz = rate_hz;
    }
    entry.pref_eqmid = (uint8_t)eqmid;
    /* Merge (OR) discovered codec capabilities into NVS so Acceptor reconnects
     * reporting only 1 SEP still retain the peer's full first-pairing codec list! */
    entry.cap_mask |= discovered_mask;

    if (found >= 0) {
        for (int i = found; i > 0; i--) {
            s_mem_devs[i] = s_mem_devs[i - 1];
        }
        s_mem_devs[0] = entry;
    } else {
        size_t move_cnt = (s_mem_cnt < BT_MEM_MAX_DEVICES) ? s_mem_cnt : (BT_MEM_MAX_DEVICES - 1u);
        for (size_t i = move_cnt; i > 0; i--) {
            s_mem_devs[i] = s_mem_devs[i - 1];
        }
        s_mem_devs[0] = entry;
        if (s_mem_cnt < BT_MEM_MAX_DEVICES) {
            s_mem_cnt++;
        }
    }
    portEXIT_CRITICAL(&s_mgr_mux);

    mem_save_nvs();
}

static void update_led_from_state(void)
{
    if (s_st.scanning) {
        uac2_led_set_state(UAC2_LED_BT_SCANNING);
        return;
    }
    switch (s_st.link_state) {
    case BT_LINK_CONNECTING:
        uac2_led_set_state(UAC2_LED_BT_CONNECTING);
        break;
    case BT_LINK_CONNECTED:
        if (s_st.active_codec == BT_CODEC_LDAC || s_st.active_codec == BT_CODEC_LHDCV5) {
            uac2_led_set_state(UAC2_LED_BT_LDAC);
        } else if (s_st.active_codec == BT_CODEC_AAC ||
                   s_st.active_codec == BT_CODEC_APTX_HD ||
                   s_st.active_codec == BT_CODEC_APTX ||
                   s_st.active_codec == BT_CODEC_APTX_LL) {
            uac2_led_set_state(UAC2_LED_BT_AAC);
        } else {
            uac2_led_set_state(UAC2_LED_BT_SBC);
        }
        break;
    case BT_LINK_IDLE:
    case BT_LINK_DISCONNECTING:
    default:
        uac2_led_set_state(UAC2_LED_BT_IDLE);
        break;
    }
}

static bool extract_eir_name(const uint8_t *eir, char *out_name, size_t max_len)
{
    if (eir == NULL || out_name == NULL || max_len == 0u) {
        return false;
    }
    uint8_t name_len = 0;
    uint8_t *p = esp_bt_gap_resolve_eir_data((uint8_t *)eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &name_len);
    if (p == NULL) {
        p = esp_bt_gap_resolve_eir_data((uint8_t *)eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &name_len);
    }
    if (p == NULL || name_len == 0u) {
        return false;
    }
    if (name_len >= max_len) {
        name_len = (uint8_t)(max_len - 1u);
    }
    memcpy(out_name, p, name_len);
    out_name[name_len] = '\0';
    return true;
}

static void upsert_scan_device(const esp_bd_addr_t bda, const char *name, int8_t rssi, uint32_t cod, bool have_cod, bool have_rssi)
{
    bool is_new = false;
    bool is_audio = false;
    if (have_cod && esp_bt_gap_is_valid_cod(cod)) {
        const uint32_t srvc = esp_bt_gap_get_cod_srvc(cod);
        const uint32_t major = esp_bt_gap_get_cod_major_dev(cod);
        is_audio = ((srvc & (ESP_BT_COD_SRVC_RENDERING | ESP_BT_COD_SRVC_AUDIO)) != 0u) ||
                   (major == ESP_BT_COD_MAJOR_DEV_AV);
    }

    portENTER_CRITICAL(&s_mgr_mux);
    bt_scan_dev_t *slot = NULL;
    size_t slot_idx = 0;
    for (size_t i = 0; i < s_scan_cnt; i++) {
        if (memcmp(s_scan_devs[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
            slot = &s_scan_devs[i];
            slot_idx = i;
            break;
        }
    }
    if (slot == NULL) {
        if (s_scan_cnt < BT_SCAN_MAX_DEVICES) {
            slot_idx = s_scan_cnt;
            slot = &s_scan_devs[s_scan_cnt++];
            memset(slot, 0, sizeof(*slot));
            slot->valid = true;
            slot->rssi = -127;
            memcpy(slot->bda, bda, ESP_BD_ADDR_LEN);
            is_new = true;
        }
    }
    if (slot != NULL) {
        if (name != NULL && name[0] != '\0') {
            snprintf(slot->name, sizeof(slot->name), "%s", name);
        }
        if (have_rssi) {
            slot->rssi = rssi;
        }
        if (have_cod) {
            slot->cod = cod;
            slot->is_audio = is_audio;
        }
    }
    const bt_scan_dev_t snap = slot ? *slot : (bt_scan_dev_t){ 0 };
    portEXIT_CRITICAL(&s_mgr_mux);

    if (slot != NULL && (is_new || (name != NULL && name[0] != '\0'))) {
        char bstr[18];
        bda_to_str(bda, bstr, sizeof(bstr));
        mgr_log("[SCAN] #%u %s rssi=%d cod=0x%06lx %s name=\"%s\"",
                (unsigned)slot_idx, bstr, (int)snap.rssi, (unsigned long)snap.cod,
                snap.is_audio ? "[AUDIO]" : "[OTHER]",
                snap.name[0] ? snap.name : "(unknown)");
    }
}

static void register_local_seps(void)
{
    esp_err_t err;
    uint8_t vinfo[20];

    /* Register SBC (SEID 2) FIRST so Bluedroid's mandatory SBC SEP check succeeds for all others */
    esp_a2d_mcc_t sbc_mcc = { 0 };
    sbc_mcc.type = ESP_A2D_MCT_SBC;
    sbc_mcc.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_48K | ESP_A2D_SBC_CIE_SF_44K;
    sbc_mcc.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO |
                                   ESP_A2D_SBC_CIE_CH_MODE_STEREO |
                                   ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL |
                                   ESP_A2D_SBC_CIE_CH_MODE_MONO;
    sbc_mcc.cie.sbc_info.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_16 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_12 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_8 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_4;
    sbc_mcc.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_8 | ESP_A2D_SBC_CIE_NUM_SUBBANDS_4;
    sbc_mcc.cie.sbc_info.alloc_mthd = ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS | ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR;
    sbc_mcc.cie.sbc_info.min_bitpool = 2;
    sbc_mcc.cie.sbc_info.max_bitpool = 76; /* Allows SBC-XQ Dual-Ch / high bitpool */
    err = esp_a2d_source_register_stream_endpoint(2, &sbc_mcc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register SBC SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 0 (highest priority): LDAC 44.1 / 48 / 88.2 / 96 kHz */
    err = bt_a2dp_ldac_register_src_sep(0, BT_LDAC_SF_ALL_96K, BT_LDAC_CM_ALL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register LDAC SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 1: AAC-LC 44.1 / 48 kHz stereo up to 320 kbps */
    esp_a2d_mcc_t aac_mcc = { 0 };
    aac_mcc.type = ESP_A2D_MCT_M24;
    aac_mcc.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
    aac_mcc.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC | ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC;
    aac_mcc.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
    aac_mcc.cie.m24_info.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
    aac_mcc.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_2 | ESP_A2D_M24_CIE_CH_1;
    aac_mcc.cie.m24_info.vbr = ESP_A2D_M24_CIE_VBR_SUPPORT;
    /* 320000 bps = 0x04E200 */
    aac_mcc.cie.m24_info.br1 = 0x04;
    aac_mcc.cie.m24_info.br2 = 0xE2;
    aac_mcc.cie.m24_info.br3 = 0x00;
    err = esp_a2d_source_register_stream_endpoint(1, &aac_mcc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register AAC SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 3: LHDC V5 (44.1 / 48 / 96 kHz, 24/16-bit, up to 1000 kbps) */
    bt_a2dp_vendor_build_lhdcv5_info(vinfo, BT_LHDCV5_SF_ALL_96K,
                                     BT_LHDCV5_BITS_24 | BT_LHDCV5_BITS_16,
                                     BT_LHDCV5_MAXBR_1000K);
    err = bt_a2dp_vendor_register_src_sep(3, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register LHDC-V5 SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 4: aptX HD (44.1 / 48 kHz, 24-bit, 576 kbps) */
    bt_a2dp_vendor_build_aptx_hd_info(vinfo, BT_APTX_SF_ALL);
    err = bt_a2dp_vendor_register_src_sep(4, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register aptX-HD SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 5: aptX Classic (44.1 / 48 kHz, 16-bit, 352/384 kbps, NO RTP) */
    bt_a2dp_vendor_build_aptx_info(vinfo, BT_APTX_SF_ALL);
    err = bt_a2dp_vendor_register_src_sep(5, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register aptX SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 6: aptX LL (44.1 / 48 kHz, 16-bit, 352/384 kbps Low Latency, NO RTP) */
    bt_a2dp_vendor_build_aptx_ll_info(vinfo, BT_APTX_SF_ALL);
    err = bt_a2dp_vendor_register_src_sep(6, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register aptX-LL SEP failed: %s", esp_err_to_name(err));
    }
}

static void apply_negotiated_cfg(const esp_a2d_mcc_t *mcc)
{
    if (mcc == NULL) {
        return;
    }

    if (mcc->type == ESP_A2D_MCT_NON_A2DP) {
        bt_a2dp_vendor_cfg_t vcfg = { 0 };
        if (bt_a2dp_vendor_get_negotiated_cfg(&vcfg)) {
            portENTER_CRITICAL(&s_mgr_mux);
            s_st.sample_rate_hz = vcfg.sample_rate_hz ? vcfg.sample_rate_hz : 48000u;
            s_st.channels = 2u;
            switch (vcfg.vendor_id) {
            case BT_VENDOR_LDAC: {
                s_st.active_codec = BT_CODEC_LDAC;
                s_st.ldac_cm_bit = vcfg.cm_bit;
                s_st.channels = (vcfg.cm_bit == BT_LDAC_CM_MONO) ? 1u : 2u;
                const bool is_44 = (s_st.sample_rate_hz == 44100u || s_st.sample_rate_hz == 88200u);
                if (s_st.ldac_eqmid == BT_LDAC_EQMID_HQ) s_st.bitrate_bps = is_44 ? 909000u : 990000u;
                else if (s_st.ldac_eqmid == BT_LDAC_EQMID_SQ) s_st.bitrate_bps = is_44 ? 606000u : 660000u;
                else s_st.bitrate_bps = is_44 ? 303000u : 330000u;
                break;
            }
            case BT_VENDOR_LHDCV5: {
                s_st.active_codec = BT_CODEC_LHDCV5;
                s_st.lhdc_bit_depth = vcfg.bit_depth ? vcfg.bit_depth : 24u;
                /* Respect peer's negotiated LHDC-V5 max bitrate ceiling (raw_info[10] bits 5:4) */
                const uint8_t max_br = (uint8_t)(vcfg.raw_info[10] & 0x30u);
                uint8_t max_q = 8u; /* 1000 kbps */
                if (max_br == BT_LHDCV5_MAXBR_400K)      max_q = 5u; /* 400 kbps */
                else if (max_br == BT_LHDCV5_MAXBR_500K) max_q = 6u; /* 500 kbps */
                else if (max_br == BT_LHDCV5_MAXBR_900K) max_q = 7u; /* 900 kbps */
                if (s_st.lhdc_quality != 13u && s_st.lhdc_quality > max_q) {
                    s_st.lhdc_quality = max_q;
                }
                s_st.bitrate_bps = lhdc_quality_to_bps(s_st.lhdc_quality);
                break;
            }
            case BT_VENDOR_APTX_HD:
                s_st.active_codec = BT_CODEC_APTX_HD;
                s_st.bitrate_bps = (s_st.sample_rate_hz == 44100u) ? 529200u : 576000u;
                break;
            case BT_VENDOR_APTX:
                s_st.active_codec = BT_CODEC_APTX;
                s_st.bitrate_bps = (s_st.sample_rate_hz == 44100u) ? 352800u : 384000u;
                break;
            case BT_VENDOR_APTX_LL:
                s_st.active_codec = BT_CODEC_APTX_LL;
                s_st.bitrate_bps = (s_st.sample_rate_hz == 44100u) ? 352800u : 384000u;
                break;
            default:
                break;
            }
            portEXIT_CRITICAL(&s_mgr_mux);

            mgr_log("[A2DP] Negotiated codec: %s @ %lu Hz, %u-bit, %lu bps",
                    bt_codec_kind_str(s_st.active_codec),
                    (unsigned long)s_st.sample_rate_hz,
                    (unsigned)(vcfg.bit_depth ? vcfg.bit_depth : 24u),
                    (unsigned long)s_st.bitrate_bps);
        }
    } else if (mcc->type == ESP_A2D_MCT_M24) {
        const esp_a2d_cie_m24_t *m = &mcc->cie.m24_info;
        uint32_t hz = 44100u;
        if (m->samp_freq2 & ESP_A2D_M24_CIE_SF2_48K) hz = 48000u;
        else if (m->samp_freq1 & ESP_A2D_M24_CIE_SF1_44K) hz = 44100u;
        else if (m->samp_freq1 & ESP_A2D_M24_CIE_SF1_32K) hz = 32000u;
        else if (m->samp_freq2 & ESP_A2D_M24_CIE_SF2_96K) hz = 96000u;
        else if (m->samp_freq2 & ESP_A2D_M24_CIE_SF2_88K) hz = 88200u;

        uint32_t br = ((uint32_t)(m->br1 & 0x7Fu) << 16) | ((uint32_t)m->br2 << 8) | (uint32_t)m->br3;
        if (br == 0u || br > 320000u) {
            br = 320000u;
        }
        if (s_st.aac_pref_bitrate >= 64000u && s_st.aac_pref_bitrate < br) {
            br = s_st.aac_pref_bitrate;
        }
        portENTER_CRITICAL(&s_mgr_mux);
        s_st.active_codec = BT_CODEC_AAC;
        s_st.sample_rate_hz = hz;
        s_st.channels = (m->ch & ESP_A2D_M24_CIE_CH_1) ? 1u : 2u;
        s_st.bitrate_bps = br;
        s_st.aac_cie = *m;
        portEXIT_CRITICAL(&s_mgr_mux);

        mgr_log("[A2DP] Negotiated codec: AAC-LC @ %lu Hz, %u ch, %lu bps (%s)",
                (unsigned long)hz, (unsigned)s_st.channels, (unsigned long)br,
                s_st.aac_pref_vbr ? "VBR" : "CBR");
    } else if (mcc->type == ESP_A2D_MCT_SBC) {
        const esp_a2d_cie_sbc_t *s = &mcc->cie.sbc_info;
        uint32_t hz = 44100u;
        if (s->samp_freq & ESP_A2D_SBC_CIE_SF_48K) hz = 48000u;
        else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_44K) hz = 44100u;
        else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_32K) hz = 32000u;
        else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_16K) hz = 16000u;

        const bool is_dual = (s->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL) != 0u;
        const uint32_t bp = s->max_bitpool ? s->max_bitpool : 53u;
        const uint32_t fbytes = 4u + (4u * 8u * 2u) / 8u + (is_dual ? (16u * 2u * bp + 7u) / 8u : (8u + 16u * bp + 7u) / 8u);
        const uint32_t est_br = (fbytes * 8u * hz) / 128u;

        portENTER_CRITICAL(&s_mgr_mux);
        s_st.active_codec = BT_CODEC_SBC;
        s_st.sample_rate_hz = hz;
        s_st.channels = (s->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) ? 1u : 2u;
        s_st.bitrate_bps = est_br;
        s_st.sbc_cie = *s;
        portEXIT_CRITICAL(&s_mgr_mux);

        mgr_log("[A2DP] Negotiated codec: SBC @ %lu Hz, %s, bitpool=%u..%u (~%lu bps)",
                (unsigned long)hz, is_dual ? "Dual-Ch(XQ)" : "JointStereo",
                (unsigned)s->min_bitpool, (unsigned)s->max_bitpool, (unsigned long)est_br);
    }
    update_led_from_state();
    if (s_st.link_state == BT_LINK_CONNECTED) {
        mem_upsert_device(s_st.peer_bda, s_st.peer_name, s_st.peer_cod,
                          s_st.active_codec, s_st.sample_rate_hz, s_st.ldac_eqmid);
    }
    s_cfg_ready = true;
    if (s_st.link_state == BT_LINK_CONNECTED && s_mgr_task != NULL) {
        xTaskNotify(s_mgr_task, MGR_EVT_CHECK_STREAM, eSetBits);
    }
}

/* Intersect requested LDAC params with peer's live discovered LDAC SEP (if present). */
static void build_ldac_info_for_peer(uint32_t req_hz, uint8_t out_vinfo[20])
{
    uint8_t peer_sf = BT_LDAC_SF_ALL_96K;
    uint8_t peer_cm = BT_LDAC_CM_ALL;
    bt_a2dp_peer_sep_info_t seps[BT_A2DP_MAX_PEER_SEPS];
    const size_t n = bt_a2dp_ldac_get_peer_seps(seps, BT_A2DP_MAX_PEER_SEPS);
    for (size_t i = 0; i < n; i++) {
        if (seps[i].valid && seps[i].vendor_id == BT_VENDOR_LDAC) {
            if (seps[i].raw_info[9] & BT_LDAC_SF_ALL_96K) {
                peer_sf = (uint8_t)(seps[i].raw_info[9] & BT_LDAC_SF_ALL_96K);
            }
            if (seps[i].raw_info[10] & BT_LDAC_CM_ALL) {
                peer_cm = (uint8_t)(seps[i].raw_info[10] & BT_LDAC_CM_ALL);
            }
            break;
        }
    }
    uint8_t sf = req_hz ? (uint8_t)(bt_a2dp_ldac_hz_to_sf_bit(req_hz) & peer_sf) : 0u;
    if (sf == 0u) {
        if (peer_sf & BT_LDAC_SF_96000)      sf = BT_LDAC_SF_96000;
        else if (peer_sf & BT_LDAC_SF_88200) sf = BT_LDAC_SF_88200;
        else if (peer_sf & BT_LDAC_SF_48000) sf = BT_LDAC_SF_48000;
        else if (peer_sf & BT_LDAC_SF_44100) sf = BT_LDAC_SF_44100;
        else                                 sf = BT_LDAC_SF_48000;
    }
    uint8_t cm = (peer_cm & BT_LDAC_CM_STEREO) ? BT_LDAC_CM_STEREO
               : ((peer_cm & BT_LDAC_CM_DUAL) ? BT_LDAC_CM_DUAL : BT_LDAC_CM_MONO);
    bt_a2dp_vendor_build_ldac_info(out_vinfo, sf, cm);
}

/* Intersect requested LHDC-V5 params with peer's live discovered LHDC-V5 SEP (if present).
 * Critical for 16-bit / 48 kHz-only LHDC-V5 sinks (e.g. Xiaomi Speaker-0995: SF=0x30, B10=0x24)! */
static void build_lhdcv5_info_for_peer(uint32_t req_hz, uint8_t out_vinfo[20])
{
    uint8_t peer_sf = BT_LHDCV5_SF_ALL_96K;
    uint8_t peer_bits = BT_LHDCV5_BITS_24 | BT_LHDCV5_BITS_16;
    uint8_t peer_maxbr = BT_LHDCV5_MAXBR_1000K;
    bt_a2dp_peer_sep_info_t seps[BT_A2DP_MAX_PEER_SEPS];
    const size_t n = bt_a2dp_ldac_get_peer_seps(seps, BT_A2DP_MAX_PEER_SEPS);
    for (size_t i = 0; i < n; i++) {
        if (seps[i].valid && seps[i].vendor_id == BT_VENDOR_LHDCV5) {
            if (seps[i].raw_info[9] & BT_LHDCV5_SF_ALL_96K) {
                peer_sf = (uint8_t)(seps[i].raw_info[9] & BT_LHDCV5_SF_ALL_96K);
            }
            if (seps[i].raw_info[10] & (BT_LHDCV5_BITS_24 | BT_LHDCV5_BITS_16)) {
                peer_bits = (uint8_t)(seps[i].raw_info[10] & (BT_LHDCV5_BITS_24 | BT_LHDCV5_BITS_16));
            }
            peer_maxbr = (uint8_t)(seps[i].raw_info[10] & 0x30u);
            break;
        }
    }

    uint32_t want_hz = req_hz;
    if (want_hz == 0u) {
        want_hz = (s_usb_rate_hz == 44100u || s_usb_rate_hz == 48000u || s_usb_rate_hz == 96000u)
                      ? s_usb_rate_hz : 96000u;
    }
    uint8_t want_sf = BT_LHDCV5_SF_96000;
    if (want_hz == 44100u)      want_sf = BT_LHDCV5_SF_44100;
    else if (want_hz == 48000u) want_sf = BT_LHDCV5_SF_48000;

    uint8_t sf = (uint8_t)(want_sf & peer_sf);
    if (sf == 0u) {
        if (peer_sf & BT_LHDCV5_SF_96000)      sf = BT_LHDCV5_SF_96000;
        else if (peer_sf & BT_LHDCV5_SF_48000) sf = BT_LHDCV5_SF_48000;
        else if (peer_sf & BT_LHDCV5_SF_44100) sf = BT_LHDCV5_SF_44100;
        else                                   sf = BT_LHDCV5_SF_48000;
    }
    const uint8_t bits = (peer_bits & BT_LHDCV5_BITS_24) ? BT_LHDCV5_BITS_24 : BT_LHDCV5_BITS_16;
    bt_a2dp_vendor_build_lhdcv5_info(out_vinfo, sf, bits, peer_maxbr);
}

static void execute_pending_reconfig(void)
{
    bt_reconfig_req_t req;
    portENTER_CRITICAL(&s_mgr_mux);
    req = s_reconf;
    s_reconf.pending = false;
    const esp_a2d_conn_hdl_t conn_hdl = s_st.conn_hdl;
    const bt_link_state_t link = s_st.link_state;
    portEXIT_CRITICAL(&s_mgr_mux);

    if (!req.pending || link != BT_LINK_CONNECTED) {
        return;
    }

    size_t live_sep_cnt = 0u;
    const uint8_t live_mask = compute_live_seps_cap_mask(&live_sep_cnt);
    const uint8_t want_bit  = codec_kind_to_cap_bit(req.codec);
    const bool    live_has_target = (want_bit != 0u) && ((live_mask & want_bit) != 0u);
    /* When peer auto-reconnected as AVDTP Initiator (Acceptor mode on TX), Bluedroid only
     * knows the single opened SEP; calling in-band set_pref_mcc for an undiscovered codec
     * triggers Bluedroid errors/crashes -> take direct clean Initiator reconnect path! */
    const bool direct_reconnect = (!live_has_target && req.codec != s_st.active_codec);

    esp_err_t err = ESP_ERR_NOT_SUPPORTED;
    uint8_t vinfo[20];
    uint8_t fb_btc_id = 0u;
    uint8_t fb_info[20];
    bool have_fb = false;
    memset(fb_info, 0, sizeof(fb_info));

    if (req.codec == BT_CODEC_LDAC) {
        portENTER_CRITICAL(&s_mgr_mux);
        s_st.ldac_eqmid = req.eqmid;
        portEXIT_CRITICAL(&s_mgr_mux);
        build_ldac_info_for_peer(req.rate_hz, vinfo);
        fb_btc_id = BTC_AV_CODEC_LDAC;
        memcpy(fb_info, vinfo, 20u);
        have_fb = true;
        err = direct_reconnect ? ESP_OK : bt_a2dp_ldac_set_pref_cfg(conn_hdl, vinfo[9], vinfo[10]);
    } else if (req.codec == BT_CODEC_LHDCV5) {
        build_lhdcv5_info_for_peer(req.rate_hz, vinfo);
        fb_btc_id = BTC_AV_CODEC_LHDCV5;
        memcpy(fb_info, vinfo, 20u);
        have_fb = true;
        err = direct_reconnect ? ESP_OK : bt_a2dp_vendor_set_pref_cfg(conn_hdl, vinfo);
    } else if (req.codec == BT_CODEC_APTX_HD) {
        const uint8_t sf = (req.rate_hz == 44100u) ? BT_APTX_SF_44100 : BT_APTX_SF_48000;
        bt_a2dp_vendor_build_aptx_hd_info(vinfo, sf);
        fb_btc_id = BTC_AV_CODEC_APTX_HD;
        memcpy(fb_info, vinfo, 20u);
        have_fb = true;
        err = direct_reconnect ? ESP_OK : bt_a2dp_vendor_set_pref_cfg(conn_hdl, vinfo);
    } else if (req.codec == BT_CODEC_APTX) {
        const uint8_t sf = (req.rate_hz == 44100u) ? BT_APTX_SF_44100 : BT_APTX_SF_48000;
        bt_a2dp_vendor_build_aptx_info(vinfo, sf);
        fb_btc_id = BTC_AV_CODEC_APTX;
        memcpy(fb_info, vinfo, 20u);
        have_fb = true;
        err = direct_reconnect ? ESP_OK : bt_a2dp_vendor_set_pref_cfg(conn_hdl, vinfo);
    } else if (req.codec == BT_CODEC_APTX_LL) {
        const uint8_t sf = (req.rate_hz == 44100u) ? BT_APTX_SF_44100 : BT_APTX_SF_48000;
        bt_a2dp_vendor_build_aptx_ll_info(vinfo, sf);
        fb_btc_id = BTC_AV_CODEC_APTX_LL;
        memcpy(fb_info, vinfo, 20u);
        have_fb = true;
        err = direct_reconnect ? ESP_OK : bt_a2dp_vendor_set_pref_cfg(conn_hdl, vinfo);
    } else if (req.codec == BT_CODEC_AAC) {
        esp_a2d_mcc_t mcc = { 0 };
        uint32_t br = (s_st.aac_pref_bitrate >= 24000u && s_st.aac_pref_bitrate <= 320000u)
                          ? s_st.aac_pref_bitrate : 256000u;
        /* Intersect requested AAC params with peer's advertised AAC SEP capabilities! */
        bool peer_has_44k = true, peer_has_48k = true, peer_has_vbr = true;
        uint32_t peer_max_br = 320000u;
        {
            bt_a2dp_peer_sep_info_t seps[BT_A2DP_MAX_PEER_SEPS];
            const size_t n = bt_a2dp_ldac_get_peer_seps(seps, BT_A2DP_MAX_PEER_SEPS);
            for (size_t i = 0; i < n; i++) {
                if (seps[i].codec_type == ESP_A2D_MCT_M24) {
                    const uint8_t sf1 = seps[i].raw_info[4];
                    const uint8_t sf2_ch = seps[i].raw_info[5];
                    const uint8_t vbr_br1 = seps[i].raw_info[6];
                    peer_has_44k = (sf1 & ESP_A2D_M24_CIE_SF1_44K) != 0u;
                    peer_has_48k = (((sf2_ch >> 4) & 0x0Fu) & ESP_A2D_M24_CIE_SF2_48K) != 0u;
                    peer_has_vbr = (vbr_br1 & 0x80u) != 0u;
                    const uint32_t pbr = ((uint32_t)(vbr_br1 & 0x7Fu) << 16) |
                                         ((uint32_t)seps[i].raw_info[7] << 8) |
                                         (uint32_t)seps[i].raw_info[8];
                    if (pbr >= 24000u && pbr < peer_max_br) {
                        peer_max_br = pbr;
                    }
                    break;
                }
            }
        }
        /* Keep AVDTP SetConfig bitrate within peer's advertised ceiling so peer won't reject;
         * if aac_pref_force is set, run_aac_loop() overrides the encoder bitrate locally. */
        if (br > peer_max_br) br = peer_max_br;
        bool use_44k = (req.rate_hz == 44100u);
        if (req.rate_hz == 0u) {
            if (s_usb_rate_hz == 44100u && peer_has_44k) use_44k = true;
            else if (peer_has_48k) use_44k = false;
            else use_44k = true;
        } else if (use_44k && !peer_has_44k && peer_has_48k) {
            use_44k = false;
        } else if (!use_44k && !peer_has_48k && peer_has_44k) {
            use_44k = true;
        }
        mcc.type = ESP_A2D_MCT_M24;
        mcc.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
        mcc.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC;
        if (use_44k) {
            mcc.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
        } else {
            mcc.cie.m24_info.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
        }
        mcc.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_2;
        mcc.cie.m24_info.vbr = (s_st.aac_pref_vbr && peer_has_vbr) ? ESP_A2D_M24_CIE_VBR_SUPPORT : 0u;
        mcc.cie.m24_info.br1 = (uint8_t)((br >> 16) & 0x7Fu);
        mcc.cie.m24_info.br2 = (uint8_t)((br >> 8) & 0xFFu);
        mcc.cie.m24_info.br3 = (uint8_t)(br & 0xFFu);

        fb_btc_id = ESP_A2D_MCT_M24;
        fb_info[0] = 8u; /* AVDT LOSC for M24 */
        fb_info[1] = 0x00u;
        fb_info[2] = ESP_A2D_MCT_M24;
        memcpy(fb_info + 3, &mcc.cie.m24_info, 6u);
        have_fb = true;
        err = direct_reconnect ? ESP_OK : esp_a2d_source_set_pref_mcc(conn_hdl, &mcc);
    } else if (req.codec == BT_CODEC_SBC) {
        esp_a2d_mcc_t mcc = { 0 };
        const uint8_t bp = (s_st.sbc_pref_bitpool >= 2u && s_st.sbc_pref_bitpool <= 76u)
                               ? s_st.sbc_pref_bitpool : 53u;
        mcc.type = ESP_A2D_MCT_SBC;
        mcc.cie.sbc_info.samp_freq = (req.rate_hz == 44100u) ? ESP_A2D_SBC_CIE_SF_44K : ESP_A2D_SBC_CIE_SF_48K;
        mcc.cie.sbc_info.ch_mode = s_st.sbc_pref_dual_ch
                                       ? ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL
                                       : ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
        mcc.cie.sbc_info.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_16;
        mcc.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
        mcc.cie.sbc_info.alloc_mthd = ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
        mcc.cie.sbc_info.min_bitpool = 2;
        mcc.cie.sbc_info.max_bitpool = bp;

        fb_btc_id = ESP_A2D_MCT_SBC;
        fb_info[0] = 6u; /* AVDT LOSC for SBC */
        fb_info[1] = 0x00u;
        fb_info[2] = ESP_A2D_MCT_SBC;
        memcpy(fb_info + 3, &mcc.cie.sbc_info, 4u);
        have_fb = true;
        err = direct_reconnect ? ESP_OK : esp_a2d_source_set_pref_mcc(conn_hdl, &mcc);
    }

    if (have_fb && direct_reconnect) {
        /* Peer reconnected as Acceptor (only 1 SEP cached in Bluedroid): skip doomed
         * in-band AVDT_Reconfig and cleanly reconnect as TX Initiator in target codec! */
        esp_bd_addr_t bda;
        portENTER_CRITICAL(&s_mgr_mux);
        s_reconf_in_flight = false;
        s_reconf_fb_armed  = true;
        s_reconf_fb_codec  = req.codec;
        s_reconf_fb_btc_id = fb_btc_id;
        memcpy(s_reconf_fb_info, fb_info, 20u);
        memcpy(s_reconf_fb_bda, s_st.peer_bda, ESP_BD_ADDR_LEN);
        memcpy(bda, s_st.peer_bda, ESP_BD_ADDR_LEN);
        portEXIT_CRITICAL(&s_mgr_mux);
        bt_a2dp_ext_set_next_connect_pref(fb_btc_id, fb_info);
        mgr_log("[A2DP] Acceptor 1-SEP link -> clean TX reconnect in %s...", bt_codec_kind_str(req.codec));
        esp_a2d_source_disconnect(bda);
    } else if (have_fb && err == ESP_OK) {
        portENTER_CRITICAL(&s_mgr_mux);
        s_reconf_in_flight = true;
        s_reconf_fb_codec = req.codec;
        s_reconf_fb_btc_id = fb_btc_id;
        memcpy(s_reconf_fb_info, fb_info, 20u);
        memcpy(s_reconf_fb_bda, s_st.peer_bda, ESP_BD_ADDR_LEN);
        portEXIT_CRITICAL(&s_mgr_mux);
    } else if (err != ESP_OK) {
        mgr_log("[A2DP] Reconfig %s failed: %s", bt_codec_kind_str(req.codec), esp_err_to_name(err));
    }
}

static void mgr_task(void *arg)
{
    (void)arg;
    uint32_t bits = 0;

    while (1) {
        bits = 0u;
        (void)xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(500));

        if (bits & MGR_EVT_STOP_STREAM) {
            audio_encoder_pipeline_stop();
            if (s_st.link_state == BT_LINK_CONNECTED &&
                (s_st.media_state == BT_MEDIA_STARTED || s_st.media_state == BT_MEDIA_STARTING)) {
                s_st.media_state = BT_MEDIA_STOPPING;
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
            }
        }

        if (bits & MGR_EVT_DO_RECONFIG) {
            if (s_st.link_state == BT_LINK_CONNECTED) {
                if (s_st.media_state == BT_MEDIA_STARTED || s_st.media_state == BT_MEDIA_STARTING) {
                    audio_encoder_pipeline_stop();
                    s_st.media_state = BT_MEDIA_STOPPING;
                    esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
                } else {
                    execute_pending_reconfig();
                }
            }
        }

        if (bits & MGR_EVT_CHECK_STREAM) {
            if (s_st.link_state == BT_LINK_CONNECTED &&
                s_cfg_ready &&
                s_st.media_state == BT_MEDIA_IDLE &&
                !s_hb_bounce_active &&
                !bt_le_audio_tx_is_active() &&
                (s_want_stream || s_usb_play_active || s_tone_active)) {
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
            }
        }

        if (bits & MGR_EVT_RECONF_RECONNECT) {
            /* Give peer headset time to finish tearing down AVDTP/L2CAP before clean reconnect */
            vTaskDelay(pdMS_TO_TICKS(700));
            esp_bd_addr_t bda;
            bt_codec_kind_t c;
            bool do_conn = false;
            portENTER_CRITICAL(&s_mgr_mux);
            if (s_reconf_fb_armed && s_st.link_state == BT_LINK_IDLE) {
                s_reconf_fb_armed = false;
                memcpy(bda, s_reconf_fb_bda, ESP_BD_ADDR_LEN);
                c = s_reconf_fb_codec;
                do_conn = true;
                s_st.link_state = BT_LINK_CONNECTING;
                memcpy(s_st.peer_bda, bda, ESP_BD_ADDR_LEN);
            }
            portEXIT_CRITICAL(&s_mgr_mux);
            if (do_conn) {
                char bstr[18];
                bda_to_str(bda, bstr, sizeof(bstr));
                update_led_from_state();
                mgr_log("[A2DP] Reconfig fallback -> reconnecting %s with %s", bstr, bt_codec_kind_str(c));
                (void)esp_bt_gap_set_page_timeout(BT_PAGE_TOUT_NORMAL);
                esp_a2d_source_connect(bda);
            }
        }

        if (bits & MGR_EVT_HB_BOUNCE) {
            esp_bd_addr_t bda;
            hb_bounce_phase_t phase = HB_PHASE_IDLE;
            uint8_t retry = 0u;
            bool active = false;
            portENTER_CRITICAL(&s_mgr_mux);
            if (s_hb_bounce_active) {
                memcpy(bda, s_hb_bounce_bda, ESP_BD_ADDR_LEN);
                phase = s_hb_bounce_phase;
                retry = s_hb_bounce_retry;
                active = true;
            }
            portEXIT_CRITICAL(&s_mgr_mux);

            if (active && !bt_le_audio_tx_is_busy()) {
                char bstr[18];
                bda_to_str(bda, bstr, sizeof(bstr));

                if (phase == HB_PHASE_DROP) {
                    /* Hold NON_CONNECTABLE so peer cannot collide by re-paging TX as Slave */
                    (void)esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

                    /* Let peer complete initial AVDTP/L2CAP settle (avoids alarm_set err 0x103) */
                    for (int w = 0; w < 12 && s_hb_bounce_active; w++) {
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }
                    if (!s_hb_bounce_active || bt_le_audio_tx_is_busy()) {
                        bt_a2dp_mgr_restore_scan_mode();
                        continue;
                    }

                    if (s_st.link_state == BT_LINK_CONNECTED) {
                        (void)esp_a2d_source_disconnect(bda);
                    }
                    for (int i = 0; i < 20 && s_hb_bounce_active; i++) {
                        if (s_st.link_state == BT_LINK_IDLE) break;
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }
                    if (s_hb_bounce_active &&
                        !s_hb_bounce_acl_down &&
                        bt_a2dp_ext_get_br_acl_role(bda) >= 0) {
                        (void)bt_a2dp_ext_drop_br_acl(bda);
                    }
                    for (int i = 0; i < 30 && s_hb_bounce_active; i++) {
                        if (s_hb_bounce_acl_down || bt_a2dp_ext_get_br_acl_role(bda) < 0) break;
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }
                    if (!s_hb_bounce_active || bt_le_audio_tx_is_busy()) {
                        bt_a2dp_mgr_restore_scan_mode();
                        continue;
                    }
                    portENTER_CRITICAL(&s_mgr_mux);
                    s_hb_bounce_phase = HB_PHASE_PAGE;
                    s_hb_bounce_retry = 0u;
                    phase = HB_PHASE_PAGE;
                    retry = 0u;
                    portEXIT_CRITICAL(&s_mgr_mux);
                }

                if (phase == HB_PHASE_PAGE && s_hb_bounce_active) {
                    static const uint32_t k_wait_ms[HB_BOUNCE_MAX_TRIES] = { 500u, 800u, 1200u, 1600u };
                    const uint32_t wait_ms = (retry < HB_BOUNCE_MAX_TRIES) ? k_wait_ms[retry] : 1600u;
                    for (uint32_t w = 0u; w < wait_ms && s_hb_bounce_active; w += 50u) {
                        if (bt_le_audio_tx_is_busy()) {
                            s_hb_bounce_active = false;
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }

                    bool do_conn = false;
                    uint8_t hb_btc = 0u;
                    uint8_t hb_info[20] = { 0 };
                    portENTER_CRITICAL(&s_mgr_mux);
                    if (s_hb_bounce_active &&
                        s_st.link_state == BT_LINK_IDLE &&
                        !bt_le_audio_tx_is_busy()) {
                        s_st.link_state = BT_LINK_CONNECTING;
                        memcpy(s_st.peer_bda, bda, ESP_BD_ADDR_LEN);
                        hb_btc = s_hb_bounce_btc_id;
                        memcpy(hb_info, s_hb_bounce_info, sizeof(hb_info));
                        do_conn = true;
                    }
                    portEXIT_CRITICAL(&s_mgr_mux);

                    if (do_conn) {
                        update_led_from_state();
                        if (hb_btc != 0u) {
                            bt_a2dp_ext_set_next_connect_pref(hb_btc, hb_info);
                        }
                        (void)esp_bt_gap_set_page_timeout(BT_PAGE_TOUT_AUTORECONN);
                        mgr_log("[A2DP] LDAC/LHDC Master takeover -> TX paging %s (try %u/%u)...",
                                bstr, (unsigned)(retry + 1u), (unsigned)HB_BOUNCE_MAX_TRIES);
                        if (esp_a2d_source_connect(bda) != ESP_OK) {
                            portENTER_CRITICAL(&s_mgr_mux);
                            s_hb_bounce_active = false;
                            s_hb_bounce_phase = HB_PHASE_IDLE;
                            s_st.link_state = BT_LINK_IDLE;
                            portEXIT_CRITICAL(&s_mgr_mux);
                            (void)esp_bt_gap_set_page_timeout(BT_PAGE_TOUT_NORMAL);
                            bt_a2dp_mgr_restore_scan_mode();
                        }
                    }
                }
            }
        }

        /* Proactive HFP AG SLC battery probe: if peer didn't open HFP SLC passively within
         * 1.5 s after A2DP connect (typical when TX is Initiator / Master), open SLC once
         * so peer sends AT+XAPL / AT+IPHONEACCEV / AT+BIEV battery telemetry (zero SCO). */
#if CONFIG_BT_HFP_AG_ENABLE
        if (s_st.initialized &&
            s_hfp_probe_due_us > 0 &&
            !s_hfp_slc_conn &&
            !s_hb_bounce_active &&
            !bt_le_audio_tx_is_busy() &&
            esp_timer_get_time() >= s_hfp_probe_due_us) {
            esp_bd_addr_t hfp_bda;
            bool do_hfp = false;
            portENTER_CRITICAL(&s_mgr_mux);
            if (s_hfp_probe_due_us > 0 &&
                s_st.link_state == BT_LINK_CONNECTED &&
                !s_hfp_slc_conn) {
                s_hfp_probe_due_us = 0;
                memcpy(hfp_bda, s_hfp_probe_bda, ESP_BD_ADDR_LEN);
                do_hfp = true;
            } else {
                s_hfp_probe_due_us = 0;
            }
            portEXIT_CRITICAL(&s_mgr_mux);
            if (do_hfp) {
                const esp_err_t herr = esp_hf_ag_slc_connect(hfp_bda);
                ESP_LOGI(TAG, "Proactive HFP AG SLC connect (battery probe): %s", esp_err_to_name(herr));
            }
        }
#endif

        /* Optional Active Master Auto-Reconnect tick (OFF by default when CONNECTABLE is ON) */
        if (s_st.initialized &&
            s_ar_mode != BT_AUTORECONN_OFF &&
            !s_ar_paused &&
            !s_discoverable &&
            !s_pending_connect &&
            !s_reconf_fb_armed &&
            !s_preempt_connect &&
            !s_hb_bounce_active &&
            !bt_le_audio_tx_is_busy()) {
            const int64_t now_us = esp_timer_get_time();
            esp_bd_addr_t target;
            bool do_ar = false;

            portENTER_CRITICAL(&s_mgr_mux);
            if (s_st.link_state == BT_LINK_IDLE &&
                !s_st.scanning &&
                s_mem_cnt > 0u &&
                now_us >= s_ar_next_try_us) {
                size_t max_n = (s_ar_mode == BT_AUTORECONN_LAST) ? 1u : s_mem_cnt;
                if (max_n > BT_AUTORECONN_MAX_CYCLE) {
                    max_n = BT_AUTORECONN_MAX_CYCLE;
                }
                const size_t idx = s_ar_idx % max_n;
                s_ar_idx = (idx + 1u) % max_n;
                memcpy(target, s_mem_devs[idx].bda, ESP_BD_ADDR_LEN);
                s_st.link_state = BT_LINK_CONNECTING;
                memcpy(s_st.peer_bda, target, ESP_BD_ADDR_LEN);
                s_st.peer_name[0] = '\0';
                if (s_mem_devs[idx].name[0] != '\0') {
                    strlcpy(s_st.peer_name, s_mem_devs[idx].name, sizeof(s_st.peer_name));
                }
                s_ar_in_flight = true;
                do_ar = true;
            }
            portEXIT_CRITICAL(&s_mgr_mux);

            if (do_ar) {
                (void)esp_bt_gap_set_page_timeout(BT_PAGE_TOUT_AUTORECONN);
                if (esp_a2d_source_connect(target) != ESP_OK) {
                    portENTER_CRITICAL(&s_mgr_mux);
                    s_ar_in_flight = false;
                    s_st.link_state = BT_LINK_IDLE;
                    s_ar_next_try_us = esp_timer_get_time() + 2000000LL;
                    portEXIT_CRITICAL(&s_mgr_mux);
                }
            }
        }
    }
}

static void bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT: {
        uint32_t cod = 0;
        int8_t rssi = -127;
        bool have_cod = false;
        bool have_rssi = false;
        char name_buf[BT_DEV_NAME_MAX_LEN] = { 0 };

        for (int i = 0; i < param->disc_res.num_prop; i++) {
            esp_bt_gap_dev_prop_t *p = &param->disc_res.prop[i];
            if (p->type == ESP_BT_GAP_DEV_PROP_COD && p->val) {
                cod = *(uint32_t *)p->val;
                have_cod = true;
            } else if (p->type == ESP_BT_GAP_DEV_PROP_RSSI && p->val) {
                rssi = *(int8_t *)p->val;
                have_rssi = true;
            } else if (p->type == ESP_BT_GAP_DEV_PROP_EIR && p->val) {
                extract_eir_name((const uint8_t *)p->val, name_buf, sizeof(name_buf));
            } else if (p->type == ESP_BT_GAP_DEV_PROP_BDNAME && p->val && p->len > 0) {
                size_t n = ((size_t)p->len < sizeof(name_buf) - 1u) ? (size_t)p->len : (sizeof(name_buf) - 1u);
                memcpy(name_buf, p->val, n);
                name_buf[n] = '\0';
            }
        }
        upsert_scan_device(param->disc_res.bda, name_buf, rssi, cod, have_cod, have_rssi);
        break;
    }

    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT: {
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
            s_st.scanning = true;
            update_led_from_state();
            mgr_log("[GAP] Discovery started");
        } else if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            s_st.scanning = false;
            update_led_from_state();
            mgr_log("[GAP] Discovery stopped (%u devices cached)", (unsigned)s_scan_cnt);
            if (s_pending_connect) {
                s_pending_connect = false;
                char bstr[18];
                bda_to_str(s_pending_bda, bstr, sizeof(bstr));
                s_st.link_state = BT_LINK_CONNECTING;
                memcpy(s_st.peer_bda, s_pending_bda, ESP_BD_ADDR_LEN);
                update_led_from_state();
                mgr_log("[A2DP] Connecting to %s ...", bstr);
                esp_a2d_source_connect(s_pending_bda);
            }
        }
        break;
    }

    case ESP_BT_GAP_READ_REMOTE_NAME_EVT: {
        if (param->read_rmt_name.stat == ESP_BT_STATUS_SUCCESS) {
            upsert_scan_device(param->read_rmt_name.bda,
                               (const char *)param->read_rmt_name.rmt_name,
                               -127, 0, false, false);
        }
        break;
    }

    case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin = { '0', '0', '0', '0' };
        mgr_log("[GAP] Legacy PIN request -> reply 0000");
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        break;
    }

    case ESP_BT_GAP_CFM_REQ_EVT: {
        mgr_log("[GAP] SSP numeric confirm (%lu) -> auto-accept",
                (unsigned long)param->cfm_req.num_val);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    }

    case ESP_BT_GAP_AUTH_CMPL_EVT: {
        char bstr[18];
        bda_to_str(param->auth_cmpl.bda, bstr, sizeof(bstr));
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            mgr_log("[GAP] Paired with %s (%s)", bstr, (const char *)param->auth_cmpl.device_name);
            if (memcmp(s_st.peer_bda, param->auth_cmpl.bda, ESP_BD_ADDR_LEN) == 0 &&
                param->auth_cmpl.device_name[0] != '\0') {
                strlcpy(s_st.peer_name, (const char *)param->auth_cmpl.device_name,
                        sizeof(s_st.peer_name));
                mem_upsert_device(s_st.peer_bda, s_st.peer_name, s_st.peer_cod,
                                  s_st.active_codec, s_st.sample_rate_hz, s_st.ldac_eqmid);
            }
        } else {
            (void)esp_bt_gap_remove_bond_device(param->auth_cmpl.bda);
            mgr_log("[GAP] Auth failed with %s (stat=%d) -> cleared stale bond (retry connect)",
                    bstr, (int)param->auth_cmpl.stat);
        }
        break;
    }

    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT: {
        if (s_hb_bounce_active &&
            memcmp(param->acl_disconn_cmpl_stat.bda, s_hb_bounce_bda, ESP_BD_ADDR_LEN) == 0) {
            s_hb_bounce_acl_down = true;
        }
        break;
    }

    default:
        break;
    }
}

static void bt_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_PROF_STATE_EVT:
        if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
            ESP_LOGI(TAG, "A2DP Source initialized, registering LDAC/AAC/SBC SEPs...");
            register_local_seps();
        }
        break;

    case ESP_A2D_SEP_REG_STATE_EVT:
        ESP_LOGI(TAG, "SEP %u reg state=%d",
                 (unsigned)param->a2d_sep_reg_stat.seid,
                 (int)param->a2d_sep_reg_stat.reg_state);
        break;

    case ESP_A2D_CONNECTION_STATE_EVT: {
        char bstr[18];
        bda_to_str(param->conn_stat.remote_bda, bstr, sizeof(bstr));
        if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            s_st.link_state = BT_LINK_CONNECTED;
            s_st.media_state = BT_MEDIA_IDLE;
            s_st.conn_hdl = param->conn_stat.conn_hdl;
            s_st.audio_mtu = param->conn_stat.audio_mtu;
            memcpy(s_st.peer_bda, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
            /* Lookup cached friendly name & CoD from scan cache or remembered list */
            s_st.peer_cod = 0u;
            for (size_t i = 0; i < s_scan_cnt; i++) {
                if (memcmp(s_scan_devs[i].bda, s_st.peer_bda, ESP_BD_ADDR_LEN) == 0) {
                    if (s_scan_devs[i].name[0] != '\0') {
                        snprintf(s_st.peer_name, sizeof(s_st.peer_name), "%s", s_scan_devs[i].name);
                    }
                    if (s_scan_devs[i].cod != 0u) {
                        s_st.peer_cod = s_scan_devs[i].cod;
                    }
                    break;
                }
            }
            for (size_t i = 0; i < s_mem_cnt; i++) {
                if (memcmp(s_mem_devs[i].bda, s_st.peer_bda, ESP_BD_ADDR_LEN) == 0) {
                    if (s_st.peer_name[0] == '\0' && s_mem_devs[i].name[0] != '\0') {
                        snprintf(s_st.peer_name, sizeof(s_st.peer_name), "%s", s_mem_devs[i].name);
                    }
                    if (s_st.peer_cod == 0u && s_mem_devs[i].cod != 0u) {
                        s_st.peer_cod = s_mem_devs[i].cod;
                    }
                    break;
                }
            }
            mem_upsert_device(s_st.peer_bda, s_st.peer_name, s_st.peer_cod,
                              s_st.active_codec, s_st.sample_rate_hz, s_st.ldac_eqmid);
            s_ar_in_flight = false;
            s_ar_paused = false;
            s_ar_idx = 0u;
            if (s_hb_bounce_active) {
                s_hb_bounce_active = false;
                s_hb_bounce_phase = HB_PHASE_IDLE;
                bt_a2dp_mgr_restore_scan_mode();
            }
            (void)esp_bt_gap_set_page_timeout(BT_PAGE_TOUT_NORMAL);
            const int acl_role = bt_a2dp_ext_get_br_acl_role(s_st.peer_bda);
            const char *role_str = (acl_role == 0) ? "MASTER" : ((acl_role == 1) ? "SLAVE" : "?");
            mgr_log("[A2DP] Connected: %s (%s, %s) hdl=%u mtu=%u role=%s",
                    bstr, s_st.peer_name[0] ? s_st.peer_name : "unknown",
                    bt_cod_category_str(s_st.peer_cod),
                    (unsigned)s_st.conn_hdl, (unsigned)s_st.audio_mtu, role_str);
            /* Apply Windows UAC2 digital volume until AVRCP Absolute Volume handshake completes,
             * preventing a 1-3 s full-scale 0 dB loudness blast right after A2DP Media START. */
            if (!bt_a2dp_mgr_is_abs_vol_active()) {
                restore_usb_digital_volume();
            }
            update_led_from_state();

            /* Conditional High-Bitrate Master Takeover:
             * AAC/SBC/aptX headsets (e.g. GX60/H1i) work immediately in Slave mode (~1.2 s connect!).
             * High-bitrate LDAC/LHDC headsets (e.g. 1MORE) choke as Master -> bounce ONLY those! */
            const bool is_hb_codec =
                (s_st.active_codec == BT_CODEC_LDAC || s_st.active_codec == BT_CODEC_LHDCV5);
            const int64_t now_us = esp_timer_get_time();
            const bool recent_hb =
                (s_hb_bounce_last_us > 0) &&
                ((now_us - s_hb_bounce_last_us) < 15000000LL) &&
                (memcmp(s_hb_bounce_last_bda, s_st.peer_bda, ESP_BD_ADDR_LEN) == 0);

            if (acl_role == 1 && is_hb_codec && !recent_hb && !bt_le_audio_tx_is_busy()) {
                bt_a2dp_vendor_cfg_t cur_vcfg = { 0 };
                const bool have_vcfg = bt_a2dp_vendor_get_negotiated_cfg(&cur_vcfg);
                portENTER_CRITICAL(&s_mgr_mux);
                s_hb_bounce_active = true;
                s_hb_bounce_phase = HB_PHASE_DROP;
                s_hb_bounce_acl_down = false;
                s_hb_bounce_retry = 0u;
                memcpy(s_hb_bounce_bda, s_st.peer_bda, ESP_BD_ADDR_LEN);
                s_hb_bounce_last_us = now_us;
                memcpy(s_hb_bounce_last_bda, s_st.peer_bda, ESP_BD_ADDR_LEN);
                s_hb_bounce_btc_id = 0u;
                memset(s_hb_bounce_info, 0, sizeof(s_hb_bounce_info));
                if (have_vcfg) {
                    s_hb_bounce_btc_id = bt_a2dp_vendor_to_btc_id(cur_vcfg.raw_info);
                    memcpy(s_hb_bounce_info, cur_vcfg.raw_info, sizeof(s_hb_bounce_info));
                }
#if CONFIG_BT_HFP_AG_ENABLE
                s_hfp_probe_due_us = 0;
#endif
                portEXIT_CRITICAL(&s_mgr_mux);
                mgr_log("[A2DP] High-bitrate %s in SLAVE role -> taking over as native Master...",
                        bt_codec_kind_str(s_st.active_codec));
                if (s_mgr_task) {
                    xTaskNotify(s_mgr_task, MGR_EVT_HB_BOUNCE, eSetBits);
                }
            } else {
#if CONFIG_BT_HFP_AG_ENABLE
                if (!s_hfp_slc_conn) {
                    portENTER_CRITICAL(&s_mgr_mux);
                    memcpy(s_hfp_probe_bda, s_st.peer_bda, ESP_BD_ADDR_LEN);
                    s_hfp_probe_due_us = now_us + 1500000LL;
                    portEXIT_CRITICAL(&s_mgr_mux);
                }
#endif
                if (s_mgr_task) {
                    xTaskNotify(s_mgr_task, MGR_EVT_CHECK_STREAM, eSetBits);
                }
            }
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            const bool was_ar = s_ar_in_flight;
            s_ar_in_flight = false;
            audio_encoder_pipeline_stop();
            restore_usb_digital_volume();
            s_cfg_ready = false;
            s_st.link_state = BT_LINK_IDLE;
            s_st.media_state = BT_MEDIA_IDLE;
            s_st.conn_hdl = 0;
            s_st.audio_mtu = 0;
            s_st.active_codec = BT_CODEC_AUTO;
            s_st.sample_rate_hz = 0;
            s_st.bitrate_bps = 0;
            s_st.peer_name[0] = '\0';
            s_st.peer_cod = 0u;
            s_st.peer_battery_pct = 0xFFu;
#if CONFIG_BT_HFP_AG_ENABLE
            s_hfp_probe_due_us = 0;
#endif
            s_reconf.pending = false;
            bt_a2dp_ldac_ext_clear_negotiated_cfg();
            (void)esp_bt_gap_set_page_timeout(BT_PAGE_TOUT_NORMAL);
            if (!was_ar) {
                mgr_log("[A2DP] Disconnected (%s, rsn=%d)", bstr, (int)param->conn_stat.disc_rsn);
                /* After a real session disconnects (headset powered off), wait 4 s before polling */
                s_ar_next_try_us = esp_timer_get_time() + 4000000LL;
                s_ar_idx = 0u;
            } else {
                const int64_t gap_us = (s_ar_mode == BT_AUTORECONN_CYCLE && s_mem_cnt > 1u)
                                           ? 800000LL : 2500000LL;
                s_ar_next_try_us = esp_timer_get_time() + gap_us;
            }
            update_led_from_state();
            if (s_hb_bounce_active && s_hb_bounce_phase == HB_PHASE_PAGE && s_mgr_task != NULL) {
                bool retry_now = false;
                portENTER_CRITICAL(&s_mgr_mux);
                if (s_hb_bounce_active && s_hb_bounce_phase == HB_PHASE_PAGE) {
                    s_hb_bounce_retry++;
                    if (s_hb_bounce_retry < HB_BOUNCE_MAX_TRIES) {
                        retry_now = true;
                    } else {
                        s_hb_bounce_active = false;
                        s_hb_bounce_phase = HB_PHASE_IDLE;
                    }
                }
                portEXIT_CRITICAL(&s_mgr_mux);
                if (retry_now) {
                    xTaskNotify(s_mgr_task, MGR_EVT_HB_BOUNCE, eSetBits);
                } else {
                    bt_a2dp_mgr_restore_scan_mode();
                    mgr_log("[A2DP] High-bitrate Master takeover timed out after %u tries (connectable restored)",
                            (unsigned)HB_BOUNCE_MAX_TRIES);
                }
            } else if (s_preempt_connect) {
                esp_bd_addr_t bda;
                portENTER_CRITICAL(&s_mgr_mux);
                s_preempt_connect = false;
                memcpy(bda, s_preempt_bda, ESP_BD_ADDR_LEN);
                portEXIT_CRITICAL(&s_mgr_mux);
                (void)bt_a2dp_mgr_connect(bda);
            } else if (s_reconf_fb_armed && s_mgr_task != NULL) {
                xTaskNotify(s_mgr_task, MGR_EVT_RECONF_RECONNECT, eSetBits);
            }
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTING) {
            s_st.link_state = BT_LINK_CONNECTING;
            update_led_from_state();
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) {
            s_st.link_state = BT_LINK_DISCONNECTING;
        }
        break;
    }

    case ESP_A2D_AUDIO_CFG_EVT:
        apply_negotiated_cfg(&param->audio_cfg.mcc);
        break;

    case ESP_A2D_AUDIO_STATE_EVT:
        if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_SUSPEND) {
            if (s_st.media_state == BT_MEDIA_STARTED) {
                audio_encoder_pipeline_stop();
                s_st.media_state = BT_MEDIA_IDLE;
                mgr_log("[A2DP] Stream suspended by peer");
            }
        }
        break;

    case ESP_A2D_MEDIA_CTRL_ACK_EVT: {
        const esp_a2d_media_ctrl_t cmd = param->media_ctrl_stat.cmd;
        const esp_a2d_media_ctrl_ack_t status = param->media_ctrl_stat.status;
        if (cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY) {
            if (status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS &&
                s_st.link_state == BT_LINK_CONNECTED &&
                s_st.media_state == BT_MEDIA_IDLE) {
                s_st.media_state = BT_MEDIA_STARTING;
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
            }
        } else if (cmd == ESP_A2D_MEDIA_CTRL_START) {
            if (status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                s_st.media_state = BT_MEDIA_STARTED;
                if (!bt_a2dp_mgr_is_abs_vol_active()) {
                    restore_usb_digital_volume();
                }
                bt_a2dp_status_t snap;
                bt_a2dp_mgr_get_status(&snap);
                if (audio_encoder_pipeline_start(&snap) != ESP_OK) {
                    mgr_log("[A2DP] Encoder pipeline start failed!");
                } else {
                    mgr_log("[A2DP] Media STARTED (%s @ %lu Hz)",
                            bt_codec_kind_str(snap.active_codec),
                            (unsigned long)snap.sample_rate_hz);
                }
            } else {
                s_st.media_state = BT_MEDIA_IDLE;
                mgr_log("[A2DP] Media START failed (ack=%d)", (int)status);
            }
        } else if (cmd == ESP_A2D_MEDIA_CTRL_SUSPEND) {
            s_st.media_state = BT_MEDIA_IDLE;
            mgr_log("[A2DP] Media SUSPENDED (ack=%d)", (int)status);
            if (s_reconf.pending) {
                execute_pending_reconfig();
            }
        }
        break;
    }

    case ESP_A2D_SRC_SET_PREF_MCC_EVT: {
        const esp_bt_status_t st = param->a2d_set_pref_mcc_stat.set_status;
        mgr_log("[A2DP] Codec reconfig status=%d", (int)st);
        const bool was_in_flight = s_reconf_in_flight;
        s_reconf_in_flight = false;
        if (st == ESP_BT_STATUS_SUCCESS &&
            s_reconf.resume_after &&
            s_st.link_state == BT_LINK_CONNECTED) {
            s_reconf.resume_after = false;
            s_want_stream = true;
            if (s_mgr_task) {
                xTaskNotify(s_mgr_task, MGR_EVT_CHECK_STREAM, eSetBits);
            }
        } else if (st != ESP_BT_STATUS_SUCCESS && was_in_flight) {
            /* Headphone (e.g. 1MORE) rejected in-band cross-SEP AVDT_Reconfig / CloseReq:
             * arm one-shot next-connect codec preference and reconnect cleanly! */
            s_reconf.resume_after = false;
            s_want_stream = true;
            bt_a2dp_ext_set_next_connect_pref(s_reconf_fb_btc_id, s_reconf_fb_info);
            s_reconf_fb_armed = true;
            mgr_log("[A2DP] In-band reconfig failed -> arming %s reconnect fallback",
                    bt_codec_kind_str(s_reconf_fb_codec));
            if (s_st.link_state == BT_LINK_CONNECTED) {
                (void)esp_a2d_source_disconnect(s_reconf_fb_bda);
            } else if (s_st.link_state == BT_LINK_IDLE && s_mgr_task != NULL) {
                xTaskNotify(s_mgr_task, MGR_EVT_RECONF_RECONNECT, eSetBits);
            }
        } else {
            s_reconf.resume_after = false;
        }
        break;
    }

    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        s_st.delay_tenth_ms = param->a2d_report_delay_value_stat.delay_value;
        break;

    case ESP_A2D_REPORT_SNK_ALL_CODEC_CAPS_EVT:
        mgr_log("[A2DP] Peer reported %u sink SEPs (run 'caps' to inspect)",
                (unsigned)param->a2d_report_snk_all_codec_caps_stat.sep_num);
        break;

    default:
        break;
    }
}

/* Exact Windows 10/11 WASAPI IAudioEndpointVolume taper for -63.5 .. 0.0 dB.
 * Inverting this curve maps Windows slider 0..100% linearly 1:1 onto AVRCP 0..127,
 * eliminating the double-logarithmic compression (which forced headphones to 5% on Windows). */
typedef struct {
    uint16_t pct_x100; /* 0..10000 => 0.00%..100.00% */
    int16_t  q8_db;    /* Q8.8 dB */
} win_vol_taper_pt_t;

static const win_vol_taper_pt_t s_win_taper[] = {
    {     0u, -16256 }, /* -63.50 dB */
    {   200u, -13041 }, /* -50.94 dB */
    {   500u, -10662 }, /* -41.65 dB */
    {  1000u,  -8456 }, /* -33.03 dB */
    {  1500u,  -7058 }, /* -27.57 dB */
    {  2000u,  -6031 }, /* -23.56 dB */
    {  2500u,  -5220 }, /* -20.39 dB */
    {  3000u,  -4549 }, /* -17.77 dB */
    {  4000u,  -3476 }, /* -13.58 dB */
    {  5000u,  -2637 }, /* -10.30 dB */
    {  6000u,  -1948 }, /*  -7.61 dB */
    {  7000u,  -1362 }, /*  -5.32 dB */
    {  8000u,   -852 }, /*  -3.33 dB */
    {  9000u,   -404 }, /*  -1.58 dB */
    { 10000u,      0 }, /*   0.00 dB */
};

int16_t bt_a2dp_avrc_vol_to_q8(uint8_t vol_0_127)
{
    if (vol_0_127 == 0u) {
        return UAC2_PLAY_VOL_MIN_Q8;
    }
    if (vol_0_127 >= 127u) {
        return UAC2_PLAY_VOL_MAX_Q8;
    }
    const uint32_t pct_x100 = ((uint32_t)vol_0_127 * 10000u + 63u) / 127u;
    const size_t n = sizeof(s_win_taper) / sizeof(s_win_taper[0]);
    for (size_t i = 1; i < n; i++) {
        if (pct_x100 <= s_win_taper[i].pct_x100) {
            const int32_t x0 = (int32_t)s_win_taper[i - 1].pct_x100;
            const int32_t x1 = (int32_t)s_win_taper[i].pct_x100;
            const int32_t y0 = (int32_t)s_win_taper[i - 1].q8_db;
            const int32_t y1 = (int32_t)s_win_taper[i].q8_db;
            int32_t q8 = y0 + ((y1 - y0) * ((int32_t)pct_x100 - x0)) / (x1 - x0);
            /* Snap to UAC2_PLAY_VOL_RES_Q8 (0.125 dB) */
            const int32_t res = (int32_t)UAC2_PLAY_VOL_RES_Q8;
            q8 = (q8 >= 0) ? ((q8 + res / 2) / res) * res : ((q8 - res / 2) / res) * res;
            if (q8 < UAC2_PLAY_VOL_MIN_Q8) q8 = UAC2_PLAY_VOL_MIN_Q8;
            if (q8 > UAC2_PLAY_VOL_MAX_Q8) q8 = UAC2_PLAY_VOL_MAX_Q8;
            return (int16_t)q8;
        }
    }
    return UAC2_PLAY_VOL_MAX_Q8;
}

uint8_t bt_a2dp_q8_to_avrc_vol(int16_t vol_q8, bool mute)
{
    if (mute || vol_q8 <= UAC2_PLAY_VOL_MIN_Q8) {
        return 0u;
    }
    if (vol_q8 >= UAC2_PLAY_VOL_MAX_Q8) {
        return 127u;
    }
    const size_t n = sizeof(s_win_taper) / sizeof(s_win_taper[0]);
    uint32_t pct_x100 = 10000u;
    for (size_t i = 1; i < n; i++) {
        if (vol_q8 <= s_win_taper[i].q8_db) {
            const int32_t y0 = (int32_t)s_win_taper[i - 1].q8_db;
            const int32_t y1 = (int32_t)s_win_taper[i].q8_db;
            const int32_t x0 = (int32_t)s_win_taper[i - 1].pct_x100;
            const int32_t x1 = (int32_t)s_win_taper[i].pct_x100;
            const int32_t dx = (y1 != y0) ? (((int32_t)vol_q8 - y0) * (x1 - x0)) / (y1 - y0) : 0;
            int32_t p = x0 + dx;
            if (p < 0) p = 0;
            if (p > 10000) p = 10000;
            pct_x100 = (uint32_t)p;
            break;
        }
    }
    uint32_t avrc = (pct_x100 * 127u + 5000u) / 10000u;
    if (avrc == 0u && vol_q8 > UAC2_PLAY_VOL_MIN_Q8) avrc = 1u;
    if (avrc > 127u) avrc = 127u;
    return (uint8_t)avrc;
}

bool bt_a2dp_mgr_is_abs_vol_active(void)
{
    return s_st.avrc_connected && s_st.avrc_abs_vol_supported;
}

static void sync_avrc_abs_vol_to_usb(uint8_t vol_0_127)
{
    const int16_t q8 = bt_a2dp_avrc_vol_to_q8(vol_0_127);
    const bool mute = (vol_0_127 == 0u);
    /* Keep dongle digital path at 0 dB full-scale whenever peer owns absolute volume */
    const audio_volume_state_t unity = { .mute = false, .volume_q8_8_db = 0 };
    audio_encoder_pipeline_set_usb_volume(&unity);
    uac2_device_notify_play_volume(q8, mute);
}

static void bt_rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        s_st.avrc_connected = param->conn_stat.connected;
        if (param->conn_stat.connected) {
            s_st.avrc_abs_vol_supported = false;
            esp_avrc_ct_send_get_rn_capabilities_cmd(APP_RC_CT_TL_GET_CAPS);
            mgr_log("[AVRCP-CT] Connected");
        } else {
            s_avrc_rn_cap.bits = 0;
            s_st.avrc_abs_vol_supported = false;
            restore_usb_digital_volume();
            mgr_log("[AVRCP-CT] Disconnected");
        }
        break;

    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
        s_avrc_rn_cap.bits = param->get_rn_caps_rsp.evt_set.bits;
        if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST,
                                               &s_avrc_rn_cap,
                                               ESP_AVRC_RN_VOLUME_CHANGE)) {
            s_st.avrc_abs_vol_supported = true;
            /* Sync Windows current volume -> peer FIRST, and keep digital attenuation active
             * until peer ACKs SET_ABSOLUTE_VOLUME_RSP (eliminates startup loudness jump!). */
            int16_t cur_q8 = 0;
            bool cur_mute = false;
            uac2_device_get_play_vol(&cur_q8, &cur_mute);
            const uint8_t init_vol = bt_a2dp_q8_to_avrc_vol(cur_q8, cur_mute);
            s_st.avrc_vol = init_vol;
            esp_avrc_ct_send_register_notification_cmd(APP_RC_CT_TL_RN_VOL_CHG,
                                                       ESP_AVRC_RN_VOLUME_CHANGE, 0);
            esp_avrc_ct_send_set_absolute_volume_cmd(APP_RC_CT_TL_SET_ABS_VOL, init_vol);
            mgr_log("[AVRCP-CT] Peer supports Absolute Volume -> syncing Windows vol %u/127 (%.1f dB)",
                    (unsigned)init_vol, (double)cur_q8 / 256.0);
        } else {
            s_st.avrc_abs_vol_supported = false;
            restore_usb_digital_volume();
            mgr_log("[AVRCP-CT] Peer does NOT advertise RN_VOLUME_CHANGE (caps=0x%04x)",
                    (unsigned)s_avrc_rn_cap.bits);
        }
        break;

    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
        if (param->change_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            const uint8_t new_vol = param->change_ntf.event_parameter.volume & 0x7Fu;
            s_st.avrc_abs_vol_supported = true;
            s_st.avrc_vol = new_vol;
            sync_avrc_abs_vol_to_usb(new_vol);
            mgr_log("[AVRCP-CT] Peer volume -> %u/127 (%.1f dB) synced to Windows FU2",
                    (unsigned)new_vol, (double)bt_a2dp_avrc_vol_to_q8(new_vol) / 256.0);
            esp_avrc_ct_send_register_notification_cmd(APP_RC_CT_TL_RN_VOL_CHG,
                                                       ESP_AVRC_RN_VOLUME_CHANGE, 0);
        }
        break;

    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT: {
        const uint8_t ack_vol = param->set_volume_rsp.volume & 0x7Fu;
        s_st.avrc_vol = ack_vol;
        s_st.avrc_abs_vol_supported = true;
        /* Now that peer hardware volume matches Windows slider, switch digital path to 0 dB unity */
        const audio_volume_state_t unity = { .mute = false, .volume_q8_8_db = 0 };
        audio_encoder_pipeline_set_usb_volume(&unity);
        break;
    }

    default:
        break;
    }
}

static void bt_rc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
        s_st.avrc_tg_connected = param->conn_stat.connected;
        mgr_log("[AVRCP-TG] %s", param->conn_stat.connected ? "Connected" : "Disconnected");
        break;

    case ESP_AVRC_TG_PASSTHROUGH_CMD_EVT: {
        if (param->psth_cmd.key_state != ESP_AVRC_PT_CMD_STATE_PRESSED) {
            break;
        }
        uint16_t hid_usage = 0u;
        const char *kname = "UNKNOWN";
        switch (param->psth_cmd.key_code) {
        case ESP_AVRC_PT_CMD_PLAY:         hid_usage = HID_CONSUMER_PLAY_PAUSE; kname = "PLAY";      break;
        case ESP_AVRC_PT_CMD_PAUSE:        hid_usage = HID_CONSUMER_PLAY_PAUSE; kname = "PAUSE";     break;
        case ESP_AVRC_PT_CMD_STOP:         hid_usage = HID_CONSUMER_STOP;       kname = "STOP";      break;
        case ESP_AVRC_PT_CMD_FORWARD:      hid_usage = HID_CONSUMER_SCAN_NEXT;  kname = "NEXT";      break;
        case ESP_AVRC_PT_CMD_BACKWARD:     hid_usage = HID_CONSUMER_SCAN_PREV;  kname = "PREV";      break;
        case ESP_AVRC_PT_CMD_VOL_UP:       hid_usage = HID_CONSUMER_VOL_UP;     kname = "VOL_UP";    break;
        case ESP_AVRC_PT_CMD_VOL_DOWN:     hid_usage = HID_CONSUMER_VOL_DOWN;   kname = "VOL_DOWN";  break;
        case ESP_AVRC_PT_CMD_MUTE:         hid_usage = HID_CONSUMER_MUTE;       kname = "MUTE";      break;
        default: break;
        }
        s_st.avrc_pt_rx_count++;
        if (hid_usage != 0u) {
            const bool ok = uac2_device_send_hid_consumer(hid_usage);
            mgr_log("[AVRCP-TG] Key %s (0x%02X) -> HID 0x%04X (%s)",
                    kname, (unsigned)param->psth_cmd.key_code, (unsigned)hid_usage, ok ? "queued" : "drop");
        } else {
            mgr_log("[AVRCP-TG] Unmapped key 0x%02X", (unsigned)param->psth_cmd.key_code);
        }
        break;
    }

    default:
        break;
    }
}

#if CONFIG_BT_HFP_AG_ENABLE
static void parse_hfp_battery_at(const char *unat)
{
    if (unat == NULL) return;
    int pct = -1;
    const char *p = NULL;
    if ((p = strstr(unat, "IPHONEACCEV")) != NULL) {
        /* AT+IPHONEACCEV=<num_pairs>,<key>,<val>,... where key=1 is battery level 0..9 */
        const char *eq = strchr(p, '=');
        if (eq != NULL) {
            int n = 0;
            const char *cur = eq + 1;
            if (sscanf(cur, "%d", &n) == 1 && n >= 1 && n <= 8) {
                for (int i = 0; i < n; i++) {
                    cur = strchr(cur, ',');
                    if (!cur) break;
                    cur++;
                    int key = -1, val = -1;
                    if (sscanf(cur, "%d,%d", &key, &val) == 2) {
                        if (key == 1 && val >= 0 && val <= 9) {
                            pct = (val + 1) * 10;
                            break;
                        }
                    }
                    cur = strchr(cur, ',');
                    if (!cur) break;
                    cur++;
                }
            }
        }
    } else if ((p = strstr(unat, "XEVENT=BATTERY")) != NULL) {
        /* AT+XEVENT=BATTERY,<level>,<scale>,... */
        int lvl = -1, scale = 0;
        const char *c1 = strchr(p, ',');
        if (c1 && sscanf(c1 + 1, "%d,%d", &lvl, &scale) == 2 && lvl >= 0 && scale > 0) {
            pct = (lvl * 100) / scale;
            if (pct > 100) pct = 100;
        }
    } else if ((p = strstr(unat, "BIEV=")) != NULL) {
        /* Bluetooth HFP 1.7 AT+BIEV=2,<0..100> (Indicator 2 = Battery Level) */
        int ind = 0, val = -1;
        if (sscanf(p + 5, "%d,%d", &ind, &val) == 2 && ind == 2 && val >= 0 && val <= 100) {
            pct = val;
        }
    } else if ((p = strstr(unat, "CSRBAT=")) != NULL) {
        int val = -1;
        if (sscanf(p + 7, "%d", &val) == 1 && val >= 0 && val <= 9) {
            pct = (val + 1) * 10;
        }
    }
    if (pct >= 0 && pct <= 100) {
        s_st.peer_battery_pct = (uint8_t)pct;
        mgr_log("[HFP-AG] Peer battery -> %d%%", pct);
    }
}

static void bt_hf_ag_cb(esp_hf_cb_event_t event, esp_hf_cb_param_t *param)
{
    switch (event) {
    case ESP_HF_CONNECTION_STATE_EVT:
        if (param->conn_stat.state == ESP_HF_CONNECTION_STATE_CONNECTED ||
            param->conn_stat.state == ESP_HF_CONNECTION_STATE_SLC_CONNECTED) {
            s_hfp_probe_due_us = 0;
            if (param->conn_stat.state == ESP_HF_CONNECTION_STATE_SLC_CONNECTED) {
                s_hfp_slc_conn = true;
                ESP_LOGI(TAG, "HFP AG SLC connected (battery monitor active)");
            }
        } else if (param->conn_stat.state == ESP_HF_CONNECTION_STATE_DISCONNECTED) {
            s_hfp_slc_conn = false;
            s_st.peer_battery_pct = 0xFFu;
        }
        break;
    case ESP_HF_CIND_RESPONSE_EVT:
        (void)esp_hf_ag_cind_response(param->cind_rep.remote_addr,
                                      ESP_HF_CALL_STATUS_NO_CALLS,
                                      ESP_HF_CALL_SETUP_STATUS_IDLE,
                                      ESP_HF_NETWORK_STATE_AVAILABLE, 5,
                                      ESP_HF_ROAMING_STATUS_INACTIVE, 5,
                                      ESP_HF_CALL_HELD_STATUS_NONE);
        break;
    case ESP_HF_UNAT_RESPONSE_EVT:
        if (param->unat_rep.unat != NULL) {
            if (strstr(param->unat_rep.unat, "XAPL=") != NULL) {
                /* Advertise Apple battery-report capability so headsets send AT+IPHONEACCEV */
                (void)esp_hf_ag_unknown_at_send(param->unat_rep.remote_addr, "+XAPL=iPhone,7");
            } else {
                parse_hfp_battery_at(param->unat_rep.unat);
            }
        }
        (void)esp_hf_ag_cmee_send(param->unat_rep.remote_addr, ESP_HF_AT_RESPONSE_CODE_OK, 0);
        break;
    default:
        break;
    }
}
#endif

void bt_a2dp_mgr_set_log_cb(bt_mgr_event_log_cb_t cb)
{
    s_log_cb = cb;
}

esp_err_t bt_a2dp_mgr_init(void)
{
    memset(&s_st, 0, sizeof(s_st));
    s_st.ldac_eqmid = BT_LDAC_EQMID_HQ;
    s_st.lhdc_quality = 7u; /* LHDC_QUALITY_HIGH = 900k */
    s_st.lhdc_bit_depth = 24u;
    s_st.aac_pref_bitrate = 256000u;
    s_st.aac_pref_vbr = false;
    s_st.aac_pref_force = false;
    s_st.sbc_pref_bitpool = 53u;
    s_st.sbc_pref_dual_ch = false;
    s_st.avrc_vol = 100u;
    s_st.peer_battery_pct = 0xFFu;

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    mem_load_nvs();
    ar_load_nvs();

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bt_controller_init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bt_controller_enable(BTDM) failed: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_bluedroid_config_t bd_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    bd_cfg.ssp_en = true;
    bd_cfg.sc_en = true; /* Enable BR/EDR Secure Connections + CTKD for Dual-Mode LE Audio headsets */
    ret = esp_bluedroid_init_with_cfg(&bd_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bluedroid_init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bluedroid_enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

#if CONFIG_BT_BLE_ENABLED
    /* BLE SMP Just-Works (LE Secure Connections + Bonding, IO_CAP=NONE) for LE Audio */
    {
        esp_ble_auth_req_t ble_auth = ESP_LE_AUTH_REQ_SC_BOND;
        esp_ble_io_cap_t ble_iocap = ESP_IO_CAP_NONE;
        uint8_t key_size = 16u;
        uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK | ESP_BLE_LINK_KEY_MASK;
        uint8_t rsp_key  = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK | ESP_BLE_LINK_KEY_MASK;
        esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &ble_auth, sizeof(ble_auth));
        esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &ble_iocap, sizeof(ble_iocap));
        esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));
        esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(init_key));
        esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(rsp_key));
    }
#endif

    esp_bt_gap_set_device_name(BT_LOCAL_DEVICE_NAME);
    esp_bt_gap_register_callback(bt_gap_cb);

    /* Just-Works SSP for headphones (no display/keyboard), plus legacy 0000 fallback */
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(iocap));

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
    esp_bt_pin_code_t pin_code = { 0 };
    esp_bt_gap_set_pin(pin_type, 0, pin_code);

    /* Hybrid mode: keep CONNECTABLE ON for instant ~1.2 s auto-reconnect on GX60/H1i/etc.,
     * with ZERO Role Switch (S31 safe) and conditional Master takeover on LDAC/LHDC Slave. */
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    s_ar_next_try_us = esp_timer_get_time() + 2500000LL;

    if (xTaskCreatePinnedToCore(mgr_task, "bt_mgr", 4096, NULL, 7, &s_mgr_task, 0) != pdPASS) {
        return ESP_FAIL;
    }

    ESP_ERROR_CHECK(esp_avrc_ct_init());
    ESP_ERROR_CHECK(esp_avrc_ct_register_callback(bt_rc_ct_cb));

    ESP_ERROR_CHECK(esp_avrc_tg_init());
    ESP_ERROR_CHECK(esp_avrc_tg_register_callback(bt_rc_tg_cb));
    {
        esp_avrc_psth_bit_mask_t allowed = { 0 };
        if (esp_avrc_tg_get_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_ALLOWED_CMD, &allowed) == ESP_OK) {
            esp_avrc_tg_set_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD, &allowed);
        }
    }

    ESP_ERROR_CHECK(esp_a2d_register_callback(bt_a2d_cb));
    ESP_ERROR_CHECK(esp_a2d_source_init());

#if CONFIG_BT_HFP_AG_ENABLE
    if (esp_hf_ag_register_callback(bt_hf_ag_cb) == ESP_OK && esp_hf_ag_init() == ESP_OK) {
        ESP_LOGI(TAG, "Passive HFP AG enabled for Classic headset battery reporting");
    } else {
        ESP_LOGW(TAG, "HFP AG init skipped (battery fallback disabled)");
    }
#endif

    s_st.initialized = true;
    update_led_from_state();

    char bstr[18];
    bda_to_str(esp_bt_dev_get_address(), bstr, sizeof(bstr));
    ESP_LOGI(TAG, "Classic BT A2DP Source ready, own BDA: %s", bstr);
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_scan_start(uint8_t duration_sec)
{
    if (!s_st.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    s_ar_paused = true;
    if (s_hb_bounce_active) {
        s_hb_bounce_active = false;
        s_hb_bounce_phase = HB_PHASE_IDLE;
        bt_a2dp_mgr_restore_scan_mode();
    }
    if (duration_sec == 0u) {
        duration_sec = 8u;
    }
    uint8_t inq_len = (uint8_t)((duration_sec * 100u + 64u) / 128u);
    if (inq_len < 1u) inq_len = 1u;
    if (inq_len > 48u) inq_len = 48u;

    if (s_st.scanning) {
        esp_bt_gap_cancel_discovery();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    portENTER_CRITICAL(&s_mgr_mux);
    memset(s_scan_devs, 0, sizeof(s_scan_devs));
    s_scan_cnt = 0;
    portEXIT_CRITICAL(&s_mgr_mux);

    return esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, inq_len, 0);
}

esp_err_t bt_a2dp_mgr_scan_stop(void)
{
    if (!s_st.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_st.scanning) {
        return ESP_OK;
    }
    return esp_bt_gap_cancel_discovery();
}

esp_err_t bt_a2dp_mgr_set_discoverable(bool enable)
{
    if (!s_st.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    s_discoverable = enable;
    bt_a2dp_mgr_restore_scan_mode();
    return ESP_OK;
}

size_t bt_a2dp_mgr_get_scan_results(bt_scan_dev_t *out_list, size_t max_items)
{
    if (out_list == NULL || max_items == 0u) {
        return 0u;
    }
    portENTER_CRITICAL(&s_mgr_mux);
    const size_t n = (s_scan_cnt < max_items) ? s_scan_cnt : max_items;
    memcpy(out_list, s_scan_devs, n * sizeof(bt_scan_dev_t));
    portEXIT_CRITICAL(&s_mgr_mux);
    return n;
}

size_t bt_a2dp_mgr_get_remembered(bt_mem_dev_t *out_list, size_t max_items)
{
    if (out_list == NULL || max_items == 0u) {
        return 0u;
    }
    portENTER_CRITICAL(&s_mgr_mux);
    const size_t n = (s_mem_cnt < max_items) ? s_mem_cnt : max_items;
    memcpy(out_list, s_mem_devs, n * sizeof(bt_mem_dev_t));
    portEXIT_CRITICAL(&s_mgr_mux);
    return n;
}

esp_err_t bt_a2dp_mgr_forget_remembered(const esp_bd_addr_t bda)
{
    portENTER_CRITICAL(&s_mgr_mux);
    if (bda == NULL) {
        memset(s_mem_devs, 0, sizeof(s_mem_devs));
        s_mem_cnt = 0;
    } else {
        for (size_t i = 0; i < s_mem_cnt; i++) {
            if (memcmp(s_mem_devs[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
                for (size_t j = i; j + 1u < s_mem_cnt; j++) {
                    s_mem_devs[j] = s_mem_devs[j + 1u];
                }
                s_mem_cnt--;
                memset(&s_mem_devs[s_mem_cnt], 0, sizeof(bt_mem_dev_t));
                break;
            }
        }
    }
    portEXIT_CRITICAL(&s_mgr_mux);
    mem_save_nvs();
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_connect(const esp_bd_addr_t bda)
{
    if (!s_st.initialized || bda == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_ar_paused = false;
    if (s_hb_bounce_active) {
        s_hb_bounce_active = false;
        s_hb_bounce_phase = HB_PHASE_IDLE;
        bt_a2dp_mgr_restore_scan_mode();
    }
    if (s_st.link_state == BT_LINK_CONNECTED) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_st.link_state == BT_LINK_CONNECTING) {
        if (s_ar_in_flight) {
            /* Queue user target to connect right as the short 2.5 s page finishes cleanly */
            portENTER_CRITICAL(&s_mgr_mux);
            memcpy(s_preempt_bda, bda, ESP_BD_ADDR_LEN);
            s_preempt_connect = true;
            portEXIT_CRITICAL(&s_mgr_mux);
            return ESP_OK;
        }
        return ESP_ERR_INVALID_STATE;
    }

    s_st.peer_name[0] = '\0';
    portENTER_CRITICAL(&s_mgr_mux);
    for (size_t i = 0; i < s_scan_cnt; i++) {
        if (memcmp(s_scan_devs[i].bda, bda, ESP_BD_ADDR_LEN) == 0 &&
            s_scan_devs[i].name[0] != '\0') {
            snprintf(s_st.peer_name, sizeof(s_st.peer_name), "%s", s_scan_devs[i].name);
            break;
        }
    }
    portEXIT_CRITICAL(&s_mgr_mux);

    if (s_st.scanning) {
        memcpy(s_pending_bda, bda, ESP_BD_ADDR_LEN);
        s_pending_connect = true;
        return esp_bt_gap_cancel_discovery();
    }

    s_st.link_state = BT_LINK_CONNECTING;
    memcpy(s_st.peer_bda, bda, ESP_BD_ADDR_LEN);
    update_led_from_state();
    (void)esp_bt_gap_set_page_timeout(BT_PAGE_TOUT_NORMAL);
    return esp_a2d_source_connect((uint8_t *)bda);
}

esp_err_t bt_a2dp_mgr_connect_with_codec(const esp_bd_addr_t bda, bt_codec_kind_t codec,
                                         uint32_t rate_hz, bt_ldac_eqmid_t eqmid)
{
    if (!s_st.initialized || bda == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (codec == BT_CODEC_AUTO) {
        bt_a2dp_ext_clear_next_connect_pref();
        return bt_a2dp_mgr_connect(bda);
    }

    uint8_t info[20];
    memset(info, 0, sizeof(info));
    uint8_t btc_id = 0u;

    if (codec == BT_CODEC_LDAC) {
        portENTER_CRITICAL(&s_mgr_mux);
        s_st.ldac_eqmid = eqmid;
        portEXIT_CRITICAL(&s_mgr_mux);
        build_ldac_info_for_peer(rate_hz, info);
        btc_id = BTC_AV_CODEC_LDAC;
    } else if (codec == BT_CODEC_LHDCV5) {
        build_lhdcv5_info_for_peer(rate_hz, info);
        btc_id = BTC_AV_CODEC_LHDCV5;
    } else if (codec == BT_CODEC_APTX_HD) {
        bt_a2dp_vendor_build_aptx_hd_info(info, (rate_hz == 44100u) ? BT_APTX_SF_44100 : BT_APTX_SF_48000);
        btc_id = BTC_AV_CODEC_APTX_HD;
    } else if (codec == BT_CODEC_APTX) {
        bt_a2dp_vendor_build_aptx_info(info, (rate_hz == 44100u) ? BT_APTX_SF_44100 : BT_APTX_SF_48000);
        btc_id = BTC_AV_CODEC_APTX;
    } else if (codec == BT_CODEC_APTX_LL) {
        bt_a2dp_vendor_build_aptx_ll_info(info, (rate_hz == 44100u) ? BT_APTX_SF_44100 : BT_APTX_SF_48000);
        btc_id = BTC_AV_CODEC_APTX_LL;
    } else if (codec == BT_CODEC_AAC) {
        esp_a2d_cie_m24_t m24 = { 0 };
        uint32_t br = (s_st.aac_pref_bitrate >= 24000u && s_st.aac_pref_bitrate <= 320000u)
                          ? s_st.aac_pref_bitrate : 256000u;
        m24.drc = ESP_A2D_M24_CIE_DRC_NS;
        m24.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC;
        if (rate_hz == 44100u) {
            m24.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
        } else {
            m24.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
        }
        m24.ch = ESP_A2D_M24_CIE_CH_2;
        m24.vbr = s_st.aac_pref_vbr ? ESP_A2D_M24_CIE_VBR_SUPPORT : 0u;
        m24.br1 = (uint8_t)((br >> 16) & 0x7Fu);
        m24.br2 = (uint8_t)((br >> 8) & 0xFFu);
        m24.br3 = (uint8_t)(br & 0xFFu);
        btc_id = ESP_A2D_MCT_M24;
        info[0] = 8u;
        info[1] = 0x00u;
        info[2] = ESP_A2D_MCT_M24;
        memcpy(info + 3, &m24, 6u);
    } else if (codec == BT_CODEC_SBC) {
        esp_a2d_cie_sbc_t sbc = { 0 };
        const uint8_t bp = (s_st.sbc_pref_bitpool >= 2u && s_st.sbc_pref_bitpool <= 76u)
                               ? s_st.sbc_pref_bitpool : 53u;
        sbc.samp_freq = (rate_hz == 44100u) ? ESP_A2D_SBC_CIE_SF_44K : ESP_A2D_SBC_CIE_SF_48K;
        sbc.ch_mode = s_st.sbc_pref_dual_ch
                          ? ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL
                          : ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
        sbc.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_16;
        sbc.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
        sbc.alloc_mthd = ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
        sbc.min_bitpool = 2;
        sbc.max_bitpool = bp;
        btc_id = ESP_A2D_MCT_SBC;
        info[0] = 6u;
        info[1] = 0x00u;
        info[2] = ESP_A2D_MCT_SBC;
        memcpy(info + 3, &sbc, 4u);
    }

    if (btc_id != 0u || codec == BT_CODEC_SBC) {
        bt_a2dp_ext_set_next_connect_pref(btc_id, info);
    }
    return bt_a2dp_mgr_connect(bda);
}

esp_err_t bt_a2dp_mgr_connect_index(size_t idx)
{
    esp_bd_addr_t target;
    portENTER_CRITICAL(&s_mgr_mux);
    if (idx >= s_scan_cnt || !s_scan_devs[idx].valid) {
        portEXIT_CRITICAL(&s_mgr_mux);
        return ESP_ERR_NOT_FOUND;
    }
    memcpy(target, s_scan_devs[idx].bda, ESP_BD_ADDR_LEN);
    portEXIT_CRITICAL(&s_mgr_mux);
    return bt_a2dp_mgr_connect(target);
}

esp_err_t bt_a2dp_mgr_disconnect(void)
{
    s_reconf_in_flight = false;
    s_reconf_fb_armed = false;
    s_preempt_connect = false;
    s_ar_paused = true; /* Respect manual disconnect; do not immediately fight the user */
    if (s_hb_bounce_active) {
        s_hb_bounce_active = false;
        s_hb_bounce_phase = HB_PHASE_IDLE;
        bt_a2dp_mgr_restore_scan_mode();
    }
    bt_a2dp_ext_clear_next_connect_pref();
    if (s_st.link_state == BT_LINK_IDLE) {
        return ESP_OK;
    }
    s_want_stream = false;
    audio_encoder_pipeline_stop();
    s_st.link_state = BT_LINK_DISCONNECTING;
    return esp_a2d_source_disconnect(s_st.peer_bda);
}

esp_err_t bt_a2dp_mgr_stream_start(void)
{
    s_want_stream = true;
    if (s_st.link_state != BT_LINK_CONNECTED) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_mgr_task) {
        xTaskNotify(s_mgr_task, MGR_EVT_CHECK_STREAM, eSetBits);
    }
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_stream_stop(void)
{
    s_want_stream = false;
    if (s_mgr_task) {
        xTaskNotify(s_mgr_task, MGR_EVT_STOP_STREAM, eSetBits);
    }
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_set_codec(bt_codec_kind_t codec, uint32_t rate_hz, bt_ldac_eqmid_t eqmid)
{
    if (s_st.link_state != BT_LINK_CONNECTED) {
        return ESP_ERR_INVALID_STATE;
    }

    size_t n = 0u;
    const uint8_t live_mask  = compute_live_seps_cap_mask(&n);
    const uint8_t saved_mask = bt_a2dp_mgr_get_peer_cap_mask(s_st.peer_bda);
    const uint8_t known_mask = live_mask | saved_mask;
    const bool has_ldac   = (known_mask & BT_CAP_LDAC) != 0u;
    const bool has_lhdc   = (known_mask & BT_CAP_LHDCV5) != 0u;
    const bool has_aptxhd = (known_mask & BT_CAP_APTX_HD) != 0u;
    const bool has_aptx   = (known_mask & BT_CAP_APTX) != 0u;
    const bool has_aptxll = (known_mask & BT_CAP_APTX_LL) != 0u;
    const bool has_aac    = (known_mask & BT_CAP_AAC) != 0u;
    const bool has_sbc    = (known_mask & BT_CAP_SBC) != 0u;

    /* Count how many codecs are known (from live SEPs OR NVS first-pairing memory) */
    uint8_t known_bits = 0u;
    for (uint8_t b = 0; b < 7u; b++) {
        if (known_mask & (1u << b)) known_bits++;
    }

    if (codec == BT_CODEC_AUTO) {
        /* Priority: LDAC > LHDC-V5 > aptX-HD > aptX > aptX-LL > AAC > SBC */
        if (has_ldac) codec = BT_CODEC_LDAC;
        else if (has_lhdc) codec = BT_CODEC_LHDCV5;
        else if (has_aptxhd) codec = BT_CODEC_APTX_HD;
        else if (has_aptx) codec = BT_CODEC_APTX;
        else if (has_aptxll) codec = BT_CODEC_APTX_LL;
        else if (has_aac) codec = BT_CODEC_AAC;
        else codec = BT_CODEC_SBC;
    } else if (n >= 2u || known_bits >= 2u) {
        /* Pre-flight capability guard using live SEPs + NVS first-pairing remembered caps */
        bool supported = false;
        switch (codec) {
        case BT_CODEC_LDAC:    supported = has_ldac; break;
        case BT_CODEC_LHDCV5:  supported = has_lhdc; break;
        case BT_CODEC_APTX_HD: supported = has_aptxhd; break;
        case BT_CODEC_APTX:    supported = has_aptx; break;
        case BT_CODEC_APTX_LL: supported = has_aptxll; break;
        case BT_CODEC_AAC:     supported = has_aac; break;
        case BT_CODEC_SBC:     supported = has_sbc || true; break;
        default:               supported = false; break;
        }
        if (!supported) {
            mgr_log("[A2DP] Peer does not support %s (known_caps=0x%02x, keeping %s)",
                    bt_codec_kind_str(codec), (unsigned)known_mask, bt_codec_kind_str(s_st.active_codec));
            return ESP_ERR_NOT_SUPPORTED;
        }
    }

    portENTER_CRITICAL(&s_mgr_mux);
    s_reconf.pending = true;
    s_reconf.resume_after = (s_st.media_state == BT_MEDIA_STARTED || s_want_stream || s_usb_play_active || s_tone_active);
    s_reconf.codec = codec;
    s_reconf.rate_hz = rate_hz;
    s_reconf.eqmid = eqmid;
    portEXIT_CRITICAL(&s_mgr_mux);

    if (s_mgr_task) {
        xTaskNotify(s_mgr_task, MGR_EVT_DO_RECONFIG, eSetBits);
    }
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_set_ldac_eqmid(bt_ldac_eqmid_t eqmid)
{
    portENTER_CRITICAL(&s_mgr_mux);
    s_st.ldac_eqmid = eqmid;
    const bool is_44 = (s_st.sample_rate_hz == 44100u || s_st.sample_rate_hz == 88200u);
    if (s_st.active_codec == BT_CODEC_LDAC) {
        if (eqmid == BT_LDAC_EQMID_HQ) s_st.bitrate_bps = is_44 ? 909000u : 990000u;
        else if (eqmid == BT_LDAC_EQMID_SQ) s_st.bitrate_bps = is_44 ? 606000u : 660000u;
        else s_st.bitrate_bps = is_44 ? 303000u : 330000u;
    }
    portEXIT_CRITICAL(&s_mgr_mux);

    audio_encoder_pipeline_set_ldac_eqmid(eqmid);
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_set_lhdc_quality(uint8_t quality_idx)
{
    if (quality_idx != 13u) {
        if (quality_idx < 3u) quality_idx = 3u;
        if (quality_idx > 8u) quality_idx = 8u;
    }
    portENTER_CRITICAL(&s_mgr_mux);
    s_st.lhdc_quality = quality_idx;
    if (s_st.active_codec == BT_CODEC_LHDCV5) {
        s_st.bitrate_bps = lhdc_quality_to_bps(quality_idx);
    }
    portEXIT_CRITICAL(&s_mgr_mux);
    audio_encoder_pipeline_set_lhdc_quality(quality_idx);
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_set_aac_params(uint32_t bitrate_bps, bool vbr, bool force)
{
    if (bitrate_bps < 24000u) bitrate_bps = 24000u;
    if (bitrate_bps > 320000u) bitrate_bps = 320000u;
    portENTER_CRITICAL(&s_mgr_mux);
    s_st.aac_pref_bitrate = bitrate_bps;
    s_st.aac_pref_vbr = vbr;
    s_st.aac_pref_force = force;
    portEXIT_CRITICAL(&s_mgr_mux);
    audio_encoder_pipeline_set_aac_params(bitrate_bps, vbr, force);
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_set_sbc_params(uint8_t bitpool, bool dual_ch)
{
    if (bitpool < 2u) bitpool = 2u;
    if (bitpool > 76u) bitpool = 76u;
    portENTER_CRITICAL(&s_mgr_mux);
    s_st.sbc_pref_bitpool = bitpool;
    s_st.sbc_pref_dual_ch = dual_ch;
    portEXIT_CRITICAL(&s_mgr_mux);
    return ESP_OK;
}

esp_err_t bt_a2dp_mgr_set_volume(uint8_t vol_0_127)
{
    if (vol_0_127 > 127u) {
        vol_0_127 = 127u;
    }
    s_st.avrc_vol = vol_0_127;
    if (!s_st.avrc_connected) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_avrc_ct_send_set_absolute_volume_cmd(APP_RC_CT_TL_SET_ABS_VOL, vol_0_127);
}

void bt_a2dp_mgr_notify_usb_play(bool active, uint32_t usb_rate_hz)
{
    s_usb_play_active = active;
    s_usb_rate_hz = usb_rate_hz;
    if (s_st.link_state == BT_LINK_CONNECTED && s_mgr_task != NULL) {
        if (active) {
            if (!bt_le_audio_tx_is_active()) {
                xTaskNotify(s_mgr_task, MGR_EVT_CHECK_STREAM, eSetBits);
            }
        } else if (!s_want_stream && !s_tone_active) {
            xTaskNotify(s_mgr_task, MGR_EVT_STOP_STREAM, eSetBits);
        }
    }
}

void bt_a2dp_mgr_notify_source_tone(bool tone_active)
{
    s_tone_active = tone_active;
    if (s_st.link_state == BT_LINK_CONNECTED && s_mgr_task != NULL) {
        if (tone_active) {
            if (!bt_le_audio_tx_is_active()) {
                xTaskNotify(s_mgr_task, MGR_EVT_CHECK_STREAM, eSetBits);
            }
        } else if (!s_want_stream && !s_usb_play_active) {
            xTaskNotify(s_mgr_task, MGR_EVT_STOP_STREAM, eSetBits);
        }
    }
}

void bt_a2dp_mgr_get_status(bt_a2dp_status_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_mgr_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mgr_mux);
}
