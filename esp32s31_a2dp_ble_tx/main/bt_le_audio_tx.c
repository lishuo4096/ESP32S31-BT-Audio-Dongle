/*
 * BLE Audio (BAP Unicast Client) TX Manager — Standard LC3 & LC3plus High-Resolution
 *
 * Supports:
 *   1. Single-device stereo sink (e.g., ESP32S31 RX, QCC3095 Omni): 1 BLE ACL + 2 CIS (or 1 stereo CIS)
 *   2. True Wireless (TWS) dual-earbud stereo (e.g., Redmi Buds 8 Pro / Buds 5 Pro):
 *      2 simultaneous BLE ACLs (Left + Right buds) sharing 1 synchronized 2-CIS CIG,
 *      with automatic CSIP/SIRK/RSI (and OUI/name fallback) mate discovery OR explicit `ble connect i0 i1`
 *   3. Single-earbud TWS fallback: 1 BLE ACL + 1 Mono CIS if the mate earbud is offline / in case
 */

#include "bt_le_audio_tx.h"
#include "audio_encoder_pipeline.h"
#include "bt_a2dp_mgr.h"
#include "uac2_device.h"
#include "uac2_led.h"

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_bt_defs.h"
#include "esp_gap_bt_api.h"
#include "esp_gap_ble_api.h"
#include "esp_gattc_api.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#include "esp_ble_audio_bap_api.h"
#include "esp_ble_audio_codec_api.h"
#include "esp_ble_audio_common_api.h"
#include "esp_ble_audio_defs.h"
#include "esp_ble_audio_lc3_defs.h"
#if CONFIG_BT_CSIP_SET_COORDINATOR
#include "esp_ble_audio_csip_api.h"
#endif
#if CONFIG_BT_VCP_VOL_CTLR
#include "esp_ble_audio_vcp_api.h"
#endif
#include "lc3.h"

static const char *TAG = "ble_tx";

#define LOCAL_BLE_NAME          "ESP32S31 USB Dongle TX"
#define CONN_HANDLE_INVALID     0xFFFFu
#define MAX_BLE_PEERS           2u
#define MAX_SNK_STREAMS         2u

#define ASCS_RSP_NONE           0u
#define ASCS_RSP_OK             1u
#define ASCS_RSP_FAIL           2u
#define ASCS_RSP_CONNECTING     3u

#define AD_TYPE_UUID16_SOME     0x02u
#define AD_TYPE_UUID16_COMPLETE 0x03u
#define AD_TYPE_NAME_SHORT      0x08u
#define AD_TYPE_NAME_COMPLETE   0x09u
#define AD_TYPE_SVC_DATA16      0x16u
#define AD_TYPE_RSI             0x2Eu
#define ADV_PROP_CONNECTABLE    0x01u

#define UUID16_CSIS_VAL         0x1846u
#define UUID16_BASS_VAL         0x184Fu
#define UUID16_PACS_VAL         0x1850u
#define UUID16_CAS_VAL          0x1853u
#define UUID16_TMAS_VAL         0x1855u

#define BLE_ENC_TASK_STACK      (20u * 1024u)
#define BLE_ENC_TASK_PRIO       11
#define BLE_ENC_TASK_CORE       1

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static ble_tx_log_cb_t s_log_cb = NULL;

static void ble_cli_log(const char *fmt, ...)
{
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (s_log_cb != NULL) {
        s_log_cb(buf);
    }
}

void bt_le_audio_tx_set_log_cb(ble_tx_log_cb_t cb)
{
    s_log_cb = cb;
}

typedef struct {
    bool                    connecting;
    bool                    connected;
    uint16_t                conn_handle;
    uint8_t                 bda_msb[6];
    uint8_t                 addr_type;
    char                    name[40];
    bool                    sec_done;
    bool                    mtu_done;
    bool                    disc_done;
    bool                    bap_disc_started;
    bool                    bap_disc_done;
    bool                    csip_done;
    bool                    has_sirk;
    uint8_t                 sirk[16];
    uint8_t                 set_size;
    uint8_t                 set_rank;
    uint32_t                snk_loc;
    bool                    has_lc3;
    bool                    has_lc3plus;
    esp_ble_audio_bap_ep_t *eps[MAX_SNK_STREAMS];
    uint8_t                 ep_cnt;
#if CONFIG_BT_VCP_VOL_CTLR
    esp_ble_audio_vcp_vol_ctlr_t *vcp_ctlr;
    bool                    vcp_disc_started;
    bool                    vcp_ready;
    uint8_t                 vcp_vol;
    bool                    vcp_mute;
#endif
    uint8_t                 battery_pct; /* 0..100 from GATT BAS 0x180F/0x2A19, 0xFF = unknown */
    bool                    bas_disc_started;
    uint16_t                bas_val_hdl;
    struct bt_gatt_discover_params bas_disc_params;
    struct bt_gatt_read_params     bas_read_params;
} ble_peer_t;

static ble_peer_t            s_peers[MAX_BLE_PEERS];
static ble_audio_tx_status_t s_st;
static ble_audio_scan_dev_t  s_scan_devs[BLE_AUDIO_MAX_SCAN_DEVS];
static size_t                s_scan_cnt = 0;

static bool                  s_auto_start_stream = false;
static bool                  s_mate_queued = false;
static uint8_t               s_mate_addr_msb[6];
static uint8_t               s_mate_addr_type = BLE_ADDR_TYPE_PUBLIC;
static char                  s_mate_name[40];
static bool                  s_waiting_csip = false;
static bool                  s_mate_scanning = false;
static bool                  s_mate_scan_tried = false;
static bool                  s_dual_mode_scanning = false;
static uint8_t               s_dual_target_bda[6];
static char                  s_dual_target_name[40];
static uint8_t               s_cis1_retry_cnt = 0;
#if CONFIG_BT_VCP_VOL_CTLR
static int64_t               s_vcp_last_tx_us = 0;
static uint8_t               s_vcp_last_tx_vol = 0xFFu;
static bool                  s_vcp_last_tx_mute = false;
#endif

static struct {
    esp_ble_audio_bap_stream_t  stream;
    esp_ble_audio_bap_ep_t     *ep;
    uint8_t                     peer_idx;    /* 0 or 1 in s_peers[] */
    uint8_t                     pcm_ch;      /* 0 = Left (FL), 1 = Right (FR) */
    uint32_t                    chan_alloc;  /* Exact CHAN_ALLOC LTV for this ASE */
    uint8_t                     configured;
    uint8_t                     qos_set;
    uint8_t                     enabled;
    uint8_t                     connected;
    bool                        started;
    uint16_t                    seq_num;
    esp_ble_audio_codec_cfg_t   codec_cfg;
    uint8_t                     codec_data[32];
    uint8_t                     codec_meta[16];
    esp_ble_audio_bap_qos_cfg_t qos;
    uint32_t                    pref_pd_min;
    uint32_t                    pref_pd_max;
} s_sinks[MAX_SNK_STREAMS];

static esp_ble_audio_bap_unicast_group_t *s_group = NULL;
static uint8_t  s_target_cis_cnt = 0;
static uint8_t  s_cfg_ok_cnt = 0;
static uint8_t  s_cfg_ep_ready_cnt = 0;
static bool     s_all_cfg_acked = false;
static bool     s_qos_sent_peer[MAX_BLE_PEERS] = { false, false };
static bool     s_releasing = false;
static bool     s_pending_reconfig = false;
static uint8_t  s_release_expected = 0;
static uint8_t  s_release_done = 0;
static bool     s_mono_peer = false;
static bool     s_tws_stereo = false;
static bool     s_deferred_stream_reset = false;

static esp_timer_handle_t s_scan_timer = NULL;
static esp_timer_handle_t s_conn_timer = NULL;
static esp_timer_handle_t s_mate_timer = NULL;
static esp_timer_handle_t s_disc_cleanup_timer = NULL;
static esp_timer_handle_t s_cis_retry_timer = NULL;
static esp_timer_handle_t s_vcp_disc_timer = NULL;
static esp_timer_handle_t s_iso_timer = NULL;
static TaskHandle_t       s_enc_task = NULL;
static volatile bool      s_enc_run = false;

/* CIG anchor phase-lock (mirrors ESP-IDF ble_audio_example_utils tx_lead_check) */
#define TX_LEAD_WINDOW_SDUS     16
static volatile int32_t   s_tx_drift = 0;
static int32_t            s_tx_lead_cnt = 0;
static int32_t            s_tx_lead_max = INT32_MIN;

/* Dual-CIS L/R CIG-anchor phase lock (fixes OPEN-020: prevents 1-interval TX queue skew!) */
static uint32_t           s_cis_done_cnt[MAX_SNK_STREAMS] = { 0, 0 };
static uint32_t           s_cis_skipped[MAX_SNK_STREAMS] = { 0, 0 };
static uint32_t           s_cis_ref_time[MAX_SNK_STREAMS] = { 0, 0 };
static volatile uint8_t   s_cis_skip_req[MAX_SNK_STREAMS] = { 0, 0 };
static int32_t            s_cis_align_cd = 0;

/* Encoder state owned by Core 1 task */
static void         *s_lc3_mem[2] = { NULL, NULL };
static lc3_encoder_t s_lc3_enc[2] = { NULL, NULL };
static int32_t      *s_pcm_interleaved = NULL; /* 960 frames * 2 ch */
static uint8_t       s_sdu_buf[2][640];

/* Forward declarations */
static void start_stream_configuration(void);
static void start_connect_mate_or_fallback(void);
static esp_err_t open_ble_acl_for_peer(int pidx);

/* ---------------- Helpers ---------------- */

static inline void addr_rev6(uint8_t dst[6], const uint8_t src[6])
{
    for (int i = 0; i < 6; i++) {
        dst[i] = src[5 - i];
    }
}

static inline uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t count_bits_u32(uint32_t x)
{
    uint32_t n = 0;
    while (x != 0u) {
        n += (x & 1u);
        x >>= 1;
    }
    return n;
}

static bool is_mono_earbud_loc(uint32_t loc)
{
    if (loc == 0u) return false;
    const uint32_t bits = count_bits_u32(loc);
    const bool has_fl = (loc & ESP_BLE_AUDIO_LOCATION_FRONT_LEFT) != 0u;
    const bool has_fr = (loc & ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT) != 0u;
    /* Covers 1-bit buds (Buds 5 Pro 0x0001) and multi-bit single-side buds (Buds 8 Pro Right 0x0802 / Left 0x0401) */
    return (bits == 1u) || (has_fl != has_fr);
}

static bool is_right_ear_loc(uint32_t loc)
{
    return ((loc & ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT) != 0u) &&
           ((loc & ESP_BLE_AUDIO_LOCATION_FRONT_LEFT) == 0u);
}

static void reset_peer_slot(int pidx)
{
    if (pidx < 0 || pidx >= (int)MAX_BLE_PEERS) return;
    memset(&s_peers[pidx], 0, sizeof(s_peers[pidx]));
    s_peers[pidx].conn_handle = CONN_HANDLE_INVALID;
    s_peers[pidx].battery_pct = 0xFFu;
}

static int find_peer_by_hdl(uint16_t hdl)
{
    if (hdl == CONN_HANDLE_INVALID) return -1;
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if (s_peers[i].connected && s_peers[i].conn_handle == hdl) {
            return i;
        }
    }
    return -1;
}

static int find_peer_by_bda(const uint8_t bda_msb[6])
{
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if ((s_peers[i].connected || s_peers[i].connecting) &&
            memcmp(s_peers[i].bda_msb, bda_msb, 6u) == 0) {
            return i;
        }
    }
    return -1;
}

static bool any_peer_connected(void)
{
    return s_peers[0].connected || s_peers[1].connected;
}

static void sync_status_from_peers(void)
{
    s_st.connected      = s_peers[0].connected;
    s_st.conn_handle    = s_peers[0].connected ? s_peers[0].conn_handle : CONN_HANDLE_INVALID;
    memcpy(s_st.peer_addr_msb, s_peers[0].bda_msb, 6u);
    s_st.peer_addr_type = s_peers[0].addr_type;
    strlcpy(s_st.peer_name, s_peers[0].name, sizeof(s_st.peer_name));
    s_st.sink_ep_count  = s_peers[0].ep_cnt + (s_peers[1].connected ? s_peers[1].ep_cnt : 0u);
    s_st.peer_has_lc3   = s_peers[0].has_lc3 && (!s_peers[1].connected || s_peers[1].has_lc3);
    s_st.peer_has_lc3plus = s_peers[0].has_lc3plus && (!s_peers[1].connected || s_peers[1].has_lc3plus);

    s_st.tws_stereo        = s_tws_stereo;
    s_st.peer2_connected   = s_peers[1].connected;
    s_st.peer2_conn_handle = s_peers[1].connected ? s_peers[1].conn_handle : CONN_HANDLE_INVALID;
    memcpy(s_st.peer2_addr_msb, s_peers[1].bda_msb, 6u);
    strlcpy(s_st.peer2_name, s_peers[1].name, sizeof(s_st.peer2_name));
#if CONFIG_BT_VCP_VOL_CTLR
    bool any_vcp = (s_peers[0].connected && s_peers[0].vcp_ready) ||
                   (s_peers[1].connected && s_peers[1].vcp_ready);
    s_st.vcp_active = any_vcp;
    if (!any_vcp) {
        s_st.vcp_vol = 0u;
        s_st.vcp_mute = false;
    }
#else
    s_st.vcp_active = false;
#endif
    uint8_t batt = 0xFFu;
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if (s_peers[i].connected && s_peers[i].battery_pct <= 100u) {
            if (batt == 0xFFu || s_peers[i].battery_pct < batt) {
                batt = s_peers[i].battery_pct;
            }
        }
    }
    s_st.peer_battery_pct = batt;
}

const char *bt_le_audio_state_str(ble_audio_state_t st)
{
    switch (st) {
    case BLE_AUDIO_STATE_IDLE:        return "IDLE";
    case BLE_AUDIO_STATE_SCANNING:    return "SCANNING";
    case BLE_AUDIO_STATE_CONNECTING:  return "CONNECTING";
    case BLE_AUDIO_STATE_DISCOVERING: return "DISCOVERING";
    case BLE_AUDIO_STATE_CONFIGURING: return "CONFIGURING";
    case BLE_AUDIO_STATE_READY:       return "READY";
    case BLE_AUDIO_STATE_STREAMING:   return "STREAMING";
    default:                          return "?";
    }
}

const char *bt_le_audio_codec_str(ble_audio_codec_mode_t c)
{
    return (c == BLE_AUDIO_CODEC_LC3PLUS) ? "LC3plus-HR" : "LC3";
}

static int find_sink_idx(const esp_ble_audio_bap_stream_t *stream)
{
    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        if (&s_sinks[i].stream == stream) {
            return i;
        }
    }
    return -1;
}

static bool stream_is_streaming(const esp_ble_audio_bap_stream_t *stream)
{
    if (stream == NULL || stream->ep == NULL) {
        return false;
    }
    esp_ble_audio_bap_ep_info_t info;
    memset(&info, 0, sizeof(info));
    if (esp_ble_audio_bap_ep_get_info(stream->ep, &info) != ESP_OK) {
        return false;
    }
    return (info.state == ESP_BLE_AUDIO_BAP_EP_STATE_STREAMING);
}

/* ---------------- Core 1 Real-Time LC3 / LC3plus Encoder ---------------- */

static void iso_timer_cb(void *arg)
{
    (void)arg;
    TaskHandle_t t = s_enc_task;
    if (t != NULL && s_enc_run) {
        xTaskNotifyGive(t);
    }
}

static void stop_iso_encoder(void)
{
    s_enc_run = false;
    if (s_iso_timer != NULL) {
        (void)esp_timer_stop(s_iso_timer);
    }
    if (s_enc_task != NULL) {
        xTaskNotifyGive(s_enc_task);
        for (int i = 0; i < 50 && s_enc_task != NULL; i++) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    for (int ch = 0; ch < 2; ch++) {
        if (s_lc3_mem[ch] != NULL) {
            heap_caps_free(s_lc3_mem[ch]);
            s_lc3_mem[ch] = NULL;
            s_lc3_enc[ch] = NULL;
        }
    }
    if (s_pcm_interleaved != NULL) {
        heap_caps_free(s_pcm_interleaved);
        s_pcm_interleaved = NULL;
    }
}

static void ble_enc_task(void *arg)
{
    (void)arg;

    const bool hrmode = (s_st.active_codec == BLE_AUDIO_CODEC_LC3PLUS);
    const int dt_us = (int)s_st.active_frame_us;
    const int sr_hz = (int)s_st.active_rate_hz;
    const int fbytes = (int)s_st.active_frame_bytes;
    const uint8_t cis_cnt = s_st.active_cis_count;
    const bool mono_peer = s_mono_peer;
    const uint8_t ch0_pcm = s_sinks[0].pcm_ch & 1u;
    const uint8_t ch1_pcm = s_sinks[1].pcm_ch & 1u;
    const int frame_samples = lc3_hr_frame_samples(hrmode, dt_us, sr_hz);

    if (frame_samples <= 0 || frame_samples > 960 || fbytes <= 0 || fbytes > 625) {
        ESP_LOGE(TAG, "Invalid LC3 params: hr=%d dt=%d sr=%d samples=%d fbytes=%d",
                 hrmode ? 1 : 0, dt_us, sr_hz, frame_samples, fbytes);
        s_enc_run = false;
        s_enc_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    const unsigned enc_sz = lc3_hr_encoder_size(hrmode, dt_us, sr_hz);
    s_pcm_interleaved = heap_caps_malloc((size_t)frame_samples * 2u * sizeof(int32_t),
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    for (int ch = 0; ch < 2; ch++) {
        s_lc3_mem[ch] = heap_caps_calloc(1, enc_sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_lc3_mem[ch] == NULL) {
            s_lc3_mem[ch] = heap_caps_calloc(1, enc_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        if (s_lc3_mem[ch] != NULL) {
            s_lc3_enc[ch] = lc3_hr_setup_encoder(hrmode, dt_us, sr_hz, 0, s_lc3_mem[ch]);
            if (s_lc3_enc[ch] != NULL) {
                lc3_encoder_disable_ltpf(s_lc3_enc[ch]);
            }
        }
    }

    if (!s_pcm_interleaved || !s_lc3_enc[0] || !s_lc3_enc[1]) {
        ESP_LOGE(TAG, "LC3 encoder alloc/setup failed (sz=%u)", enc_sz);
        s_enc_run = false;
        s_enc_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    (void)bt_a2dp_mgr_stream_stop();
    if (audio_encoder_pipeline_is_running()) {
        audio_encoder_pipeline_stop();
    }
    (void)esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    audio_encoder_pipeline_external_pull_reset((uint32_t)sr_hz);

    s_st.enc_frames = 0;
    s_st.tx_sdus_ok = 0;
    s_st.tx_sdus_err = 0;
    s_st.tx_sdus_late = 0;
    s_st.tx_lead_us = 0;
    s_st.enc_avg_us = 0;
    s_st.enc_max_us = 0;
    s_tx_drift = 0;
    s_tx_lead_cnt = -TX_LEAD_WINDOW_SDUS;
    s_tx_lead_max = INT32_MIN;
    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        s_cis_done_cnt[i] = 0;
        s_cis_skipped[i] = 0;
        s_cis_ref_time[i] = 0;
        s_cis_skip_req[i] = 0;
    }
    s_cis_align_cd = 4; /* Let initial 4 frames settle before checking L/R CIG anchor alignment */

    uint64_t enc_acc_us = 0;
    uint32_t enc_cnt = 0;

    ESP_LOGI(TAG, "BLE %s encoder running: %d Hz, %d us (%d smp), %d B/ch, %u CIS (%s, ch0=%u ch1=%u)",
             bt_le_audio_codec_str(s_st.active_codec), sr_hz, dt_us, frame_samples, fbytes,
             (unsigned)cis_cnt, s_tws_stereo ? "TWS stereo" : (mono_peer ? "mono-bud" : "single-peer"),
             (unsigned)ch0_pcm, (unsigned)ch1_pcm);

    if (s_iso_timer == NULL) {
        const esp_timer_create_args_t targs = {
            .callback = iso_timer_cb,
            .arg = NULL,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "ble_iso_tx",
        };
        (void)esp_timer_create(&targs, &s_iso_timer);
    }
    if (s_iso_timer != NULL) {
        (void)esp_timer_stop(s_iso_timer);
        (void)esp_timer_start_periodic(s_iso_timer, (uint64_t)dt_us);
    }

    bool first_tick = true;
    xTaskNotifyGive(xTaskGetCurrentTaskHandle());

    while (s_enc_run) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (!s_enc_run) {
            break;
        }

        int32_t count = first_tick ? 2 : (1 + s_tx_drift);
        first_tick = false;
        s_tx_drift = 0;
        if (count < 0) count = 0;
        if (count > 2) count = 2;

        for (int32_t iter = 0; iter < count && s_enc_run; iter++) {
            bool usb_act = false;
            (void)audio_encoder_pipeline_external_pull_s32(s_pcm_interleaved, (uint32_t)frame_samples,
                                                           (uint32_t)sr_hz, &usb_act);
            s_st.usb_feeding = usb_act;

            const uint32_t total_smp = (uint32_t)frame_samples * 2u;
            for (uint32_t i = 0; i < total_smp; i++) {
                s_pcm_interleaved[i] >>= 8;
            }

            const int64_t t0 = esp_timer_get_time();
            int rc0 = 0, rc1 = 0;
            if (mono_peer) {
                rc0 = lc3_encode(s_lc3_enc[0], LC3_PCM_FORMAT_S24,
                                 s_pcm_interleaved + ch0_pcm, 2, fbytes, s_sdu_buf[0]);
            } else if (cis_cnt == 1u) {
                rc0 = lc3_encode(s_lc3_enc[0], LC3_PCM_FORMAT_S24,
                                 s_pcm_interleaved + 0, 2, fbytes, s_sdu_buf[0]);
                rc1 = lc3_encode(s_lc3_enc[1], LC3_PCM_FORMAT_S24,
                                 s_pcm_interleaved + 1, 2, fbytes, s_sdu_buf[0] + fbytes);
            } else {
                /* Dual mono CIS (single-device stereo OR TWS dual-ACL L+R buds):
                 * map each CIS to its exact ear PCM channel (FL=0 / FR=1). */
                rc0 = lc3_encode(s_lc3_enc[0], LC3_PCM_FORMAT_S24,
                                 s_pcm_interleaved + ch0_pcm, 2, fbytes, s_sdu_buf[0]);
                rc1 = lc3_encode(s_lc3_enc[1], LC3_PCM_FORMAT_S24,
                                 s_pcm_interleaved + ch1_pcm, 2, fbytes, s_sdu_buf[1]);
            }
            const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

            if (rc0 != 0 || rc1 != 0) {
                s_st.tx_sdus_err++;
                continue;
            }

            s_st.enc_frames++;
            enc_acc_us += dt;
            enc_cnt++;
            if (dt > s_st.enc_max_us) {
                s_st.enc_max_us = dt;
            }
            s_st.enc_avg_us = (uint32_t)(enc_acc_us / enc_cnt);

            for (uint8_t i = 0; i < cis_cnt; i++) {
                if (!s_sinks[i].started || !stream_is_streaming(&s_sinks[i].stream)) {
                    continue;
                }
                if (cis_cnt == 2u && s_cis_skip_req[i] > 0u) {
                    /* Drain 1 excess queued SDU on the lagging CIS so L & R share the exact same CIG event */
                    s_cis_skip_req[i]--;
                    s_cis_skipped[i]++;
                    continue;
                }
                const uint16_t sdu_len = (!mono_peer && cis_cnt == 1u) ? (uint16_t)(fbytes * 2) : (uint16_t)fbytes;
                esp_err_t serr = esp_ble_audio_bap_stream_send(&s_sinks[i].stream,
                                                               s_sdu_buf[i], sdu_len,
                                                               s_sinks[i].seq_num);
                if (serr == ESP_OK) {
                    s_sinks[i].seq_num++;
                    s_st.tx_sdus_ok++;
                } else {
                    s_st.tx_sdus_err++;
                }
            }
        }
    }

    if (s_iso_timer != NULL) {
        (void)esp_timer_stop(s_iso_timer);
    }
    bt_a2dp_mgr_restore_scan_mode();
    ESP_LOGI(TAG, "BLE encoder task stopped");
    s_enc_task = NULL;
    vTaskDelete(NULL);
}

static void maybe_start_iso_encoder(void)
{
    if (s_enc_run || s_target_cis_cnt == 0u) {
        return;
    }
    uint8_t started_cnt = 0;
    for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
        if (s_sinks[i].started) {
            started_cnt++;
        }
    }
    if (started_cnt < s_target_cis_cnt) {
        return;
    }

    s_st.state = BLE_AUDIO_STATE_STREAMING;
    s_enc_run = true;
    BaseType_t ok = xTaskCreatePinnedToCore(ble_enc_task, "ble_lc3_tx", BLE_ENC_TASK_STACK,
                                            NULL, BLE_ENC_TASK_PRIO, &s_enc_task, BLE_ENC_TASK_CORE);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to start ble_lc3_tx task");
        s_enc_run = false;
        s_enc_task = NULL;
    } else {
        ble_cli_log("[BLE] STREAMING %s @ %lu Hz, %lu us, %lu kbps (%u CIS%s)",
                    bt_le_audio_codec_str(s_st.active_codec),
                    (unsigned long)s_st.active_rate_hz,
                    (unsigned long)s_st.active_frame_us,
                    (unsigned long)(s_st.active_bitrate_bps / 1000u),
                    (unsigned)s_st.active_cis_count,
                    s_tws_stereo ? " TWS stereo L+R" : (s_mono_peer ? " mono-bud" : ""));
#if CONFIG_BT_VCP_VOL_CTLR
        if (s_vcp_disc_timer != NULL) {
            (void)esp_timer_stop(s_vcp_disc_timer);
            (void)esp_timer_start_once(s_vcp_disc_timer, 350000ULL); /* 350 ms after streaming starts */
        }
#endif
    }
}

/* ---------------- Codec & QoS Builders ---------------- */

static uint8_t sr_hz_to_bap_freq_code(uint32_t hz)
{
    switch (hz) {
    case 8000u:  return ESP_BLE_AUDIO_CODEC_CFG_FREQ_8KHZ;
    case 16000u: return ESP_BLE_AUDIO_CODEC_CFG_FREQ_16KHZ;
    case 24000u: return ESP_BLE_AUDIO_CODEC_CFG_FREQ_24KHZ;
    case 32000u: return ESP_BLE_AUDIO_CODEC_CFG_FREQ_32KHZ;
    case 44100u: return ESP_BLE_AUDIO_CODEC_CFG_FREQ_44KHZ;
    case 48000u: return ESP_BLE_AUDIO_CODEC_CFG_FREQ_48KHZ;
    case 96000u: return ESP_BLE_AUDIO_CODEC_CFG_FREQ_96KHZ;
    default:     return ESP_BLE_AUDIO_CODEC_CFG_FREQ_48KHZ;
    }
}

static uint8_t dur_us_to_bap_code(uint32_t us, bool hrmode)
{
    if (hrmode && us == 5000u) {
        return BLE_AUDIO_DUR_CODE_5MS;
    }
    return (us == 7500u) ? ESP_BLE_AUDIO_CODEC_CFG_DURATION_7_5 : ESP_BLE_AUDIO_CODEC_CFG_DURATION_10;
}

static void build_sink_codec_and_qos(uint8_t idx, uint8_t total_cis)
{
    ble_audio_codec_mode_t mode = s_st.pref_codec;
    if (mode == BLE_AUDIO_CODEC_LC3PLUS && !s_st.peer_has_lc3plus) {
        ESP_LOGW(TAG, "Peer does not advertise LC3plus-HR, falling back to standard LC3");
        mode = BLE_AUDIO_CODEC_LC3;
    }

    const bool hrmode = (mode == BLE_AUDIO_CODEC_LC3PLUS);
    uint32_t rate_hz = s_st.pref_rate_hz;
    uint32_t dur_us = s_st.pref_frame_us;
    uint32_t stereo_bps = s_st.pref_bitrate_bps;

    if (!hrmode) {
        if (rate_hz != 48000u && rate_hz != 32000u && rate_hz != 24000u && rate_hz != 16000u) {
            rate_hz = 48000u;
        }
        if (dur_us != 7500u && dur_us != 10000u) {
            dur_us = 10000u;
        }
        if (stereo_bps < 64000u) stereo_bps = 192000u;
        if (stereo_bps > 248000u && dur_us == 10000u) stereo_bps = 248000u;
        if (stereo_bps > 250000u && dur_us == 7500u)  stereo_bps = 250000u;
    } else {
        if (rate_hz != 48000u && rate_hz != 96000u) rate_hz = 96000u;
        if (dur_us != 5000u && dur_us != 10000u) dur_us = 10000u;
        if (dur_us == 10000u) {
            if (stereo_bps < 320000u || stereo_bps > 400000u) stereo_bps = 400000u;
        } else {
            if (stereo_bps < 320000u || stereo_bps > 598400u) stereo_bps = 480000u;
        }
    }

    int fbytes = lc3_hr_frame_bytes(hrmode, (int)dur_us, (int)rate_hz, (int)(stereo_bps / 2u));
    if (fbytes <= 0) {
        fbytes = hrmode ? ((dur_us == 5000u) ? 150 : 250) : ((dur_us == 7500u) ? 90 : 120);
    }
    if (!hrmode) {
        if (fbytes > 155) fbytes = 155;
        if (fbytes < 30)  fbytes = 30;
    } else {
        if (total_cis == 2u && fbytes > 250) fbytes = 250;
        if (total_cis == 1u && fbytes > 125) fbytes = 125;
    }

    const uint32_t loc = s_sinks[idx].chan_alloc;
    const uint16_t sdu_bytes = (!s_mono_peer && total_cis == 1u) ? (uint16_t)(fbytes * 2) : (uint16_t)fbytes;

    uint8_t *d = s_sinks[idx].codec_data;
    size_t dlen = 0;

    /* LTV 1: Sampling frequency */
    d[dlen++] = 0x02u;
    d[dlen++] = ESP_BLE_AUDIO_CODEC_CFG_FREQ;
    d[dlen++] = sr_hz_to_bap_freq_code(rate_hz);

    /* LTV 2: Frame duration */
    d[dlen++] = 0x02u;
    d[dlen++] = ESP_BLE_AUDIO_CODEC_CFG_DURATION;
    d[dlen++] = dur_us_to_bap_code(dur_us, hrmode);

    /* LTV 3: Channel allocation (4-byte LE) */
    d[dlen++] = 0x05u;
    d[dlen++] = ESP_BLE_AUDIO_CODEC_CFG_CHAN_ALLOC;
    d[dlen++] = (uint8_t)(loc & 0xFFu);
    d[dlen++] = (uint8_t)((loc >> 8) & 0xFFu);
    d[dlen++] = (uint8_t)((loc >> 16) & 0xFFu);
    d[dlen++] = (uint8_t)((loc >> 24) & 0xFFu);

    /* LTV 4: Octets per codec frame (2-byte LE) */
    d[dlen++] = 0x03u;
    d[dlen++] = ESP_BLE_AUDIO_CODEC_CFG_FRAME_LEN;
    d[dlen++] = (uint8_t)((uint16_t)fbytes & 0xFFu);
    d[dlen++] = (uint8_t)(((uint16_t)fbytes >> 8) & 0xFFu);

    /* LTV 5: Codec frame blocks per SDU = 1 */
    d[dlen++] = 0x02u;
    d[dlen++] = ESP_BLE_AUDIO_CODEC_CFG_FRAME_BLKS_PER_SDU;
    d[dlen++] = 0x01u;

    if (hrmode) {
        d[dlen++] = 0x03u;
        d[dlen++] = BLE_AUDIO_LC3PLUS_LTV_HR;
        d[dlen++] = 0x01u;
        d[dlen++] = 24u;
    }

    uint8_t *m = s_sinks[idx].codec_meta;
    size_t mlen = 0;
    const uint16_t ctx = ESP_BLE_AUDIO_CONTEXT_TYPE_MEDIA;
    m[mlen++] = 0x03u;
    m[mlen++] = ESP_BLE_AUDIO_METADATA_TYPE_STREAM_CONTEXT;
    m[mlen++] = (uint8_t)(ctx & 0xFFu);
    m[mlen++] = (uint8_t)((ctx >> 8) & 0xFFu);

    memset(&s_sinks[idx].codec_cfg, 0, sizeof(s_sinks[idx].codec_cfg));
    s_sinks[idx].codec_cfg.path_id        = ESP_BLE_ISO_DATA_PATH_HCI;
    s_sinks[idx].codec_cfg.ctlr_transcode = false;
    s_sinks[idx].codec_cfg.target_latency = (dur_us <= 7500u)
        ? ESP_BLE_AUDIO_CODEC_CFG_TARGET_LATENCY_LOW
        : ESP_BLE_AUDIO_CODEC_CFG_TARGET_LATENCY_BALANCED;
    s_sinks[idx].codec_cfg.target_phy     = ESP_BLE_AUDIO_CODEC_CFG_TARGET_PHY_2M;
    s_sinks[idx].codec_cfg.id             = hrmode ? 0xFFu : ESP_BLE_ISO_CODING_FORMAT_LC3;
    s_sinks[idx].codec_cfg.cid            = hrmode ? BLE_AUDIO_LC3PLUS_CID : 0x0000u;
    s_sinks[idx].codec_cfg.vid            = hrmode ? BLE_AUDIO_LC3PLUS_VID : 0x0000u;
    s_sinks[idx].codec_cfg.data_len       = dlen;
    s_sinks[idx].codec_cfg.data           = d;
    s_sinks[idx].codec_cfg.meta_len       = mlen;
    s_sinks[idx].codec_cfg.meta           = m;

    const uint8_t rtn = (dur_us == 5000u) ? 3u : 4u;
    const uint16_t lat_ms = (dur_us == 5000u) ? 20u : ((dur_us == 7500u) ? 25u : 30u);
    const uint32_t pd_us = (dur_us == 5000u) ? 20000u : 40000u;
    s_sinks[idx].qos = (esp_ble_audio_bap_qos_cfg_t)ESP_BLE_AUDIO_BAP_QOS_CFG_UNFRAMED(
        dur_us, sdu_bytes, rtn, lat_ms, pd_us);
    s_sinks[idx].pref_pd_min = 0u;
    s_sinks[idx].pref_pd_max = 0u;

    if (idx == 0u) {
        const uint32_t ch_cnt = s_mono_peer ? 1u : 2u;
        s_st.active_codec       = mode;
        s_st.active_rate_hz     = rate_hz;
        s_st.active_frame_us    = dur_us;
        s_st.active_frame_bytes = (uint16_t)fbytes;
        s_st.active_sdu_bytes   = sdu_bytes;
        s_st.active_cis_count   = total_cis;
        s_st.active_bitrate_bps = (uint32_t)(((uint64_t)fbytes * ch_cnt * 8u * 1000000ULL) / dur_us);
    }
}

/* ---------------- BAP Unicast Client State Machine ---------------- */

static void reset_streams_keep_eps(bool clear_eps)
{
    s_cfg_ok_cnt = 0;
    s_cfg_ep_ready_cnt = 0;
    s_all_cfg_acked = false;
    s_target_cis_cnt = 0;
    s_qos_sent_peer[0] = false;
    s_qos_sent_peer[1] = false;

    if (s_group != NULL) {
        (void)esp_ble_audio_bap_unicast_group_delete(s_group);
        s_group = NULL;
    }

    for (size_t i = 0; i < MAX_SNK_STREAMS; i++) {
        esp_ble_audio_bap_stream_ops_t *ops = s_sinks[i].stream.ops;
        esp_ble_audio_bap_ep_t *ep = s_sinks[i].ep;
        memset(&s_sinks[i].stream, 0, sizeof(s_sinks[i].stream));
        s_sinks[i].stream.ops = ops;
        s_sinks[i].ep = clear_eps ? NULL : ep;
        s_sinks[i].configured = ASCS_RSP_NONE;
        s_sinks[i].qos_set = ASCS_RSP_NONE;
        s_sinks[i].enabled = ASCS_RSP_NONE;
        s_sinks[i].connected = ASCS_RSP_NONE;
        s_sinks[i].started = false;
        s_sinks[i].seq_num = 0;
    }

    if (clear_eps) {
        for (int p = 0; p < (int)MAX_BLE_PEERS; p++) {
            s_peers[p].ep_cnt = 0;
            s_peers[p].eps[0] = NULL;
            s_peers[p].eps[1] = NULL;
            s_peers[p].has_lc3 = false;
            s_peers[p].has_lc3plus = false;
        }
        s_tws_stereo = false;
    }
    s_st.active_cis_count = 0;
    sync_status_from_peers();
}

static bool configure_next_sink(void)
{
    for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
        if (s_sinks[i].ep == NULL || s_sinks[i].configured != ASCS_RSP_NONE) {
            continue;
        }
        const uint8_t pidx = s_sinks[i].peer_idx;
        if (pidx >= MAX_BLE_PEERS || !s_peers[pidx].connected || s_peers[pidx].conn_handle == CONN_HANDLE_INVALID) {
            s_sinks[i].configured = ASCS_RSP_FAIL;
            continue;
        }
        build_sink_codec_and_qos(i, s_target_cis_cnt);
        esp_err_t err = esp_ble_audio_bap_stream_config(s_peers[pidx].conn_handle,
                                                        &s_sinks[i].stream,
                                                        s_sinks[i].ep,
                                                        &s_sinks[i].codec_cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "[SNK #%u p%u] stream_config failed: %d", (unsigned)i, (unsigned)pidx, (int)err);
            s_sinks[i].configured = ASCS_RSP_FAIL;
            continue;
        }
        return false;
    }
    return true;
}

static bool send_qos_for_next_peer(void)
{
    if (s_group == NULL) return true;
    for (uint8_t p = 0; p < MAX_BLE_PEERS; p++) {
        if (s_qos_sent_peer[p] || !s_peers[p].connected || s_peers[p].conn_handle == CONN_HANDLE_INVALID) {
            continue;
        }
        bool peer_has_ok_stream = false;
        for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
            if (s_sinks[i].peer_idx == p && s_sinks[i].configured == ASCS_RSP_OK) {
                peer_has_ok_stream = true;
                break;
            }
        }
        if (!peer_has_ok_stream) {
            s_qos_sent_peer[p] = true;
            continue;
        }
        s_qos_sent_peer[p] = true;
        esp_err_t err = esp_ble_audio_bap_stream_qos(s_peers[p].conn_handle, s_group);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "stream_qos(peer #%u hdl=%u) failed: %d",
                     (unsigned)p, (unsigned)s_peers[p].conn_handle, (int)err);
            for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
                if (s_sinks[i].peer_idx == p && s_sinks[i].qos_set == ASCS_RSP_NONE) {
                    s_sinks[i].qos_set = ASCS_RSP_FAIL;
                }
            }
            continue;
        }
        return false;
    }
    return true;
}

static void try_create_group_and_qos(void)
{
    if (!s_all_cfg_acked || s_group != NULL || s_cfg_ok_cnt == 0u || s_cfg_ep_ready_cnt < s_cfg_ok_cnt) {
        return;
    }

    esp_ble_audio_bap_unicast_group_stream_param_t sp[MAX_SNK_STREAMS];
    esp_ble_audio_bap_unicast_group_stream_pair_param_t pp[MAX_SNK_STREAMS];
    size_t cnt = 0;

    for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
        if (s_sinks[i].configured == ASCS_RSP_OK) {
            cnt++;
        }
    }
    if (cnt == 0u) {
        return;
    }

    /* Harmonize QoS (latency, rtn, pd) across both streams so unicast_group_create
     * always receives matching CIG-wide direction parameters for TWS L+R pairs. */
    if (cnt == 2u && s_sinks[0].configured == ASCS_RSP_OK && s_sinks[1].configured == ASCS_RSP_OK) {
        uint16_t lat = (s_sinks[0].qos.latency >= s_sinks[1].qos.latency)
                       ? s_sinks[0].qos.latency : s_sinks[1].qos.latency;
        uint8_t rtn = (s_sinks[0].qos.rtn >= s_sinks[1].qos.rtn)
                      ? s_sinks[0].qos.rtn : s_sinks[1].qos.rtn;
        uint32_t pd = (s_sinks[0].qos.pd >= s_sinks[1].qos.pd)
                      ? s_sinks[0].qos.pd : s_sinks[1].qos.pd;
        uint32_t pd_hi = 0xFFFFFFFFu;
        if (s_sinks[0].pref_pd_max > 0u && s_sinks[0].pref_pd_max < pd_hi) pd_hi = s_sinks[0].pref_pd_max;
        if (s_sinks[1].pref_pd_max > 0u && s_sinks[1].pref_pd_max < pd_hi) pd_hi = s_sinks[1].pref_pd_max;
        if (pd > pd_hi) pd = pd_hi;
        s_sinks[0].qos.latency = lat; s_sinks[1].qos.latency = lat;
        s_sinks[0].qos.rtn     = rtn; s_sinks[1].qos.rtn     = rtn;
        s_sinks[0].qos.pd      = pd;  s_sinks[1].qos.pd      = pd;
    }

    size_t idx = 0;
    for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
        if (s_sinks[i].configured == ASCS_RSP_OK) {
            sp[idx].stream = &s_sinks[i].stream;
            sp[idx].qos    = &s_sinks[i].qos;
            pp[idx].tx_param = &sp[idx];
            pp[idx].rx_param = NULL;
            idx++;
        }
    }

    if ((uint8_t)idx < s_target_cis_cnt) {
        ESP_LOGW(TAG, "Shrinking target CIS count %u -> %u", (unsigned)s_target_cis_cnt, (unsigned)idx);
        s_target_cis_cnt = (uint8_t)idx;
        s_st.active_cis_count = (uint8_t)idx;
        if (idx == 1u) {
            s_tws_stereo = false;
            s_mono_peer = true;
            sync_status_from_peers();
        }
    }

    esp_ble_audio_bap_unicast_group_param_t gparam = {
        .params_count = idx,
        .params = pp,
        .packing = ESP_BLE_ISO_PACKING_SEQUENTIAL,
    };

    esp_err_t err = esp_ble_audio_bap_unicast_group_create(&gparam, &s_group);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "unicast_group_create failed: %d", (int)err);
        return;
    }
    ESP_LOGI(TAG, "Unicast group created (%u CIS%s)", (unsigned)idx, s_tws_stereo ? ", 2-ACL TWS" : "");

    s_qos_sent_peer[0] = false;
    s_qos_sent_peer[1] = false;
    (void)send_qos_for_next_peer();
}

static bool all_qos_done(void)
{
    for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
        if (s_sinks[i].configured == ASCS_RSP_OK && s_sinks[i].qos_set == ASCS_RSP_NONE) {
            return false;
        }
    }
    return true;
}

static bool enable_next_sink(void)
{
    for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
        if (s_sinks[i].configured == ASCS_RSP_OK &&
            s_sinks[i].qos_set == ASCS_RSP_OK &&
            s_sinks[i].enabled == ASCS_RSP_NONE) {
            esp_err_t err = esp_ble_audio_bap_stream_enable(&s_sinks[i].stream,
                                                            s_sinks[i].codec_cfg.meta,
                                                            s_sinks[i].codec_cfg.meta_len);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "[SNK #%u] stream_enable failed: %d", (unsigned)i, (int)err);
                s_sinks[i].enabled = ASCS_RSP_FAIL;
                continue;
            }
            return false;
        }
    }
    return true;
}

static bool connect_next_sink(void)
{
    for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
        if (s_sinks[i].configured == ASCS_RSP_OK &&
            s_sinks[i].qos_set == ASCS_RSP_OK &&
            s_sinks[i].enabled == ASCS_RSP_OK &&
            s_sinks[i].connected == ASCS_RSP_NONE) {
            esp_err_t err = esp_ble_audio_bap_stream_connect(&s_sinks[i].stream);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "[SNK #%u] stream_connect failed: %d", (unsigned)i, (int)err);
                s_sinks[i].connected = ASCS_RSP_FAIL;
                continue;
            }
            s_sinks[i].connected = ASCS_RSP_CONNECTING;
            ESP_LOGI(TAG, "[SNK #%u p%u] Connecting CIS...", (unsigned)i, (unsigned)s_sinks[i].peer_idx);
            return false;
        }
    }
    return true;
}

static void start_stream_configuration(void)
{
    if (!s_peers[0].connected || s_peers[0].ep_cnt == 0u) {
        return;
    }
    stop_iso_encoder();
    reset_streams_keep_eps(false);
    s_cis1_retry_cnt = 0;

    if (s_peers[1].connected && s_peers[1].ep_cnt >= 1u) {
        /* Mode 1: Dual-ACL TWS stereo (Bud #0 + Bud #1 in one 2-CIS CIG).
         * Always place CSIS rank=1 (Primary bud) on CIS #0 first so earbuds like
         * Redmi Buds 8 Pro do not reject CIS #1 with HCI 0x1E (Invalid LL Params). */
        s_tws_stereo = true;
        s_mono_peer = false;
        s_target_cis_cnt = 2u;

        uint8_t p_first = 0u, p_second = 1u;
        if (s_peers[0].set_rank == 2u) {
            p_first = 1u;
            p_second = 0u;
        }
        const bool p0_right = is_right_ear_loc(s_peers[p_first].snk_loc);
        const bool p1_right = is_right_ear_loc(s_peers[p_second].snk_loc);
        s_sinks[0].peer_idx = p_first;
        s_sinks[0].ep       = s_peers[p_first].eps[0];
        s_sinks[0].pcm_ch   = p0_right ? 1u : 0u;
        s_sinks[0].chan_alloc = s_sinks[0].pcm_ch ? ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT
                                                  : ESP_BLE_AUDIO_LOCATION_FRONT_LEFT;

        s_sinks[1].peer_idx = p_second;
        s_sinks[1].ep       = s_peers[p_second].eps[0];
        s_sinks[1].pcm_ch   = (p1_right != p0_right) ? (p1_right ? 1u : 0u) : (1u - s_sinks[0].pcm_ch);
        s_sinks[1].chan_alloc = s_sinks[1].pcm_ch ? ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT
                                                  : ESP_BLE_AUDIO_LOCATION_FRONT_LEFT;
    } else if (is_mono_earbud_loc(s_peers[0].snk_loc)) {
        /* Mode 2: Single mono earbud (mate offline or single-bud use) */
        s_tws_stereo = false;
        s_mono_peer = true;
        s_target_cis_cnt = 1u;

        s_sinks[0].peer_idx = 0u;
        s_sinks[0].ep       = s_peers[0].eps[0];
        s_sinks[0].pcm_ch   = is_right_ear_loc(s_peers[0].snk_loc) ? 1u : 0u;
        s_sinks[0].chan_alloc = s_sinks[0].pcm_ch ? ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT
                                                  : ESP_BLE_AUDIO_LOCATION_FRONT_LEFT;
    } else {
        /* Mode 3: Single-device stereo sink (e.g., ESP32S31 RX or QCC3095 Omni) */
        s_tws_stereo = false;
        s_mono_peer = false;
        s_target_cis_cnt = (s_peers[0].ep_cnt >= 2u) ? 2u : 1u;

        for (uint8_t i = 0; i < s_target_cis_cnt; i++) {
            s_sinks[i].peer_idx = 0u;
            s_sinks[i].ep       = s_peers[0].eps[i];
            s_sinks[i].pcm_ch   = i;
            s_sinks[i].chan_alloc = (s_target_cis_cnt == 1u)
                ? (ESP_BLE_AUDIO_LOCATION_FRONT_LEFT | ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT)
                : ((i == 0u) ? ESP_BLE_AUDIO_LOCATION_FRONT_LEFT : ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT);
        }
    }

    sync_status_from_peers();
    s_st.state = BLE_AUDIO_STATE_CONFIGURING;
    ble_cli_log("[BLE] Configuring %u Sink CIS (%s %lu Hz %lu us%s)...",
                (unsigned)s_target_cis_cnt,
                bt_le_audio_codec_str(s_st.pref_codec),
                (unsigned long)s_st.pref_rate_hz,
                (unsigned long)s_st.pref_frame_us,
                s_tws_stereo ? " TWS stereo L+R" : (s_mono_peer ? " mono-bud" : ""));

    if (configure_next_sink()) {
        s_all_cfg_acked = true;
        try_create_group_and_qos();
    }
}

/* ---------------- TWS Mate Discovery (CSIP/SIRK/RSI + OUI/Name Fallback) ---------------- */

/* Persistent NVS TWS Mate Pair Cache (skips CSIS + 3s mate scan on repeat dual-mode switches!) */
#define BLE_TWS_NVS_NS   "s31_ble"
#define BLE_TWS_NVS_KEY  "tws_pairs"
#define BLE_TWS_MAX_PAIR 4u

typedef struct {
    uint8_t valid;
    uint8_t type0;
    uint8_t type1;
    uint8_t rsv;
    uint8_t bda0[6];
    uint8_t bda1[6];
    char    name[32];
} ble_tws_pair_rec_t;

static ble_tws_pair_rec_t s_tws_pairs[BLE_TWS_MAX_PAIR];

static void tws_pairs_load_nvs(void)
{
    memset(s_tws_pairs, 0, sizeof(s_tws_pairs));
    nvs_handle_t h = 0;
    if (nvs_open(BLE_TWS_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(s_tws_pairs);
        (void)nvs_get_blob(h, BLE_TWS_NVS_KEY, s_tws_pairs, &sz);
        nvs_close(h);
    }
}

static void tws_pairs_save_pair(const uint8_t bda0[6], uint8_t type0,
                                const uint8_t bda1[6], uint8_t type1,
                                const char *name)
{
    if (!bda0 || !bda1 || memcmp(bda0, bda1, 6u) == 0) return;
    int slot = -1;
    for (int i = 0; i < (int)BLE_TWS_MAX_PAIR; i++) {
        if (s_tws_pairs[i].valid &&
            ((memcmp(s_tws_pairs[i].bda0, bda0, 6u) == 0 && memcmp(s_tws_pairs[i].bda1, bda1, 6u) == 0) ||
             (memcmp(s_tws_pairs[i].bda0, bda1, 6u) == 0 && memcmp(s_tws_pairs[i].bda1, bda0, 6u) == 0))) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        for (int i = 0; i < (int)BLE_TWS_MAX_PAIR; i++) {
            if (!s_tws_pairs[i].valid) { slot = i; break; }
        }
        if (slot < 0) {
            memmove(&s_tws_pairs[0], &s_tws_pairs[1], sizeof(ble_tws_pair_rec_t) * (BLE_TWS_MAX_PAIR - 1u));
            slot = (int)(BLE_TWS_MAX_PAIR - 1u);
        }
    }
    s_tws_pairs[slot].valid = 1u;
    s_tws_pairs[slot].type0 = type0;
    s_tws_pairs[slot].type1 = type1;
    memcpy(s_tws_pairs[slot].bda0, bda0, 6u);
    memcpy(s_tws_pairs[slot].bda1, bda1, 6u);
    if (name && name[0]) {
        strlcpy(s_tws_pairs[slot].name, name, sizeof(s_tws_pairs[slot].name));
    }
    nvs_handle_t h = 0;
    if (nvs_open(BLE_TWS_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_blob(h, BLE_TWS_NVS_KEY, s_tws_pairs, sizeof(s_tws_pairs)) == ESP_OK) {
            (void)nvs_commit(h);
        }
        nvs_close(h);
    }
}

static bool tws_pairs_lookup_mate(const uint8_t bda[6], uint8_t out_mate[6], uint8_t *out_type, char out_name[40])
{
    for (int i = 0; i < (int)BLE_TWS_MAX_PAIR; i++) {
        if (!s_tws_pairs[i].valid) continue;
        if (memcmp(s_tws_pairs[i].bda0, bda, 6u) == 0) {
            memcpy(out_mate, s_tws_pairs[i].bda1, 6u);
            *out_type = s_tws_pairs[i].type1;
            strlcpy(out_name, s_tws_pairs[i].name, 40u);
            return true;
        }
        if (memcmp(s_tws_pairs[i].bda1, bda, 6u) == 0) {
            memcpy(out_mate, s_tws_pairs[i].bda0, 6u);
            *out_type = s_tws_pairs[i].type0;
            strlcpy(out_name, s_tws_pairs[i].name, 40u);
            return true;
        }
    }
    return false;
}

static bool find_tws_mate_in_scan_cache(uint8_t out_addr[6], uint8_t *out_type, char out_name[40], const char **out_how)
{
    bool found = false;
    ble_audio_scan_dev_t best;
    memset(&best, 0, sizeof(best));
    const char *how = NULL;

    portENTER_CRITICAL(&s_mux);
#if CONFIG_BT_CSIP_SET_COORDINATOR
    /* Priority 1: Bluetooth SIG standard CSIP SIRK <-> RSI cryptographic match */
    if (s_peers[0].has_sirk) {
        for (size_t i = 0; i < s_scan_cnt; i++) {
            if (memcmp(s_scan_devs[i].addr_msb, s_peers[0].bda_msb, 6u) == 0) continue;
            if (!s_scan_devs[i].has_rsi) continue;
            if (esp_ble_audio_csip_set_coordinator_is_set_member(
                    s_peers[0].sirk, AD_TYPE_RSI, s_scan_devs[i].rsi, 6u)) {
                best = s_scan_devs[i];
                how = "CSIS-RSI";
                found = true;
                break;
            }
        }
    }
#endif
    /* Priority 2: Cached LE Audio device sharing same 3-byte MAC OUI + CSIS/RSI/ASCS
     * (handles Buds 8 Pro / Buds 5 Pro even if CSIS SIRK is encrypted or unread). */
    if (!found) {
        for (size_t i = 0; i < s_scan_cnt; i++) {
            if (memcmp(s_scan_devs[i].addr_msb, s_peers[0].bda_msb, 6u) == 0) continue;
            if (!s_scan_devs[i].has_ascs) continue;
            if (memcmp(s_scan_devs[i].addr_msb, s_peers[0].bda_msb, 3u) != 0) continue;
            if (s_peers[0].name[0] != '\0' && s_scan_devs[i].name[0] != '\0' &&
                strcasecmp(s_peers[0].name, s_scan_devs[i].name) != 0) {
                continue;
            }
            best = s_scan_devs[i];
            how = "OUI+ASCS";
            found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_mux);

    if (found) {
        memcpy(out_addr, best.addr_msb, 6u);
        *out_type = best.addr_type;
        strlcpy(out_name, best.name[0] ? best.name : s_peers[0].name, 40u);
        if (out_how) *out_how = how;
    }
    return found;
}

static void start_connect_mate_or_fallback(void)
{
    if (!s_peers[0].connected || s_peers[0].ep_cnt == 0u || !s_auto_start_stream) {
        return;
    }
    if (s_peers[1].connected || s_peers[1].connecting) {
        return;
    }

    uint8_t mate_addr[6];
    uint8_t mate_type = BLE_ADDR_TYPE_PUBLIC;
    char mate_name[40] = { 0 };
    const char *how = "explicit";
    bool have_mate = false;

    if (s_mate_queued && memcmp(s_mate_addr_msb, s_peers[0].bda_msb, 6u) != 0) {
        memcpy(mate_addr, s_mate_addr_msb, 6u);
        mate_type = s_mate_addr_type;
        strlcpy(mate_name, s_mate_name, sizeof(mate_name));
        s_mate_queued = false;
        have_mate = true;
    } else if (tws_pairs_lookup_mate(s_peers[0].bda_msb, mate_addr, &mate_type, mate_name)) {
        how = "NVS-fast";
        have_mate = true;
    } else if (find_tws_mate_in_scan_cache(mate_addr, &mate_type, mate_name, &how)) {
        have_mate = true;
    }

    if (!have_mate) {
        if (!s_mate_scan_tried && (s_peers[0].set_size >= 2u || is_mono_earbud_loc(s_peers[0].snk_loc))) {
            s_mate_scan_tried = true;
            s_mate_scanning = true;
            s_st.scanning = true;
            static esp_ble_ext_scan_params_t mate_scan_params = {
                .own_addr_type  = BLE_ADDR_TYPE_PUBLIC,
                .filter_policy  = BLE_SCAN_FILTER_ALLOW_ALL,
                .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
                .cfg_mask       = ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK,
                .uncoded_cfg    = {
                    .scan_type     = BLE_SCAN_TYPE_ACTIVE,
                    .scan_interval = 48,   /* 30 ms */
                    .scan_window   = 44,   /* 27.5 ms (92% fast mate capture) */
                },
            };
            esp_err_t serr = esp_ble_gap_set_ext_scan_params(&mate_scan_params);
            if (serr == ESP_OK) {
                ble_cli_log("[BLE] TWS mate not in cache -> fast-scanning 2 s for mate...");
                if (s_mate_timer != NULL) {
                    (void)esp_timer_stop(s_mate_timer);
                    (void)esp_timer_start_once(s_mate_timer, 2ULL * 1000000ULL);
                }
                return;
            }
            s_mate_scanning = false;
            s_st.scanning = false;
        }
        ble_cli_log("[BLE] No TWS mate found -> starting 1-CIS mono-bud");
        start_stream_configuration();
        return;
    }

    reset_peer_slot(1);
    memcpy(s_peers[1].bda_msb, mate_addr, 6u);
    s_peers[1].addr_type = mate_type;
    strlcpy(s_peers[1].name, mate_name, sizeof(s_peers[1].name));
    ble_cli_log("[BLE] TWS mate matched (%s): %02X:%02X:%02X:%02X:%02X:%02X -> connecting Peer #1...",
                how,
                mate_addr[0], mate_addr[1], mate_addr[2],
                mate_addr[3], mate_addr[4], mate_addr[5]);

    esp_err_t err = open_ble_acl_for_peer(1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Peer #1 aux_open failed (%s) -> falling back to 1-CIS mono", esp_err_to_name(err));
        reset_peer_slot(1);
        start_stream_configuration();
    } else if (s_mate_timer != NULL) {
        (void)esp_timer_stop(s_mate_timer);
        (void)esp_timer_start_once(s_mate_timer, 7ULL * 1000000ULL); /* 7 s mate timeout */
    }
}

#if CONFIG_BT_CSIP_SET_COORDINATOR
static void csip_discover_cb(esp_ble_conn_t *conn,
                             const esp_ble_audio_csip_set_coordinator_set_member_t *member,
                             int err, size_t set_count)
{
    const int pidx = (conn != NULL) ? find_peer_by_hdl(conn->handle) : -1;
    if (pidx != 0 || !s_waiting_csip) {
        return;
    }
    s_waiting_csip = false;
    if (s_mate_timer != NULL) {
        (void)esp_timer_stop(s_mate_timer);
    }
    s_peers[0].csip_done = true;

    if (err == 0 && set_count > 0u && member != NULL && member->insts != NULL) {
        memcpy(s_peers[0].sirk, member->insts[0].info.sirk, 16u);
        s_peers[0].set_size = member->insts[0].info.set_size;
        s_peers[0].set_rank = member->insts[0].info.rank;
        s_peers[0].has_sirk = true;
        ESP_LOGI(TAG, "CSIS set discovered: size=%u rank=%u",
                 (unsigned)s_peers[0].set_size, (unsigned)s_peers[0].set_rank);
        ble_cli_log("[BLE] CSIS discovered: set_size=%u rank=%u (SIRK ready)",
                    (unsigned)s_peers[0].set_size, (unsigned)s_peers[0].set_rank);
    } else {
        ESP_LOGW(TAG, "CSIS discover err=%d sets=%u -> using OUI fallback", err, (unsigned)set_count);
    }

    start_connect_mate_or_fallback();
}

static esp_ble_audio_csip_set_coordinator_cb_t s_csip_cb = {
    .discover = csip_discover_cb,
};
#endif

/* ---------------- BAP Stream Callbacks ---------------- */

static void stream_configured_cb(esp_ble_audio_bap_stream_t *stream,
                                 const esp_ble_audio_bap_qos_cfg_pref_t *pref)
{
    const int idx = find_sink_idx(stream);
    if (idx >= 0 && pref != NULL) {
        s_sinks[idx].pref_pd_min = pref->pd_min;
        s_sinks[idx].pref_pd_max = pref->pd_max;
        uint32_t pd = s_sinks[idx].qos.pd;
        if (pref->pref_pd_min > 0u && pref->pref_pd_min <= pref->pd_max) {
            pd = pref->pref_pd_min;
        }
        if (pd < pref->pd_min) pd = pref->pd_min;
        if (pref->pd_max > 0u && pd > pref->pd_max) pd = pref->pd_max;
        s_sinks[idx].qos.pd = pd;
        if (pref->latency >= 5u && pref->latency <= 200u && s_sinks[idx].qos.latency < pref->latency) {
            s_sinks[idx].qos.latency = pref->latency;
        }
        if (idx == 0) {
            ble_cli_log("[BLE] ASE #0 QoS pref: pd=%lu..%lu (use %lu) lat=%u rtn=%u",
                        (unsigned long)pref->pd_min, (unsigned long)pref->pd_max,
                        (unsigned long)s_sinks[idx].qos.pd,
                        (unsigned)s_sinks[idx].qos.latency, (unsigned)s_sinks[idx].qos.rtn);
        }
    }
    ESP_LOGI(TAG, "[SNK #%d] ASE state -> CODEC_CONFIGURED", idx);
    s_cfg_ep_ready_cnt++;
    try_create_group_and_qos();
}

static void stream_qos_set_cb(esp_ble_audio_bap_stream_t *stream)
{
    const int idx = find_sink_idx(stream);
    if (idx >= 0) {
        s_sinks[idx].qos_set = ASCS_RSP_OK;
        ESP_LOGI(TAG, "[SNK #%d p%u] ASE state -> QOS_CONFIGURED", idx, (unsigned)s_sinks[idx].peer_idx);
    }
    if (send_qos_for_next_peer() && all_qos_done()) {
        (void)enable_next_sink();
    }
}

static void stream_enabled_cb(esp_ble_audio_bap_stream_t *stream)
{
    const int idx = find_sink_idx(stream);
    if (idx >= 0) {
        s_sinks[idx].enabled = ASCS_RSP_OK;
        ESP_LOGI(TAG, "[SNK #%d p%u] ASE state -> ENABLING", idx, (unsigned)s_sinks[idx].peer_idx);
    }
    if (enable_next_sink()) {
        (void)connect_next_sink();
    }
}

static void stream_connected_cb(esp_ble_audio_bap_stream_t *stream)
{
    const int idx = find_sink_idx(stream);
    if (idx >= 0) {
        s_sinks[idx].connected = ASCS_RSP_OK;
        ESP_LOGI(TAG, "[SNK #%d p%u] ISO CIS connected", idx, (unsigned)s_sinks[idx].peer_idx);
    }
    (void)connect_next_sink();
}

static void stream_disconnected_cb(esp_ble_audio_bap_stream_t *stream, uint8_t reason)
{
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d] ISO CIS disconnected (reason=0x%02x)", idx, reason);
    if (idx >= 0) {
        s_sinks[idx].connected = ASCS_RSP_NONE;
        s_sinks[idx].started = false;
    }
    if (!s_enc_run && s_peers[0].connected && s_target_cis_cnt == 2u && idx == 1 && s_sinks[0].started) {
        if (reason == 0x1eu && s_cis1_retry_cnt == 0u && s_cis_retry_timer != NULL) {
            s_cis1_retry_cnt++;
            ESP_LOGW(TAG, "CIS #1 rejected (0x1e) -> scheduling 1 retry in 150 ms");
            (void)esp_timer_stop(s_cis_retry_timer);
            (void)esp_timer_start_once(s_cis_retry_timer, 150000ULL);
            return;
        }
        ESP_LOGW(TAG, "CIS #1 rejected (0x%02x) while CIS #0 streaming -> falling back to 1-CIS mono", (unsigned)reason);
        s_tws_stereo = false;
        s_mono_peer = true;
        s_target_cis_cnt = 1u;
        s_st.active_cis_count = 1u;
        sync_status_from_peers();
        maybe_start_iso_encoder();
        return;
    }
    stop_iso_encoder();
    if (any_peer_connected()) {
        s_st.state = BLE_AUDIO_STATE_READY;
    }
}

static void stream_started_cb(esp_ble_audio_bap_stream_t *stream)
{
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d p%u] ASE state -> STREAMING", idx, (idx >= 0) ? (unsigned)s_sinks[idx].peer_idx : 0u);
    if (idx >= 0) {
        s_sinks[idx].started = true;
        s_sinks[idx].seq_num = 0;
    }
    maybe_start_iso_encoder();
}

static void stream_stopped_cb(esp_ble_audio_bap_stream_t *stream, uint8_t reason)
{
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d] Stream stopped (reason=0x%02x)", idx, reason);
    if (idx >= 0) {
        s_sinks[idx].started = false;
    }
    stop_iso_encoder();
    if (any_peer_connected()) {
        s_st.state = BLE_AUDIO_STATE_READY;
    }
}

static void stream_disabled_cb(esp_ble_audio_bap_stream_t *stream)
{
    ESP_LOGI(TAG, "[SNK #%d] Stream disabled", find_sink_idx(stream));
}

static void stream_released_cb(esp_ble_audio_bap_stream_t *stream)
{
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d] Stream released", idx);
    if (!s_releasing) {
        return;
    }
    s_release_done++;
    if (s_release_done < s_release_expected) {
        return;
    }

    s_releasing = false;
    s_release_expected = 0;
    s_release_done = 0;
    const bool do_reconfig = s_pending_reconfig;
    s_pending_reconfig = false;

    if (any_peer_connected()) {
        reset_streams_keep_eps(false);
        s_st.state = BLE_AUDIO_STATE_READY;
        if (do_reconfig && s_peers[0].ep_cnt > 0u) {
            s_auto_start_stream = true;
            start_stream_configuration();
        } else {
            bt_a2dp_mgr_restore_scan_mode();
        }
    }
}

static void stream_sent_cb(esp_ble_audio_bap_stream_t *stream, void *user_data)
{
    const int idx = find_sink_idx(stream);
    if (idx < 0 || idx >= (int)MAX_SNK_STREAMS || user_data == NULL || !s_enc_run) {
        return;
    }
    const esp_ble_iso_tx_cb_info_t *info = (const esp_ble_iso_tx_cb_info_t *)user_data;
    if (info->framing != ESP_BLE_ISO_FRAMING_UNFRAMED) {
        return;
    }
    const int32_t period_us = (s_st.active_frame_us > 0u) ? (int32_t)s_st.active_frame_us : 10000;
    const int32_t lead_min_us = (period_us <= 5000) ? 2500 : 3500;

    for (size_t i = 0; i < info->sdu_cnt; i++) {
        if (info->sdu[i].unf.more) {
            continue;
        }
        s_cis_done_cnt[idx]++;
        s_cis_ref_time[idx] = info->sdu[i].sdu_ref_time;

        /* Dual-CIS L/R CIG-anchor lock: compare TX CIG reference timestamps for the
         * exact same audio frame index (done + skipped) across CIS #0 and CIS #1. */
        if (s_st.active_cis_count == 2u &&
            s_cis_skip_req[0] == 0u && s_cis_skip_req[1] == 0u) {
            const uint32_t fid0 = s_cis_done_cnt[0] + s_cis_skipped[0];
            const uint32_t fid1 = s_cis_done_cnt[1] + s_cis_skipped[1];
            if (fid0 == fid1 && fid0 >= 4u) {
                if (s_cis_align_cd > 0) {
                    s_cis_align_cd--;
                } else {
                    const int32_t ref_diff = (int32_t)(s_cis_ref_time[1] - s_cis_ref_time[0]);
                    if (ref_diff > period_us / 2 && ref_diff < period_us * 4) {
                        s_cis_skip_req[1] = 1u;
                        s_cis_align_cd = 12;
                        ESP_LOGI(TAG, "BLE L/R CIG skew +%ld us (CIS1 lags CIS0) -> drain 1 SDU on CIS #1",
                                 (long)ref_diff);
                    } else if (ref_diff < -period_us / 2 && ref_diff > -period_us * 4) {
                        s_cis_skip_req[0] = 1u;
                        s_cis_align_cd = 12;
                        ESP_LOGI(TAG, "BLE L/R CIG skew %ld us (CIS0 lags CIS1) -> drain 1 SDU on CIS #0",
                                 (long)ref_diff);
                    }
                }
            }
        }

        if (idx != 0) {
            continue;
        }
        if (info->sdu[i].unf.late) {
            s_st.tx_sdus_late++;
        }
        const int32_t lead = (int32_t)(info->sdu[i].sdu_ref_time - info->sdu[i].sdu_hdl_time);
        s_st.tx_lead_us = lead;

        if (s_tx_lead_cnt < 0) {
            s_tx_lead_cnt++;
            continue;
        }
        if (lead > s_tx_lead_max) {
            s_tx_lead_max = lead;
        }
        if (++s_tx_lead_cnt < TX_LEAD_WINDOW_SDUS) {
            continue;
        }
        s_tx_lead_cnt = 0;
        if (s_tx_lead_max < lead_min_us && s_tx_lead_max > -period_us) {
            s_tx_drift = 1;
            s_tx_lead_cnt = -TX_LEAD_WINDOW_SDUS;
        } else if (s_tx_lead_max > lead_min_us + 2 * period_us) {
            s_tx_drift = -1;
            s_tx_lead_cnt = -TX_LEAD_WINDOW_SDUS;
        }
        s_tx_lead_max = INT32_MIN;
    }
}

static esp_ble_audio_bap_stream_ops_t s_stream_ops = {
    .configured   = stream_configured_cb,
    .qos_set      = stream_qos_set_cb,
    .enabled      = stream_enabled_cb,
    .started      = stream_started_cb,
    .disabled     = stream_disabled_cb,
    .stopped      = stream_stopped_cb,
    .released     = stream_released_cb,
    .sent         = stream_sent_cb,
    .connected    = stream_connected_cb,
    .disconnected = stream_disconnected_cb,
};

/* ---------------- BAP Unicast Client Callbacks ---------------- */

static void uc_location_cb(esp_ble_conn_t *conn, esp_ble_audio_dir_t dir, esp_ble_audio_location_t loc)
{
    const int pidx = (conn != NULL) ? find_peer_by_hdl(conn->handle) : -1;
    if (pidx >= 0 && dir == ESP_BLE_AUDIO_DIR_SINK) {
        s_peers[pidx].snk_loc = (uint32_t)loc;
    }
    ESP_LOGI(TAG, "[Peer #%d %s] location=0x%08lx (%lu ch)",
             pidx, (dir == ESP_BLE_AUDIO_DIR_SINK) ? "SNK" : "SRC",
             (unsigned long)loc, (unsigned long)count_bits_u32((uint32_t)loc));
}

static void uc_avail_ctx_cb(esp_ble_conn_t *conn, esp_ble_audio_context_t snk_ctx, esp_ble_audio_context_t src_ctx)
{
    const int pidx = (conn != NULL) ? find_peer_by_hdl(conn->handle) : -1;
    ESP_LOGI(TAG, "[Peer #%d] contexts: SNK=0x%04x SRC=0x%04x", pidx, (unsigned)snk_ctx, (unsigned)src_ctx);
}

static void uc_pac_record_cb(esp_ble_conn_t *conn, esp_ble_audio_dir_t dir,
                             const esp_ble_audio_codec_cap_t *cap)
{
    const int pidx = (conn != NULL) ? find_peer_by_hdl(conn->handle) : -1;
    if (pidx < 0 || dir != ESP_BLE_AUDIO_DIR_SINK || cap == NULL) {
        return;
    }
    if (cap->id == ESP_BLE_ISO_CODING_FORMAT_LC3) {
        s_peers[pidx].has_lc3 = true;
    } else if (cap->id == 0xFFu && cap->cid == BLE_AUDIO_LC3PLUS_CID && cap->vid == BLE_AUDIO_LC3PLUS_VID) {
        s_peers[pidx].has_lc3plus = true;
    }
}

static void uc_endpoint_cb(esp_ble_conn_t *conn, esp_ble_audio_dir_t dir, esp_ble_audio_bap_ep_t *ep)
{
    const int pidx = (conn != NULL) ? find_peer_by_hdl(conn->handle) : -1;
    if (pidx < 0 || dir != ESP_BLE_AUDIO_DIR_SINK || ep == NULL) {
        return;
    }
    if (s_peers[pidx].ep_cnt < MAX_SNK_STREAMS) {
        s_peers[pidx].eps[s_peers[pidx].ep_cnt++] = ep;
        ESP_LOGI(TAG, "[Peer #%d SNK #%u] ASE discovered", pidx, (unsigned)(s_peers[pidx].ep_cnt - 1u));
    }
}

static void uc_discover_cb(esp_ble_conn_t *conn, int err, esp_ble_audio_dir_t dir)
{
    const int pidx = (conn != NULL) ? find_peer_by_hdl(conn->handle) : -1;
    if (pidx < 0 || dir != ESP_BLE_AUDIO_DIR_SINK) {
        return;
    }
    s_peers[pidx].bap_disc_done = true;
    sync_status_from_peers();

    if (err != 0) {
        ESP_LOGE(TAG, "[Peer #%d] SNK discovery failed: err=%d", pidx, err);
        ble_cli_log("[BLE] Peer #%d Sink ASE discovery failed (err=%d)", pidx, err);
        if (pidx == 1) {
            if (s_mate_timer != NULL) (void)esp_timer_stop(s_mate_timer);
            if (s_peers[0].connected && s_peers[0].ep_cnt > 0u && s_auto_start_stream) {
                start_stream_configuration();
            }
        } else {
            s_st.state = BLE_AUDIO_STATE_READY;
        }
        return;
    }

    ble_cli_log("[BLE] Peer #%d discovered %u Sink ASE(s) (loc=0x%lx, LC3=%d, LC3plus=%d)",
                pidx, (unsigned)s_peers[pidx].ep_cnt, (unsigned long)s_peers[pidx].snk_loc,
                s_peers[pidx].has_lc3 ? 1 : 0, s_peers[pidx].has_lc3plus ? 1 : 0);

    if (pidx == 0) {
        s_st.state = BLE_AUDIO_STATE_READY;
        if (s_peers[0].ep_cnt == 0u || !s_auto_start_stream) {
            return;
        }
        /* Check if Peer #0 is a single-earbud TWS device -> try to bring up Peer #1 for true stereo! */
        if (is_mono_earbud_loc(s_peers[0].snk_loc) && !s_peers[1].connected && !s_peers[1].connecting) {
            uint8_t dummy_m[6], dummy_t = 0;
            char dummy_n[40];
            if (s_mate_queued ||
                tws_pairs_lookup_mate(s_peers[0].bda_msb, dummy_m, &dummy_t, dummy_n) ||
                find_tws_mate_in_scan_cache(dummy_m, &dummy_t, dummy_n, NULL)) {
                /* Fast path: mate is already known in NVS/scan cache -> skip 1-3 s CSIS GATT round-trips! */
                start_connect_mate_or_fallback();
                return;
            }
#if CONFIG_BT_CSIP_SET_COORDINATOR
            esp_err_t cerr = esp_ble_audio_csip_set_coordinator_discover(s_peers[0].conn_handle);
            if (cerr == ESP_OK) {
                s_waiting_csip = true;
                if (s_mate_timer != NULL) {
                    (void)esp_timer_stop(s_mate_timer);
                    (void)esp_timer_start_once(s_mate_timer, 2ULL * 1000000ULL); /* 2 s CSIS guard */
                }
                return;
            }
            ESP_LOGW(TAG, "csip_discover failed (%d) -> trying cache fallback", (int)cerr);
#endif
            start_connect_mate_or_fallback();
            return;
        }
        start_stream_configuration();
    } else if (pidx == 1) {
        if (s_mate_timer != NULL) {
            (void)esp_timer_stop(s_mate_timer);
        }
        if (s_peers[1].ep_cnt > 0u && s_peers[0].connected && s_peers[0].ep_cnt > 0u && s_auto_start_stream) {
            tws_pairs_save_pair(s_peers[0].bda_msb, s_peers[0].addr_type,
                                s_peers[1].bda_msb, s_peers[1].addr_type,
                                s_peers[0].name[0] ? s_peers[0].name : s_peers[1].name);
            ble_cli_log("[BLE] TWS L+R pair ready (saved to NVS)! Starting unified 2-CIS stereo CIG...");
            start_stream_configuration();
        } else if (s_peers[0].connected && s_peers[0].ep_cnt > 0u && s_auto_start_stream) {
            start_stream_configuration();
        }
    }
}

static void uc_config_cb(esp_ble_audio_bap_stream_t *stream,
                         esp_ble_audio_bap_ascs_rsp_code_t rsp_code,
                         esp_ble_audio_bap_ascs_reason_t reason)
{
    const int idx = find_sink_idx(stream);
    if (idx >= 0) {
        if (rsp_code == ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_SUCCESS) {
            s_sinks[idx].configured = ASCS_RSP_OK;
            s_cfg_ok_cnt++;
            ESP_LOGI(TAG, "[SNK #%d p%u] Config ACK'd", idx, (unsigned)s_sinks[idx].peer_idx);
        } else {
            s_sinks[idx].configured = ASCS_RSP_FAIL;
            ESP_LOGW(TAG, "[SNK #%d] Config rejected (rsp=0x%02x reason=0x%02x)",
                     idx, (unsigned)rsp_code, (unsigned)reason);
            ble_cli_log("[BLE] SNK #%d Config rejected (rsp=0x%02x reason=0x%02x)",
                        idx, (unsigned)rsp_code, (unsigned)reason);
        }
    }
    if (configure_next_sink()) {
        s_all_cfg_acked = true;
        try_create_group_and_qos();
    }
}

static void uc_qos_cb(esp_ble_audio_bap_stream_t *stream,
                      esp_ble_audio_bap_ascs_rsp_code_t rsp_code,
                      esp_ble_audio_bap_ascs_reason_t reason)
{
    const int idx = find_sink_idx(stream);
    if (rsp_code != ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_SUCCESS) {
        ESP_LOGW(TAG, "[SNK #%d] QoS rejected (rsp=0x%02x reason=0x%02x)",
                 idx, (unsigned)rsp_code, (unsigned)reason);
        ble_cli_log("[BLE] SNK #%d QoS rejected (rsp=0x%02x reason=0x%02x)",
                    idx, (unsigned)rsp_code, (unsigned)reason);
        if (idx >= 0) s_sinks[idx].qos_set = ASCS_RSP_FAIL;
        if (send_qos_for_next_peer() && all_qos_done()) {
            (void)enable_next_sink();
        }
    }
}

static void uc_enable_cb(esp_ble_audio_bap_stream_t *stream,
                         esp_ble_audio_bap_ascs_rsp_code_t rsp_code,
                         esp_ble_audio_bap_ascs_reason_t reason)
{
    const int idx = find_sink_idx(stream);
    if (rsp_code != ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_SUCCESS) {
        ESP_LOGW(TAG, "[SNK #%d] Enable rejected (rsp=0x%02x reason=0x%02x)",
                 idx, (unsigned)rsp_code, (unsigned)reason);
        ble_cli_log("[BLE] SNK #%d Enable rejected (rsp=0x%02x reason=0x%02x)",
                    idx, (unsigned)rsp_code, (unsigned)reason);
        if (idx >= 0) s_sinks[idx].enabled = ASCS_RSP_FAIL;
        if (enable_next_sink()) {
            (void)connect_next_sink();
        }
    }
}

static void uc_release_cb(esp_ble_audio_bap_stream_t *stream,
                          esp_ble_audio_bap_ascs_rsp_code_t rsp_code,
                          esp_ble_audio_bap_ascs_reason_t reason)
{
    ESP_LOGI(TAG, "[SNK #%d] Release rsp=0x%02x reason=0x%02x",
             find_sink_idx(stream), (unsigned)rsp_code, (unsigned)reason);
}

static esp_ble_audio_bap_unicast_client_cb_t s_uc_cbs = {
    .location           = uc_location_cb,
    .available_contexts = uc_avail_ctx_cb,
    .config             = uc_config_cb,
    .qos                = uc_qos_cb,
    .enable             = uc_enable_cb,
    .release            = uc_release_cb,
    .pac_record         = uc_pac_record_cb,
    .endpoint           = uc_endpoint_cb,
    .discover           = uc_discover_cb,
};

/* ---------------- Scan Parsing & GAP / GATT Callbacks ---------------- */

typedef struct {
    bool     ascs_found;
    bool     has_rsi;
    uint8_t  rsi[6];
    uint8_t  lea_flags;
    uint32_t contexts;
    char     name[40];
} adv_parse_t;

static void mark_lea_uuid16(adv_parse_t *p, uint16_t uuid)
{
    if (uuid == ESP_BLE_AUDIO_UUID_ASCS_VAL) {
        p->ascs_found = true;
        p->lea_flags |= BLE_LEA_FLAG_ASCS;
    } else if (uuid == UUID16_CAS_VAL) {
        p->lea_flags |= BLE_LEA_FLAG_CAS;
    } else if (uuid == UUID16_TMAS_VAL) {
        p->lea_flags |= BLE_LEA_FLAG_TMAS;
    } else if (uuid == UUID16_PACS_VAL) {
        p->lea_flags |= BLE_LEA_FLAG_PACS;
    } else if (uuid == UUID16_CSIS_VAL) {
        p->lea_flags |= BLE_LEA_FLAG_CSIS;
    } else if (uuid == UUID16_BASS_VAL) {
        p->lea_flags |= BLE_LEA_FLAG_BASS;
    }
}

void bt_le_audio_tx_format_lea_flags(uint8_t lea_flags, char *out, size_t out_len)
{
    if (out == NULL || out_len == 0u) return;
    out[0] = '\0';
    static const struct { uint8_t bit; const char *tag; } tbl[] = {
        { BLE_LEA_FLAG_ASCS, "ASCS" },
        { BLE_LEA_FLAG_CAS,  "CAS"  },
        { BLE_LEA_FLAG_TMAS, "TMAS" },
        { BLE_LEA_FLAG_PACS, "PACS" },
        { BLE_LEA_FLAG_CSIS, "CSIS" },
        { BLE_LEA_FLAG_BASS, "BASS" },
        { BLE_LEA_FLAG_RSI,  "RSI"  },
    };
    size_t pos = 0;
    for (size_t i = 0; i < sizeof(tbl) / sizeof(tbl[0]); i++) {
        if (lea_flags & tbl[i].bit) {
            int n = snprintf(out + pos, out_len - pos, "%s%s", pos ? " " : "", tbl[i].tag);
            if (n > 0 && pos + (size_t)n < out_len) pos += (size_t)n;
        }
    }
    if (pos == 0) {
        snprintf(out, out_len, "-");
    }
}

static bool adv_ltv_cb(uint8_t type, const uint8_t *data, uint8_t data_len, void *user_data)
{
    adv_parse_t *p = (adv_parse_t *)user_data;
    if (type == AD_TYPE_NAME_COMPLETE || (type == AD_TYPE_NAME_SHORT && p->name[0] == '\0')) {
        size_t n = (data_len < sizeof(p->name) - 1u) ? (size_t)data_len : (sizeof(p->name) - 1u);
        memcpy(p->name, data, n);
        p->name[n] = '\0';
    } else if (type == AD_TYPE_SVC_DATA16 && data_len >= 2u) {
        const uint16_t uuid = get_le16(data);
        mark_lea_uuid16(p, uuid);
        if (uuid == ESP_BLE_AUDIO_UUID_ASCS_VAL && data_len >= 7u) {
            p->contexts = get_le32(data + 3);
        }
    } else if ((type == AD_TYPE_UUID16_SOME || type == AD_TYPE_UUID16_COMPLETE) && data_len >= 2u) {
        for (uint8_t off = 0; off + 2u <= data_len; off += 2u) {
            mark_lea_uuid16(p, get_le16(data + off));
        }
    } else if (type == AD_TYPE_RSI && data_len >= 6u) {
        p->lea_flags |= BLE_LEA_FLAG_RSI;
        p->has_rsi = true;
        memcpy(p->rsi, data, 6u);
    }
    return true;
}

static void handle_ext_scan_recv(esp_ble_audio_gap_app_event_t *ev)
{
    if (!s_st.scanning) {
        return;
    }
    if ((ev->ext_scan_recv.event_type & ADV_PROP_CONNECTABLE) == 0u) {
        return;
    }

    adv_parse_t parsed;
    memset(&parsed, 0, sizeof(parsed));
    if (ev->ext_scan_recv.data != NULL && ev->ext_scan_recv.data_len > 0u) {
        (void)esp_ble_audio_data_parse(ev->ext_scan_recv.data, ev->ext_scan_recv.data_len,
                                       adv_ltv_cb, &parsed);
    }

    uint8_t msb[6];
    addr_rev6(msb, ev->ext_scan_recv.addr.val);

    bool is_new = false;
    bool updated = false;
    uint8_t merged_flags = 0u;
    uint32_t merged_ctx = 0u;
    char merged_name[40] = { 0 };
    portENTER_CRITICAL(&s_mux);
    int slot = -1;
    for (size_t i = 0; i < s_scan_cnt; i++) {
        if (memcmp(s_scan_devs[i].addr_msb, msb, 6u) == 0) {
            slot = (int)i;
            break;
        }
    }
    if (slot < 0) {
        if (parsed.lea_flags == 0u) {
            portEXIT_CRITICAL(&s_mux);
            return;
        }
        if (s_scan_cnt < BLE_AUDIO_MAX_SCAN_DEVS) {
            slot = (int)s_scan_cnt++;
            memset(&s_scan_devs[slot], 0, sizeof(s_scan_devs[slot]));
            is_new = true;
        }
    }
    if (slot >= 0) {
        const uint8_t prev_flags = s_scan_devs[slot].lea_flags;
        memcpy(s_scan_devs[slot].addr_msb, msb, 6u);
        memcpy(s_scan_devs[slot].addr_lsb, ev->ext_scan_recv.addr.val, 6u);
        s_scan_devs[slot].addr_type = ev->ext_scan_recv.addr.type;
        s_scan_devs[slot].rssi = ev->ext_scan_recv.rssi;
        if (parsed.ascs_found) s_scan_devs[slot].has_ascs = true;
        if (parsed.has_rsi) {
            s_scan_devs[slot].has_rsi = true;
            memcpy(s_scan_devs[slot].rsi, parsed.rsi, 6u);
        }
        s_scan_devs[slot].lea_flags |= parsed.lea_flags;
        if (parsed.contexts != 0u) s_scan_devs[slot].audio_contexts = parsed.contexts;
        if (parsed.name[0] != '\0') {
            if (s_scan_devs[slot].name[0] == '\0') {
                updated = true;
            }
            strlcpy(s_scan_devs[slot].name, parsed.name, sizeof(s_scan_devs[slot].name));
        }
        if (s_scan_devs[slot].lea_flags != prev_flags) {
            updated = true;
        }
        merged_flags = s_scan_devs[slot].lea_flags;
        merged_ctx = s_scan_devs[slot].audio_contexts;
        strlcpy(merged_name, s_scan_devs[slot].name, sizeof(merged_name));
    }
    portEXIT_CRITICAL(&s_mux);

    if (slot >= 0 && (is_new || updated)) {
        char fbuf[48];
        bt_le_audio_tx_format_lea_flags(merged_flags, fbuf, sizeof(fbuf));
        ble_cli_log("[BLE-SCAN] #%d %02X:%02X:%02X:%02X:%02X:%02X (type=%u) rssi=%d [%s] ctx=0x%04lx \"%s\"",
                    slot, msb[0], msb[1], msb[2], msb[3], msb[4], msb[5],
                    (unsigned)ev->ext_scan_recv.addr.type,
                    (int)ev->ext_scan_recv.rssi,
                    fbuf,
                    (unsigned long)merged_ctx,
                    merged_name[0] ? merged_name : "(unnamed)");
    }

    if (s_dual_mode_scanning && slot >= 0) {
        bool hit = (memcmp(msb, s_dual_target_bda, 6u) == 0);
        if (!hit && s_dual_target_name[0] != '\0' && merged_name[0] != '\0' &&
            strcasecmp(merged_name, s_dual_target_name) == 0) {
            hit = true;
        }
        if (!hit && (merged_flags & BLE_LEA_FLAG_ASCS) &&
            memcmp(msb, s_dual_target_bda, 3u) == 0) {
            hit = true;
        }
        if (hit) {
            const uint8_t hit_type = ev->ext_scan_recv.addr.type;
            s_dual_mode_scanning = false;
            s_st.scanning = false;
            if (s_mate_timer != NULL) (void)esp_timer_stop(s_mate_timer);
            (void)esp_ble_gap_stop_ext_scan();
            ble_cli_log("[BLE] Dual-mode scan hit: %02X:%02X:%02X:%02X:%02X:%02X (type=%u) \"%s\"",
                        msb[0], msb[1], msb[2], msb[3], msb[4], msb[5],
                        (unsigned)hit_type, merged_name[0] ? merged_name : s_dual_target_name);
            reset_peer_slot(0);
            reset_peer_slot(1);
            s_mate_scan_tried = false;
            s_mate_scanning = false;
            s_cis1_retry_cnt = 0;
            memcpy(s_peers[0].bda_msb, msb, 6u);
            s_peers[0].addr_type = hit_type;
            strlcpy(s_peers[0].name, merged_name[0] ? merged_name : s_dual_target_name, sizeof(s_peers[0].name));
            sync_status_from_peers();
            s_auto_start_stream = true;
            s_st.state = BLE_AUDIO_STATE_CONNECTING;
            if (open_ble_acl_for_peer(0) != ESP_OK) {
                s_st.state = BLE_AUDIO_STATE_IDLE;
                reset_peer_slot(0);
                sync_status_from_peers();
                bt_a2dp_mgr_restore_scan_mode();
            } else if (s_conn_timer != NULL) {
                (void)esp_timer_stop(s_conn_timer);
                (void)esp_timer_start_once(s_conn_timer, 10ULL * 1000000ULL);
            }
            return;
        }
    }

    if (s_mate_scanning && slot >= 0) {
        uint8_t dummy_addr[6];
        uint8_t dummy_type = 0;
        char dummy_name[40];
        if (find_tws_mate_in_scan_cache(dummy_addr, &dummy_type, dummy_name, NULL)) {
            s_mate_scanning = false;
            s_st.scanning = false;
            if (s_mate_timer != NULL) (void)esp_timer_stop(s_mate_timer);
            (void)esp_ble_gap_stop_ext_scan();
            start_connect_mate_or_fallback();
        }
    }
}

static void maybe_start_bap_discover(int pidx)
{
    if (pidx < 0 || pidx >= (int)MAX_BLE_PEERS) return;
    ble_peer_t *p = &s_peers[pidx];
    if (!p->connected || p->conn_handle == CONN_HANDLE_INVALID) return;
    if (!p->sec_done || !p->mtu_done || !p->disc_done) return;
    if (p->bap_disc_started || p->bap_disc_done) return;

    p->bap_disc_started = true;
    if (pidx == 0) {
        s_st.state = BLE_AUDIO_STATE_DISCOVERING;
    }
    esp_err_t err = esp_ble_audio_bap_unicast_client_discover(p->conn_handle, ESP_BLE_AUDIO_DIR_SINK);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[Peer #%d] bap_unicast_client_discover(SNK) failed: %d", pidx, (int)err);
        p->bap_disc_done = true;
        if (pidx == 1 && s_peers[0].connected && s_peers[0].ep_cnt > 0u && s_auto_start_stream) {
            start_stream_configuration();
        } else if (pidx == 0) {
            s_st.state = BLE_AUDIO_STATE_READY;
        }
    }
}

static void iso_gap_app_cb(esp_ble_audio_gap_app_event_t *ev)
{
    switch (ev->type) {
    case ESP_BLE_AUDIO_GAP_EVENT_EXT_SCAN_RECV:
        handle_ext_scan_recv(ev);
        break;

    case ESP_BLE_AUDIO_GAP_EVENT_ACL_CONNECT: {
        uint8_t bda_msb[6];
        addr_rev6(bda_msb, ev->acl_connect.dst.val);
        int pidx = find_peer_by_bda(bda_msb);
        if (pidx < 0) {
            pidx = (!s_peers[0].connected && !s_peers[0].connecting) ? 0 :
                   ((!s_peers[1].connected && !s_peers[1].connecting) ? 1 : 0);
        }

        if (pidx == 0 && s_conn_timer != NULL) (void)esp_timer_stop(s_conn_timer);
        if (pidx == 1 && s_mate_timer != NULL) (void)esp_timer_stop(s_mate_timer);
        if (s_disc_cleanup_timer != NULL) (void)esp_timer_stop(s_disc_cleanup_timer);
        s_deferred_stream_reset = false;

        if (ev->acl_connect.status != 0) {
            ESP_LOGE(TAG, "Peer #%d BLE ACL connect failed: status=%d", pidx, (int)ev->acl_connect.status);
            ble_cli_log("[BLE] Peer #%d connect failed (status=%d)", pidx, (int)ev->acl_connect.status);
            reset_peer_slot(pidx);
            sync_status_from_peers();
            if (pidx == 1 && s_peers[0].connected && s_peers[0].ep_cnt > 0u && s_auto_start_stream) {
                ble_cli_log("[BLE] TWS mate failed -> falling back to 1-CIS mono-bud");
                start_stream_configuration();
            } else if (!any_peer_connected()) {
                s_st.state = BLE_AUDIO_STATE_IDLE;
                bt_a2dp_mgr_restore_scan_mode();
            }
            return;
        }

        ble_peer_t *p = &s_peers[pidx];
        p->connecting       = false;
        p->connected        = true;
        p->conn_handle      = ev->acl_connect.conn_handle;
        memcpy(p->bda_msb, bda_msb, 6u);
        p->addr_type        = ev->acl_connect.dst.type;
        p->sec_done         = false;
        p->mtu_done         = false;
        p->disc_done        = false;
        p->bap_disc_started = false;
        p->bap_disc_done    = false;
        p->csip_done        = false;
        p->has_sirk         = false;
        p->snk_loc          = 0u;
        p->ep_cnt           = 0u;
        p->eps[0]           = NULL;
        p->eps[1]           = NULL;
        if (pidx == 0) {
            reset_streams_keep_eps(true);
            s_st.state = BLE_AUDIO_STATE_CONNECTING;
        }
        sync_status_from_peers();

        ble_cli_log("[BLE] Peer #%d Connected: %02X:%02X:%02X:%02X:%02X:%02X (hdl=%u)",
                    pidx,
                    p->bda_msb[0], p->bda_msb[1], p->bda_msb[2],
                    p->bda_msb[3], p->bda_msb[4], p->bda_msb[5],
                    (unsigned)p->conn_handle);
        (void)esp_ble_set_encryption(p->bda_msb, ESP_BLE_SEC_ENCRYPT_NO_MITM);
        break;
    }

    case ESP_BLE_AUDIO_GAP_EVENT_ACL_DISCONNECT: {
        const uint16_t hdl = ev->acl_disconnect.conn_handle;
        const int pidx = find_peer_by_hdl(hdl);
        ESP_LOGI(TAG, "BLE ACL disconnected: peer=#%d hdl=%u reason=0x%02x",
                 pidx, (unsigned)hdl, (unsigned)ev->acl_disconnect.reason);
        ble_cli_log("[BLE] Peer #%d Disconnected (hdl=%u, reason=0x%02x)",
                    pidx, (unsigned)hdl, (unsigned)ev->acl_disconnect.reason);

        if (pidx == 0 && s_conn_timer != NULL) (void)esp_timer_stop(s_conn_timer);
        if (pidx == 1 && s_mate_timer != NULL) (void)esp_timer_stop(s_mate_timer);

        stop_iso_encoder();
        for (size_t i = 0; i < MAX_SNK_STREAMS; i++) {
            if (pidx < 0 || s_sinks[i].peer_idx == (uint8_t)pidx) {
                s_sinks[i].started = false;
            }
        }
        if (pidx >= 0) {
            reset_peer_slot(pidx);
        } else {
            reset_peer_slot(0);
            reset_peer_slot(1);
        }
        s_tws_stereo = false;
        s_waiting_csip = false;

        if (!any_peer_connected()) {
            s_releasing = false;
            s_pending_reconfig = false;
            s_release_expected = 0;
            s_release_done = 0;
            s_mono_peer = false;
            s_st.active_cis_count = 0;
            s_st.state = BLE_AUDIO_STATE_IDLE;
            sync_status_from_peers();
            bt_a2dp_mgr_restore_scan_mode();
            /* Defer stream memset/group_delete by 150 ms so Bluedroid finishes unicast_client_disconnected safely */
            s_deferred_stream_reset = true;
            if (s_disc_cleanup_timer != NULL) {
                (void)esp_timer_stop(s_disc_cleanup_timer);
                (void)esp_timer_start_once(s_disc_cleanup_timer, 150000ULL);
            }
        } else {
            /* One bud disconnected while the other remains connected */
            sync_status_from_peers();
            s_st.state = BLE_AUDIO_STATE_READY;
        }
        break;
    }

    case ESP_BLE_AUDIO_GAP_EVENT_SECURITY_CHANGE: {
        const int pidx = find_peer_by_hdl(ev->security_change.conn_handle);
        if (pidx < 0) return;
        if (ev->security_change.status != 0) {
            ESP_LOGW(TAG, "[Peer #%d] BLE security failed (status=%u), clearing stale bond",
                     pidx, (unsigned)ev->security_change.status);
            (void)esp_ble_remove_bond_device(s_peers[pidx].bda_msb);
            (void)esp_ble_gap_disconnect(s_peers[pidx].bda_msb);
            return;
        }
        ESP_LOGI(TAG, "[Peer #%d] BLE encrypted: hdl=%u lvl=%u bonded=%u",
                 pidx, (unsigned)ev->security_change.conn_handle,
                 (unsigned)ev->security_change.sec_level,
                 (unsigned)ev->security_change.bonded);
        s_peers[pidx].sec_done = true;
        maybe_start_bap_discover(pidx);
        break;
    }

    default:
        break;
    }
}

static void iso_gatt_app_cb(esp_ble_audio_gatt_app_event_t *ev)
{
    switch (ev->type) {
    case ESP_BLE_AUDIO_GATT_EVENT_GATT_MTU_CHANGE: {
        const int pidx = find_peer_by_hdl(ev->gatt_mtu_change.conn_handle);
        if (pidx < 0) return;
        ESP_LOGI(TAG, "[Peer #%d] ATT MTU=%u", pidx, (unsigned)ev->gatt_mtu_change.mtu);
        if (ev->gatt_mtu_change.mtu >= ESP_BLE_AUDIO_ATT_MTU_MIN) {
            s_peers[pidx].mtu_done = true;
            (void)esp_ble_audio_gattc_disc_start(ev->gatt_mtu_change.conn_handle);
            maybe_start_bap_discover(pidx);
        }
        break;
    }

    case ESP_BLE_AUDIO_GATT_EVENT_GATTC_DISC_CMPL: {
        const int pidx = find_peer_by_hdl(ev->gattc_disc_cmpl.conn_handle);
        if (pidx < 0) return;
        ESP_LOGI(TAG, "[Peer #%d] GATT discovery complete: status=%u",
                 pidx, (unsigned)ev->gattc_disc_cmpl.status);
        if (ev->gattc_disc_cmpl.status == 0) {
            s_peers[pidx].disc_done = true;
            maybe_start_bap_discover(pidx);
        }
        break;
    }

    default:
        break;
    }
}

static void ble_gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_SET_EXT_SCAN_PARAMS_COMPLETE_EVT:
        if (param->set_ext_scan_params.status == ESP_BT_STATUS_SUCCESS && s_st.scanning) {
            (void)esp_ble_gap_start_ext_scan(0, 0);
        }
        break;
    case ESP_GAP_BLE_EXT_SCAN_START_COMPLETE_EVT:
        if (param->ext_scan_start.status != ESP_BT_STATUS_SUCCESS) {
            s_st.scanning = false;
            if (!any_peer_connected()) s_st.state = BLE_AUDIO_STATE_IDLE;
        }
        break;
    case ESP_GAP_BLE_EXT_SCAN_STOP_COMPLETE_EVT:
        s_st.scanning = false;
        if (!any_peer_connected() && s_st.state == BLE_AUDIO_STATE_SCANNING) {
            s_st.state = BLE_AUDIO_STATE_IDLE;
        }
        ble_cli_log("[BLE] Scan stopped (%u ASCS device(s) cached; run 'ble list' or 'ble connect 0')",
                    (unsigned)s_scan_cnt);
        break;
    case ESP_GAP_BLE_SEC_REQ_EVT:
        (void)esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;
    case ESP_GAP_BLE_NC_REQ_EVT:
        (void)esp_ble_confirm_reply(param->ble_security.ble_req.bd_addr, true);
        break;
    case ESP_GAP_BLE_KEY_EVT:
        ESP_LOGI(TAG, "BLE key exchanged/derived: type=0x%02x",
                 (unsigned)param->ble_security.ble_key.key_type);
        break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT:
        ESP_LOGI(TAG, "BLE auth_cmpl: peer=%02X:%02X:%02X:%02X:%02X:%02X ok=%d auth=0x%02x fail=0x%02x",
                 param->ble_security.auth_cmpl.bd_addr[0], param->ble_security.auth_cmpl.bd_addr[1],
                 param->ble_security.auth_cmpl.bd_addr[2], param->ble_security.auth_cmpl.bd_addr[3],
                 param->ble_security.auth_cmpl.bd_addr[4], param->ble_security.auth_cmpl.bd_addr[5],
                 param->ble_security.auth_cmpl.success ? 1 : 0,
                 (unsigned)param->ble_security.auth_cmpl.auth_mode,
                 (unsigned)param->ble_security.auth_cmpl.fail_reason);
        esp_ble_audio_gap_app_post_event(event, param);
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ble_cli_log("[BLE] Conn params: status=%d int=%u (%.2f ms) lat=%u tout=%u",
                    (int)param->update_conn_params.status,
                    (unsigned)param->update_conn_params.conn_int,
                    (double)param->update_conn_params.conn_int * 1.25,
                    (unsigned)param->update_conn_params.latency,
                    (unsigned)param->update_conn_params.timeout);
        break;
    default:
        break;
    }
}

static void scan_timeout_cb(void *arg)
{
    (void)arg;
    (void)bt_le_audio_tx_scan_stop();
}

static void conn_timeout_cb(void *arg)
{
    (void)arg;
    if (!s_peers[0].connected && s_peers[0].connecting) {
        s_auto_start_stream = false;
        s_mate_queued = false;
        (void)esp_ble_gap_disconnect(s_peers[0].bda_msb);
        reset_peer_slot(0);
        s_st.state = BLE_AUDIO_STATE_IDLE;
        sync_status_from_peers();
        bt_a2dp_mgr_restore_scan_mode();
        ble_cli_log("[BLE] Connect timeout (10 s) -> IDLE (Classic BT connectable restored)");
    }
}

static void mate_timeout_cb(void *arg)
{
    (void)arg;
    if (s_dual_mode_scanning) {
        s_dual_mode_scanning = false;
        s_st.scanning = false;
        (void)esp_ble_gap_stop_ext_scan();
        ble_cli_log("[BLE] Dual-mode scan timeout (2.5 s) -> fallback direct CTKD-public connect...");
        reset_peer_slot(0);
        reset_peer_slot(1);
        s_mate_scan_tried = false;
        s_mate_scanning = false;
        s_cis1_retry_cnt = 0;
        memcpy(s_peers[0].bda_msb, s_dual_target_bda, 6u);
        s_peers[0].addr_type = BLE_ADDR_TYPE_PUBLIC;
        strlcpy(s_peers[0].name, s_dual_target_name, sizeof(s_peers[0].name));
        sync_status_from_peers();
        s_auto_start_stream = true;
        s_st.state = BLE_AUDIO_STATE_CONNECTING;
        if (open_ble_acl_for_peer(0) != ESP_OK) {
            s_st.state = BLE_AUDIO_STATE_IDLE;
            reset_peer_slot(0);
            sync_status_from_peers();
            bt_a2dp_mgr_restore_scan_mode();
        } else if (s_conn_timer != NULL) {
            (void)esp_timer_stop(s_conn_timer);
            (void)esp_timer_start_once(s_conn_timer, 10ULL * 1000000ULL);
        }
        return;
    }
    if (s_mate_scanning) {
        s_mate_scanning = false;
        s_st.scanning = false;
        (void)esp_ble_gap_stop_ext_scan();
        ble_cli_log("[BLE] TWS mate auto-scan timeout (3 s) -> starting 1-CIS mono-bud");
        if (s_peers[0].connected && s_peers[0].ep_cnt > 0u && s_auto_start_stream) {
            start_stream_configuration();
        }
        return;
    }
    if (s_waiting_csip) {
        s_waiting_csip = false;
        ble_cli_log("[BLE] CSIS discover timeout -> trying OUI/cache mate fallback");
        start_connect_mate_or_fallback();
        return;
    }
    if (s_peers[1].connecting && !s_peers[1].connected) {
        (void)esp_ble_gap_disconnect(s_peers[1].bda_msb);
        reset_peer_slot(1);
        sync_status_from_peers();
        ble_cli_log("[BLE] TWS mate timeout (7 s) -> falling back to 1-CIS mono-bud");
        if (s_peers[0].connected && s_peers[0].ep_cnt > 0u && s_auto_start_stream) {
            start_stream_configuration();
        }
    }
}

static void cis_retry_timer_cb(void *arg)
{
    (void)arg;
    if (!s_enc_run && s_peers[0].connected && s_target_cis_cnt == 2u &&
        s_sinks[0].started && s_sinks[1].configured == ASCS_RSP_OK &&
        s_sinks[1].enabled == ASCS_RSP_OK && s_sinks[1].connected == ASCS_RSP_NONE) {
        esp_err_t err = esp_ble_audio_bap_stream_connect(&s_sinks[1].stream);
        if (err == ESP_OK) {
            s_sinks[1].connected = ASCS_RSP_CONNECTING;
            ESP_LOGI(TAG, "[SNK #1 p%u] Retrying CIS connect...", (unsigned)s_sinks[1].peer_idx);
            return;
        }
        ESP_LOGW(TAG, "CIS #1 retry connect failed (%d) -> falling back to 1-CIS mono", (int)err);
        s_tws_stereo = false;
        s_mono_peer = true;
        s_target_cis_cnt = 1u;
        s_st.active_cis_count = 1u;
        sync_status_from_peers();
        maybe_start_iso_encoder();
    }
}

#if CONFIG_BT_VCP_VOL_CTLR
static int find_peer_by_vcp(const esp_ble_audio_vcp_vol_ctlr_t *vc)
{
    if (vc == NULL) return -1;
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if (s_peers[i].connected && s_peers[i].vcp_ctlr == vc) {
            return i;
        }
    }
    return -1;
}

static void vcp_discover_cb(struct bt_vcp_vol_ctlr *vol_ctlr, int err,
                            uint8_t vocs_count, uint8_t aics_count)
{
    (void)vocs_count; (void)aics_count;
    int pidx = find_peer_by_vcp(vol_ctlr);
    if (pidx < 0) return;
    if (err != 0) {
        ESP_LOGW(TAG, "[Peer #%d] VCP discover failed: err=%d", pidx, err);
        s_peers[pidx].vcp_ready = false;
        return;
    }
    s_peers[pidx].vcp_ready = true;
    sync_status_from_peers();
    ESP_LOGI(TAG, "[Peer #%d] VCP Volume Controller ready", pidx);
    ble_cli_log("[BLE-VCP] Peer #%d Volume Control ready -> 0 dB passthrough + Windows FU2 sync", pidx);

    /* Ensure dongle software PCM volume stays at 0 dB unity while remote VCP owns volume */
    const audio_volume_state_t unity = { .mute = false, .volume_q8_8_db = 0 };
    audio_encoder_pipeline_set_usb_volume(&unity);
    (void)esp_ble_audio_vcp_vol_ctlr_read_state(vol_ctlr);
}

static void vcp_state_cb(struct bt_vcp_vol_ctlr *vol_ctlr, int err, uint8_t volume, uint8_t mute)
{
    if (err != 0) return;
    int pidx = find_peer_by_vcp(vol_ctlr);
    if (pidx < 0) return;
    s_peers[pidx].vcp_vol = volume;
    s_peers[pidx].vcp_mute = (mute != 0u);
    s_st.vcp_active = true;
    s_st.vcp_vol = volume;
    s_st.vcp_mute = (mute != 0u);

    const int64_t now = esp_timer_get_time();
    if ((now - s_vcp_last_tx_us) < 400000LL &&
        volume == s_vcp_last_tx_vol && ((mute != 0u) == s_vcp_last_tx_mute)) {
        return; /* Echo of our own Windows -> VCP write */
    }

    /* Mirror earbud-initiated volume change to the mate bud in TWS mode */
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if (i != pidx && s_peers[i].connected && s_peers[i].vcp_ready && s_peers[i].vcp_ctlr != NULL) {
            if (s_peers[i].vcp_vol != volume) {
                (void)esp_ble_audio_vcp_vol_ctlr_set_vol(s_peers[i].vcp_ctlr, volume);
            }
            if (s_peers[i].vcp_mute != (mute != 0u)) {
                if (mute != 0u) (void)esp_ble_audio_vcp_vol_ctlr_mute(s_peers[i].vcp_ctlr);
                else            (void)esp_ble_audio_vcp_vol_ctlr_unmute(s_peers[i].vcp_ctlr);
            }
        }
    }

    /* Map VCS 0..255 -> AVRCP 0..127 -> Q8.8 dB and push to Windows FU2 slider */
    uint8_t v127 = (uint8_t)(((uint32_t)volume * 127u + 127u) / 255u);
    if (v127 > 127u) v127 = 127u;
    const int16_t q8 = bt_a2dp_avrc_vol_to_q8(v127);
    uac2_device_notify_play_volume(q8, mute != 0u);
    ble_cli_log("[BLE-VCP] Peer #%d vol=%u/255 mute=%u (%.1f dB) -> synced to Windows FU2",
                pidx, (unsigned)volume, (unsigned)mute, (double)q8 / 256.0);
}

static esp_ble_audio_vcp_vol_ctlr_cb_t s_vcp_cbs = {
    .discover = vcp_discover_cb,
    .state    = vcp_state_cb,
};

/* ---- BLE GATT Battery Service (BAS 0x180F / Battery Level 0x2A19) ---- */
static const struct bt_uuid_16 s_bas_char_uuid = BT_UUID_INIT_16(0x2A19u);

static uint8_t bas_read_cb(struct bt_conn *conn, uint8_t err,
                           struct bt_gatt_read_params *params,
                           const void *data, uint16_t length)
{
    (void)conn;
    if (err == 0 && data != NULL && length >= 1u) {
        uint8_t pct = ((const uint8_t *)data)[0];
        if (pct <= 100u) {
            for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
                if (&s_peers[i].bas_read_params == params) {
                    s_peers[i].battery_pct = pct;
                    sync_status_from_peers();
                    ESP_LOGI(TAG, "[Peer #%d] GATT BAS battery = %u%%", i, (unsigned)pct);
                    ble_cli_log("[BLE-BAS] Peer #%d battery: %u%%", i, (unsigned)pct);
                    break;
                }
            }
        }
    }
    return BT_GATT_ITER_STOP;
}

static uint8_t bas_disc_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                           struct bt_gatt_discover_params *params)
{
    if (attr == NULL || conn == NULL) {
        return BT_GATT_ITER_STOP;
    }
    const struct bt_gatt_chrc *chrc = (const struct bt_gatt_chrc *)attr->user_data;
    if (chrc == NULL || chrc->value_handle == 0u) {
        return BT_GATT_ITER_CONTINUE;
    }
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if (&s_peers[i].bas_disc_params == params) {
            s_peers[i].bas_val_hdl = chrc->value_handle;
            memset(&s_peers[i].bas_read_params, 0, sizeof(s_peers[i].bas_read_params));
            s_peers[i].bas_read_params.func = bas_read_cb;
            s_peers[i].bas_read_params.handle_count = 1u;
            s_peers[i].bas_read_params.single.handle = chrc->value_handle;
            s_peers[i].bas_read_params.single.offset = 0u;
            (void)bt_gatt_read(conn, &s_peers[i].bas_read_params);
            break;
        }
    }
    return BT_GATT_ITER_STOP;
}

static void start_bas_battery_read(int pidx)
{
    if (pidx < 0 || pidx >= (int)MAX_BLE_PEERS) return;
    if (!s_peers[pidx].connected || s_peers[pidx].conn_handle == CONN_HANDLE_INVALID) return;
    if (s_peers[pidx].bas_disc_started) return;
    struct bt_conn *conn = bt_le_acl_conn_find(s_peers[pidx].conn_handle);
    if (conn == NULL) return;

    s_peers[pidx].bas_disc_started = true;
    memset(&s_peers[pidx].bas_disc_params, 0, sizeof(s_peers[pidx].bas_disc_params));
    s_peers[pidx].bas_disc_params.uuid         = &s_bas_char_uuid.uuid;
    s_peers[pidx].bas_disc_params.func         = bas_disc_cb;
    s_peers[pidx].bas_disc_params.start_handle = 0x0001u;
    s_peers[pidx].bas_disc_params.end_handle   = 0xFFFFu;
    s_peers[pidx].bas_disc_params.type         = BT_GATT_DISCOVER_CHARACTERISTIC;
    (void)bt_gatt_discover(conn, &s_peers[pidx].bas_disc_params);
}

static void vcp_disc_timer_cb(void *arg)
{
    (void)arg;
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if (s_peers[i].connected && s_peers[i].conn_handle != CONN_HANDLE_INVALID &&
            !s_peers[i].vcp_disc_started && !s_peers[i].vcp_ready) {
            s_peers[i].vcp_disc_started = true;
            esp_err_t err = esp_ble_audio_vcp_vol_ctlr_discover(s_peers[i].conn_handle, &s_peers[i].vcp_ctlr);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "[Peer #%d] VCP discover start failed: %d", i, (int)err);
            }
        }
        start_bas_battery_read(i);
    }
}
#endif

static void disc_cleanup_timer_cb(void *arg)
{
    (void)arg;
    if (s_deferred_stream_reset && !any_peer_connected()) {
        s_deferred_stream_reset = false;
        reset_streams_keep_eps(true);
    }
}

static esp_err_t open_ble_acl_for_peer(int pidx)
{
    const esp_gatt_if_t gattc_if = esp_ble_audio_bluedroid_get_gattc_if();
    if (gattc_if == ESP_GATT_IF_NONE) {
        ESP_LOGE(TAG, "BLE Audio GATTC interface not registered");
        return ESP_ERR_INVALID_STATE;
    }

    /* Keep BLE controller Resolving List (max 5 on S31) from overflowing */
    {
        int le_cnt = esp_ble_get_bond_device_num();
        if (le_cnt >= 5) {
            esp_ble_bond_dev_t *ll = calloc((size_t)le_cnt, sizeof(esp_ble_bond_dev_t));
            if (ll && esp_ble_get_bond_device_list(&le_cnt, ll) == ESP_OK) {
                bool known = false;
                for (int i = 0; i < le_cnt; i++) {
                    if (memcmp(ll[i].bd_addr, s_peers[pidx].bda_msb, 6u) == 0) {
                        known = true;
                        break;
                    }
                }
                if (!known && le_cnt > 0) {
                    /* Evict oldest unrelated bond so new headset RPA/IRK fits in LL Resolving List */
                    for (int i = le_cnt - 1; i >= 0; i--) {
                        if (memcmp(ll[i].bd_addr, s_peers[0].bda_msb, 6u) != 0 &&
                            memcmp(ll[i].bd_addr, s_peers[1].bda_msb, 6u) != 0) {
                            (void)esp_ble_remove_bond_device(ll[i].bd_addr);
                            break;
                        }
                    }
                }
            }
            free(ll);
        }
    }

    /* Fast & universally compatible BLE connection parameters (15..20 ms):
     *   - 3-4x faster GATT/BAP discovery than default 60 ms
     *   - Safe >= 15 ms floor avoids QCC3095 / Buds 8 Pro LL/ISO scheduling collisions */
    const esp_ble_gap_conn_params_t conn_params = {
        .scan_interval       = 32,
        .scan_window         = 28,
        .interval_min        = 12,   /* 15.0 ms (safe for QCC3095 + Buds 8 Pro + Buds 5 Pro) */
        .interval_max        = 16,   /* 20.0 ms */
        .latency             = 0,
        .supervision_timeout = 500,  /* 5 s */
        .min_ce_len          = 0xFFFF,
        .max_ce_len          = 0xFFFF,
    };
    esp_err_t err = esp_ble_gap_prefer_ext_connect_params_set(
        s_peers[pidx].bda_msb, ESP_BLE_GAP_PHY_1M_PREF_MASK, &conn_params, NULL, NULL);
    if (err != ESP_OK) {
        return err;
    }

    s_peers[pidx].connecting = true;
    err = esp_ble_gattc_aux_open(gattc_if, s_peers[pidx].bda_msb,
                                 (esp_ble_addr_type_t)s_peers[pidx].addr_type, true);
    if (err != ESP_OK) {
        s_peers[pidx].connecting = false;
    }
    return err;
}

/* ---------------- Public API ---------------- */

esp_err_t bt_le_audio_tx_init(void)
{
    if (s_st.initialized) {
        return ESP_OK;
    }

    memset(&s_st, 0, sizeof(s_st));
    tws_pairs_load_nvs();
    reset_peer_slot(0);
    reset_peer_slot(1);
    s_mate_scan_tried = false;
    s_mate_scanning = false;
    s_cis1_retry_cnt = 0;
    s_st.conn_handle       = CONN_HANDLE_INVALID;
    s_st.peer2_conn_handle = CONN_HANDLE_INVALID;
    s_st.peer_battery_pct  = 0xFFu;
    s_st.pref_codec        = BLE_AUDIO_CODEC_LC3;
    s_st.pref_rate_hz      = 48000u;
    s_st.pref_frame_us     = 10000u;
    s_st.pref_bitrate_bps  = 192000u;

    esp_err_t err = esp_ble_gap_register_callback(ble_gap_cb);
    if (err != ESP_OK) return err;

    esp_ble_audio_init_info_t info = {
        .gap_cb  = iso_gap_app_cb,
        .gatt_cb = iso_gatt_app_cb,
    };
    err = esp_ble_audio_common_init(&info);
    if (err != ESP_OK) return err;

    for (size_t i = 0; i < MAX_SNK_STREAMS; i++) {
        s_sinks[i].stream.ops = &s_stream_ops;
    }
    reset_streams_keep_eps(true);

    err = esp_ble_audio_bap_unicast_client_register_cb(&s_uc_cbs);
    if (err != ESP_OK) return err;

#if CONFIG_BT_CSIP_SET_COORDINATOR
    err = esp_ble_audio_csip_set_coordinator_register_cb(&s_csip_cb);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "csip_set_coordinator_register_cb failed: %s", esp_err_to_name(err));
    }
#endif
#if CONFIG_BT_VCP_VOL_CTLR
    err = esp_ble_audio_vcp_vol_ctlr_cb_register(&s_vcp_cbs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "vcp_vol_ctlr_cb_register failed: %s", esp_err_to_name(err));
    }
#endif

    err = esp_ble_audio_common_start(NULL);
    if (err != ESP_OK) return err;

    (void)esp_ble_gap_set_device_name(LOCAL_BLE_NAME);

    const esp_timer_create_args_t st_args = { .callback = scan_timeout_cb, .name = "ble_scan_tmo" };
    (void)esp_timer_create(&st_args, &s_scan_timer);
    const esp_timer_create_args_t ct_args = { .callback = conn_timeout_cb, .name = "ble_conn_tmo" };
    (void)esp_timer_create(&ct_args, &s_conn_timer);
    const esp_timer_create_args_t mt_args = { .callback = mate_timeout_cb, .name = "ble_mate_tmo" };
    (void)esp_timer_create(&mt_args, &s_mate_timer);
    const esp_timer_create_args_t dc_args = { .callback = disc_cleanup_timer_cb, .name = "ble_disc_cln" };
    (void)esp_timer_create(&dc_args, &s_disc_cleanup_timer);
    const esp_timer_create_args_t cr_args = { .callback = cis_retry_timer_cb, .name = "ble_cis_rty" };
    (void)esp_timer_create(&cr_args, &s_cis_retry_timer);
#if CONFIG_BT_VCP_VOL_CTLR
    const esp_timer_create_args_t vd_args = { .callback = vcp_disc_timer_cb, .name = "ble_vcp_disc" };
    (void)esp_timer_create(&vd_args, &s_vcp_disc_timer);
#endif

    s_st.initialized = true;
    ESP_LOGI(TAG, "BLE Audio BAP Unicast Client ready (LC3 + LC3plus-HR + TWS Dual-ACL CSIP)");
    return ESP_OK;
}

esp_err_t bt_le_audio_tx_scan_start(uint8_t duration_sec)
{
    if (!s_st.initialized || any_peer_connected()) {
        return ESP_ERR_INVALID_STATE;
    }

    portENTER_CRITICAL(&s_mux);
    s_scan_cnt = 0;
    portEXIT_CRITICAL(&s_mux);

    static esp_ble_ext_scan_params_t scan_params = {
        .own_addr_type  = BLE_ADDR_TYPE_PUBLIC,
        .filter_policy  = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
        .cfg_mask       = ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK,
        .uncoded_cfg    = {
            .scan_type     = BLE_SCAN_TYPE_ACTIVE,
            .scan_interval = 160,
            .scan_window   = 80,
        },
    };

    s_st.scanning = true;
    s_st.state = BLE_AUDIO_STATE_SCANNING;
    esp_err_t err = esp_ble_gap_set_ext_scan_params(&scan_params);
    if (err != ESP_OK) {
        s_st.scanning = false;
        s_st.state = BLE_AUDIO_STATE_IDLE;
        return err;
    }

    if (s_scan_timer != NULL && duration_sec > 0u) {
        (void)esp_timer_stop(s_scan_timer);
        (void)esp_timer_start_once(s_scan_timer, (uint64_t)duration_sec * 1000000ULL);
    }
    return ESP_OK;
}

esp_err_t bt_le_audio_tx_scan_stop(void)
{
    if (!s_st.initialized) return ESP_ERR_INVALID_STATE;
    if (s_scan_timer != NULL) (void)esp_timer_stop(s_scan_timer);
    if (!s_st.scanning) return ESP_OK;
    s_st.scanning = false;
    if (!any_peer_connected()) s_st.state = BLE_AUDIO_STATE_IDLE;
    return esp_ble_gap_stop_ext_scan();
}

size_t bt_le_audio_tx_get_scan_results(ble_audio_scan_dev_t *out, size_t max_items)
{
    if (out == NULL || max_items == 0u) return 0u;
    portENTER_CRITICAL(&s_mux);
    size_t n = (s_scan_cnt < max_items) ? s_scan_cnt : max_items;
    memcpy(out, s_scan_devs, n * sizeof(ble_audio_scan_dev_t));
    portEXIT_CRITICAL(&s_mux);
    return n;
}

static esp_err_t connect_primary_internal(const uint8_t addr_msb[6], uint8_t addr_type, const char *name_hint)
{
    if (!s_st.initialized || addr_msb == NULL) return ESP_ERR_INVALID_ARG;
    if (any_peer_connected() || s_peers[0].connecting || s_st.state == BLE_AUDIO_STATE_CONNECTING) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_deferred_stream_reset) {
        s_deferred_stream_reset = false;
        if (s_disc_cleanup_timer != NULL) (void)esp_timer_stop(s_disc_cleanup_timer);
        reset_streams_keep_eps(true);
    }

    if (s_st.scanning) {
        (void)bt_le_audio_tx_scan_stop();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* Release Classic A2DP cleanly BEFORE opening BLE ACL + ISO CIS */
    bt_a2dp_status_t bt_st;
    bt_a2dp_mgr_get_status(&bt_st);
    if (bt_st.link_state != BT_LINK_IDLE) {
        (void)bt_a2dp_mgr_disconnect();
        for (int w = 0; w < 30; w++) {
            vTaskDelay(pdMS_TO_TICKS(20));
            bt_a2dp_mgr_get_status(&bt_st);
            if (bt_st.link_state == BT_LINK_IDLE) break;
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    (void)esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

    reset_peer_slot(0);
    reset_peer_slot(1);
    s_mate_scan_tried = false;
    s_mate_scanning = false;
    s_cis1_retry_cnt = 0;
    memcpy(s_peers[0].bda_msb, addr_msb, 6u);
    s_peers[0].addr_type = addr_type;
    if (name_hint != NULL && name_hint[0] != '\0') {
        strlcpy(s_peers[0].name, name_hint, sizeof(s_peers[0].name));
    }
    sync_status_from_peers();

    s_auto_start_stream = true;
    s_st.state = BLE_AUDIO_STATE_CONNECTING;
    esp_err_t err = open_ble_acl_for_peer(0);
    if (err != ESP_OK) {
        s_st.state = BLE_AUDIO_STATE_IDLE;
        reset_peer_slot(0);
        sync_status_from_peers();
        bt_a2dp_mgr_restore_scan_mode();
    } else if (s_conn_timer != NULL) {
        (void)esp_timer_stop(s_conn_timer);
        (void)esp_timer_start_once(s_conn_timer, 10ULL * 1000000ULL);
    }
    return err;
}

esp_err_t bt_le_audio_tx_connect_addr(const uint8_t addr_msb[6], uint8_t addr_type)
{
    s_mate_queued = false;
    return connect_primary_internal(addr_msb, addr_type, NULL);
}

esp_err_t bt_le_audio_tx_connect_index(size_t index)
{
    ble_audio_scan_dev_t dev;
    portENTER_CRITICAL(&s_mux);
    if (index >= s_scan_cnt) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_ARG;
    }
    dev = s_scan_devs[index];
    portEXIT_CRITICAL(&s_mux);

    s_mate_queued = false;
    return connect_primary_internal(dev.addr_msb, dev.addr_type, dev.name);
}

esp_err_t bt_le_audio_tx_connect_pair(const uint8_t addr0_msb[6], uint8_t type0,
                                      const uint8_t addr1_msb[6], uint8_t type1)
{
    if (addr0_msb == NULL || addr1_msb == NULL) return ESP_ERR_INVALID_ARG;
    memcpy(s_mate_addr_msb, addr1_msb, 6u);
    s_mate_addr_type = type1;
    s_mate_name[0] = '\0';
    s_mate_queued = true;
    return connect_primary_internal(addr0_msb, type0, NULL);
}

esp_err_t bt_le_audio_tx_connect_pair_index(size_t idx0, size_t idx1)
{
    ble_audio_scan_dev_t d0, d1;
    portENTER_CRITICAL(&s_mux);
    if (idx0 >= s_scan_cnt || idx1 >= s_scan_cnt || idx0 == idx1) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_ARG;
    }
    d0 = s_scan_devs[idx0];
    d1 = s_scan_devs[idx1];
    portEXIT_CRITICAL(&s_mux);

    memcpy(s_mate_addr_msb, d1.addr_msb, 6u);
    s_mate_addr_type = d1.addr_type;
    strlcpy(s_mate_name, d1.name, sizeof(s_mate_name));
    s_mate_queued = true;
    return connect_primary_internal(d0.addr_msb, d0.addr_type, d0.name);
}

esp_err_t bt_le_audio_tx_connect_dual_mode(const uint8_t peer_bda_msb[6], const char *peer_name)
{
    if (!s_st.initialized || peer_bda_msb == NULL) return ESP_ERR_INVALID_ARG;
    if (any_peer_connected()) return ESP_OK;

    uint8_t target_addr[6];
    uint8_t target_type = BLE_ADDR_TYPE_PUBLIC;
    char matched_name[40] = { 0 };
    memcpy(target_addr, peer_bda_msb, 6u);
    bool matched_scan = false;

    portENTER_CRITICAL(&s_mux);
    for (size_t i = 0; i < s_scan_cnt; i++) {
        if (memcmp(s_scan_devs[i].addr_msb, peer_bda_msb, 6u) == 0) {
            target_type = s_scan_devs[i].addr_type;
            strlcpy(matched_name, s_scan_devs[i].name, sizeof(matched_name));
            matched_scan = true;
            break;
        }
    }
    if (!matched_scan && peer_name != NULL && peer_name[0] != '\0') {
        for (size_t i = 0; i < s_scan_cnt; i++) {
            if (s_scan_devs[i].name[0] != '\0' && strcasecmp(s_scan_devs[i].name, peer_name) == 0) {
                memcpy(target_addr, s_scan_devs[i].addr_msb, 6u);
                target_type = s_scan_devs[i].addr_type;
                strlcpy(matched_name, s_scan_devs[i].name, sizeof(matched_name));
                matched_scan = true;
                break;
            }
        }
    }
    portEXIT_CRITICAL(&s_mux);

    if (matched_name[0] == '\0' && peer_name != NULL) {
        strlcpy(matched_name, peer_name, sizeof(matched_name));
    }

    if (matched_scan) {
        ble_cli_log("[BLE] Dual-mode switch -> connecting %02X:%02X:%02X:%02X:%02X:%02X (type=%u, scan-matched)",
                    target_addr[0], target_addr[1], target_addr[2],
                    target_addr[3], target_addr[4], target_addr[5],
                    (unsigned)target_type);
        s_mate_queued = false;
        return connect_primary_internal(target_addr, target_type, matched_name);
    }

    /* Not in scan cache: tear down Classic A2DP first, wait 250 ms for headset (QCC3095 Omni /
     * Redmi Buds 8 Pro) to start BLE Audio advertising (Public OR Random/RPA), then fast-scan
     * up to 2.5 s to capture its real BLE address & type before connecting! */
    bt_a2dp_status_t bt_st;
    bt_a2dp_mgr_get_status(&bt_st);
    if (bt_st.link_state != BT_LINK_IDLE) {
        (void)bt_a2dp_mgr_disconnect();
        for (int w = 0; w < 30; w++) {
            vTaskDelay(pdMS_TO_TICKS(20));
            bt_a2dp_mgr_get_status(&bt_st);
            if (bt_st.link_state == BT_LINK_IDLE) break;
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
    (void)esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

    memcpy(s_dual_target_bda, peer_bda_msb, 6u);
    strlcpy(s_dual_target_name, matched_name, sizeof(s_dual_target_name));
    s_dual_mode_scanning = true;
    s_mate_queued = false;
    s_st.scanning = true;
    s_st.state = BLE_AUDIO_STATE_CONNECTING;

    static esp_ble_ext_scan_params_t dual_scan_params = {
        .own_addr_type  = BLE_ADDR_TYPE_PUBLIC,
        .filter_policy  = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
        .cfg_mask       = ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK,
        .uncoded_cfg    = {
            .scan_type     = BLE_SCAN_TYPE_ACTIVE,
            .scan_interval = 48,
            .scan_window   = 44,
        },
    };
    esp_err_t serr = esp_ble_gap_set_ext_scan_params(&dual_scan_params);
    if (serr == ESP_OK) {
        ble_cli_log("[BLE] Dual-mode switch -> scanning 2.5 s for \"%s\" BLE adv...",
                    matched_name[0] ? matched_name : "peer");
        if (s_mate_timer != NULL) {
            (void)esp_timer_stop(s_mate_timer);
            (void)esp_timer_start_once(s_mate_timer, 2500000ULL);
        }
        return ESP_OK;
    }
    s_dual_mode_scanning = false;
    s_st.scanning = false;
    return connect_primary_internal(target_addr, target_type, matched_name);
}

esp_err_t bt_le_audio_tx_disconnect(void)
{
    if (!s_st.initialized) return ESP_ERR_INVALID_STATE;
    if (s_conn_timer != NULL) (void)esp_timer_stop(s_conn_timer);
    if (s_mate_timer != NULL) (void)esp_timer_stop(s_mate_timer);
    if (s_cis_retry_timer != NULL) (void)esp_timer_stop(s_cis_retry_timer);
    if (s_vcp_disc_timer != NULL) (void)esp_timer_stop(s_vcp_disc_timer);
    if (s_mate_scanning || s_dual_mode_scanning) {
        s_mate_scanning = false;
        s_dual_mode_scanning = false;
        s_st.scanning = false;
        (void)esp_ble_gap_stop_ext_scan();
    }
    s_auto_start_stream = false;
    s_pending_reconfig = false;
    s_mate_queued = false;
    s_waiting_csip = false;
    stop_iso_encoder();

    if (!any_peer_connected()) {
        for (int p = 0; p < (int)MAX_BLE_PEERS; p++) {
            if (s_peers[p].connecting) {
                (void)esp_ble_gap_disconnect(s_peers[p].bda_msb);
                reset_peer_slot(p);
            }
        }
        if (s_st.state == BLE_AUDIO_STATE_CONNECTING) {
            s_st.state = BLE_AUDIO_STATE_IDLE;
            sync_status_from_peers();
            bt_a2dp_mgr_restore_scan_mode();
            ble_cli_log("[BLE] Pending connect cancelled -> IDLE");
        }
        return ESP_OK;
    }

    /* Gracefully release active BAP streams & CIS paths BEFORE dropping BLE ACLs */
    bool has_active_stream = s_releasing;
    for (uint8_t i = 0; i < MAX_SNK_STREAMS; i++) {
        if (s_sinks[i].configured == ASCS_RSP_OK && s_sinks[i].stream.ep != NULL) {
            has_active_stream = true;
            break;
        }
    }
    if (has_active_stream) {
        (void)bt_le_audio_tx_stream_stop();
        for (int w = 0; w < 30 && s_releasing && any_peer_connected(); w++) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }

    esp_err_t ret = ESP_OK;
    for (int p = (int)MAX_BLE_PEERS - 1; p >= 0; p--) {
        if (s_peers[p].connected || s_peers[p].connecting) {
            esp_err_t e = esp_ble_gap_disconnect(s_peers[p].bda_msb);
            if (e != ESP_OK && ret == ESP_OK) ret = e;
        }
    }
    if (!any_peer_connected()) {
        bt_a2dp_mgr_restore_scan_mode();
    }
    return ret;
}

esp_err_t bt_le_audio_tx_set_codec(ble_audio_codec_mode_t codec, uint32_t rate_hz,
                                   uint32_t frame_us, uint32_t stereo_kbps)
{
    s_st.pref_codec = codec;
    s_st.pref_rate_hz = (rate_hz != 0u) ? rate_hz : ((codec == BLE_AUDIO_CODEC_LC3PLUS) ? 96000u : 48000u);
    s_st.pref_frame_us = (frame_us != 0u) ? frame_us : 10000u;
    if (stereo_kbps != 0u) {
        s_st.pref_bitrate_bps = stereo_kbps * 1000u;
    } else if (codec == BLE_AUDIO_CODEC_LC3PLUS) {
        s_st.pref_bitrate_bps = (s_st.pref_frame_us == 5000u) ? 480000u : 400000u;
    } else {
        s_st.pref_bitrate_bps = 192000u;
    }

    if (s_peers[0].connected && s_peers[0].ep_cnt > 0u) {
        stop_iso_encoder();
        uint8_t active_cnt = 0;
        for (uint8_t i = 0; i < MAX_SNK_STREAMS; i++) {
            if (s_sinks[i].configured == ASCS_RSP_OK && s_sinks[i].stream.ep != NULL) {
                active_cnt++;
            }
        }
        if (active_cnt == 0u) {
            reset_streams_keep_eps(false);
            s_auto_start_stream = true;
            start_stream_configuration();
        } else if (!s_releasing) {
            s_releasing = true;
            s_pending_reconfig = true;
            s_release_expected = active_cnt;
            s_release_done = 0;
            for (uint8_t i = 0; i < MAX_SNK_STREAMS; i++) {
                if (s_sinks[i].configured == ASCS_RSP_OK && s_sinks[i].stream.ep != NULL) {
                    esp_err_t rerr = esp_ble_audio_bap_stream_release(&s_sinks[i].stream);
                    if (rerr != ESP_OK && s_release_expected > 0u) s_release_expected--;
                }
            }
            if (s_release_expected == 0u) {
                s_releasing = false;
                s_pending_reconfig = false;
                reset_streams_keep_eps(false);
                s_auto_start_stream = true;
                start_stream_configuration();
            }
        } else {
            s_pending_reconfig = true;
        }
    }
    return ESP_OK;
}

esp_err_t bt_le_audio_tx_stream_start(void)
{
    if (!s_peers[0].connected || s_peers[0].ep_cnt == 0u) return ESP_ERR_INVALID_STATE;
    if (s_st.state == BLE_AUDIO_STATE_STREAMING) return ESP_OK;
    if (s_releasing) {
        s_pending_reconfig = true;
        return ESP_OK;
    }
    s_auto_start_stream = true;
    start_stream_configuration();
    return ESP_OK;
}

esp_err_t bt_le_audio_tx_stream_stop(void)
{
    s_auto_start_stream = false;
    s_pending_reconfig = false;
    stop_iso_encoder();

    uint8_t active_cnt = 0;
    for (uint8_t i = 0; i < MAX_SNK_STREAMS; i++) {
        if (s_sinks[i].configured == ASCS_RSP_OK && s_sinks[i].stream.ep != NULL) {
            active_cnt++;
        }
    }
    if (active_cnt == 0u) {
        reset_streams_keep_eps(false);
        if (any_peer_connected()) s_st.state = BLE_AUDIO_STATE_READY;
        bt_a2dp_mgr_restore_scan_mode();
        return ESP_OK;
    }

    if (!s_releasing) {
        s_releasing = true;
        s_release_expected = active_cnt;
        s_release_done = 0;
        for (uint8_t i = 0; i < MAX_SNK_STREAMS; i++) {
            if (s_sinks[i].configured == ASCS_RSP_OK && s_sinks[i].stream.ep != NULL) {
                esp_err_t rerr = esp_ble_audio_bap_stream_release(&s_sinks[i].stream);
                if (rerr != ESP_OK && s_release_expected > 0u) s_release_expected--;
            }
        }
        if (s_release_expected == 0u) {
            s_releasing = false;
            reset_streams_keep_eps(false);
            if (any_peer_connected()) s_st.state = BLE_AUDIO_STATE_READY;
        }
    }
    return ESP_OK;
}

void bt_le_audio_tx_get_status(ble_audio_tx_status_t *out)
{
    if (out == NULL) return;
    *out = s_st;
}

bool bt_le_audio_tx_is_streaming(void)
{
    return (s_st.state == BLE_AUDIO_STATE_STREAMING && s_enc_run);
}

bool bt_le_audio_tx_is_active(void)
{
    return (s_st.state == BLE_AUDIO_STATE_CONFIGURING ||
            s_st.state == BLE_AUDIO_STATE_STREAMING ||
            s_enc_run);
}

bool bt_le_audio_tx_is_busy(void)
{
    return (s_st.state != BLE_AUDIO_STATE_IDLE ||
            s_st.scanning ||
            any_peer_connected() ||
            s_enc_run);
}

bool bt_le_audio_tx_is_vcp_active(void)
{
#if CONFIG_BT_VCP_VOL_CTLR
    return s_st.vcp_active && any_peer_connected();
#else
    return false;
#endif
}

esp_err_t bt_le_audio_tx_set_volume(uint8_t vol_0_255, bool mute)
{
#if CONFIG_BT_VCP_VOL_CTLR
    bool sent = false;
    s_vcp_last_tx_us   = esp_timer_get_time();
    s_vcp_last_tx_vol  = vol_0_255;
    s_vcp_last_tx_mute = mute;
    s_st.vcp_vol  = vol_0_255;
    s_st.vcp_mute = mute;
    for (int i = 0; i < (int)MAX_BLE_PEERS; i++) {
        if (s_peers[i].connected && s_peers[i].vcp_ready && s_peers[i].vcp_ctlr != NULL) {
            if (esp_ble_audio_vcp_vol_ctlr_set_vol(s_peers[i].vcp_ctlr, vol_0_255) == ESP_OK) {
                s_peers[i].vcp_vol = vol_0_255;
                sent = true;
            }
            if (s_peers[i].vcp_mute != mute) {
                esp_err_t merr = mute ? esp_ble_audio_vcp_vol_ctlr_mute(s_peers[i].vcp_ctlr)
                                      : esp_ble_audio_vcp_vol_ctlr_unmute(s_peers[i].vcp_ctlr);
                if (merr == ESP_OK) {
                    s_peers[i].vcp_mute = mute;
                }
            }
        }
    }
    return sent ? ESP_OK : ESP_ERR_INVALID_STATE;
#else
    (void)vol_0_255; (void)mute;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}
