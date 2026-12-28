/*
 * BLE Audio (BAP Unicast Server) RX Manager — Standard LC3 & LC3plus High-Resolution
 */

#include "bt_le_audio_rx.h"
#include "audio_backend_a2dp_rx.h"
#include "bt_a2dp_sink_app.h"
#include "rx_console.h"
#include "uac2_led.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "esp_bt_defs.h"
#include "esp_gap_bt_api.h"
#include "esp_gap_ble_api.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "esp_ble_audio_bap_api.h"
#include "esp_ble_audio_codec_api.h"
#include "esp_ble_audio_common_api.h"
#include "esp_ble_audio_defs.h"
#include "esp_ble_audio_lc3_defs.h"
#include "esp_ble_audio_pacs_api.h"
#include "esp_ble_audio_tmap_api.h"
#include "esp_ble_audio_vcp_api.h"
#include "lc3.h"

static const char *TAG = "ble_rx";

#define LOCAL_BLE_RX_NAME       "ESP32S31 USB Dongle RX"
#define LOCAL_BLE_RX_NAME_LEN   (sizeof(LOCAL_BLE_RX_NAME) - 1u)
#define ADV_HANDLE              0u
#define ADV_SID                 0u
#define MAX_SNK_STREAMS         2u

#define BLE_RX_POOL_SLOTS       24u
#define BLE_RX_MAX_SDU_BYTES    640u
#define BLE_DEC_TASK_STACK      (16u * 1024u)
#define BLE_DEC_TASK_PRIO       15
#define BLE_DEC_TASK_CORE       1

#define SINK_LOCATION           (ESP_BLE_AUDIO_LOCATION_FRONT_LEFT | ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT)
#define SINK_CONTEXT            (ESP_BLE_AUDIO_CONTEXT_TYPE_UNSPECIFIED | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_CONVERSATIONAL | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_MEDIA | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_GAME | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_INSTRUCTIONAL | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_VOICE_ASSISTANTS | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_LIVE | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_SOUND_EFFECTS | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_NOTIFICATIONS | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_RINGTONE | \
                                 ESP_BLE_AUDIO_CONTEXT_TYPE_ALERTS)

/* Standard LC3 PACS Sink Capability (8..48 kHz, 7.5/10 ms, 1-2 ch, 30..155 octets, max 2 frames/SDU) */
static uint8_t s_lc3_cap_data[] =
    ESP_BLE_AUDIO_CODEC_CAP_LC3_DATA(
        ESP_BLE_AUDIO_CODEC_CAP_FREQ_8KHZ |
        ESP_BLE_AUDIO_CODEC_CAP_FREQ_16KHZ |
        ESP_BLE_AUDIO_CODEC_CAP_FREQ_24KHZ |
        ESP_BLE_AUDIO_CODEC_CAP_FREQ_32KHZ |
        ESP_BLE_AUDIO_CODEC_CAP_FREQ_44KHZ |
        ESP_BLE_AUDIO_CODEC_CAP_FREQ_48KHZ,
        ESP_BLE_AUDIO_CODEC_CAP_DURATION_7_5 | ESP_BLE_AUDIO_CODEC_CAP_DURATION_10,
        ESP_BLE_AUDIO_CODEC_CAP_CHAN_COUNT_SUPPORT(1, 2),
        30,
        155,
        2);

static uint8_t s_lc3_cap_meta[] = ESP_BLE_AUDIO_CODEC_CAP_LC3_META(SINK_CONTEXT);

static const esp_ble_audio_codec_cap_t s_lc3_codec_cap =
    ESP_BLE_AUDIO_CODEC_CAP_LC3(s_lc3_cap_data, s_lc3_cap_meta);

static esp_ble_audio_pacs_cap_t s_pacs_cap_lc3 = {
    .codec_cap = &s_lc3_codec_cap,
};

/* Vendor LC3plus High-Resolution PACS Sink Capability (0xFF, CID=0x08A9, VID=0x0001) */
static uint8_t s_lc3plus_cap_data[] = {
    /* Sampling freqs: 48 kHz (bit 7) | 96 kHz (bit 9) -> 0x0280 LE */
    0x03u, ESP_BLE_AUDIO_CODEC_CAP_TYPE_FREQ, 0x80u, 0x02u,
    /* Frame durations: 10 ms (bit 1) | 5 ms custom (bit 2) -> 0x06 */
    0x02u, ESP_BLE_AUDIO_CODEC_CAP_TYPE_DURATION, 0x06u,
    /* Channel counts: 1 & 2 ch -> 0x03 */
    0x02u, ESP_BLE_AUDIO_CODEC_CAP_TYPE_CHAN_COUNT, 0x03u,
    /* Octets per frame: min 93 (0x005D), max 625 (0x0271) */
    0x05u, ESP_BLE_AUDIO_CODEC_CAP_TYPE_FRAME_LEN, 0x5Du, 0x00u, 0x71u, 0x02u,
    /* Max frames per SDU: 2 */
    0x02u, ESP_BLE_AUDIO_CODEC_CAP_TYPE_FRAME_COUNT, 0x02u,
    /* Vendor HR tag: hrmode=1, 24-bit */
    0x03u, BLE_AUDIO_LC3PLUS_LTV_HR, 0x01u, 24u,
};

static uint8_t s_lc3plus_cap_meta[] = ESP_BLE_AUDIO_CODEC_CAP_LC3_META(SINK_CONTEXT);

static const esp_ble_audio_codec_cap_t s_lc3plus_codec_cap =
    ESP_BLE_AUDIO_CODEC_CAP(0xFFu, BLE_AUDIO_LC3PLUS_CID, BLE_AUDIO_LC3PLUS_VID,
                            s_lc3plus_cap_data, s_lc3plus_cap_meta);

static esp_ble_audio_pacs_cap_t s_pacs_cap_lc3plus = {
    .codec_cap = &s_lc3plus_codec_cap,
};

static const esp_ble_audio_bap_qos_cfg_pref_t s_qos_pref_10ms =
    ESP_BLE_AUDIO_BAP_QOS_CFG_PREF(true, ESP_BLE_ISO_PHY_2M, 4, 30, 20000, 40000, 20000, 40000);

static const esp_ble_audio_bap_qos_cfg_pref_t s_qos_pref_5ms =
    ESP_BLE_AUDIO_BAP_QOS_CFG_PREF(true, ESP_BLE_ISO_PHY_2M, 3, 20, 10000, 40000, 10000, 20000);

typedef struct {
    bool     hrmode;
    uint32_t sr_hz;
    uint32_t dur_us;
    uint32_t chan_alloc;
    uint16_t frame_bytes;
    uint8_t  blocks_per_sdu;
    uint8_t  ch_count;
} parsed_codec_t;

typedef struct {
    esp_ble_audio_bap_stream_t stream;
    parsed_codec_t             cfg;
    bool                       configured;
    bool                       started;
} rx_sink_stream_t;

static rx_sink_stream_t s_sinks[MAX_SNK_STREAMS];
static ble_audio_rx_status_t s_st;
static esp_bd_addr_t s_peer_bda_msb;

/* Zero-malloc SDU ring pool -> Core 1 decoder task */
typedef struct {
    uint8_t  stream_idx;
    uint8_t  flags;
    uint16_t len;
    uint32_t ts;
    uint8_t  data[BLE_RX_MAX_SDU_BYTES];
} ble_rx_pkt_t;

static ble_rx_pkt_t     *s_pkt_pool = NULL;
static QueueHandle_t     s_free_q = NULL;
static QueueHandle_t     s_rx_q = NULL;
static SemaphoreHandle_t s_dec_mtx = NULL;
static TaskHandle_t      s_dec_task = NULL;

/* Decoder instances (owned by Core 1 task / protected by s_dec_mtx) */
static void         *s_lc3_mem[2] = { NULL, NULL };
static lc3_decoder_t s_lc3_dec[2] = { NULL, NULL };
static bool          s_dec_ready = false;
static bool          s_dec_hrmode = false;
static uint32_t      s_dec_sr_hz = 0;
static uint32_t      s_dec_dur_us = 0;
static int           s_dec_frame_samples = 0;
static int32_t      *s_ch_pcm[2] = { NULL, NULL }; /* S24 decoded per-channel */
static int32_t      *s_stereo_s32 = NULL;          /* Q31 interleaved stereo */
static bool          s_have_ch[2] = { false, false };
static uint32_t      s_ch_ts[2] = { 0, 0 };
static uint64_t      s_dec_acc_us = 0;
static uint32_t      s_dec_cnt = 0;

/* Extended advertising payload (Dual-Mode General Discoverable + Appearance + TMAS/CAS/ASCS/PACS/VCS + Name) */
static uint8_t s_ext_adv_data[128];
static size_t  s_ext_adv_len = 0;

static void vcp_state_cb(esp_ble_conn_t *conn, int err, uint8_t volume, uint8_t mute)
{
    (void)conn;
    if (err == 0) {
        ESP_LOGI(TAG, "VCS volume=%u/255 mute=%u", (unsigned)volume, (unsigned)mute);
        audio_backend_a2dp_rx_set_bt_volume(volume, mute != 0u);
    }
}

static esp_ble_audio_vcp_vol_rend_cb_t s_vcp_cb = {
    .state = vcp_state_cb,
};

static esp_ble_gap_ext_adv_params_t s_ext_adv_params = {
    .type           = ESP_BLE_GAP_SET_EXT_ADV_PROP_CONNECTABLE,
    .interval_min   = ESP_BLE_GAP_ADV_ITVL_MS(30),
    .interval_max   = ESP_BLE_GAP_ADV_ITVL_MS(50),
    .channel_map    = ADV_CHNL_ALL,
    .filter_policy  = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
    .primary_phy    = ESP_BLE_GAP_PHY_1M,
    .max_skip       = 0,
    .secondary_phy  = ESP_BLE_GAP_PHY_2M,
    .sid            = ADV_SID,
    .scan_req_notif = false,
    .own_addr_type  = BLE_ADDR_TYPE_PUBLIC,
    .tx_power       = 127,
};

static esp_ble_gap_ext_adv_t s_ext_adv_inst[1] = {
    [0] = { ADV_HANDLE, 0, 0 },
};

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

const char *bt_le_audio_rx_codec_str(ble_rx_codec_t c)
{
    switch (c) {
    case BLE_RX_CODEC_LC3:     return "LC3";
    case BLE_RX_CODEC_LC3PLUS: return "LC3plus-HR";
    default:                   return "NONE";
    }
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

static uint32_t bap_freq_code_to_hz(uint8_t code)
{
    switch (code) {
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ_8KHZ:  return 8000u;
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ_16KHZ: return 16000u;
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ_24KHZ: return 24000u;
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ_32KHZ: return 32000u;
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ_44KHZ: return 44100u;
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ_48KHZ: return 48000u;
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ_96KHZ: return 96000u;
    default:                                 return 0u;
    }
}

static bool codec_ltv_cb(uint8_t type, const uint8_t *data, uint8_t data_len, void *user_data)
{
    parsed_codec_t *p = (parsed_codec_t *)user_data;
    switch (type) {
    case ESP_BLE_AUDIO_CODEC_CFG_FREQ:
        if (data_len >= 1u) p->sr_hz = bap_freq_code_to_hz(data[0]);
        break;
    case ESP_BLE_AUDIO_CODEC_CFG_DURATION:
        if (data_len >= 1u) {
            if (data[0] == ESP_BLE_AUDIO_CODEC_CFG_DURATION_7_5) p->dur_us = 7500u;
            else if (data[0] == ESP_BLE_AUDIO_CODEC_CFG_DURATION_10) p->dur_us = 10000u;
            else if (data[0] == BLE_AUDIO_DUR_CODE_5MS) p->dur_us = 5000u;
        }
        break;
    case ESP_BLE_AUDIO_CODEC_CFG_CHAN_ALLOC:
        if (data_len >= 4u) {
            p->chan_alloc = get_le32(data);
            uint8_t c = esp_ble_audio_get_chan_count((esp_ble_audio_location_t)p->chan_alloc);
            p->ch_count = (c == 0u) ? 1u : c;
        }
        break;
    case ESP_BLE_AUDIO_CODEC_CFG_FRAME_LEN:
        if (data_len >= 2u) p->frame_bytes = get_le16(data);
        break;
    case ESP_BLE_AUDIO_CODEC_CFG_FRAME_BLKS_PER_SDU:
        if (data_len >= 1u) p->blocks_per_sdu = data[0];
        break;
    case BLE_AUDIO_LC3PLUS_LTV_HR:
        if (data_len >= 1u && data[0] != 0u) p->hrmode = true;
        break;
    default:
        break;
    }
    return true;
}

static bool parse_codec_cfg(const esp_ble_audio_codec_cfg_t *cc, parsed_codec_t *out)
{
    if (cc == NULL || out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->blocks_per_sdu = 1u;
    out->ch_count = 1u;

    if (cc->id == ESP_BLE_ISO_CODING_FORMAT_LC3) {
        out->hrmode = false;
    } else if (cc->id == 0xFFu && cc->cid == BLE_AUDIO_LC3PLUS_CID && cc->vid == BLE_AUDIO_LC3PLUS_VID) {
        out->hrmode = true;
    } else {
        return false;
    }

    if (cc->data != NULL && cc->data_len > 0u) {
        (void)esp_ble_audio_data_parse(cc->data, cc->data_len, codec_ltv_cb, out);
    }
    if (out->sr_hz == 0u || out->dur_us == 0u || out->frame_bytes == 0u) {
        return false;
    }
    if (lc3_hr_frame_samples(out->hrmode, (int)out->dur_us, (int)out->sr_hz) <= 0) {
        return false;
    }
    return true;
}

/* ---------------- Core 1 Real-Time LC3 / LC3plus Decoder ---------------- */

static void cleanup_decoders_locked(void)
{
    s_dec_ready = false;
    s_have_ch[0] = false;
    s_have_ch[1] = false;
    for (int ch = 0; ch < 2; ch++) {
        if (s_lc3_mem[ch] != NULL) {
            heap_caps_free(s_lc3_mem[ch]);
            s_lc3_mem[ch] = NULL;
            s_lc3_dec[ch] = NULL;
        }
    }
}

static void setup_decoders_locked(const parsed_codec_t *cfg)
{
    if (s_dec_ready && s_dec_hrmode == cfg->hrmode &&
        s_dec_sr_hz == cfg->sr_hz && s_dec_dur_us == cfg->dur_us) {
        return;
    }
    cleanup_decoders_locked();

    const int smp = lc3_hr_frame_samples(cfg->hrmode, (int)cfg->dur_us, (int)cfg->sr_hz);
    const unsigned dsz = lc3_hr_decoder_size(cfg->hrmode, (int)cfg->dur_us, (int)cfg->sr_hz);
    if (smp <= 0 || smp > 960 || dsz == 0u) {
        ESP_LOGE(TAG, "Invalid decoder params: hr=%d sr=%lu dur=%lu",
                 cfg->hrmode ? 1 : 0, (unsigned long)cfg->sr_hz, (unsigned long)cfg->dur_us);
        return;
    }

    for (int ch = 0; ch < 2; ch++) {
        s_lc3_mem[ch] = heap_caps_calloc(1, dsz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_lc3_mem[ch] == NULL) {
            s_lc3_mem[ch] = heap_caps_calloc(1, dsz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        if (s_lc3_mem[ch] != NULL) {
            s_lc3_dec[ch] = lc3_hr_setup_decoder(cfg->hrmode, (int)cfg->dur_us, (int)cfg->sr_hz, 0, s_lc3_mem[ch]);
        }
    }

    if (!s_lc3_dec[0] || !s_lc3_dec[1]) {
        ESP_LOGE(TAG, "LC3 decoder alloc failed (sz=%u)", dsz);
        cleanup_decoders_locked();
        return;
    }

    s_dec_hrmode = cfg->hrmode;
    s_dec_sr_hz = cfg->sr_hz;
    s_dec_dur_us = cfg->dur_us;
    s_dec_frame_samples = smp;
    s_dec_ready = true;
    s_dec_acc_us = 0;
    s_dec_cnt = 0;
    s_st.rx_sdus = 0;
    s_st.rx_drops = 0;
    s_st.dec_frames = 0;
    s_st.plc_frames = 0;
    s_st.dec_errors = 0;
    s_st.dec_avg_us = 0;
    s_st.dec_max_us = 0;

    ESP_LOGI(TAG, "BLE %s decoder ready: %lu Hz, %lu us (%d smp), %u B/ch",
             cfg->hrmode ? "LC3plus-HR" : "LC3",
             (unsigned long)cfg->sr_hz, (unsigned long)cfg->dur_us, smp, (unsigned)cfg->frame_bytes);
}

static void push_stereo_s24_to_uac2(const int32_t *l_s24, const int32_t *r_s24, int samples)
{
    if (s_stereo_s32 == NULL || samples <= 0 || samples > 960) {
        return;
    }
    for (int i = 0; i < samples; i++) {
        s_stereo_s32[2 * i]     = l_s24[i] << 8;
        s_stereo_s32[2 * i + 1] = r_s24[i] << 8;
    }
    audio_backend_a2dp_rx_push_pcm((const uint8_t *)s_stereo_s32, (size_t)samples * 2u * sizeof(int32_t));
}

static void record_dec_us(uint32_t dt_us)
{
    s_st.dec_frames++;
    s_dec_acc_us += dt_us;
    s_dec_cnt++;
    if (dt_us > s_st.dec_max_us) {
        s_st.dec_max_us = dt_us;
    }
    s_st.dec_avg_us = (uint32_t)(s_dec_acc_us / s_dec_cnt);
}

static void ble_dec_task(void *arg)
{
    (void)arg;
    ble_rx_pkt_t *pkt = NULL;

    while (1) {
        if (xQueueReceive(s_rx_q, &pkt, portMAX_DELAY) != pdTRUE || pkt == NULL) {
            continue;
        }

        xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
        if (s_dec_ready && pkt->stream_idx < MAX_SNK_STREAMS && s_sinks[pkt->stream_idx].started) {
            const parsed_codec_t *cfg = &s_sinks[pkt->stream_idx].cfg;
            const bool valid = ((pkt->flags & ESP_BLE_ISO_FLAGS_VALID) != 0u) && (pkt->len > 0u);
            const int smp = s_dec_frame_samples;

            if (s_st.active_cis_cnt == 1u && cfg->ch_count == 2u) {
                /* Single stereo CIS: [L frame][R frame] in one SDU */
                const uint16_t fbytes = valid ? (uint16_t)(pkt->len / 2u) : 0u;
                const uint8_t *in_l = (valid && fbytes > 0u) ? pkt->data : NULL;
                const uint8_t *in_r = (valid && fbytes > 0u) ? (pkt->data + fbytes) : NULL;

                const int64_t t0 = esp_timer_get_time();
                int r0 = lc3_decode(s_lc3_dec[0], in_l, fbytes, LC3_PCM_FORMAT_S24, s_ch_pcm[0], 1);
                int r1 = lc3_decode(s_lc3_dec[1], in_r, fbytes, LC3_PCM_FORMAT_S24, s_ch_pcm[1], 1);
                const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

                if (r0 < 0 || r1 < 0) {
                    s_st.dec_errors++;
                } else {
                    if (r0 == 1 || r1 == 1) s_st.plc_frames++;
                    push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                    record_dec_us(dt);
                }
            } else if (s_st.active_cis_cnt == 1u) {
                /* Single mono CIS: duplicate to L+R */
                const int64_t t0 = esp_timer_get_time();
                int r0 = lc3_decode(s_lc3_dec[0], valid ? pkt->data : NULL, valid ? pkt->len : 0,
                                    LC3_PCM_FORMAT_S24, s_ch_pcm[0], 1);
                const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
                if (r0 < 0) {
                    s_st.dec_errors++;
                } else {
                    if (r0 == 1) s_st.plc_frames++;
                    push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[0], smp);
                    record_dec_us(dt);
                }
            } else {
                /* Dual mono CIS: map FRONT_RIGHT -> ch 1, FRONT_LEFT/default -> ch 0.
                 * Pair L & R strictly by CIG synchronization timestamp (info->ts, shared across
                 * all CISes in the CIG, unlike per-CIS seq_num which offsets on staggered connect!)
                 * so CIS #0/#1 startup stagger or single-channel PLC can NEVER latch a 1-frame skew! */
                int ch = (cfg->chan_alloc == ESP_BLE_AUDIO_LOCATION_FRONT_RIGHT) ? 1 :
                         ((cfg->chan_alloc == ESP_BLE_AUDIO_LOCATION_FRONT_LEFT) ? 0 : (int)pkt->stream_idx);
                if (ch < 0 || ch > 1) ch = 0;
                const int other = 1 - ch;
                const int32_t half_dur = (int32_t)((s_dec_dur_us ? s_dec_dur_us : 10000u) / 2u);

                if (s_have_ch[other] && !s_have_ch[ch]) {
                    const int32_t dt_ts = (int32_t)(pkt->ts - s_ch_ts[other]);
                    if (dt_ts < -half_dur) {
                        /* Stale late packet from an earlier ISO interval already flushed via PLC: drop */
                        goto done_pkt;
                    }
                    if (dt_ts > half_dur) {
                        /* 'other' holds an older interval whose mate was lost: flush 'other' + PLC(ch) */
                        (void)lc3_decode(s_lc3_dec[ch], NULL, 0, LC3_PCM_FORMAT_S24, s_ch_pcm[ch], 1);
                        s_st.plc_frames++;
                        push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                        s_have_ch[other] = false;
                    }
                } else if (s_have_ch[ch] && !s_have_ch[other]) {
                    /* Same channel arrived again before its mate: flush buffered 'ch' + PLC(other) */
                    (void)lc3_decode(s_lc3_dec[other], NULL, 0, LC3_PCM_FORMAT_S24, s_ch_pcm[other], 1);
                    s_st.plc_frames++;
                    push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                    s_have_ch[ch] = false;
                }

                const int64_t t0 = esp_timer_get_time();
                int rc = lc3_decode(s_lc3_dec[ch], valid ? pkt->data : NULL, valid ? pkt->len : 0,
                                    LC3_PCM_FORMAT_S24, s_ch_pcm[ch], 1);
                const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
                if (rc < 0) {
                    s_st.dec_errors++;
                } else {
                    if (rc == 1) s_st.plc_frames++;
                    s_have_ch[ch] = true;
                    s_ch_ts[ch] = pkt->ts;
                    if (s_have_ch[0] && s_have_ch[1]) {
                        push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                        s_have_ch[0] = false;
                        s_have_ch[1] = false;
                        record_dec_us(dt * 2u); /* Report stereo pair decode time */
                    }
                }
            }
        }
    done_pkt:
        xSemaphoreGive(s_dec_mtx);

        (void)xQueueSend(s_free_q, &pkt, 0);
        pkt = NULL;
    }
}

/* ---------------- BAP Unicast Server Callbacks ---------------- */

static esp_ble_audio_bap_stream_t *alloc_sink_stream(int *out_idx)
{
    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        if (s_sinks[i].stream.conn == NULL) {
            if (out_idx) *out_idx = i;
            return &s_sinks[i].stream;
        }
    }
    return NULL;
}

static int us_config_cb(esp_ble_conn_t *conn,
                        const esp_ble_audio_bap_ep_t *ep,
                        esp_ble_audio_dir_t dir,
                        const esp_ble_audio_codec_cfg_t *codec_cfg,
                        esp_ble_audio_bap_stream_t **stream,
                        esp_ble_audio_bap_qos_cfg_pref_t *const pref,
                        esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)conn;
    (void)ep;
    if (dir != ESP_BLE_AUDIO_DIR_SINK) {
        *rsp = ESP_BLE_AUDIO_BAP_ASCS_RSP(ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_INVALID_DIR,
                                          ESP_BLE_AUDIO_BAP_ASCS_REASON_NONE);
        return -ENOTSUP;
    }

    parsed_codec_t parsed;
    if (!parse_codec_cfg(codec_cfg, &parsed)) {
        ESP_LOGW(TAG, "Unsupported BLE codec cfg: id=0x%02x cid=0x%04x vid=0x%04x",
                 (unsigned)codec_cfg->id, (unsigned)codec_cfg->cid, (unsigned)codec_cfg->vid);
        *rsp = ESP_BLE_AUDIO_BAP_ASCS_RSP(ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_CONF_UNSUPPORTED,
                                          ESP_BLE_AUDIO_BAP_ASCS_REASON_CODEC_DATA);
        return -EINVAL;
    }

    int idx = -1;
    *stream = alloc_sink_stream(&idx);
    if (*stream == NULL || idx < 0) {
        *rsp = ESP_BLE_AUDIO_BAP_ASCS_RSP(ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_NO_MEM,
                                          ESP_BLE_AUDIO_BAP_ASCS_REASON_NONE);
        return -ENOMEM;
    }

    s_sinks[idx].cfg = parsed;
    s_sinks[idx].configured = true;
    *pref = (parsed.dur_us <= 5000u) ? s_qos_pref_5ms : s_qos_pref_10ms;

    ESP_LOGI(TAG, "[SNK #%d] Configured %s: %lu Hz, %lu us, %u B/frm, loc=0x%lx",
             idx, parsed.hrmode ? "LC3plus-HR" : "LC3",
             (unsigned long)parsed.sr_hz, (unsigned long)parsed.dur_us,
             (unsigned)parsed.frame_bytes, (unsigned long)parsed.chan_alloc);
    return 0;
}

static int us_reconfig_cb(esp_ble_audio_bap_stream_t *stream,
                          esp_ble_audio_dir_t dir,
                          const esp_ble_audio_codec_cfg_t *codec_cfg,
                          esp_ble_audio_bap_qos_cfg_pref_t *const pref,
                          esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    const int idx = find_sink_idx(stream);
    parsed_codec_t parsed;
    if (dir != ESP_BLE_AUDIO_DIR_SINK || idx < 0 || !parse_codec_cfg(codec_cfg, &parsed)) {
        *rsp = ESP_BLE_AUDIO_BAP_ASCS_RSP(ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_CONF_UNSUPPORTED,
                                          ESP_BLE_AUDIO_BAP_ASCS_REASON_CODEC_DATA);
        return -EINVAL;
    }
    s_sinks[idx].cfg = parsed;
    *pref = (parsed.dur_us <= 5000u) ? s_qos_pref_5ms : s_qos_pref_10ms;
    return 0;
}

static int us_qos_cb(esp_ble_audio_bap_stream_t *stream,
                     const esp_ble_audio_bap_qos_cfg_t *qos,
                     esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)rsp;
    ESP_LOGI(TAG, "[SNK #%d] QoS: itvl=%lu us sdu=%u rtn=%u lat=%u ms",
             find_sink_idx(stream), (unsigned long)qos->interval,
             (unsigned)qos->sdu, (unsigned)qos->rtn, (unsigned)qos->latency);
    return 0;
}

static int us_enable_cb(esp_ble_audio_bap_stream_t *stream,
                        const uint8_t meta[], size_t meta_len,
                        esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)meta;
    (void)meta_len;
    const int idx = find_sink_idx(stream);
    if (idx < 0 || !s_sinks[idx].configured) {
        *rsp = ESP_BLE_AUDIO_BAP_ASCS_RSP(ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_CONF_INVALID,
                                          ESP_BLE_AUDIO_BAP_ASCS_REASON_CODEC_DATA);
        return -EINVAL;
    }
    ESP_LOGI(TAG, "[SNK #%d] Enable accepted (%s %lu Hz %lu us)",
             idx, s_sinks[idx].cfg.hrmode ? "LC3plus-HR" : "LC3",
             (unsigned long)s_sinks[idx].cfg.sr_hz, (unsigned long)s_sinks[idx].cfg.dur_us);
    *rsp = ESP_BLE_AUDIO_BAP_ASCS_RSP(ESP_BLE_AUDIO_BAP_ASCS_RSP_CODE_SUCCESS,
                                      ESP_BLE_AUDIO_BAP_ASCS_REASON_NONE);
    return 0;
}

static int us_start_cb(esp_ble_audio_bap_stream_t *stream, esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)stream;
    (void)rsp;
    return 0;
}

static int us_metadata_cb(esp_ble_audio_bap_stream_t *stream,
                          const uint8_t meta[], size_t meta_len,
                          esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)stream;
    (void)meta;
    (void)meta_len;
    (void)rsp;
    return 0;
}

static int us_disable_cb(esp_ble_audio_bap_stream_t *stream, esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)rsp;
    ESP_LOGI(TAG, "[SNK #%d] Disable", find_sink_idx(stream));
    return 0;
}

static int us_stop_cb(esp_ble_audio_bap_stream_t *stream, esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)rsp;
    ESP_LOGI(TAG, "[SNK #%d] Stop", find_sink_idx(stream));
    return 0;
}

static int us_release_cb(esp_ble_audio_bap_stream_t *stream, esp_ble_audio_bap_ascs_rsp_t *rsp)
{
    (void)rsp;
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d] Release", idx);
    if (idx >= 0) {
        s_sinks[idx].configured = false;
        s_sinks[idx].started = false;
    }
    return 0;
}

static const esp_ble_audio_bap_unicast_server_cb_t s_us_cb = {
    .config   = us_config_cb,
    .reconfig = us_reconfig_cb,
    .qos      = us_qos_cb,
    .enable   = us_enable_cb,
    .start    = us_start_cb,
    .metadata = us_metadata_cb,
    .disable  = us_disable_cb,
    .stop     = us_stop_cb,
    .release  = us_release_cb,
};

/* ---------------- Stream Ops Callbacks ---------------- */

static void refresh_active_stream_state(void)
{
    uint8_t started = 0;
    const parsed_codec_t *first_cfg = NULL;
    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        if (s_sinks[i].started) {
            started++;
            if (first_cfg == NULL) first_cfg = &s_sinks[i].cfg;
        }
    }

    s_st.active_cis_cnt = started;
    if (started > 0u && first_cfg != NULL) {
        s_st.streaming = true;
        s_st.active_codec = first_cfg->hrmode ? BLE_RX_CODEC_LC3PLUS : BLE_RX_CODEC_LC3;
        s_st.sample_rate_hz = first_cfg->sr_hz;
        s_st.frame_us = first_cfg->dur_us;
        s_st.frame_bytes = first_cfg->frame_bytes;
        s_st.channels = (started >= 2u || first_cfg->ch_count >= 2u) ? 2u : 1u;

        xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
        setup_decoders_locked(first_cfg);
        s_have_ch[0] = false;
        s_have_ch[1] = false;
        xSemaphoreGive(s_dec_mtx);

        /* Silence BR/EDR Inquiry+Page Scan (11.25 ms blackout every 640 ms) while BLE ISO streams */
        (void)esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
        audio_backend_a2dp_rx_set_rate(first_cfg->sr_hz);
        audio_backend_a2dp_rx_set_streaming(true);
        rx_console_record_event("BLE STREAM %s %lu Hz (%u CIS)",
                                first_cfg->hrmode ? "LC3plus" : "LC3",
                                (unsigned long)first_cfg->sr_hz, (unsigned)started);
    } else {
        const bool was_streaming = s_st.streaming;
        s_st.streaming = false;
        s_st.active_codec = BLE_RX_CODEC_NONE;
        /* Free LC3/LC3plus decoder internal SRAM when BLE stops so Classic LHDC-V5 has full heap headroom */
        xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
        cleanup_decoders_locked();
        xSemaphoreGive(s_dec_mtx);
        /* Restore Classic BT discoverability & UAC2 capture rate/state when BLE stops */
        bt_a2dp_sink_status_t a2dp;
        bt_a2dp_sink_app_get_status(&a2dp);
        if (!a2dp.connected) {
            (void)esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        }
        if (!a2dp.streaming) {
            audio_backend_a2dp_rx_set_streaming(false);
        } else if (a2dp.sample_rate_hz >= 8000u) {
            /* Restore Classic A2DP sample rate overwritten during BLE stream (fixes OPEN-015!) */
            audio_backend_a2dp_rx_set_rate(a2dp.sample_rate_hz);
        }
        if (was_streaming) {
            rx_console_record_event("BLE STOP (A2DP stream=%u rate=%lu)",
                                    (unsigned)a2dp.streaming, (unsigned long)a2dp.sample_rate_hz);
        }
    }
}

static void stream_enabled_cb(esp_ble_audio_bap_stream_t *stream)
{
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d] Enabled -> starting Sink ASE", idx);
    esp_err_t err = esp_ble_audio_bap_stream_start(stream);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[SNK #%d] stream_start failed: %d", idx, (int)err);
    }
}

static void stream_started_cb(esp_ble_audio_bap_stream_t *stream)
{
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d] Started", idx);
    if (idx >= 0) {
        s_sinks[idx].started = true;
    }
    refresh_active_stream_state();
}

static void stream_stopped_cb(esp_ble_audio_bap_stream_t *stream, uint8_t reason)
{
    const int idx = find_sink_idx(stream);
    ESP_LOGI(TAG, "[SNK #%d] Stopped (reason=0x%02x)", idx, (unsigned)reason);
    if (idx >= 0) {
        s_sinks[idx].started = false;
    }
    refresh_active_stream_state();
}

static void stream_recv_cb(esp_ble_audio_bap_stream_t *stream,
                           const esp_ble_iso_recv_info_t *info,
                           const uint8_t *data, uint16_t len)
{
    const int idx = find_sink_idx(stream);
    if (idx < 0 || s_free_q == NULL || s_rx_q == NULL) {
        return;
    }
    s_st.rx_sdus++;

    ble_rx_pkt_t *pkt = NULL;
    if (xQueueReceive(s_free_q, &pkt, 0) != pdTRUE || pkt == NULL) {
        s_st.rx_drops++;
        return;
    }

    pkt->stream_idx = (uint8_t)idx;
    pkt->flags      = info ? info->flags : 0u;
    pkt->ts         = (info && (info->flags & ESP_BLE_ISO_FLAGS_TS))
                      ? info->ts
                      : (uint32_t)esp_timer_get_time();
    pkt->len        = (len <= BLE_RX_MAX_SDU_BYTES) ? len : BLE_RX_MAX_SDU_BYTES;
    if (data != NULL && pkt->len > 0u) {
        memcpy(pkt->data, data, pkt->len);
    }

    if (xQueueSend(s_rx_q, &pkt, 0) != pdTRUE) {
        s_st.rx_drops++;
        (void)xQueueSend(s_free_q, &pkt, 0);
    }
}

static esp_ble_audio_bap_stream_ops_t s_stream_ops = {
    .enabled = stream_enabled_cb,
    .started = stream_started_cb,
    .stopped = stream_stopped_cb,
    .recv    = stream_recv_cb,
};

/* ---------------- Advertising & GAP / GATT Callbacks ---------------- */

static void build_ext_adv_data(void)
{
    size_t idx = 0;

    /* Flags: General Discoverable (Dual-Mode: do NOT set NO_BREDR) */
    s_ext_adv_data[idx++] = 0x02u;
    s_ext_adv_data[idx++] = 0x01u; /* AD Flags */
    s_ext_adv_data[idx++] = 0x02u; /* LE General Discoverable Mode */

    /* Appearance: 0x0942 (Headphones / LE Audio Sink) */
    s_ext_adv_data[idx++] = 0x03u;
    s_ext_adv_data[idx++] = 0x19u; /* AD Appearance */
    s_ext_adv_data[idx++] = 0x42u;
    s_ext_adv_data[idx++] = 0x09u;

    /* Incomplete 16-bit Service UUIDs: ASCS (0x184E) + CAS (0x1853) + TMAS (0x1855) + PACS (0x1850) + VCS (0x1844) */
    s_ext_adv_data[idx++] = 0x0Bu;
    s_ext_adv_data[idx++] = 0x02u; /* UUID16_SOME */
    s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_ASCS_VAL & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_ASCS_VAL >> 8) & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_CAS_VAL & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_CAS_VAL >> 8) & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_TMAS_VAL & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_TMAS_VAL >> 8) & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_PACS_VAL & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_PACS_VAL >> 8) & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_VCS_VAL & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_VCS_VAL >> 8) & 0xFFu);

    /* Service Data 16-bit: TMAS (0x1855) Role (UMR | CT) — matches Omni Audio Station */
    {
        const uint16_t tmap_role = (uint16_t)(ESP_BLE_AUDIO_TMAP_ROLE_UMR | ESP_BLE_AUDIO_TMAP_ROLE_CT);
        s_ext_adv_data[idx++] = 0x05u;
        s_ext_adv_data[idx++] = 0x16u; /* Service Data 16-bit */
        s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_TMAS_VAL & 0xFFu);
        s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_TMAS_VAL >> 8) & 0xFFu);
        s_ext_adv_data[idx++] = (uint8_t)(tmap_role & 0xFFu);
        s_ext_adv_data[idx++] = (uint8_t)((tmap_role >> 8) & 0xFFu);
    }

    /* Service Data 16-bit: CAS (0x1853) General Announcement (required by Android CAP Acceptor!) */
    s_ext_adv_data[idx++] = 0x04u;
    s_ext_adv_data[idx++] = 0x16u; /* Service Data 16-bit */
    s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_CAS_VAL & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_CAS_VAL >> 8) & 0xFFu);
    s_ext_adv_data[idx++] = ESP_BLE_AUDIO_UNICAST_ANNOUNCEMENT_GENERAL;

    /* Service Data 16-bit: ASCS Audio Announcement */
    s_ext_adv_data[idx++] = 0x09u;
    s_ext_adv_data[idx++] = 0x16u; /* Service Data 16-bit */
    s_ext_adv_data[idx++] = (uint8_t)(ESP_BLE_AUDIO_UUID_ASCS_VAL & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((ESP_BLE_AUDIO_UUID_ASCS_VAL >> 8) & 0xFFu);
    s_ext_adv_data[idx++] = ESP_BLE_AUDIO_UNICAST_ANNOUNCEMENT_GENERAL;
    s_ext_adv_data[idx++] = (uint8_t)(SINK_CONTEXT & 0xFFu);
    s_ext_adv_data[idx++] = (uint8_t)((SINK_CONTEXT >> 8) & 0xFFu);
    s_ext_adv_data[idx++] = 0x00u; /* Source context lo */
    s_ext_adv_data[idx++] = 0x00u; /* Source context hi */
    s_ext_adv_data[idx++] = 0x00u; /* Metadata len */

    /* Complete Local Name */
    s_ext_adv_data[idx++] = (uint8_t)(LOCAL_BLE_RX_NAME_LEN + 1u);
    s_ext_adv_data[idx++] = 0x09u; /* Complete Name */
    memcpy(&s_ext_adv_data[idx], LOCAL_BLE_RX_NAME, LOCAL_BLE_RX_NAME_LEN);
    idx += LOCAL_BLE_RX_NAME_LEN;

    s_ext_adv_len = idx;
}

static void start_ext_adv_async(void)
{
    if (!s_st.adv_enabled || s_st.connected) {
        return;
    }
    esp_err_t err = esp_ble_gap_ext_adv_set_params(ADV_HANDLE, &s_ext_adv_params);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ext_adv_set_params failed: %s", esp_err_to_name(err));
    }
}

static void ble_gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_EXT_ADV_SET_PARAMS_COMPLETE_EVT:
        if (param->ext_adv_set_params.status == ESP_BT_STATUS_SUCCESS && s_st.adv_enabled) {
            (void)esp_ble_gap_config_ext_adv_data_raw(ADV_HANDLE, (uint16_t)s_ext_adv_len, s_ext_adv_data);
        }
        break;
    case ESP_GAP_BLE_EXT_ADV_DATA_SET_COMPLETE_EVT:
        if (param->ext_adv_data_set.status == ESP_BT_STATUS_SUCCESS && s_st.adv_enabled) {
            (void)esp_ble_gap_ext_adv_start(1, s_ext_adv_inst);
        }
        break;
    case ESP_GAP_BLE_EXT_ADV_START_COMPLETE_EVT:
        if (param->ext_adv_start.status == ESP_BT_STATUS_SUCCESS) {
            s_st.adv_active = true;
            ESP_LOGI(TAG, "BLE Audio Extended Advertising active ('%s')", LOCAL_BLE_RX_NAME);
        } else {
            ESP_LOGE(TAG, "ext_adv_start failed: %d", (int)param->ext_adv_start.status);
        }
        break;
    case ESP_GAP_BLE_EXT_ADV_STOP_COMPLETE_EVT:
        s_st.adv_active = false;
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
    default:
        break;
    }
}

static void iso_gap_app_cb(esp_ble_audio_gap_app_event_t *ev)
{
    switch (ev->type) {
    case ESP_BLE_AUDIO_GAP_EVENT_ACL_CONNECT:
        if (ev->acl_connect.status != 0) {
            ESP_LOGE(TAG, "BLE ACL connect err=%d", (int)ev->acl_connect.status);
            return;
        }
        s_st.connected = true;
        s_st.adv_active = false;
        s_st.conn_handle = ev->acl_connect.conn_handle;
        addr_rev6(s_peer_bda_msb, ev->acl_connect.dst.val);
        memcpy(s_st.peer_addr_msb, s_peer_bda_msb, 6u);
        ESP_LOGI(TAG, "BLE Audio client connected: hdl=%u peer=%02X:%02X:%02X:%02X:%02X:%02X",
                 (unsigned)s_st.conn_handle,
                 s_peer_bda_msb[0], s_peer_bda_msb[1], s_peer_bda_msb[2],
                 s_peer_bda_msb[3], s_peer_bda_msb[4], s_peer_bda_msb[5]);
        rx_console_record_event("BLE CONN hdl=%u %02X:%02X:%02X:%02X:%02X:%02X",
                                (unsigned)s_st.conn_handle,
                                s_peer_bda_msb[0], s_peer_bda_msb[1], s_peer_bda_msb[2],
                                s_peer_bda_msb[3], s_peer_bda_msb[4], s_peer_bda_msb[5]);
        break;

    case ESP_BLE_AUDIO_GAP_EVENT_ACL_DISCONNECT:
        ESP_LOGI(TAG, "BLE Audio client disconnected: hdl=%u reason=0x%02x",
                 (unsigned)ev->acl_disconnect.conn_handle, (unsigned)ev->acl_disconnect.reason);
        rx_console_record_event("BLE DISC hdl=%u reason=0x%02x",
                                (unsigned)ev->acl_disconnect.conn_handle,
                                (unsigned)ev->acl_disconnect.reason);
        s_st.connected = false;
        s_st.conn_handle = 0xFFFFu;
        for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
            s_sinks[i].configured = false;
            s_sinks[i].started = false;
        }
        refresh_active_stream_state();
        if (s_st.adv_enabled) {
            start_ext_adv_async();
        }
        break;

    case ESP_BLE_AUDIO_GAP_EVENT_SECURITY_CHANGE:
        ESP_LOGI(TAG, "BLE security: hdl=%u status=%u lvl=%u bonded=%u",
                 (unsigned)ev->security_change.conn_handle,
                 (unsigned)ev->security_change.status,
                 (unsigned)ev->security_change.sec_level,
                 (unsigned)ev->security_change.bonded);
        break;

    default:
        break;
    }
}

static void iso_gatt_app_cb(esp_ble_audio_gatt_app_event_t *ev)
{
    if (ev->type == ESP_BLE_AUDIO_GATT_EVENT_GATT_MTU_CHANGE) {
        ESP_LOGI(TAG, "BLE ATT MTU=%u (hdl=%u)",
                 (unsigned)ev->gatt_mtu_change.mtu, (unsigned)ev->gatt_mtu_change.conn_handle);
    }
}

/* ---------------- Public API ---------------- */

esp_err_t bt_le_audio_rx_init(void)
{
    if (s_st.initialized) {
        return ESP_OK;
    }

    memset(&s_st, 0, sizeof(s_st));
    s_st.conn_handle = 0xFFFFu;
    s_st.adv_enabled = true;

    s_dec_mtx = xSemaphoreCreateMutex();
    s_free_q  = xQueueCreate(BLE_RX_POOL_SLOTS, sizeof(ble_rx_pkt_t *));
    s_rx_q    = xQueueCreate(BLE_RX_POOL_SLOTS, sizeof(ble_rx_pkt_t *));
    s_pkt_pool = heap_caps_calloc(BLE_RX_POOL_SLOTS, sizeof(ble_rx_pkt_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_ch_pcm[0] = heap_caps_malloc(960u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_ch_pcm[1] = heap_caps_malloc(960u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_stereo_s32 = heap_caps_malloc(960u * 2u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

    if (!s_dec_mtx || !s_free_q || !s_rx_q || !s_pkt_pool || !s_ch_pcm[0] || !s_ch_pcm[1] || !s_stereo_s32) {
        ESP_LOGE(TAG, "Failed to allocate BLE RX decoder buffers");
        return ESP_ERR_NO_MEM;
    }
    for (size_t i = 0; i < BLE_RX_POOL_SLOTS; i++) {
        ble_rx_pkt_t *p = &s_pkt_pool[i];
        (void)xQueueSend(s_free_q, &p, 0);
    }

    /* Keep ble_lc3_rx stack in fast Internal SRAM (liblc3 uses ~8 KB stack for MDCT/FFT!) */
    if (xTaskCreatePinnedToCore(ble_dec_task, "ble_lc3_rx", BLE_DEC_TASK_STACK,
                                NULL, BLE_DEC_TASK_PRIO, &s_dec_task, BLE_DEC_TASK_CORE) != pdPASS) {
        return ESP_FAIL;
    }

    esp_err_t err = esp_ble_gap_register_callback(ble_gap_cb);
    if (err != ESP_OK) return err;

    esp_ble_audio_init_info_t info = {
        .gap_cb  = iso_gap_app_cb,
        .gatt_cb = iso_gatt_app_cb,
    };
    err = esp_ble_audio_common_init(&info);
    if (err != ESP_OK) return err;

#if CONFIG_BT_TMAP
    {
        int terr = esp_ble_audio_tmap_register(ESP_BLE_AUDIO_TMAP_ROLE_UMR | ESP_BLE_AUDIO_TMAP_ROLE_CT);
        ESP_LOGI(TAG, "TMAP (TMAS 0x1855, UMR|CT) register: %d", terr);
    }
#endif

    const esp_ble_audio_pacs_register_param_t pacs_param = {
        .snk_pac = true,
        .snk_loc = true,
        .src_pac = false,
        .src_loc = false,
    };
    err = esp_ble_audio_pacs_register(&pacs_param);
    if (err != ESP_OK) return err;

    const esp_ble_audio_bap_unicast_server_register_param_t us_param = {
        .snk_cnt = MAX_SNK_STREAMS,
        .src_cnt = 0,
    };
    err = esp_ble_audio_bap_unicast_server_register(&us_param);
    if (err != ESP_OK) return err;

    err = esp_ble_audio_bap_unicast_server_register_cb(&s_us_cb);
    if (err != ESP_OK) return err;

#if CONFIG_BT_VCP_VOL_REND
    {
        esp_ble_audio_vcp_vol_rend_register_param_t vcp_param = {
            .step   = 16u,
            .mute   = ESP_BLE_AUDIO_VCP_STATE_UNMUTED,
            .volume = 128u,
            .cb     = &s_vcp_cb,
        };
        esp_err_t verr = esp_ble_audio_vcp_vol_rend_register(&vcp_param);
        ESP_LOGI(TAG, "VCP Volume Renderer (VCS 0x1844) register: %s", esp_err_to_name(verr));
    }
#endif

    /* Register BOTH Standard LC3 and Vendor LC3plus-HR Sink PAC records */
    err = esp_ble_audio_pacs_cap_register(ESP_BLE_AUDIO_DIR_SINK, &s_pacs_cap_lc3);
    if (err != ESP_OK) return err;
    err = esp_ble_audio_pacs_cap_register(ESP_BLE_AUDIO_DIR_SINK, &s_pacs_cap_lc3plus);
    if (err != ESP_OK) return err;

    for (size_t i = 0; i < MAX_SNK_STREAMS; i++) {
        (void)esp_ble_audio_bap_stream_cb_register(&s_sinks[i].stream, &s_stream_ops);
    }

    (void)esp_ble_audio_pacs_set_location(ESP_BLE_AUDIO_DIR_SINK, SINK_LOCATION);
    (void)esp_ble_audio_pacs_set_supported_contexts(ESP_BLE_AUDIO_DIR_SINK, SINK_CONTEXT);
    (void)esp_ble_audio_pacs_set_available_contexts(ESP_BLE_AUDIO_DIR_SINK, SINK_CONTEXT);

    err = esp_ble_audio_common_start(NULL);
    if (err != ESP_OK) return err;

    (void)esp_ble_gap_set_device_name(LOCAL_BLE_RX_NAME);
    build_ext_adv_data();
    start_ext_adv_async();

    s_st.initialized = true;
    ESP_LOGI(TAG, "BLE Audio BAP Unicast Server ready (LC3 + LC3plus-HR, 2 Sink ASEs)");
    return ESP_OK;
}

esp_err_t bt_le_audio_rx_set_adv(bool enable)
{
    if (!s_st.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    s_st.adv_enabled = enable;
    if (enable) {
        if (!s_st.connected && !s_st.adv_active) {
            start_ext_adv_async();
        }
        return ESP_OK;
    }
    if (s_st.adv_active) {
        uint8_t handles[1] = { ADV_HANDLE };
        return esp_ble_gap_ext_adv_stop(1, handles);
    }
    return ESP_OK;
}

esp_err_t bt_le_audio_rx_disconnect(void)
{
    if (!s_st.initialized || !s_st.connected) {
        return ESP_OK;
    }
    return esp_ble_gap_disconnect(s_peer_bda_msb);
}

void bt_le_audio_rx_get_status(ble_audio_rx_status_t *out)
{
    if (out != NULL) {
        *out = s_st;
    }
}

bool bt_le_audio_rx_is_streaming(void)
{
    return s_st.streaming;
}
