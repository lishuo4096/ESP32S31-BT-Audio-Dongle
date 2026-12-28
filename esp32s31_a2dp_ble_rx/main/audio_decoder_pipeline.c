/*
 * Real-Time Multi-Codec A2DP Sink Decoder Pipeline (LDAC / AAC-LC / SBC)
 *
 * Dedicated Core 1 decoder task receives A2DP media payloads via esp_a2d_audio_buff_t,
 * decodes to 16-bit interleaved stereo PCM, and pushes into the ASRC RX ring.
 */

#include "audio_decoder_pipeline.h"
#include "audio_backend_a2dp_rx.h"
#include "bt_le_audio_rx.h"
#include "rx_console.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "aacdecoder_lib.h"
#include "ldacdec.h"
#include "sbc.h"
#include "lhdc_dec.h"
#include "lhdc_imdct.h"
#include "lhdc_entropy_dec.h"
#include "openaptx.h"

static const char *TAG = "dec_pipe";

#define DEC_QUEUE_LEN       32u
#define DEC_TASK_STACK      (64u * 1024u)
#define DEC_TASK_PRIO       15
#define DEC_TASK_CORE       1
#define DEC_PCM_MAX_SAMPLES 2048u

static QueueHandle_t     s_pkt_q = NULL;
static SemaphoreHandle_t s_dec_mtx = NULL;
static TaskHandle_t      s_dec_task = NULL;

static rx_codec_kind_t s_codec = RX_CODEC_SBC;
static uint32_t        s_rate_hz = 44100u;
static uint8_t         s_channels = 2u;
static uint8_t         s_bit_depth = 24u;

static sbc_t             s_sbc;
static ldacdec_t        *s_ldac = NULL;
static HANDLE_AACDECODER s_aac = NULL;
static void             *s_lhdc_ws = NULL;
static lhdc_decoder_t   *s_lhdc = NULL;
static uint8_t          *s_lhdc_frag = NULL;
static size_t            s_lhdc_frag_len = 0;
static uint8_t           s_lhdc_frag_rem = 0;
static struct aptx_context *s_aptx = NULL;
static uint8_t          *s_aptx_pcm24 = NULL;
static int16_t          *s_pcm_buf = NULL;
static int32_t          *s_pcm32_buf = NULL;

static rx_dec_stats_t    s_stats = {
    .active_codec   = RX_CODEC_SBC,
    .sample_rate_hz = 44100u,
    .channels       = 2u,
};
static uint64_t          s_dec_acc_us = 0;
static uint32_t          s_dec_cnt = 0;

const char *rx_codec_kind_str(rx_codec_kind_t codec)
{
    switch (codec) {
    case RX_CODEC_LDAC:    return "LDAC";
    case RX_CODEC_LHDCV5:  return "LHDC-V5";
    case RX_CODEC_APTX_HD: return "aptX-HD";
    case RX_CODEC_APTX:    return "aptX";
    case RX_CODEC_APTX_LL: return "aptX-LL";
    case RX_CODEC_AAC:     return "AAC";
    case RX_CODEC_SBC:     return "SBC";
    default:               return "?";
    }
}

static uint8_t aac_sr_index(uint32_t hz)
{
    switch (hz) {
    case 96000u: return 0u;
    case 88200u: return 1u;
    case 64000u: return 2u;
    case 48000u: return 3u;
    case 44100u: return 4u;
    case 32000u: return 5u;
    case 24000u: return 6u;
    case 22050u: return 7u;
    case 16000u: return 8u;
    default:     return 4u; /* 44100 Hz */
    }
}

static void flush_queue_locked(void)
{
    if (s_pkt_q == NULL) {
        return;
    }
    esp_a2d_audio_buff_t *pkt = NULL;
    while (xQueueReceive(s_pkt_q, &pkt, 0) == pdTRUE) {
        if (pkt != NULL) {
            esp_a2d_audio_buff_free(pkt);
        }
    }
}

static void cleanup_all_decoders_locked(void)
{
    if (s_aac != NULL) {
        aacDecoder_Close(s_aac);
        s_aac = NULL;
    }
    if (s_ldac != NULL) {
        free(s_ldac);
        s_ldac = NULL;
    }
    if (s_lhdc != NULL) {
        lhdc_dec_deinit(s_lhdc);
        s_lhdc = NULL;
    }
    if (s_lhdc_ws != NULL) {
        heap_caps_free(s_lhdc_ws);
        s_lhdc_ws = NULL;
        lhdc_imdct_free_960();
        lhdc_imdct_free_480();
        lhdc_imdct_free_1920();
        lhdc_imdct_free_cos();
        lhdc_dec_free_window();
        lhdc_dec_free_slot_scratch();
        lhdc_entropy_free();
    }
    if (s_lhdc_frag != NULL) {
        free(s_lhdc_frag);
        s_lhdc_frag = NULL;
    }
    s_lhdc_frag_len = 0;
    s_lhdc_frag_rem = 0;
    if (s_aptx != NULL) {
        aptx_finish(s_aptx);
        s_aptx = NULL;
    }
    if (s_aptx_pcm24 != NULL) {
        free(s_aptx_pcm24);
        s_aptx_pcm24 = NULL;
    }
}

static esp_err_t init_active_decoder_locked(rx_codec_kind_t codec, uint32_t rate_hz, uint8_t channels, uint8_t bit_depth)
{
    cleanup_all_decoders_locked();

    s_codec = codec;
    s_rate_hz = rate_hz ? rate_hz : 44100u;
    s_channels = (channels == 1u) ? 1u : 2u;
    s_bit_depth = (bit_depth == 16u) ? 16u : 24u;

    s_stats.active_codec = s_codec;
    s_stats.sample_rate_hz = s_rate_hz;
    s_stats.channels = s_channels;
    s_stats.bit_depth = s_bit_depth;
    s_stats.frame_budget_us = 0u;

    if (codec == RX_CODEC_SBC) {
        sbc_reset(&s_sbc);
        return ESP_OK;
    }

    if (codec == RX_CODEC_LDAC) {
        s_ldac = heap_caps_calloc(1, sizeof(ldacdec_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_ldac == NULL) {
            s_ldac = calloc(1, sizeof(ldacdec_t));
        }
        if (s_ldac == NULL) {
            return ESP_ERR_NO_MEM;
        }
        ldacdecInit(s_ldac);
        return ESP_OK;
    }

    if (codec == RX_CODEC_LHDCV5) {
        const size_t ws_sz = lhdc_dec_get_workspace_size(s_rate_hz, LHDC_DEC_FRAME_5MS);
        s_lhdc_ws = heap_caps_calloc(1, ws_sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!s_lhdc_ws) {
            s_lhdc_ws = heap_caps_calloc(1, ws_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        s_lhdc_frag = heap_caps_malloc(3072u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!s_lhdc_frag) {
            s_lhdc_frag = heap_caps_malloc(3072u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        if (!s_lhdc_ws || !s_lhdc_frag) {
            cleanup_all_decoders_locked();
            return ESP_ERR_NO_MEM;
        }
        lhdc_dec_config_t lcfg = {
            .sample_rate = (s_rate_hz == 96000u) ? LHDC_DEC_SR_96000 :
                           ((s_rate_hz == 44100u) ? LHDC_DEC_SR_44100 : LHDC_DEC_SR_48000),
            .bit_depth = (s_bit_depth == 16u) ? LHDC_DEC_BITDEPTH_16 : LHDC_DEC_BITDEPTH_24,
            .frame_duration = LHDC_DEC_FRAME_5MS,
            .channels = 2,
            .max_frame_bytes = 3072u,
            .lossless_enable = 0,
        };
        s_lhdc = lhdc_dec_init(s_lhdc_ws, &lcfg);
        if (s_lhdc == NULL) {
            ESP_LOGE(TAG, "lhdc_dec_init failed (sr=%lu bd=%u)", (unsigned long)s_rate_hz, (unsigned)s_bit_depth);
            cleanup_all_decoders_locked();
            return ESP_FAIL;
        }
        s_stats.frame_budget_us = 5000u;
        return ESP_OK;
    }

    if (codec == RX_CODEC_APTX_HD || codec == RX_CODEC_APTX || codec == RX_CODEC_APTX_LL) {
        s_aptx = aptx_init((codec == RX_CODEC_APTX_HD) ? 1 : 0);
        s_aptx_pcm24 = heap_caps_malloc(DEC_PCM_MAX_SAMPLES * 6u + 32u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!s_aptx || !s_aptx_pcm24) {
            cleanup_all_decoders_locked();
            return ESP_ERR_NO_MEM;
        }
        return ESP_OK;
    }

    if (codec == RX_CODEC_AAC) {
        s_aac = aacDecoder_Open(TT_MP4_RAW, 1);
        if (s_aac == NULL) {
            ESP_LOGE(TAG, "aacDecoder_Open failed");
            return ESP_FAIL;
        }
        const uint8_t sr_idx = aac_sr_index(s_rate_hz);
        uint8_t asc[2];
        asc[0] = (uint8_t)((2u << 3) | (sr_idx >> 1));
        asc[1] = (uint8_t)(((sr_idx & 1u) << 7) | (s_channels << 3));
        UCHAR *conf_arr[1] = { asc };
        const UINT len_arr[1] = { sizeof(asc) };
        AAC_DECODER_ERROR err = aacDecoder_ConfigRaw(s_aac, conf_arr, len_arr);
        if (err != AAC_DEC_OK) {
            ESP_LOGE(TAG, "aacDecoder_ConfigRaw failed: 0x%x", (unsigned)err);
            aacDecoder_Close(s_aac);
            s_aac = NULL;
            return ESP_FAIL;
        }
        return ESP_OK;
    }

    return ESP_ERR_NOT_SUPPORTED;
}

static void record_dec_timing(uint32_t dt_us)
{
    s_stats.dec_frames++;
    s_dec_acc_us += dt_us;
    s_dec_cnt++;
    if (dt_us > s_stats.dec_max_us) {
        s_stats.dec_max_us = dt_us;
    }
    s_stats.dec_avg_us = (uint32_t)(s_dec_acc_us / s_dec_cnt);
}

static void push_pcm_s16_adapted(const int16_t *pcm, uint32_t samples, uint8_t src_ch)
{
    if (samples == 0u || samples > DEC_PCM_MAX_SAMPLES || s_pcm32_buf == NULL) {
        return;
    }
    if (src_ch == 1u) {
        for (uint32_t i = 0; i < samples; i++) {
            const int32_t m = ((int32_t)pcm[i]) << 16;
            s_pcm32_buf[2u * i] = m;
            s_pcm32_buf[2u * i + 1u] = m;
        }
    } else {
        for (uint32_t i = 0; i < samples * 2u; i++) {
            s_pcm32_buf[i] = ((int32_t)pcm[i]) << 16;
        }
    }
    audio_backend_a2dp_rx_push_pcm((const uint8_t *)s_pcm32_buf, samples * 2u * sizeof(int32_t));
}

static void push_pcm_s32_adapted(int32_t *pcm32, uint32_t samples, uint8_t src_ch)
{
    if (samples == 0u || samples > DEC_PCM_MAX_SAMPLES) {
        return;
    }
    if (src_ch == 1u) {
        for (int32_t i = (int32_t)samples - 1; i >= 0; i--) {
            const int32_t m = pcm32[i];
            pcm32[2 * i] = m;
            pcm32[2 * i + 1] = m;
        }
    }
    audio_backend_a2dp_rx_push_pcm((const uint8_t *)pcm32, samples * 2u * sizeof(int32_t));
}

static void decode_sbc_packet(const uint8_t *data, uint16_t len)
{
    uint32_t off = 0;
    while (off + SBC_PROBE_SIZE <= len) {
        struct sbc_frame frm;
        if (sbc_probe(data + off, &frm) != 0) {
            s_stats.dec_errors++;
            break;
        }
        const unsigned fsz = sbc_get_frame_size(&frm);
        if (fsz == 0u || (off + fsz) > len) {
            s_stats.dec_errors++;
            break;
        }
        const uint32_t frm_samples = (uint32_t)(frm.nblocks * frm.nsubbands);
        if (frm_samples == 0u || frm_samples > DEC_PCM_MAX_SAMPLES) {
            s_stats.dec_errors++;
            break;
        }
        const int64_t t0 = esp_timer_get_time();
        const int rc = sbc_decode(&s_sbc, data + off, fsz, &frm,
                                  s_pcm_buf, 2, s_pcm_buf + 1, 2);
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (rc != 0) {
            s_stats.dec_errors++;
            break;
        }
        if (frm.mode == SBC_MODE_MONO) {
            for (uint32_t i = 0; i < frm_samples; i++) {
                s_pcm_buf[2u * i + 1u] = s_pcm_buf[2u * i];
            }
        }
        push_pcm_s16_adapted(s_pcm_buf, frm_samples, 2u);
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)frm_samples * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
        record_dec_timing(dt);
        off += fsz;
    }
}

static bool lhdcv5_frames_fit_exact(const uint8_t *buf, size_t len)
{
    size_t pos = 0;
    uint32_t cnt = 0;
    while (pos + 2u <= len && cnt < 16u) {
        const uint16_t fhdr = (uint16_t)buf[pos] | ((uint16_t)buf[pos + 1u] << 8);
        const size_t pay = (size_t)(fhdr & 0x3FFu) * 2u;
        if (pay == 0u || pos + 2u + pay > len) {
            return false;
        }
        pos += 2u + pay;
        cnt++;
    }
    return (cnt > 0u && pos == len);
}

static void decode_lhdcv5_packet(const uint8_t *data, uint16_t len)
{
    if (s_lhdc == NULL || s_lhdc_frag == NULL || len < 4u) {
        return;
    }

    /* Standard Savitech LHDC-V5 A2DP media header is 2 bytes: [hdr0, seq].
     * For fragmented packets (hdr0 & 0x80), every fragment carries the 2-byte header.
     * For unfragmented packets, tolerate 1-byte header senders via exact frame-chain check. */
    const uint8_t hdr0 = data[0];
    const uint8_t *src = data + 2;
    size_t src_len = (size_t)len - 2u;

    if ((hdr0 & 0x80u) != 0u) {
        const bool is_first = (hdr0 & 0x40u) != 0u;
        const bool is_last  = (hdr0 & 0x20u) != 0u;
        const uint8_t fcnt  = hdr0 & 0x0Fu;
        if (is_first) {
            s_lhdc_frag_len = 0;
        } else if (s_lhdc_frag_rem == 0u || (fcnt + 1u) != s_lhdc_frag_rem) {
            s_lhdc_frag_len = 0;
            s_lhdc_frag_rem = 0;
            s_stats.dec_errors++;
            return;
        }
        s_lhdc_frag_rem = fcnt;
        if (s_lhdc_frag_len + src_len > 3072u) {
            s_lhdc_frag_len = 0;
            s_lhdc_frag_rem = 0;
            s_stats.dec_errors++;
            return;
        }
        memcpy(s_lhdc_frag + s_lhdc_frag_len, src, src_len);
        s_lhdc_frag_len += src_len;
        if (!is_last && fcnt > 1u) {
            return;
        }
        src = s_lhdc_frag;
        src_len = s_lhdc_frag_len;
        s_lhdc_frag_len = 0;
        s_lhdc_frag_rem = 0;
    } else {
        s_lhdc_frag_len = 0;
        s_lhdc_frag_rem = 0;
        if (!lhdcv5_frames_fit_exact(src, src_len) && lhdcv5_frames_fit_exact(data + 1, (size_t)len - 1u)) {
            src = data + 1;
            src_len = (size_t)len - 1u;
        }
    }

    size_t off = 0u;
    while (off + 2u <= src_len) {
        size_t consumed = 0;
        uint32_t generated = 0;
        lhdc_dec_frame_info_t info;
        memset(&info, 0, sizeof(info));

        const int64_t t0 = esp_timer_get_time();
        lhdc_dec_ret_t ret = lhdc_dec_decode_frame(s_lhdc, src + off, src_len - off,
                                                   s_pcm32_buf, DEC_PCM_MAX_SAMPLES,
                                                   &consumed, &generated, &info);
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (ret != LHDC_DEC_OK || consumed == 0u || generated == 0u) {
            if (s_stats.dec_errors < 3u) {
                rx_console_record_event("LHDC err ret=%d len=%u off=%u h=[%02X %02X %02X %02X]",
                                        (int)ret, (unsigned)len, (unsigned)off,
                                        (unsigned)data[0], (unsigned)data[1],
                                        (len > 2u) ? (unsigned)data[2] : 0u,
                                        (len > 3u) ? (unsigned)data[3] : 0u);
            }
            s_stats.dec_errors++;
            break;
        }
        if (info.bit_depth == 16u) {
            push_pcm_s16_adapted((const int16_t *)s_pcm32_buf, generated, info.channels ? info.channels : 2u);
        } else {
            push_pcm_s32_adapted(s_pcm32_buf, generated, info.channels ? info.channels : 2u);
        }
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)generated * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
        record_dec_timing(dt);
        off += consumed;
    }
}

static void decode_aptx_packet(const uint8_t *data, uint16_t len)
{
    if (s_aptx == NULL || s_aptx_pcm24 == NULL || len == 0u) {
        return;
    }
    const size_t max_out = DEC_PCM_MAX_SAMPLES * 6u + 24u;
    size_t written = 0;
    size_t dropped = 0;
    int synced = 0;

    const int64_t t0 = esp_timer_get_time();
    (void)aptx_decode_sync(s_aptx, data, (size_t)len, s_aptx_pcm24, max_out,
                           &written, &synced, &dropped);
    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

    if (dropped > 0u) {
        s_stats.dec_errors++;
    }
    const uint32_t samples = (uint32_t)(written / 6u);
    if (samples > 0u && samples <= DEC_PCM_MAX_SAMPLES) {
        const uint8_t *src = s_aptx_pcm24;
        for (uint32_t i = 0; i < samples * 2u; i++) {
            s_pcm32_buf[i] = (int32_t)(((uint32_t)src[0] << 8) | ((uint32_t)src[1] << 16) | ((uint32_t)src[2] << 24));
            src += 3;
        }
        push_pcm_s32_adapted(s_pcm32_buf, samples, 2u);
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)samples * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
        record_dec_timing(dt);
    }
}

static void decode_ldac_packet(const uint8_t *data, uint16_t len)
{
    if (s_ldac == NULL) {
        return;
    }
    uint32_t off = 0;
    while (off + 4u <= len) {
        if (data[off] != 0xAAu) {
            if ((off + 1u) < len && data[off + 1u] == 0xAAu) {
                off++;
            } else {
                s_stats.dec_errors++;
                break;
            }
        }
        int used = 0;
        const int64_t t0 = esp_timer_get_time();
        const int rc = ldacDecodeS32(s_ldac, (uint8_t *)(data + off), s_pcm32_buf, &used);
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (rc != 0 || used <= 0 || s_ldac->frame.frameSamples <= 0) {
            s_stats.dec_errors++;
            break;
        }
        const uint32_t smp = (uint32_t)s_ldac->frame.frameSamples;
        const uint8_t ch = (uint8_t)ldacdecGetChannelCount(s_ldac);
        push_pcm_s32_adapted(s_pcm32_buf, smp, ch);
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)smp * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
        record_dec_timing(dt);
        off += (uint32_t)used;
    }
}

static void decode_aac_packet(const uint8_t *data, uint16_t len)
{
    if (s_aac == NULL || len == 0u) {
        return;
    }
    UCHAR *in_ptr = (UCHAR *)data;
    const UINT in_sz = (UINT)len;
    UINT valid = (UINT)len;

    const int64_t t0 = esp_timer_get_time();
    (void)aacDecoder_SetParam(s_aac, AAC_TPDEC_CLEAR_BUFFER, 1);
    AAC_DECODER_ERROR ferr = aacDecoder_Fill(s_aac, &in_ptr, &in_sz, &valid);
    if (ferr != AAC_DEC_OK) {
        if (s_stats.dec_errors < 3u) {
            rx_console_record_event("AAC fill err=0x%x len=%u h=[%02X %02X %02X %02X]",
                                    (unsigned)ferr, (unsigned)len,
                                    (unsigned)data[0], (len > 1u) ? (unsigned)data[1] : 0u,
                                    (len > 2u) ? (unsigned)data[2] : 0u, (len > 3u) ? (unsigned)data[3] : 0u);
        }
        s_stats.dec_errors++;
        return;
    }

    AAC_DECODER_ERROR derr = aacDecoder_DecodeFrame(s_aac, (INT_PCM *)s_pcm_buf, (const INT)(DEC_PCM_MAX_SAMPLES * 2u), 0);
    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
    if (derr == AAC_DEC_NOT_ENOUGH_BITS) {
        return;
    }
    if (derr != AAC_DEC_OK) {
        if (s_stats.dec_errors < 3u) {
            rx_console_record_event("AAC dec err=0x%x len=%u h=[%02X %02X %02X %02X]",
                                    (unsigned)derr, (unsigned)len,
                                    (unsigned)data[0], (len > 1u) ? (unsigned)data[1] : 0u,
                                    (len > 2u) ? (unsigned)data[2] : 0u, (len > 3u) ? (unsigned)data[3] : 0u);
        }
        s_stats.dec_errors++;
        return;
    }

    CStreamInfo *si = aacDecoder_GetStreamInfo(s_aac);
    if (si == NULL || si->frameSize <= 0) {
        s_stats.dec_errors++;
        return;
    }
    const uint8_t ch = (si->numChannels == 1) ? 1u : 2u;
    push_pcm_s16_adapted(s_pcm_buf, (uint32_t)si->frameSize, ch);
    s_stats.frame_budget_us = (uint32_t)(((uint64_t)si->frameSize * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
    record_dec_timing(dt);
}

static void decoder_task(void *arg)
{
    (void)arg;
    esp_a2d_audio_buff_t *pkt = NULL;
    while (1) {
        if (xQueueReceive(s_pkt_q, &pkt, portMAX_DELAY) != pdTRUE || pkt == NULL) {
            continue;
        }
        xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
        if (pkt->data != NULL && pkt->data_len > 0u) {
            switch (s_codec) {
            case RX_CODEC_LDAC:
                decode_ldac_packet(pkt->data, pkt->data_len);
                break;
            case RX_CODEC_LHDCV5:
                decode_lhdcv5_packet(pkt->data, pkt->data_len);
                break;
            case RX_CODEC_APTX_HD:
            case RX_CODEC_APTX:
            case RX_CODEC_APTX_LL:
                decode_aptx_packet(pkt->data, pkt->data_len);
                break;
            case RX_CODEC_AAC:
                decode_aac_packet(pkt->data, pkt->data_len);
                break;
            case RX_CODEC_SBC:
            default:
                decode_sbc_packet(pkt->data, pkt->data_len);
                break;
            }
        }
        xSemaphoreGive(s_dec_mtx);
        esp_a2d_audio_buff_free(pkt);
        pkt = NULL;
    }
}

esp_err_t audio_decoder_pipeline_init(void)
{
    if (s_pkt_q == NULL) {
        s_pkt_q = xQueueCreate(DEC_QUEUE_LEN, sizeof(esp_a2d_audio_buff_t *));
        if (s_pkt_q == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_dec_mtx == NULL) {
        s_dec_mtx = xSemaphoreCreateMutex();
        if (s_dec_mtx == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_pcm_buf == NULL) {
        s_pcm_buf = heap_caps_malloc(DEC_PCM_MAX_SAMPLES * 2u * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_pcm_buf == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_pcm32_buf == NULL) {
        s_pcm32_buf = heap_caps_malloc(DEC_PCM_MAX_SAMPLES * 2u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_pcm32_buf == NULL) {
            s_pcm32_buf = heap_caps_malloc(DEC_PCM_MAX_SAMPLES * 2u * sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        if (s_pcm32_buf == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
    esp_err_t err = init_active_decoder_locked(RX_CODEC_SBC, 44100u, 2u, 16u);
    xSemaphoreGive(s_dec_mtx);
    if (err != ESP_OK) {
        return err;
    }

    if (s_dec_task == NULL) {
        BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(decoder_task, "a2dp_dec", DEC_TASK_STACK,
                                                        NULL, DEC_TASK_PRIO, &s_dec_task, DEC_TASK_CORE,
                                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (ok != pdPASS) {
            return ESP_FAIL;
        }
    }

    ESP_LOGI(TAG, "RX multi-codec decoder pipeline ready (LDAC + AAC-LC + SBC)");
    return ESP_OK;
}

esp_err_t audio_decoder_pipeline_configure(rx_codec_kind_t codec, uint32_t sample_rate_hz, uint8_t channels, uint8_t bit_depth)
{
    if (s_dec_mtx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
    flush_queue_locked();
    s_dec_acc_us = 0;
    s_dec_cnt = 0;
    s_stats.dec_frames = 0;
    s_stats.dec_errors = 0;
    s_stats.dec_avg_us = 0;
    s_stats.dec_max_us = 0;
    esp_err_t err = init_active_decoder_locked(codec, sample_rate_hz, channels, bit_depth);
    xSemaphoreGive(s_dec_mtx);

    ESP_LOGI(TAG, "Configured RX decoder: %s @ %lu Hz, %u ch, %u-bit (%s)",
             rx_codec_kind_str(codec), (unsigned long)sample_rate_hz,
             (unsigned)channels, (unsigned)bit_depth, esp_err_to_name(err));
    return err;
}

void audio_decoder_pipeline_reset(void)
{
    if (s_dec_mtx == NULL) {
        return;
    }
    xSemaphoreTake(s_dec_mtx, portMAX_DELAY);
    flush_queue_locked();
    if (s_codec == RX_CODEC_SBC) {
        sbc_reset(&s_sbc);
    } else if (s_codec == RX_CODEC_AAC && s_aac != NULL) {
        (void)aacDecoder_SetParam(s_aac, AAC_TPDEC_CLEAR_BUFFER, 1);
    } else if ((s_codec == RX_CODEC_APTX_HD || s_codec == RX_CODEC_APTX || s_codec == RX_CODEC_APTX_LL) && s_aptx != NULL) {
        aptx_reset(s_aptx);
    } else if (s_codec == RX_CODEC_LHDCV5) {
        s_lhdc_frag_len = 0;
        s_lhdc_frag_rem = 0;
    }
    xSemaphoreGive(s_dec_mtx);
}

void audio_decoder_pipeline_enqueue(esp_a2d_audio_buff_t *audio_buf)
{
    if (audio_buf == NULL) {
        return;
    }
    if (bt_le_audio_rx_is_streaming()) {
        /* BLE Audio owns UAC2 Capture while streaming; drop Classic A2DP silently */
        esp_a2d_audio_buff_free(audio_buf);
        return;
    }
    if (s_pkt_q == NULL || xQueueSend(s_pkt_q, &audio_buf, 0) != pdTRUE) {
        s_stats.pkt_drops++;
        esp_a2d_audio_buff_free(audio_buf);
    }
}

void audio_decoder_pipeline_get_stats(rx_dec_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    *out_stats = s_stats;
}
