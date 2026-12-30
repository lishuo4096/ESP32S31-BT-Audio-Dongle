/*
 * A2DP / BLE Audio Sink Decoded PCM -> UAC2 USB Capture Audio Backend
 *
 * Architecture (Zero-FPU USB ISR + Core 0 Reusable `s31_asrc` Adaptive Hybrid ASRC):
 *   1. BT/BLE decoder -> 256 KB SPSC Ring in Octal PSRAM (~341 ms @ 96 kHz, 64 ms prefill)
 *   2. Core 0 FreeRTOS `rx_asrc` task (USB-SOF paced, FPU-safe, IRAM -O3):
 *        - Uses standalone `s31_asrc` library:
 *            * Stage 1 (auto when src >= 1.5*dst): 71-tap Half-Band 2x decimator
 *            * Stage 2 (adaptive): 64x32 Kaiser Sinc (<=50 kHz) / 64x12 Kaiser Sinc (>50 kHz)
 *            * Pure 32-bit Q28 phase (zero soft-float double in hot loop) + 4x dual-acc FMA
 *            * Critically-damped (zeta=1.02) EMA Anti-Windup DPLL + Flash-save silent trim
 *        - Writes packed 16/24-bit USB frames into an 8 KB internal-SRAM output ring
 *   3. `tud_audio_tx_done_isr` (Core 1 USB ISR, 100% integer, < 2 us):
 *        - Drains exact constant nominal USB uframe bytes (72 B @ 96 kHz/24-bit).
 */

#include "audio_backend_a2dp_rx.h"
#include "audio_dsp.h"
#include "audio_ring.h"
#include "s31_asrc.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

static const char *TAG = "a2dp_rx_be";

#define RX_RING_BYTES           (262144u) /* 256 KB PSRAM: ~341 ms @ 96k/32b/2ch */
#define RX_USB_RING_BYTES       (8192u)   /* 8 KB internal SRAM: ~14 ms packed USB staging */
#define RX_SRC_FRAME_BYTES      (8u)      /* 32-bit (24-bit left-aligned) stereo interleaved */
#define RX_PREFILL_MS           (64u)     /* 64 ms underrun headroom + 277 ms overrun headroom @ 96 kHz */
#define RX_USB_TARGET_MS        (4u)      /* 4 ms packed USB staging target */
#define RX_ASRC_MAX_BLK_FRAMES  (96u)     /* Max 1 ms block @ 96 kHz */

static audio_ring_t s_ring;
static uint8_t *s_ring_mem = NULL;

static audio_ring_t s_usb_ring;
static uint8_t *s_usb_ring_mem = NULL;
static TaskHandle_t s_asrc_task = NULL;

static audio_format_t s_play_fmt = { .sample_rate = 48000u, .bit_depth = 24u, .channels = 2u, .subslot_bytes = 3u };
static audio_format_t s_cap_fmt  = { .sample_rate = 48000u, .bit_depth = 24u, .channels = 2u, .subslot_bytes = 3u };
static audio_volume_state_t s_cap_vol = { .mute = false, .volume_q8_8_db = 0 };

static volatile bool     s_cap_active = false;
static volatile bool     s_a2dp_streaming = false;
static volatile uint32_t s_a2dp_rate_hz = 44100u;
static volatile bool     s_asrc_enabled = true;
static volatile bool     s_asrc_hb_active = false;
static volatile uint8_t  s_asrc_taps = 0u;
static volatile bool     s_flash_busy = false;
static volatile bool     s_flash_trim_req = false;
static volatile uint32_t s_dpll_hold_ms = 0u;
static volatile bool     s_reset_req = false;
static volatile uint8_t  s_isr_wake_div = 0u;

/* Optional digital BT volume gain (default bypass = 0 dB bit-perfect for THD/SNR measurements) */
static volatile bool     s_vol_dsp_en = false;
static volatile int32_t  s_bt_gain_q15 = 32768; /* 1.0 in Q15 */
static volatile uint8_t  s_bt_vol_255 = 255u;
static volatile bool     s_bt_mute = false;

static int32_t bt_vol255_to_q15(uint8_t vol, bool mute)
{
    if (mute || vol == 0u) return 0;
    if (vol >= 255u) return 32768;
    const double frac = (double)vol / 255.0;
    const double db = -50.0 * (1.0 - frac);
    int32_t q15 = (int32_t)(pow(10.0, db / 20.0) * 32768.0 + 0.5);
    if (q15 > 32768) q15 = 32768;
    if (q15 < 0) q15 = 0;
    return q15;
}

/* Reusable ASRC engine instance (exclusively owned by Core 0 rx_asrc_task) */
static s31_asrc_t s_asrc;
static bool       s_prefilled = false;
static uint32_t   s_consec_under = 0;
static volatile int32_t  s_asrc_trim_ppm = 0;
static volatile uint32_t s_asrc_avg_us = 0u;
static volatile uint32_t s_asrc_max_us = 0u;

static volatile uint64_t s_play_frames = 0;
static volatile uint64_t s_cap_frames = 0;
static volatile uint64_t s_rx_frames = 0;
static volatile uint32_t s_rx_overruns = 0;
static volatile uint32_t s_cap_underruns = 0;
static volatile uint32_t s_cap_peak_abs = 0;

static inline uint32_t abs_i32(int32_t v)
{
    if (v == (-2147483647 - 1)) return 0x80000000u;
    return (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
}

static inline void store_sample_s32(uint8_t *dst, int32_t s32, uint8_t subslot_bytes, uint8_t bit_depth)
{
    if (subslot_bytes == 2u) {
        int32_t rounded = (s32 <= 0x7FFF7FFF) ? (s32 + 0x8000) : 0x7FFFFFFF;
        int16_t s16 = (int16_t)(rounded >> 16);
        dst[0] = (uint8_t)(s16 & 0xFF);
        dst[1] = (uint8_t)((s16 >> 8) & 0xFF);
    } else if (subslot_bytes == 3u) {
        int32_t rounded = (s32 <= 0x7FFFFF7F) ? (s32 + 0x80) : 0x7FFFFFFF;
        int32_t s24 = rounded >> 8;
        dst[0] = (uint8_t)(s24 & 0xFF);
        dst[1] = (uint8_t)((s24 >> 8) & 0xFF);
        dst[2] = (uint8_t)((s24 >> 16) & 0xFF);
    } else {
        int32_t out = (bit_depth == 24u) ? (s32 >> 8) : s32;
        dst[0] = (uint8_t)(out & 0xFF);
        dst[1] = (uint8_t)((out >> 8) & 0xFF);
        dst[2] = (uint8_t)((out >> 16) & 0xFF);
        dst[3] = (uint8_t)((out >> 24) & 0xFF);
    }
}

static void reset_asrc_state(void)
{
    const uint32_t src_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 44100u;
    const uint32_t dst_rate = s_cap_fmt.sample_rate ? s_cap_fmt.sample_rate : 48000u;
    s31_asrc_reset(&s_asrc, src_rate, dst_rate);
    s_prefilled = false;
    s_asrc_trim_ppm = 0;
    s_asrc_hb_active = false;
    s_asrc_taps = s_asrc.taps;
    s_consec_under = 0;
}

static bool pop_src_frame(int32_t *out_l, int32_t *out_r)
{
    int32_t lr[2];
    if (audio_ring_used(&s_ring) < RX_SRC_FRAME_BYTES) {
        return false;
    }
    if (audio_ring_read(&s_ring, (uint8_t *)lr, RX_SRC_FRAME_BYTES) != RX_SRC_FRAME_BYTES) {
        return false;
    }
    *out_l = lr[0];
    *out_r = lr[1];
    return true;
}

/* Feed `s_asrc` directly from `s_ring` via small internal stack chunks (zero PSRAM scratch!) */
static void refill_asrc_from_ring(uint32_t need_s2)
{
    int32_t raw_chunk[128 * 2]; /* 1024 B on stack (fast Internal SRAM) */
    for (int iter = 0; iter < 4; iter++) {
        uint32_t want_raw = s31_asrc_raw_needed_for_stage2(&s_asrc, need_s2);
        if (want_raw == 0u) break;
        if (want_raw > 128u) want_raw = 128u;
        const uint32_t avail_raw = audio_ring_used(&s_ring) / RX_SRC_FRAME_BYTES;
        if (want_raw > avail_raw) want_raw = avail_raw;
        if (s_asrc.use_hb) want_raw &= ~1u;
        if (want_raw == 0u) break;
        (void)audio_ring_read(&s_ring, (uint8_t *)raw_chunk, want_raw * RX_SRC_FRAME_BYTES);
        (void)s31_asrc_feed_s32_interleaved(&s_asrc, raw_chunk, want_raw);
    }
}

static void synthesize_usb_block(uint8_t *dst, size_t n_frames, const audio_format_t *f)
{
    const uint8_t sub = (f->subslot_bytes >= 2u && f->subslot_bytes <= 4u) ? f->subslot_bytes : 3u;
    const uint8_t ch  = (f->channels >= 1u) ? f->channels : 2u;
    const uint32_t out_bpf = (uint32_t)ch * sub;
    const size_t out_bytes = n_frames * out_bpf;

    const uint32_t src_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 44100u;
    const uint32_t dst_rate = f->sample_rate ? f->sample_rate : 48000u;
    if (s_asrc.src_rate_hz != src_rate || s_asrc.dst_rate_hz != dst_rate) {
        s31_asrc_reset(&s_asrc, src_rate, dst_rate);
        s_prefilled = false;
    }
    s_asrc_taps = s_asrc.taps;
    s_asrc_hb_active = (s_asrc_enabled || src_rate != dst_rate) && s_asrc.use_hb;

    const uint32_t used = audio_ring_used(&s_ring);
    uint32_t target_bytes = ((src_rate * RX_PREFILL_MS) / 1000u) * RX_SRC_FRAME_BYTES;
    if (target_bytes > (RX_RING_BYTES / 3u)) {
        target_bytes = RX_RING_BYTES / 3u;
    }

    if (!s_a2dp_streaming && used < RX_SRC_FRAME_BYTES && s_asrc.s2_cnt < s_asrc.taps) {
        reset_asrc_state();
        memset(dst, 0, out_bytes);
        return;
    }

    if (!s_prefilled) {
        if (used < target_bytes) {
            memset(dst, 0, out_bytes);
            return;
        }
        s31_asrc_reset(&s_asrc, src_rate, dst_rate);
        s_prefilled = true;
        s_asrc_trim_ppm = 0;
        s_consec_under = 0;
    }

    /* Update critically-damped DPLL (frozen during Flash writes + 400 ms settle holdoff) */
    bool freeze_dpll = s_flash_busy;
    if (!freeze_dpll && s_dpll_hold_ms > 0u) {
        const uint32_t dec = (uint32_t)((n_frames * 1000u) / (dst_rate ? dst_rate : 48000u));
        const uint32_t step = (dec >= 1u) ? dec : 1u;
        s_dpll_hold_ms = (s_dpll_hold_ms > step) ? (s_dpll_hold_ms - step) : 0u;
        freeze_dpll = true;
    }
    const uint32_t s2_equiv_bytes = s_asrc.s2_cnt * (s_asrc.use_hb ? (RX_SRC_FRAME_BYTES * 2u) : RX_SRC_FRAME_BYTES);
    const double bytes_per_ms = ((double)src_rate * (double)RX_SRC_FRAME_BYTES) / 1000.0;
    const double err_ms = ((double)(used + s2_equiv_bytes) - (double)target_bytes) /
                          ((bytes_per_ms > 64.0) ? bytes_per_ms : 384.0);
    const double trim_ppm = s31_asrc_dpll_update(&s_asrc, (uint32_t)n_frames, err_ms, freeze_dpll);
    s_asrc_trim_ppm = (int32_t)lrint(trim_ppm);

    const bool mute = s_cap_vol.mute;
    uint32_t peak = s_cap_peak_abs;
    uint8_t *p = dst;

    /* Optional Bit-Perfect Async IN bypass (`asrc off` and same rate) */
    if (!s_asrc_enabled && src_rate == dst_rate) {
        for (size_t i = 0; i < n_frames; i++) {
            int32_t out_l = 0, out_r = 0;
            if (!pop_src_frame(&out_l, &out_r)) {
                if (s_a2dp_streaming) {
                    s_cap_underruns++;
                    s_consec_under++;
                    const uint32_t under_thresh = (dst_rate / 50u) ? (dst_rate / 50u) : 960u;
                    if (s_consec_under >= under_thresh) {
                        reset_asrc_state();
                        memset(p, 0, (n_frames - i) * out_bpf);
                        return;
                    }
                }
                out_l = 0;
                out_r = 0;
            } else {
                s_consec_under = 0;
            }
            if (mute) {
                out_l = 0;
                out_r = 0;
            } else {
                const uint32_t pl = abs_i32(out_l) >> 16;
                const uint32_t pr = abs_i32(out_r) >> 16;
                if (pl > peak) peak = pl;
                if (pr > peak) peak = pr;
            }
            store_sample_s32(p, out_l, sub, f->bit_depth);
            if (ch >= 2u) {
                store_sample_s32(p + sub, out_r, sub, f->bit_depth);
            }
            p += out_bpf;
        }
        s_cap_peak_abs = peak;
        return;
    }

    const int64_t t0 = esp_timer_get_time();

    const uint32_t need_s2 = s31_asrc_stage2_needed(&s_asrc, (uint32_t)n_frames, trim_ppm);
    refill_asrc_from_ring(need_s2);

    int32_t out_lr[RX_ASRC_MAX_BLK_FRAMES * 2u];
    if (!s31_asrc_process_s32_interleaved(&s_asrc, out_lr, (uint32_t)n_frames, trim_ppm)) {
        if (s_a2dp_streaming) {
            s_cap_underruns += (uint32_t)n_frames;
            s_consec_under += (uint32_t)n_frames;
            const uint32_t under_thresh = (dst_rate / 50u) ? (dst_rate / 50u) : 960u;
            if (s_consec_under >= under_thresh) {
                reset_asrc_state();
            }
        }
        memset(dst, 0, out_bytes);
        return;
    }
    s_consec_under = 0;

    for (size_t i = 0; i < n_frames; i++) {
        int32_t ol = mute ? 0 : out_lr[2u * i];
        int32_t or_ = mute ? 0 : out_lr[2u * i + 1u];
        if (!mute) {
            const uint32_t pkl = abs_i32(ol) >> 16;
            const uint32_t pkr = abs_i32(or_) >> 16;
            if (pkl > peak) peak = pkl;
            if (pkr > peak) peak = pkr;
        }
        store_sample_s32(p, ol, sub, f->bit_depth);
        if (ch >= 2u) {
            store_sample_s32(p + sub, or_, sub, f->bit_depth);
        }
        p += out_bpf;
    }

    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
    const uint32_t prev_avg = s_asrc_avg_us;
    s_asrc_avg_us = (prev_avg == 0u) ? dt : ((prev_avg * 15u + dt) >> 4);
    if (dt > s_asrc_max_us) {
        s_asrc_max_us = dt;
    }
    s_cap_peak_abs = peak;
}

static void rx_asrc_task(void *arg)
{
    (void)arg;
    static uint8_t blk_buf[RX_ASRC_MAX_BLK_FRAMES * 2u * 4u];

    while (1) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));

        if (s_reset_req) {
            if (s_ring_mem) {
                const uint32_t stale = audio_ring_used(&s_ring);
                if (stale > 0u) {
                    audio_ring_drop(&s_ring, stale);
                }
            }
            if (s_usb_ring_mem) {
                audio_ring_reset(&s_usb_ring);
            }
            reset_asrc_state();
            s_reset_req = false;
        }

        if (s_flash_trim_req && s_ring_mem) {
            s_flash_trim_req = false;
            const uint32_t src_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 44100u;
            uint32_t target_bytes = ((src_rate * RX_PREFILL_MS) / 1000u) * RX_SRC_FRAME_BYTES;
            if (target_bytes > (RX_RING_BYTES / 3u)) target_bytes = RX_RING_BYTES / 3u;
            const uint32_t used = audio_ring_used(&s_ring);
            if (used > target_bytes) {
                const uint32_t drop = (used - target_bytes) & ~(uint32_t)(RX_SRC_FRAME_BYTES - 1u);
                if (drop > 0u) {
                    audio_ring_drop(&s_ring, drop);
                }
            }
            s31_asrc_dpll_clear_transient(&s_asrc);
        }

        if (!s_cap_active || !s_ring_mem || !s_usb_ring_mem) {
            continue;
        }

        const audio_format_t f = s_cap_fmt;
        const uint32_t dst_rate = f.sample_rate ? f.sample_rate : 48000u;
        const uint8_t sub = (f.subslot_bytes >= 2u && f.subslot_bytes <= 4u) ? f.subslot_bytes : 3u;
        const uint8_t ch  = (f.channels >= 1u) ? f.channels : 2u;
        const uint32_t out_bpf = (uint32_t)ch * sub;
        uint32_t blk_frames = dst_rate / 1000u;
        if (blk_frames < 16u) blk_frames = 16u;
        if (blk_frames > RX_ASRC_MAX_BLK_FRAMES) blk_frames = RX_ASRC_MAX_BLK_FRAMES;
        const uint32_t blk_bytes = blk_frames * out_bpf;
        const uint32_t target_usb_bytes = blk_bytes * RX_USB_TARGET_MS;

        int guard = 0;
        while (s_cap_active && !s_reset_req && guard++ < 8 &&
               audio_ring_used(&s_usb_ring) < target_usb_bytes &&
               audio_ring_free(&s_usb_ring) >= blk_bytes) {
            synthesize_usb_block(blk_buf, blk_frames, &f);
            audio_ring_write(&s_usb_ring, blk_buf, blk_bytes);
        }
    }
}

static esp_err_t be_init(void)
{
    s31_asrc_init_tables();

    if (s_ring_mem == NULL) {
        s_ring_mem = heap_caps_malloc(RX_RING_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_ring_mem == NULL) {
            s_ring_mem = heap_caps_malloc(RX_RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }
        if (s_ring_mem == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_usb_ring_mem == NULL) {
        s_usb_ring_mem = heap_caps_malloc(RX_USB_RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_usb_ring_mem == NULL) {
            s_usb_ring_mem = heap_caps_malloc(RX_USB_RING_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        if (s_usb_ring_mem == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    audio_ring_init(&s_ring, s_ring_mem, RX_RING_BYTES);
    audio_ring_init(&s_usb_ring, s_usb_ring_mem, RX_USB_RING_BYTES);
    reset_asrc_state();

    {
        nvs_handle_t h = 0;
        if (nvs_open("rx_cfg", NVS_READONLY, &h) == ESP_OK) {
            uint8_t v = 0;
            if (nvs_get_u8(h, "vol_dsp", &v) == ESP_OK) {
                s_vol_dsp_en = (v != 0u);
            }
            nvs_close(h);
        }
    }

    if (s_asrc_task == NULL) {
        /* 6144 B stack on Core 0 holds 1 KB raw chunk + 1.5 KB HB71 stack scratch comfortably */
        if (xTaskCreatePinnedToCore(rx_asrc_task, "rx_asrc", 6144, NULL, 12, &s_asrc_task, 0) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create rx_asrc task");
            return ESP_FAIL;
        }
    }

    ESP_LOGI(TAG, "A2DP RX -> UAC2 Capture ready (%u KB PSRAM ring, s31_asrc HB71+Adaptive 64x32/12 Q28, vol=%s)",
             (unsigned)(RX_RING_BYTES / 1024u), s_vol_dsp_en ? "dsp" : "bypass");
    return ESP_OK;
}

static void be_deinit(void)
{
    if (s_ring_mem) {
        free(s_ring_mem);
        s_ring_mem = NULL;
    }
    if (s_usb_ring_mem) {
        free(s_usb_ring_mem);
        s_usb_ring_mem = NULL;
    }
}

static esp_err_t be_set_play_format(const audio_format_t *fmt)
{
    if (fmt) {
        s_play_fmt = *fmt;
    }
    return ESP_OK;
}

static esp_err_t be_set_cap_format(const audio_format_t *fmt)
{
    if (fmt) {
        s_cap_fmt = *fmt;
        s_reset_req = true;
        if (s_asrc_task) {
            xTaskNotifyGive(s_asrc_task);
        }
    }
    return ESP_OK;
}

static void be_set_play_active(bool active)
{
    (void)active;
}

static void be_set_cap_active(bool active)
{
    s_cap_active = active;
    s_reset_req = true;
    if (s_asrc_task) {
        xTaskNotifyGive(s_asrc_task);
    }
}

static void be_set_play_volume(const audio_volume_state_t *vol)
{
    (void)vol;
}

static void be_set_cap_volume(const audio_volume_state_t *vol)
{
    if (vol) {
        s_cap_vol = *vol;
    }
}

static size_t be_play_consume_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt)
{
    (void)data;
    const uint32_t bpf = (fmt && fmt->channels && fmt->subslot_bytes)
                             ? ((uint32_t)fmt->channels * fmt->subslot_bytes)
                             : ((uint32_t)s_play_fmt.channels * s_play_fmt.subslot_bytes);
    if (bpf > 0u) {
        s_play_frames += bytes / bpf;
    }
    return bytes;
}

/* Called from Core 1 USB ISO IN ISR (tud_audio_tx_done_isr): 100% integer, ZERO FPU, < 2 us */
static size_t IRAM_ATTR be_cap_produce_pcm(uint8_t *dst, size_t max_bytes, const audio_format_t *fmt)
{
    const audio_format_t *f = fmt ? fmt : &s_cap_fmt;
    const uint8_t sub = (f->subslot_bytes >= 2u && f->subslot_bytes <= 4u) ? f->subslot_bytes : 3u;
    const uint8_t ch  = (f->channels >= 1u) ? f->channels : 2u;
    const uint32_t out_bpf = (uint32_t)ch * sub;
    const size_t n_frames = max_bytes / out_bpf;
    const size_t out_bytes = n_frames * out_bpf;
    if (out_bytes == 0u || s_usb_ring_mem == NULL) {
        return 0u;
    }

    if (s_reset_req) {
        memset(dst, 0, out_bytes);
        s_cap_frames += n_frames;
        if (s_asrc_task != NULL) {
            BaseType_t hp = pdFALSE;
            vTaskNotifyGiveFromISR(s_asrc_task, &hp);
            if (hp == pdTRUE) portYIELD_FROM_ISR();
        }
        return out_bytes;
    }

    const uint32_t avail = audio_ring_used(&s_usb_ring);
    if (avail >= out_bytes) {
        (void)audio_ring_read(&s_usb_ring, dst, (uint32_t)out_bytes);
    } else {
        if (avail > 0u) {
            (void)audio_ring_read(&s_usb_ring, dst, avail);
        }
        memset(dst + avail, 0, out_bytes - avail);
    }
    s_cap_frames += n_frames;

    const uint32_t dst_rate = f->sample_rate ? f->sample_rate : 48000u;
    const uint32_t target_usb_bytes = ((dst_rate / 1000u) * out_bpf) * RX_USB_TARGET_MS;
    const uint32_t rem = (avail > out_bytes) ? (avail - (uint32_t)out_bytes) : 0u;
    if (s_asrc_task != NULL && (rem < target_usb_bytes)) {
        s_isr_wake_div++;
        if (s_isr_wake_div >= 4u || rem < (target_usb_bytes / 2u)) {
            s_isr_wake_div = 0u;
            BaseType_t hp = pdFALSE;
            vTaskNotifyGiveFromISR(s_asrc_task, &hp);
            if (hp == pdTRUE) portYIELD_FROM_ISR();
        }
    }

    return out_bytes;
}

static void be_get_stats(audio_backend_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    out_stats->play_frames = s_play_frames;
    out_stats->cap_frames = s_cap_frames;
    out_stats->play_overruns = s_rx_overruns;
    out_stats->cap_underruns = s_cap_underruns;
    out_stats->loopback_ring_used = s_ring_mem ? audio_ring_used(&s_ring) : 0u;
    out_stats->play_peak_abs = 0u;
    out_stats->cap_peak_abs = s_cap_peak_abs;
}

static const audio_backend_ops_t s_rx_ops = {
    .init = be_init,
    .deinit = be_deinit,
    .set_play_format = be_set_play_format,
    .set_cap_format = be_set_cap_format,
    .set_play_active = be_set_play_active,
    .set_cap_active = be_set_cap_active,
    .set_play_volume = be_set_play_volume,
    .set_cap_volume = be_set_cap_volume,
    .play_consume_pcm = be_play_consume_pcm,
    .cap_produce_pcm = be_cap_produce_pcm,
    .get_stats = be_get_stats,
};

const audio_backend_ops_t *audio_backend_stub_get_ops(void)
{
    return &s_rx_ops;
}

static const audio_backend_ops_t *s_ops = NULL;

void audio_backend_register(const audio_backend_ops_t *ops)
{
    s_ops = ops;
}

esp_err_t audio_backend_init(void)
{
    return (s_ops && s_ops->init) ? s_ops->init() : ESP_OK;
}

void audio_backend_deinit(void)
{
    if (s_ops && s_ops->deinit) {
        s_ops->deinit();
    }
}

esp_err_t audio_backend_set_play_format(const audio_format_t *fmt)
{
    return (s_ops && s_ops->set_play_format) ? s_ops->set_play_format(fmt) : ESP_OK;
}

esp_err_t audio_backend_set_cap_format(const audio_format_t *fmt)
{
    return (s_ops && s_ops->set_cap_format) ? s_ops->set_cap_format(fmt) : ESP_OK;
}

void audio_backend_set_play_active(bool active)
{
    if (s_ops && s_ops->set_play_active) {
        s_ops->set_play_active(active);
    }
}

void audio_backend_set_cap_active(bool active)
{
    if (s_ops && s_ops->set_cap_active) {
        s_ops->set_cap_active(active);
    }
}

void audio_backend_set_play_volume(const audio_volume_state_t *vol)
{
    if (s_ops && s_ops->set_play_volume) {
        s_ops->set_play_volume(vol);
    }
}

void audio_backend_set_cap_volume(const audio_volume_state_t *vol)
{
    if (s_ops && s_ops->set_cap_volume) {
        s_ops->set_cap_volume(vol);
    }
}

size_t audio_backend_play_consume_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt)
{
    return (s_ops && s_ops->play_consume_pcm) ? s_ops->play_consume_pcm(data, bytes, fmt) : bytes;
}

size_t audio_backend_cap_produce_pcm(uint8_t *dst, size_t max_bytes, const audio_format_t *fmt)
{
    if (s_ops && s_ops->cap_produce_pcm) {
        return s_ops->cap_produce_pcm(dst, max_bytes, fmt);
    }
    memset(dst, 0, max_bytes);
    return max_bytes;
}

void audio_backend_get_stats(audio_backend_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    if (s_ops && s_ops->get_stats) {
        s_ops->get_stats(out_stats);
    } else {
        memset(out_stats, 0, sizeof(*out_stats));
    }
}

void audio_backend_a2dp_rx_set_rate(uint32_t sample_rate_hz)
{
    if (sample_rate_hz >= 8000u && sample_rate_hz <= 96000u) {
        if (s_a2dp_rate_hz != sample_rate_hz) {
            s_a2dp_rate_hz = sample_rate_hz;
            s_reset_req = true;
            if (s_asrc_task) {
                xTaskNotifyGive(s_asrc_task);
            }
        }
    }
}

void audio_backend_a2dp_rx_set_vol_dsp_mode(bool enable_dsp)
{
    s_vol_dsp_en = enable_dsp;
    nvs_handle_t h = 0;
    if (nvs_open("rx_cfg", NVS_READWRITE, &h) == ESP_OK) {
        audio_backend_a2dp_rx_set_flash_busy(true);
        (void)nvs_set_u8(h, "vol_dsp", enable_dsp ? 1u : 0u);
        (void)nvs_commit(h);
        audio_backend_a2dp_rx_set_flash_busy(false);
        nvs_close(h);
    }
}

bool audio_backend_a2dp_rx_get_vol_dsp_mode(void)
{
    return s_vol_dsp_en;
}

void audio_backend_a2dp_rx_set_flash_busy(bool busy)
{
    if (busy) {
        s_flash_busy = true;
    } else {
        s_flash_trim_req = true;
        s_dpll_hold_ms = 400u;
        s_flash_busy = false;
        if (s_asrc_task) {
            xTaskNotifyGive(s_asrc_task);
        }
    }
}

void audio_backend_a2dp_rx_set_asrc_enable(bool enable)
{
    s_asrc_enabled = enable;
    s_reset_req = true;
    if (s_asrc_task) {
        xTaskNotifyGive(s_asrc_task);
    }
}

bool audio_backend_a2dp_rx_get_asrc_enable(void)
{
    return s_asrc_enabled;
}

void audio_backend_a2dp_rx_set_bt_volume(uint8_t vol_0_255, bool mute)
{
    s_bt_vol_255 = vol_0_255;
    s_bt_mute = mute;
    s_bt_gain_q15 = bt_vol255_to_q15(vol_0_255, mute);
    const float vol_db = (mute || vol_0_255 == 0u)
                             ? -60.0f
                             : (-50.0f * (1.0f - ((float)vol_0_255 / 255.0f)));
    audio_dsp_set_playback_volume_db(vol_db);
}

void audio_backend_a2dp_rx_set_streaming(bool streaming)
{
    s_a2dp_streaming = streaming;
    if (!streaming && s_ring_mem) {
        s_reset_req = true;
        if (s_asrc_task) {
            xTaskNotifyGive(s_asrc_task);
        }
    }
}

void audio_backend_a2dp_rx_push_pcm(const uint8_t *data, size_t bytes)
{
    if (data == NULL || bytes == 0u || s_ring_mem == NULL || !s_cap_active) {
        return;
    }
    const size_t aligned = bytes & ~(size_t)(RX_SRC_FRAME_BYTES - 1u);
    if (aligned == 0u) {
        return;
    }

    const int32_t gain = s_vol_dsp_en ? s_bt_gain_q15 : 32768;
    const bool dsp_on = audio_dsp_is_enabled();
    const uint32_t dsp_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 48000u;
    const uint8_t *src_ptr = data;
    size_t remaining = aligned;
    int32_t work_buf[256]; /* 128 stereo frames = 1024 B */

    while (remaining > 0u) {
        const bool need_work = (gain != 32768) || dsp_on;
        const size_t chunk = (need_work && remaining > sizeof(work_buf)) ? sizeof(work_buf) : remaining;
        const uint8_t *write_ptr = src_ptr;
        if (need_work) {
            const int32_t *in32 = (const int32_t *)src_ptr;
            const size_t n_smp = chunk / sizeof(int32_t);
            if (gain != 32768) {
                for (size_t i = 0; i < n_smp; i++) {
                    work_buf[i] = (int32_t)(((int64_t)in32[i] * gain) >> 15);
                }
            } else {
                memcpy(work_buf, src_ptr, chunk);
            }
            if (dsp_on) {
                audio_dsp_process_s32(work_buf, (uint32_t)(chunk / RX_SRC_FRAME_BYTES), dsp_rate);
            }
            write_ptr = (const uint8_t *)work_buf;
        }
        const uint32_t free_b = audio_ring_free(&s_ring);
        if (free_b < chunk) {
            s_rx_overruns++;
            const uint32_t writable = free_b & ~(uint32_t)(RX_SRC_FRAME_BYTES - 1u);
            if (writable > 0u) {
                audio_ring_write(&s_ring, write_ptr, writable);
                s_rx_frames += writable / RX_SRC_FRAME_BYTES;
            }
            return;
        }
        audio_ring_write(&s_ring, write_ptr, (uint32_t)chunk);
        s_rx_frames += chunk / RX_SRC_FRAME_BYTES;
        src_ptr += chunk;
        remaining -= chunk;
    }
}

int32_t audio_backend_a2dp_rx_get_async_trim_ppm(uint32_t cap_rate_hz)
{
    if (s_asrc_enabled || !s_a2dp_streaming || !s_prefilled) {
        return 0;
    }
    const uint32_t src_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 44100u;
    if (src_rate != cap_rate_hz) {
        return 0;
    }
    return s_asrc_trim_ppm;
}

void audio_backend_a2dp_rx_get_info(a2dp_rx_backend_info_t *out)
{
    if (out == NULL) {
        return;
    }
    out->rx_frames = s_rx_frames;
    out->cap_frames = s_cap_frames;
    out->rx_overruns = s_rx_overruns;
    out->cap_underruns = s_cap_underruns;
    out->ring_used_bytes = s_ring_mem ? audio_ring_used(&s_ring) : 0u;
    out->a2dp_rate_hz = s_a2dp_rate_hz;
    out->cap_rate_hz = s_cap_fmt.sample_rate;
    out->cap_bits = s_cap_fmt.bit_depth;
    out->asrc_trim_ppm = s_asrc_trim_ppm;
    out->asrc_avg_us = s_asrc_avg_us;
    out->asrc_max_us = s_asrc_max_us;
    out->asrc_taps = s_asrc_taps;
    out->asrc_hb_active = s_asrc_hb_active;
    out->a2dp_streaming = s_a2dp_streaming;
    out->cap_active = s_cap_active;
}
