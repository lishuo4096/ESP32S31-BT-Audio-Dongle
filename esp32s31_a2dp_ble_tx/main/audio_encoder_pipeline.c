/*
 * Real-Time Audio Encoder Pipeline
 *   - 128 KB PSRAM ring storing canonical 32-bit stereo PCM (24-bit left-aligned)
 *   - Linear phase resampler when USB Play rate != negotiated BT codec rate
 *   - Encoders: LDAC (libldac), AAC-LC (fdk-aac), SBC (libsbc)
 *   - Core 1 encoder task with esp_timer pacing and retry handling
 */

#include "audio_encoder_pipeline.h"
#include "audio_dsp.h"
#include "audio_ring.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_a2dp_api.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "ldacBT.h"
#include "aacenc_lib.h"
#include "sbc.h"
#include "lhdcv5_enc.h"
#include "openaptx.h"

static const char *TAG = "enc_pipe";

#define PCM_RING_BYTES          (128u * 1024u) /* Power of two: ~170 ms @ 96k stereo s32 */
#define ENC_TASK_STACK          (24u * 1024u)
#define ENC_TASK_PRIO           10
#define ENC_TASK_CORE           1
#define SINE_LUT_SIZE           256u
#define SEND_RETRY_MAX          8u
#define SEND_RETRY_DELAY_MS     2u

static portMUX_TYPE s_pipe_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t     *s_ring_storage = NULL;
static audio_ring_t s_ring;
static EXT_RAM_BSS_ATTR int32_t s_sine_lut[SINE_LUT_SIZE];

static volatile audio_pipe_source_t s_source = AUDIO_PIPE_SRC_USB;
static volatile bool     s_usb_active = false;
static volatile uint32_t s_usb_rate_hz = 48000u;
static volatile uint8_t  s_usb_bits = 24u;
static volatile bool     s_usb_mute = false;
static volatile int32_t  s_usb_gain_q15 = 32768; /* 1.0 in Q15 */

static volatile bool     s_run = false;
static TaskHandle_t      s_enc_task = NULL;
static SemaphoreHandle_t s_stop_sem = NULL;
static bt_a2dp_status_t  s_active_cfg;
static volatile bool     s_ldac_eqmid_dirty = false;
static volatile bt_ldac_eqmid_t s_pending_eqmid = BT_LDAC_EQMID_HQ;
static volatile bool     s_lhdc_qual_dirty = false;
static volatile uint8_t  s_pending_lhdc_qual = LHDC_QUALITY_HIGH;
static volatile bool     s_aac_params_dirty = false;
static volatile uint32_t s_pending_aac_br = 256000u;
static volatile bool     s_pending_aac_vbr = false;
static volatile bool     s_pending_aac_force = false;

static audio_pipe_stats_t s_stats;

static void init_sine_lut(void)
{
    const double two_pi = 6.28318530717958647692;
    /* -12 dBFS amplitude */
    const double amp = 0.25 * (double)INT32_MAX;
    for (uint32_t i = 0; i < SINE_LUT_SIZE; i++) {
        s_sine_lut[i] = (int32_t)(sin(two_pi * (double)i / (double)SINE_LUT_SIZE) * amp);
    }
}

static int32_t db_q8_to_q15(int16_t db_q8)
{
    if (db_q8 >= 0) {
        return 32768;
    }
    if (db_q8 <= (-90 * 256)) {
        return 0;
    }
    const double db = (double)db_q8 / 256.0;
    const double lin = pow(10.0, db / 20.0);
    int32_t q15 = (int32_t)(lin * 32768.0 + 0.5);
    if (q15 > 32768) q15 = 32768;
    if (q15 < 0) q15 = 0;
    return q15;
}

/* ---------------- Bit-Perfect / Catmull-Rom Rate Adapter ---------------- */
/* ---------------- Two-Stage Hybrid Resampler (IRAM + -O3) ----------------
 * Stage 1 (when usb_rate >= 1.5 * bt_rate, e.g. 96k->48k / 96k->44.1k / 88.2k->44.1k):
 *   71-tap Half-Band Kaiser FIR (beta=9.5): ONLY 18 non-zero symmetric FMAs/ch!
 *   Passband 0..20 kHz ripple +/-0.0011 dB; Stopband 30..48 kHz <= -96.6 dB.
 * Stage 2 (any fractional ratio or +/-35 ppm drift trim, e.g. 48k<->44.1k, 48k+/-35ppm):
 *   64-phase x 24-tap Windowed-Sinc Polyphase FIR (beta=8.2, fc=0.460) + Linear Phase Interp.
 *   6.1 KB table computed once at init; bulk ring pull (1 lock/frame instead of 96,000/s!). */
#define HB_HALF_TAPS        18u     /* 71-tap symmetric Half-Band => 18 odd pairs + center 0.5 */
#define HB_HISTORY_LEN      71u
#define POLY_PHASES         64u
#define POLY_TAPS           24u
#define POLY_HALF_TAPS      (POLY_TAPS / 2u)
#define RS_IN_CHUNK_MAX     2304u   /* Enough for 1024*2.18 + margin in one bulk ring read */

static const float s_hb71_odd[HB_HALF_TAPS] = {
    +0.3171440989f, /* h[ 1] */
    -0.1026523593f, /* h[ 3] */
    +0.0580588244f, /* h[ 5] */
    -0.0379279088f, /* h[ 7] */
    +0.0261530887f, /* h[ 9] */
    -0.0183668003f, /* h[11] */
    +0.0128934905f, /* h[13] */
    -0.0089408589f, /* h[15] */
    +0.0060699982f, /* h[17] */
    -0.0040031211f, /* h[19] */
    +0.0025442927f, /* h[21] */
    -0.0015443632f, /* h[23] */
    +0.0008849539f, /* h[25] */
    -0.0004709927f, /* h[27] */
    +0.0002269719f, /* h[29] */
    -0.0000945963f, /* h[31] */
    +0.0000307270f, /* h[33] */
    -0.0000051866f, /* h[35] */
};

static float s_poly_tbl[POLY_PHASES + 1u][POLY_TAPS];
static bool  s_poly_ready = false;

/* Shared scratch buffers for bulk pull (owned exclusively by Core 1 encoder / BLE pull) */
static EXT_RAM_BSS_ATTR int32_t s_rs_raw_lr[RS_IN_CHUNK_MAX * 2u];
static EXT_RAM_BSS_ATTR float   s_rs_s1_l[HB_HISTORY_LEN + RS_IN_CHUNK_MAX];
static EXT_RAM_BSS_ATTR float   s_rs_s1_r[HB_HISTORY_LEN + RS_IN_CHUNK_MAX];
static EXT_RAM_BSS_ATTR float   s_rs_s2_l[POLY_TAPS + RS_IN_CHUNK_MAX];
static EXT_RAM_BSS_ATTR float   s_rs_s2_r[POLY_TAPS + RS_IN_CHUNK_MAX];

static double bessel_i0(double x)
{
    double s = 1.0, t = 1.0;
    for (int k = 1; k < 28; k++) {
        const double r = (x * 0.5) / (double)k;
        t *= r * r;
        s += t;
        if (t < 1e-15) break;
    }
    return s;
}

static void init_polyphase_table(void)
{
    if (s_poly_ready) return;
    const double fc = 0.460;
    const double beta = 8.2;
    const double inv_i0 = 1.0 / bessel_i0(beta);
    const double pi = 3.14159265358979323846;

    for (uint32_t p = 0; p <= POLY_PHASES; p++) {
        const double frac = (double)p / (double)POLY_PHASES;
        double sum = 0.0;
        double tmp[POLY_TAPS];
        for (uint32_t k = 0; k < POLY_TAPS; k++) {
            const double t = ((double)k - (double)(POLY_HALF_TAPS - 1u)) - frac;
            const double sinc = (fabs(t) < 1e-12) ? (2.0 * fc) : (sin(2.0 * pi * fc * t) / (pi * t));
            const double u = t / ((double)POLY_HALF_TAPS);
            double w = 0.0;
            if (fabs(u) < 1.0) {
                w = bessel_i0(beta * sqrt(1.0 - u * u)) * inv_i0;
            }
            tmp[k] = sinc * w;
            sum += tmp[k];
        }
        const double inv_s = (sum > 1e-12) ? (1.0 / sum) : 1.0;
        for (uint32_t k = 0; k < POLY_TAPS; k++) {
            s_poly_tbl[p][k] = (float)(tmp[k] * inv_s);
        }
    }
    s_poly_ready = true;
}

typedef struct {
    uint32_t src_rate;
    uint32_t dst_rate;
    bool     use_hb;
    uint32_t phase_q24;
    float    hb_hist_l[HB_HISTORY_LEN];
    float    hb_hist_r[HB_HISTORY_LEN];
    float    s2_hist_l[POLY_TAPS];
    float    s2_hist_r[POLY_TAPS];
    uint32_t s2_avail;      /* Extra stage-2 samples carried over to next block */
    bool     primed;
    bool     prefilled;
    uint32_t low_wait_ms;
    int32_t  rate_trim_ppm;
    int64_t  drift_err_int;
    uint32_t tone_phase_q24;
} pcm_pull_ctx_t;

static inline int32_t IRAM_ATTR clamp_f_to_s32(float v)
{
    if (v > 2147483520.0f) return 2147483520;
    if (v < -2147483648.0f) return (-2147483647 - 1);
    return (int32_t)v;
}

/* 71-tap Half-Band 2x decimator: 18 symmetric FMAs + 0.5 center tap per channel */
static void IRAM_ATTR hb71_decimate_2x(const float * __restrict xl, const float * __restrict xr,
                                       float * __restrict yl, float * __restrict yr,
                                       uint32_t out_n)
{
    const float * __restrict h = s_hb71_odd;
    for (uint32_t i = 0; i < out_n; i++) {
        const uint32_t c = (HB_HISTORY_LEN / 2u) + (i << 1); /* center sample index */
        float al = 0.5f * xl[c];
        float ar = 0.5f * xr[c];
        for (uint32_t k = 0; k < HB_HALF_TAPS; k++) {
            const uint32_t d = (k << 1) + 1u; /* 1, 3, 5, ..., 35 */
            const float hk = h[k];
            al += hk * (xl[c - d] + xl[c + d]);
            ar += hk * (xr[c - d] + xr[c + d]);
        }
        yl[i] = al;
        yr[i] = ar;
    }
}

/* 64-phase x 24-tap Polyphase FIR + Linear Phase Interpolation */
static void IRAM_ATTR poly_resample_block(const float * __restrict xl, const float * __restrict xr,
                                          int32_t * __restrict dst_lr, uint32_t out_n,
                                          uint32_t step_q24, uint32_t *io_phase_q24,
                                          uint32_t *out_consumed)
{
    uint32_t pos = 0u;
    uint32_t ph  = *io_phase_q24;
    const float inv_frac = 1.0f / (float)(1u << 18); /* top 6 bits = phase [0..63], low 18 bits = linear frac */

    for (uint32_t i = 0; i < out_n; i++) {
        const uint32_t p0 = ph >> 18; /* 0..63 */
        const float alpha = (float)(ph & 0x3FFFFu) * inv_frac;
        const float * __restrict r0 = s_poly_tbl[p0];
        const float * __restrict r1 = s_poly_tbl[p0 + 1u];
        const float * __restrict pl = xl + pos;
        const float * __restrict pr = xr + pos;

        float l0 = 0.0f, l1 = 0.0f, r_0 = 0.0f, r_1 = 0.0f;
        for (uint32_t k = 0; k < POLY_TAPS; k++) {
            const float vl = pl[k];
            const float vr = pr[k];
            const float c0 = r0[k];
            const float c1 = r1[k];
            l0  += vl * c0; l1  += vl * c1;
            r_0 += vr * c0; r_1 += vr * c1;
        }
        dst_lr[2u * i]      = clamp_f_to_s32(l0  + alpha * (l1  - l0));
        dst_lr[2u * i + 1u] = clamp_f_to_s32(r_0 + alpha * (r_1 - r_0));

        ph += step_q24;
        pos += (ph >> 24);
        ph &= 0xFFFFFFu;
    }

    *io_phase_q24 = ph;
    *out_consumed = pos;
}

static inline void enc_watchdog_yield(int64_t *last_yield_us)
{
    const int64_t now = esp_timer_get_time();
    if (now - *last_yield_us >= 50000LL) {
        vTaskDelay(1);
        *last_yield_us = esp_timer_get_time();
    }
}

static bool is_usb_same_rate(uint32_t bt_rate)
{
    if (s_source != AUDIO_PIPE_SRC_USB) {
        return false;
    }
    const uint32_t usb_rate = s_usb_rate_hz ? s_usb_rate_hz : bt_rate;
    return (usb_rate == bt_rate && bt_rate != 0u);
}

static uint32_t calc_usb_prefill_bytes(uint32_t usb_rate, uint32_t pkt_bt_frames, uint32_t bt_rate)
{
    const uint32_t safe_bt = bt_rate ? bt_rate : 48000u;
    const uint32_t pkt_usb_frames = (uint32_t)(((uint64_t)pkt_bt_frames * usb_rate + safe_bt - 1u) / safe_bt) + 2u;
    if (usb_rate == safe_bt) {
        /* Same-rate Bit-Perfect path: small 8 ms prefill prevents initial A2DP burst;
         * at least 3 frames so BLE ISO tx_lead +1 priming never underruns the ring. */
        uint32_t prefill = (uint32_t)(((uint64_t)usb_rate * 8u / 1000u) * 8u);
        const uint32_t min_prefill = pkt_bt_frames * 8u * 3u;
        if (prefill < min_prefill) prefill = min_prefill;
        if (prefill > (PCM_RING_BYTES / 4u)) prefill = PCM_RING_BYTES / 4u;
        return prefill & ~7u;
    }
    uint32_t prefill = (uint32_t)(((uint64_t)usb_rate * 48u / 1000u) * 8u);
    const uint32_t min_prefill = pkt_usb_frames * 8u * 3u;
    if (prefill < min_prefill) {
        prefill = min_prefill;
    }
    if (prefill > (PCM_RING_BYTES / 2u)) {
        prefill = PCM_RING_BYTES / 2u;
    }
    return prefill & ~7u;
}

static bool wait_for_usb_pcm(pcm_pull_ctx_t *p, uint32_t pkt_bt_frames, uint32_t bt_rate, int64_t *next_tx_us)
{
    if (s_source != AUDIO_PIPE_SRC_USB) {
        return true;
    }
    const uint32_t usb_rate = s_usb_rate_hz ? s_usb_rate_hz : (bt_rate ? bt_rate : 48000u);
    const uint32_t safe_bt = bt_rate ? bt_rate : 48000u;
    const bool same_rate = (usb_rate == safe_bt);
    const uint32_t pkt_usb_bytes = same_rate
        ? (pkt_bt_frames * 8u)
        : (((uint32_t)(((uint64_t)pkt_bt_frames * usb_rate + safe_bt - 1u) / safe_bt) + 4u) * 8u);
    const uint32_t prefill_bytes = calc_usb_prefill_bytes(usb_rate, pkt_bt_frames, safe_bt);
    const uint32_t used = audio_ring_used(&s_ring);

    if (!p->prefilled) {
        if (used < prefill_bytes) {
            p->primed = false;
            p->rate_trim_ppm = 0;
            p->drift_err_int = 0;
            vTaskDelay(pdMS_TO_TICKS(1));
            const int64_t now = esp_timer_get_time();
            if (now - *next_tx_us > 20000) {
                *next_tx_us = now;
            }
            return false;
        }
        p->prefilled = true;
        p->low_wait_ms = 0;
        *next_tx_us = esp_timer_get_time();
        return true;
    }

    if (used < pkt_usb_bytes) {
        p->low_wait_ms += 1u;
        if (p->low_wait_ms >= 80u) {
            /* Stream paused or starved; re-enter clean prefill state */
            p->prefilled = false;
            p->primed = false;
            p->low_wait_ms = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
        const int64_t now = esp_timer_get_time();
        if (now - *next_tx_us > 20000) {
            *next_tx_us = now;
        }
        return false;
    }
    p->low_wait_ms = 0;

    if (same_rate) {
        /* Same-rate Bit-Perfect path: NO ASRC trim! Paced directly by UAC2 Explicit Feedback EP */
        p->rate_trim_ppm = 0;
        p->drift_err_int = 0;
        return true;
    }

    /* Cross-rate fallback: ultra-gentle damped micro-trim (+/-35 ppm, <0.06 cents, inaudible)
     * so transient USB/L2CAP buffer jitter never causes audible pitch wobble. */
    const int32_t err_bytes = (int32_t)used - (int32_t)prefill_bytes;
    int64_t new_int = p->drift_err_int + (int64_t)err_bytes;
    if (new_int > 6000000LL) new_int = 6000000LL;
    if (new_int < -6000000LL) new_int = -6000000LL;
    p->drift_err_int = new_int;

    int32_t trim_ppm = (err_bytes / 2048) + (int32_t)(new_int / 250000LL);
    if (trim_ppm > 35) trim_ppm = 35;
    if (trim_ppm < -35) trim_ppm = -35;
    p->rate_trim_ppm = trim_ppm;
    return true;
}

static void IRAM_ATTR pull_pcm_s32(pcm_pull_ctx_t *p, int32_t *dst_lr, uint32_t frames, uint32_t bt_rate)
{
    if (s_source == AUDIO_PIPE_SRC_TONE) {
        const uint32_t inc = (uint32_t)(((uint64_t)440u * SINE_LUT_SIZE << 24) / (bt_rate ? bt_rate : 48000u));
        uint32_t ph = p->tone_phase_q24;
        for (uint32_t i = 0; i < frames; i++) {
            const uint32_t idx = (ph >> 24) & (SINE_LUT_SIZE - 1u);
            const int32_t s = s_sine_lut[idx];
            dst_lr[2u * i] = s;
            dst_lr[2u * i + 1u] = s;
            ph += inc;
        }
        p->tone_phase_q24 = ph;
        audio_dsp_process_s32(dst_lr, frames, bt_rate ? bt_rate : 48000u);
        return;
    }

    const uint32_t usb_rate = s_usb_rate_hz ? s_usb_rate_hz : bt_rate;

    /* Fast Path (Same Rate): TRUE BIT-PERFECT DIRECT COPY (ZERO ASRC!)
     * Note: USB PCM has ALREADY passed through Core 0 IRAM DSP in push_usb_pcm()! */
    if (usb_rate == bt_rate) {
        p->src_rate = usb_rate;
        p->dst_rate = bt_rate;
        p->primed = false;
        const uint32_t want_bytes = frames * 8u;
        const uint32_t got = audio_ring_read(&s_ring, (uint8_t *)dst_lr, want_bytes);
        if (got < want_bytes) {
            memset(((uint8_t *)dst_lr) + got, 0, want_bytes - got);
            s_stats.ring_underruns += (want_bytes - got) / 8u;
        }
        return;
    }

    /* Cross-Rate High-Precision Two-Stage Resampler:
     *   Stage 1 (when usb_rate >= 1.5 * bt_rate): 71-tap Half-Band 2x decimator (18 FMAs/ch, -96.6 dB)
     *   Stage 2: 64-phase x 24-tap Windowed-Sinc Polyphase FIR + Linear Phase Interp (bulk ring pull!) */
    if (!s_poly_ready) {
        init_polyphase_table();
    }

    const bool use_hb = (usb_rate * 2u >= bt_rate * 3u);
    if (!p->primed || p->src_rate != usb_rate || p->dst_rate != bt_rate || p->use_hb != use_hb) {
        p->src_rate = usb_rate;
        p->dst_rate = bt_rate;
        p->use_hb   = use_hb;
        p->phase_q24 = 0u;
        p->s2_avail = 0u;
        memset(p->hb_hist_l, 0, sizeof(p->hb_hist_l));
        memset(p->hb_hist_r, 0, sizeof(p->hb_hist_r));
        memset(p->s2_hist_l, 0, sizeof(p->s2_hist_l));
        memset(p->s2_hist_r, 0, sizeof(p->s2_hist_r));
        p->primed = true;
    }

    const uint32_t s2_rate = use_hb ? (usb_rate >> 1) : usb_rate;
    const uint64_t num = ((uint64_t)s2_rate * (uint64_t)(1000000LL + (int64_t)p->rate_trim_ppm)) << 24;
    const uint64_t den = (uint64_t)bt_rate * 1000000ULL;
    const uint32_t step_q24 = (uint32_t)(num / den);

    /* Process in sub-blocks if frames is huge (max 1024 for AAC fits easily in one pass!) */
    uint32_t out_done = 0u;
    while (out_done < frames) {
        const uint32_t chunk_out = ((frames - out_done) > 1024u) ? 1024u : (frames - out_done);
        /* Exact number of stage-2 samples needed to advance phase across chunk_out outputs */
        const uint64_t end_ph = (uint64_t)p->phase_q24 + (uint64_t)step_q24 * (uint64_t)chunk_out;
        const uint32_t need_s2 = (uint32_t)(end_ph >> 24);
        const uint32_t pull_s2 = (need_s2 > p->s2_avail) ? (need_s2 - p->s2_avail) : 0u;

        /* Copy stage-2 overlap history [0 .. POLY_TAPS - 1 + s2_avail - 1] */
        const uint32_t hist_s2_total = POLY_TAPS + p->s2_avail;
        memcpy(s_rs_s2_l, p->s2_hist_l, POLY_TAPS * sizeof(float));
        memcpy(s_rs_s2_r, p->s2_hist_r, POLY_TAPS * sizeof(float));

        if (pull_s2 > 0u) {
            if (use_hb) {
                const uint32_t pull_raw = pull_s2 << 1;
                const uint32_t want_b = pull_raw * 8u;
                const uint32_t got_b = audio_ring_read(&s_ring, (uint8_t *)s_rs_raw_lr, want_b);
                if (got_b < want_b) {
                    memset(((uint8_t *)s_rs_raw_lr) + got_b, 0, want_b - got_b);
                    s_stats.ring_underruns += (want_b - got_b) / 8u;
                }
                memcpy(s_rs_s1_l, p->hb_hist_l, HB_HISTORY_LEN * sizeof(float));
                memcpy(s_rs_s1_r, p->hb_hist_r, HB_HISTORY_LEN * sizeof(float));
                for (uint32_t i = 0; i < pull_raw; i++) {
                    s_rs_s1_l[HB_HISTORY_LEN + i] = (float)s_rs_raw_lr[2u * i];
                    s_rs_s1_r[HB_HISTORY_LEN + i] = (float)s_rs_raw_lr[2u * i + 1u];
                }
                hb71_decimate_2x(s_rs_s1_l, s_rs_s1_r,
                                 s_rs_s2_l + hist_s2_total, s_rs_s2_r + hist_s2_total,
                                 pull_s2);
                /* Save trailing HB_HISTORY_LEN raw samples for next block */
                memcpy(p->hb_hist_l, s_rs_s1_l + pull_raw, HB_HISTORY_LEN * sizeof(float));
                memcpy(p->hb_hist_r, s_rs_s1_r + pull_raw, HB_HISTORY_LEN * sizeof(float));
            } else {
                const uint32_t want_b = pull_s2 * 8u;
                const uint32_t got_b = audio_ring_read(&s_ring, (uint8_t *)s_rs_raw_lr, want_b);
                if (got_b < want_b) {
                    memset(((uint8_t *)s_rs_raw_lr) + got_b, 0, want_b - got_b);
                    s_stats.ring_underruns += (want_b - got_b) / 8u;
                }
                for (uint32_t i = 0; i < pull_s2; i++) {
                    s_rs_s2_l[hist_s2_total + i] = (float)s_rs_raw_lr[2u * i];
                    s_rs_s2_r[hist_s2_total + i] = (float)s_rs_raw_lr[2u * i + 1u];
                }
            }
        }

        uint32_t consumed = 0u;
        poly_resample_block(s_rs_s2_l, s_rs_s2_r, dst_lr + out_done * 2u,
                            chunk_out, step_q24, &p->phase_q24, &consumed);

        /* Save trailing POLY_TAPS samples starting at consumed */
        memcpy(p->s2_hist_l, s_rs_s2_l + consumed, POLY_TAPS * sizeof(float));
        memcpy(p->s2_hist_r, s_rs_s2_r + consumed, POLY_TAPS * sizeof(float));
        p->s2_avail = 0u;
        out_done += chunk_out;
    }
}

/* ---------------- Send Helper with Pacing & Retry ---------------- */
static void send_a2dp_packet(esp_a2d_conn_hdl_t conn_hdl, const uint8_t *payload, uint16_t len,
                             uint16_t nframes, uint32_t rtp_ts)
{
    if (len == 0u || payload == NULL) {
        return;
    }
    esp_a2d_audio_buff_t *abuf = esp_a2d_audio_buff_alloc(len);
    if (abuf == NULL) {
        s_stats.tx_drops++;
        return;
    }
    memcpy(abuf->data, payload, len);
    abuf->data_len = len;
    abuf->number_frame = nframes;
    abuf->timestamp = rtp_ts;

    for (uint32_t r = 0; r < SEND_RETRY_MAX && s_run; r++) {
        esp_err_t err = esp_a2d_source_audio_data_send(conn_hdl, abuf);
        if (err == ESP_OK) {
            s_stats.tx_packets_ok++;
            return;
        }
        if (err == ESP_ERR_INVALID_SIZE || err == ESP_ERR_INVALID_ARG) {
            break;
        }
        s_stats.tx_retries++;
        vTaskDelay(pdMS_TO_TICKS(SEND_RETRY_DELAY_MS));
    }

    esp_a2d_audio_buff_free(abuf);
    s_stats.tx_drops++;
}

static inline int ldac_eqmid_to_lib(bt_ldac_eqmid_t eq)
{
    switch (eq) {
    case BT_LDAC_EQMID_HQ: return LDACBT_EQMID_HQ;
    case BT_LDAC_EQMID_SQ: return LDACBT_EQMID_SQ;
    case BT_LDAC_EQMID_MQ: return LDACBT_EQMID_MQ;
    default:               return LDACBT_EQMID_HQ;
    }
}

static void run_ldac_loop(const bt_a2dp_status_t *cfg, pcm_pull_ctx_t *pull)
{
    HANDLE_LDAC_BT h_ldac = ldacBT_get_handle();
    if (h_ldac == NULL) {
        ESP_LOGE(TAG, "ldacBT_get_handle failed");
        return;
    }

    int mtu_eff = (int)cfg->audio_mtu;
    if (mtu_eff > 1008) mtu_eff = 1008;
    if (mtu_eff < 679) mtu_eff = 679;

    const int cm = cfg->ldac_cm_bit ? (int)cfg->ldac_cm_bit : LDACBT_CHANNEL_MODE_STEREO;
    const int rate = (int)(cfg->sample_rate_hz ? cfg->sample_rate_hz : 48000u);
    const int eqmid = ldac_eqmid_to_lib(cfg->ldac_eqmid);

    if (ldacBT_init_handle_encode(h_ldac, mtu_eff, eqmid, cm, LDACBT_SMPL_FMT_S32, rate) != 0) {
        ESP_LOGE(TAG, "ldacBT_init_handle_encode failed (err=0x%x)", ldacBT_get_error_code(h_ldac));
        ldacBT_free_handle(h_ldac);
        return;
    }

    const uint32_t ldac_frame_samples = (rate >= 88200) ? 256u : 128u;
    int32_t *pcm_in = heap_caps_malloc(LDACBT_ENC_LSU * 2u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *stream_out = heap_caps_malloc(LDACBT_MAX_NBYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (pcm_in == NULL || stream_out == NULL) {
        free(pcm_in);
        free(stream_out);
        ldacBT_free_handle(h_ldac);
        return;
    }

    uint32_t rtp_ts = 0;
    int64_t next_tx_us = esp_timer_get_time();
    int64_t last_yield_us = next_tx_us;
    uint64_t enc_acc_us = 0;
    uint32_t enc_cnt = 0;
    s_stats.frame_budget_us = (uint32_t)(((uint64_t)LDACBT_ENC_LSU * 1000000ULL) / (uint32_t)rate);

    ESP_LOGI(TAG, "LDAC encoder running: %d Hz, mtu=%d, eqmid=%d, br=%d",
             rate, mtu_eff, eqmid, ldacBT_get_bitrate(h_ldac));

    while (s_run) {
        if (s_ldac_eqmid_dirty) {
            s_ldac_eqmid_dirty = false;
            (void)ldacBT_set_eqmid(h_ldac, ldac_eqmid_to_lib(s_pending_eqmid));
        }

        /* Wait until source has enough buffered PCM at usb_rate (or tone) */
        if (!wait_for_usb_pcm(pull, LDACBT_ENC_LSU, (uint32_t)rate, &next_tx_us)) {
            last_yield_us = esp_timer_get_time();
            continue;
        }

        pull_pcm_s32(pull, pcm_in, LDACBT_ENC_LSU, (uint32_t)rate);

        int pcm_used = 0;
        int stream_sz = 0;
        int frame_num = 0;
        const int64_t t0 = esp_timer_get_time();
        int ret = ldacBT_encode(h_ldac, pcm_in, &pcm_used, stream_out, &stream_sz, &frame_num);
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

        if (ret != 0) {
            ESP_LOGW(TAG, "ldacBT_encode err=0x%x", ldacBT_get_error_code(h_ldac));
            vTaskDelay(pdMS_TO_TICKS(2));
            last_yield_us = esp_timer_get_time();
            continue;
        }

        s_stats.encoded_frames++;
        s_stats.ldac_actual_bitrate = (uint32_t)ldacBT_get_bitrate(h_ldac);
        enc_acc_us += dt;
        enc_cnt++;
        if (dt > s_stats.enc_max_us) {
            s_stats.enc_max_us = dt;
        }
        s_stats.enc_avg_us = (uint32_t)(enc_acc_us / enc_cnt);

        if (stream_sz > 0 && frame_num > 0) {
            const uint64_t pkt_us = ((uint64_t)frame_num * ldac_frame_samples * 1000000ULL) / (uint64_t)rate;
            if (!is_usb_same_rate((uint32_t)rate)) {
                const int64_t now = esp_timer_get_time();
                if (next_tx_us > now + 1500) {
                    vTaskDelay(pdMS_TO_TICKS((uint32_t)((next_tx_us - now) / 1000)));
                    last_yield_us = esp_timer_get_time();
                }
            }
            send_a2dp_packet(cfg->conn_hdl, stream_out, (uint16_t)stream_sz, (uint16_t)frame_num, rtp_ts);
            rtp_ts += (uint32_t)frame_num * ldac_frame_samples;
            next_tx_us += (int64_t)pkt_us;
            if (esp_timer_get_time() - next_tx_us > 40000) {
                next_tx_us = esp_timer_get_time();
            }
        }
        enc_watchdog_yield(&last_yield_us);
    }

    free(pcm_in);
    free(stream_out);
    ldacBT_close_handle(h_ldac);
    ldacBT_free_handle(h_ldac);
}

static void run_lhdcv5_loop(const bt_a2dp_status_t *cfg, pcm_pull_ctx_t *pull)
{
    const uint32_t rate = cfg->sample_rate_hz ? cfg->sample_rate_hz : 48000u;
    const uint32_t bits = (cfg->lhdc_bit_depth == 16u) ? LHDCBT_SMPL_FMT_S16 : LHDCBT_SMPL_FMT_S24;
    /* Reserve 8 B headroom for 2-byte LHDC media header + alignment */
    uint32_t mtu_eff = (cfg->audio_mtu > 16u) ? (uint32_t)(cfg->audio_mtu - 8u) : 660u;
    if (mtu_eff > 1004u) mtu_eff = 1004u;
    if (mtu_eff < LHDC_MTU_MIN) mtu_eff = LHDC_MTU_MIN;

    const size_t ctx_sz = lhdcv5_enc_context_size();
    void *enc_mem = heap_caps_malloc(ctx_sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (enc_mem == NULL) {
        enc_mem = heap_caps_malloc(ctx_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (enc_mem == NULL) {
        ESP_LOGE(TAG, "LHDC-V5 context alloc (%u B) failed", (unsigned)ctx_sz);
        return;
    }

    lhdcv5_enc_t *h_lhdc = lhdcv5_enc_setup_mem(enc_mem, LHDC_VERSION_1);
    /* Use standard AOSP/Savitech 20 ms packet interval (50 pkt/s) for TWS relay stability */
    if (h_lhdc == NULL ||
        lhdcv5_enc_init_encoder(h_lhdc, rate, bits, cfg->lhdc_quality, mtu_eff, LHDC_ENC_INTERVAL_20MS) != LHDC_FRET_SUCCESS) {
        ESP_LOGE(TAG, "lhdcv5_enc_init_encoder failed (rate=%lu bits=%lu q=%u mtu=%lu)",
                 (unsigned long)rate, (unsigned long)bits, (unsigned)cfg->lhdc_quality, (unsigned long)mtu_eff);
        free(enc_mem);
        return;
    }

    uint32_t spf = 0;
    if (lhdcv5_enc_get_block_size(h_lhdc, &spf) != LHDC_FRET_SUCCESS || spf == 0u) {
        spf = (rate >= 96000u) ? 480u : 240u;
    }
    const uint32_t bytes_per_sample = (bits == LHDCBT_SMPL_FMT_S24) ? 3u : 2u;
    const size_t in_bytes = (size_t)spf * 2u * bytes_per_sample;

    int32_t *pcm_s32  = heap_caps_malloc(spf * 2u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *pcm_pack = heap_caps_malloc(in_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *out_buf  = heap_caps_malloc(2048u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pcm_s32 || !pcm_pack || !out_buf) {
        free(pcm_s32);
        free(pcm_pack);
        free(out_buf);
        free(enc_mem);
        return;
    }

    uint32_t rtp_ts = 0;
    int64_t next_tx_us = esp_timer_get_time();
    int64_t last_yield_us = next_tx_us;
    uint64_t enc_acc_us = 0;
    uint32_t enc_cnt = 0;
    s_stats.frame_budget_us = (uint32_t)(((uint64_t)spf * 1000000ULL) / rate);

    uint32_t init_kbps = 0;
    (void)lhdcv5_enc_get_last_bitrate(h_lhdc, &init_kbps);
    s_stats.ldac_actual_bitrate = init_kbps * 1000u;
    ESP_LOGI(TAG, "LHDC-V5 encoder running: %lu Hz, %lu-bit, q=%u (%lu kbps), spf=%lu, mtu=%lu",
             (unsigned long)rate, (unsigned long)bits, (unsigned)cfg->lhdc_quality,
             (unsigned long)init_kbps, (unsigned long)spf, (unsigned long)mtu_eff);

    while (s_run) {
        if (s_lhdc_qual_dirty) {
            s_lhdc_qual_dirty = false;
            (void)lhdcv5_enc_set_bitrate_index(h_lhdc, s_pending_lhdc_qual, true);
        }

        if (!wait_for_usb_pcm(pull, spf, rate, &next_tx_us)) {
            last_yield_us = esp_timer_get_time();
            continue;
        }

        pull_pcm_s32(pull, pcm_s32, spf, rate);
        if (bits == LHDCBT_SMPL_FMT_S24) {
            uint8_t *dst = pcm_pack;
            for (uint32_t i = 0; i < spf * 2u; i++) {
                const uint32_t u = (uint32_t)pcm_s32[i];
                dst[0] = (uint8_t)(u >> 8);
                dst[1] = (uint8_t)(u >> 16);
                dst[2] = (uint8_t)(u >> 24);
                dst += 3;
            }
        } else {
            int16_t *dst16 = (int16_t *)pcm_pack;
            for (uint32_t i = 0; i < spf * 2u; i++) {
                dst16[i] = (int16_t)(pcm_s32[i] >> 16);
            }
        }

        uint32_t written_bytes = 0;
        uint32_t written_frames = 0;
        const int64_t t0 = esp_timer_get_time();
        int32_t rc = lhdcv5_enc_encode(h_lhdc, pcm_pack, in_bytes, out_buf, 2048u,
                                       &written_bytes, &written_frames);
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

        if (rc != LHDC_FRET_SUCCESS) {
            ESP_LOGW(TAG, "lhdcv5_enc_encode err=%ld", (long)rc);
            vTaskDelay(pdMS_TO_TICKS(2));
            last_yield_us = esp_timer_get_time();
            continue;
        }

        s_stats.encoded_frames++;
        uint32_t cur_kbps = 0;
        if (lhdcv5_enc_get_last_bitrate(h_lhdc, &cur_kbps) == LHDC_FRET_SUCCESS) {
            s_stats.ldac_actual_bitrate = cur_kbps * 1000u;
        }
        enc_acc_us += dt;
        enc_cnt++;
        if (dt > s_stats.enc_max_us) s_stats.enc_max_us = dt;
        s_stats.enc_avg_us = (uint32_t)(enc_acc_us / enc_cnt);

        if (written_bytes > 0u && written_frames > 0u) {
            const uint64_t pkt_us = ((uint64_t)written_frames * spf * 1000000ULL) / rate;
            if (!is_usb_same_rate(rate)) {
                const int64_t now = esp_timer_get_time();
                if (next_tx_us > now + 1500) {
                    vTaskDelay(pdMS_TO_TICKS((uint32_t)((next_tx_us - now) / 1000)));
                    last_yield_us = esp_timer_get_time();
                }
            }
            if (written_bytes + 2u <= cfg->audio_mtu) {
                send_a2dp_packet(cfg->conn_hdl, out_buf, (uint16_t)written_bytes,
                                 (uint16_t)written_frames, rtp_ts);
            } else {
                s_stats.tx_drops++;
            }
            rtp_ts += written_frames * spf;
            next_tx_us += (int64_t)pkt_us;
            if (esp_timer_get_time() - next_tx_us > 40000) {
                next_tx_us = esp_timer_get_time();
            }
        }
        enc_watchdog_yield(&last_yield_us);
    }

    free(pcm_s32);
    free(pcm_pack);
    free(out_buf);
    free(enc_mem);
}

static void run_aptx_loop(const bt_a2dp_status_t *cfg, pcm_pull_ctx_t *pull)
{
    const bool is_hd = (cfg->active_codec == BT_CODEC_APTX_HD);
    const bool is_ll = (cfg->active_codec == BT_CODEC_APTX_LL);
    const uint32_t rate = cfg->sample_rate_hz ? cfg->sample_rate_hz : 48000u;
    const uint32_t cw_bytes = is_hd ? 6u : 4u;

    struct aptx_context *ctx = aptx_init(is_hd ? 1 : 0);
    if (ctx == NULL) {
        ESP_LOGE(TAG, "aptx_init(hd=%d) failed", is_hd ? 1 : 0);
        return;
    }

    const uint32_t mtu_avail = (cfg->audio_mtu >= 120u) ? (uint32_t)cfg->audio_mtu : 660u;
    const uint32_t max_cw_mtu = mtu_avail / cw_bytes;
    uint32_t cw_per_pkt;
    if (is_ll) {
        /* 5 ms low-latency packet cadence: 240 frames (60 cw = 240 B) @ 48k */
        cw_per_pkt = (rate == 44100u) ? 55u : 60u;
    } else if (is_hd) {
        /* ~8.33 ms packet: 400 frames (100 cw = 600 B) @ 48k */
        cw_per_pkt = 100u;
    } else {
        /* ~13.33 ms packet: 640 frames (160 cw = 640 B) @ 48k */
        cw_per_pkt = 160u;
    }
    if (cw_per_pkt > max_cw_mtu) cw_per_pkt = max_cw_mtu;
    if (cw_per_pkt < 16u) cw_per_pkt = 16u;

    const uint32_t pkt_frames = cw_per_pkt * 4u;
    const size_t in_bytes = (size_t)pkt_frames * 6u;
    const size_t out_bytes = (size_t)cw_per_pkt * cw_bytes;

    int32_t *pcm_s32 = heap_caps_malloc(pkt_frames * 2u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *pcm_24  = heap_caps_malloc(in_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *out_buf = heap_caps_malloc(out_bytes + 16u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pcm_s32 || !pcm_24 || !out_buf) {
        free(pcm_s32);
        free(pcm_24);
        free(out_buf);
        aptx_finish(ctx);
        return;
    }

    const uint64_t pkt_us = ((uint64_t)pkt_frames * 1000000ULL) / rate;
    s_stats.frame_budget_us = (uint32_t)pkt_us;
    s_stats.ldac_actual_bitrate = (uint32_t)(((uint64_t)cw_bytes * 8ULL * rate) / 4ULL);

    uint32_t rtp_ts = 0;
    int64_t next_tx_us = esp_timer_get_time();
    int64_t last_yield_us = next_tx_us;
    uint64_t enc_acc_us = 0;
    uint32_t enc_cnt = 0;

    ESP_LOGI(TAG, "%s encoder running: %lu Hz, %lu frames (%u B/pkt, %.2f ms), br=%lu",
             bt_codec_kind_str(cfg->active_codec), (unsigned long)rate,
             (unsigned long)pkt_frames, (unsigned)out_bytes,
             (double)pkt_us / 1000.0, (unsigned long)s_stats.ldac_actual_bitrate);

    while (s_run) {
        if (!wait_for_usb_pcm(pull, pkt_frames, rate, &next_tx_us)) {
            last_yield_us = esp_timer_get_time();
            continue;
        }

        pull_pcm_s32(pull, pcm_s32, pkt_frames, rate);
        uint8_t *dst = pcm_24;
        for (uint32_t i = 0; i < pkt_frames * 2u; i++) {
            const uint32_t u = (uint32_t)pcm_s32[i];
            dst[0] = (uint8_t)(u >> 8);
            dst[1] = (uint8_t)(u >> 16);
            dst[2] = (uint8_t)(u >> 24);
            dst += 3;
        }

        size_t written = 0;
        const int64_t t0 = esp_timer_get_time();
        (void)aptx_encode(ctx, pcm_24, in_bytes, out_buf, out_bytes, &written);
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

        s_stats.encoded_frames++;
        enc_acc_us += dt;
        enc_cnt++;
        if (dt > s_stats.enc_max_us) s_stats.enc_max_us = dt;
        s_stats.enc_avg_us = (uint32_t)(enc_acc_us / enc_cnt);

        if (written > 0u) {
            if (!is_usb_same_rate(rate)) {
                const int64_t now = esp_timer_get_time();
                if (next_tx_us > now + 1500) {
                    vTaskDelay(pdMS_TO_TICKS((uint32_t)((next_tx_us - now) / 1000)));
                    last_yield_us = esp_timer_get_time();
                }
            }
            send_a2dp_packet(cfg->conn_hdl, out_buf, (uint16_t)written, 1u, rtp_ts);
            rtp_ts += pkt_frames;
            next_tx_us += (int64_t)pkt_us;
            if (esp_timer_get_time() - next_tx_us > 40000) {
                next_tx_us = esp_timer_get_time();
            }
        }
        enc_watchdog_yield(&last_yield_us);
    }

    free(pcm_s32);
    free(pcm_24);
    free(out_buf);
    aptx_finish(ctx);
}

static bool open_aac_encoder(uint32_t rate, uint32_t req_br, bool vbr, bool force,
                             uint32_t peer_cap_br, uint32_t mtu_budget,
                             HANDLE_AACENCODER *out_h, uint32_t *out_br,
                             UINT *out_mode, uint32_t *out_frm_samples)
{
    uint32_t bitrate = req_br ? req_br : (peer_cap_br ? peer_cap_br : 256000u);
    if (!force && peer_cap_br >= 24000u && bitrate > peer_cap_br) {
        bitrate = peer_cap_br;
    }
    if (bitrate > 320000u) bitrate = 320000u;
    if (bitrate < 24000u) bitrate = 24000u;

    const uint32_t safe_mtu_bytes = (mtu_budget > 24u) ? (mtu_budget - 12u) : mtu_budget;
    const uint32_t max_br_for_mtu = (uint32_t)(((uint64_t)safe_mtu_bytes * 8ULL * rate) / 1024ULL);
    if (bitrate > max_br_for_mtu) {
        bitrate = max_br_for_mtu;
    }

    HANDLE_AACENCODER h_aac = NULL;
    if (aacEncOpen(&h_aac, 0, 2) != AACENC_OK) {
        ESP_LOGE(TAG, "aacEncOpen failed");
        return false;
    }

    UINT br_mode = 0; /* CBR default */
    if (vbr) {
        if (bitrate >= 256000u) br_mode = 5;
        else if (bitrate >= 192000u) br_mode = 4;
        else if (bitrate >= 144000u) br_mode = 3;
        else if (bitrate >= 112000u) br_mode = 2;
        else br_mode = 1;
    }

    AACENC_ERROR err = AACENC_OK;
    err |= aacEncoder_SetParam(h_aac, AACENC_AOT, AOT_AAC_LC);
    err |= aacEncoder_SetParam(h_aac, AACENC_SAMPLERATE, (UINT)rate);
    err |= aacEncoder_SetParam(h_aac, AACENC_CHANNELMODE, MODE_2);
    err |= aacEncoder_SetParam(h_aac, AACENC_CHANNELORDER, 1);
    err |= aacEncoder_SetParam(h_aac, AACENC_BITRATEMODE, br_mode);
    if (br_mode == 0) {
        err |= aacEncoder_SetParam(h_aac, AACENC_BITRATE, (UINT)bitrate);
        /* Cap FDK-AAC CBR bit-reservoir peak frame size to fit A2DP MTU (fixes OPEN-018:
         * 320 kbps CBR rock peaks otherwise burst > mtu_budget and drop frames!) */
        uint32_t peak = max_br_for_mtu;
        if (peak < bitrate) peak = bitrate;
        (void)aacEncoder_SetParam(h_aac, AACENC_PEAK_BITRATE, (UINT)peak);
    } else {
        uint32_t peak = (bitrate < max_br_for_mtu) ? bitrate : max_br_for_mtu;
        if (peak < 48000u) peak = 48000u;
        (void)aacEncoder_SetParam(h_aac, AACENC_PEAK_BITRATE, (UINT)peak);
    }
    err |= aacEncoder_SetParam(h_aac, AACENC_TRANSMUX, TT_MP4_RAW);
    /* Afterburner doubles FDK-AAC CPU time; only enable at <= 96 kbps where it adds audible benefit.
     * At 128-320 kbps disabling it cuts Core 1 CPU in half with transparent quality and zero TWDT risk. */
    err |= aacEncoder_SetParam(h_aac, AACENC_AFTERBURNER, (bitrate <= 96000u) ? 1 : 0);
    err |= aacEncEncode(h_aac, NULL, NULL, NULL, NULL);

    AACENC_InfoStruct info = { 0 };
    if (err != AACENC_OK || aacEncInfo(h_aac, &info) != AACENC_OK) {
        ESP_LOGE(TAG, "FDK-AAC config failed (err=0x%x)", (unsigned)err);
        aacEncClose(&h_aac);
        return false;
    }

    *out_h = h_aac;
    *out_br = bitrate;
    *out_mode = br_mode;
    *out_frm_samples = info.frameLength ? info.frameLength : 1024u;
    return true;
}

static void run_aac_loop(const bt_a2dp_status_t *cfg, pcm_pull_ctx_t *pull)
{
    HANDLE_AACENCODER h_aac = NULL;
    const uint32_t rate = cfg->sample_rate_hz ? cfg->sample_rate_hz : 44100u;
    /* Ensure max AAC AU fits within (audio_mtu - 24) */
    const uint32_t mtu_budget = (cfg->audio_mtu > 40u) ? (uint32_t)(cfg->audio_mtu - 24u) : 600u;
    uint32_t bitrate = 0;
    UINT br_mode = 0;
    uint32_t frm_samples = 1024u;
    bool cur_force = cfg->aac_pref_force;
    s_aac_params_dirty = false;

    if (!open_aac_encoder(rate, cfg->aac_pref_bitrate, cfg->aac_pref_vbr, cur_force,
                          cfg->bitrate_bps, mtu_budget, &h_aac, &bitrate, &br_mode, &frm_samples)) {
        return;
    }

    int32_t *pcm_s32 = heap_caps_malloc(frm_samples * 2u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    int16_t *pcm_s16 = heap_caps_malloc(frm_samples * 2u * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *out_buf = heap_caps_malloc(2048u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pcm_s32 || !pcm_s16 || !out_buf) {
        free(pcm_s32);
        free(pcm_s16);
        free(out_buf);
        aacEncClose(&h_aac);
        return;
    }

    const uint64_t frame_us = ((uint64_t)frm_samples * 1000000ULL) / rate;
    s_stats.frame_budget_us = (uint32_t)frame_us;
    s_stats.ldac_actual_bitrate = bitrate;
    uint32_t rtp_ts = 0;
    int64_t next_tx_us = esp_timer_get_time();
    int64_t last_yield_us = next_tx_us;
    uint64_t enc_acc_us = 0;
    uint32_t enc_cnt = 0;

    ESP_LOGI(TAG, "AAC-LC encoder running: %lu Hz, %lu bps (mode=%u %s%s ab=%u), frame=%lu",
             (unsigned long)rate, (unsigned long)bitrate, (unsigned)br_mode,
             br_mode ? "VBR" : "CBR", cur_force ? " FORCE" : "",
             (bitrate <= 96000u) ? 1u : 0u, (unsigned long)frm_samples);

    while (s_run) {
        if (s_aac_params_dirty) {
            s_aac_params_dirty = false;
            const uint32_t new_req_br = s_pending_aac_br;
            const bool new_vbr = s_pending_aac_vbr;
            const bool new_force = s_pending_aac_force;
            /* Close old instance FIRST so internal SRAM is freed before allocating new FDK-AAC instance */
            aacEncClose(&h_aac);
            h_aac = NULL;
            uint32_t new_br = 0, new_frm = 1024u;
            UINT new_mode = 0;
            if (!open_aac_encoder(rate, new_req_br, new_vbr, new_force,
                                  cfg->bitrate_bps, mtu_budget, &h_aac, &new_br, &new_mode, &new_frm)) {
                /* Safe fallback reopen if requested params failed */
                if (!open_aac_encoder(rate, 128000u, false, false,
                                      cfg->bitrate_bps, mtu_budget, &h_aac, &new_br, &new_mode, &new_frm)) {
                    ESP_LOGE(TAG, "AAC-LC reopen fallback failed, stopping encoder");
                    break;
                }
            }
            bitrate = new_br;
            br_mode = new_mode;
            cur_force = new_force;
            s_stats.ldac_actual_bitrate = bitrate;
            s_stats.enc_max_us = 0;
            enc_acc_us = 0;
            enc_cnt = 0;
            next_tx_us = esp_timer_get_time();
            last_yield_us = next_tx_us;
            ESP_LOGI(TAG, "AAC-LC live reconfigured: %lu Hz, %lu bps (mode=%u %s%s ab=%u)",
                     (unsigned long)rate, (unsigned long)bitrate, (unsigned)br_mode,
                     br_mode ? "VBR" : "CBR", cur_force ? " FORCE" : "",
                     (bitrate <= 96000u) ? 1u : 0u);
        }

        if (!wait_for_usb_pcm(pull, frm_samples, rate, &next_tx_us)) {
            last_yield_us = esp_timer_get_time();
            continue;
        }

        pull_pcm_s32(pull, pcm_s32, frm_samples, rate);
        for (uint32_t i = 0; i < frm_samples * 2u; i++) {
            int32_t s = pcm_s32[i];
            if (s < 0x7FFF8000) s += 0x8000; /* round-to-nearest 24->16 */
            pcm_s16[i] = (int16_t)(s >> 16);
        }

        void *in_ptr = pcm_s16;
        INT in_id = IN_AUDIO_DATA;
        INT in_sz = (INT)(frm_samples * 2u * sizeof(int16_t));
        INT in_el = (INT)sizeof(int16_t);
        AACENC_BufDesc in_desc = {
            .numBufs = 1,
            .bufs = &in_ptr,
            .bufferIdentifiers = &in_id,
            .bufSizes = &in_sz,
            .bufElSizes = &in_el,
        };

        void *out_ptr = out_buf;
        INT out_id = OUT_BITSTREAM_DATA;
        INT out_sz = 2048;
        INT out_el = 1;
        AACENC_BufDesc out_desc = {
            .numBufs = 1,
            .bufs = &out_ptr,
            .bufferIdentifiers = &out_id,
            .bufSizes = &out_sz,
            .bufElSizes = &out_el,
        };

        AACENC_InArgs in_args = { .numInSamples = (INT)(frm_samples * 2u) };
        AACENC_OutArgs out_args = { 0 };

        const int64_t t0 = esp_timer_get_time();
        AACENC_ERROR err = aacEncEncode(h_aac, &in_desc, &out_desc, &in_args, &out_args);
        const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

        if (err != AACENC_OK) {
            ESP_LOGW(TAG, "aacEncEncode err=0x%x", (unsigned)err);
            vTaskDelay(pdMS_TO_TICKS(2));
            last_yield_us = esp_timer_get_time();
            continue;
        }

        s_stats.encoded_frames++;
        enc_acc_us += dt;
        enc_cnt++;
        if (dt > s_stats.enc_max_us) s_stats.enc_max_us = dt;
        s_stats.enc_avg_us = (uint32_t)(enc_acc_us / enc_cnt);

        if (out_args.numOutBytes > 0) {
            s_stats.ldac_actual_bitrate = (uint32_t)(((uint64_t)out_args.numOutBytes * 8ULL * rate) / frm_samples);
            if ((uint32_t)out_args.numOutBytes > mtu_budget) {
                s_stats.tx_drops++;
            } else {
                if (!is_usb_same_rate(rate)) {
                    const int64_t now = esp_timer_get_time();
                    if (next_tx_us > now + 1500) {
                        vTaskDelay(pdMS_TO_TICKS((uint32_t)((next_tx_us - now) / 1000)));
                        last_yield_us = esp_timer_get_time();
                    }
                }
                send_a2dp_packet(cfg->conn_hdl, out_buf, (uint16_t)out_args.numOutBytes, 1u, rtp_ts);
                rtp_ts += frm_samples;
                next_tx_us += (int64_t)frame_us;
                if (esp_timer_get_time() - next_tx_us > 50000) {
                    next_tx_us = esp_timer_get_time();
                }
            }
        }
        enc_watchdog_yield(&last_yield_us);
    }

    free(pcm_s32);
    free(pcm_s16);
    free(out_buf);
    if (h_aac != NULL) {
        aacEncClose(&h_aac);
    }
}

static void run_sbc_loop(const bt_a2dp_status_t *cfg, pcm_pull_ctx_t *pull)
{
    sbc_t sbc;
    sbc_reset(&sbc);

    struct sbc_frame sfrm = {
        .msbc = false,
        .freq = (cfg->sample_rate_hz == 44100u) ? SBC_FREQ_44K1 : SBC_FREQ_48K,
        .mode = SBC_MODE_JOINT_STEREO,
        .bam = SBC_BAM_LOUDNESS,
        .nblocks = 16,
        .nsubbands = 8,
        .bitpool = cfg->sbc_cie.max_bitpool ? cfg->sbc_cie.max_bitpool : 53,
    };
    if (cfg->sbc_cie.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO) sfrm.mode = SBC_MODE_JOINT_STEREO;
    else if (cfg->sbc_cie.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_STEREO) sfrm.mode = SBC_MODE_STEREO;
    else if (cfg->sbc_cie.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL) sfrm.mode = SBC_MODE_DUAL_CHANNEL;
    else if (cfg->sbc_cie.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) sfrm.mode = SBC_MODE_MONO;

    if (cfg->sbc_cie.block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_16) sfrm.nblocks = 16;
    else if (cfg->sbc_cie.block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_12) sfrm.nblocks = 12;
    else if (cfg->sbc_cie.block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_8) sfrm.nblocks = 8;
    else if (cfg->sbc_cie.block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_4) sfrm.nblocks = 4;

    if (cfg->sbc_cie.num_subbands & ESP_A2D_SBC_CIE_NUM_SUBBANDS_8) sfrm.nsubbands = 8;
    else if (cfg->sbc_cie.num_subbands & ESP_A2D_SBC_CIE_NUM_SUBBANDS_4) sfrm.nsubbands = 4;

    if (cfg->sbc_cie.alloc_mthd & ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR) sfrm.bam = SBC_BAM_SNR;

    const unsigned frm_bytes = sbc_get_frame_size(&sfrm);
    const uint32_t frm_samples = (uint32_t)(sfrm.nblocks * sfrm.nsubbands);
    const uint32_t rate = (uint32_t)sbc_get_freq_hz(sfrm.freq);
    const uint32_t mtu_avail = (cfg->audio_mtu > 4u) ? (uint32_t)(cfg->audio_mtu - 2u) : 600u;
    uint32_t pkts_per_buf = mtu_avail / (frm_bytes ? frm_bytes : 119u);
    if (pkts_per_buf > 7u) pkts_per_buf = 7u;
    if (pkts_per_buf < 1u) pkts_per_buf = 1u;

    int32_t *pcm_s32 = heap_caps_malloc(frm_samples * 2u * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    int16_t *pcm_s16 = heap_caps_malloc(frm_samples * 2u * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *out_buf = heap_caps_malloc(pkts_per_buf * frm_bytes + 8u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pcm_s32 || !pcm_s16 || !out_buf) {
        free(pcm_s32);
        free(pcm_s16);
        free(out_buf);
        return;
    }

    uint32_t rtp_ts = 0;
    int64_t next_tx_us = esp_timer_get_time();
    int64_t last_yield_us = next_tx_us;
    uint64_t enc_acc_us = 0;
    uint32_t enc_cnt = 0;
    s_stats.frame_budget_us = (uint32_t)(((uint64_t)frm_samples * 1000000ULL) / rate);
    s_stats.ldac_actual_bitrate = (frm_bytes * 8u * rate) / frm_samples;

    ESP_LOGI(TAG, "SBC encoder running: %lu Hz, mode=%d, bitpool=%d, frm=%u B x %lu (%lu bps)",
             (unsigned long)rate, (int)sfrm.mode, sfrm.bitpool, frm_bytes,
             (unsigned long)pkts_per_buf, (unsigned long)s_stats.ldac_actual_bitrate);

    while (s_run) {
        if (!wait_for_usb_pcm(pull, frm_samples * pkts_per_buf, rate, &next_tx_us)) {
            last_yield_us = esp_timer_get_time();
            continue;
        }

        uint32_t total_bytes = 0;
        for (uint32_t f = 0; f < pkts_per_buf && s_run; f++) {
            pull_pcm_s32(pull, pcm_s32, frm_samples, rate);
            for (uint32_t i = 0; i < frm_samples * 2u; i++) {
                pcm_s16[i] = (int16_t)(pcm_s32[i] >> 16);
            }
            const int64_t t0 = esp_timer_get_time();
            int rc = sbc_encode(&sbc, pcm_s16, 2, pcm_s16 + 1, 2, &sfrm, out_buf + total_bytes, frm_bytes);
            const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
            if (rc != 0) {
                break;
            }
            total_bytes += frm_bytes;
            s_stats.encoded_frames++;
            enc_acc_us += dt;
            enc_cnt++;
            if (dt > s_stats.enc_max_us) s_stats.enc_max_us = dt;
            s_stats.enc_avg_us = (uint32_t)(enc_acc_us / enc_cnt);
        }

        if (total_bytes > 0u) {
            const uint64_t pkt_us = ((uint64_t)pkts_per_buf * frm_samples * 1000000ULL) / rate;
            if (!is_usb_same_rate(rate)) {
                const int64_t now = esp_timer_get_time();
                if (next_tx_us > now + 1500) {
                    vTaskDelay(pdMS_TO_TICKS((uint32_t)((next_tx_us - now) / 1000)));
                    last_yield_us = esp_timer_get_time();
                }
            }
            send_a2dp_packet(cfg->conn_hdl, out_buf, (uint16_t)total_bytes, (uint16_t)pkts_per_buf, rtp_ts);
            rtp_ts += pkts_per_buf * frm_samples;
            next_tx_us += (int64_t)pkt_us;
            if (esp_timer_get_time() - next_tx_us > 40000) {
                next_tx_us = esp_timer_get_time();
            }
        }
        enc_watchdog_yield(&last_yield_us);
    }

    free(pcm_s32);
    free(pcm_s16);
    free(out_buf);
}

static void encoder_task(void *arg)
{
    (void)arg;
    bt_a2dp_status_t cfg;
    portENTER_CRITICAL(&s_pipe_mux);
    cfg = s_active_cfg;
    portEXIT_CRITICAL(&s_pipe_mux);

    pcm_pull_ctx_t pull = { 0 };

    if (cfg.active_codec == BT_CODEC_LDAC) {
        run_ldac_loop(&cfg, &pull);
    } else if (cfg.active_codec == BT_CODEC_LHDCV5) {
        run_lhdcv5_loop(&cfg, &pull);
    } else if (cfg.active_codec == BT_CODEC_APTX_HD ||
               cfg.active_codec == BT_CODEC_APTX ||
               cfg.active_codec == BT_CODEC_APTX_LL) {
        run_aptx_loop(&cfg, &pull);
    } else if (cfg.active_codec == BT_CODEC_AAC) {
        run_aac_loop(&cfg, &pull);
    } else {
        run_sbc_loop(&cfg, &pull);
    }

    s_enc_task = NULL;
    if (s_stop_sem != NULL) {
        xSemaphoreGive(s_stop_sem);
    }
    vTaskDelete(NULL);
}

esp_err_t audio_encoder_pipeline_init(void)
{
    if (s_ring_storage == NULL) {
        s_ring_storage = heap_caps_malloc(PCM_RING_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_ring_storage == NULL) {
            s_ring_storage = heap_caps_malloc(PCM_RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }
        if (s_ring_storage == NULL) {
            return ESP_ERR_NO_MEM;
        }
        audio_ring_init(&s_ring, s_ring_storage, PCM_RING_BYTES);
    }
    if (s_stop_sem == NULL) {
        s_stop_sem = xSemaphoreCreateBinary();
    }
    init_sine_lut();
    memset(&s_stats, 0, sizeof(s_stats));
    return ESP_OK;
}

void audio_encoder_pipeline_set_source(audio_pipe_source_t src)
{
    s_source = src;
    bt_a2dp_mgr_notify_source_tone(src == AUDIO_PIPE_SRC_TONE);
}

audio_pipe_source_t audio_encoder_pipeline_get_source(void)
{
    return s_source;
}

void audio_encoder_pipeline_set_usb_format(const audio_format_t *fmt)
{
    if (fmt == NULL) {
        return;
    }
    s_usb_rate_hz = fmt->sample_rate ? fmt->sample_rate : 48000u;
    s_usb_bits = fmt->bit_depth ? fmt->bit_depth : 24u;
    audio_ring_reset(&s_ring);
}

void audio_encoder_pipeline_set_usb_active(bool active)
{
    s_usb_active = active;
    if (!active) {
        audio_ring_reset(&s_ring);
    }
}

void audio_encoder_pipeline_set_usb_volume(const audio_volume_state_t *vol)
{
    if (vol == NULL) {
        return;
    }
    s_usb_mute = vol->mute;
    s_usb_gain_q15 = vol->mute ? 0 : db_q8_to_q15(vol->volume_q8_8_db);
}

size_t audio_encoder_pipeline_push_usb_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt)
{
    if (s_ring_storage == NULL || data == NULL || bytes == 0u || fmt == NULL) {
        return 0u;
    }

    const uint8_t subslot = fmt->subslot_bytes;
    const size_t frame_bytes = (size_t)fmt->channels * (size_t)subslot;
    const size_t frames = bytes / frame_bytes;
    if (frames == 0u) {
        return 0u;
    }

    /* Convert incoming 16-bit or 24-bit packed stereo PCM into canonical stereo int32_t (24-bit left-aligned) */
    int32_t tmp[96u * 2u];
    const int32_t gain = s_usb_mute ? 0 : s_usb_gain_q15;

    size_t done = 0u;
    while (done < frames) {
        size_t chunk = frames - done;
        if (chunk > 96u) chunk = 96u;

        for (size_t i = 0; i < chunk; i++) {
            const uint8_t *src = data + (done + i) * frame_bytes;
            int32_t l = 0, r = 0;
            if (subslot == 3u) {
                l = (int32_t)(((uint32_t)src[0] << 8) | ((uint32_t)src[1] << 16) | ((uint32_t)src[2] << 24));
                r = (int32_t)(((uint32_t)src[3] << 8) | ((uint32_t)src[4] << 16) | ((uint32_t)src[5] << 24));
            } else if (subslot == 2u) {
                int16_t l16, r16;
                memcpy(&l16, src, 2u);
                memcpy(&r16, src + 2u, 2u);
                l = (int32_t)l16 << 16;
                r = (int32_t)r16 << 16;
            }
            if (gain != 32768) {
                l = (int32_t)(((int64_t)l * gain) >> 15);
                r = (int32_t)(((int64_t)r * gain) >> 15);
            }
            tmp[2u * i] = l;
            tmp[2u * i + 1u] = r;
        }

        /* Run IRAM block-wise floating-point DSP right here on Core 0 (uac_pump),
         * completely offloading Core 1 so LDAC 96k HQ / LHDC 96k / LC3plus 96k stay cool! */
        if (s_source == AUDIO_PIPE_SRC_USB) {
            audio_dsp_process_s32(tmp, (uint32_t)chunk, fmt->sample_rate ? fmt->sample_rate : 48000u);
        }

        const uint32_t wbytes = (uint32_t)(chunk * 2u * sizeof(int32_t));
        const uint32_t free_b = audio_ring_free(&s_ring);
        if (free_b < wbytes) {
            const uint32_t drop_b = ((wbytes - free_b + 7u) / 8u) * 8u;
            audio_ring_drop(&s_ring, drop_b);
            s_stats.ring_overruns++;
        }
        audio_ring_write(&s_ring, (const uint8_t *)tmp, wbytes);
        done += chunk;
    }

    return done * frame_bytes;
}

esp_err_t audio_encoder_pipeline_start(const bt_a2dp_status_t *cfg)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    audio_encoder_pipeline_stop();

    portENTER_CRITICAL(&s_pipe_mux);
    s_active_cfg = *cfg;
    s_run = true;
    portEXIT_CRITICAL(&s_pipe_mux);

    if (s_stop_sem != NULL) {
        (void)xSemaphoreTake(s_stop_sem, 0);
    }

    BaseType_t ok = xTaskCreatePinnedToCore(encoder_task, "a2dp_enc", ENC_TASK_STACK,
                                            NULL, ENC_TASK_PRIO, &s_enc_task, ENC_TASK_CORE);
    if (ok != pdPASS) {
        s_run = false;
        s_enc_task = NULL;
        return ESP_FAIL;
    }
    return ESP_OK;
}

void audio_encoder_pipeline_stop(void)
{
    if (!s_run && s_enc_task == NULL) {
        return;
    }
    s_run = false;
    if (s_enc_task != NULL && s_stop_sem != NULL) {
        (void)xSemaphoreTake(s_stop_sem, pdMS_TO_TICKS(1500));
    }
    s_enc_task = NULL;
}

void audio_encoder_pipeline_set_ldac_eqmid(bt_ldac_eqmid_t eqmid)
{
    s_pending_eqmid = eqmid;
    s_ldac_eqmid_dirty = true;
}

void audio_encoder_pipeline_set_lhdc_quality(uint8_t quality_idx)
{
    s_pending_lhdc_qual = quality_idx;
    s_lhdc_qual_dirty = true;
}

void audio_encoder_pipeline_set_aac_params(uint32_t bitrate_bps, bool vbr, bool force)
{
    s_pending_aac_br = bitrate_bps;
    s_pending_aac_vbr = vbr;
    s_pending_aac_force = force;
    s_aac_params_dirty = true;
}

void audio_encoder_pipeline_get_stats(audio_pipe_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    *out_stats = s_stats;
    out_stats->source = s_source;
    out_stats->usb_rate_hz = s_usb_rate_hz;
    out_stats->usb_bits = s_usb_bits;
    out_stats->usb_active = s_usb_active;
    out_stats->bt_codec = s_active_cfg.active_codec;
    out_stats->bt_rate_hz = s_active_cfg.sample_rate_hz;
    out_stats->bt_mtu = s_active_cfg.audio_mtu;
    out_stats->ring_used_bytes = audio_ring_used(&s_ring);
    out_stats->ring_capacity_bytes = PCM_RING_BYTES;
}

void audio_encoder_pipeline_reset_stats(void)
{
    s_stats.ring_overruns = 0;
    s_stats.ring_underruns = 0;
    s_stats.encoded_frames = 0;
    s_stats.tx_packets_ok = 0;
    s_stats.tx_retries = 0;
    s_stats.tx_drops = 0;
    s_stats.enc_avg_us = 0;
    s_stats.enc_max_us = 0;
    s_stats.frame_budget_us = 0;
}

static pcm_pull_ctx_t s_ext_pull;

bool audio_encoder_pipeline_is_running(void)
{
    return s_run;
}

void audio_encoder_pipeline_external_pull_reset(uint32_t target_rate_hz)
{
    memset(&s_ext_pull, 0, sizeof(s_ext_pull));
    s_ext_pull.dst_rate = target_rate_hz ? target_rate_hz : 48000u;
    audio_ring_reset(&s_ring);
}

bool audio_encoder_pipeline_external_pull_s32(int32_t *dst_lr, uint32_t frames,
                                              uint32_t target_rate_hz, bool *out_active)
{
    if (dst_lr == NULL || frames == 0u) {
        if (out_active) *out_active = false;
        return false;
    }

    const uint32_t safe_bt = target_rate_hz ? target_rate_hz : 48000u;
    if (s_source == AUDIO_PIPE_SRC_TONE) {
        pull_pcm_s32(&s_ext_pull, dst_lr, frames, safe_bt);
        if (out_active) *out_active = true;
        return true;
    }

    const uint32_t usb_rate = s_usb_rate_hz ? s_usb_rate_hz : safe_bt;
    const bool same_rate = (usb_rate == safe_bt);
    const uint32_t need_bytes = same_rate
        ? (frames * 8u)
        : (((uint32_t)(((uint64_t)frames * usb_rate + safe_bt - 1u) / safe_bt) + 4u) * 8u);
    const uint32_t prefill_bytes = calc_usb_prefill_bytes(usb_rate, frames, safe_bt);
    const uint32_t used = audio_ring_used(&s_ring);

    if (!s_ext_pull.prefilled) {
        if (used < prefill_bytes) {
            memset(dst_lr, 0, frames * 8u);
            s_ext_pull.primed = false;
            s_ext_pull.rate_trim_ppm = 0;
            s_ext_pull.drift_err_int = 0;
            if (out_active) *out_active = false;
            return false;
        }
        s_ext_pull.prefilled = true;
        s_ext_pull.low_wait_ms = 0;
    }

    if (used < need_bytes) {
        s_ext_pull.low_wait_ms++;
        if (s_ext_pull.low_wait_ms >= 6u) {
            s_ext_pull.prefilled = false;
            s_ext_pull.primed = false;
            s_ext_pull.low_wait_ms = 0;
        }
        memset(dst_lr, 0, frames * 8u);
        if (out_active) *out_active = false;
        return false;
    }
    s_ext_pull.low_wait_ms = 0;

    if (same_rate) {
        s_ext_pull.rate_trim_ppm = 0;
        s_ext_pull.drift_err_int = 0;
    } else {
        const int32_t err_bytes = (int32_t)used - (int32_t)prefill_bytes;
        int64_t new_int = s_ext_pull.drift_err_int + (int64_t)err_bytes;
        if (new_int > 6000000LL) new_int = 6000000LL;
        if (new_int < -6000000LL) new_int = -6000000LL;
        s_ext_pull.drift_err_int = new_int;

        int32_t trim_ppm = (err_bytes / 2048) + (int32_t)(new_int / 250000LL);
        if (trim_ppm > 35) trim_ppm = 35;
        if (trim_ppm < -35) trim_ppm = -35;
        s_ext_pull.rate_trim_ppm = trim_ppm;
    }

    pull_pcm_s32(&s_ext_pull, dst_lr, frames, safe_bt);
    if (out_active) *out_active = true;
    return true;
}
