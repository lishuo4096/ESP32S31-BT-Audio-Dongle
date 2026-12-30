/*
 * s31_asrc.c — Reusable Adaptive Two-Stage Hybrid ASRC (HB71 + 64x32/64x12 Kaiser Sinc)
 *
 * Hot-loop design notes (ESP32-S31 RV32IMAFC 360 MHz):
 *   - ZERO `double` operations inside per-sample loops (pure 32-bit Q28 integer phase)
 *   - Dual-accumulator 4x-unrolled dot products (`l0a/l0b`, `l1a/l1b`, `r0a/r0b`, `r1a/r1b`)
 *     break 4-cycle hardware `fmadd.s` write-back stalls
 *   - Stage-1 Half-Band runs in small stack scratch (zero PSRAM round-trips)
 */

#include "s31_asrc.h"

#include <math.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define S31_ASRC_IRAM IRAM_ATTR
#else
#define S31_ASRC_IRAM
#endif

#define HB_HALF_TAPS    18u
#define HB_CHUNK_OUT    64u     /* 64 Stage-2 outputs = 128 raw frames per stack chunk */
#define Q28_ONE         (1u << 28)
#define Q28_MASK        (Q28_ONE - 1u)
#define Q28_SCALE_D     (268435456.0)
#define Q22_INV_F       (1.0f / 4194304.0f)

/* 71-tap Half-Band Kaiser FIR (beta=9.5): +/-0.0011 dB @ 0..20 kHz, <= -96.6 dB stopband */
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

/* Polyphase Kaiser-Sinc tables (total 11.4 KB in fast Internal SRAM):
 *   - 64x32 (8.3 KB): dst <= 50 kHz (fc=0.472, beta=8.4)
 *   - 64x12 (3.1 KB): dst >  50 kHz (fc=0.420, beta=8.5) */
static float s_poly32[S31_ASRC_POLY_PHASES + 1u][S31_ASRC_TAPS_STD] __attribute__((aligned(16)));
static float s_poly12[S31_ASRC_POLY_PHASES + 1u][S31_ASRC_TAPS_HR]  __attribute__((aligned(16)));
static bool  s_tables_ready = false;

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

static void build_poly_table(float *tbl_flat, uint32_t taps, double fc, double beta)
{
    const uint32_t half = taps / 2u;
    const double inv_i0 = 1.0 / bessel_i0(beta);
    const double pi = 3.14159265358979323846;
    double tmp[S31_ASRC_TAPS_STD];

    for (uint32_t p = 0; p <= S31_ASRC_POLY_PHASES; p++) {
        const double frac = (double)p / (double)S31_ASRC_POLY_PHASES;
        double sum = 0.0;
        for (uint32_t k = 0; k < taps; k++) {
            const double t = ((double)k - (double)(half - 1u)) - frac;
            const double sinc = (fabs(t) < 1e-12) ? (2.0 * fc) : (sin(2.0 * pi * fc * t) / (pi * t));
            const double u = t / (double)half;
            double w = 0.0;
            if (fabs(u) < 1.0) {
                w = bessel_i0(beta * sqrt(1.0 - u * u)) * inv_i0;
            }
            tmp[k] = sinc * w;
            sum += tmp[k];
        }
        const double inv_s = (sum > 1e-12) ? (1.0 / sum) : 1.0;
        float *row = tbl_flat + p * taps;
        for (uint32_t k = 0; k < taps; k++) {
            row[k] = (float)(tmp[k] * inv_s);
        }
    }
}

void s31_asrc_init_tables(void)
{
    if (s_tables_ready) return;
    /* 44.1 / 48 kHz: 32-tap (18k=-0.0002 dB, 20k=-0.19 dB, img28k=-93.9 dB) */
    build_poly_table(&s_poly32[0][0], S31_ASRC_TAPS_STD, 0.472, 8.4);
    /* 88.2 / 96 kHz: 12-tap (20k=-0.0041 dB, 24k=-0.077 dB, img76k=-108.7 dB) */
    build_poly_table(&s_poly12[0][0], S31_ASRC_TAPS_HR,  0.420, 8.5);
    s_tables_ready = true;
}

void s31_asrc_reset(s31_asrc_t *a, uint32_t src_rate_hz, uint32_t dst_rate_hz)
{
    if (!a) return;
    if (!s_tables_ready) s31_asrc_init_tables();

    if (src_rate_hz == 0u) src_rate_hz = 48000u;
    if (dst_rate_hz == 0u) dst_rate_hz = 48000u;

    memset(a, 0, sizeof(*a));
    a->src_rate_hz = src_rate_hz;
    a->dst_rate_hz = dst_rate_hz;
    a->use_hb      = (src_rate_hz * 2u >= dst_rate_hz * 3u);
    a->taps        = (dst_rate_hz > 50000u) ? (uint8_t)S31_ASRC_TAPS_HR : (uint8_t)S31_ASRC_TAPS_STD;
    const double eff_src = a->use_hb ? ((double)src_rate_hz * 0.5) : (double)src_rate_hz;
    a->nom_ratio   = eff_src / (double)dst_rate_hz;
    a->prev_step_q28 = (uint32_t)llround(a->nom_ratio * Q28_SCALE_D);
    a->step_primed = false;
    a->dpll_max_ppm = 2000.0;
}

double s31_asrc_dpll_update(s31_asrc_t *a, uint32_t out_frames, double err_ms, bool freeze)
{
    if (!a) return 0.0;
    if (freeze) {
        return a->dpll_trim_ppm;
    }

    const double dst_hz = (a->dst_rate_hz > 0u) ? (double)a->dst_rate_hz : 48000.0;
    const double dt_ms = ((double)out_frames * 1000.0) / dst_hz;
    const double lim = (a->dpll_max_ppm > 10.0) ? a->dpll_max_ppm : 2000.0;

    /* 1.5 s EMA low-pass filter on watermark error (suppresses +/-20 ms BT jitter > 90x) */
    const double alpha = dt_ms / 1500.0;
    a->dpll_err_lp_ms += alpha * (err_ms - a->dpll_err_lp_ms);

    /* Critically damped PI (omega_n = 0.0122 rad/s, zeta = 1.02) */
    const double kp = 25.0;           /* ppm per ms */
    const double ki_per_ms = 0.00015; /* 0.15 ppm / (ms * s) */
    const double p_term = kp * a->dpll_err_lp_ms;
    const double raw_out = p_term + a->dpll_int_ppm;

    /* Anti-windup conditional integration */
    if (!((raw_out >= lim && a->dpll_err_lp_ms > 0.0) ||
          (raw_out <= -lim && a->dpll_err_lp_ms < 0.0))) {
        a->dpll_int_ppm += a->dpll_err_lp_ms * ki_per_ms * dt_ms;
        if (a->dpll_int_ppm >  lim) a->dpll_int_ppm =  lim;
        if (a->dpll_int_ppm < -lim) a->dpll_int_ppm = -lim;
    }

    double target_ppm = p_term + a->dpll_int_ppm;
    if (target_ppm >  lim) target_ppm =  lim;
    if (target_ppm < -lim) target_ppm = -lim;

    /* 50 ms slew smoother on output ratio */
    const double slew = dt_ms / 50.0;
    a->dpll_trim_ppm += (slew < 0.5 ? slew : 0.5) * (target_ppm - a->dpll_trim_ppm);
    return a->dpll_trim_ppm;
}

uint32_t s31_asrc_stage2_needed(const s31_asrc_t *a, uint32_t out_frames, double trim_ppm)
{
    if (!a) return 0u;
    const double cur_r = a->nom_ratio * (1.0 + trim_ppm * 1e-6);
    const double prev_r = a->step_primed ? ((double)a->prev_step_q28 / Q28_SCALE_D) : cur_r;
    const double max_r = (cur_r > prev_r) ? cur_r : prev_r;
    const uint32_t need = (uint32_t)a->taps + (uint32_t)ceil((double)out_frames * max_r) + 2u;
    return (need <= S31_ASRC_S2_CAP) ? need : S31_ASRC_S2_CAP;
}

uint32_t s31_asrc_raw_needed_for_stage2(const s31_asrc_t *a, uint32_t need_s2)
{
    if (!a) return 0u;
    if (need_s2 > S31_ASRC_S2_CAP) need_s2 = S31_ASRC_S2_CAP;
    if (a->s2_cnt >= need_s2) return 0u;
    const uint32_t want = need_s2 - a->s2_cnt;
    return a->use_hb ? (want * 2u) : want;
}

/* 71-tap Half-Band 2x decimator (18 symmetric FMAs + 0.5 center tap per channel) */
static void S31_ASRC_IRAM hb71_decimate_2x(const float * __restrict xl, const float * __restrict xr,
                                           float * __restrict yl, float * __restrict yr,
                                           uint32_t out_n)
{
    const float * __restrict h = s_hb71_odd;
    for (uint32_t i = 0; i < out_n; i++) {
        const uint32_t c = (S31_ASRC_HB_OVERLAP / 2u) + (i << 1);
        float al0 = 0.5f * xl[c], al1 = 0.0f;
        float ar0 = 0.5f * xr[c], ar1 = 0.0f;
        for (uint32_t k = 0; k < HB_HALF_TAPS; k += 2u) {
            const uint32_t d0 = (k << 1) + 1u;
            const uint32_t d1 = d0 + 2u;
            const float hk0 = h[k];
            const float hk1 = h[k + 1u];
            al0 += hk0 * (xl[c - d0] + xl[c + d0]);
            al1 += hk1 * (xl[c - d1] + xl[c + d1]);
            ar0 += hk0 * (xr[c - d0] + xr[c + d0]);
            ar1 += hk1 * (xr[c - d1] + xr[c + d1]);
        }
        yl[i] = al0 + al1;
        yr[i] = ar0 + ar1;
    }
}

uint32_t S31_ASRC_IRAM s31_asrc_feed_s32_interleaved(s31_asrc_t *a, const int32_t *lr, uint32_t raw_frames)
{
    if (!a || !lr || raw_frames == 0u || a->s2_cnt >= S31_ASRC_S2_CAP) return 0u;
    const uint32_t space = S31_ASRC_S2_CAP - a->s2_cnt;

    if (!a->use_hb) {
        const uint32_t n = (raw_frames <= space) ? raw_frames : space;
        float * __restrict dl = a->s2_l + a->s2_cnt;
        float * __restrict dr = a->s2_r + a->s2_cnt;
        for (uint32_t i = 0; i < n; i++) {
            dl[i] = (float)lr[2u * i];
            dr[i] = (float)lr[2u * i + 1u];
        }
        a->s2_cnt += n;
        return n;
    }

    if (!a->hb_primed) {
        memset(a->hb_l, 0, sizeof(a->hb_l));
        memset(a->hb_r, 0, sizeof(a->hb_r));
        a->hb_primed = true;
    }

    uint32_t pairs_avail = raw_frames / 2u;
    if (pairs_avail > space) pairs_avail = space;
    uint32_t consumed_raw = 0u;

    float work_l[S31_ASRC_HB_OVERLAP + HB_CHUNK_OUT * 2u];
    float work_r[S31_ASRC_HB_OVERLAP + HB_CHUNK_OUT * 2u];

    while (pairs_avail > 0u) {
        const uint32_t out_n = (pairs_avail <= HB_CHUNK_OUT) ? pairs_avail : HB_CHUNK_OUT;
        const uint32_t in_n = out_n * 2u;
        memcpy(work_l, a->hb_l, sizeof(a->hb_l));
        memcpy(work_r, a->hb_r, sizeof(a->hb_r));

        const int32_t *src = lr + consumed_raw * 2u;
        float *wl = work_l + S31_ASRC_HB_OVERLAP;
        float *wr = work_r + S31_ASRC_HB_OVERLAP;
        for (uint32_t i = 0; i < in_n; i++) {
            wl[i] = (float)src[2u * i];
            wr[i] = (float)src[2u * i + 1u];
        }

        hb71_decimate_2x(work_l, work_r, a->s2_l + a->s2_cnt, a->s2_r + a->s2_cnt, out_n);

        memcpy(a->hb_l, work_l + in_n, sizeof(a->hb_l));
        memcpy(a->hb_r, work_r + in_n, sizeof(a->hb_r));
        a->s2_cnt += out_n;
        consumed_raw += in_n;
        pairs_avail -= out_n;
    }
    return consumed_raw;
}

uint32_t S31_ASRC_IRAM s31_asrc_feed_f32_planar(s31_asrc_t *a, const float *in_l, const float *in_r, uint32_t raw_frames)
{
    if (!a || !in_l || !in_r || raw_frames == 0u || a->s2_cnt >= S31_ASRC_S2_CAP) return 0u;
    const uint32_t space = S31_ASRC_S2_CAP - a->s2_cnt;

    if (!a->use_hb) {
        const uint32_t n = (raw_frames <= space) ? raw_frames : space;
        memcpy(a->s2_l + a->s2_cnt, in_l, n * sizeof(float));
        memcpy(a->s2_r + a->s2_cnt, in_r, n * sizeof(float));
        a->s2_cnt += n;
        return n;
    }

    if (!a->hb_primed) {
        memset(a->hb_l, 0, sizeof(a->hb_l));
        memset(a->hb_r, 0, sizeof(a->hb_r));
        a->hb_primed = true;
    }

    uint32_t pairs_avail = raw_frames / 2u;
    if (pairs_avail > space) pairs_avail = space;
    uint32_t consumed_raw = 0u;

    float work_l[S31_ASRC_HB_OVERLAP + HB_CHUNK_OUT * 2u];
    float work_r[S31_ASRC_HB_OVERLAP + HB_CHUNK_OUT * 2u];

    while (pairs_avail > 0u) {
        const uint32_t out_n = (pairs_avail <= HB_CHUNK_OUT) ? pairs_avail : HB_CHUNK_OUT;
        const uint32_t in_n = out_n * 2u;
        memcpy(work_l, a->hb_l, sizeof(a->hb_l));
        memcpy(work_r, a->hb_r, sizeof(a->hb_r));
        memcpy(work_l + S31_ASRC_HB_OVERLAP, in_l + consumed_raw, in_n * sizeof(float));
        memcpy(work_r + S31_ASRC_HB_OVERLAP, in_r + consumed_raw, in_n * sizeof(float));

        hb71_decimate_2x(work_l, work_r, a->s2_l + a->s2_cnt, a->s2_r + a->s2_cnt, out_n);

        memcpy(a->hb_l, work_l + in_n, sizeof(a->hb_l));
        memcpy(a->hb_r, work_r + in_n, sizeof(a->hb_r));
        a->s2_cnt += out_n;
        consumed_raw += in_n;
        pairs_avail -= out_n;
    }
    return consumed_raw;
}

/*
 * Specialized 12-tap Q28 kernel (88.2 / 96 kHz):
 *   - 4x unrolled dual accumulators hide 4-cycle RISC-V fmadd.s latency completely
 *   - ZERO `double` operations in inner loop
 */
static uint32_t S31_ASRC_IRAM poly12_q28_f32(const float * __restrict xl, const float * __restrict xr,
                                             float * __restrict ol, float * __restrict or_,
                                             uint32_t n_frames, uint32_t max_pos,
                                             uint32_t *io_ph_q28, uint32_t step_q28, int32_t dstep_q28)
{
    uint32_t ph = *io_ph_q28;
    uint32_t pos = 0u;

    for (uint32_t i = 0; i < n_frames; i++) {
        if (pos > max_pos) pos = max_pos;
        const uint32_t p0 = ph >> 22;
        const float alpha = (float)(ph & 0x3FFFFFu) * Q22_INV_F;
        const float * __restrict c0 = s_poly12[p0];
        const float * __restrict c1 = s_poly12[p0 + 1u];
        const float * __restrict pl = xl + pos;
        const float * __restrict pr = xr + pos;

        float l0a = 0.0f, l0b = 0.0f, l1a = 0.0f, l1b = 0.0f;
        float r0a = 0.0f, r0b = 0.0f, r1a = 0.0f, r1b = 0.0f;

        #define ACC4(idx) do { \
            const float vl0 = pl[(idx)+0], vr0 = pr[(idx)+0], a0 = c0[(idx)+0], b0 = c1[(idx)+0]; \
            const float vl1 = pl[(idx)+1], vr1 = pr[(idx)+1], a1 = c0[(idx)+1], b1 = c1[(idx)+1]; \
            const float vl2 = pl[(idx)+2], vr2 = pr[(idx)+2], a2 = c0[(idx)+2], b2 = c1[(idx)+2]; \
            const float vl3 = pl[(idx)+3], vr3 = pr[(idx)+3], a3 = c0[(idx)+3], b3 = c1[(idx)+3]; \
            l0a += vl0 * a0; l0b += vl1 * a1; l1a += vl0 * b0; l1b += vl1 * b1; \
            r0a += vr0 * a0; r0b += vr1 * a1; r1a += vr0 * b0; r1b += vr1 * b1; \
            l0a += vl2 * a2; l0b += vl3 * a3; l1a += vl2 * b2; l1b += vl3 * b3; \
            r0a += vr2 * a2; r0b += vr3 * a3; r1a += vr2 * b2; r1b += vr3 * b3; \
        } while (0)

        ACC4(0);
        ACC4(4);
        ACC4(8);
        #undef ACC4

        const float l0 = l0a + l0b, l1 = l1a + l1b;
        const float r0 = r0a + r0b, r1 = r1a + r1b;
        ol[i]  = l0 + alpha * (l1 - l0);
        or_[i] = r0 + alpha * (r1 - r0);

        step_q28 = (uint32_t)((int32_t)step_q28 + dstep_q28);
        ph += step_q28;
        pos += (ph >> 28);
        ph &= Q28_MASK;
    }

    *io_ph_q28 = ph;
    return pos;
}

/*
 * Specialized 32-tap Q28 kernel (44.1 / 48 kHz):
 *   - 4x unrolled dual accumulators for full FMA pipeline utilization
 */
static uint32_t S31_ASRC_IRAM poly32_q28_f32(const float * __restrict xl, const float * __restrict xr,
                                             float * __restrict ol, float * __restrict or_,
                                             uint32_t n_frames, uint32_t max_pos,
                                             uint32_t *io_ph_q28, uint32_t step_q28, int32_t dstep_q28)
{
    uint32_t ph = *io_ph_q28;
    uint32_t pos = 0u;

    for (uint32_t i = 0; i < n_frames; i++) {
        if (pos > max_pos) pos = max_pos;
        const uint32_t p0 = ph >> 22;
        const float alpha = (float)(ph & 0x3FFFFFu) * Q22_INV_F;
        const float * __restrict c0 = s_poly32[p0];
        const float * __restrict c1 = s_poly32[p0 + 1u];
        const float * __restrict pl = xl + pos;
        const float * __restrict pr = xr + pos;

        float l0a = 0.0f, l0b = 0.0f, l1a = 0.0f, l1b = 0.0f;
        float r0a = 0.0f, r0b = 0.0f, r1a = 0.0f, r1b = 0.0f;

        for (uint32_t k = 0; k < S31_ASRC_TAPS_STD; k += 4u) {
            const float vl0 = pl[k + 0], vr0 = pr[k + 0], a0 = c0[k + 0], b0 = c1[k + 0];
            const float vl1 = pl[k + 1], vr1 = pr[k + 1], a1 = c0[k + 1], b1 = c1[k + 1];
            const float vl2 = pl[k + 2], vr2 = pr[k + 2], a2 = c0[k + 2], b2 = c1[k + 2];
            const float vl3 = pl[k + 3], vr3 = pr[k + 3], a3 = c0[k + 3], b3 = c1[k + 3];
            l0a += vl0 * a0; l0b += vl1 * a1; l1a += vl0 * b0; l1b += vl1 * b1;
            r0a += vr0 * a0; r0b += vr1 * a1; r1a += vr0 * b0; r1b += vr1 * b1;
            l0a += vl2 * a2; l0b += vl3 * a3; l1a += vl2 * b2; l1b += vl3 * b3;
            r0a += vr2 * a2; r0b += vr3 * a3; r1a += vr2 * b2; r1b += vr3 * b3;
        }

        const float l0 = l0a + l0b, l1 = l1a + l1b;
        const float r0 = r0a + r0b, r1 = r1a + r1b;
        ol[i]  = l0 + alpha * (l1 - l0);
        or_[i] = r0 + alpha * (r1 - r0);

        step_q28 = (uint32_t)((int32_t)step_q28 + dstep_q28);
        ph += step_q28;
        pos += (ph >> 28);
        ph &= Q28_MASK;
    }

    *io_ph_q28 = ph;
    return pos;
}

bool S31_ASRC_IRAM s31_asrc_process_f32_planar(s31_asrc_t *a, float *out_l, float *out_r,
                                               uint32_t out_frames, double trim_ppm)
{
    if (!a || !out_l || !out_r || out_frames == 0u) return false;
    const uint32_t need = s31_asrc_stage2_needed(a, out_frames, trim_ppm);
    if (a->s2_cnt < need) return false;

    const double end_r = a->nom_ratio * (1.0 + trim_ppm * 1e-6);
    const uint32_t end_q28 = (uint32_t)llround(end_r * Q28_SCALE_D);
    const uint32_t start_q28 = a->step_primed ? a->prev_step_q28 : end_q28;
    const int32_t dstep_q28 = (int32_t)(((int64_t)end_q28 - (int64_t)start_q28) / (int64_t)out_frames);
    a->prev_step_q28 = end_q28;
    a->step_primed = true;

    const uint32_t max_pos = a->s2_cnt - (uint32_t)a->taps;
    uint32_t consumed;
    if (a->taps == S31_ASRC_TAPS_HR) {
        consumed = poly12_q28_f32(a->s2_l, a->s2_r, out_l, out_r,
                                  out_frames, max_pos, &a->ph_q28, start_q28, dstep_q28);
    } else {
        consumed = poly32_q28_f32(a->s2_l, a->s2_r, out_l, out_r,
                                  out_frames, max_pos, &a->ph_q28, start_q28, dstep_q28);
    }

    if (consumed > 0u) {
        if (consumed < a->s2_cnt) {
            const uint32_t rem = a->s2_cnt - consumed;
            memmove(a->s2_l, a->s2_l + consumed, rem * sizeof(float));
            memmove(a->s2_r, a->s2_r + consumed, rem * sizeof(float));
            a->s2_cnt = rem;
        } else {
            a->s2_cnt = 0u;
        }
    }
    return true;
}

static inline int32_t S31_ASRC_IRAM clamp_f_to_s32(float v)
{
    if (v > 2147483520.0f) return 2147483520;
    if (v < -2147483648.0f) return (-2147483647 - 1);
    return (int32_t)v;
}

bool S31_ASRC_IRAM s31_asrc_process_s32_interleaved(s31_asrc_t *a, int32_t *out_lr,
                                                    uint32_t out_frames, double trim_ppm)
{
    if (!a || !out_lr || out_frames == 0u || out_frames > 128u) return false;
    float tmp_l[128], tmp_r[128];
    if (!s31_asrc_process_f32_planar(a, tmp_l, tmp_r, out_frames, trim_ppm)) {
        return false;
    }
    for (uint32_t i = 0; i < out_frames; i++) {
        out_lr[2u * i]      = clamp_f_to_s32(tmp_l[i]);
        out_lr[2u * i + 1u] = clamp_f_to_s32(tmp_r[i]);
    }
    return true;
}
