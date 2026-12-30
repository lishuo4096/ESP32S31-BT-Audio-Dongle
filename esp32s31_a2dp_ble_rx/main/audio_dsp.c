/*
 * ESP32-S31 Modular Slot-Based Floating-Point Audio DSP V2 Engine (v2.3)
 *
 * Shared identically by TX (Core 0 USB ingress) and RX (BT decoder ingress).
 * Compiled with -O3 + IRAM_ATTR block-wise scalar RV32F FPU loops.
 *
 * Algorithm Architecture:
 *   - Cytomic TPT-SVF (Linear Trapezoidal Integrated State Variable Filter) for
 *     all 10-band PEQ filters, Dynamic Loudness shelves, MaxxBass filters, and
 *     Multi-Band DRC crossovers (zero low-freq float32 quantization noise &
 *     zipper-free live parameter modulation).
 *   - Waves MaxxBass-Style Virtual Bass: pre-HPF sub-bass extraction -> 2nd-order
 *     SVF LPF -> envelope-normalized non-linear harmonic generator (2nd/3rd/4th) ->
 *     compressed dynamic envelope re-shaping -> 2nd-order SVF Bandpass -> stereo mix.
 *   - Volume-Linked ISO-226 Dynamic Loudness: live playback volume feedback from
 *     USB FU2 / AVRCP / BLE VCP drives zipper-free TPT-SVF bass & treble shelves.
 *   - True-RMS Soft-Knee Compressor & Multi-Band DRC using 3rd-order IEEE-754
 *     minimax log2/exp2 (< 0.006 dB accuracy, branchless IRAM, zero libm stalls).
 *   - 1.5 ms True Lookahead Peak Limiter with compact static delay pool (2.6 KB),
 *     peak-hold window + smooth lookahead ramp -> zero transient overshoot.
 *   - Zero dynamic allocation in audio path; atomic double-buffered bank swap
 *     preserves filter states across matching slot UIDs for click-free tuning.
 */

#include "audio_dsp.h"
#include "audio_backend_a2dp_rx.h"

#include <math.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"
#include "nvs.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *TAG = "audio_dsp";

#define DSP_NVS_NS        "s31_dsp"
#define DSP_NVS_KEY_V2    "cfg_v2"
#define DSP_BLOCK_MAX     128u
#define DSP_S32_TO_F      (1.0f / 2147483648.0f)
#define DSP_F_TO_S32      2147483647.0f

/* Compact static delay pool for 1.5 ms True Lookahead Limiter (~2.6 KB total in DRAM) */
#define DSP_LIM_MAX_SLOTS 2u
#define DSP_LIM_DELAY_CAP 160u /* >= 1.5 ms @ 96 kHz (144 samples) */

static const float k_iso_freqs[S31_DSPV2_PEQ_BANDS] = {
    31.0f, 62.0f, 125.0f, 250.0f, 500.0f,
    1000.0f, 2000.0f, 4000.0f, 8000.0f, 16000.0f
};

/* ---------------- Compiled Runtime Structures ---------------- */
typedef struct {
    bool  active;
    float a1, a2, a3;
    float m0, m1, m2;
    float ic1_l, ic2_l;
    float ic1_r, ic2_r;
} dsp_svf_t;

typedef struct {
    bool  active;
    float a1, a2, a3;
    float m0, m1, m2;
    float ic1, ic2;
} dsp_svf_mono_t;

typedef struct {
    uint8_t  in_use;
    uint8_t  uid;
    uint16_t wr;
    uint16_t delay_n;
    uint32_t rate_hz;
    float    dl[DSP_LIM_DELAY_CAP];
    float    dr[DSP_LIM_DELAY_CAP];
} dsp_lim_delay_t;

typedef struct {
    uint8_t enabled;
    float   pregain_lin;
    float   thresh_db;
    float   knee_db;
    float   slope;
    float   att_a;
    float   rel_a;
    float   makeup_lin;
    float   env;
} dsp_drc_band_rt_t;

typedef struct {
    uint8_t type;
    uint8_t enabled;
    uint8_t uid;
    uint8_t mode;
    union {
        struct {
            dsp_svf_t svf[S31_DSPV2_PEQ_BANDS];
        } peq;
        struct {
            float   gain_l;
            float   gain_r;
            float   width;
            uint8_t mono_fold;
        } gain;
        struct {
            float alpha;
            float g_direct;
            float g_cross;
            float lp_l;
            float lp_r;
        } crossfeed;
        struct {
            dsp_svf_t      sub_hpf;   /* Optional dry-path subsonic protection HPF */
            dsp_svf_mono_t sub_lpf;   /* 2nd-order sub-bass fundamental extractor */
            dsp_svf_mono_t bp_hpf;    /* 2nd-order harmonic bandpass HPF (strips DC + f0) */
            dsp_svf_mono_t bp_lpf;    /* 2nd-order harmonic bandpass LPF (strips >4*f0 mud) */
            float          att_a;
            float          rel_a;
            float          drive;
            float          mix;
            float          env;
        } vbass;
        struct {
            float   hpf_a;
            float   drive;
            float   mix;
            uint8_t mode;
            float   hp_in_l, hp_out_l;
            float   hp_in_r, hp_out_r;
            float   dc_l, dc_r;
        } exciter;
        struct {
            dsp_svf_t low_shelf;
            dsp_svf_t high_shelf;
            float     strength;
            float     ref_db;
            float     bass_max_db;
            float     treb_max_db;
            float     fs;
            float     smooth_vol_db;
            float     last_calc_vol_db;
        } loudness;
        struct {
            float thresh_db;
            float knee_db;
            float ratio;
            float slope;     /* 1.0 - 1.0/ratio */
            float att_a;
            float rel_a;
            float makeup_lin;
            float env_sq;    /* Mean-square energy for True-RMS detection */
        } comp;
        struct {
            float    ceil_lin;
            float    inv_ceil;
            float    att_la;
            float    rel_a;
            float    peak_hold;
            float    gain_env;
            uint16_t delay_n;
            uint16_t hold_cnt;
            uint8_t  soft_mode;
            int8_t   pool_idx; /* Index into s_lim_pool[], or -1 if zero-delay fallback */
        } limiter;
        struct {
            uint8_t           mode;        /* 0=Full, 1=2-Band, 2=3-Band */
            uint8_t           xover_order; /* 0=Butterworth 12dB, 1=LR4 24dB */
            dsp_svf_t         lp1[2];
            dsp_svf_t         hp1[2];
            dsp_svf_t         lp2[2];
            dsp_svf_t         hp2[2];
            dsp_svf_t         ap2;         /* Phase alignment for low band in 3-band LR4 */
            dsp_drc_band_rt_t band[3];
        } drc;
    } u;
} dsp_slot_rt_t;

typedef struct {
    bool          master_enable;
    float         preamp_lin;
    uint32_t      rate_hz;
    uint8_t       slot_count;
    dsp_slot_rt_t slots[S31_DSPV2_MAX_SLOTS];
} dsp_rt_bank_t;

static portMUX_TYPE     s_dsp_mux = portMUX_INITIALIZER_UNLOCKED;
static EXT_RAM_BSS_ATTR s31_dspv2_cfg_t s_cfg;
static dsp_rt_bank_t    s_banks[2];
static dsp_lim_delay_t  s_lim_pool[DSP_LIM_MAX_SLOTS];
static volatile int     s_active_bank = 0;
static volatile bool    s_initialized = false;

static volatile uint32_t s_telem_rate_hz = 48000u;
static volatile uint32_t s_telem_avg_us = 0u;
static volatile uint32_t s_telem_max_us = 0u;
static volatile uint64_t s_telem_blocks = 0u;
static volatile float    s_peak_in_l = 0.0f;
static volatile float    s_peak_in_r = 0.0f;
static volatile float    s_peak_out_l = 0.0f;
static volatile float    s_peak_out_r = 0.0f;
static volatile float    s_lim_min_gain = 1.0f;
static volatile float    s_comp_min_gain = 1.0f;

/* Real-time playback volume feedback for ISO-226 Dynamic Loudness */
static volatile float    s_playback_vol_db = 0.0f;
static volatile bool     s_playback_vol_valid = false;

/* Click-free Flash NVS save soft-mute ramp (prevents ~100 ms SPI flash cache stall crackle) */
static volatile bool     s_flash_mute_req = false;
static volatile float    s_flash_mute_gain = 1.0f;

static inline float clampf_v(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float db_to_lin(float db)
{
    return powf(10.0f, db * 0.05f);
}

static int16_t lin_to_db_x10(float lin)
{
    if (lin <= 1e-5f) {
        return -960;
    }
    float db = 20.0f * log10f(lin);
    if (db < -96.0f) db = -96.0f;
    if (db > 6.0f) db = 6.0f;
    return (int16_t)lrintf(db * 10.0f);
}

/* 3rd-order IEEE-754 minimax log2f/exp2f (< 0.006 dB accuracy, branchless IRAM, zero libm calls) */
static inline float IRAM_ATTR fast_log2f(float x)
{
    union { float f; uint32_t i; } u = { x };
    const int32_t exp_i = (int32_t)((u.i >> 23) & 0xFFu) - 127;
    u.i = (u.i & 0x007FFFFFu) | 0x3F800000u; /* mantissa in [1.0, 2.0) */
    const float m = u.f - 1.0f;              /* m in [0.0, 1.0) */
    return (float)exp_i + m * (1.440429f + m * (-0.650146f + m * 0.209717f));
}

static inline float IRAM_ATTR fast_exp2f(float p)
{
    if (p < -126.0f) p = -126.0f;
    if (p >  126.0f) p =  126.0f;
    const int32_t tr = (int32_t)p;
    const int32_t ip = tr - (((float)tr > p) ? 1 : 0);
    const float fp = p - (float)ip;          /* fp in [0.0, 1.0) */
    const float poly = 1.0f + fp * (0.693147f + fp * (0.240226f + fp * 0.066627f));
    union { uint32_t i; float f; } sc = { (uint32_t)(ip + 127) << 23 };
    return sc.f * poly;
}

static inline float IRAM_ATTR fast_soft_sat(float x)
{
    if (x > 1.5f) return 1.0f;
    if (x < -1.5f) return -1.0f;
    return x * (1.0f - 0.14814815f * x * x);
}

const char *audio_dsp_bq_type_str(s31_bq_type_t t)
{
    switch (t) {
    case S31_BQ_PEAKING:   return "Peak";
    case S31_BQ_LOWSHELF:  return "LowShelf";
    case S31_BQ_HIGHSHELF: return "HighShelf";
    case S31_BQ_LOWPASS:   return "LPF";
    case S31_BQ_HIGHPASS:  return "HPF";
    case S31_BQ_BANDPASS:  return "BPF";
    case S31_BQ_NOTCH:     return "Notch";
    case S31_BQ_ALLPASS:   return "AllPass";
    default:               return "?";
    }
}

const char *audio_dsp_mod_str(uint8_t mod_id)
{
    switch (mod_id) {
    case S31_DSP_MOD_EQ:      return "EQ";
    case S31_DSP_MOD_VBASS:   return "VBass";
    case S31_DSP_MOD_EXCITER: return "Exciter";
    case S31_DSP_MOD_LIMITER: return "Limiter";
    default:                  return "?";
    }
}

const char *audio_dsp_v2_mod_str(uint8_t mod_type)
{
    switch (mod_type) {
    case S31_MOD_PEQ:       return "PEQ";
    case S31_MOD_GAIN:      return "Gain/MS";
    case S31_MOD_CROSSFEED: return "Crossfeed";
    case S31_MOD_VBASS:     return "VBass";
    case S31_MOD_EXCITER:   return "Exciter";
    case S31_MOD_LOUDNESS:  return "Loudness";
    case S31_MOD_COMP:      return "Comp";
    case S31_MOD_LIMITER:   return "Limiter";
    case S31_MOD_DRC:       return "DRC";
    default:                return "None";
    }
}

/* ---------------- Cytomic TPT-SVF Coefficient Design ---------------- */
static void calc_svf_coeffs(s31_bq_type_t type, float fs, float freq_hz, float gain_db, float q,
                            float *a1, float *a2, float *a3, float *m0, float *m1, float *m2)
{
    if (fs < 8000.0f) fs = 48000.0f;
    const float fc = clampf_v(freq_hz, 15.0f, fs * 0.47f);
    const float qv = clampf_v(q, 0.2f, 16.0f);
    const float gd = clampf_v(gain_db, -18.0f, 18.0f);

    const float g0 = tanf((float)M_PI * fc / fs);
    const float A  = powf(10.0f, gd * 0.025f); /* 10^(dB/40) */

    float g = g0;
    float k = 1.0f / qv;
    float cm0 = 1.0f, cm1 = 0.0f, cm2 = 0.0f;

    switch (type) {
    case S31_BQ_PEAKING:
        k   = 1.0f / (qv * A);
        cm0 = 1.0f;
        cm1 = k * (A * A - 1.0f);
        cm2 = 0.0f;
        break;
    case S31_BQ_LOWSHELF:
        g   = g0 / sqrtf(A);
        cm0 = 1.0f;
        cm1 = k * (A - 1.0f);
        cm2 = A * A - 1.0f;
        break;
    case S31_BQ_HIGHSHELF:
        g   = g0 * sqrtf(A);
        cm0 = A * A;
        cm1 = k * (1.0f - A) * A;
        cm2 = 1.0f - A * A;
        break;
    case S31_BQ_LOWPASS:
        cm0 = 0.0f;
        cm1 = 0.0f;
        cm2 = 1.0f;
        break;
    case S31_BQ_HIGHPASS:
        cm0 = 1.0f;
        cm1 = -k;
        cm2 = -1.0f;
        break;
    case S31_BQ_BANDPASS:
        cm0 = 0.0f;
        cm1 = k; /* Constant 0 dB peak gain (matches RBJ BPF) */
        cm2 = 0.0f;
        break;
    case S31_BQ_NOTCH:
        cm0 = 1.0f;
        cm1 = -k;
        cm2 = 0.0f;
        break;
    case S31_BQ_ALLPASS:
        cm0 = 1.0f;
        cm1 = -2.0f * k;
        cm2 = 0.0f;
        break;
    default:
        break;
    }

    const float ca1 = 1.0f / (1.0f + g * (g + k));
    const float ca2 = g * ca1;
    const float ca3 = g * ca2;
    *a1 = ca1; *a2 = ca2; *a3 = ca3;
    *m0 = cm0; *m1 = cm1; *m2 = cm2;
}

static inline void setup_svf(dsp_svf_t *f, s31_bq_type_t type, float fs, float freq_hz, float gain_db, float q)
{
    f->active = true;
    calc_svf_coeffs(type, fs, freq_hz, gain_db, q, &f->a1, &f->a2, &f->a3, &f->m0, &f->m1, &f->m2);
}

static inline void setup_svf_mono(dsp_svf_mono_t *f, s31_bq_type_t type, float fs, float freq_hz, float gain_db, float q)
{
    f->active = true;
    calc_svf_coeffs(type, fs, freq_hz, gain_db, q, &f->a1, &f->a2, &f->a3, &f->m0, &f->m1, &f->m2);
}

static inline void copy_svf_state(dsp_svf_t *dst, const dsp_svf_t *src)
{
    dst->ic1_l = src->ic1_l;
    dst->ic2_l = src->ic2_l;
    dst->ic1_r = src->ic1_r;
    dst->ic2_r = src->ic2_r;
}

static inline void copy_svf_mono_state(dsp_svf_mono_t *dst, const dsp_svf_mono_t *src)
{
    dst->ic1 = src->ic1;
    dst->ic2 = src->ic2;
}

/* Volume-Linked ISO-226 Dynamic Loudness shelf coefficient updater (preserves SVF state!) */
static void update_loudness_shelves(dsp_slot_rt_t *rt, float vol_db, bool vol_valid)
{
    const float ref_db = rt->u.loudness.ref_db;
    float quiet_frac;
    if (vol_valid) {
        /* Real-time playback attenuation (-vol_db) combined with ref_db onset bias:
         *   Loud (0 dB, ref=-10 dB)  -> 0.00 (flat, zero bass bloat)
         *   Mid  (-15 dB, ref=-15)   -> 0.47 (gentle musical warmth)
         *   Quiet (-30 dB, ref=-15)  -> 0.89 (rich ISO-226 night contour)
         *   Whisper (-40 dB)         -> 1.00 (full contour) */
        quiet_frac = clampf_v(((-vol_db) + (-ref_db) * 0.40f - 4.0f) / 36.0f, 0.0f, 1.0f);
    } else {
        /* Fallback when no digital volume controller is active */
        quiet_frac = clampf_v(-ref_db / 36.0f, 0.0f, 1.0f);
    }

    const float scale = rt->u.loudness.strength * (vol_valid ? quiet_frac : (0.25f + 0.75f * quiet_frac));
    const float bg = rt->u.loudness.bass_max_db * scale;
    const float tg = rt->u.loudness.treb_max_db * scale;
    const float fs = rt->u.loudness.fs;

    if (bg >= 0.08f) {
        setup_svf(&rt->u.loudness.low_shelf, S31_BQ_LOWSHELF, fs, 95.0f, bg, 0.65f);
    } else {
        /* Smoothly flatten to 0 dB while preserving integrator state for click-free fade-out */
        setup_svf(&rt->u.loudness.low_shelf, S31_BQ_LOWSHELF, fs, 95.0f, 0.0f, 0.65f);
        rt->u.loudness.low_shelf.active = false;
    }

    if (tg >= 0.08f) {
        setup_svf(&rt->u.loudness.high_shelf, S31_BQ_HIGHSHELF, fs, 9500.0f, tg, 0.65f);
    } else {
        setup_svf(&rt->u.loudness.high_shelf, S31_BQ_HIGHSHELF, fs, 9500.0f, 0.0f, 0.65f);
        rt->u.loudness.high_shelf.active = false;
    }

    rt->u.loudness.last_calc_vol_db = vol_db;
}

/* Exported RBJ calculator preserved for legacy V1 API compatibility */
void audio_dsp_calc_rbj(s31_bq_type_t type, float fs, float freq_hz, float gain_db, float q,
                        float *b0, float *b1, float *b2, float *a1, float *a2)
{
    if (fs < 8000.0f) fs = 48000.0f;
    float fc = clampf_v(freq_hz, 15.0f, fs * 0.47f);
    float qv = clampf_v(q, 0.2f, 16.0f);
    float gd = clampf_v(gain_db, -18.0f, 18.0f);

    const float w0    = 2.0f * (float)M_PI * fc / fs;
    const float cosw0 = cosf(w0);
    const float sinw0 = sinf(w0);
    const float alpha = sinw0 / (2.0f * qv);
    const float A     = powf(10.0f, gd * 0.025f);

    float nb0 = 1.0f, nb1 = 0.0f, nb2 = 0.0f;
    float na0 = 1.0f, na1 = 0.0f, na2 = 0.0f;

    switch (type) {
    case S31_BQ_PEAKING:
        nb0 = 1.0f + alpha * A;
        nb1 = -2.0f * cosw0;
        nb2 = 1.0f - alpha * A;
        na0 = 1.0f + alpha / A;
        na1 = -2.0f * cosw0;
        na2 = 1.0f - alpha / A;
        break;
    case S31_BQ_LOWSHELF: {
        const float sq = 2.0f * sqrtf(A) * alpha;
        nb0 = A * ((A + 1.0f) - (A - 1.0f) * cosw0 + sq);
        nb1 = 2.0f * A * ((A - 1.0f) - (A + 1.0f) * cosw0);
        nb2 = A * ((A + 1.0f) - (A - 1.0f) * cosw0 - sq);
        na0 = (A + 1.0f) + (A - 1.0f) * cosw0 + sq;
        na1 = -2.0f * ((A - 1.0f) + (A + 1.0f) * cosw0);
        na2 = (A + 1.0f) + (A - 1.0f) * cosw0 - sq;
        break;
    }
    case S31_BQ_HIGHSHELF: {
        const float sq = 2.0f * sqrtf(A) * alpha;
        nb0 = A * ((A + 1.0f) + (A - 1.0f) * cosw0 + sq);
        nb1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cosw0);
        nb2 = A * ((A + 1.0f) + (A - 1.0f) * cosw0 - sq);
        na0 = (A + 1.0f) - (A - 1.0f) * cosw0 + sq;
        na1 = 2.0f * ((A - 1.0f) - (A + 1.0f) * cosw0);
        na2 = (A + 1.0f) - (A - 1.0f) * cosw0 - sq;
        break;
    }
    case S31_BQ_LOWPASS:
        nb0 = (1.0f - cosw0) * 0.5f;
        nb1 = 1.0f - cosw0;
        nb2 = (1.0f - cosw0) * 0.5f;
        na0 = 1.0f + alpha;
        na1 = -2.0f * cosw0;
        na2 = 1.0f - alpha;
        break;
    case S31_BQ_HIGHPASS:
        nb0 = (1.0f + cosw0) * 0.5f;
        nb1 = -(1.0f + cosw0);
        nb2 = (1.0f + cosw0) * 0.5f;
        na0 = 1.0f + alpha;
        na1 = -2.0f * cosw0;
        na2 = 1.0f - alpha;
        break;
    case S31_BQ_BANDPASS:
        nb0 = alpha;
        nb1 = 0.0f;
        nb2 = -alpha;
        na0 = 1.0f + alpha;
        na1 = -2.0f * cosw0;
        na2 = 1.0f - alpha;
        break;
    case S31_BQ_NOTCH:
        nb0 = 1.0f;
        nb1 = -2.0f * cosw0;
        nb2 = 1.0f;
        na0 = 1.0f + alpha;
        na1 = -2.0f * cosw0;
        na2 = 1.0f - alpha;
        break;
    case S31_BQ_ALLPASS:
        nb0 = 1.0f - alpha;
        nb1 = -2.0f * cosw0;
        nb2 = 1.0f + alpha;
        na0 = 1.0f + alpha;
        na1 = -2.0f * cosw0;
        na2 = 1.0f - alpha;
        break;
    default:
        break;
    }

    const float inv_a0 = (fabsf(na0) > 1e-9f) ? (1.0f / na0) : 1.0f;
    *b0 = nb0 * inv_a0;
    *b1 = nb1 * inv_a0;
    *b2 = nb2 * inv_a0;
    *a1 = na1 * inv_a0;
    *a2 = na2 * inv_a0;
}

static void init_default_peq_slot(s31_dspv2_slot_t *s, uint8_t uid, const char *label, uint8_t en)
{
    memset(s, 0, sizeof(*s));
    s->type    = S31_MOD_PEQ;
    s->enabled = en;
    s->uid     = uid;
    strncpy(s->label, label, sizeof(s->label) - 1u);
    for (uint8_t i = 0; i < S31_DSPV2_PEQ_BANDS; i++) {
        s->p.peq.bands[i].enabled = 1u;
        s->p.peq.bands[i].type    = (uint8_t)S31_BQ_PEAKING;
        s->p.peq.bands[i].freq_hz = k_iso_freqs[i];
        s->p.peq.bands[i].gain_db = 0.0f;
        s->p.peq.bands[i].q       = 1.41f;
    }
}

void audio_dsp_v2_fill_defaults(s31_dspv2_cfg_t *cfg)
{
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->magic          = S31_DSPV2_MAGIC;
    cfg->version        = S31_DSPV2_VER;
    cfg->master_enable  = 0u; /* Default bit-perfect bypass */
    cfg->slot_count     = 6u;
    cfg->preamp_db      = 0.0f;
    cfg->sample_rate_hz = 48000u;

    /* Slot 0: Parametric EQ #1 */
    init_default_peq_slot(&cfg->slots[0], 1u, "PEQ #1", 1u);

    /* Slot 1: Gain / Balance / M-S Width */
    cfg->slots[1].type           = S31_MOD_GAIN;
    cfg->slots[1].enabled        = 0u;
    cfg->slots[1].uid            = 2u;
    strncpy(cfg->slots[1].label, "Width/Bal", sizeof(cfg->slots[1].label) - 1u);
    cfg->slots[1].p.gain.gain_db = 0.0f;
    cfg->slots[1].p.gain.balance = 0.0f;
    cfg->slots[1].p.gain.width   = 1.0f;

    /* Slot 2: BS2B Headphone Crossfeed */
    cfg->slots[2].type                  = S31_MOD_CROSSFEED;
    cfg->slots[2].enabled               = 0u;
    cfg->slots[2].uid                   = 3u;
    strncpy(cfg->slots[2].label, "Crossfeed", sizeof(cfg->slots[2].label) - 1u);
    cfg->slots[2].p.crossfeed.cutoff_hz = 700.0f;
    cfg->slots[2].p.crossfeed.feed_db   = 4.5f;
    cfg->slots[2].p.crossfeed.preset    = 1u;

    /* Slot 3: MaxxBass Virtual Bass */
    cfg->slots[3].type                 = S31_MOD_VBASS;
    cfg->slots[3].enabled              = 0u;
    cfg->slots[3].uid                  = 4u;
    strncpy(cfg->slots[3].label, "Virt Bass", sizeof(cfg->slots[3].label) - 1u);
    cfg->slots[3].p.vbass.cutoff_hz    = 90.0f;
    cfg->slots[3].p.vbass.drive        = 0.60f;
    cfg->slots[3].p.vbass.mix          = 0.30f;
    cfg->slots[3].p.vbass.subsonic_hz  = 25.0f;

    /* Slot 4: Harmonic Exciter */
    cfg->slots[4].type             = S31_MOD_EXCITER;
    cfg->slots[4].enabled          = 0u;
    cfg->slots[4].uid              = 5u;
    strncpy(cfg->slots[4].label, "Exciter", sizeof(cfg->slots[4].label) - 1u);
    cfg->slots[4].p.exciter.freq_hz = 3200.0f;
    cfg->slots[4].p.exciter.drive   = 0.45f;
    cfg->slots[4].p.exciter.mix     = 0.25f;
    cfg->slots[4].p.exciter.mode    = 0u; /* Tube Even */

    /* Slot 5: 1.5 ms Lookahead Anti-Clip Limiter */
    cfg->slots[5].type                 = S31_MOD_LIMITER;
    cfg->slots[5].enabled              = 1u;
    cfg->slots[5].uid                  = 6u;
    strncpy(cfg->slots[5].label, "Limiter", sizeof(cfg->slots[5].label) - 1u);
    cfg->slots[5].p.limiter.ceil_db    = -0.5f;
    cfg->slots[5].p.limiter.release_ms = 60.0f;
    cfg->slots[5].p.limiter.soft_mode  = 1u;
}

static void sanitize_v2_cfg(s31_dspv2_cfg_t *c)
{
    c->magic = S31_DSPV2_MAGIC;
    c->version = S31_DSPV2_VER;
    c->master_enable = c->master_enable ? 1u : 0u;
    if (c->slot_count > S31_DSPV2_MAX_SLOTS) c->slot_count = S31_DSPV2_MAX_SLOTS;
    c->preamp_db = clampf_v(c->preamp_db, -18.0f, 12.0f);
    if (c->sample_rate_hz < 8000u || c->sample_rate_hz > 192000u) {
        c->sample_rate_hz = 48000u;
    }

    for (uint8_t i = 0; i < c->slot_count; i++) {
        s31_dspv2_slot_t *s = &c->slots[i];
        s->enabled = s->enabled ? 1u : 0u;
        s->label[sizeof(s->label) - 1u] = '\0';
        if (s->uid == 0u) s->uid = (uint8_t)(i + 1u);

        switch (s->type) {
        case S31_MOD_PEQ:
            for (uint8_t b = 0; b < S31_DSPV2_PEQ_BANDS; b++) {
                s31_dspv2_band_t bd;
                memcpy(&bd, &s->p.peq.bands[b], sizeof(bd));
                bd.enabled = bd.enabled ? 1u : 0u;
                if (bd.type > S31_BQ_ALLPASS) bd.type = (uint8_t)S31_BQ_PEAKING;
                bd.freq_hz = clampf_v(bd.freq_hz, 20.0f, 20000.0f);
                bd.gain_db = clampf_v(bd.gain_db, -18.0f, 18.0f);
                bd.q       = clampf_v(bd.q, 0.2f, 16.0f);
                memcpy(&s->p.peq.bands[b], &bd, sizeof(bd));
            }
            break;
        case S31_MOD_GAIN: {
            float g = s->p.gain.gain_db;
            float bal = s->p.gain.balance;
            float w = s->p.gain.width;
            s->p.gain.gain_db   = clampf_v(g, -24.0f, 12.0f);
            s->p.gain.balance   = clampf_v(bal, -1.0f, 1.0f);
            s->p.gain.width     = clampf_v(w, 0.0f, 2.0f);
            s->p.gain.mono_fold = s->p.gain.mono_fold ? 1u : 0u;
            s->p.gain.invert_l  = s->p.gain.invert_l ? 1u : 0u;
            s->p.gain.invert_r  = s->p.gain.invert_r ? 1u : 0u;
            break;
        }
        case S31_MOD_CROSSFEED: {
            float fc = s->p.crossfeed.cutoff_hz;
            float fd = s->p.crossfeed.feed_db;
            s->p.crossfeed.cutoff_hz = clampf_v(fc, 400.0f, 1200.0f);
            s->p.crossfeed.feed_db   = clampf_v(fd, 1.0f, 12.0f);
            break;
        }
        case S31_MOD_VBASS: {
            float fc = s->p.vbass.cutoff_hz;
            float dr = s->p.vbass.drive;
            float mx = s->p.vbass.mix;
            float ss = s->p.vbass.subsonic_hz;
            s->p.vbass.cutoff_hz   = clampf_v(fc, 40.0f, 180.0f);
            s->p.vbass.drive       = clampf_v(dr, 0.0f, 2.0f);
            s->p.vbass.mix         = clampf_v(mx, 0.0f, 1.0f);
            s->p.vbass.subsonic_hz = (ss > 5.0f) ? clampf_v(ss, 15.0f, 60.0f) : 0.0f;
            break;
        }
        case S31_MOD_EXCITER: {
            float fc = s->p.exciter.freq_hz;
            float dr = s->p.exciter.drive;
            float mx = s->p.exciter.mix;
            s->p.exciter.freq_hz = clampf_v(fc, 1500.0f, 12000.0f);
            s->p.exciter.drive   = clampf_v(dr, 0.0f, 2.0f);
            s->p.exciter.mix     = clampf_v(mx, 0.0f, 1.0f);
            if (s->p.exciter.mode > 2u) s->p.exciter.mode = 0u;
            break;
        }
        case S31_MOD_LOUDNESS: {
            float st = s->p.loudness.strength;
            float rf = s->p.loudness.ref_db;
            float bm = s->p.loudness.bass_max_db;
            float tm = s->p.loudness.treb_max_db;
            s->p.loudness.strength    = clampf_v(st, 0.0f, 1.0f);
            s->p.loudness.ref_db      = clampf_v(rf, -40.0f, 0.0f);
            s->p.loudness.bass_max_db = clampf_v(bm, 0.0f, 12.0f);
            s->p.loudness.treb_max_db = clampf_v(tm, 0.0f, 8.0f);
            break;
        }
        case S31_MOD_COMP: {
            float th = s->p.comp.thresh_db;
            float rt = s->p.comp.ratio;
            float at = s->p.comp.attack_ms;
            float rl = s->p.comp.release_ms;
            float mk = s->p.comp.makeup_db;
            float kn = s->p.comp.knee_db;
            s->p.comp.thresh_db  = clampf_v(th, -40.0f, 0.0f);
            s->p.comp.ratio      = clampf_v(rt, 1.0f, 12.0f);
            s->p.comp.attack_ms  = clampf_v(at, 1.0f, 100.0f);
            s->p.comp.release_ms = clampf_v(rl, 20.0f, 500.0f);
            s->p.comp.makeup_db  = clampf_v(mk, 0.0f, 18.0f);
            s->p.comp.knee_db    = clampf_v(kn, 0.0f, 12.0f);
            break;
        }
        case S31_MOD_LIMITER: {
            float cl = s->p.limiter.ceil_db;
            float rl = s->p.limiter.release_ms;
            s->p.limiter.ceil_db    = clampf_v(cl, -6.0f, 0.0f);
            s->p.limiter.release_ms = clampf_v(rl, 10.0f, 300.0f);
            s->p.limiter.soft_mode  = s->p.limiter.soft_mode ? 1u : 0u;
            break;
        }
        case S31_MOD_DRC: {
            if (s->p.drc.mode > 2u) s->p.drc.mode = 0u;
            s->p.drc.xover_order = s->p.drc.xover_order ? 1u : 0u;
            if (s->p.drc.active_band > 2u) s->p.drc.active_band = 0u;
            float f1 = s->p.drc.xover_f1_hz;
            float q1 = s->p.drc.xover_q1;
            float f2 = s->p.drc.xover_f2_hz;
            float q2 = s->p.drc.xover_q2;
            s->p.drc.xover_f1_hz = clampf_v(f1, 60.0f, 2000.0f);
            s->p.drc.xover_q1    = clampf_v(q1, 0.5f, 2.0f);
            s->p.drc.xover_f2_hz = clampf_v(f2, s->p.drc.xover_f1_hz + 150.0f, 12000.0f);
            s->p.drc.xover_q2    = clampf_v(q2, 0.5f, 2.0f);
            for (int b = 0; b < 3; b++) {
                s31_drc_band_t bd;
                memcpy(&bd, &s->p.drc.band[b], sizeof(bd));
                bd.pregain_db = clampf_v(bd.pregain_db, -18.0f, 18.0f);
                bd.thresh_db  = clampf_v(bd.thresh_db, -60.0f, 0.0f);
                bd.ratio      = clampf_v(bd.ratio, 1.0f, 100.0f);
                bd.attack_ms  = clampf_v(bd.attack_ms, 0.5f, 200.0f);
                bd.release_ms = clampf_v(bd.release_ms, 10.0f, 1500.0f);
                bd.knee_db    = clampf_v(bd.knee_db, 0.0f, 12.0f);
                bd.makeup_db  = clampf_v(bd.makeup_db, 0.0f, 18.0f);
                bd.enabled    = bd.enabled ? 1u : 0u;
                memcpy(&s->p.drc.band[b], &bd, sizeof(bd));
            }
            break;
        }
        default:
            s->type = S31_MOD_NONE;
            s->enabled = 0u;
            break;
        }
    }
}

/* Assign or reuse a static lookahead delay buffer keyed by slot UID */
static int8_t acquire_lim_pool(uint8_t uid, uint32_t rate_hz, uint16_t delay_n, bool keep_state)
{
    for (uint8_t k = 0; k < DSP_LIM_MAX_SLOTS; k++) {
        if (s_lim_pool[k].in_use && s_lim_pool[k].uid == uid) {
            if (!keep_state || s_lim_pool[k].rate_hz != rate_hz || s_lim_pool[k].delay_n != delay_n) {
                memset(s_lim_pool[k].dl, 0, sizeof(s_lim_pool[k].dl));
                memset(s_lim_pool[k].dr, 0, sizeof(s_lim_pool[k].dr));
                s_lim_pool[k].wr      = 0u;
                s_lim_pool[k].delay_n = delay_n;
                s_lim_pool[k].rate_hz = rate_hz;
            }
            return (int8_t)k;
        }
    }
    for (uint8_t k = 0; k < DSP_LIM_MAX_SLOTS; k++) {
        if (!s_lim_pool[k].in_use) {
            memset(&s_lim_pool[k], 0, sizeof(s_lim_pool[k]));
            s_lim_pool[k].in_use  = 1u;
            s_lim_pool[k].uid     = uid;
            s_lim_pool[k].delay_n = delay_n;
            s_lim_pool[k].rate_hz = rate_hz;
            return (int8_t)k;
        }
    }
    return -1;
}

static void compile_bank(dsp_rt_bank_t *dst, const dsp_rt_bank_t *prev,
                         const s31_dspv2_cfg_t *cfg, uint32_t rate_hz)
{
    if (rate_hz < 8000u) rate_hz = 48000u;
    const float fs = (float)rate_hz;
    const bool keep_state = (prev != NULL && prev->rate_hz == rate_hz);

    memset(dst, 0, sizeof(*dst));
    dst->master_enable = (cfg->master_enable != 0u);
    dst->preamp_lin    = db_to_lin(cfg->preamp_db);
    dst->rate_hz       = rate_hz;
    dst->slot_count    = cfg->slot_count;

    /* Release limiter pool entries whose UIDs are no longer in cfg */
    for (uint8_t k = 0; k < DSP_LIM_MAX_SLOTS; k++) {
        if (!s_lim_pool[k].in_use) continue;
        bool still_used = false;
        for (uint8_t i = 0; i < cfg->slot_count; i++) {
            if (cfg->slots[i].type == S31_MOD_LIMITER && cfg->slots[i].uid == s_lim_pool[k].uid) {
                still_used = true;
                break;
            }
        }
        if (!still_used) {
            s_lim_pool[k].in_use = 0u;
            s_lim_pool[k].uid    = 0u;
        }
    }

    for (uint8_t i = 0; i < cfg->slot_count; i++) {
        const s31_dspv2_slot_t *sc = &cfg->slots[i];
        dsp_slot_rt_t *rt = &dst->slots[i];
        rt->type    = sc->type;
        rt->enabled = sc->enabled;
        rt->uid     = sc->uid;

        /* Locate previous matching slot by (uid, type) to preserve filter states click-free */
        const dsp_slot_rt_t *old = NULL;
        if (keep_state) {
            for (uint8_t j = 0; j < prev->slot_count; j++) {
                if (prev->slots[j].uid == sc->uid && prev->slots[j].type == sc->type) {
                    old = &prev->slots[j];
                    break;
                }
            }
        }

        switch (sc->type) {
        case S31_MOD_PEQ:
            for (uint8_t b = 0; b < S31_DSPV2_PEQ_BANDS; b++) {
                s31_dspv2_band_t bd;
                memcpy(&bd, &sc->p.peq.bands[b], sizeof(bd));
                dsp_svf_t *svf = &rt->u.peq.svf[b];
                const bool flat_peak = (bd.type == S31_BQ_PEAKING && fabsf(bd.gain_db) < 0.05f);
                if ((bd.enabled != 0u) && !flat_peak) {
                    setup_svf(svf, (s31_bq_type_t)bd.type, fs, bd.freq_hz, bd.gain_db, bd.q);
                    if (old && old->u.peq.svf[b].active) {
                        copy_svf_state(svf, &old->u.peq.svf[b]);
                    }
                } else {
                    svf->active = false;
                }
            }
            break;

        case S31_MOD_GAIN: {
            const float g = db_to_lin(sc->p.gain.gain_db);
            const float bal = sc->p.gain.balance;
            float gl = (bal > 0.0f) ? (g * (1.0f - bal)) : g;
            float gr = (bal < 0.0f) ? (g * (1.0f + bal)) : g;
            if (sc->p.gain.invert_l) gl = -gl;
            if (sc->p.gain.invert_r) gr = -gr;
            rt->u.gain.gain_l    = gl;
            rt->u.gain.gain_r    = gr;
            rt->u.gain.width     = sc->p.gain.width;
            rt->u.gain.mono_fold = sc->p.gain.mono_fold;
            break;
        }

        case S31_MOD_CROSSFEED: {
            const float fc = sc->p.crossfeed.cutoff_hz;
            const float feed_lin = db_to_lin(-sc->p.crossfeed.feed_db);
            const float norm = 1.0f / (1.0f + feed_lin);
            rt->u.crossfeed.alpha    = 1.0f - expf(-2.0f * (float)M_PI * fc / fs);
            rt->u.crossfeed.g_direct = norm;
            rt->u.crossfeed.g_cross  = feed_lin * norm;
            if (old) {
                rt->u.crossfeed.lp_l = old->u.crossfeed.lp_l;
                rt->u.crossfeed.lp_r = old->u.crossfeed.lp_r;
            }
            break;
        }

        case S31_MOD_VBASS: {
            /* Waves MaxxBass-Style Virtual Bass:
             *   1) Pre-HPF 2nd-order TPT-SVF LPF extracts clean sub-bass fundamental (< fc)
             *   2) Optional dry-path 2nd-order TPT-SVF Subsonic HPF protects headphone driver
             *   3) Envelope-normalized NLD synthesizes 2nd/3rd/4th harmonics consistently across volume
             *   4) 2nd-order TPT-SVF Bandpass [1.15*fc .. 3.8*fc] strips DC, f0 & upper-mid fuzz */
            const float fc = sc->p.vbass.cutoff_hz;
            const float bp_lo = clampf_v(fc * 1.15f, 45.0f, fs * 0.35f);
            const float bp_hi = clampf_v(fc * 3.80f, bp_lo + 40.0f, fs * 0.42f);

            setup_svf_mono(&rt->u.vbass.sub_lpf, S31_BQ_LOWPASS,  fs, fc,    0.0f, 0.70710678f);
            setup_svf_mono(&rt->u.vbass.bp_hpf,  S31_BQ_HIGHPASS, fs, bp_lo, 0.0f, 0.70710678f);
            setup_svf_mono(&rt->u.vbass.bp_lpf,  S31_BQ_LOWPASS,  fs, bp_hi, 0.0f, 0.70710678f);

            rt->u.vbass.att_a = expf(-1.0f / (0.004f * fs)); /* 4 ms sub-bass envelope attack */
            rt->u.vbass.rel_a = expf(-1.0f / (0.075f * fs)); /* 75 ms smooth release */
            rt->u.vbass.drive = sc->p.vbass.drive;
            rt->u.vbass.mix   = sc->p.vbass.mix;

            if (sc->p.vbass.subsonic_hz >= 15.0f) {
                setup_svf(&rt->u.vbass.sub_hpf, S31_BQ_HIGHPASS, fs, sc->p.vbass.subsonic_hz, 0.0f, 0.70710678f);
            }
            if (old) {
                rt->u.vbass.env = old->u.vbass.env;
                copy_svf_mono_state(&rt->u.vbass.sub_lpf, &old->u.vbass.sub_lpf);
                copy_svf_mono_state(&rt->u.vbass.bp_hpf,  &old->u.vbass.bp_hpf);
                copy_svf_mono_state(&rt->u.vbass.bp_lpf,  &old->u.vbass.bp_lpf);
                if (old->u.vbass.sub_hpf.active && rt->u.vbass.sub_hpf.active) {
                    copy_svf_state(&rt->u.vbass.sub_hpf, &old->u.vbass.sub_hpf);
                }
            }
            break;
        }

        case S31_MOD_EXCITER: {
            const float fc = sc->p.exciter.freq_hz;
            rt->u.exciter.hpf_a = expf(-2.0f * (float)M_PI * fc / fs);
            rt->u.exciter.drive = sc->p.exciter.drive;
            rt->u.exciter.mix   = sc->p.exciter.mix;
            rt->u.exciter.mode  = sc->p.exciter.mode;
            if (old) {
                rt->u.exciter.hp_in_l  = old->u.exciter.hp_in_l;
                rt->u.exciter.hp_out_l = old->u.exciter.hp_out_l;
                rt->u.exciter.hp_in_r  = old->u.exciter.hp_in_r;
                rt->u.exciter.hp_out_r = old->u.exciter.hp_out_r;
                rt->u.exciter.dc_l     = old->u.exciter.dc_l;
                rt->u.exciter.dc_r     = old->u.exciter.dc_r;
            }
            break;
        }

        case S31_MOD_LOUDNESS: {
            rt->u.loudness.strength      = sc->p.loudness.strength;
            rt->u.loudness.ref_db        = sc->p.loudness.ref_db;
            rt->u.loudness.bass_max_db   = sc->p.loudness.bass_max_db;
            rt->u.loudness.treb_max_db   = sc->p.loudness.treb_max_db;
            rt->u.loudness.fs            = fs;
            const float init_vol         = s_playback_vol_valid ? s_playback_vol_db : 0.0f;
            rt->u.loudness.smooth_vol_db = old ? old->u.loudness.smooth_vol_db : init_vol;
            update_loudness_shelves(rt, rt->u.loudness.smooth_vol_db, s_playback_vol_valid);
            if (old) {
                copy_svf_state(&rt->u.loudness.low_shelf,  &old->u.loudness.low_shelf);
                copy_svf_state(&rt->u.loudness.high_shelf, &old->u.loudness.high_shelf);
            }
            break;
        }

        case S31_MOD_COMP: {
            rt->u.comp.thresh_db  = sc->p.comp.thresh_db;
            rt->u.comp.knee_db    = sc->p.comp.knee_db;
            rt->u.comp.ratio      = sc->p.comp.ratio;
            rt->u.comp.slope      = 1.0f - (1.0f / sc->p.comp.ratio);
            rt->u.comp.att_a      = expf(-1.0f / (sc->p.comp.attack_ms * 0.001f * fs));
            rt->u.comp.rel_a      = expf(-1.0f / (sc->p.comp.release_ms * 0.001f * fs));
            rt->u.comp.makeup_lin = db_to_lin(sc->p.comp.makeup_db);
            rt->u.comp.env_sq     = old ? old->u.comp.env_sq : 0.0f;
            break;
        }

        case S31_MOD_LIMITER: {
            const float cl = db_to_lin(sc->p.limiter.ceil_db);
            uint32_t la = (uint32_t)(fs * 0.0015f + 0.5f); /* 1.5 ms true lookahead */
            if (la < 16u) la = 16u;
            if (la > (DSP_LIM_DELAY_CAP - 8u)) la = (DSP_LIM_DELAY_CAP - 8u);
            rt->u.limiter.ceil_lin  = cl;
            rt->u.limiter.inv_ceil  = (cl > 1e-4f) ? (1.0f / cl) : 1.0f;
            rt->u.limiter.delay_n   = (uint16_t)la;
            rt->u.limiter.att_la    = expf(-4.0f / (float)la); /* 98.2% convergence across 1.5 ms */
            rt->u.limiter.rel_a     = expf(-1.0f / (sc->p.limiter.release_ms * 0.001f * fs));
            rt->u.limiter.soft_mode = sc->p.limiter.soft_mode;
            rt->u.limiter.peak_hold = old ? old->u.limiter.peak_hold : cl;
            rt->u.limiter.gain_env  = old ? old->u.limiter.gain_env  : 1.0f;
            rt->u.limiter.hold_cnt  = old ? old->u.limiter.hold_cnt  : 0u;
            rt->u.limiter.pool_idx  = acquire_lim_pool(sc->uid, rate_hz, (uint16_t)la, keep_state);
            break;
        }

        case S31_MOD_DRC: {
            rt->u.drc.mode        = sc->p.drc.mode;
            rt->u.drc.xover_order = sc->p.drc.xover_order;
            const float f1 = sc->p.drc.xover_f1_hz;
            const float q1 = (sc->p.drc.xover_order == 1u) ? 0.70710678f : sc->p.drc.xover_q1;
            const float f2 = sc->p.drc.xover_f2_hz;
            const float q2 = (sc->p.drc.xover_order == 1u) ? 0.70710678f : sc->p.drc.xover_q2;

            if (rt->u.drc.mode >= 1u) {
                const int stages = (rt->u.drc.xover_order == 1u) ? 2 : 1;
                for (int st = 0; st < stages; st++) {
                    setup_svf(&rt->u.drc.lp1[st], S31_BQ_LOWPASS,  fs, f1, 0.0f, q1);
                    setup_svf(&rt->u.drc.hp1[st], S31_BQ_HIGHPASS, fs, f1, 0.0f, q1);
                    if (old && old->u.drc.mode >= 1u) {
                        copy_svf_state(&rt->u.drc.lp1[st], &old->u.drc.lp1[st]);
                        copy_svf_state(&rt->u.drc.hp1[st], &old->u.drc.hp1[st]);
                    }
                }
            }
            if (rt->u.drc.mode == 2u) {
                const int stages = (rt->u.drc.xover_order == 1u) ? 2 : 1;
                for (int st = 0; st < stages; st++) {
                    setup_svf(&rt->u.drc.lp2[st], S31_BQ_LOWPASS,  fs, f2, 0.0f, q2);
                    setup_svf(&rt->u.drc.hp2[st], S31_BQ_HIGHPASS, fs, f2, 0.0f, q2);
                    if (old && old->u.drc.mode == 2u) {
                        copy_svf_state(&rt->u.drc.lp2[st], &old->u.drc.lp2[st]);
                        copy_svf_state(&rt->u.drc.hp2[st], &old->u.drc.hp2[st]);
                    }
                }
                if (rt->u.drc.xover_order == 1u) {
                    setup_svf(&rt->u.drc.ap2, S31_BQ_ALLPASS, fs, f2, 0.0f, 0.70710678f);
                    if (old && old->u.drc.ap2.active) {
                        copy_svf_state(&rt->u.drc.ap2, &old->u.drc.ap2);
                    }
                }
            }
            for (int b = 0; b < 3; b++) {
                s31_drc_band_t bd;
                memcpy(&bd, &sc->p.drc.band[b], sizeof(bd));
                dsp_drc_band_rt_t *db = &rt->u.drc.band[b];
                db->enabled     = bd.enabled;
                db->pregain_lin = db_to_lin(bd.pregain_db);
                db->thresh_db   = bd.thresh_db;
                db->knee_db     = bd.knee_db;
                db->slope       = 1.0f - (1.0f / bd.ratio);
                db->att_a       = expf(-1.0f / (bd.attack_ms * 0.001f * fs));
                db->rel_a       = expf(-1.0f / (bd.release_ms * 0.001f * fs));
                db->makeup_lin  = db_to_lin(bd.makeup_db);
                db->env         = old ? old->u.drc.band[b].env : 0.0f;
            }
            break;
        }

        default:
            break;
        }
    }
}

static void publish_config_locked(uint32_t rate_hz)
{
    const int cur = s_active_bank;
    const int nxt = cur ^ 1;
    compile_bank(&s_banks[nxt], &s_banks[cur], &s_cfg, rate_hz);
    s_active_bank = nxt;
}

/* ---------------- IRAM Block-Wise FPU Kernels ---------------- */
static void IRAM_ATTR run_svf_block(dsp_svf_t *f, float * __restrict bl, float * __restrict br, uint32_t n)
{
    if (!f->active) return;
    const float a1 = f->a1, a2 = f->a2, a3 = f->a3;
    const float m0 = f->m0, m1 = f->m1, m2 = f->m2;
    float ic1l = f->ic1_l, ic2l = f->ic2_l;
    float ic1r = f->ic1_r, ic2r = f->ic2_r;
    for (uint32_t i = 0; i < n; i++) {
        const float v0l = bl[i];
        const float v3l = v0l - ic2l;
        const float v1l = a1 * ic1l + a2 * v3l;
        const float v2l = ic2l + a2 * ic1l + a3 * v3l;
        ic1l = 2.0f * v1l - ic1l;
        ic2l = 2.0f * v2l - ic2l;
        bl[i] = m0 * v0l + m1 * v1l + m2 * v2l;

        const float v0r = br[i];
        const float v3r = v0r - ic2r;
        const float v1r = a1 * ic1r + a2 * v3r;
        const float v2r = ic2r + a2 * ic1r + a3 * v3r;
        ic1r = 2.0f * v1r - ic1r;
        ic2r = 2.0f * v2r - ic2r;
        br[i] = m0 * v0r + m1 * v1r + m2 * v2r;
    }
    f->ic1_l = ic1l; f->ic2_l = ic2l;
    f->ic1_r = ic1r; f->ic2_r = ic2r;
}

static void IRAM_ATTR run_svf_mono_block(dsp_svf_mono_t *f, float * __restrict buf, uint32_t n)
{
    if (!f->active) return;
    const float a1 = f->a1, a2 = f->a2, a3 = f->a3;
    const float m0 = f->m0, m1 = f->m1, m2 = f->m2;
    float ic1 = f->ic1, ic2 = f->ic2;
    for (uint32_t i = 0; i < n; i++) {
        const float v0 = buf[i];
        const float v3 = v0 - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        buf[i] = m0 * v0 + m1 * v1 + m2 * v2;
    }
    f->ic1 = ic1; f->ic2 = ic2;
}

static void IRAM_ATTR run_drc_band_block(dsp_drc_band_rt_t *bd, float * __restrict bl,
                                         float * __restrict br, uint32_t n, float *comp_min_g)
{
    if (!bd->enabled) return;
    const float pre  = bd->pregain_lin;
    const float th   = bd->thresh_db;
    const float kn   = bd->knee_db;
    const float hkn  = 0.5f * kn;
    const float slp  = bd->slope;
    const float att  = bd->att_a;
    const float rel  = bd->rel_a;
    const float mk   = bd->makeup_lin;
    float env        = bd->env;
    float mg         = *comp_min_g;
    const float inv_2kn = (kn > 0.1f) ? (0.5f / kn) : 0.0f;

    for (uint32_t i = 0; i < n; i++) {
        const float l = bl[i] * pre;
        const float r = br[i] * pre;
        const float al = fabsf(l);
        const float ar = fabsf(r);
        const float pk = (al > ar) ? al : ar;
        const float a  = (pk > env) ? att : rel;
        env = a * env + (1.0f - a) * pk;

        float g = 1.0f;
        if (env > 1e-5f) {
            const float env_db = 6.0205999f * fast_log2f(env);
            const float over = env_db - th;
            float gr_db = 0.0f;
            if (over > hkn) {
                gr_db = -slp * over;
            } else if (kn > 0.1f && over > -hkn) {
                const float d = over + hkn;
                gr_db = -slp * d * d * inv_2kn;
            }
            if (gr_db < -0.02f) {
                g = fast_exp2f(gr_db * 0.16609640f);
                if (g < mg) mg = g;
            }
        }
        const float tg = g * mk;
        bl[i] = l * tg;
        br[i] = r * tg;
    }
    bd->env = env;
    *comp_min_g = mg;
}

static void IRAM_ATTR run_slot_block(dsp_slot_rt_t *rt, float * __restrict bl, float * __restrict br,
                                     uint32_t n, float *comp_min_g, float *lim_min_g)
{
    if (!rt->enabled) return;

    switch (rt->type) {
    case S31_MOD_PEQ:
        for (uint8_t b = 0; b < S31_DSPV2_PEQ_BANDS; b++) {
            if (rt->u.peq.svf[b].active) {
                run_svf_block(&rt->u.peq.svf[b], bl, br, n);
            }
        }
        break;

    case S31_MOD_GAIN: {
        const float gl = rt->u.gain.gain_l;
        const float gr = rt->u.gain.gain_r;
        const float w  = rt->u.gain.mono_fold ? 0.0f : rt->u.gain.width;
        if (fabsf(w - 1.0f) < 0.002f) {
            for (uint32_t i = 0; i < n; i++) {
                bl[i] *= gl;
                br[i] *= gr;
            }
        } else {
            const float hw = 0.5f * w;
            for (uint32_t i = 0; i < n; i++) {
                const float l = bl[i] * gl;
                const float r = br[i] * gr;
                const float mid  = 0.5f * (l + r);
                const float side = hw * (l - r);
                bl[i] = mid + side;
                br[i] = mid - side;
            }
        }
        break;
    }

    case S31_MOD_CROSSFEED: {
        const float a  = rt->u.crossfeed.alpha;
        const float gd = rt->u.crossfeed.g_direct;
        const float gc = rt->u.crossfeed.g_cross;
        float lpl = rt->u.crossfeed.lp_l;
        float lpr = rt->u.crossfeed.lp_r;
        for (uint32_t i = 0; i < n; i++) {
            const float l = bl[i];
            const float r = br[i];
            lpl += a * (l - lpl);
            lpr += a * (r - lpr);
            bl[i] = (l - lpl) + gd * lpl + gc * lpr;
            br[i] = (r - lpr) + gd * lpr + gc * lpl;
        }
        rt->u.crossfeed.lp_l = lpl;
        rt->u.crossfeed.lp_r = lpr;
        break;
    }

    case S31_MOD_VBASS: {
        /* 1. Capture pre-HPF mono sum so MaxxBass synthesizes harmonics from true 20..fc sub-bass
         *    even when dry subsonic_hz is raised to protect small drivers */
        float sub_buf[DSP_BLOCK_MAX];
        for (uint32_t i = 0; i < n; i++) {
            sub_buf[i] = 0.5f * (bl[i] + br[i]);
        }

        /* 2. Apply optional dry-path 2nd-order subsonic protection HPF */
        if (rt->u.vbass.sub_hpf.active) {
            run_svf_block(&rt->u.vbass.sub_hpf, bl, br, n);
        }

        /* 3. Isolate clean sub-bass fundamental (< cutoff_hz) with 2nd-order TPT-SVF LPF */
        run_svf_mono_block(&rt->u.vbass.sub_lpf, sub_buf, n);

        /* 4. Waves MaxxBass Envelope-Normalized Non-Linear Harmonic Generator (2nd + 3rd + 4th) */
        const float att   = rt->u.vbass.att_a;
        const float rel   = rt->u.vbass.rel_a;
        const float dgain = 0.75f + rt->u.vbass.drive * 0.95f;
        const float mixg  = rt->u.vbass.mix * 1.35f;
        float env         = rt->u.vbass.env;

        for (uint32_t i = 0; i < n; i++) {
            const float sub = sub_buf[i];
            const float as  = fabsf(sub);
            const float a   = (as > env) ? att : rel;
            env = a * env + (1.0f - a) * as;

            /* Normalize by sub-bass envelope so harmonic timbre is volume-independent */
            float u = sub / (env + 0.015f);
            if (u > 2.2f) u = 2.2f; else if (u < -2.2f) u = -2.2f;

            const float s  = fast_soft_sat(u * dgain);      /* Fundamental + warm 3rd harmonic */
            const float h2 = s * s;                          /* Strong 2nd harmonic (2*f0) */
            const float h4 = (2.0f * h2 - 1.0f) * h2;        /* Subtle 4th harmonic (4*f0) */
            const float raw_harm = 0.58f * h2 + 0.34f * s + 0.08f * h4;

            /* Re-apply gently leveled sub-bass envelope (tight punch without boominess) */
            const float env_lvl = env / (1.0f + 0.75f * env);
            sub_buf[i] = raw_harm * env_lvl;
        }
        rt->u.vbass.env = env;

        /* 5. 2nd-order Bandpass shaper [1.15*fc .. 3.8*fc]: strips DC, f0 & upper-mid fuzz */
        run_svf_mono_block(&rt->u.vbass.bp_hpf, sub_buf, n);
        run_svf_mono_block(&rt->u.vbass.bp_lpf, sub_buf, n);

        /* 6. Mix synthesized psychoacoustic harmonics cleanly into dry stereo path */
        for (uint32_t i = 0; i < n; i++) {
            const float add = sub_buf[i] * mixg;
            bl[i] += add;
            br[i] += add;
        }
        break;
    }

    case S31_MOD_EXCITER: {
        const float hpf_a = rt->u.exciter.hpf_a;
        const float drv   = 1.0f + rt->u.exciter.drive * 3.5f;
        const float mix   = rt->u.exciter.mix;
        const uint8_t mode = rt->u.exciter.mode;
        float hinl = rt->u.exciter.hp_in_l, houtl = rt->u.exciter.hp_out_l;
        float hinr = rt->u.exciter.hp_in_r, houtr = rt->u.exciter.hp_out_r;
        float dcl  = rt->u.exciter.dc_l,    dcr   = rt->u.exciter.dc_r;
        for (uint32_t i = 0; i < n; i++) {
            const float l = bl[i];
            const float r = br[i];
            houtl = hpf_a * (houtl + l - hinl); hinl = l;
            houtr = hpf_a * (houtr + r - hinr); hinr = r;

            float sl, sr;
            if (mode == 0u) {
                /* Tube Even+Odd warm saturation with gentle DC blocker */
                const float dl = houtl * drv;
                const float dr = houtr * drv;
                sl = fast_soft_sat(dl + 0.25f * dl * dl) - houtl;
                sr = fast_soft_sat(dr + 0.25f * dr * dr) - houtr;
                dcl += 0.005f * (sl - dcl); sl -= dcl;
                dcr += 0.005f * (sr - dcr); sr -= dcr;
            } else if (mode == 1u) {
                /* Tape Symmetric Odd saturation */
                sl = fast_soft_sat(houtl * drv) - houtl;
                sr = fast_soft_sat(houtr * drv) - houtr;
            } else {
                /* High-Freq Air shimmer */
                const float dl = houtl * (drv * 1.25f);
                const float dr = houtr * (drv * 1.25f);
                sl = fast_soft_sat(dl + 0.18f * fabsf(dl) * dl) * 0.7f;
                sr = fast_soft_sat(dr + 0.18f * fabsf(dr) * dr) * 0.7f;
            }
            bl[i] = l + sl * mix;
            br[i] = r + sr * mix;
        }
        rt->u.exciter.hp_in_l  = hinl;  rt->u.exciter.hp_out_l = houtl;
        rt->u.exciter.hp_in_r  = hinr;  rt->u.exciter.hp_out_r = houtr;
        rt->u.exciter.dc_l     = dcl;   rt->u.exciter.dc_r     = dcr;
        break;
    }

    case S31_MOD_LOUDNESS: {
        if (s_playback_vol_valid) {
            const float target = s_playback_vol_db;
            float sm = rt->u.loudness.smooth_vol_db;
            sm += 0.20f * (target - sm);
            rt->u.loudness.smooth_vol_db = sm;
            if (fabsf(sm - rt->u.loudness.last_calc_vol_db) > 0.25f) {
                update_loudness_shelves(rt, sm, true);
            }
        }
        run_svf_block(&rt->u.loudness.low_shelf, bl, br, n);
        run_svf_block(&rt->u.loudness.high_shelf, bl, br, n);
        break;
    }

    case S31_MOD_COMP: {
        /* True-RMS Soft-Knee Compressor: 10*log10(mean_sq) == 3.0103*log2(env_sq), zero sqrtf() */
        const float th   = rt->u.comp.thresh_db;
        const float kn   = rt->u.comp.knee_db;
        const float hkn  = 0.5f * kn;
        const float slp  = rt->u.comp.slope;
        const float att  = rt->u.comp.att_a;
        const float rel  = rt->u.comp.rel_a;
        const float mk   = rt->u.comp.makeup_lin;
        float env_sq     = rt->u.comp.env_sq;
        float mg         = *comp_min_g;
        const float inv_2kn = (kn > 0.1f) ? (0.5f / kn) : 0.0f;

        for (uint32_t i = 0; i < n; i++) {
            const float l  = bl[i];
            const float r  = br[i];
            const float sq = 0.5f * (l * l + r * r);
            const float a  = (sq > env_sq) ? att : rel;
            env_sq = a * env_sq + (1.0f - a) * sq;

            float g = 1.0f;
            if (env_sq > 1e-9f) {
                const float env_db = 3.01029996f * fast_log2f(env_sq);
                const float over = env_db - th;
                float gr_db = 0.0f;
                if (over > hkn) {
                    gr_db = -slp * over;
                } else if (kn > 0.1f && over > -hkn) {
                    const float d = over + hkn;
                    gr_db = -slp * d * d * inv_2kn;
                }
                if (gr_db < -0.02f) {
                    g = fast_exp2f(gr_db * 0.16609640f);
                    if (g < mg) mg = g;
                }
            }
            const float tg = g * mk;
            bl[i] = l * tg;
            br[i] = r * tg;
        }
        rt->u.comp.env_sq = env_sq;
        *comp_min_g = mg;
        break;
    }

    case S31_MOD_LIMITER: {
        const float ceil    = rt->u.limiter.ceil_lin;
        const float ic      = rt->u.limiter.inv_ceil;
        const float att_la  = rt->u.limiter.att_la;
        const float rel     = rt->u.limiter.rel_a;
        const uint8_t sm    = rt->u.limiter.soft_mode;
        const int8_t pidx   = rt->u.limiter.pool_idx;
        float pk_hold       = rt->u.limiter.peak_hold;
        float g_env         = rt->u.limiter.gain_env;
        uint16_t hold_cnt   = rt->u.limiter.hold_cnt;
        float mg            = *lim_min_g;

        if (pidx >= 0 && pidx < (int8_t)DSP_LIM_MAX_SLOTS) {
            /* 1.5 ms True Lookahead Peak Limiter (O(1) per sample, zero overshoot) */
            dsp_lim_delay_t *dp = &s_lim_pool[pidx];
            const uint16_t dlen = dp->delay_n;
            uint16_t wr         = dp->wr;
            float * __restrict dl_buf = dp->dl;
            float * __restrict dr_buf = dp->dr;

            for (uint32_t i = 0; i < n; i++) {
                const float in_l = bl[i];
                const float in_r = br[i];
                const float al   = fabsf(in_l);
                const float ar   = fabsf(in_r);
                const float pk   = (al > ar) ? al : ar;

                /* Read delayed sample & write incoming sample into ring */
                float out_l = dl_buf[wr];
                float out_r = dr_buf[wr];
                dl_buf[wr]  = in_l;
                dr_buf[wr]  = in_r;
                if (++wr >= dlen) wr = 0u;

                /* Peak-hold window of length dlen guarantees transient doesn't decay early */
                if (pk >= pk_hold) {
                    pk_hold  = pk;
                    hold_cnt = dlen;
                } else if (hold_cnt > 0u) {
                    hold_cnt--;
                } else {
                    const float target_pk = (pk > ceil) ? pk : ceil;
                    pk_hold = rel * pk_hold + (1.0f - rel) * target_pk;
                }

                /* Smooth lookahead attack over 1.5 ms + exponential release */
                const float g_req = (pk_hold > ceil) ? (ceil / pk_hold) : 1.0f;
                const float ga    = (g_req < g_env) ? att_la : rel;
                g_env = ga * g_env + (1.0f - ga) * g_req;
                if (g_env < mg) mg = g_env;

                out_l *= g_env;
                out_r *= g_env;

                /* Micro safety clamp for any remaining 1.8% exponential attack tail */
                const float oal = fabsf(out_l);
                const float oar = fabsf(out_r);
                const float opk = (oal > oar) ? oal : oar;
                if (opk > ceil) {
                    const float sg = ceil / opk;
                    out_l *= sg;
                    out_r *= sg;
                    if (g_env * sg < mg) mg = g_env * sg;
                }
                if (sm) {
                    const float nl = out_l * ic;
                    const float nr = out_r * ic;
                    if (fabsf(nl) > 0.985f) out_l = fast_soft_sat(nl) * ceil;
                    if (fabsf(nr) > 0.985f) out_r = fast_soft_sat(nr) * ceil;
                }
                bl[i] = out_l;
                br[i] = out_r;
            }
            dp->wr = wr;
        } else {
            /* Zero-delay fallback when >2 limiter slots are instantiated simultaneously */
            for (uint32_t i = 0; i < n; i++) {
                float l = bl[i];
                float r = br[i];
                const float al = fabsf(l);
                const float ar = fabsf(r);
                const float pk = (al > ar) ? al : ar;
                const float target_pk = (pk > ceil) ? pk : ceil;
                pk_hold = (target_pk > pk_hold) ? target_pk : (rel * pk_hold + (1.0f - rel) * target_pk);
                if (pk_hold > ceil) {
                    const float g = ceil / pk_hold;
                    if (g < mg) mg = g;
                    l *= g;
                    r *= g;
                }
                if (sm) {
                    const float nl = l * ic;
                    const float nr = r * ic;
                    if (fabsf(nl) > 0.98f) l = fast_soft_sat(nl) * ceil;
                    if (fabsf(nr) > 0.98f) r = fast_soft_sat(nr) * ceil;
                }
                bl[i] = l;
                br[i] = r;
            }
        }
        rt->u.limiter.peak_hold = pk_hold;
        rt->u.limiter.gain_env  = g_env;
        rt->u.limiter.hold_cnt  = hold_cnt;
        *lim_min_g = mg;
        break;
    }

    case S31_MOD_DRC: {
        if (rt->u.drc.mode == 0u) {
            /* Full-band DRC */
            run_drc_band_block(&rt->u.drc.band[0], bl, br, n, comp_min_g);
        } else {
            /* 2-Band / 3-Band TPT-SVF Crossover DRC in 64-sample sub-chunks */
            float lo_l[64], lo_r[64];
            float mid_l[64], mid_r[64];
            uint32_t pos = 0u;
            while (pos < n) {
                const uint32_t m = ((n - pos) > 64u) ? 64u : (n - pos);
                float * __restrict xl = bl + pos;
                float * __restrict xr = br + pos;
                memcpy(lo_l, xl, m * sizeof(float));
                memcpy(lo_r, xr, m * sizeof(float));

                if (rt->u.drc.xover_order == 0u) {
                    /* 2nd-order Butterworth LP + complimentary exact-sum residual HP */
                    run_svf_block(&rt->u.drc.lp1[0], lo_l, lo_r, m);
                    for (uint32_t i = 0; i < m; i++) {
                        xl[i] -= lo_l[i];
                        xr[i] -= lo_r[i];
                    }
                } else {
                    /* Linkwitz-Riley 4th-order (24 dB/oct, 0 dB flat in-phase sum) */
                    run_svf_block(&rt->u.drc.lp1[0], lo_l, lo_r, m);
                    run_svf_block(&rt->u.drc.lp1[1], lo_l, lo_r, m);
                    run_svf_block(&rt->u.drc.hp1[0], xl, xr, m);
                    run_svf_block(&rt->u.drc.hp1[1], xl, xr, m);
                }

                if (rt->u.drc.mode == 1u) {
                    /* 2-Band: Low (band[0]) + High (band[1]) */
                    run_drc_band_block(&rt->u.drc.band[0], lo_l, lo_r, m, comp_min_g);
                    run_drc_band_block(&rt->u.drc.band[1], xl, xr, m, comp_min_g);
                    for (uint32_t i = 0; i < m; i++) {
                        xl[i] += lo_l[i];
                        xr[i] += lo_r[i];
                    }
                } else {
                    /* 3-Band: Low (band[0]) + Mid (band[1]) + High (band[2]) */
                    memcpy(mid_l, xl, m * sizeof(float));
                    memcpy(mid_r, xr, m * sizeof(float));
                    if (rt->u.drc.xover_order == 0u) {
                        run_svf_block(&rt->u.drc.lp2[0], mid_l, mid_r, m);
                        for (uint32_t i = 0; i < m; i++) {
                            xl[i] -= mid_l[i];
                            xr[i] -= mid_r[i];
                        }
                    } else {
                        if (rt->u.drc.ap2.active) {
                            run_svf_block(&rt->u.drc.ap2, lo_l, lo_r, m);
                        }
                        run_svf_block(&rt->u.drc.lp2[0], mid_l, mid_r, m);
                        run_svf_block(&rt->u.drc.lp2[1], mid_l, mid_r, m);
                        run_svf_block(&rt->u.drc.hp2[0], xl, xr, m);
                        run_svf_block(&rt->u.drc.hp2[1], xl, xr, m);
                    }
                    run_drc_band_block(&rt->u.drc.band[0], lo_l, lo_r, m, comp_min_g);
                    run_drc_band_block(&rt->u.drc.band[1], mid_l, mid_r, m, comp_min_g);
                    run_drc_band_block(&rt->u.drc.band[2], xl, xr, m, comp_min_g);
                    for (uint32_t i = 0; i < m; i++) {
                        xl[i] += lo_l[i] + mid_l[i];
                        xr[i] += lo_r[i] + mid_r[i];
                    }
                }
                pos += m;
            }
        }
        break;
    }

    default:
        break;
    }
}

void audio_dsp_set_playback_volume_db(float vol_db)
{
    s_playback_vol_db    = clampf_v(vol_db, -60.0f, 0.0f);
    s_playback_vol_valid = true;
}

void IRAM_ATTR audio_dsp_process_s32(int32_t *pcm_lr, uint32_t frames, uint32_t sample_rate_hz)
{
    if (pcm_lr == NULL || frames == 0u || !s_initialized) {
        return;
    }

    dsp_rt_bank_t *bank = &s_banks[s_active_bank];
    const bool muting_active = s_flash_mute_req || (s_flash_mute_gain < 0.999f);
    if (!bank->master_enable) {
        if (!muting_active) {
            return;
        }
        /* Smooth ramp-only path when DSP is bypassed during Flash NVS save */
        const float fs = (sample_rate_hz >= 8000u) ? (float)sample_rate_hz : 48000.0f;
        const float step_down = 1.0f / (fs * 0.008f);
        const float step_up   = 1.0f / (fs * 0.015f);
        float mg = s_flash_mute_gain;
        const bool req = s_flash_mute_req;
        for (uint32_t i = 0; i < frames; i++) {
            if (req) { mg -= step_down; if (mg < 0.0f) mg = 0.0f; }
            else     { mg += step_up;   if (mg > 1.0f) mg = 1.0f; }
            pcm_lr[2u * i]     = (int32_t)((float)pcm_lr[2u * i]     * mg);
            pcm_lr[2u * i + 1] = (int32_t)((float)pcm_lr[2u * i + 1] * mg);
        }
        s_flash_mute_gain = mg;
        return;
    }

    if (sample_rate_hz >= 8000u && bank->rate_hz != sample_rate_hz) {
        portENTER_CRITICAL(&s_dsp_mux);
        s_cfg.sample_rate_hz = sample_rate_hz;
        publish_config_locked(sample_rate_hz);
        portEXIT_CRITICAL(&s_dsp_mux);
        bank = &s_banks[s_active_bank];
    }

    const int64_t t0 = esp_timer_get_time();
    const float pre = bank->preamp_lin;
    const uint8_t scnt = bank->slot_count;

    float pin_l = 0.0f, pin_r = 0.0f;
    float pout_l = 0.0f, pout_r = 0.0f;
    float lim_min_g = 1.0f;
    float comp_min_g = 1.0f;

    float bl[DSP_BLOCK_MAX];
    float br[DSP_BLOCK_MAX];

    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) > DSP_BLOCK_MAX) ? DSP_BLOCK_MAX : (frames - off);
        int32_t * __restrict io = pcm_lr + off * 2u;

        /* 1. Convert S32 -> float + input peak + global preamp */
        for (uint32_t i = 0; i < n; i++) {
            const float l0 = (float)io[2u * i]     * DSP_S32_TO_F;
            const float r0 = (float)io[2u * i + 1] * DSP_S32_TO_F;
            const float al = fabsf(l0);
            const float ar = fabsf(r0);
            if (al > pin_l) pin_l = al;
            if (ar > pin_r) pin_r = ar;
            bl[i] = l0 * pre;
            br[i] = r0 * pre;
        }

        /* 2. Execute enabled modular rack slots in exact user-defined order */
        for (uint8_t s = 0; s < scnt; s++) {
            run_slot_block(&bank->slots[s], bl, br, n, &comp_min_g, &lim_min_g);
        }

        /* 3. Clamp + optional Flash-save soft-mute ramp + output peak + float -> S32 */
        float mg = s_flash_mute_gain;
        const bool req = s_flash_mute_req;
        const bool do_ramp = req || (mg < 0.999f);
        const float fs_r = (bank->rate_hz >= 8000u) ? (float)bank->rate_hz : 48000.0f;
        const float step_down = 1.0f / (fs_r * 0.008f);
        const float step_up   = 1.0f / (fs_r * 0.015f);
        for (uint32_t i = 0; i < n; i++) {
            float l = bl[i];
            float r = br[i];
            if (l > 1.0f) l = 1.0f; else if (l < -1.0f) l = -1.0f;
            if (r > 1.0f) r = 1.0f; else if (r < -1.0f) r = -1.0f;
            if (do_ramp) {
                if (req) { mg -= step_down; if (mg < 0.0f) mg = 0.0f; }
                else     { mg += step_up;   if (mg > 1.0f) mg = 1.0f; }
                l *= mg;
                r *= mg;
            }
            const float al = fabsf(l);
            const float ar = fabsf(r);
            if (al > pout_l) pout_l = al;
            if (ar > pout_r) pout_r = ar;
            io[2u * i]     = (int32_t)(l * DSP_F_TO_S32);
            io[2u * i + 1] = (int32_t)(r * DSP_F_TO_S32);
        }
        if (do_ramp) {
            s_flash_mute_gain = mg;
        }
        off += n;
    }

    const uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
    s_telem_rate_hz = bank->rate_hz;
    s_telem_blocks++;
    const uint32_t prev_avg = s_telem_avg_us;
    s_telem_avg_us = (prev_avg == 0u) ? dt : ((prev_avg * 15u + dt) >> 4);
    if (dt > s_telem_max_us) s_telem_max_us = dt;

    s_peak_in_l     = (pin_l  > s_peak_in_l)  ? pin_l  : (s_peak_in_l  * 0.92f);
    s_peak_in_r     = (pin_r  > s_peak_in_r)  ? pin_r  : (s_peak_in_r  * 0.92f);
    s_peak_out_l    = (pout_l > s_peak_out_l) ? pout_l : (s_peak_out_l * 0.92f);
    s_peak_out_r    = (pout_r > s_peak_out_r) ? pout_r : (s_peak_out_r * 0.92f);
    s_lim_min_gain  = (lim_min_g  < s_lim_min_gain)  ? lim_min_g  : (s_lim_min_gain  * 0.90f + 0.10f);
    s_comp_min_gain = (comp_min_g < s_comp_min_gain) ? comp_min_g : (s_comp_min_gain * 0.90f + 0.10f);
}

/* ---------------- Public V2 Config / NVS API ---------------- */
esp_err_t audio_dsp_init(void)
{
    memset(s_lim_pool, 0, sizeof(s_lim_pool));
    audio_dsp_v2_fill_defaults(&s_cfg);
    (void)audio_dsp_v2_load_nvs();
    portENTER_CRITICAL(&s_dsp_mux);
    compile_bank(&s_banks[0], NULL, &s_cfg, s_cfg.sample_rate_hz);
    s_active_bank = 0;
    s_initialized = true;
    portEXIT_CRITICAL(&s_dsp_mux);
    ESP_LOGI(TAG, "Modular DSP V2.3 ready (TPT-SVF + MaxxBass + 1.5ms Lookahead, master=%u, slots=%u)",
             (unsigned)s_cfg.master_enable, (unsigned)s_cfg.slot_count);
    return ESP_OK;
}

void audio_dsp_v2_get_config(s31_dspv2_cfg_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_dsp_mux);
    memcpy(out, &s_cfg, sizeof(*out));
    out->sample_rate_hz = s_telem_rate_hz;
    portEXIT_CRITICAL(&s_dsp_mux);
}

esp_err_t audio_dsp_v2_set_config(const s31_dspv2_cfg_t *cfg)
{
    if (!cfg || cfg->magic != S31_DSPV2_MAGIC || cfg->version != S31_DSPV2_VER) {
        return ESP_ERR_INVALID_ARG;
    }
    s31_dspv2_cfg_t next;
    memcpy(&next, cfg, sizeof(next));
    sanitize_v2_cfg(&next);

    portENTER_CRITICAL(&s_dsp_mux);
    const uint32_t cur_rate = s_telem_rate_hz ? s_telem_rate_hz : next.sample_rate_hz;
    s_cfg = next;
    publish_config_locked(cur_rate);
    portEXIT_CRITICAL(&s_dsp_mux);
    return ESP_OK;
}

esp_err_t audio_dsp_v2_save_nvs(void)
{
    s31_dspv2_cfg_t snap;
    audio_dsp_v2_get_config(&snap);

    /* Smoothly fade audio to silence BEFORE nvs_commit() disables SPI flash cache,
     * so neither BLE Audio (10 ms ISO) nor Classic A2DP emits a 100 ms crackle/pop. */
    s_flash_mute_req = true;
    audio_backend_a2dp_rx_set_flash_busy(true);
    vTaskDelay(pdMS_TO_TICKS(22));

    nvs_handle_t h;
    esp_err_t err = nvs_open(DSP_NVS_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, DSP_NVS_KEY_V2, &snap, sizeof(snap));
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }

    /* Wait 35 ms while still muted so queued BT L2CAP burst lands in s_ring, then trim excess backlog */
    vTaskDelay(pdMS_TO_TICKS(35));
    audio_backend_a2dp_rx_set_flash_busy(false);
    vTaskDelay(pdMS_TO_TICKS(10));
    s_flash_mute_req = false;
    return err;
}

esp_err_t audio_dsp_v2_load_nvs(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(DSP_NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    s31_dspv2_cfg_t tmp;
    size_t sz = sizeof(tmp);
    err = nvs_get_blob(h, DSP_NVS_KEY_V2, &tmp, &sz);
    nvs_close(h);
    if (err != ESP_OK || sz != sizeof(tmp) || tmp.magic != S31_DSPV2_MAGIC || tmp.version != S31_DSPV2_VER) {
        return ESP_ERR_NOT_FOUND;
    }
    sanitize_v2_cfg(&tmp);
    portENTER_CRITICAL(&s_dsp_mux);
    const uint32_t cur_rate = s_telem_rate_hz ? s_telem_rate_hz : tmp.sample_rate_hz;
    s_cfg = tmp;
    if (s_initialized) {
        publish_config_locked(cur_rate);
    }
    portEXIT_CRITICAL(&s_dsp_mux);
    return ESP_OK;
}

void audio_dsp_v2_reset_defaults(void)
{
    s31_dspv2_cfg_t def;
    audio_dsp_v2_fill_defaults(&def);
    (void)audio_dsp_v2_set_config(&def);
}

/* ---------------- Legacy V1 Compatibility Wrappers ---------------- */
static s31_dspv2_slot_t *find_first_slot(s31_dspv2_cfg_t *c, s31_dspv2_mod_type_t t)
{
    for (uint8_t i = 0; i < c->slot_count; i++) {
        if (c->slots[i].type == (uint8_t)t) return &c->slots[i];
    }
    return NULL;
}

void audio_dsp_fill_defaults(s31_dsp_config_t *cfg)
{
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->magic = S31_DSP_CFG_MAGIC;
    cfg->version = S31_DSP_CFG_VER;
    cfg->order[0] = S31_DSP_MOD_EQ;
    cfg->order[1] = S31_DSP_MOD_VBASS;
    cfg->order[2] = S31_DSP_MOD_EXCITER;
    cfg->order[3] = S31_DSP_MOD_LIMITER;
    cfg->eq_enable = 1u;
    cfg->limiter_enable = 1u;
    cfg->coeff_rate_hz = 48000u;
    cfg->vbass_cutoff_hz = 90.0f;
    cfg->vbass_drive = 0.6f;
    cfg->vbass_mix = 0.3f;
    cfg->exciter_freq_hz = 3200.0f;
    cfg->exciter_drive = 0.45f;
    cfg->exciter_mix = 0.25f;
    cfg->limiter_ceil_db = -0.5f;
    for (uint8_t i = 0; i < S31_DSP_EQ_BANDS; i++) {
        cfg->bands[i].enabled = 1u;
        cfg->bands[i].type = (uint8_t)S31_BQ_PEAKING;
        cfg->bands[i].freq_hz = k_iso_freqs[i];
        cfg->bands[i].q = 1.41f;
        cfg->bands[i].b0 = 1.0f;
    }
}

void audio_dsp_get_config(s31_dsp_config_t *out)
{
    if (!out) return;
    audio_dsp_fill_defaults(out);
    s31_dspv2_cfg_t v2;
    audio_dsp_v2_get_config(&v2);
    out->master_enable = v2.master_enable;
    out->preamp_db     = v2.preamp_db;
    out->coeff_rate_hz = v2.sample_rate_hz;
    s31_dspv2_slot_t *s;
    if ((s = find_first_slot(&v2, S31_MOD_PEQ)) != NULL) {
        out->eq_enable = s->enabled;
        for (uint8_t i = 0; i < S31_DSP_EQ_BANDS; i++) {
            s31_dspv2_band_t bd;
            memcpy(&bd, &s->p.peq.bands[i], sizeof(bd));
            out->bands[i].enabled = bd.enabled;
            out->bands[i].type    = bd.type;
            out->bands[i].freq_hz = bd.freq_hz;
            out->bands[i].gain_db = bd.gain_db;
            out->bands[i].q       = bd.q;
            float b0, b1, b2, a1, a2;
            audio_dsp_calc_rbj((s31_bq_type_t)bd.type, (float)v2.sample_rate_hz,
                               bd.freq_hz, bd.gain_db, bd.q, &b0, &b1, &b2, &a1, &a2);
            out->bands[i].b0 = b0; out->bands[i].b1 = b1; out->bands[i].b2 = b2;
            out->bands[i].a1 = a1; out->bands[i].a2 = a2;
        }
    }
    if ((s = find_first_slot(&v2, S31_MOD_VBASS)) != NULL) {
        out->vbass_enable    = s->enabled;
        out->vbass_cutoff_hz = s->p.vbass.cutoff_hz;
        out->vbass_drive     = s->p.vbass.drive;
        out->vbass_mix       = s->p.vbass.mix;
    }
    if ((s = find_first_slot(&v2, S31_MOD_EXCITER)) != NULL) {
        out->exciter_enable  = s->enabled;
        out->exciter_freq_hz = s->p.exciter.freq_hz;
        out->exciter_drive   = s->p.exciter.drive;
        out->exciter_mix     = s->p.exciter.mix;
    }
    if ((s = find_first_slot(&v2, S31_MOD_LIMITER)) != NULL) {
        out->limiter_enable  = s->enabled;
        out->limiter_ceil_db = s->p.limiter.ceil_db;
    }
}

esp_err_t audio_dsp_set_config(const s31_dsp_config_t *cfg)
{
    if (!cfg || cfg->magic != S31_DSP_CFG_MAGIC || cfg->version != S31_DSP_CFG_VER) {
        return ESP_ERR_INVALID_ARG;
    }
    s31_dspv2_cfg_t v2;
    audio_dsp_v2_get_config(&v2);
    v2.master_enable = cfg->master_enable;
    v2.preamp_db     = cfg->preamp_db;
    s31_dspv2_slot_t *s;
    if ((s = find_first_slot(&v2, S31_MOD_PEQ)) != NULL) {
        s->enabled = cfg->eq_enable;
        for (uint8_t i = 0; i < S31_DSP_EQ_BANDS; i++) {
            s31_dspv2_band_t bd = {
                .enabled = cfg->bands[i].enabled,
                .type    = cfg->bands[i].type,
                .reserved = 0u,
                .freq_hz = cfg->bands[i].freq_hz,
                .gain_db = cfg->bands[i].gain_db,
                .q       = cfg->bands[i].q,
            };
            memcpy(&s->p.peq.bands[i], &bd, sizeof(bd));
        }
    }
    if ((s = find_first_slot(&v2, S31_MOD_VBASS)) != NULL) {
        s->enabled           = cfg->vbass_enable;
        s->p.vbass.cutoff_hz = cfg->vbass_cutoff_hz;
        s->p.vbass.drive     = cfg->vbass_drive;
        s->p.vbass.mix       = cfg->vbass_mix;
    }
    if ((s = find_first_slot(&v2, S31_MOD_EXCITER)) != NULL) {
        s->enabled           = cfg->exciter_enable;
        s->p.exciter.freq_hz = cfg->exciter_freq_hz;
        s->p.exciter.drive   = cfg->exciter_drive;
        s->p.exciter.mix     = cfg->exciter_mix;
    }
    if ((s = find_first_slot(&v2, S31_MOD_LIMITER)) != NULL) {
        s->enabled           = cfg->limiter_enable;
        s->p.limiter.ceil_db = cfg->limiter_ceil_db;
    }
    return audio_dsp_v2_set_config(&v2);
}

esp_err_t audio_dsp_save_nvs(void) { return audio_dsp_v2_save_nvs(); }
esp_err_t audio_dsp_load_nvs(void) { return audio_dsp_v2_load_nvs(); }
void      audio_dsp_reset_defaults(void) { audio_dsp_v2_reset_defaults(); }

void audio_dsp_set_master(bool enable)
{
    s31_dspv2_cfg_t v2;
    audio_dsp_v2_get_config(&v2);
    v2.master_enable = enable ? 1u : 0u;
    (void)audio_dsp_v2_set_config(&v2);
}

bool audio_dsp_is_enabled(void)
{
    return s_banks[s_active_bank].master_enable;
}

esp_err_t audio_dsp_set_band(uint8_t idx, bool en, s31_bq_type_t type,
                             float freq_hz, float gain_db, float q)
{
    if (idx >= S31_DSPV2_PEQ_BANDS) return ESP_ERR_INVALID_ARG;
    s31_dspv2_cfg_t v2;
    audio_dsp_v2_get_config(&v2);
    s31_dspv2_slot_t *s = find_first_slot(&v2, S31_MOD_PEQ);
    if (!s) return ESP_ERR_NOT_FOUND;
    s31_dspv2_band_t bd = {
        .enabled = en ? 1u : 0u,
        .type    = (uint8_t)type,
        .reserved = 0u,
        .freq_hz = freq_hz,
        .gain_db = gain_db,
        .q       = q,
    };
    memcpy(&s->p.peq.bands[idx], &bd, sizeof(bd));
    return audio_dsp_v2_set_config(&v2);
}

esp_err_t audio_dsp_set_order(const uint8_t order[S31_DSP_MOD_COUNT])
{
    (void)order;
    return ESP_OK;
}

void audio_dsp_get_telemetry(audio_dsp_telemetry_t *out)
{
    if (!out) return;
    out->master_enable    = s_banks[s_active_bank].master_enable;
    out->active_rate_hz   = s_telem_rate_hz;
    out->avg_us           = s_telem_avg_us;
    out->max_us           = s_telem_max_us;
    out->blocks_processed = s_telem_blocks;
    out->peak_in_l_x10    = lin_to_db_x10(s_peak_in_l);
    out->peak_in_r_x10    = lin_to_db_x10(s_peak_in_r);
    out->peak_out_l_x10   = lin_to_db_x10(s_peak_out_l);
    out->peak_out_r_x10   = lin_to_db_x10(s_peak_out_r);
    out->limiter_gr_x10   = (s_lim_min_gain  < 0.999f) ? lin_to_db_x10(s_lim_min_gain)  : 0;
    out->comp_gr_x10      = (s_comp_min_gain < 0.999f) ? lin_to_db_x10(s_comp_min_gain) : 0;
}

void audio_dsp_reset_telemetry(void)
{
    s_telem_avg_us = 0u;
    s_telem_max_us = 0u;
    s_telem_blocks = 0u;
    s_peak_in_l = s_peak_in_r = s_peak_out_l = s_peak_out_r = 0.0f;
    s_lim_min_gain = 1.0f;
    s_comp_min_gain = 1.0f;
}
