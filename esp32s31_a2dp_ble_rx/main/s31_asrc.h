/*
 * s31_asrc.h — Reusable High-Fidelity Adaptive Two-Stage Hybrid ASRC (C11)
 *
 * Designed for ESP32-S31 / RISC-V (RV32IMAFC, single-precision FPU) and portable
 * to desktop x86/ARM simulators with zero OS or SDK dependencies:
 *
 *   Stage 1 (Automatic when src_rate >= 1.5 * dst_rate, e.g. 96k->48k / 96k->44.1k):
 *     - 71-tap Half-Band Kaiser FIR (beta=9.5, 18 symmetric FMAs/ch)
 *     - 0..20 kHz passband ripple +/-0.0011 dB; stopband <= -96.6 dB
 *
 *   Stage 2 (Sample-Rate-Adaptive Kaiser Windowed-Sinc Polyphase FIR + Q28 Phase):
 *     - dst_rate <= 50 kHz (44.1 / 48 kHz): 64-phase x 32-tap (fc=0.472, beta=8.4)
 *         18 kHz = -0.0002 dB, 20 kHz = -0.19 dB, 28 kHz image = -93.9 dB
 *     - dst_rate >  50 kHz (88.2 / 96 kHz): 64-phase x 12-tap (fc=0.420, beta=8.5)
 *         20 kHz = -0.0041 dB, 24 kHz = -0.077 dB, 76 kHz image = -108.7 dB
 *     - Zero soft-float `double` in sample loop (pure 32-bit Q28 integer phase + ramp)
 *     - 4x unrolled dual-accumulator FMA kernels to hide RISC-V FPU pipeline latency
 *
 *   Built-in DPLL:
 *     - Critically damped (zeta ~ 1.02) EMA-filtered (tau=1.5 s) anti-windup PI servo
 *     - Tracks up to +/-2000 ppm smoothly with Flash-write freeze & settle holdoff
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S31_ASRC_HB_OVERLAP     70u
#define S31_ASRC_POLY_PHASES    64u
#define S31_ASRC_TAPS_STD       32u     /* <= 50 kHz output (44.1 / 48 kHz) */
#define S31_ASRC_TAPS_HR        12u     /* >  50 kHz output (88.2 / 96 kHz) */
#define S31_ASRC_S2_CAP         320u    /* Max Stage-2 float staging frames per channel */

typedef struct {
    /* Active configuration */
    uint32_t src_rate_hz;
    uint32_t dst_rate_hz;
    bool     use_hb;
    uint8_t  taps;          /* 12 or 32 */
    double   nom_ratio;     /* eff_src_rate / dst_rate */

    /* Stage 1 (71-tap Half-Band 2x decimator) overlap state */
    bool     hb_primed;
    float    hb_l[S31_ASRC_HB_OVERLAP];
    float    hb_r[S31_ASRC_HB_OVERLAP];

    /* Stage 2 (Polyphase Sinc) contiguous float32 staging buffer */
    float    s2_l[S31_ASRC_S2_CAP];
    float    s2_r[S31_ASRC_S2_CAP];
    uint32_t s2_cnt;

    /* Pure 32-bit Q28 fractional phase accumulator (0 .. 2^28 - 1) */
    uint32_t ph_q28;
    uint32_t prev_step_q28;
    bool     step_primed;

    /* Critically-damped EMA Anti-Windup DPLL */
    double   dpll_err_lp_ms;
    double   dpll_int_ppm;
    double   dpll_trim_ppm;
    double   dpll_max_ppm;
} s31_asrc_t;

/**
 * @brief Precompute static 64x32 and 64x12 Kaiser-Sinc polyphase tables (11.4 KB total).
 *        Safe to call multiple times; executes once.
 */
void s31_asrc_init_tables(void);

/**
 * @brief Configure or reset an ASRC instance for a given src -> dst sample rate pair.
 *        Automatically enables Stage-1 2x Half-Band decimation when src >= 1.5 * dst,
 *        and selects 32-tap (dst <= 50 kHz) vs 12-tap (dst > 50 kHz).
 */
void s31_asrc_reset(s31_asrc_t *a, uint32_t src_rate_hz, uint32_t dst_rate_hz);

/**
 * @brief Reset only DPLL transient watermark error (preserves locked integral trim_ppm).
 */
static inline void s31_asrc_dpll_clear_transient(s31_asrc_t *a)
{
    if (a) a->dpll_err_lp_ms = 0.0;
}

/**
 * @brief Advance critically-damped EMA anti-windup DPLL for one output block.
 * @param err_ms  Instantaneous input buffer watermark error (used - target) in milliseconds.
 * @param freeze  When true, returns previous trim_ppm without updating filter/integrator.
 * @return Smoothly slewed trim offset in ppm (clamped to +/- dpll_max_ppm).
 */
double s31_asrc_dpll_update(s31_asrc_t *a, uint32_t out_frames, double err_ms, bool freeze);

/**
 * @brief Compute how many Stage-2 samples must be present in `a->s2_l/r` to synthesize `out_frames`.
 */
uint32_t s31_asrc_stage2_needed(const s31_asrc_t *a, uint32_t out_frames, double trim_ppm);

/**
 * @brief Compute how many raw input frames are needed to fill Stage-2 up to `need_s2` samples.
 */
uint32_t s31_asrc_raw_needed_for_stage2(const s31_asrc_t *a, uint32_t need_s2);

/**
 * @brief Feed interleaved stereo int32 frames (24-bit left-aligned or full 32-bit) into ASRC.
 *        Automatically applies Stage-1 71-tap Half-Band 2x decimation when `a->use_hb` is true.
 * @return Number of raw frames actually consumed (even multiple of 2 when `use_hb` is true).
 */
uint32_t s31_asrc_feed_s32_interleaved(s31_asrc_t *a, const int32_t *lr, uint32_t raw_frames);

/**
 * @brief Feed planar float32 stereo frames (arbitrary scale, e.g. [-1, +1] for SigmaDSP) into ASRC.
 * @return Number of raw frames actually consumed.
 */
uint32_t s31_asrc_feed_f32_planar(s31_asrc_t *a, const float *in_l, const float *in_r, uint32_t raw_frames);

/**
 * @brief Synthesize `out_frames` of planar float32 stereo output at `nom_ratio * (1 + trim_ppm*1e-6)`.
 *        Requires `a->s2_cnt >= s31_asrc_stage2_needed(a, out_frames, trim_ppm)`.
 * @return true if synthesized, false if Stage-2 did not have enough samples.
 */
bool s31_asrc_process_f32_planar(s31_asrc_t *a, float *out_l, float *out_r,
                                 uint32_t out_frames, double trim_ppm);

/**
 * @brief Synthesize `out_frames` directly into clamped stereo int32 interleaved output.
 */
bool s31_asrc_process_s32_interleaved(s31_asrc_t *a, int32_t *out_lr,
                                      uint32_t out_frames, double trim_ppm);

#ifdef __cplusplus
}
#endif
