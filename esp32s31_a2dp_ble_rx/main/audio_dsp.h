/*
 * ESP32-S31 Modular Slot-Based Floating-Point Audio DSP V2 Engine
 *
 * Shared identically by TX (Core 0 USB ingress) and RX (BT decoder ingress).
 * Supports up to 8 freely reorderable & duplicatable effect slots:
 *   - S31_MOD_PEQ       : 10-band Cytomic TPT-SVF Parametric EQ (8 filter types; multi-instance!)
 *   - S31_MOD_GAIN      : Preamp, L/R Balance, M/S Stereo Width, Mono Fold, Polarity
 *   - S31_MOD_CROSSFEED : Bauer / BS2B Headphone Natural Crossfeed
 *   - S31_MOD_VBASS     : Waves MaxxBass-Style Envelope-Normalized Virtual Bass + Subsonic HPF
 *   - S31_MOD_EXCITER   : Harmonic Exciter (Tube Even / Tape Odd / High-Freq Air)
 *   - S31_MOD_LOUDNESS  : Volume-Linked ISO-226 Dynamic Auto-Loudness Contour (TPT-SVF)
 *   - S31_MOD_COMP      : True-RMS Soft-Knee Compressor / Night Mode
 *   - S31_MOD_LIMITER   : 1.5 ms True Lookahead Anti-Clip Peak Limiter
 *   - S31_MOD_DRC       : Full / 2-Band / 3-Band TPT-SVF Crossover DRC
 *
 * Master Bypass = 0 guarantees zero-touch bit-perfect passthrough (<10 ns overhead).
 * Also maintains full backward compatibility with legacy V1 CLI/WinUSB helpers.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "s31_ctrl_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     master_enable;
    uint32_t active_rate_hz;
    uint32_t avg_us;
    uint32_t max_us;
    uint64_t blocks_processed;
    int16_t  peak_in_l_x10;   /* 0.1 dBFS (-960..0) */
    int16_t  peak_in_r_x10;
    int16_t  peak_out_l_x10;
    int16_t  peak_out_r_x10;
    int16_t  limiter_gr_x10;  /* 0.1 dB limiter gain reduction (<= 0) */
    int16_t  comp_gr_x10;     /* 0.1 dB compressor gain reduction (<= 0) */
} audio_dsp_telemetry_t;

esp_err_t audio_dsp_init(void);

/* ---- Modular Slot-Based DSP V2 API ---- */
void      audio_dsp_v2_fill_defaults(s31_dspv2_cfg_t *cfg);
void      audio_dsp_v2_get_config(s31_dspv2_cfg_t *out);
esp_err_t audio_dsp_v2_set_config(const s31_dspv2_cfg_t *cfg);
esp_err_t audio_dsp_v2_save_nvs(void);
esp_err_t audio_dsp_v2_load_nvs(void);
void      audio_dsp_v2_reset_defaults(void);
const char *audio_dsp_v2_mod_str(uint8_t mod_type);

/* ---- Legacy V1 Compatibility Wrappers (for CLI & existing WinUSB 0x40..0x42) ---- */
void      audio_dsp_fill_defaults(s31_dsp_config_t *cfg);
void      audio_dsp_get_config(s31_dsp_config_t *out);
esp_err_t audio_dsp_set_config(const s31_dsp_config_t *cfg);
esp_err_t audio_dsp_save_nvs(void);
esp_err_t audio_dsp_load_nvs(void);
void      audio_dsp_reset_defaults(void);

void      audio_dsp_set_master(bool enable);
bool      audio_dsp_is_enabled(void);
esp_err_t audio_dsp_set_band(uint8_t idx, bool en, s31_bq_type_t type,
                             float freq_hz, float gain_db, float q);
esp_err_t audio_dsp_set_order(const uint8_t order[S31_DSP_MOD_COUNT]);

void      audio_dsp_calc_rbj(s31_bq_type_t type, float fs, float freq_hz, float gain_db, float q,
                             float *b0, float *b1, float *b2, float *a1, float *a2);

/**
 * @brief Report real-time playback volume attenuation in dB (0.0 dB = full scale, -60.0 dB = quiet)
 *        for ISO-226 Volume-Linked Dynamic Loudness (S31_MOD_LOUDNESS).
 *        Lock-free & ISR/task-safe.
 */
void      audio_dsp_set_playback_volume_db(float vol_db);

/**
 * @brief Process interleaved 32-bit stereo PCM (24-bit left-aligned) in-place.
 *        When master_enable == 0, returns immediately with zero PCM modification.
 */
void      audio_dsp_process_s32(int32_t *pcm_lr, uint32_t frames, uint32_t sample_rate_hz);

void      audio_dsp_get_telemetry(audio_dsp_telemetry_t *out);
void      audio_dsp_reset_telemetry(void);

const char *audio_dsp_bq_type_str(s31_bq_type_t t);
const char *audio_dsp_mod_str(uint8_t mod_id);

#ifdef __cplusplus
}
#endif
