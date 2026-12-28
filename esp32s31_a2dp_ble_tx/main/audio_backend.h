/*
 * Hardware-Agnostic Audio Backend Interface
 *
 * Keeps UAC2 USB protocol/clock/stream handling completely decoupled from I2S,
 * APLL, DAC/ADC I2C codecs, and DSP. Future hardware drivers only need to
 * implement audio_backend_ops_t and register via audio_backend_register().
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t sample_rate;
    uint8_t  bit_depth;     /* 16, 24, or 32 */
    uint8_t  channels;      /* 2 */
    uint8_t  subslot_bytes; /* 2, 3, or 4 */
} audio_format_t;

typedef struct {
    bool    mute;
    int16_t volume_q8_8_db; /* Signed 1/256 dB, matching UAC2 Feature Unit */
} audio_volume_state_t;

typedef struct {
    uint64_t play_frames;
    uint64_t cap_frames;
    uint32_t play_overruns;
    uint32_t cap_underruns;
    uint32_t loopback_ring_used;
    uint32_t play_peak_abs;
    uint32_t cap_peak_abs;
} audio_backend_stats_t;

typedef struct {
    esp_err_t (*init)(void);
    void      (*deinit)(void);

    esp_err_t (*set_play_format)(const audio_format_t *fmt);
    esp_err_t (*set_cap_format)(const audio_format_t *fmt);

    void (*set_play_active)(bool active);
    void (*set_cap_active)(bool active);

    void (*set_play_volume)(const audio_volume_state_t *vol);
    void (*set_cap_volume)(const audio_volume_state_t *vol);

    /**
     * @brief Consume PCM bytes drained from USB Playback OUT FIFO.
     */
    size_t (*play_consume_pcm)(const uint8_t *data, size_t bytes, const audio_format_t *fmt);

    /**
     * @brief Produce PCM bytes to push into USB Capture IN FIFO.
     * @return Actual bytes written to dst (frame-aligned).
     */
    size_t (*cap_produce_pcm)(uint8_t *dst, size_t max_bytes, const audio_format_t *fmt);

    void (*get_stats)(audio_backend_stats_t *out_stats);
} audio_backend_ops_t;

/**
 * @brief Register active audio backend implementation (must be called before init).
 */
void audio_backend_register(const audio_backend_ops_t *ops);

esp_err_t audio_backend_init(void);
void      audio_backend_deinit(void);
esp_err_t audio_backend_set_play_format(const audio_format_t *fmt);
esp_err_t audio_backend_set_cap_format(const audio_format_t *fmt);
void      audio_backend_set_play_active(bool active);
void      audio_backend_set_cap_active(bool active);
void      audio_backend_set_play_volume(const audio_volume_state_t *vol);
void      audio_backend_set_cap_volume(const audio_volume_state_t *vol);
size_t    audio_backend_play_consume_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt);
size_t    audio_backend_cap_produce_pcm(uint8_t *dst, size_t max_bytes, const audio_format_t *fmt);
void      audio_backend_get_stats(audio_backend_stats_t *out_stats);

/**
 * @brief Built-in zero-pin virtual audio backend (Loopback / Silence / Test Tone).
 */
const audio_backend_ops_t *audio_backend_stub_get_ops(void);

/**
 * @brief Runtime control helpers for SD + PSRAM test harness backend.
 */
void        audio_backend_sd_set_cap_mode(const char *mode_name);
const char *audio_backend_sd_get_cap_mode(void);
void        audio_backend_sd_get_formats(audio_format_t *out_play, audio_format_t *out_cap);

#ifdef __cplusplus
}
#endif
