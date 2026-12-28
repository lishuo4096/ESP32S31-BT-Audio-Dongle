/*
 * Real-Time Audio Encoder Pipeline (USB PCM Ring / Tone -> LDAC / AAC / SBC -> A2DP TX)
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "audio_backend.h"
#include "bt_a2dp_mgr.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AUDIO_PIPE_SRC_USB = 0,
    AUDIO_PIPE_SRC_TONE,
} audio_pipe_source_t;

typedef struct {
    audio_pipe_source_t source;
    uint32_t usb_rate_hz;
    uint8_t  usb_bits;
    bool     usb_active;

    bt_codec_kind_t bt_codec;
    uint32_t bt_rate_hz;
    uint16_t bt_mtu;
    uint32_t ldac_actual_bitrate;

    uint32_t ring_used_bytes;
    uint32_t ring_capacity_bytes;
    uint32_t ring_overruns;
    uint32_t ring_underruns;

    uint64_t encoded_frames;
    uint64_t tx_packets_ok;
    uint32_t tx_retries;
    uint32_t tx_drops;
    uint32_t enc_avg_us;
    uint32_t enc_max_us;
    uint32_t frame_budget_us;
} audio_pipe_stats_t;

esp_err_t audio_encoder_pipeline_init(void);

void audio_encoder_pipeline_set_source(audio_pipe_source_t src);
audio_pipe_source_t audio_encoder_pipeline_get_source(void);

void audio_encoder_pipeline_set_usb_format(const audio_format_t *fmt);
void audio_encoder_pipeline_set_usb_active(bool active);
void audio_encoder_pipeline_set_usb_volume(const audio_volume_state_t *vol);
size_t audio_encoder_pipeline_push_usb_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt);

esp_err_t audio_encoder_pipeline_start(const bt_a2dp_status_t *cfg);
void audio_encoder_pipeline_stop(void);
void audio_encoder_pipeline_set_ldac_eqmid(bt_ldac_eqmid_t eqmid);
void audio_encoder_pipeline_set_lhdc_quality(uint8_t quality_idx);
void audio_encoder_pipeline_set_aac_params(uint32_t bitrate_bps, bool vbr, bool force);

void audio_encoder_pipeline_get_stats(audio_pipe_stats_t *out_stats);
void audio_encoder_pipeline_reset_stats(void);

/* Shared PCM pull helpers for BLE Audio (LC3 / LC3plus) encoder task */
bool audio_encoder_pipeline_is_running(void);
void audio_encoder_pipeline_external_pull_reset(uint32_t target_rate_hz);
bool audio_encoder_pipeline_external_pull_s32(int32_t *dst_lr, uint32_t frames,
                                              uint32_t target_rate_hz, bool *out_active);

#ifdef __cplusplus
}
#endif
