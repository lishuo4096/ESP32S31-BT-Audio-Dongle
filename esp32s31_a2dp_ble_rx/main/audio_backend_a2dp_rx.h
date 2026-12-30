/*
 * A2DP Sink Decoded PCM -> UAC2 USB Capture Audio Backend
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "audio_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t rx_frames;
    uint64_t cap_frames;
    uint32_t rx_overruns;
    uint32_t cap_underruns;
    uint32_t ring_used_bytes;
    uint32_t a2dp_rate_hz;
    uint32_t cap_rate_hz;
    uint8_t  cap_bits;
    int32_t  asrc_trim_ppm;
    uint32_t asrc_avg_us;
    uint32_t asrc_max_us;
    uint8_t  asrc_taps;
    bool     asrc_hb_active;
    bool     a2dp_streaming;
    bool     cap_active;
} a2dp_rx_backend_info_t;

void audio_backend_a2dp_rx_set_rate(uint32_t sample_rate_hz);
void audio_backend_a2dp_rx_set_streaming(bool streaming);
void audio_backend_a2dp_rx_push_pcm(const uint8_t *data, size_t bytes);
int32_t audio_backend_a2dp_rx_get_async_trim_ppm(uint32_t cap_rate_hz);
void audio_backend_a2dp_rx_get_info(a2dp_rx_backend_info_t *out);
void audio_backend_a2dp_rx_set_vol_dsp_mode(bool enable_dsp);
bool audio_backend_a2dp_rx_get_vol_dsp_mode(void);
void audio_backend_a2dp_rx_set_bt_volume(uint8_t vol_0_255, bool mute);
void audio_backend_a2dp_rx_set_flash_busy(bool busy);
void audio_backend_a2dp_rx_set_asrc_enable(bool enable);
bool audio_backend_a2dp_rx_get_asrc_enable(void);

#ifdef __cplusplus
}
#endif
