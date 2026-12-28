/*
 * Bluetooth A2DP Audio Backend Implementation & Dispatcher
 *
 * Bridges UAC2 Play OUT / Cap IN to audio_encoder_pipeline and bt_a2dp_mgr.
 */

#include "audio_backend.h"
#include "audio_encoder_pipeline.h"
#include "bt_a2dp_mgr.h"
#include "bt_le_audio_tx.h"
#include "uac2_config.h"

#include <string.h>
#include "esp_log.h"

static const char *TAG = "audio_bt_be";

static const audio_backend_ops_t *s_ops = NULL;

void audio_backend_register(const audio_backend_ops_t *ops)
{
    s_ops = ops;
}

esp_err_t audio_backend_init(void)
{
    return (s_ops && s_ops->init) ? s_ops->init() : ESP_ERR_INVALID_STATE;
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

/* ---------------- Bluetooth TX Backend Ops ---------------- */

static struct {
    audio_format_t play_fmt;
    audio_format_t cap_fmt;
    bool play_active;
    bool cap_active;
    uint64_t play_frames;
    uint64_t cap_frames;
} s_be;

static esp_err_t bt_be_init(void)
{
    memset(&s_be, 0, sizeof(s_be));
    s_be.play_fmt = (audio_format_t){
        .sample_rate = UAC2_DEFAULT_RATE,
        .bit_depth = UAC2_DEFAULT_BIT_DEPTH,
        .channels = UAC2_AUDIO_CHANNELS,
        .subslot_bytes = UAC2_DEFAULT_BIT_DEPTH / 8u,
    };
    s_be.cap_fmt = s_be.play_fmt;
    ESP_LOGI(TAG, "Bluetooth A2DP TX audio backend initialized");
    return audio_encoder_pipeline_init();
}

static void bt_be_deinit(void)
{
    audio_encoder_pipeline_stop();
}

static esp_err_t bt_be_set_play_format(const audio_format_t *fmt)
{
    if (fmt == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_be.play_fmt = *fmt;
    audio_encoder_pipeline_set_usb_format(fmt);
    if (s_be.play_active) {
        bt_a2dp_mgr_notify_usb_play(true, fmt->sample_rate);
    }
    return ESP_OK;
}

static esp_err_t bt_be_set_cap_format(const audio_format_t *fmt)
{
    if (fmt == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_be.cap_fmt = *fmt;
    return ESP_OK;
}

static void bt_be_set_play_active(bool active)
{
    s_be.play_active = active;
    audio_encoder_pipeline_set_usb_active(active);
    bt_a2dp_mgr_notify_usb_play(active, s_be.play_fmt.sample_rate);
}

static void bt_be_set_cap_active(bool active)
{
    s_be.cap_active = active;
}

static void bt_be_set_play_volume(const audio_volume_state_t *vol)
{
    if (vol == NULL) {
        return;
    }
    if (bt_le_audio_tx_is_vcp_active()) {
        /* BLE Audio peer owns volume via VCP/VCS: keep dongle PCM at 0 dB full-scale */
        const audio_volume_state_t unity = { .mute = false, .volume_q8_8_db = 0 };
        audio_encoder_pipeline_set_usb_volume(&unity);
        const uint8_t v127 = bt_a2dp_q8_to_avrc_vol(vol->volume_q8_8_db, vol->mute);
        const uint8_t v255 = (uint8_t)(((uint32_t)v127 * 255u + 63u) / 127u);
        (void)bt_le_audio_tx_set_volume(v255, vol->mute);
    } else if (bt_a2dp_mgr_is_abs_vol_active()) {
        /* Peer owns volume via AVRCP Absolute Volume: keep dongle PCM path at 0 dB full-scale */
        const audio_volume_state_t unity = { .mute = false, .volume_q8_8_db = 0 };
        audio_encoder_pipeline_set_usb_volume(&unity);
        const uint8_t avrc_vol = bt_a2dp_q8_to_avrc_vol(vol->volume_q8_8_db, vol->mute);
        bt_a2dp_mgr_set_volume(avrc_vol);
    } else {
        /* Fallback to software PCM volume only when peer does not support AVRCP/VCP volume */
        audio_encoder_pipeline_set_usb_volume(vol);
    }
}

static void bt_be_set_cap_volume(const audio_volume_state_t *vol)
{
    (void)vol;
}

static size_t bt_be_play_consume_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt)
{
    if (data == NULL || bytes == 0u || fmt == NULL || fmt->subslot_bytes == 0u || fmt->channels == 0u) {
        return 0u;
    }
    const size_t frame_bytes = (size_t)fmt->channels * (size_t)fmt->subslot_bytes;
    const size_t aligned = (bytes / frame_bytes) * frame_bytes;
    if (aligned == 0u) {
        return 0u;
    }
    s_be.play_frames += (uint64_t)(aligned / frame_bytes);
    return audio_encoder_pipeline_push_usb_pcm(data, aligned, fmt);
}

static size_t bt_be_cap_produce_pcm(uint8_t *dst, size_t max_bytes, const audio_format_t *fmt)
{
    if (dst == NULL || max_bytes == 0u || fmt == NULL || fmt->subslot_bytes == 0u || fmt->channels == 0u) {
        return 0u;
    }
    const size_t frame_bytes = (size_t)fmt->channels * (size_t)fmt->subslot_bytes;
    const size_t aligned = (max_bytes / frame_bytes) * frame_bytes;
    memset(dst, 0, aligned);
    s_be.cap_frames += (uint64_t)(aligned / frame_bytes);
    return aligned;
}

static void bt_be_get_stats(audio_backend_stats_t *out_stats)
{
    audio_pipe_stats_t ps;
    audio_encoder_pipeline_get_stats(&ps);
    memset(out_stats, 0, sizeof(*out_stats));
    out_stats->play_frames = s_be.play_frames;
    out_stats->cap_frames = s_be.cap_frames;
    out_stats->play_overruns = ps.ring_overruns;
    out_stats->cap_underruns = ps.ring_underruns;
    out_stats->loopback_ring_used = ps.ring_used_bytes;
}

static const audio_backend_ops_t s_bt_be_ops = {
    .init             = bt_be_init,
    .deinit           = bt_be_deinit,
    .set_play_format  = bt_be_set_play_format,
    .set_cap_format   = bt_be_set_cap_format,
    .set_play_active  = bt_be_set_play_active,
    .set_cap_active   = bt_be_set_cap_active,
    .set_play_volume  = bt_be_set_play_volume,
    .set_cap_volume   = bt_be_set_cap_volume,
    .play_consume_pcm = bt_be_play_consume_pcm,
    .cap_produce_pcm  = bt_be_cap_produce_pcm,
    .get_stats        = bt_be_get_stats,
};

const audio_backend_ops_t *audio_backend_stub_get_ops(void)
{
    return &s_bt_be_ops;
}
