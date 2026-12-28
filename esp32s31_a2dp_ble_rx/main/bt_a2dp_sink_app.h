/*
 * Stock ESP-IDF Classic BT A2DP Sink (Built-in SBC Decoder) for ESP32-S31 Hardware Test
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "audio_decoder_pipeline.h"
#include "esp_bt_defs.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool            initialized;
    bool            discoverable;
    bool            connected;
    bool            streaming;
    bool            auto_reconnect;
    bool            has_last_peer;
    rx_codec_kind_t active_codec;
    esp_bd_addr_t   peer_bda;
    esp_bd_addr_t   last_peer_bda;
    char            peer_name[64];
    uint32_t        sample_rate_hz;
    uint32_t        rx_packets;
    uint64_t        rx_bytes;
    bool            avrc_tg_connected;
    bool            avrc_ct_connected;
    bool            avrc_vol_ntf_registered;
    uint8_t         avrc_vol; /* 0..127 */
    uint32_t        avrc_vol_rx_count;
} bt_a2dp_sink_status_t;

esp_err_t bt_a2dp_sink_app_init(void);
esp_err_t bt_a2dp_sink_app_set_discoverable(bool enable);
esp_err_t bt_a2dp_sink_app_set_auto_reconnect(bool enable);
esp_err_t bt_a2dp_sink_app_reconnect_last(void);
esp_err_t bt_a2dp_sink_app_disconnect(void);
esp_err_t bt_a2dp_sink_app_set_volume(uint8_t vol_0_127);
esp_err_t bt_a2dp_sink_app_send_key(uint8_t pt_cmd);
void      bt_a2dp_sink_app_get_status(bt_a2dp_sink_status_t *out);

#ifdef __cplusplus
}
#endif
