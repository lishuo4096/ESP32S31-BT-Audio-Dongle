/*
 * BLE Audio (BAP Unicast Client) TX Manager — Standard LC3 & LC3plus High-Resolution
 *
 * Dual-mode compatible with Classic BT A2DP (ESP_BT_MODE_BTDM):
 *   - Passive extended scan for ASCS (0x184E) unicast servers
 *   - Connects via Bluedroid GATTC aux_open + LE Secure Connections Just-Works
 *   - Discovers remote Sink PACS & ASEs (supports both 2 mono CISes FL/FR and 1 stereo CIS FL|FR)
 *   - Supports:
 *       * Standard LC3 (0x06): 48 kHz @ 10 ms / 7.5 ms (160/192/248/250 kbps stereo)
 *       * LC3plus HR (0xFF, CID=0x08A9 Fraunhofer IIS, VID=0x0001):
 *         48 kHz & 96 kHz 24-bit @ 10 ms (400 kbps) / 5 ms (480-600 kbps)
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_AUDIO_MAX_SCAN_DEVS         12u
#define BLE_AUDIO_LC3PLUS_CID           0x08A9u /* Fraunhofer IIS */
#define BLE_AUDIO_LC3PLUS_VID           0x0001u /* LC3plus High-Resolution */
#define BLE_AUDIO_LC3PLUS_LTV_HR        0xF0u   /* Vendor HR tag: [hrmode, bit_depth] */
#define BLE_AUDIO_DUR_CODE_5MS          0x02u   /* Custom 5 ms frame duration code for LC3plus */

typedef enum {
    BLE_AUDIO_CODEC_LC3 = 0,
    BLE_AUDIO_CODEC_LC3PLUS,
} ble_audio_codec_mode_t;

typedef enum {
    BLE_AUDIO_STATE_IDLE = 0,
    BLE_AUDIO_STATE_SCANNING,
    BLE_AUDIO_STATE_CONNECTING,
    BLE_AUDIO_STATE_DISCOVERING,
    BLE_AUDIO_STATE_CONFIGURING,
    BLE_AUDIO_STATE_READY,
    BLE_AUDIO_STATE_STREAMING,
} ble_audio_state_t;

#define BLE_LEA_FLAG_ASCS               (1u << 0)
#define BLE_LEA_FLAG_CAS                (1u << 1)
#define BLE_LEA_FLAG_TMAS               (1u << 2)
#define BLE_LEA_FLAG_PACS               (1u << 3)
#define BLE_LEA_FLAG_CSIS               (1u << 4)
#define BLE_LEA_FLAG_BASS               (1u << 5)
#define BLE_LEA_FLAG_RSI                (1u << 6)

typedef struct {
    uint8_t  addr_msb[6];       /* Human/Bluedroid MSB-first MAC */
    uint8_t  addr_lsb[6];       /* On-air / esp_ble_audio LSB-first MAC */
    uint8_t  addr_type;         /* esp_ble_addr_type_t */
    int8_t   rssi;
    bool     has_ascs;
    bool     has_rsi;
    uint8_t  rsi[6];            /* AD Type 0x2E CSIS Resolvable Set Identifier */
    uint8_t  lea_flags;         /* BLE_LEA_FLAG_* bitmask */
    uint32_t audio_contexts;
    char     name[40];
} ble_audio_scan_dev_t;

typedef struct {
    bool                   initialized;
    ble_audio_state_t      state;
    bool                   scanning;
    bool                   connected;
    uint16_t               conn_handle;
    uint8_t                peer_addr_msb[6];
    uint8_t                peer_addr_type;
    char                   peer_name[40];

    bool                   tws_stereo;          /* 2-ACL TWS stereo (L+R buds in one 2-CIS CIG) */
    bool                   peer2_connected;
    uint16_t               peer2_conn_handle;
    uint8_t                peer2_addr_msb[6];
    char                   peer2_name[40];

    bool                   peer_has_lc3;
    bool                   peer_has_lc3plus;
    uint8_t                sink_ep_count;
    uint8_t                active_cis_count;

    ble_audio_codec_mode_t pref_codec;
    uint32_t               pref_rate_hz;
    uint32_t               pref_frame_us;
    uint32_t               pref_bitrate_bps; /* Total stereo bitrate */

    ble_audio_codec_mode_t active_codec;
    uint32_t               active_rate_hz;
    uint32_t               active_frame_us;
    uint16_t               active_frame_bytes; /* Bytes per channel per frame */
    uint16_t               active_sdu_bytes;   /* Bytes per CIS SDU */
    uint32_t               active_bitrate_bps; /* Total stereo bitrate */

    uint64_t               enc_frames;
    uint64_t               tx_sdus_ok;
    uint32_t               tx_sdus_err;
    uint32_t               tx_sdus_late;
    int32_t                tx_lead_us;
    uint32_t               enc_avg_us;
    uint32_t               enc_max_us;
    bool                   usb_feeding;

    bool                   vcp_active;         /* BLE VCP Volume Controller connected */
    uint8_t                vcp_vol;            /* 0..255 */
    bool                   vcp_mute;
    uint8_t                peer_battery_pct;   /* 0..100 from GATT BAS 0x180F/0x2A19, 0xFF = unknown */
} ble_audio_tx_status_t;

typedef void (*ble_tx_log_cb_t)(const char *line);

void      bt_le_audio_tx_set_log_cb(ble_tx_log_cb_t cb);
esp_err_t bt_le_audio_tx_init(void);

esp_err_t bt_le_audio_tx_scan_start(uint8_t duration_sec);
esp_err_t bt_le_audio_tx_scan_stop(void);
size_t    bt_le_audio_tx_get_scan_results(ble_audio_scan_dev_t *out, size_t max_items);

esp_err_t bt_le_audio_tx_connect_index(size_t index);
esp_err_t bt_le_audio_tx_connect_addr(const uint8_t addr_msb[6], uint8_t addr_type);
esp_err_t bt_le_audio_tx_connect_pair(const uint8_t addr0_msb[6], uint8_t type0,
                                      const uint8_t addr1_msb[6], uint8_t type1);
esp_err_t bt_le_audio_tx_connect_pair_index(size_t idx0, size_t idx1);
esp_err_t bt_le_audio_tx_connect_dual_mode(const uint8_t peer_bda_msb[6], const char *peer_name);
esp_err_t bt_le_audio_tx_disconnect(void);
void      bt_le_audio_tx_format_lea_flags(uint8_t lea_flags, char *out, size_t out_len);

esp_err_t bt_le_audio_tx_set_codec(ble_audio_codec_mode_t codec, uint32_t rate_hz,
                                   uint32_t frame_us, uint32_t stereo_kbps);
esp_err_t bt_le_audio_tx_stream_start(void);
esp_err_t bt_le_audio_tx_stream_stop(void);

void bt_le_audio_tx_get_status(ble_audio_tx_status_t *out);
bool bt_le_audio_tx_is_streaming(void);
bool bt_le_audio_tx_is_active(void);
bool bt_le_audio_tx_is_busy(void);
bool bt_le_audio_tx_is_vcp_active(void);
esp_err_t bt_le_audio_tx_set_volume(uint8_t vol_0_255, bool mute);
const char *bt_le_audio_state_str(ble_audio_state_t st);
const char *bt_le_audio_codec_str(ble_audio_codec_mode_t c);

#ifdef __cplusplus
}
#endif
