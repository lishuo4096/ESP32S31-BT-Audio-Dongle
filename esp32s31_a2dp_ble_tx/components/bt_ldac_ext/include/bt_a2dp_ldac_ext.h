/*
 * Project-Local Bluedroid A2DP Multi-Vendor Codec Extension
 *
 * Supports 7 simultaneous local SEPs (AVDT_NUM_SEPS=7) and 5 vendor codecs:
 *   - Sony LDAC       (VID 0x0000012D, CID 0x00AA, RTP + 1B hdr)
 *   - Savitech LHDCV5 (VID 0x0000053A, CID 0x4C35, RTP + 2B hdr)
 *   - Qualcomm aptXHD (VID 0x000000D7, CID 0x0024, RTP + 0B hdr)
 *   - Qualcomm aptX   (VID 0x0000004F, CID 0x0001, NO RTP, raw 4B codewords)
 *   - CSR aptX LL     (VID 0x0000000A, CID 0x0002, NO RTP, raw 4B codewords)
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_a2dp_api.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef BT_A2DP_MAX_LOCAL_SEPS
#define BT_A2DP_MAX_LOCAL_SEPS      7u
#endif

/* Internal codec IDs inside bta_av_co / btc_av (avoid collision with SBC=0, M24=2, NONE=0xFF) */
#ifndef A2D_MEDIA_CT_NON_A2DP
#define A2D_MEDIA_CT_NON_A2DP       0xFFu
#endif
#define BTC_AV_CODEC_LDAC           0xFEu
#define BTC_AV_CODEC_LHDCV5         0xFDu
#define BTC_AV_CODEC_APTX_HD        0xFCu
#define BTC_AV_CODEC_APTX           0xFBu
#define BTC_AV_CODEC_APTX_LL        0xFAu

/* ---------------- Sony LDAC (VID 0x0000012D, CID 0x00AA) ---------------- */
#define BT_LDAC_VENDOR_ID_0         0x2Du
#define BT_LDAC_VENDOR_ID_1         0x01u
#define BT_LDAC_VENDOR_ID_2         0x00u
#define BT_LDAC_VENDOR_ID_3         0x00u
#define BT_LDAC_CODEC_ID_0          0xAAu
#define BT_LDAC_CODEC_ID_1          0x00u

#define BT_LDAC_SF_44100            0x20u
#define BT_LDAC_SF_48000            0x10u
#define BT_LDAC_SF_88200            0x08u
#define BT_LDAC_SF_96000            0x04u
#define BT_LDAC_SF_176400           0x02u
#define BT_LDAC_SF_192000           0x01u
#define BT_LDAC_SF_ALL_96K          (BT_LDAC_SF_44100 | BT_LDAC_SF_48000 | BT_LDAC_SF_88200 | BT_LDAC_SF_96000)

#define BT_LDAC_CM_MONO             0x04u
#define BT_LDAC_CM_DUAL             0x02u
#define BT_LDAC_CM_STEREO           0x01u
#define BT_LDAC_CM_ALL              (BT_LDAC_CM_MONO | BT_LDAC_CM_DUAL | BT_LDAC_CM_STEREO)

#define BT_LDAC_AVDT_LOSC           10u
#define BT_LDAC_AVDT_INFO_LEN       11u
#define BT_LDAC_AVDT_SF_IDX         9u
#define BT_LDAC_AVDT_CM_IDX         10u

/* ---------------- Savitech LHDC V5 (VID 0x0000053A, CID 0x4C35) ---------------- */
#define BT_LHDCV5_AVDT_LOSC         13u
#define BT_LHDCV5_AVDT_INFO_LEN     14u
#define BT_LHDCV5_SF_44100          0x20u
#define BT_LHDCV5_SF_48000          0x10u
#define BT_LHDCV5_SF_96000          0x04u
#define BT_LHDCV5_SF_192000         0x01u
#define BT_LHDCV5_SF_ALL_96K        (BT_LHDCV5_SF_44100 | BT_LHDCV5_SF_48000 | BT_LHDCV5_SF_96000)
#define BT_LHDCV5_BITS_16           0x04u
#define BT_LHDCV5_BITS_24           0x02u
#define BT_LHDCV5_BITS_32           0x01u
#define BT_LHDCV5_MAXBR_1000K       0x00u
#define BT_LHDCV5_MAXBR_400K        0x10u
#define BT_LHDCV5_MAXBR_500K        0x20u
#define BT_LHDCV5_MAXBR_900K        0x30u
#define BT_LHDCV5_MINBR_64K         0x00u
#define BT_LHDCV5_VER_1             0x01u
#define BT_LHDCV5_FRAME_5MS         0x10u
#define BT_LHDCV5_FEAT_LL           0x40u

/* ---------------- Qualcomm aptX / aptX HD / aptX LL ---------------- */
#define BT_APTX_SF_44100            0x20u
#define BT_APTX_SF_48000            0x10u
#define BT_APTX_SF_ALL              (BT_APTX_SF_44100 | BT_APTX_SF_48000)
#define BT_APTX_CM_STEREO           0x02u

#define BT_APTX_AVDT_LOSC           9u
#define BT_APTX_AVDT_INFO_LEN       10u
#define BT_APTX_HD_AVDT_LOSC        13u
#define BT_APTX_HD_AVDT_INFO_LEN    14u
#define BT_APTX_LL_AVDT_LOSC_MIN    11u
#define BT_APTX_LL_AVDT_LOSC_NEW    19u
#define BT_APTX_LL_AVDT_INFO_LEN    20u

#define BT_A2DP_MAX_PEER_SEPS       12u

typedef enum {
    BT_VENDOR_NONE = 0,
    BT_VENDOR_LDAC,
    BT_VENDOR_LHDCV5,
    BT_VENDOR_APTX_HD,
    BT_VENDOR_APTX,
    BT_VENDOR_APTX_LL,
} bt_a2dp_vendor_id_t;

typedef struct {
    bool                 valid;
    uint8_t              seid;
    uint8_t              codec_type;    /* 0x00=SBC, 0x02=M24(AAC), 0xFF=NON_A2DP */
    bool                 is_ldac;       /* backward compat */
    bt_a2dp_vendor_id_t  vendor_id;
    uint8_t              raw_info[20];
} bt_a2dp_peer_sep_info_t;

typedef struct {
    bool                 valid;
    bt_a2dp_vendor_id_t  vendor_id;
    uint8_t              sf_bit;
    uint8_t              cm_bit;
    uint8_t              bit_depth;     /* 16 or 24 */
    uint32_t             sample_rate_hz;
    uint8_t              raw_info[20];
} bt_a2dp_ldac_cfg_t;

typedef bt_a2dp_ldac_cfg_t bt_a2dp_vendor_cfg_t;

/* Backward-compatible LDAC APIs */
esp_err_t bt_a2dp_ldac_register_src_sep(uint8_t seid, uint8_t sf_mask, uint8_t cm_mask);
esp_err_t bt_a2dp_ldac_register_snk_sep(uint8_t seid, uint8_t sf_mask, uint8_t cm_mask);
esp_err_t bt_a2dp_ldac_set_pref_cfg(esp_a2d_conn_hdl_t conn_hdl, uint8_t sf_bit, uint8_t cm_bit);
bool      bt_a2dp_ldac_get_negotiated_cfg(bt_a2dp_ldac_cfg_t *out_cfg);
size_t    bt_a2dp_ldac_get_peer_seps(bt_a2dp_peer_sep_info_t *out_list, size_t max_items);
uint32_t  bt_a2dp_ldac_sf_bit_to_hz(uint8_t sf_bit);
uint8_t   bt_a2dp_ldac_hz_to_sf_bit(uint32_t hz);

/* Multi-Vendor Codec APIs */
const char *bt_a2dp_vendor_name(bt_a2dp_vendor_id_t vid);
bt_a2dp_vendor_id_t bt_a2dp_vendor_identify(const uint8_t *raw_info);
uint8_t   bt_a2dp_vendor_to_btc_id(const uint8_t *raw_info);
bool      bt_a2dp_vendor_is_vendor_btc_id(uint8_t btc_id);
bool      bt_a2dp_vendor_is_no_rtp_btc_id(uint8_t btc_id);
uint8_t   bt_a2dp_vendor_payload_hdr_len(uint8_t btc_id);
bool      bt_a2dp_vendor_rx_is_no_rtp(void);

void bt_a2dp_vendor_build_ldac_info(uint8_t out[20], uint8_t sf_mask, uint8_t cm_mask);
void bt_a2dp_vendor_build_lhdcv5_info(uint8_t out[20], uint8_t sf_mask, uint8_t bits_mask, uint8_t max_br_bits);
void bt_a2dp_vendor_build_aptx_hd_info(uint8_t out[20], uint8_t sf_mask);
void bt_a2dp_vendor_build_aptx_info(uint8_t out[20], uint8_t sf_mask);
void bt_a2dp_vendor_build_aptx_ll_info(uint8_t out[20], uint8_t sf_mask);

esp_err_t bt_a2dp_vendor_register_src_sep(uint8_t seid, const uint8_t raw_info[20]);
esp_err_t bt_a2dp_vendor_register_snk_sep(uint8_t seid, const uint8_t raw_info[20]);
esp_err_t bt_a2dp_vendor_set_pref_cfg(esp_a2d_conn_hdl_t conn_hdl, const uint8_t raw_info[20]);
bool      bt_a2dp_vendor_get_negotiated_cfg(bt_a2dp_vendor_cfg_t *out_cfg);

/* Internal hooks called by patched btc_av.c / bta_av_co.c / avdt_scb_act.c */
void bt_a2dp_ldac_ext_reset_peer_seps(void);
void bt_a2dp_ldac_ext_record_peer_sep(uint8_t seid, uint8_t codec_type, bool is_ldac, const uint8_t *raw_info);
void bt_a2dp_ldac_ext_set_negotiated_cfg(const uint8_t *raw_info);
void bt_a2dp_ldac_ext_clear_negotiated_cfg(void);
bool bt_a2dp_vendor_take_pending_reg(uint8_t seid, uint8_t out[20]);
bool bt_a2dp_vendor_take_pending_pref(uint8_t out[20]);
void bt_a2dp_ext_set_next_connect_pref(uint8_t btc_codec_id, const uint8_t raw_info[20]);
bool bt_a2dp_ext_take_next_connect_pref(uint8_t *out_btc_id, uint8_t out_info[20]);
void bt_a2dp_ext_clear_next_connect_pref(void);
bool bt_a2dp_vendor_build_default_cfg(const uint8_t *caps, uint8_t *out_cfg);
bool bt_a2dp_vendor_build_matched_cfg(uint8_t btc_id, const uint8_t *peer_caps, const uint8_t *local_caps,
                                      const uint8_t *pref_cfg, bool has_pref, uint8_t *out_cfg);
bool bt_a2dp_vendor_cfg_matches_caps(uint8_t btc_id, const uint8_t *peer_caps, const uint8_t *local_caps,
                                     const uint8_t *cfg, bool is_explicit_pref);

/* BR/EDR ACL role inspection & immediate teardown helpers (for Master-Takeover):
 * Returns 0 = MASTER, 1 = SLAVE, -1 = no BR/EDR ACL link. */
int  bt_a2dp_ext_get_br_acl_role(const uint8_t bda[6]);
bool bt_a2dp_ext_drop_br_acl(const uint8_t bda[6]);

/* Baseband incoming BR/EDR connection request hook (called on btu_task before ACL exists).
 * Callback returns true to reject with HCI_ERR_HOST_REJECT_RESOURCES (0x0D). */
typedef bool (*bt_a2dp_ext_incoming_br_cb_t)(const uint8_t bda[6]);
void bt_a2dp_ext_set_incoming_br_cb(bt_a2dp_ext_incoming_br_cb_t cb);
bool bt_a2dp_ext_on_incoming_br_conn_req(const uint8_t bda[6]);

#ifdef __cplusplus
}
#endif
