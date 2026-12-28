/*
 * Project-Local Bluedroid A2DP Multi-Vendor Codec Extension Glue
 * Supports: LDAC, LHDC V5, aptX HD, aptX, aptX LL (7 simultaneous SEPs)
 */

#include "bt_a2dp_ldac_ext.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "esp_bt_main.h"
#include "btc/btc_task.h"
#include "btc_av.h"

/* Custom BTC_AV action IDs handled in patched btc_av.c */
#define BTC_AV_SRC_API_REG_VENDOR_SEP_EVT   0xFCu
#define BTC_AV_SNK_API_REG_VENDOR_SEP_EVT   0xFBu
#define BTC_AV_SRC_API_SET_VENDOR_PREF_EVT  0xFAu

static portMUX_TYPE s_ext_mux = portMUX_INITIALIZER_UNLOCKED;
static bt_a2dp_peer_sep_info_t s_peer_seps[BT_A2DP_MAX_PEER_SEPS];
static size_t s_peer_sep_cnt = 0;
static bt_a2dp_vendor_cfg_t s_neg_cfg = { 0 };
static volatile bool s_rx_no_rtp = false;

static uint8_t s_pending_reg_info[BT_A2DP_MAX_LOCAL_SEPS][20];
static bool    s_pending_reg_valid[BT_A2DP_MAX_LOCAL_SEPS];
static uint8_t s_pending_pref_info[20];
static bool    s_pending_pref_valid = false;
static uint8_t s_next_conn_pref_id = 0u;
static uint8_t s_next_conn_pref_info[20];
static bool    s_next_conn_pref_valid = false;

static inline uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

const char *bt_a2dp_vendor_name(bt_a2dp_vendor_id_t vid)
{
    switch (vid) {
    case BT_VENDOR_LDAC:    return "LDAC";
    case BT_VENDOR_LHDCV5:  return "LHDC-V5";
    case BT_VENDOR_APTX_HD: return "aptX-HD";
    case BT_VENDOR_APTX:    return "aptX";
    case BT_VENDOR_APTX_LL: return "aptX-LL";
    default:                return "VENDOR";
    }
}

bt_a2dp_vendor_id_t bt_a2dp_vendor_identify(const uint8_t *raw_info)
{
    if (raw_info == NULL || raw_info[0] < 9u || raw_info[2] != A2D_MEDIA_CT_NON_A2DP) {
        return BT_VENDOR_NONE;
    }
    const uint32_t vid = rd_le32(raw_info + 3);
    const uint16_t cid = rd_le16(raw_info + 7);

    if (vid == 0x0000012Du && cid == 0x00AAu && raw_info[0] >= BT_LDAC_AVDT_LOSC) {
        return BT_VENDOR_LDAC;
    }
    if (vid == 0x0000053Au && cid == 0x4C35u && raw_info[0] >= BT_LHDCV5_AVDT_LOSC) {
        return BT_VENDOR_LHDCV5;
    }
    if (vid == 0x000000D7u && cid == 0x0024u && raw_info[0] >= BT_APTX_HD_AVDT_LOSC) {
        return BT_VENDOR_APTX_HD;
    }
    if (vid == 0x0000004Fu && cid == 0x0001u && raw_info[0] >= BT_APTX_AVDT_LOSC) {
        return BT_VENDOR_APTX;
    }
    if (vid == 0x0000000Au && cid == 0x0002u && raw_info[0] >= BT_APTX_LL_AVDT_LOSC_MIN) {
        return BT_VENDOR_APTX_LL;
    }
    return BT_VENDOR_NONE;
}

uint8_t bt_a2dp_vendor_to_btc_id(const uint8_t *raw_info)
{
    switch (bt_a2dp_vendor_identify(raw_info)) {
    case BT_VENDOR_LDAC:    return BTC_AV_CODEC_LDAC;
    case BT_VENDOR_LHDCV5:  return BTC_AV_CODEC_LHDCV5;
    case BT_VENDOR_APTX_HD: return BTC_AV_CODEC_APTX_HD;
    case BT_VENDOR_APTX:    return BTC_AV_CODEC_APTX;
    case BT_VENDOR_APTX_LL: return BTC_AV_CODEC_APTX_LL;
    default:                return 0u;
    }
}

bool bt_a2dp_vendor_is_vendor_btc_id(uint8_t btc_id)
{
    return (btc_id >= BTC_AV_CODEC_APTX_LL && btc_id <= BTC_AV_CODEC_LDAC);
}

bool bt_a2dp_vendor_is_no_rtp_btc_id(uint8_t btc_id)
{
    return (btc_id == BTC_AV_CODEC_APTX || btc_id == BTC_AV_CODEC_APTX_LL);
}

uint8_t bt_a2dp_vendor_payload_hdr_len(uint8_t btc_id)
{
    switch (btc_id) {
    case BTC_AV_CODEC_LDAC:   return 1u;
    case BTC_AV_CODEC_LHDCV5: return 2u;
    default:                  return 0u;
    }
}

bool bt_a2dp_vendor_rx_is_no_rtp(void)
{
    return s_rx_no_rtp;
}

uint32_t bt_a2dp_ldac_sf_bit_to_hz(uint8_t sf_bit)
{
    switch (sf_bit) {
    case BT_LDAC_SF_44100:  return 44100u;
    case BT_LDAC_SF_48000:  return 48000u;
    case BT_LDAC_SF_88200:  return 88200u;
    case BT_LDAC_SF_96000:  return 96000u;
    case BT_LDAC_SF_176400: return 176400u;
    case BT_LDAC_SF_192000: return 192000u;
    default:                return 0u;
    }
}

uint8_t bt_a2dp_ldac_hz_to_sf_bit(uint32_t hz)
{
    switch (hz) {
    case 44100u:  return BT_LDAC_SF_44100;
    case 48000u:  return BT_LDAC_SF_48000;
    case 88200u:  return BT_LDAC_SF_88200;
    case 96000u:  return BT_LDAC_SF_96000;
    case 176400u: return BT_LDAC_SF_176400;
    case 192000u: return BT_LDAC_SF_192000;
    default:      return 0u;
    }
}

/* ---------------- CIE Builders ---------------- */

void bt_a2dp_vendor_build_ldac_info(uint8_t out[20], uint8_t sf_mask, uint8_t cm_mask)
{
    memset(out, 0, 20u);
    out[0] = BT_LDAC_AVDT_LOSC;
    out[1] = 0x00u;
    out[2] = A2D_MEDIA_CT_NON_A2DP;
    out[3] = BT_LDAC_VENDOR_ID_0;
    out[4] = BT_LDAC_VENDOR_ID_1;
    out[5] = BT_LDAC_VENDOR_ID_2;
    out[6] = BT_LDAC_VENDOR_ID_3;
    out[7] = BT_LDAC_CODEC_ID_0;
    out[8] = BT_LDAC_CODEC_ID_1;
    out[9] = sf_mask;
    out[10] = cm_mask;
}

void bt_a2dp_vendor_build_lhdcv5_info(uint8_t out[20], uint8_t sf_mask, uint8_t bits_mask, uint8_t max_br_bits)
{
    memset(out, 0, 20u);
    out[0]  = BT_LHDCV5_AVDT_LOSC;
    out[1]  = 0x00u;
    out[2]  = A2D_MEDIA_CT_NON_A2DP;
    out[3]  = 0x3Au;
    out[4]  = 0x05u;
    out[5]  = 0x00u;
    out[6]  = 0x00u;
    out[7]  = 0x35u;
    out[8]  = 0x4Cu;
    out[9]  = (uint8_t)(sf_mask & 0x35u);
    out[10] = (uint8_t)((bits_mask & 0x07u) | (max_br_bits & 0x30u) | BT_LHDCV5_MINBR_64K);
    out[11] = (uint8_t)(BT_LHDCV5_FRAME_5MS | BT_LHDCV5_VER_1);
    out[12] = 0x00u; /* Standard music mode (disable forced LL bit for TWS stability) */
    out[13] = 0x00u;
}

void bt_a2dp_vendor_build_aptx_hd_info(uint8_t out[20], uint8_t sf_mask)
{
    memset(out, 0, 20u);
    out[0] = BT_APTX_HD_AVDT_LOSC;
    out[1] = 0x00u;
    out[2] = A2D_MEDIA_CT_NON_A2DP;
    out[3] = 0xD7u;
    out[4] = 0x00u;
    out[5] = 0x00u;
    out[6] = 0x00u;
    out[7] = 0x24u;
    out[8] = 0x00u;
    out[9] = (uint8_t)((sf_mask & 0xF0u) | BT_APTX_CM_STEREO);
}

void bt_a2dp_vendor_build_aptx_info(uint8_t out[20], uint8_t sf_mask)
{
    memset(out, 0, 20u);
    out[0] = BT_APTX_AVDT_LOSC;
    out[1] = 0x00u;
    out[2] = A2D_MEDIA_CT_NON_A2DP;
    out[3] = 0x4Fu;
    out[4] = 0x00u;
    out[5] = 0x00u;
    out[6] = 0x00u;
    out[7] = 0x01u;
    out[8] = 0x00u;
    out[9] = (uint8_t)((sf_mask & 0xF0u) | BT_APTX_CM_STEREO);
}

void bt_a2dp_vendor_build_aptx_ll_info(uint8_t out[20], uint8_t sf_mask)
{
    memset(out, 0, 20u);
    out[0]  = BT_APTX_LL_AVDT_LOSC_NEW;
    out[1]  = 0x00u;
    out[2]  = A2D_MEDIA_CT_NON_A2DP;
    out[3]  = 0x0Au;
    out[4]  = 0x00u;
    out[5]  = 0x00u;
    out[6]  = 0x00u;
    out[7]  = 0x02u;
    out[8]  = 0x00u;
    out[9]  = (uint8_t)((sf_mask & 0xF0u) | BT_APTX_CM_STEREO);
    out[10] = 0x02u; /* newcaps=1, bidir=0 */
    out[11] = 0x00u;
    out[12] = 0xB4u; out[13] = 0x00u; /* target_level = 180 */
    out[14] = 0xB4u; out[15] = 0x00u; /* init_level = 180 */
    out[16] = 0x32u;                  /* sra_max_rate = 50 */
    out[17] = 0x01u;                  /* sra_avg_time = 1 */
    out[18] = 0xB4u; out[19] = 0x00u; /* good_working_level = 180 */
}

/* ---------------- Negotiation & Matching Helpers ---------------- */

static uint8_t pick_ldac_sf(uint8_t mask)
{
    if (mask & BT_LDAC_SF_96000)  return BT_LDAC_SF_96000;
    if (mask & BT_LDAC_SF_88200)  return BT_LDAC_SF_88200;
    if (mask & BT_LDAC_SF_48000)  return BT_LDAC_SF_48000;
    if (mask & BT_LDAC_SF_44100)  return BT_LDAC_SF_44100;
    if (mask & BT_LDAC_SF_192000) return BT_LDAC_SF_192000;
    if (mask & BT_LDAC_SF_176400) return BT_LDAC_SF_176400;
    return 0u;
}

static uint8_t pick_ldac_cm(uint8_t mask)
{
    if (mask & BT_LDAC_CM_STEREO) return BT_LDAC_CM_STEREO;
    if (mask & BT_LDAC_CM_DUAL)   return BT_LDAC_CM_DUAL;
    if (mask & BT_LDAC_CM_MONO)   return BT_LDAC_CM_MONO;
    return 0u;
}

static uint8_t pick_lhdcv5_sf(uint8_t mask)
{
    if (mask & BT_LHDCV5_SF_96000)  return BT_LHDCV5_SF_96000;
    if (mask & BT_LHDCV5_SF_48000)  return BT_LHDCV5_SF_48000;
    if (mask & BT_LHDCV5_SF_44100)  return BT_LHDCV5_SF_44100;
    if (mask & BT_LHDCV5_SF_192000) return BT_LHDCV5_SF_192000;
    return 0u;
}

static uint8_t pick_aptx_sf(uint8_t mask)
{
    if (mask & BT_APTX_SF_48000) return BT_APTX_SF_48000;
    if (mask & BT_APTX_SF_44100) return BT_APTX_SF_44100;
    return 0u;
}

bool bt_a2dp_vendor_build_default_cfg(const uint8_t *caps, uint8_t *out_cfg)
{
    if (caps == NULL || out_cfg == NULL) {
        return false;
    }
    const bt_a2dp_vendor_id_t vid = bt_a2dp_vendor_identify(caps);
    if (vid == BT_VENDOR_NONE) {
        return false;
    }
    memset(out_cfg, 0, 20u);
    uint8_t cplen = (uint8_t)(caps[0] + 1u);
    if (cplen > 20u) cplen = 20u;
    memcpy(out_cfg, caps, cplen);

    switch (vid) {
    case BT_VENDOR_LDAC:
        out_cfg[9]  = pick_ldac_sf(caps[9]);
        out_cfg[10] = pick_ldac_cm(caps[10]);
        return (out_cfg[9] != 0u && out_cfg[10] != 0u);

    case BT_VENDOR_LHDCV5: {
        const uint8_t sf = pick_lhdcv5_sf(caps[9]);
        const uint8_t bits = (caps[10] & BT_LHDCV5_BITS_24) ? BT_LHDCV5_BITS_24 :
                             ((caps[10] & BT_LHDCV5_BITS_16) ? BT_LHDCV5_BITS_16 : 0u);
        if (sf == 0u || bits == 0u) return false;
        out_cfg[9]  = sf;
        out_cfg[10] = (uint8_t)(bits | (caps[10] & 0x30u) | (caps[10] & 0xC0u));
        out_cfg[11] = (uint8_t)(BT_LHDCV5_FRAME_5MS | BT_LHDCV5_VER_1);
        return true;
    }

    case BT_VENDOR_APTX_HD:
    case BT_VENDOR_APTX:
    case BT_VENDOR_APTX_LL: {
        const uint8_t sf = pick_aptx_sf(caps[9]);
        if (sf == 0u) return false;
        out_cfg[9] = (uint8_t)(sf | BT_APTX_CM_STEREO);
        return true;
    }

    default:
        return false;
    }
}

bool bt_a2dp_vendor_build_matched_cfg(uint8_t btc_id, const uint8_t *peer_caps, const uint8_t *local_caps,
                                      const uint8_t *pref_cfg, bool has_pref, uint8_t *out_cfg)
{
    if (peer_caps == NULL || out_cfg == NULL) {
        return false;
    }
    if (bt_a2dp_vendor_to_btc_id(peer_caps) != btc_id) {
        return false;
    }
    const uint8_t *lcap = (local_caps && bt_a2dp_vendor_to_btc_id(local_caps) == btc_id) ? local_caps : peer_caps;
    memset(out_cfg, 0, 20u);

    switch (btc_id) {
    case BTC_AV_CODEC_LDAC: {
        const uint8_t csf = peer_caps[9] & lcap[9];
        const uint8_t ccm = peer_caps[10] & lcap[10];
        uint8_t sf = has_pref ? (csf & pref_cfg[9]) : 0u;
        uint8_t cm = has_pref ? (ccm & pref_cfg[10]) : 0u;
        if (sf == 0u) sf = pick_ldac_sf(csf);
        if (cm == 0u) cm = pick_ldac_cm(ccm);
        if (sf == 0u || cm == 0u) return false;
        bt_a2dp_vendor_build_ldac_info(out_cfg, sf, cm);
        return true;
    }

    case BTC_AV_CODEC_LHDCV5: {
        const uint8_t csf = (peer_caps[9] & lcap[9]) & 0x35u;
        const uint8_t cbits = (peer_caps[10] & lcap[10]) & 0x07u;
        uint8_t sf = has_pref ? (csf & pref_cfg[9]) : 0u;
        uint8_t bits = has_pref ? (cbits & (pref_cfg[10] & 0x07u)) : 0u;
        if (sf == 0u) sf = pick_lhdcv5_sf(csf);
        if (bits == 0u) bits = (cbits & BT_LHDCV5_BITS_24) ? BT_LHDCV5_BITS_24 : (cbits & BT_LHDCV5_BITS_16);
        if (sf == 0u || bits == 0u) return false;
        const uint8_t max_br = has_pref ? (pref_cfg[10] & 0x30u) : (peer_caps[10] & 0x30u);
        bt_a2dp_vendor_build_lhdcv5_info(out_cfg, sf, bits, max_br);
        out_cfg[12] = (uint8_t)(peer_caps[12] & lcap[12]);
        return true;
    }

    case BTC_AV_CODEC_APTX_HD:
    case BTC_AV_CODEC_APTX:
    case BTC_AV_CODEC_APTX_LL: {
        const uint8_t csf = (peer_caps[9] & lcap[9]) & 0xF0u;
        const uint8_t ccm = (peer_caps[9] & lcap[9]) & 0x0Fu;
        if ((ccm & BT_APTX_CM_STEREO) == 0u) return false;
        uint8_t sf = has_pref ? (csf & (pref_cfg[9] & 0xF0u)) : 0u;
        if (sf == 0u) sf = pick_aptx_sf(csf);
        if (sf == 0u) return false;
        if (btc_id == BTC_AV_CODEC_APTX_HD) {
            bt_a2dp_vendor_build_aptx_hd_info(out_cfg, sf);
        } else if (btc_id == BTC_AV_CODEC_APTX) {
            bt_a2dp_vendor_build_aptx_info(out_cfg, sf);
        } else {
            /* Mirror peer aptX LL LOSC (11 simple vs 19 newcaps) for commercial headphone compatibility */
            uint8_t cplen = (uint8_t)(peer_caps[0] + 1u);
            if (cplen > 20u) cplen = 20u;
            memcpy(out_cfg, peer_caps, cplen);
            out_cfg[9] = (uint8_t)(sf | BT_APTX_CM_STEREO);
            if (peer_caps[0] >= BT_APTX_LL_AVDT_LOSC_NEW) {
                out_cfg[10] = (uint8_t)(peer_caps[10] & 0x02u); /* keep newcaps, bidir=0 */
            } else {
                out_cfg[10] = 0x00u;
            }
        }
        return true;
    }

    default:
        return false;
    }
}

bool bt_a2dp_vendor_cfg_matches_caps(uint8_t btc_id, const uint8_t *peer_caps, const uint8_t *local_caps,
                                     const uint8_t *cfg, bool is_explicit_pref)
{
    if (peer_caps == NULL || cfg == NULL) {
        return false;
    }
    if (bt_a2dp_vendor_to_btc_id(peer_caps) != btc_id || bt_a2dp_vendor_to_btc_id(cfg) != btc_id) {
        return false;
    }
    const uint8_t *lcap = (local_caps && bt_a2dp_vendor_to_btc_id(local_caps) == btc_id) ? local_caps : peer_caps;

    switch (btc_id) {
    case BTC_AV_CODEC_LDAC:
        if (is_explicit_pref) {
            return ((~peer_caps[9] & cfg[9]) == 0u) && ((~peer_caps[10] & cfg[10]) == 0u);
        }
        return ((peer_caps[9] & lcap[9]) != 0u) && ((peer_caps[10] & lcap[10]) != 0u);

    case BTC_AV_CODEC_LHDCV5:
        if (is_explicit_pref) {
            return ((~peer_caps[9] & (cfg[9] & 0x35u)) == 0u) &&
                   ((~(peer_caps[10] & 0x07u) & (cfg[10] & 0x07u)) == 0u);
        }
        return (((peer_caps[9] & lcap[9]) & 0x35u) != 0u) &&
               (((peer_caps[10] & lcap[10]) & 0x07u) != 0u);

    case BTC_AV_CODEC_APTX_HD:
    case BTC_AV_CODEC_APTX:
    case BTC_AV_CODEC_APTX_LL:
        if (is_explicit_pref) {
            return ((~peer_caps[9] & cfg[9]) == 0u);
        }
        return (((peer_caps[9] & lcap[9]) & 0xF0u) != 0u) &&
               (((peer_caps[9] & lcap[9]) & BT_APTX_CM_STEREO) != 0u);

    default:
        return false;
    }
}

/* ---------------- Peer SEP & Negotiated Config Tracking ---------------- */

void bt_a2dp_ldac_ext_reset_peer_seps(void)
{
    portENTER_CRITICAL(&s_ext_mux);
    memset(s_peer_seps, 0, sizeof(s_peer_seps));
    s_peer_sep_cnt = 0;
    portEXIT_CRITICAL(&s_ext_mux);
}

void bt_a2dp_ldac_ext_record_peer_sep(uint8_t seid, uint8_t codec_type, bool is_ldac, const uint8_t *raw_info)
{
    if (raw_info == NULL) {
        return;
    }
    const bt_a2dp_vendor_id_t vid = bt_a2dp_vendor_identify(raw_info);
    portENTER_CRITICAL(&s_ext_mux);
    for (size_t i = 0; i < s_peer_sep_cnt; i++) {
        if (s_peer_seps[i].seid == seid) {
            s_peer_seps[i].valid = true;
            s_peer_seps[i].codec_type = codec_type;
            s_peer_seps[i].is_ldac = is_ldac || (vid == BT_VENDOR_LDAC);
            s_peer_seps[i].vendor_id = vid;
            memcpy(s_peer_seps[i].raw_info, raw_info, sizeof(s_peer_seps[i].raw_info));
            portEXIT_CRITICAL(&s_ext_mux);
            return;
        }
    }
    if (s_peer_sep_cnt < BT_A2DP_MAX_PEER_SEPS) {
        bt_a2dp_peer_sep_info_t *dst = &s_peer_seps[s_peer_sep_cnt++];
        dst->valid = true;
        dst->seid = seid;
        dst->codec_type = codec_type;
        dst->is_ldac = is_ldac || (vid == BT_VENDOR_LDAC);
        dst->vendor_id = vid;
        memcpy(dst->raw_info, raw_info, sizeof(dst->raw_info));
    }
    portEXIT_CRITICAL(&s_ext_mux);
}

size_t bt_a2dp_ldac_get_peer_seps(bt_a2dp_peer_sep_info_t *out_list, size_t max_items)
{
    if (out_list == NULL || max_items == 0u) {
        return 0u;
    }
    portENTER_CRITICAL(&s_ext_mux);
    const size_t n = (s_peer_sep_cnt < max_items) ? s_peer_sep_cnt : max_items;
    memcpy(out_list, s_peer_seps, n * sizeof(bt_a2dp_peer_sep_info_t));
    portEXIT_CRITICAL(&s_ext_mux);
    return n;
}

void bt_a2dp_ldac_ext_set_negotiated_cfg(const uint8_t *raw_info)
{
    if (raw_info == NULL) {
        return;
    }
    const bt_a2dp_vendor_id_t vid = bt_a2dp_vendor_identify(raw_info);
    if (vid == BT_VENDOR_NONE) {
        s_rx_no_rtp = false;
        return;
    }

    bt_a2dp_vendor_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.valid = true;
    cfg.vendor_id = vid;
    memcpy(cfg.raw_info, raw_info, sizeof(cfg.raw_info));

    switch (vid) {
    case BT_VENDOR_LDAC:
        cfg.sf_bit = raw_info[9];
        cfg.cm_bit = raw_info[10];
        cfg.bit_depth = 24u;
        cfg.sample_rate_hz = bt_a2dp_ldac_sf_bit_to_hz(cfg.sf_bit);
        s_rx_no_rtp = false;
        break;

    case BT_VENDOR_LHDCV5:
        cfg.sf_bit = raw_info[9] & 0x35u;
        cfg.cm_bit = 0x02u;
        cfg.bit_depth = (raw_info[10] & BT_LHDCV5_BITS_24) ? 24u : 16u;
        if (cfg.sf_bit & BT_LHDCV5_SF_96000)       cfg.sample_rate_hz = 96000u;
        else if (cfg.sf_bit & BT_LHDCV5_SF_48000)  cfg.sample_rate_hz = 48000u;
        else if (cfg.sf_bit & BT_LHDCV5_SF_44100)  cfg.sample_rate_hz = 44100u;
        else if (cfg.sf_bit & BT_LHDCV5_SF_192000) cfg.sample_rate_hz = 192000u;
        else                                       cfg.sample_rate_hz = 48000u;
        s_rx_no_rtp = false;
        break;

    case BT_VENDOR_APTX_HD:
        cfg.sf_bit = raw_info[9] & 0xF0u;
        cfg.cm_bit = raw_info[9] & 0x0Fu;
        cfg.bit_depth = 24u;
        cfg.sample_rate_hz = (cfg.sf_bit & BT_APTX_SF_48000) ? 48000u : 44100u;
        s_rx_no_rtp = false;
        break;

    case BT_VENDOR_APTX:
    case BT_VENDOR_APTX_LL:
        cfg.sf_bit = raw_info[9] & 0xF0u;
        cfg.cm_bit = raw_info[9] & 0x0Fu;
        cfg.bit_depth = 16u;
        cfg.sample_rate_hz = (cfg.sf_bit & BT_APTX_SF_48000) ? 48000u : 44100u;
        s_rx_no_rtp = true;
        break;

    default:
        s_rx_no_rtp = false;
        break;
    }

    portENTER_CRITICAL(&s_ext_mux);
    s_neg_cfg = cfg;
    portEXIT_CRITICAL(&s_ext_mux);
}

void bt_a2dp_ldac_ext_clear_negotiated_cfg(void)
{
    s_rx_no_rtp = false;
    portENTER_CRITICAL(&s_ext_mux);
    memset(&s_neg_cfg, 0, sizeof(s_neg_cfg));
    portEXIT_CRITICAL(&s_ext_mux);
}

bool bt_a2dp_vendor_get_negotiated_cfg(bt_a2dp_vendor_cfg_t *out_cfg)
{
    if (out_cfg == NULL) {
        return false;
    }
    portENTER_CRITICAL(&s_ext_mux);
    *out_cfg = s_neg_cfg;
    portEXIT_CRITICAL(&s_ext_mux);
    return out_cfg->valid;
}

bool bt_a2dp_ldac_get_negotiated_cfg(bt_a2dp_ldac_cfg_t *out_cfg)
{
    return bt_a2dp_vendor_get_negotiated_cfg(out_cfg);
}

/* ---------------- BTC Registration & Reconfig APIs ---------------- */

bool bt_a2dp_vendor_take_pending_reg(uint8_t seid, uint8_t out[20])
{
    if (seid >= BT_A2DP_MAX_LOCAL_SEPS || out == NULL) {
        return false;
    }
    bool ok = false;
    portENTER_CRITICAL(&s_ext_mux);
    if (s_pending_reg_valid[seid]) {
        memcpy(out, s_pending_reg_info[seid], 20u);
        s_pending_reg_valid[seid] = false;
        ok = true;
    }
    portEXIT_CRITICAL(&s_ext_mux);
    return ok;
}

bool bt_a2dp_vendor_take_pending_pref(uint8_t out[20])
{
    if (out == NULL) {
        return false;
    }
    bool ok = false;
    portENTER_CRITICAL(&s_ext_mux);
    if (s_pending_pref_valid) {
        memcpy(out, s_pending_pref_info, 20u);
        s_pending_pref_valid = false;
        ok = true;
    }
    portEXIT_CRITICAL(&s_ext_mux);
    return ok;
}

esp_err_t bt_a2dp_vendor_register_src_sep(uint8_t seid, const uint8_t raw_info[20])
{
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
        return ESP_ERR_INVALID_STATE;
    }
    if (seid >= BT_A2DP_MAX_LOCAL_SEPS || raw_info == NULL || bt_a2dp_vendor_identify(raw_info) == BT_VENDOR_NONE) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_ext_mux);
    memcpy(s_pending_reg_info[seid], raw_info, 20u);
    s_pending_reg_valid[seid] = true;
    portEXIT_CRITICAL(&s_ext_mux);

    btc_msg_t msg = {
        .sig = BTC_SIG_API_CALL,
        .pid = BTC_PID_A2DP,
        .act = BTC_AV_SRC_API_REG_VENDOR_SEP_EVT,
    };
    btc_av_args_t arg;
    memset(&arg, 0, sizeof(arg));
    arg.reg_sep.seid = seid;

    return (btc_transfer_context(&msg, &arg, sizeof(arg), NULL, NULL) == BT_STATUS_SUCCESS)
               ? ESP_OK : ESP_FAIL;
}

esp_err_t bt_a2dp_vendor_register_snk_sep(uint8_t seid, const uint8_t raw_info[20])
{
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
        return ESP_ERR_INVALID_STATE;
    }
    if (seid >= BT_A2DP_MAX_LOCAL_SEPS || raw_info == NULL || bt_a2dp_vendor_identify(raw_info) == BT_VENDOR_NONE) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_ext_mux);
    memcpy(s_pending_reg_info[seid], raw_info, 20u);
    s_pending_reg_valid[seid] = true;
    portEXIT_CRITICAL(&s_ext_mux);

    btc_msg_t msg = {
        .sig = BTC_SIG_API_CALL,
        .pid = BTC_PID_A2DP,
        .act = BTC_AV_SNK_API_REG_VENDOR_SEP_EVT,
    };
    btc_av_args_t arg;
    memset(&arg, 0, sizeof(arg));
    arg.reg_sep.seid = seid;

    return (btc_transfer_context(&msg, &arg, sizeof(arg), NULL, NULL) == BT_STATUS_SUCCESS)
               ? ESP_OK : ESP_FAIL;
}

esp_err_t bt_a2dp_vendor_set_pref_cfg(esp_a2d_conn_hdl_t conn_hdl, const uint8_t raw_info[20])
{
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
        return ESP_ERR_INVALID_STATE;
    }
    if (raw_info == NULL || bt_a2dp_vendor_identify(raw_info) == BT_VENDOR_NONE) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_ext_mux);
    memcpy(s_pending_pref_info, raw_info, 20u);
    s_pending_pref_valid = true;
    portEXIT_CRITICAL(&s_ext_mux);

    btc_msg_t msg = {
        .sig = BTC_SIG_API_CALL,
        .pid = BTC_PID_A2DP,
        .act = BTC_AV_SRC_API_SET_VENDOR_PREF_EVT,
    };
    btc_av_args_t arg;
    memset(&arg, 0, sizeof(arg));
    arg.set_pref_mcc.conn_hdl = conn_hdl;

    return (btc_transfer_context(&msg, &arg, sizeof(arg), NULL, NULL) == BT_STATUS_SUCCESS)
               ? ESP_OK : ESP_FAIL;
}

/* Backward-compatible LDAC wrappers */
esp_err_t bt_a2dp_ldac_register_src_sep(uint8_t seid, uint8_t sf_mask, uint8_t cm_mask)
{
    uint8_t info[20];
    bt_a2dp_vendor_build_ldac_info(info, sf_mask, cm_mask);
    return bt_a2dp_vendor_register_src_sep(seid, info);
}

esp_err_t bt_a2dp_ldac_register_snk_sep(uint8_t seid, uint8_t sf_mask, uint8_t cm_mask)
{
    uint8_t info[20];
    bt_a2dp_vendor_build_ldac_info(info, sf_mask, cm_mask);
    return bt_a2dp_vendor_register_snk_sep(seid, info);
}

esp_err_t bt_a2dp_ldac_set_pref_cfg(esp_a2d_conn_hdl_t conn_hdl, uint8_t sf_bit, uint8_t cm_bit)
{
    uint8_t info[20];
    bt_a2dp_vendor_build_ldac_info(info, sf_bit, cm_bit);
    return bt_a2dp_vendor_set_pref_cfg(conn_hdl, info);
}

void bt_a2dp_ext_set_next_connect_pref(uint8_t btc_codec_id, const uint8_t raw_info[20])
{
    if (raw_info == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_ext_mux);
    s_next_conn_pref_id = btc_codec_id;
    memcpy(s_next_conn_pref_info, raw_info, 20u);
    s_next_conn_pref_valid = true;
    portEXIT_CRITICAL(&s_ext_mux);
}

bool bt_a2dp_ext_take_next_connect_pref(uint8_t *out_btc_id, uint8_t out_info[20])
{
    bool ok = false;
    portENTER_CRITICAL(&s_ext_mux);
    if (s_next_conn_pref_valid) {
        if (out_btc_id) *out_btc_id = s_next_conn_pref_id;
        if (out_info) memcpy(out_info, s_next_conn_pref_info, 20u);
        s_next_conn_pref_valid = false;
        ok = true;
    }
    portEXIT_CRITICAL(&s_ext_mux);
    return ok;
}

void bt_a2dp_ext_clear_next_connect_pref(void)
{
    portENTER_CRITICAL(&s_ext_mux);
    s_next_conn_pref_valid = false;
    portEXIT_CRITICAL(&s_ext_mux);
}

static bt_a2dp_ext_incoming_br_cb_t s_incoming_br_cb = NULL;

void bt_a2dp_ext_set_incoming_br_cb(bt_a2dp_ext_incoming_br_cb_t cb)
{
    portENTER_CRITICAL(&s_ext_mux);
    s_incoming_br_cb = cb;
    portEXIT_CRITICAL(&s_ext_mux);
}

bool bt_a2dp_ext_on_incoming_br_conn_req(const uint8_t bda[6])
{
    bt_a2dp_ext_incoming_br_cb_t cb;
    portENTER_CRITICAL(&s_ext_mux);
    cb = s_incoming_br_cb;
    portEXIT_CRITICAL(&s_ext_mux);
    if (cb != NULL && bda != NULL) {
        return cb(bda);
    }
    return false;
}
