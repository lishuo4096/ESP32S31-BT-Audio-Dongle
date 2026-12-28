/*
 * Multi-Codec Classic BT A2DP Sink (LDAC / AAC-LC / SBC) -> UAC2 Capture
 */

#include "bt_a2dp_sink_app.h"
#include "audio_backend_a2dp_rx.h"
#include "audio_decoder_pipeline.h"
#include "bt_a2dp_ldac_ext.h"
#include "bt_le_audio_rx.h"
#include "rx_console.h"
#include "uac2_led.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#if CONFIG_BT_BLE_ENABLED
#include "esp_gap_ble_api.h"
#endif
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "a2dp_sink_app";
static const char s_local_device_name[] = "ESP32S31 USB Dongle RX";

#define NVS_NS_A2DP_RX        "a2dp_rx"
#define NVS_KEY_LAST_BDA      "last_bda"
#define NVS_KEY_AUTO_RECONN   "autoconn"

static portMUX_TYPE s_sink_mux = portMUX_INITIALIZER_UNLOCKED;
static bt_a2dp_sink_status_t s_st = {
    .auto_reconnect = true,
    .active_codec   = RX_CODEC_SBC,
    .sample_rate_hz = 44100u,
    .avrc_vol       = 100u,
};
static volatile bool s_connecting = false;
static volatile bool s_stop_auto_reconn = false;
static uint8_t s_avrc_ct_tl = 0u;

static bool is_bda_nonzero(const uint8_t bda[ESP_BD_ADDR_LEN])
{
    for (int i = 0; i < ESP_BD_ADDR_LEN; i++) {
        if (bda[i] != 0u) return true;
    }
    return false;
}

static void nvs_load_rx_prefs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS_A2DP_RX, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t en = 1u;
    if (nvs_get_u8(h, NVS_KEY_AUTO_RECONN, &en) == ESP_OK) {
        s_st.auto_reconnect = (en != 0u);
    }
    size_t sz = ESP_BD_ADDR_LEN;
    uint8_t bda[ESP_BD_ADDR_LEN] = { 0 };
    if (nvs_get_blob(h, NVS_KEY_LAST_BDA, bda, &sz) == ESP_OK && sz == ESP_BD_ADDR_LEN && is_bda_nonzero(bda)) {
        memcpy(s_st.last_peer_bda, bda, ESP_BD_ADDR_LEN);
        s_st.has_last_peer = true;
    }
    nvs_close(h);
}

static void nvs_save_last_bda(const uint8_t bda[ESP_BD_ADDR_LEN])
{
    if (!is_bda_nonzero(bda)) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(NVS_NS_A2DP_RX, NVS_READWRITE, &h) == ESP_OK) {
        (void)nvs_set_blob(h, NVS_KEY_LAST_BDA, bda, ESP_BD_ADDR_LEN);
        (void)nvs_commit(h);
        nvs_close(h);
    }
    portENTER_CRITICAL(&s_sink_mux);
    memcpy(s_st.last_peer_bda, bda, ESP_BD_ADDR_LEN);
    s_st.has_last_peer = true;
    portEXIT_CRITICAL(&s_sink_mux);
}

static void rx_auto_reconn_task(void *arg)
{
    (void)arg;
    /* Give peer host/phone 1.8s to initiate connection first and let SEPs settle */
    vTaskDelay(pdMS_TO_TICKS(1800));

    for (int attempt = 1; attempt <= 3 && !s_stop_auto_reconn; attempt++) {
        bool do_conn = false;
        esp_bd_addr_t target = { 0 };
        portENTER_CRITICAL(&s_sink_mux);
        if (s_st.auto_reconnect && s_st.has_last_peer && !s_st.connected && !s_connecting) {
            memcpy(target, s_st.last_peer_bda, ESP_BD_ADDR_LEN);
            do_conn = true;
        }
        portEXIT_CRITICAL(&s_sink_mux);

        if (!do_conn) {
            break;
        }

        ESP_LOGI(TAG, "Auto-reconnect attempt %d/3 -> %02X:%02X:%02X:%02X:%02X:%02X",
                 attempt, target[0], target[1], target[2], target[3], target[4], target[5]);
        s_connecting = true;
        esp_err_t err = esp_a2d_sink_connect(target);
        if (err != ESP_OK) {
            s_connecting = false;
            ESP_LOGW(TAG, "Auto-reconnect call failed: %s", esp_err_to_name(err));
        }

        /* Wait up to 6 seconds for connection result before next retry */
        for (int t = 0; t < 60 && !s_stop_auto_reconn; t++) {
            vTaskDelay(pdMS_TO_TICKS(100));
            if (s_st.connected) {
                vTaskDelete(NULL);
                return;
            }
            if (!s_connecting && t >= 25) {
                break;
            }
        }
    }

    vTaskDelete(NULL);
}

static const char *s_conn_state_str[] = { "Disconnected", "Connecting", "Connected", "Disconnecting" };
static const char *s_audio_state_str[] = { "Suspended", "Started" };

static void update_led(void)
{
    if (s_st.connected) {
        if (s_st.active_codec == RX_CODEC_LDAC || s_st.active_codec == RX_CODEC_LHDCV5) {
            uac2_led_set_state(UAC2_LED_BT_LDAC);
        } else if (s_st.active_codec == RX_CODEC_AAC ||
                   s_st.active_codec == RX_CODEC_APTX_HD ||
                   s_st.active_codec == RX_CODEC_APTX ||
                   s_st.active_codec == RX_CODEC_APTX_LL) {
            uac2_led_set_state(UAC2_LED_BT_AAC);
        } else {
            uac2_led_set_state(UAC2_LED_BT_SBC);
        }
    } else if (s_st.discoverable) {
        uac2_led_set_state(UAC2_LED_BT_SCANNING);
    } else {
        uac2_led_set_state(UAC2_LED_BT_IDLE);
    }
}

static void bt_app_dev_cb(esp_bt_dev_cb_event_t event, esp_bt_dev_cb_param_t *param)
{
    if (event == ESP_BT_DEV_NAME_RES_EVT) {
        if (param->name_res.status == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Local device name: %s", param->name_res.name);
        } else {
            ESP_LOGW(TAG, "Get local device name failed: %d", param->name_res.status);
        }
    }
}

static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Authentication success: %s (%02x:%02x:%02x:%02x:%02x:%02x)",
                     param->auth_cmpl.device_name,
                     param->auth_cmpl.bda[0], param->auth_cmpl.bda[1], param->auth_cmpl.bda[2],
                     param->auth_cmpl.bda[3], param->auth_cmpl.bda[4], param->auth_cmpl.bda[5]);
            portENTER_CRITICAL(&s_sink_mux);
            strlcpy(s_st.peer_name, (const char *)param->auth_cmpl.device_name, sizeof(s_st.peer_name));
            portEXIT_CRITICAL(&s_sink_mux);
        } else {
            ESP_LOGW(TAG, "Authentication failed, stat=%d", (int)param->auth_cmpl.stat);
        }
        break;

    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "SSP confirm num=%06" PRIu32 " -> auto-accept", param->cfm_req.num_val);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;

    case ESP_BT_GAP_KEY_NOTIF_EVT:
        ESP_LOGI(TAG, "SSP passkey notif: %06" PRIu32, param->key_notif.passkey);
        break;

    case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin_code = { '1', '2', '3', '4' };
        ESP_LOGI(TAG, "Legacy PIN req -> reply 1234");
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
        break;
    }

    case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:
        ESP_LOGI(TAG, "ACL connected [%02x:%02x:%02x:%02x:%02x:%02x], status=0x%x",
                 param->acl_conn_cmpl_stat.bda[0], param->acl_conn_cmpl_stat.bda[1],
                 param->acl_conn_cmpl_stat.bda[2], param->acl_conn_cmpl_stat.bda[3],
                 param->acl_conn_cmpl_stat.bda[4], param->acl_conn_cmpl_stat.bda[5],
                 param->acl_conn_cmpl_stat.stat);
        rx_console_record_event("BR ACL CONN %02X:%02X:%02X:%02X:%02X:%02X st=0x%02x",
                                param->acl_conn_cmpl_stat.bda[0], param->acl_conn_cmpl_stat.bda[1],
                                param->acl_conn_cmpl_stat.bda[2], param->acl_conn_cmpl_stat.bda[3],
                                param->acl_conn_cmpl_stat.bda[4], param->acl_conn_cmpl_stat.bda[5],
                                (unsigned)param->acl_conn_cmpl_stat.stat);
        break;

    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT:
        ESP_LOGI(TAG, "ACL disconnected [%02x:%02x:%02x:%02x:%02x:%02x], reason=0x%x",
                 param->acl_disconn_cmpl_stat.bda[0], param->acl_disconn_cmpl_stat.bda[1],
                 param->acl_disconn_cmpl_stat.bda[2], param->acl_disconn_cmpl_stat.bda[3],
                 param->acl_disconn_cmpl_stat.bda[4], param->acl_disconn_cmpl_stat.bda[5],
                 param->acl_disconn_cmpl_stat.reason);
        rx_console_record_event("BR ACL DISC %02X:%02X:%02X:%02X:%02X:%02X reason=0x%02x",
                                param->acl_disconn_cmpl_stat.bda[0], param->acl_disconn_cmpl_stat.bda[1],
                                param->acl_disconn_cmpl_stat.bda[2], param->acl_disconn_cmpl_stat.bda[3],
                                param->acl_disconn_cmpl_stat.bda[4], param->acl_disconn_cmpl_stat.bda[5],
                                (unsigned)param->acl_disconn_cmpl_stat.reason);
        break;

    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(TAG, "GAP mode=%d interval=%.2f ms",
                 param->mode_chg.mode, param->mode_chg.interval * 0.625);
        break;

    default:
        break;
    }
}

static void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_PROF_STATE_EVT:
        ESP_LOGI(TAG, "A2DP PROF STATE: %s",
                 (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) ? "Init Complete" : "Deinit");
        break;

    case ESP_A2D_CONNECTION_STATE_EVT: {
        const uint8_t *bda = param->conn_stat.remote_bda;
        const int st = (param->conn_stat.state <= ESP_A2D_CONNECTION_STATE_DISCONNECTING)
                           ? param->conn_stat.state
                           : 0;
        ESP_LOGI(TAG, "A2DP connection state: %s [%02x:%02x:%02x:%02x:%02x:%02x] rsn=%d",
                 s_conn_state_str[st], bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                 (int)param->conn_stat.disc_rsn);
        if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTING) {
            s_connecting = true;
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            s_connecting = false;
            portENTER_CRITICAL(&s_sink_mux);
            s_st.connected = true;
            s_st.discoverable = false;
            memcpy(s_st.peer_bda, bda, ESP_BD_ADDR_LEN);
            portEXIT_CRITICAL(&s_sink_mux);
            nvs_save_last_bda(bda);
            esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
            rx_console_record_event("A2DP CONN %02X:%02X:%02X:%02X:%02X:%02X",
                                    bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
            update_led();
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            s_connecting = false;
            portENTER_CRITICAL(&s_sink_mux);
            s_st.connected = false;
            s_st.streaming = false;
            s_st.discoverable = true;
            memset(s_st.peer_bda, 0, sizeof(s_st.peer_bda));
            s_st.peer_name[0] = '\0';
            portEXIT_CRITICAL(&s_sink_mux);
            rx_console_record_event("A2DP DISC %02X:%02X:%02X:%02X:%02X:%02X rsn=%d",
                                    bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                                    (int)param->conn_stat.disc_rsn);
            if (!bt_le_audio_rx_is_streaming()) {
                audio_backend_a2dp_rx_set_streaming(false);
                esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
                (void)bt_le_audio_rx_set_adv(true);
            }
            update_led();
        }
        break;
    }

    case ESP_A2D_SEP_REG_STATE_EVT:
        ESP_LOGI(TAG, "A2DP Sink SEP[%u] reg_state=%d",
                 (unsigned)param->a2d_sep_reg_stat.seid,
                 (int)param->a2d_sep_reg_stat.reg_state);
        break;

    case ESP_A2D_AUDIO_STATE_EVT: {
        const int ast = (param->audio_stat.state <= ESP_A2D_AUDIO_STATE_STARTED)
                            ? param->audio_stat.state
                            : 0;
        ESP_LOGI(TAG, "A2DP audio state: %s", s_audio_state_str[ast]);
        const bool started = (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
        portENTER_CRITICAL(&s_sink_mux);
        s_st.streaming = started;
        const uint32_t cur_hz = s_st.sample_rate_hz;
        portEXIT_CRITICAL(&s_sink_mux);
        if (!bt_le_audio_rx_is_streaming()) {
            if (started && cur_hz >= 8000u) {
                audio_backend_a2dp_rx_set_rate(cur_hz);
            }
            audio_backend_a2dp_rx_set_streaming(started);
        }
        if (!started) {
            audio_decoder_pipeline_reset();
        }
        break;
    }

    case ESP_A2D_AUDIO_CFG_EVT: {
        const esp_a2d_mcc_t *mcc = &param->audio_cfg.mcc;
        rx_codec_kind_t codec = RX_CODEC_SBC;
        uint32_t hz = 44100u;
        uint8_t ch = 2u;
        uint8_t bd = 24u;

        if (mcc->type == ESP_A2D_MCT_NON_A2DP) {
            bt_a2dp_vendor_cfg_t vcfg = { 0 };
            if (bt_a2dp_vendor_get_negotiated_cfg(&vcfg)) {
                hz = vcfg.sample_rate_hz ? vcfg.sample_rate_hz : 48000u;
                bd = vcfg.bit_depth ? vcfg.bit_depth : 24u;
                switch (vcfg.vendor_id) {
                case BT_VENDOR_LDAC:
                    codec = RX_CODEC_LDAC;
                    ch = (vcfg.cm_bit == BT_LDAC_CM_MONO) ? 1u : 2u;
                    break;
                case BT_VENDOR_LHDCV5:
                    codec = RX_CODEC_LHDCV5;
                    ch = 2u;
                    break;
                case BT_VENDOR_APTX_HD:
                    codec = RX_CODEC_APTX_HD;
                    ch = 2u;
                    break;
                case BT_VENDOR_APTX:
                    codec = RX_CODEC_APTX;
                    ch = 2u;
                    break;
                case BT_VENDOR_APTX_LL:
                    codec = RX_CODEC_APTX_LL;
                    ch = 2u;
                    break;
                default:
                    ESP_LOGW(TAG, "Unknown vendor codec id=%d", (int)vcfg.vendor_id);
                    break;
                }
                ESP_LOGI(TAG, "%s configured: %lu Hz, %u ch, %u-bit",
                         rx_codec_kind_str(codec), (unsigned long)hz, (unsigned)ch, (unsigned)bd);
            } else {
                ESP_LOGW(TAG, "NON_A2DP config without vendor cfg");
            }
        } else if (mcc->type == ESP_A2D_MCT_M24) {
            const esp_a2d_cie_m24_t *m = &mcc->cie.m24_info;
            codec = RX_CODEC_AAC;
            bd = 16u;
            if (m->samp_freq2 & ESP_A2D_M24_CIE_SF2_48K) hz = 48000u;
            else if (m->samp_freq1 & ESP_A2D_M24_CIE_SF1_44K) hz = 44100u;
            ch = (m->ch == ESP_A2D_M24_CIE_CH_1) ? 1u : 2u;
            ESP_LOGI(TAG, "AAC-LC configured: %lu Hz, ch=%u, obj=0x%02x",
                     (unsigned long)hz, (unsigned)ch, (unsigned)m->obj_type);
        } else if (mcc->type == ESP_A2D_MCT_SBC) {
            const esp_a2d_cie_sbc_t *s = &mcc->cie.sbc_info;
            codec = RX_CODEC_SBC;
            bd = 16u;
            if (s->samp_freq & ESP_A2D_SBC_CIE_SF_48K) hz = 48000u;
            else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_44K) hz = 44100u;
            else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_32K) hz = 32000u;
            else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_16K) hz = 16000u;
            ch = (s->ch_mode == ESP_A2D_SBC_CIE_CH_MODE_MONO) ? 1u : 2u;
            ESP_LOGI(TAG, "SBC configured: %lu Hz, ch_mode=0x%x, bitpool %u..%u",
                     (unsigned long)hz, (unsigned)s->ch_mode,
                     (unsigned)s->min_bitpool, (unsigned)s->max_bitpool);
        } else {
            ESP_LOGW(TAG, "A2DP audio cfg unsupported codec_type=0x%x", mcc->type);
        }

        portENTER_CRITICAL(&s_sink_mux);
        s_st.active_codec = codec;
        s_st.sample_rate_hz = hz;
        portEXIT_CRITICAL(&s_sink_mux);
        if (!bt_le_audio_rx_is_streaming()) {
            audio_backend_a2dp_rx_set_rate(hz);
        }
        (void)audio_decoder_pipeline_configure(codec, hz, ch, bd);
        update_led();
        break;
    }

    default:
        break;
    }
}

static void bt_app_rc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
        portENTER_CRITICAL(&s_sink_mux);
        s_st.avrc_tg_connected = param->conn_stat.connected;
        if (!param->conn_stat.connected) {
            s_st.avrc_vol_ntf_registered = false;
        }
        portEXIT_CRITICAL(&s_sink_mux);
        ESP_LOGI(TAG, "AVRCP TG %s", param->conn_stat.connected ? "connected" : "disconnected");
        break;

    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
        if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            esp_avrc_rn_param_t rn_param;
            memset(&rn_param, 0, sizeof(rn_param));
            portENTER_CRITICAL(&s_sink_mux);
            s_st.avrc_vol_ntf_registered = true;
            rn_param.volume = s_st.avrc_vol & 0x7Fu;
            portEXIT_CRITICAL(&s_sink_mux);
            esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_INTERIM, &rn_param);
            ESP_LOGI(TAG, "AVRCP TG registered RN_VOLUME_CHANGE (interim vol=%u/127)", (unsigned)rn_param.volume);
        }
        break;

    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT: {
        const uint8_t v = param->set_abs_vol.volume & 0x7Fu;
        portENTER_CRITICAL(&s_sink_mux);
        s_st.avrc_vol = v;
        s_st.avrc_vol_rx_count++;
        portEXIT_CRITICAL(&s_sink_mux);
        audio_backend_a2dp_rx_set_bt_volume((uint8_t)(((uint32_t)v * 255u + 63u) / 127u), v == 0u);
        ESP_LOGI(TAG, "AVRCP TG SetAbsoluteVolume <- %u/127", (unsigned)v);
        break;
    }

    default:
        break;
    }
}

static void bt_app_rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        portENTER_CRITICAL(&s_sink_mux);
        s_st.avrc_ct_connected = param->conn_stat.connected;
        portEXIT_CRITICAL(&s_sink_mux);
        ESP_LOGI(TAG, "AVRCP CT %s", param->conn_stat.connected ? "connected" : "disconnected");
        break;

    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
        ESP_LOGI(TAG, "AVRCP CT PT rsp key=0x%02x state=%u",
                 (unsigned)param->psth_rsp.key_code, (unsigned)param->psth_rsp.key_state);
        break;

    default:
        break;
    }
}

static void bt_app_a2d_audio_data_cb(esp_a2d_conn_hdl_t conn_hdl, esp_a2d_audio_buff_t *audio_buf)
{
    (void)conn_hdl;
    if (audio_buf == NULL) {
        return;
    }
    s_st.rx_packets++;
    s_st.rx_bytes += audio_buf->data_len;
    audio_decoder_pipeline_enqueue(audio_buf);
}

static void register_sink_seps(void)
{
    esp_err_t err;
    uint8_t vinfo[20];

    /* SEID 2: Mandatory SBC Sink SEP (register first; max_bitpool=76 supports SBC-XQ) */
    esp_a2d_mcc_t sbc_mcc = { 0 };
    sbc_mcc.type = ESP_A2D_MCT_SBC;
    sbc_mcc.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_48K | ESP_A2D_SBC_CIE_SF_44K;
    sbc_mcc.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO |
                                   ESP_A2D_SBC_CIE_CH_MODE_STEREO |
                                   ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL |
                                   ESP_A2D_SBC_CIE_CH_MODE_MONO;
    sbc_mcc.cie.sbc_info.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_16 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_12 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_8 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_4;
    sbc_mcc.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_8 | ESP_A2D_SBC_CIE_NUM_SUBBANDS_4;
    sbc_mcc.cie.sbc_info.alloc_mthd = ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS | ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR;
    sbc_mcc.cie.sbc_info.min_bitpool = 2;
    sbc_mcc.cie.sbc_info.max_bitpool = 76;
    err = esp_a2d_sink_register_stream_endpoint(2, &sbc_mcc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register SBC Sink SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 0: LDAC Sink SEP (44.1 / 48 / 88.2 / 96 kHz) */
    err = bt_a2dp_ldac_register_snk_sep(0, BT_LDAC_SF_ALL_96K, BT_LDAC_CM_ALL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register LDAC Sink SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 1: AAC-LC Sink SEP (44.1 / 48 kHz, mono/stereo, VBR, max 320 kbps) */
    esp_a2d_mcc_t aac_mcc = { 0 };
    aac_mcc.type = ESP_A2D_MCT_M24;
    aac_mcc.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
    aac_mcc.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC | ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC;
    aac_mcc.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
    aac_mcc.cie.m24_info.samp_freq2 = ESP_A2D_M24_CIE_SF2_48K;
    aac_mcc.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_2 | ESP_A2D_M24_CIE_CH_1;
    aac_mcc.cie.m24_info.vbr = ESP_A2D_M24_CIE_VBR_SUPPORT;
    aac_mcc.cie.m24_info.br1 = 0x04; /* 320000 bps = 0x04E200 */
    aac_mcc.cie.m24_info.br2 = 0xE2;
    aac_mcc.cie.m24_info.br3 = 0x00;
    err = esp_a2d_sink_register_stream_endpoint(1, &aac_mcc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register AAC Sink SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 3: LHDC V5 Sink SEP (44.1 / 48 / 96 kHz, 24/16-bit, up to 1000 kbps) */
    bt_a2dp_vendor_build_lhdcv5_info(vinfo, BT_LHDCV5_SF_ALL_96K,
                                     BT_LHDCV5_BITS_24 | BT_LHDCV5_BITS_16,
                                     BT_LHDCV5_MAXBR_1000K);
    err = bt_a2dp_vendor_register_snk_sep(3, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register LHDC-V5 Sink SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 4: aptX HD Sink SEP (44.1 / 48 kHz) */
    bt_a2dp_vendor_build_aptx_hd_info(vinfo, BT_APTX_SF_ALL);
    err = bt_a2dp_vendor_register_snk_sep(4, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register aptX-HD Sink SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 5: aptX Classic Sink SEP (44.1 / 48 kHz, NO RTP) */
    bt_a2dp_vendor_build_aptx_info(vinfo, BT_APTX_SF_ALL);
    err = bt_a2dp_vendor_register_snk_sep(5, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register aptX Sink SEP failed: %s", esp_err_to_name(err));
    }

    /* SEID 6: aptX LL Sink SEP (44.1 / 48 kHz, NO RTP) */
    bt_a2dp_vendor_build_aptx_ll_info(vinfo, BT_APTX_SF_ALL);
    err = bt_a2dp_vendor_register_snk_sep(6, vinfo);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register aptX-LL Sink SEP failed: %s", esp_err_to_name(err));
    }
}

esp_err_t bt_a2dp_sink_app_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    err = esp_bt_controller_init(&bt_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_init failed: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_enable(BTDM) failed: %s", esp_err_to_name(err));
        return err;
    }

    esp_bluedroid_config_t bd_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    /* CRITICAL for Dual-Mode Android LE Audio toggle:
     * Enable BR/EDR Secure Connections (P-256 link keys) so Android can run CTKD
     * over L2CAP Fixed Channel 7 (SMP_BR) during Classic BT pairing and derive the BLE LTK! */
    bd_cfg.sc_en = true;
    err = esp_bluedroid_init_with_cfg(&bd_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_init_with_cfg failed: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_bluedroid_enable();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_enable failed: %s", esp_err_to_name(err));
        return err;
    }

#if CONFIG_BT_BLE_ENABLED
    /* BLE SMP Just-Works (LE Secure Connections + Bonding, IO_CAP=NONE) for LE Audio */
    {
        esp_ble_auth_req_t ble_auth = ESP_LE_AUTH_REQ_SC_BOND;
        esp_ble_io_cap_t ble_iocap = ESP_IO_CAP_NONE;
        uint8_t key_size = 16u;
        uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
        uint8_t rsp_key  = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
        esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &ble_auth, sizeof(ble_auth));
        esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &ble_iocap, sizeof(ble_iocap));
        esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));
        esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(init_key));
        esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(rsp_key));
    }
#endif

    /* Stock official a2dp_sink_stream SSP + PIN setup */
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(uint8_t));

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_FIXED;
    esp_bt_pin_code_t pin_code = { '1', '2', '3', '4' };
    esp_bt_gap_set_pin(pin_type, 4, pin_code);

    esp_bt_gap_set_device_name(s_local_device_name);
    esp_bt_dev_register_callback(bt_app_dev_cb);
    esp_bt_gap_register_callback(bt_app_gap_cb);

    /* Initialize AVRCP CT + TG BEFORE A2DP per ESP-IDF Bluedroid requirement */
    ESP_ERROR_CHECK(esp_avrc_ct_init());
    ESP_ERROR_CHECK(esp_avrc_ct_register_callback(bt_app_rc_ct_cb));
    ESP_ERROR_CHECK(esp_avrc_tg_init());
    ESP_ERROR_CHECK(esp_avrc_tg_register_callback(bt_app_rc_tg_cb));
    {
        esp_avrc_rn_evt_cap_mask_t evt_set = { 0 };
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_VOLUME_CHANGE);
        ESP_ERROR_CHECK(esp_avrc_tg_set_rn_evt_cap(&evt_set));
    }

    esp_a2d_register_callback(&bt_app_a2d_cb);
    ESP_ERROR_CHECK(esp_a2d_sink_register_audio_data_callback(bt_app_a2d_audio_data_cb));
    ESP_ERROR_CHECK(esp_a2d_sink_init());
    register_sink_seps();

    /* Set Classic BT CoD = 0x2C4404 (Audio | Capturing | Rendering | Bit 14 LE Audio 0x004000,
     * Major=Audio/Video 0x04, Minor=Wearable Headset 0x01) — exact match to Omni Audio Station! */
    {
        esp_bt_cod_t cod = {
            .minor   = 0x01u,
            .major   = 0x04u,
            .service = 0x162u, /* (0x2C4404 >> 13) & 0x7FF */
        };
        esp_err_t cerr = esp_bt_gap_set_cod(cod, ESP_BT_INIT_COD);
        ESP_LOGI(TAG, "set_cod(0x2C4404, LE Audio bit14): %s", esp_err_to_name(cerr));
    }

    esp_bt_gap_get_device_name();
    err = esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    ESP_LOGI(TAG, "set_scan_mode(CONNECTABLE, GENERAL_DISCOVERABLE): %s", esp_err_to_name(err));

    const uint8_t *own = esp_bt_dev_get_address();
    if (own) {
        ESP_LOGI(TAG, "Multi-Codec A2DP Sink '%s' ready, own BDA: %02X:%02X:%02X:%02X:%02X:%02X",
                 s_local_device_name, own[0], own[1], own[2], own[3], own[4], own[5]);
    }

    nvs_load_rx_prefs();

    portENTER_CRITICAL(&s_sink_mux);
    s_st.initialized = true;
    s_st.discoverable = (err == ESP_OK);
    portEXIT_CRITICAL(&s_sink_mux);
    update_led();

    if (s_st.auto_reconnect && s_st.has_last_peer) {
        s_stop_auto_reconn = false;
        (void)xTaskCreatePinnedToCore(rx_auto_reconn_task, "rx_reconn", 3072, NULL, 4, NULL, 0);
    }

    return ESP_OK;
}

esp_err_t bt_a2dp_sink_app_set_auto_reconnect(bool enable)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_A2DP_RX, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_AUTO_RECONN, enable ? 1u : 0u);
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    portENTER_CRITICAL(&s_sink_mux);
    s_st.auto_reconnect = enable;
    portEXIT_CRITICAL(&s_sink_mux);
    if (!enable) {
        s_stop_auto_reconn = true;
    }
    return err;
}

esp_err_t bt_a2dp_sink_app_reconnect_last(void)
{
    if (!s_st.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_bd_addr_t target = { 0 };
    portENTER_CRITICAL(&s_sink_mux);
    const bool ok = s_st.has_last_peer && !s_st.connected;
    if (ok) {
        memcpy(target, s_st.last_peer_bda, ESP_BD_ADDR_LEN);
    }
    portEXIT_CRITICAL(&s_sink_mux);
    if (!ok) {
        return s_st.connected ? ESP_ERR_INVALID_STATE : ESP_ERR_NOT_FOUND;
    }
    s_connecting = true;
    esp_err_t err = esp_a2d_sink_connect(target);
    if (err != ESP_OK) {
        s_connecting = false;
    }
    return err;
}

esp_err_t bt_a2dp_sink_app_disconnect(void)
{
    if (!s_st.initialized || !s_st.connected) {
        return ESP_ERR_INVALID_STATE;
    }
    s_stop_auto_reconn = true;
    esp_bd_addr_t peer = { 0 };
    portENTER_CRITICAL(&s_sink_mux);
    memcpy(peer, s_st.peer_bda, ESP_BD_ADDR_LEN);
    portEXIT_CRITICAL(&s_sink_mux);
    return esp_a2d_sink_disconnect(peer);
}

esp_err_t bt_a2dp_sink_app_set_discoverable(bool enable)
{
    if (!s_st.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = esp_bt_gap_set_scan_mode(
        ESP_BT_CONNECTABLE,
        enable ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE);
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_sink_mux);
        s_st.discoverable = enable;
        portEXIT_CRITICAL(&s_sink_mux);
        update_led();
    }
    return err;
}

esp_err_t bt_a2dp_sink_app_set_volume(uint8_t vol_0_127)
{
    if (vol_0_127 > 127u) {
        vol_0_127 = 127u;
    }
    bool reg = false;
    portENTER_CRITICAL(&s_sink_mux);
    s_st.avrc_vol = vol_0_127;
    reg = s_st.avrc_vol_ntf_registered;
    if (reg) {
        s_st.avrc_vol_ntf_registered = false;
    }
    portEXIT_CRITICAL(&s_sink_mux);

    if (!s_st.avrc_tg_connected) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!reg) {
        return ESP_OK;
    }
    esp_avrc_rn_param_t rn_param;
    memset(&rn_param, 0, sizeof(rn_param));
    rn_param.volume = vol_0_127;
    return esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_CHANGED, &rn_param);
}

esp_err_t bt_a2dp_sink_app_send_key(uint8_t pt_cmd)
{
    if (!s_st.avrc_ct_connected) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t tl1 = (uint8_t)(s_avrc_ct_tl++ & 0x0Fu);
    esp_err_t err = esp_avrc_ct_send_passthrough_cmd(tl1, pt_cmd, ESP_AVRC_PT_CMD_STATE_PRESSED);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(30));
    uint8_t tl2 = (uint8_t)(s_avrc_ct_tl++ & 0x0Fu);
    return esp_avrc_ct_send_passthrough_cmd(tl2, pt_cmd, ESP_AVRC_PT_CMD_STATE_RELEASED);
}

void bt_a2dp_sink_app_get_status(bt_a2dp_sink_status_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_sink_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_sink_mux);
}
