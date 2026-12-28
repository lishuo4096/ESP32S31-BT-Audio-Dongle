#include "iap_protocol.h"
#include <string.h>
#include "esp_log.h"
#include "esp_app_desc.h"
#include "esp_flash.h"
#include "esp_psram.h"
#include "slot_manager.h"
#include "tf_firmware.h"
#include "s31_iap_boot.h"

static const char *TAG = "iap_proto";

static iap_deferred_action_t s_pending_action = IAP_ACTION_NONE;
static uint8_t s_pending_slot = 0xFFu;
static bool s_pending_skip_arm = false;
static bool s_double_plug_en = true;

void iap_proto_init(void)
{
    s_pending_action = IAP_ACTION_NONE;
    s_pending_slot = 0xFFu;
    s_pending_skip_arm = false;
}

iap_deferred_action_t iap_proto_take_deferred_action(uint8_t *out_slot_id, bool *out_skip_arm)
{
    iap_deferred_action_t act = s_pending_action;
    if (act != IAP_ACTION_NONE) {
        if (out_slot_id) *out_slot_id = s_pending_slot;
        if (out_skip_arm) *out_skip_arm = s_pending_skip_arm;
        s_pending_action = IAP_ACTION_NONE;
        s_pending_slot = 0xFFu;
        s_pending_skip_arm = false;
    }
    return act;
}

static size_t build_reply(uint8_t *out_buf,
                          uint8_t op,
                          uint8_t seq,
                          s31_iap_status_t status,
                          uint32_t arg1,
                          uint16_t payload_len)
{
    s31_iap_hdr_t hdr = {
        .magic = { S31_IAP_MAGIC0, S31_IAP_MAGIC1 },
        .op = (uint8_t)(op | 0x80u),
        .seq = seq,
        .arg0 = (uint32_t)status,
        .arg1 = arg1,
        .len = payload_len,
        .hdr_flags = 0,
    };
    memcpy(out_buf, &hdr, sizeof(hdr));
    return S31_IAP_HDR_SIZE + payload_len;
}

size_t iap_proto_handle_frame(const uint8_t *in_buf,
                              size_t in_len,
                              uint8_t *out_buf,
                              size_t out_cap)
{
    if (!in_buf || !out_buf || out_cap < S31_IAP_HDR_SIZE) {
        return 0;
    }
    if (in_len < S31_IAP_HDR_SIZE) {
        return build_reply(out_buf, 0, 0, S31_ST_BAD_REQUEST, 0, 0);
    }

    s31_iap_hdr_t req;
    memcpy(&req, in_buf, sizeof(req));
    if (req.magic[0] != S31_IAP_MAGIC0 || req.magic[1] != S31_IAP_MAGIC1) {
        return build_reply(out_buf, req.op, req.seq, S31_ST_BAD_REQUEST, 0, 0);
    }
    if (req.len > S31_IAP_MAX_PAYLOAD || (size_t)S31_IAP_HDR_SIZE + req.len > in_len) {
        return build_reply(out_buf, req.op, req.seq, S31_ST_RANGE, 0, 0);
    }

    const uint8_t *payload = in_buf + S31_IAP_HDR_SIZE;
    uint8_t *out_payload = out_buf + S31_IAP_HDR_SIZE;
    size_t max_out_payload = out_cap - S31_IAP_HDR_SIZE;

    switch (req.op) {
    case S31_OP_INFO: {
        s31_iap_info_t info;
        memset(&info, 0, sizeof(info));
        info.proto_ver = S31_IAP_PROTO_VER;
        info.run_mode = S31_MODE_FACTORY_IAP;
        info.active_slot = slot_mgr_get_active_boot_slot();
        info.running_slot = slot_mgr_get_running_slot();
        info.slot_count = slot_mgr_get_user_slot_count();
        info.sd_present = tf_fw_is_sd_present() ? 1u : 0u;
        info.msc_mounted = tf_fw_is_msc_usb_owner() ? 1u : 0u;
        info.double_plug_en = s_double_plug_en ? 1u : 0u;
        info.fw_version = S31_IAP_FW_VER_U32;

        uint32_t flash_sz = 0;
        (void)esp_flash_get_size(NULL, &flash_sz);
        info.flash_size = flash_sz;
#if CONFIG_SPIRAM
        info.psram_size = (uint32_t)esp_psram_get_size();
#else
        info.psram_size = 0;
#endif
        slot_xfer_status_t xfer;
        slot_mgr_get_xfer_status(&xfer);
        info.rx_received = xfer.received;
        info.rx_total = xfer.total;
        info.updating_slot = xfer.target_slot;

        strncpy(info.chip_name, "ESP32-S31", sizeof(info.chip_name) - 1u);
        const esp_app_desc_t *desc = esp_app_get_description();
        if (desc) {
            strncpy(info.app_name, desc->project_name, sizeof(info.app_name) - 1u);
            strncpy(info.app_ver, desc->version, sizeof(info.app_ver) - 1u);
        }
        memcpy(out_payload, &info, sizeof(info));
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, sizeof(info), sizeof(info));
    }

    case S31_OP_SLOT_LIST: {
        size_t max_slots = max_out_payload / sizeof(s31_iap_slot_info_t);
        if (max_slots > S31_IAP_MAX_SLOTS) {
            max_slots = S31_IAP_MAX_SLOTS;
        }
        s31_iap_slot_info_t *list = (s31_iap_slot_info_t *)out_payload;
        size_t n = slot_mgr_list(list, max_slots);
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, (uint32_t)n, (uint16_t)(n * sizeof(s31_iap_slot_info_t)));
    }

    case S31_OP_BEGIN: {
        uint8_t slot_id = (uint8_t)(req.arg0 & 0xFFu);
        uint32_t image_len = req.arg1;
        uint32_t crc32 = 0;
        bool has_sha = false;
        s31_iap_begin_req_t br;
        memset(&br, 0, sizeof(br));
        if (req.len >= sizeof(s31_iap_begin_req_t)) {
            memcpy(&br, payload, sizeof(br));
            crc32 = br.crc32;
            has_sha = (br.has_sha256 != 0);
        } else if (req.len >= 4u) {
            memcpy(&crc32, payload, 4u);
        }
        s31_iap_status_t st = slot_mgr_begin(slot_id, image_len, crc32, has_sha, has_sha ? br.sha256 : NULL);
        return build_reply(out_buf, req.op, req.seq, st, 0, 0);
    }

    case S31_OP_WRITE: {
        uint32_t received = 0;
        s31_iap_status_t st = slot_mgr_write(req.arg0, payload, req.len, &received);
        return build_reply(out_buf, req.op, req.seq, st, received, 0);
    }

    case S31_OP_COMMIT: {
        bool set_boot = (req.arg0 != 0u);
        s31_iap_status_t st = slot_mgr_commit(set_boot);
        return build_reply(out_buf, req.op, req.seq, st, slot_mgr_get_active_boot_slot(), 0);
    }

    case S31_OP_SELECT_SLOT: {
        uint8_t slot_id = (uint8_t)(req.arg0 & 0xFFu);
        s31_iap_status_t st = slot_mgr_select_boot(slot_id);
        return build_reply(out_buf, req.op, req.seq, st, slot_mgr_get_active_boot_slot(), 0);
    }

    case S31_OP_ERASE_SLOT: {
        uint8_t slot_id = (uint8_t)(req.arg0 & 0xFFu);
        s31_iap_status_t st = slot_mgr_erase_slot(slot_id);
        return build_reply(out_buf, req.op, req.seq, st, slot_mgr_get_active_boot_slot(), 0);
    }

    case S31_OP_RUN: {
        uint8_t target = (uint8_t)(req.arg0 & 0xFFu);
        if (target == 0xFFu) {
            target = slot_mgr_get_active_boot_slot();
        }
        if (target == 0xFFu || !slot_mgr_is_slot_bootable(target)) {
            return build_reply(out_buf, req.op, req.seq, S31_ST_INVALID_IMAGE, target, 0);
        }
        /* arg1 bit 0: skip_arm_once (for unmodified 3rd-party IDF apps) */
        s_pending_action = IAP_ACTION_REBOOT_SLOT;
        s_pending_slot = target;
        s_pending_skip_arm = ((req.arg1 & 1u) != 0u) || (!s_double_plug_en);
        ESP_LOGI(TAG, "Scheduled reboot into ota_%u (skip_arm=%d)", (unsigned)target, s_pending_skip_arm ? 1 : 0);
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, target, 0);
    }

    case S31_OP_LOADER:
        /* Already inside Factory IAP */
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, S31_MODE_FACTORY_IAP, 0);

    case S31_OP_ECHO: {
        uint16_t n = req.len;
        if (n > max_out_payload) {
            return build_reply(out_buf, req.op, req.seq, S31_ST_RANGE, 0, 0);
        }
        memcpy(out_payload, payload, n);
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, n, n);
    }

    case S31_OP_CONFIG: {
        /* arg0 == 0: query; arg0 == 1: set double_plug_en = (arg1 != 0) */
        if (req.arg0 == 1u) {
            s_double_plug_en = (req.arg1 != 0u);
        }
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, s_double_plug_en ? 1u : 0u, 0);
    }

    case S31_OP_ROM_DL: {
        s_pending_action = IAP_ACTION_REBOOT_ROM_DL;
        ESP_LOGI(TAG, "Scheduled reboot into ESP32-S31 ROM USBHS Download Mode");
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, 0, 0);
    }

    case S31_OP_TF_LIST: {
        size_t max_entries = max_out_payload / sizeof(s31_iap_tf_entry_t);
        if (max_entries > 32u) {
            max_entries = 32u;
        }
        size_t count = 0;
        s31_iap_status_t st = tf_fw_list_bins((s31_iap_tf_entry_t *)out_payload, max_entries, &count);
        if (st != S31_ST_OK) {
            return build_reply(out_buf, req.op, req.seq, st, 0, 0);
        }
        return build_reply(out_buf, req.op, req.seq, S31_ST_OK, (uint32_t)count, (uint16_t)(count * sizeof(s31_iap_tf_entry_t)));
    }

    case S31_OP_TF_FLASH: {
        if (req.len == 0 || req.len >= 128u) {
            return build_reply(out_buf, req.op, req.seq, S31_ST_BAD_REQUEST, 0, 0);
        }
        char fname[128];
        memcpy(fname, payload, req.len);
        fname[req.len] = '\0';
        uint8_t slot_id = (uint8_t)(req.arg0 & 0xFFu);
        bool set_boot = (req.arg1 != 0u);
        s31_iap_status_t st = tf_fw_flash_file(fname, slot_id, set_boot);
        return build_reply(out_buf, req.op, req.seq, st, slot_id, 0);
    }

    case S31_OP_MSC_CTRL: {
        bool to_usb = (req.arg0 != 0u);
        s31_iap_status_t st = tf_fw_set_msc_usb(to_usb);
        return build_reply(out_buf, req.op, req.seq, st, tf_fw_is_msc_usb_owner() ? 1u : 0u, 0);
    }

    default:
        return build_reply(out_buf, req.op, req.seq, S31_ST_BAD_REQUEST, 0, 0);
    }
}
