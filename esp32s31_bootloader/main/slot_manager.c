#include "slot_manager.h"
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_image_format.h"
#include "esp_app_desc.h"
#include "psa/crypto.h"
#include "status_led.h"

static const char *TAG = "slot_mgr";

typedef struct {
    bool                 active;
    uint8_t              slot_id;
    const esp_partition_t *part;
    esp_ota_handle_t     ota_hdl;
    uint32_t             total_len;
    uint32_t             received;
    uint32_t             expected_crc32;
    uint32_t             running_crc32;
    bool                 has_sha256;
    uint8_t              expected_sha256[32];
    psa_hash_operation_t sha_op;
} slot_session_t;

static slot_session_t s_sess;

static const esp_partition_t *find_ota_slot(uint8_t slot_id)
{
    if (slot_id >= 16u) {
        return NULL;
    }
    return esp_partition_find_first(ESP_PARTITION_TYPE_APP,
                                    (esp_partition_subtype_t)(ESP_PARTITION_SUBTYPE_APP_OTA_MIN + slot_id),
                                    NULL);
}

static bool verify_app_partition(const esp_partition_t *part)
{
    if (!part) {
        return false;
    }
    esp_partition_pos_t pos = {
        .offset = part->address,
        .size = part->size,
    };
    esp_image_metadata_t meta = {0};
    return (esp_image_verify(ESP_IMAGE_VERIFY_SILENT, &pos, &meta) == ESP_OK);
}

void slot_mgr_init(void)
{
    memset(&s_sess, 0, sizeof(s_sess));
    s_sess.slot_id = 0xFFu;
    (void)psa_crypto_init();
    ESP_LOGI(TAG, "Slot manager ready: %u user OTA slots", (unsigned)slot_mgr_get_user_slot_count());
}

uint8_t slot_mgr_get_user_slot_count(void)
{
    uint8_t count = 0;
    for (uint8_t i = 0; i < 16u; i++) {
        if (find_ota_slot(i) != NULL) {
            count++;
        }
    }
    return count;
}

uint8_t slot_mgr_get_active_boot_slot(void)
{
    const esp_partition_t *boot = esp_ota_get_boot_partition();
    if (!boot) {
        return 0xFFu;
    }
    if (boot->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN &&
        boot->subtype < ESP_PARTITION_SUBTYPE_APP_OTA_MAX) {
        return (uint8_t)(boot->subtype - ESP_PARTITION_SUBTYPE_APP_OTA_MIN);
    }
    return 0xFFu;
}

uint8_t slot_mgr_get_running_slot(void)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (!run) {
        return 0xFFu;
    }
    if (run->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN &&
        run->subtype < ESP_PARTITION_SUBTYPE_APP_OTA_MAX) {
        return (uint8_t)(run->subtype - ESP_PARTITION_SUBTYPE_APP_OTA_MIN);
    }
    return 0xFFu;
}

static void fill_slot_info(const esp_partition_t *part,
                           uint8_t slot_id,
                           const esp_partition_t *boot_part,
                           const esp_partition_t *run_part,
                           s31_iap_slot_info_t *out)
{
    memset(out, 0, sizeof(*out));
    out->slot_id = slot_id;
    out->subtype = (uint8_t)part->subtype;
    out->offset = part->address;
    out->size = part->size;
    out->ota_state = (uint32_t)ESP_OTA_IMG_UNDEFINED;
    strncpy(out->label, part->label, sizeof(out->label) - 1u);

    if (part->subtype == ESP_PARTITION_SUBTYPE_APP_FACTORY) {
        out->flags |= S31_SLOT_FLAG_FACTORY;
    }
    if (boot_part && boot_part->address == part->address) {
        out->flags |= S31_SLOT_FLAG_BOOT;
    }
    if (run_part && run_part->address == part->address) {
        out->flags |= S31_SLOT_FLAG_RUNNING;
    }

    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    if (esp_ota_get_state_partition(part, &st) == ESP_OK) {
        out->ota_state = (uint32_t)st;
        if (st == ESP_OTA_IMG_PENDING_VERIFY || st == ESP_OTA_IMG_NEW) {
            out->flags |= S31_SLOT_FLAG_PENDING;
        } else if (st == ESP_OTA_IMG_ABORTED || st == ESP_OTA_IMG_INVALID) {
            out->flags |= S31_SLOT_FLAG_ABORTED;
        }
    }

    if (verify_app_partition(part)) {
        out->flags |= S31_SLOT_FLAG_VALID;
        esp_app_desc_t desc;
        if (esp_ota_get_partition_description(part, &desc) == ESP_OK) {
            strncpy(out->project_name, desc.project_name, sizeof(out->project_name) - 1u);
            strncpy(out->version, desc.version, sizeof(out->version) - 1u);
            snprintf(out->date_time, sizeof(out->date_time), "%.11s %.8s", desc.date, desc.time);
            memcpy(out->sha256_prefix, desc.app_elf_sha256, sizeof(out->sha256_prefix));
        }
    }
}

size_t slot_mgr_list(s31_iap_slot_info_t *out_slots, size_t max_slots)
{
    if (!out_slots || max_slots == 0) {
        return 0;
    }
    const esp_partition_t *boot_part = esp_ota_get_boot_partition();
    const esp_partition_t *run_part = esp_ota_get_running_partition();
    size_t count = 0;

    const esp_partition_t *factory = esp_partition_find_first(ESP_PARTITION_TYPE_APP,
                                                              ESP_PARTITION_SUBTYPE_APP_FACTORY,
                                                              NULL);
    if (factory && count < max_slots) {
        fill_slot_info(factory, 0xFEu, boot_part, run_part, &out_slots[count++]);
    }

    for (uint8_t i = 0; i < 16u && count < max_slots; i++) {
        const esp_partition_t *p = find_ota_slot(i);
        if (p) {
            fill_slot_info(p, i, boot_part, run_part, &out_slots[count++]);
        }
    }
    return count;
}

void slot_mgr_get_xfer_status(slot_xfer_status_t *out)
{
    if (!out) {
        return;
    }
    out->updating = s_sess.active;
    out->target_slot = s_sess.active ? s_sess.slot_id : 0xFFu;
    out->received = s_sess.received;
    out->total = s_sess.total_len;
}

void slot_mgr_abort(void)
{
    if (s_sess.active) {
        (void)esp_ota_abort(s_sess.ota_hdl);
        (void)psa_hash_abort(&s_sess.sha_op);
        memset(&s_sess, 0, sizeof(s_sess));
        s_sess.slot_id = 0xFFu;
    }
}

s31_iap_status_t slot_mgr_begin(uint8_t slot_id,
                                uint32_t image_len,
                                uint32_t expected_crc32,
                                bool has_sha256,
                                const uint8_t expected_sha256[32])
{
    if (slot_id == 0xFEu) {
        return S31_ST_PROTECTED;
    }
    const esp_partition_t *part = find_ota_slot(slot_id);
    if (!part) {
        return S31_ST_NO_SLOT;
    }
    if (image_len < 64u || image_len > part->size) {
        return S31_ST_RANGE;
    }

    slot_mgr_abort();

    ESP_LOGI(TAG, "OTA begin: slot=%u (%s @ 0x%06" PRIx32 "), len=%" PRIu32 ", crc=0x%08" PRIx32,
             (unsigned)slot_id, part->label, part->address, image_len, expected_crc32);

    status_led_set_progress(0);
    status_led_set_state(S31_LED_FLASHING);

    esp_ota_handle_t hdl = 0;
    esp_err_t err = esp_ota_begin(part, image_len, &hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        status_led_set_state(S31_LED_IAP_IDLE);
        status_led_flash_once(S31_LED_ERROR, 1500);
        return S31_ST_FLASH;
    }

    s_sess.active = true;
    s_sess.slot_id = slot_id;
    s_sess.part = part;
    s_sess.ota_hdl = hdl;
    s_sess.total_len = image_len;
    s_sess.received = 0;
    s_sess.expected_crc32 = expected_crc32;
    s_sess.running_crc32 = 0u;
    s_sess.has_sha256 = has_sha256;
    if (has_sha256 && expected_sha256) {
        memcpy(s_sess.expected_sha256, expected_sha256, 32u);
    }
    s_sess.sha_op = psa_hash_operation_init();
    (void)psa_hash_setup(&s_sess.sha_op, PSA_ALG_SHA_256);
    return S31_ST_OK;
}

s31_iap_status_t slot_mgr_write(uint32_t offset, const uint8_t *data, size_t len, uint32_t *out_received)
{
    if (!s_sess.active) {
        return S31_ST_STATE;
    }
    if (!data || len == 0 || offset != s_sess.received || len > (s_sess.total_len - s_sess.received)) {
        return S31_ST_RANGE;
    }

    esp_err_t err = esp_ota_write(s_sess.ota_hdl, data, len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_write @ %" PRIu32 " failed: %s", offset, esp_err_to_name(err));
        slot_mgr_abort();
        status_led_set_state(S31_LED_IAP_IDLE);
        status_led_flash_once(S31_LED_ERROR, 1500);
        return S31_ST_FLASH;
    }

    s_sess.running_crc32 = s31_iap_crc32_update(s_sess.running_crc32, data, len);
    (void)psa_hash_update(&s_sess.sha_op, data, len);
    s_sess.received += (uint32_t)len;

    uint8_t pct = (uint8_t)(((uint64_t)s_sess.received * 100ULL) / s_sess.total_len);
    status_led_set_progress(pct);

    if (out_received) {
        *out_received = s_sess.received;
    }
    return S31_ST_OK;
}

s31_iap_status_t slot_mgr_commit(bool set_boot)
{
    if (!s_sess.active || s_sess.received != s_sess.total_len) {
        return S31_ST_STATE;
    }

    uint8_t sha_calc[32] = {0};
    size_t sha_len = 0;
    (void)psa_hash_finish(&s_sess.sha_op, sha_calc, sizeof(sha_calc), &sha_len);
    (void)psa_hash_abort(&s_sess.sha_op);

    const esp_partition_t *part = s_sess.part;
    esp_ota_handle_t hdl = s_sess.ota_hdl;
    uint32_t calc_crc = s_sess.running_crc32;
    uint32_t exp_crc = s_sess.expected_crc32;
    bool check_sha = s_sess.has_sha256;
    uint8_t exp_sha[32];
    memcpy(exp_sha, s_sess.expected_sha256, 32u);

    s_sess.active = false;
    s_sess.slot_id = 0xFFu;

    if (exp_crc != 0u && calc_crc != exp_crc) {
        ESP_LOGE(TAG, "CRC mismatch: calc=0x%08" PRIx32 " expected=0x%08" PRIx32, calc_crc, exp_crc);
        (void)esp_ota_abort(hdl);
        status_led_set_state(S31_LED_IAP_IDLE);
        status_led_flash_once(S31_LED_ERROR, 1500);
        return S31_ST_CRC;
    }
    if (check_sha && memcmp(sha_calc, exp_sha, 32u) != 0) {
        ESP_LOGE(TAG, "SHA-256 mismatch");
        (void)esp_ota_abort(hdl);
        status_led_set_state(S31_LED_IAP_IDLE);
        status_led_flash_once(S31_LED_ERROR, 1500);
        return S31_ST_CRC;
    }

    esp_err_t err = esp_ota_end(hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end verification failed: %s", esp_err_to_name(err));
        status_led_set_state(S31_LED_IAP_IDLE);
        status_led_flash_once(S31_LED_ERROR, 1500);
        return (err == ESP_ERR_OTA_VALIDATE_FAILED) ? S31_ST_INVALID_IMAGE : S31_ST_FLASH;
    }

    if (set_boot) {
        err = esp_ota_set_boot_partition(part);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
            status_led_set_state(S31_LED_IAP_IDLE);
            status_led_flash_once(S31_LED_ERROR, 1500);
            return S31_ST_FLASH;
        }
    }

    ESP_LOGI(TAG, "OTA commit OK: %s (crc=0x%08" PRIx32 ", set_boot=%d)", part->label, calc_crc, set_boot ? 1 : 0);
    status_led_set_state(S31_LED_IAP_IDLE);
    status_led_flash_once(S31_LED_SUCCESS, 1200);
    return S31_ST_OK;
}

s31_iap_status_t slot_mgr_select_boot(uint8_t slot_id)
{
    const esp_partition_t *part = NULL;
    if (slot_id == 0xFEu) {
        part = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    } else {
        part = find_ota_slot(slot_id);
    }
    if (!part) {
        return S31_ST_NO_SLOT;
    }
    if (!verify_app_partition(part)) {
        return S31_ST_INVALID_IMAGE;
    }
    esp_err_t err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_boot_partition(%s) failed: %s", part->label, esp_err_to_name(err));
        return S31_ST_FLASH;
    }
    ESP_LOGI(TAG, "Active boot slot changed to %s", part->label);
    status_led_flash_once(S31_LED_SUCCESS, 800);
    return S31_ST_OK;
}

s31_iap_status_t slot_mgr_erase_slot(uint8_t slot_id)
{
    if (slot_id == 0xFEu) {
        return S31_ST_PROTECTED;
    }
    const esp_partition_t *part = find_ota_slot(slot_id);
    if (!part) {
        return S31_ST_NO_SLOT;
    }
    if (s_sess.active && s_sess.slot_id == slot_id) {
        slot_mgr_abort();
    }

    status_led_set_state(S31_LED_FLASHING);
    esp_err_t err = esp_partition_erase_range(part, 0, part->size);
    status_led_set_state(S31_LED_IAP_IDLE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Erase %s failed: %s", part->label, esp_err_to_name(err));
        status_led_flash_once(S31_LED_ERROR, 1500);
        return S31_ST_FLASH;
    }

    const esp_partition_t *boot = esp_ota_get_boot_partition();
    if (boot && boot->address == part->address) {
        const esp_partition_t *factory = esp_partition_find_first(ESP_PARTITION_TYPE_APP,
                                                                  ESP_PARTITION_SUBTYPE_APP_FACTORY,
                                                                  NULL);
        if (factory) {
            (void)esp_ota_set_boot_partition(factory);
        }
    }
    ESP_LOGI(TAG, "Erased slot %s (%" PRIu32 " bytes)", part->label, part->size);
    status_led_flash_once(S31_LED_SUCCESS, 800);
    return S31_ST_OK;
}

bool slot_mgr_is_slot_bootable(uint8_t slot_id)
{
    const esp_partition_t *part = find_ota_slot(slot_id);
    return verify_app_partition(part);
}
