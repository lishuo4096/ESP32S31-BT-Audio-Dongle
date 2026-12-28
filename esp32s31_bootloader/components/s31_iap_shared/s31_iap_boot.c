#include "s31_iap_boot.h"
#include <string.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "bootloader_common.h"

#ifdef BOOTLOADER_BUILD
#include "bootloader_flash_priv.h"
#else
#include "esp_partition.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "soc/soc.h"
#include "soc/lp_system_reg.h"
#include "esp32s31/rom/rtc.h"
#endif

#ifndef BOOTLOADER_BUILD
static const char *TAG = "s31_boot";
#endif

/* ---------------- RTC Retain Memory Cookie ---------------- */

static s31_rtc_boot_cookie_t *get_rtc_cookie_ptr(void)
{
#if defined(CONFIG_BOOTLOADER_RESERVE_RTC_MEM) && defined(CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC)
    rtc_retain_mem_t *mem = bootloader_common_get_rtc_retain_mem();
    if (mem && sizeof(mem->custom) >= sizeof(s31_rtc_boot_cookie_t)) {
        return (s31_rtc_boot_cookie_t *)(void *)mem->custom;
    }
#endif
    return NULL;
}

bool s31_rtc_cookie_take(uint32_t *out_cmd, uint32_t *out_arg)
{
    s31_rtc_boot_cookie_t *c = get_rtc_cookie_ptr();
    if (!c) {
        return false;
    }
    if (c->magic == S31_RTC_COOKIE_MAGIC && c->magic_inv == ~S31_RTC_COOKIE_MAGIC) {
        if (out_cmd) {
            *out_cmd = c->cmd;
        }
        if (out_arg) {
            *out_arg = c->arg;
        }
        c->magic = 0;
        c->magic_inv = 0;
        c->cmd = 0;
        c->arg = 0;
        return true;
    }
    return false;
}

void s31_rtc_cookie_set(uint32_t cmd, uint32_t arg)
{
    s31_rtc_boot_cookie_t *c = get_rtc_cookie_ptr();
    if (!c) {
        return;
    }
    c->cmd = cmd;
    c->arg = arg;
    c->magic = S31_RTC_COOKIE_MAGIC;
    c->magic_inv = ~S31_RTC_COOKIE_MAGIC;
}

void s31_rtc_cookie_clear(void)
{
    s31_rtc_boot_cookie_t *c = get_rtc_cookie_ptr();
    if (!c) {
        return;
    }
    c->magic = 0;
    c->magic_inv = 0;
    c->cmd = 0;
    c->arg = 0;
}

/* ---------------- Boot Flag 4 KB Bit-Journal ---------------- */

#ifdef BOOTLOADER_BUILD

static bool bf_find_last(uint32_t *out_idx, uint32_t *out_val)
{
    uint32_t buf[64];
    int32_t last_idx = -1;
    uint32_t last_val = S31_BF_UNUSED;

    for (uint32_t base = 0; base < S31_BOOT_FLAG_SLOTS; base += 64) {
        if (bootloader_flash_read(S31_BOOT_FLAG_FLASH_OFFSET + base * 4u, buf, sizeof(buf), false) != ESP_OK) {
            return false;
        }
        for (uint32_t i = 0; i < 64; i++) {
            if (buf[i] != S31_BF_UNUSED) {
                last_idx = (int32_t)(base + i);
                last_val = buf[i];
            } else {
                *out_idx = (uint32_t)(last_idx < 0 ? 0 : last_idx);
                *out_val = last_val;
                return (last_idx >= 0);
            }
        }
    }
    *out_idx = S31_BOOT_FLAG_SLOTS - 1u;
    *out_val = last_val;
    return (last_idx >= 0);
}

static esp_err_t bf_write_word(uint32_t idx, uint32_t val)
{
    uint32_t w = val;
    return bootloader_flash_write(S31_BOOT_FLAG_FLASH_OFFSET + idx * 4u, &w, sizeof(w), false);
}

static esp_err_t bf_append_word(uint32_t next_idx, uint32_t val)
{
    if (next_idx >= S31_BOOT_FLAG_SLOTS) {
        esp_err_t err = bootloader_flash_erase_sector(S31_BOOT_FLAG_FLASH_OFFSET / FLASH_SECTOR_SIZE);
        if (err != ESP_OK) {
            return err;
        }
        next_idx = 0;
    }
    return bf_write_word(next_idx, val);
}

s31_boot_action_t s31_boot_decide_action(bool is_cold_boot,
                                         bool has_valid_user_app,
                                         uint32_t *out_slot_index,
                                         const char **out_reason)
{
    /* 1. Highest priority: RTC retain cookie from soft reset */
    uint32_t rtc_cmd = 0, rtc_arg = 0;
    if (s31_rtc_cookie_take(&rtc_cmd, &rtc_arg)) {
        if (rtc_cmd == S31_RTC_CMD_ENTER_IAP) {
            if (out_reason) *out_reason = "RTC cookie ENTER_IAP";
            return S31_BOOT_ACTION_FORCE_FACTORY;
        }
        if (rtc_cmd == S31_RTC_CMD_BOOT_SLOT) {
            if (out_slot_index) *out_slot_index = rtc_arg;
            if (out_reason) *out_reason = "RTC cookie BOOT_SLOT";
            return S31_BOOT_ACTION_FORCE_OTA_SLOT;
        }
    }

    /* 2. Check persistent 4 KB boot_flag journal */
    uint32_t last_idx = 0, last_val = S31_BF_UNUSED;
    bool has_entry = bf_find_last(&last_idx, &last_val);

    if (has_entry) {
        if (last_val == S31_BF_FORCE_IAP_ONCE) {
            (void)bf_write_word(last_idx, S31_BF_CONSUMED);
            if (out_reason) *out_reason = "boot_flag FORCE_IAP_ONCE";
            return S31_BOOT_ACTION_FORCE_FACTORY;
        }
        if (last_val == S31_BF_SKIP_ARM_ONCE) {
            (void)bf_write_word(last_idx, S31_BF_CONSUMED);
            if (out_reason) *out_reason = "boot_flag SKIP_ARM_ONCE";
            return S31_BOOT_ACTION_NORMAL;
        }
        if (last_val == S31_BF_ARMED) {
            /* Previous boot never reached 3s disarm (double power-cycle or early crash) */
            (void)bf_write_word(last_idx, S31_BF_CONSUMED);
            if (out_reason) *out_reason = "Double-plug / early-reset detected";
            return S31_BOOT_ACTION_FORCE_FACTORY;
        }
    }

    /* 3. If no valid user app exists, stay in factory IAP without arming */
    if (!has_valid_user_app) {
        if (out_reason) *out_reason = "No valid user OTA app";
        return S31_BOOT_ACTION_FORCE_FACTORY;
    }

    /* 4. Normal zero-delay boot into user app: arm double-plug guard on cold boot */
    if (is_cold_boot) {
        uint32_t next_idx = has_entry ? (last_idx + 1u) : 0u;
        (void)bf_append_word(next_idx, S31_BF_ARMED);
    }

    if (out_reason) *out_reason = "Normal OTA boot";
    return S31_BOOT_ACTION_NORMAL;
}

#else /* !BOOTLOADER_BUILD */

static const esp_partition_t *bf_get_partition(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "boot_flag");
}

static bool bf_app_find_last(const esp_partition_t *part, uint32_t *out_idx, uint32_t *out_val)
{
    uint32_t buf[64];
    int32_t last_idx = -1;
    uint32_t last_val = S31_BF_UNUSED;
    uint32_t total = part->size / 4u;

    for (uint32_t base = 0; base < total; base += 64) {
        if (esp_partition_read(part, base * 4u, buf, sizeof(buf)) != ESP_OK) {
            return false;
        }
        for (uint32_t i = 0; i < 64 && (base + i) < total; i++) {
            if (buf[i] != S31_BF_UNUSED) {
                last_idx = (int32_t)(base + i);
                last_val = buf[i];
            } else {
                *out_idx = (uint32_t)(last_idx < 0 ? 0 : last_idx);
                *out_val = last_val;
                return (last_idx >= 0);
            }
        }
    }
    *out_idx = total - 1u;
    *out_val = last_val;
    return (last_idx >= 0);
}

static esp_err_t bf_app_append(const esp_partition_t *part, uint32_t next_idx, uint32_t val)
{
    uint32_t total = part->size / 4u;
    if (next_idx >= total) {
        esp_err_t err = esp_partition_erase_range(part, 0, part->size);
        if (err != ESP_OK) {
            return err;
        }
        next_idx = 0;
    }
    return esp_partition_write(part, next_idx * 4u, &val, sizeof(val));
}

esp_err_t s31_iap_boot_flag_disarm(void)
{
    const esp_partition_t *part = bf_get_partition();
    if (!part) {
        return ESP_ERR_NOT_FOUND;
    }
    uint32_t last_idx = 0, last_val = S31_BF_UNUSED;
    if (bf_app_find_last(part, &last_idx, &last_val) && last_val == S31_BF_ARMED) {
        uint32_t disarmed = S31_BF_DISARMED;
        esp_err_t err = esp_partition_write(part, last_idx * 4u, &disarmed, sizeof(disarmed));
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "boot_flag slot %" PRIu32 " disarmed (stable boot confirmed)", last_idx);
        }
        return err;
    }
    return ESP_OK;
}

esp_err_t s31_iap_boot_flag_request_iap_once(void)
{
    const esp_partition_t *part = bf_get_partition();
    if (!part) {
        return ESP_ERR_NOT_FOUND;
    }
    uint32_t last_idx = 0, last_val = S31_BF_UNUSED;
    bool has_entry = bf_app_find_last(part, &last_idx, &last_val);
    if (has_entry && (last_val == S31_BF_ARMED || last_val == S31_BF_DISARMED)) {
        /* Can transition 1->0 in-place: 0xFFFFFF00 / 0xFFFF0000 -> 0xFF000000 */
        uint32_t req = S31_BF_FORCE_IAP_ONCE;
        return esp_partition_write(part, last_idx * 4u, &req, sizeof(req));
    }
    return bf_app_append(part, has_entry ? (last_idx + 1u) : 0u, S31_BF_FORCE_IAP_ONCE);
}

esp_err_t s31_iap_boot_flag_set_skip_arm_once(void)
{
    const esp_partition_t *part = bf_get_partition();
    if (!part) {
        return ESP_ERR_NOT_FOUND;
    }
    uint32_t last_idx = 0, last_val = S31_BF_UNUSED;
    bool has_entry = bf_app_find_last(part, &last_idx, &last_val);
    return bf_app_append(part, has_entry ? (last_idx + 1u) : 0u, S31_BF_SKIP_ARM_ONCE);
}

esp_err_t s31_iap_boot_flag_reset_sector(void)
{
    const esp_partition_t *part = bf_get_partition();
    if (!part) {
        return ESP_ERR_NOT_FOUND;
    }
    return esp_partition_erase_range(part, 0, part->size);
}

static void s31_confirm_timer_cb(void *arg)
{
    (void)arg;
    (void)s31_iap_boot_flag_disarm();

    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK) {
        if (state == ESP_OTA_IMG_PENDING_VERIFY) {
            esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
            ESP_LOGI(TAG, "OTA image confirmed valid (rollback cancelled): %s", esp_err_to_name(err));
        }
    }
}

esp_err_t s31_iap_client_start(uint32_t confirm_delay_ms)
{
    static esp_timer_handle_t s_timer = NULL;
    if (s_timer) {
        return ESP_OK;
    }
    if (confirm_delay_ms == 0) {
        s31_confirm_timer_cb(NULL);
        return ESP_OK;
    }
    const esp_timer_create_args_t args = {
        .callback = &s31_confirm_timer_cb,
        .name = "s31_confirm",
    };
    esp_err_t err = esp_timer_create(&args, &s_timer);
    if (err != ESP_OK) {
        return err;
    }
    return esp_timer_start_once(s_timer, (uint64_t)confirm_delay_ms * 1000ULL);
}

void __attribute__((noreturn)) s31_iap_reboot_to_loader(void)
{
    s31_rtc_cookie_set(S31_RTC_CMD_ENTER_IAP, 0);
    (void)s31_iap_boot_flag_request_iap_once();
    esp_restart();
}

void __attribute__((noreturn)) s31_iap_reboot_to_slot(uint32_t slot_id, bool skip_arm_once)
{
    if (skip_arm_once) {
        (void)s31_iap_boot_flag_set_skip_arm_once();
    }
    s31_rtc_cookie_set(S31_RTC_CMD_BOOT_SLOT, slot_id);
    esp_restart();
}

void __attribute__((noreturn)) s31_iap_reboot_to_rom_download(void)
{
    s31_rtc_cookie_clear();
    /* Force ESP32-S31 ROM Joint Download Boot (USBHS + UART0) across reset */
    REG_SET_BIT(LP_SYSTEM_REG_SYS_CTRL_REG, LP_SYSTEM_REG_FORCE_DOWNLOAD_BOOT);
    /* Reset digital core cleanly so USB OTG HS is re-initialized by ROM */
    software_reset();
    while (1) {
        esp_restart();
    }
}

#endif /* BOOTLOADER_BUILD */
