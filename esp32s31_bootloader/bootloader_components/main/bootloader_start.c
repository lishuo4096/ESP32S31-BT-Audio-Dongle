/*
 * ESP32-S31 Custom 2nd-Stage Bootloader (Thin Wrapper over ESP-IDF v6.1.1)
 *
 * Adds zero-delay User App boot with 4-layer anti-brick protection for the
 * buttonless ESP32S31_USB_DONGLE:
 *   1. RTC retain memory cookie (soft reboot from User App -> Factory IAP)
 *   2. 4 KB NOR Flash bit-journal boot_flag (3s double power-cycle -> Factory IAP)
 *   3. Native ESP-IDF OTA rollback (unverified/crashing app falls back)
 *   4. Hardware ROM USBHS Joint Download Boot via R1 (GPIO61=0)
 */
#include <stdbool.h>
#include <stdint.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_rom_caps.h"
#include "bootloader_init.h"
#include "bootloader_utility.h"
#include "bootloader_common.h"
#include "esp_image_format.h"
#include "s31_iap_boot.h"

ESP_LOG_ATTR_TAG(TAG, "s31_boot2");

static int select_partition_number(bootloader_state_t *bs);
static int selected_boot_partition(const bootloader_state_t *bs);

static bool is_partition_image_valid(const esp_partition_pos_t *pos)
{
    if (!pos || pos->offset == 0 || pos->size == 0) {
        return false;
    }
    esp_image_metadata_t meta = {0};
    return (esp_image_verify(ESP_IMAGE_VERIFY_SILENT, pos, &meta) == ESP_OK);
}

void __attribute__((noreturn)) call_start_cpu0(void)
{
    if (bootloader_init() != ESP_OK) {
        bootloader_reset();
    }

#ifdef CONFIG_BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP
    bootloader_utility_load_boot_image_from_deep_sleep();
#endif

    bootloader_state_t bs = {0};
    int boot_index = select_partition_number(&bs);
    if (boot_index == INVALID_INDEX) {
        bootloader_reset();
    }

#if CONFIG_SECURE_ENABLE_TEE
    bootloader_utility_load_tee_image(&bs);
#endif

    bootloader_utility_load_boot_image(&bs, boot_index);
}

static int select_partition_number(bootloader_state_t *bs)
{
    if (!bootloader_utility_load_partition_table(bs)) {
        ESP_LOGE(TAG, "load partition table error!");
        return INVALID_INDEX;
    }
    return selected_boot_partition(bs);
}

static int selected_boot_partition(const bootloader_state_t *bs)
{
    int default_index = bootloader_utility_get_selected_boot_partition(bs);
    if (default_index == INVALID_INDEX) {
        return default_index;
    }

    soc_reset_reason_t rst = esp_rom_get_reset_reason(0);
    if (rst == RESET_REASON_CORE_DEEP_SLEEP) {
        return default_index;
    }

    /* Check if the default selected OTA partition is actually a valid user app */
    bool default_is_valid_ota = false;
    if (default_index >= 0 && default_index < (int)bs->app_count) {
        default_is_valid_ota = is_partition_image_valid(&bs->ota[default_index]);
    }

    bool is_cold_boot = (rst == RESET_REASON_CHIP_POWER_ON || rst == RESET_REASON_SYS_BROWN_OUT);
    uint32_t forced_slot = 0;
    const char *reason = "";
    s31_boot_action_t action = s31_boot_decide_action(is_cold_boot, default_is_valid_ota, &forced_slot, &reason);

    ESP_LOGI(TAG, "rst=0x%x default=%d valid_ota=%d action=%d (%s)",
             (unsigned)rst, default_index, default_is_valid_ota ? 1 : 0, (int)action, reason);

    if (action == S31_BOOT_ACTION_FORCE_FACTORY) {
        if (bs->factory.offset != 0) {
            return FACTORY_INDEX;
        }
        ESP_LOGW(TAG, "Factory partition missing, falling back to default %d", default_index);
        return default_index;
    }

    if (action == S31_BOOT_ACTION_FORCE_OTA_SLOT) {
        if (forced_slot < bs->app_count && is_partition_image_valid(&bs->ota[forced_slot])) {
            return (int)forced_slot;
        }
        ESP_LOGW(TAG, "Requested OTA slot %" PRIu32 " invalid, entering factory IAP", forced_slot);
        return (bs->factory.offset != 0) ? FACTORY_INDEX : default_index;
    }

    /* Normal zero-delay boot: if default OTA partition is corrupt/empty, enter factory IAP */
    if (default_index >= 0 && !default_is_valid_ota && bs->factory.offset != 0) {
        ESP_LOGW(TAG, "Selected OTA slot %d invalid, entering factory IAP", default_index);
        return FACTORY_INDEX;
    }

    return default_index;
}

#if CONFIG_LIBC_NEWLIB
struct _reent *__getreent(void)
{
    return _GLOBAL_REENT;
}
#endif
