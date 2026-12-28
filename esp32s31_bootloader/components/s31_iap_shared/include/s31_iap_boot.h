#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Fixed partition geometry matching partitions.csv */
#define S31_BOOT_FLAG_FLASH_OFFSET  0x00E000u
#define S31_BOOT_FLAG_FLASH_SIZE    0x001000u
#define S31_BOOT_FLAG_SLOTS         (S31_BOOT_FLAG_FLASH_SIZE / 4u)

/*
 * NOR Flash 1->0 monotonic journal word states (4-byte aligned):
 *   0xFFFFFFFF -> unused
 *   0xFFFFFF00 -> ARMED (user app cold-booted; if power lost before 3s disarm -> enter IAP)
 *   0xFFFF0000 -> DISARMED (user app ran stably > 3s)
 *   0xFF000000 -> FORCE_IAP_ONCE (explicit one-shot request to enter factory IAP)
 *   0xFF00FF00 -> SKIP_ARM_ONCE (one-shot boot into user app without arming double-plug)
 *   0x00000000 -> CONSUMED
 */
#define S31_BF_UNUSED          0xFFFFFFFFu
#define S31_BF_ARMED           0xFFFFFF00u
#define S31_BF_DISARMED        0xFFFF0000u
#define S31_BF_FORCE_IAP_ONCE  0xFF000000u
#define S31_BF_SKIP_ARM_ONCE   0xFF00FF00u
#define S31_BF_CONSUMED        0x00000000u

/* RTC retain custom cookie (survives esp_restart(), zero flash wear) */
#define S31_RTC_COOKIE_MAGIC   0x53314941u /* "S1IA" */
#define S31_RTC_CMD_ENTER_IAP  0x00000001u
#define S31_RTC_CMD_BOOT_SLOT  0x00000002u

typedef struct {
    uint32_t magic;
    uint32_t magic_inv;
    uint32_t cmd;
    uint32_t arg;
} s31_rtc_boot_cookie_t;

/* Shared helpers (usable in BOTH 2nd-stage bootloader and normal ESP-IDF apps) */
bool s31_rtc_cookie_take(uint32_t *out_cmd, uint32_t *out_arg);
void s31_rtc_cookie_set(uint32_t cmd, uint32_t arg);
void s31_rtc_cookie_clear(void);

#ifdef BOOTLOADER_BUILD
/* Called by custom 2nd-stage bootloader (bootloader_start.c) */
typedef enum {
    S31_BOOT_ACTION_NORMAL = 0,
    S31_BOOT_ACTION_FORCE_FACTORY,
    S31_BOOT_ACTION_FORCE_OTA_SLOT,
} s31_boot_action_t;

s31_boot_action_t s31_boot_decide_action(bool is_cold_boot,
                                         bool has_valid_user_app,
                                         uint32_t *out_slot_index,
                                         const char **out_reason);
#else
/* App-side client helpers (for Factory IAP and User Apps) */
esp_err_t s31_iap_boot_flag_disarm(void);
esp_err_t s31_iap_boot_flag_request_iap_once(void);
esp_err_t s31_iap_boot_flag_set_skip_arm_once(void);
esp_err_t s31_iap_boot_flag_reset_sector(void);

/*
 * User App one-line helper:
 *   - Confirms current OTA partition valid (cancels rollback) after confirm_delay_ms
 *   - Disarms 3s double-plug boot_flag after confirm_delay_ms (default 3000 ms)
 */
esp_err_t s31_iap_client_start(uint32_t confirm_delay_ms);

/*
 * User App helper to reboot straight into Factory USB IAP mode.
 * Writes RTC cookie + persistent boot_flag fallback, then calls esp_restart().
 */
void __attribute__((noreturn)) s31_iap_reboot_to_loader(void);

/*
 * Factory IAP helper to reboot directly into a specific ota_x slot
 * (sets RTC cookie + optional skip_arm_once, then calls esp_restart()).
 */
void __attribute__((noreturn)) s31_iap_reboot_to_slot(uint32_t slot_id, bool skip_arm_once);

/*
 * Reboot directly into ESP32-S31 silicon ROM USBHS/UART Joint Download Mode
 * without shorting GPIO61 (BOOT). Sets LP_SYSTEM_REG_FORCE_DOWNLOAD_BOOT and
 * performs a digital system software reset.
 */
void __attribute__((noreturn)) s31_iap_reboot_to_rom_download(void);
#endif

#ifdef __cplusplus
}
#endif
