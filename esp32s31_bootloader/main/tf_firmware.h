#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "s31_iap_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Board hardware: U6 4-bit TF / MicroSD Slot (SDMMC Slot 0 native IO MUX)
 *   CLK=GPIO24, CMD=GPIO25, D0=GPIO20, D1=GPIO21, D2=GPIO22, D3=GPIO23
 *   No CD/WP pins. Supply & pull-ups fixed at 3.3V (DO NOT enable 1.8V UHS-I LDO).
 */
#define S31_SD_PIN_CLK  24
#define S31_SD_PIN_CMD  25
#define S31_SD_PIN_D0   20
#define S31_SD_PIN_D1   21
#define S31_SD_PIN_D2   22
#define S31_SD_PIN_D3   23

#define S31_STORAGE_BASE_PATH  "/fwstore"

esp_err_t tf_fw_init(void);
bool tf_fw_is_sd_present(void);
bool tf_fw_is_msc_usb_owner(void);
const char *tf_fw_backend_name(void);

/* Switch MSC ownership: to_usb=true -> PC U-disk mode; to_usb=false -> MCU local FATFS mode */
s31_iap_status_t tf_fw_set_msc_usb(bool to_usb);

/* Enumerate *.bin files in /fwstore/fw (or /fwstore root) when MCU owns storage */
s31_iap_status_t tf_fw_list_bins(s31_iap_tf_entry_t *entries, size_t max_entries, size_t *out_count);

/* Flash a .bin file from storage into target ota_x slot using PSRAM stream buffer */
s31_iap_status_t tf_fw_flash_file(const char *filename, uint8_t slot_id, bool set_boot);

#ifdef __cplusplus
}
#endif
