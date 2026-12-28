#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "s31_iap_proto.h"
#include "s31_iap_boot.h"
#include "status_led.h"
#include "slot_manager.h"
#include "tf_firmware.h"
#include "iap_protocol.h"
#include "cdc_console.h"
#include "usb_composite.h"

static const char *TAG = "s31_iap";

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Ensure any stale boot_flag armed state is cleared while residing in Factory IAP */
    (void)s31_iap_boot_flag_disarm();

    (void)status_led_init();
    slot_mgr_init();
    iap_proto_init();
    cdc_console_init();

    /* Initialize TF card (4-bit SDMMC 3.3V) or internal storage FAT fallback BEFORE USB starts */
    (void)tf_fw_init();

    vTaskDelay(pdMS_TO_TICKS(400));
    status_led_set_state(S31_LED_WAIT_USB);

    ESP_ERROR_CHECK(usb_composite_init());

    ESP_LOGI(TAG, "ESP32-S31 USB IAP Bootloader v%u.%u.%u ready (slots=%u, storage=%s)",
             S31_IAP_FW_VER_MAJOR, S31_IAP_FW_VER_MINOR, S31_IAP_FW_VER_PATCH,
             (unsigned)slot_mgr_get_user_slot_count(),
             tf_fw_backend_name());
}
