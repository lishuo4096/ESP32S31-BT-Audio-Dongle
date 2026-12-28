/*
 * ESP32-S31 USB Dongle A2DP Source (LDAC / AAC / SBC) Application Entry
 */

#include "audio_backend.h"
#include "audio_dsp.h"
#include "bt_a2dp_mgr.h"
#include "bt_le_audio_tx.h"
#include "cpu_oc.h"
#include "cpu_prof.h"
#include "panic_capture.h"
#include "s31_iap_boot.h"
#include "uac2_console.h"
#include "uac2_device.h"
#include "uac2_iso_probe.h"
#include "uac2_led.h"

#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "app_main";

void app_main(void)
{
    /* Capture all boot & runtime ESP_LOG output (including phy / BTDM init) for CDC 'log' CLI */
    uac2_console_capture_init();
    esp_log_level_set("phy", ESP_LOG_DEBUG);
    esp_log_level_set("BTDM_INIT", ESP_LOG_DEBUG);
    esp_log_level_set("BTDM_SLEEP", ESP_LOG_DEBUG);
    esp_log_level_set("bt_a2dp_mgr", ESP_LOG_DEBUG);

    /* Disarm 3s double-plug anti-brick guard & confirm OTA image after 3s */
    ESP_ERROR_CHECK(s31_iap_client_start(3000));

    /* Switch CPLL to 360 MHz BEFORE USB HS & BT PHY init (zero mid-init glitch) */
    ESP_ERROR_CHECK(cpu_oc_init());
    if (cpu_oc_set_freq_mhz(360u) != ESP_OK) {
        ESP_LOGW(TAG, "360 MHz OC lock failed, staying at 320 MHz");
    }

    (void)uac2_led_init();
    uac2_led_set_state(UAC2_LED_UNMOUNTED);

    uac2_iso_probe_reset();
    (void)audio_dsp_init();
    audio_backend_register(audio_backend_stub_get_ops());
    ESP_ERROR_CHECK(audio_backend_init());

    ESP_ERROR_CHECK(uac2_device_init());
    ESP_ERROR_CHECK(cpu_prof_init());
    ESP_ERROR_CHECK(uac2_console_init());

    bt_a2dp_mgr_set_log_cb(uac2_console_log_line);
    ESP_ERROR_CHECK(bt_a2dp_mgr_init());
    bt_le_audio_tx_set_log_cb(uac2_console_log_line);
    if (bt_le_audio_tx_init() != ESP_OK) {
        ESP_LOGW(TAG, "BLE Audio TX init failed; continuing in Classic A2DP mode");
    }

    ESP_LOGI(TAG, "ESP32-S31 USB Dongle Dual-Mode TX (A2DP + BLE Audio LC3/LC3plus + UAC2 + IAP) ready");
}
