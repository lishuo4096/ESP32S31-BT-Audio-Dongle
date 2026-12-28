/*
 * ESP32-S31 Stock A2DP Sink -> UAC2 Capture Application Entry
 */

#include "audio_backend.h"
#include "audio_decoder_pipeline.h"
#include "audio_dsp.h"
#include "bt_a2dp_sink_app.h"
#include "bt_le_audio_rx.h"
#include "cpu_oc.h"
#include "cpu_prof.h"
#include "rx_console.h"
#include "s31_iap_boot.h"
#include "uac2_device.h"
#include "uac2_iso_probe.h"
#include "uac2_led.h"

#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "app_main";

void app_main(void)
{
    rx_console_capture_init();
    esp_log_level_set("phy", ESP_LOG_DEBUG);
    esp_log_level_set("BTDM_INIT", ESP_LOG_DEBUG);
    esp_log_level_set("BTDM_SLEEP", ESP_LOG_DEBUG);
    esp_log_level_set("BREDR_INIT", ESP_LOG_DEBUG);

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
    ESP_ERROR_CHECK(audio_dsp_init());
    audio_backend_register(audio_backend_stub_get_ops());
    ESP_ERROR_CHECK(audio_backend_init());
    ESP_ERROR_CHECK(audio_decoder_pipeline_init());

    ESP_ERROR_CHECK(uac2_device_init());
    ESP_ERROR_CHECK(cpu_prof_init());
    ESP_ERROR_CHECK(rx_console_init());
    ESP_ERROR_CHECK(bt_a2dp_sink_app_init());
    if (bt_le_audio_rx_init() != ESP_OK) {
        ESP_LOGW(TAG, "BLE Audio RX init failed; continuing in Classic A2DP Sink mode");
    }

    ESP_LOGI(TAG, "ESP32-S31 Dual-Mode RX (7-Codec A2DP + BLE Audio LC3/LC3plus) -> UAC2 Capture ready");
}
