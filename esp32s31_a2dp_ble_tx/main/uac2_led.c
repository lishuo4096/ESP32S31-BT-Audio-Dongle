/*
 * On-board Status LED Driver (U5 SK6812MINI-HS on GPIO3, RMT, <= 20% brightness)
 */

#include "uac2_led.h"
#include "cpu_oc.h"
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "uac2_led";

static volatile uac2_led_state_t s_state = UAC2_LED_UNMOUNTED;
static volatile bool    s_usb_mounted = false;
static volatile bool    s_usb_suspended = false;
static volatile int64_t s_idle_since_us = 0;
static led_strip_handle_t s_strip = NULL;

static void led_task(void *arg)
{
    (void)arg;
    uint32_t t = 0;
    bool in_low_power = false;
    const uint8_t max_val = (uint8_t)((255u * UAC2_LED_MAX_PCT) / 100u);
    s_idle_since_us = esp_timer_get_time();

    while (1) {
        const int64_t now = esp_timer_get_time();
        const int64_t idle_ms = (now - s_idle_since_us) / 1000LL;
        /* Enter low power when USB host stops sending SOF (suspended >= 500 ms)
         * or unplugged/dumb power port with no enumeration for >= 6 s. */
        const bool want_lp = (s_state != UAC2_LED_REBOOTING) &&
                             ((s_usb_suspended && idle_ms >= 500LL) ||
                              (!s_usb_mounted && idle_ms >= 6000LL));

        if (want_lp) {
            if (!in_low_power) {
                in_low_power = true;
                if (s_strip) {
                    (void)led_strip_set_pixel(s_strip, 0, 0, 0, 0);
                    (void)led_strip_refresh(s_strip);
                }
                cpu_oc_set_low_power(true);
            }
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        } else if (in_low_power) {
            in_low_power = false;
            cpu_oc_set_low_power(false);
        }
        const uac2_led_state_t st = s_state;
        const float wave = 0.25f + 0.75f * (0.5f - 0.5f * cosf((float)(t % 100u) * (6.2831853f / 100.0f)));
        const float fast = 0.20f + 0.80f * (0.5f - 0.5f * cosf((float)(t % 25u) * (6.2831853f / 25.0f)));
        uint8_t r = 0, g = 0, b = 0;

        switch (st) {
        case UAC2_LED_UNMOUNTED:
            r = (uint8_t)(max_val * 0.85f * wave);
            g = (uint8_t)(max_val * 0.45f * wave);
            break;
        case UAC2_LED_BT_IDLE:
            b = (uint8_t)(max_val * 0.90f * wave);
            g = (uint8_t)(max_val * 0.20f * wave);
            break;
        case UAC2_LED_BT_SCANNING:
            g = (uint8_t)(max_val * 0.75f * fast);
            b = (uint8_t)(max_val * 0.95f * fast);
            break;
        case UAC2_LED_BT_CONNECTING:
            r = (uint8_t)(max_val * 0.35f * fast);
            g = (uint8_t)(max_val * 0.85f * fast);
            b = (uint8_t)(max_val * 0.95f * fast);
            break;
        case UAC2_LED_BT_LDAC:
            g = (uint8_t)(max_val * 0.95f * wave);
            b = (uint8_t)(max_val * 0.20f * wave);
            break;
        case UAC2_LED_BT_AAC:
            r = (uint8_t)(max_val * 0.65f * wave);
            b = (uint8_t)(max_val * 0.95f * wave);
            break;
        case UAC2_LED_BT_SBC:
            r = (uint8_t)(max_val * 0.70f * wave);
            g = (uint8_t)(max_val * 0.85f * wave);
            break;
        case UAC2_LED_ERROR_DROP: {
            const uint32_t ph = t % 40u;
            if (ph < 6u || (ph >= 12u && ph < 18u)) {
                r = max_val;
            }
            break;
        }
        case UAC2_LED_REBOOTING:
        default:
            r = (uint8_t)(max_val * 0.55f);
            b = (uint8_t)(max_val * 0.85f);
            break;
        }

        if (s_strip) {
            (void)led_strip_set_pixel(s_strip, 0, r, g, b);
            (void)led_strip_refresh(s_strip);
        }
        t++;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

esp_err_t uac2_led_init(void)
{
    const led_strip_config_t cfg = {
        .strip_gpio_num = UAC2_LED_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_SK6812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    const led_strip_rmt_config_t rmt = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .mem_block_symbols = 48,
    };
    esp_err_t err = led_strip_new_rmt_device(&cfg, &rmt, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "led_strip init failed (%s), continuing without LED", esp_err_to_name(err));
        return err;
    }

    if (xTaskCreatePinnedToCore(led_task, "uac2_led", 3072, NULL, 2, NULL, 0) != pdPASS) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

void uac2_led_set_state(uac2_led_state_t state)
{
    s_state = state;
}

void uac2_led_notify_usb_bus(bool mounted, bool suspended)
{
    s_usb_mounted   = mounted;
    s_usb_suspended = suspended;
    s_idle_since_us = esp_timer_get_time();
    if (mounted && !suspended) {
        /* Wake CPU immediately in USB resume/mount callback without waiting for LED poll */
        cpu_oc_set_low_power(false);
    }
}
