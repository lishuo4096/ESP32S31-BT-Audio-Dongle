#include "status_led.h"
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "led_strip.h"

static const char *TAG = "status_led";

static led_strip_handle_t s_strip = NULL;
static volatile s31_led_state_t s_state = S31_LED_BOOT_SWEEP;
static volatile s31_led_state_t s_pulse_state = S31_LED_BOOT_SWEEP;
static volatile TickType_t s_pulse_until = 0;
static volatile uint8_t s_progress = 0;

static uint8_t scale_channel(uint8_t v)
{
    return (uint8_t)(((uint32_t)v * S31_BOARD_LED_MAX_PCT) / 100u);
}

static void led_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_strip) {
        return;
    }
    (void)led_strip_set_pixel(s_strip, 0, scale_channel(r), scale_channel(g), scale_channel(b));
    (void)led_strip_refresh(s_strip);
}

static void hsv_to_rgb(uint16_t h, uint8_t s, uint8_t v, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint16_t region = (h % 360u) / 60u;
    uint16_t rem = (uint16_t)(((h % 60u) * 255u) / 60u);
    uint8_t p = (uint8_t)(((uint32_t)v * (255u - s)) / 255u);
    uint8_t q = (uint8_t)(((uint32_t)v * (255u - (((uint32_t)s * rem) / 255u))) / 255u);
    uint8_t t = (uint8_t)(((uint32_t)v * (255u - (((uint32_t)s * (255u - rem)) / 255u))) / 255u);
    switch (region) {
    case 0:  *r = v; *g = t; *b = p; break;
    case 1:  *r = q; *g = v; *b = p; break;
    case 2:  *r = p; *g = v; *b = t; break;
    case 3:  *r = p; *g = q; *b = v; break;
    case 4:  *r = t; *g = p; *b = v; break;
    default: *r = v; *g = p; *b = q; break;
    }
}

static void status_led_task(void *arg)
{
    (void)arg;
    uint32_t tick = 0;

    while (1) {
        TickType_t now = xTaskGetTickCount();
        s31_led_state_t st = s_state;
        if (s_pulse_until != 0 && (int32_t)(s_pulse_until - now) > 0) {
            st = s_pulse_state;
        }

        uint8_t r = 0, g = 0, b = 0;
        switch (st) {
        case S31_LED_BOOT_SWEEP: {
            uint16_t hue = (uint16_t)((tick * 12u) % 360u);
            hsv_to_rgb(hue, 255, 220, &r, &g, &b);
            break;
        }
        case S31_LED_WAIT_USB: {
            /* Warm amber slow breathing (~2.4s period) */
            float phase = (float)(tick % 120u) * (6.2831853f / 120.0f);
            float br = 0.20f + 0.80f * (0.5f - 0.5f * cosf(phase));
            r = (uint8_t)(255.0f * br);
            g = (uint8_t)(120.0f * br);
            b = 0;
            break;
        }
        case S31_LED_IAP_IDLE: {
            /* Aurora cyan <-> deep blue breathing (~3.0s period) */
            float phase = (float)(tick % 150u) * (6.2831853f / 150.0f);
            float mix = 0.5f - 0.5f * cosf(phase);
            r = 0;
            g = (uint8_t)(40.0f + 190.0f * mix);
            b = (uint8_t)(160.0f + 95.0f * (1.0f - mix));
            break;
        }
        case S31_LED_FLASHING: {
            /* Fast pulse shifting from blue to cyan-white with progress */
            bool hi = ((tick / 3u) & 1u) != 0;
            uint8_t p = s_progress;
            uint8_t br = hi ? 255u : 70u;
            r = (uint8_t)(((uint32_t)br * p) / 180u);
            g = (uint8_t)(((uint32_t)br * (40u + p * 2u)) / 255u);
            b = br;
            break;
        }
        case S31_LED_SUCCESS: {
            /* Emerald double-blink */
            uint32_t slot = tick % 25u;
            bool on = (slot < 5u) || (slot >= 10u && slot < 15u);
            r = 0;
            g = on ? 255u : 20u;
            b = on ? 90u : 10u;
            break;
        }
        case S31_LED_ERROR: {
            /* Red double-blink */
            uint32_t slot = tick % 25u;
            bool on = (slot < 5u) || (slot >= 10u && slot < 15u);
            r = on ? 255u : 15u;
            g = 0;
            b = 0;
            break;
        }
        case S31_LED_REBOOTING:
        default:
            r = 160; g = 160; b = 255;
            break;
        }

        led_set_rgb(r, g, b);
        tick++;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

esp_err_t status_led_init(void)
{
    led_strip_config_t strip_cfg = {
        .strip_gpio_num = S31_BOARD_LED_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_SK6812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = {
            .invert_out = false,
        },
    };
    led_strip_rmt_config_t rmt_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000, /* 10 MHz (0.1 us/tick) */
        .mem_block_symbols = 48,
        .flags = {
            .with_dma = false,
        },
    };

    esp_err_t err = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "led_strip_new_rmt_device failed: %s", esp_err_to_name(err));
        return err;
    }
    (void)led_strip_clear(s_strip);

    BaseType_t ok = xTaskCreate(status_led_task, "status_led", 3072, NULL, 2, NULL);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "SK6812MINI-HS initialized on GPIO%d (max %d%%)", S31_BOARD_LED_GPIO, S31_BOARD_LED_MAX_PCT);
    return ESP_OK;
}

void status_led_set_state(s31_led_state_t state)
{
    s_state = state;
}

void status_led_set_progress(uint8_t percent)
{
    if (percent > 100u) {
        percent = 100u;
    }
    s_progress = percent;
}

void status_led_flash_once(s31_led_state_t pulse_state, uint32_t duration_ms)
{
    s_pulse_state = pulse_state;
    s_pulse_until = xTaskGetTickCount() + pdMS_TO_TICKS(duration_ms);
}
