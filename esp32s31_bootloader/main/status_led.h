#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Board hardware: U5 SK6812MINI-HS (GRB) on U4 Pin 8 (GPIO3), powered by 3V3 */
#define S31_BOARD_LED_GPIO      3
#define S31_BOARD_LED_MAX_PCT   20  /* Cap brightness at 20% for 3.3V supply stability */

typedef enum {
    S31_LED_BOOT_SWEEP = 0,
    S31_LED_WAIT_USB,
    S31_LED_IAP_IDLE,
    S31_LED_FLASHING,
    S31_LED_SUCCESS,
    S31_LED_ERROR,
    S31_LED_REBOOTING,
} s31_led_state_t;

esp_err_t status_led_init(void);
void status_led_set_state(s31_led_state_t state);
void status_led_set_progress(uint8_t percent);
void status_led_flash_once(s31_led_state_t pulse_state, uint32_t duration_ms);

#ifdef __cplusplus
}
#endif
