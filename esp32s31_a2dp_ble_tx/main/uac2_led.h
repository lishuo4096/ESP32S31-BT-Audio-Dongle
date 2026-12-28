/*
 * On-board Status LED Driver (U5 SK6812MINI-HS on GPIO3, brightness <= 20%)
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UAC2_LED_GPIO       3
#define UAC2_LED_MAX_PCT    20

typedef enum {
    UAC2_LED_UNMOUNTED = 0, /* Warm amber breathing */
    UAC2_LED_BT_IDLE,       /* Blue breathing: USB mounted, BT not connected */
    UAC2_LED_BT_SCANNING,   /* Cyan fast pulse: Inquiry scanning */
    UAC2_LED_BT_CONNECTING, /* Cyan-white pulse: Connecting A2DP */
    UAC2_LED_BT_LDAC,       /* Emerald green breathing: LDAC connected/streaming */
    UAC2_LED_BT_AAC,        /* Violet breathing: AAC connected/streaming */
    UAC2_LED_BT_SBC,        /* Yellow-green breathing: SBC connected/streaming */
    UAC2_LED_ERROR_DROP,    /* Red double blink */
    UAC2_LED_REBOOTING,     /* Soft violet solid */
} uac2_led_state_t;

esp_err_t uac2_led_init(void);
void uac2_led_set_state(uac2_led_state_t state);
void uac2_led_notify_usb_bus(bool mounted, bool suspended);

#ifdef __cplusplus
}
#endif
