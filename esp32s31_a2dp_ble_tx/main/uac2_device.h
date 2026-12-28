/*
 * UAC2 USB Audio Device Core API
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "uac2_diag.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize ESP32-S31 internal UTMI HS PHY, TinyUSB UAC2 stack,
 *        control worker task, and 1 ms audio pump task.
 */
esp_err_t uac2_device_init(void);

/**
 * @brief Capture current read-only runtime snapshot for diagnostics.
 */
void uac2_device_get_diag(uac2_diag_snapshot_t *out);

/**
 * @brief Update UAC2 Playback FU2 volume/mute from remote AVRCP device and
 *        push a UAC2 AudioControl Status Interrupt IN (EP 0x82) to sync Windows slider.
 */
void uac2_device_notify_play_volume(int16_t vol_q8, bool mute);

/**
 * @brief Read current UAC2 Playback FU2 volume (Q8.8 dB) and mute state.
 */
void uac2_device_get_play_vol(int16_t *out_vol_q8, bool *out_mute);

/**
 * @brief Enqueue a HID Consumer Control key tap (press + 20 ms + release) on IF 3 (EP 0x87).
 *        Standard usages: 0x00CD Play/Pause, 0x00B5 Next, 0x00B6 Prev, 0x00B7 Stop,
 *        0x00E9 Vol+, 0x00EA Vol-, 0x00E2 Mute.
 */
bool uac2_device_send_hid_consumer(uint16_t usage_code);

/**
 * @brief Get Phase 1 HID & AC Interrupt diagnostic counters.
 */
void uac2_device_get_ctrl_stats(uint32_t *hid_sent, uint32_t *ac_int_sent);

#ifdef __cplusplus
}
#endif
