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

#ifdef __cplusplus
}
#endif
