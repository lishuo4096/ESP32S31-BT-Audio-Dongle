/*
 * CDC-ACM Interactive Diagnostics Console & WinUSB IAP Control Channel
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

void      rx_console_capture_init(void);
esp_err_t rx_console_init(void);
void      rx_console_record_event(const char *fmt, ...);

#ifdef __cplusplus
}
#endif
