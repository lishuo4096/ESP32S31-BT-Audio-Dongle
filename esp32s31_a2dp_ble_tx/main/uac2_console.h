/*
 * CDC-ACM Interactive Bluetooth A2DP Console & WinUSB IAP Control Channel
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

void uac2_console_capture_init(void);
esp_err_t uac2_console_init(void);
void uac2_console_log_line(const char *line);

#ifdef __cplusplus
}
#endif
