/*
 * RTC_NOINIT Panic Capture (zero UART0 wiring required)
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*uac_print_fn)(const char *fmt, ...);

bool panic_capture_has_data(void);
void panic_capture_dump(uac_print_fn pr);
void panic_capture_clear(void);

#ifdef __cplusplus
}
#endif
