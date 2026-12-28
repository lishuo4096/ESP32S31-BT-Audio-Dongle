#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void cdc_console_init(void);
void cdc_console_feed_rx(const uint8_t *data, size_t len);
void cdc_console_printf(const char *fmt, ...);

#ifdef __cplusplus
}
#endif
