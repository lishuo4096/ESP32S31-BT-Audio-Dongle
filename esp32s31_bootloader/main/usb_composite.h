#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_composite_init(void);
void usb_composite_deinit(void);
bool usb_composite_is_mounted(void);

#ifdef __cplusplus
}
#endif
