/*
 * Scoped USB OTG HS Interrupt Priority Wrapper
 *
 * Raises ETS_USB_OTGHS_INTR_SOURCE from LOWMED to Level 2 without modifying
 * shared ESP-IDF or managed TinyUSB source files.
 */

#include "sdkconfig.h"

#if CONFIG_UAC2_USB_INTR_LEVEL2

#include <stdbool.h>
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "soc/interrupts.h"

static const char *TAG = "uac2_intr";

esp_err_t __real_esp_intr_alloc(int source, int flags, intr_handler_t handler,
                                void *arg, intr_handle_t *ret_handle);

esp_err_t __wrap_esp_intr_alloc(int source, int flags, intr_handler_t handler,
                                void *arg, intr_handle_t *ret_handle)
{
    const bool is_usb = (source == ETS_USB_OTGHS_INTR_SOURCE) &&
                        ((flags & ESP_INTR_FLAG_LEVELMASK) == ESP_INTR_FLAG_LOWMED);
    if (is_usb) {
        flags = (flags & ~ESP_INTR_FLAG_LEVELMASK) | ESP_INTR_FLAG_LEVEL2;
    }
    const esp_err_t err = __real_esp_intr_alloc(source, flags, handler, arg, ret_handle);
    if (is_usb) {
        ESP_LOGI(TAG, "USB OTGHS IRQ raised to level 2: %s", esp_err_to_name(err));
    }
    return err;
}

#endif /* CONFIG_UAC2_USB_INTR_LEVEL2 */
