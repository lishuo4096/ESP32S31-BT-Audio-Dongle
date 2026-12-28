#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "s31_iap_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    IAP_ACTION_NONE = 0,
    IAP_ACTION_REBOOT_SLOT,
    IAP_ACTION_REBOOT_FACTORY,
    IAP_ACTION_REBOOT_ROM_DL,
} iap_deferred_action_t;

void iap_proto_init(void);

/*
 * Handles one complete IAP request frame (header + payload).
 * Writes complete response frame into out_buf (capacity >= S31_IAP_MAX_FRAME_SIZE).
 * Returns total response byte length.
 */
size_t iap_proto_handle_frame(const uint8_t *in_buf,
                              size_t in_len,
                              uint8_t *out_buf,
                              size_t out_cap);

/* Called after USB response has been flushed to host; returns pending reboot action */
iap_deferred_action_t iap_proto_take_deferred_action(uint8_t *out_slot_id, bool *out_skip_arm);

#ifdef __cplusplus
}
#endif
