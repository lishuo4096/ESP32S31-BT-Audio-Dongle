#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "s31_iap_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     updating;
    uint8_t  target_slot;
    uint32_t received;
    uint32_t total;
} slot_xfer_status_t;

void slot_mgr_init(void);

uint8_t slot_mgr_get_user_slot_count(void);
uint8_t slot_mgr_get_active_boot_slot(void);
uint8_t slot_mgr_get_running_slot(void);

/* Fills out_slots[0..max_slots-1] (factory first, then ota_0..N). Returns count written. */
size_t slot_mgr_list(s31_iap_slot_info_t *out_slots, size_t max_slots);

void slot_mgr_get_xfer_status(slot_xfer_status_t *out);

s31_iap_status_t slot_mgr_begin(uint8_t slot_id,
                                uint32_t image_len,
                                uint32_t expected_crc32,
                                bool has_sha256,
                                const uint8_t expected_sha256[32]);

s31_iap_status_t slot_mgr_write(uint32_t offset, const uint8_t *data, size_t len, uint32_t *out_received);
s31_iap_status_t slot_mgr_commit(bool set_boot);
void slot_mgr_abort(void);

s31_iap_status_t slot_mgr_select_boot(uint8_t slot_id);
s31_iap_status_t slot_mgr_erase_slot(uint8_t slot_id);
bool slot_mgr_is_slot_bootable(uint8_t slot_id);

#ifdef __cplusplus
}
#endif
