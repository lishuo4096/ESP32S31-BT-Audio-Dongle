/*
 * UAC2 + CDC-ACM + WinUSB Composite Descriptors & Speed-Aware Capability Tables
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void uac2_descriptors_init(void);

const uint32_t *uac2_desc_get_rates(bool high_speed, size_t *out_count);
bool uac2_desc_is_rate_supported(bool high_speed, uint32_t rate_hz);
const uint32_t *uac2_desc_get_cap_rates(bool high_speed, size_t *out_count);
bool uac2_desc_is_cap_rate_supported(bool high_speed, uint32_t rate_hz);
uint8_t uac2_desc_alt_to_bit_depth(uint8_t alt);
uint8_t uac2_desc_alt_to_subslot_bytes(uint8_t alt);
const uint8_t *uac2_desc_get_cfg_buf(bool high_speed, uint16_t *out_len);
const uint8_t *uac2_desc_get_hid_report_desc(uint16_t *out_len);

#ifdef __cplusplus
}
#endif
