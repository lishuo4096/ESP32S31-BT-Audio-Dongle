/*
 * UAC2 Firmware Telemetry & Read-Only DWC2 Diagnostics
 *
 * Never halts the CPU or clears W1C interrupt flags. Periodically prints a
 * non-blocking summary line from the control task.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     mounted;
    bool     high_speed;
    bool     suspended;

    bool     play_active;
    uint8_t  play_alt;
    uint32_t play_rate;
    uint8_t  play_bits;
    bool     play_mute;
    int16_t  play_vol_q8;

    bool     cap_active;
    uint8_t  cap_alt;
    uint32_t cap_rate;
    uint8_t  cap_bits;
    bool     cap_mute;
    int16_t  cap_vol_q8;

    uint32_t iso_rx_pkts;
    uint32_t iso_rx_bytes;
    uint32_t iso_tx_pkts;
    uint32_t iso_tx_bytes;

    uint32_t play_fifo_avail;
    uint16_t play_fifo_min;
    uint16_t play_fifo_max;
    uint32_t play_short_reads;
    uint32_t cap_fifo_free;
    uint16_t cap_fifo_min;
    uint16_t cap_fifo_max;
    uint32_t cap_short_writes;
    uint32_t pump_ticks;

    uint32_t last_fb_q16;

    /* Read-only DWC2 snapshots */
    uint32_t dwc2_dsts;
    uint32_t dwc2_doepint1;
} uac2_diag_snapshot_t;

void uac2_diag_log_heartbeat(const uac2_diag_snapshot_t *snap);

#ifdef __cplusplus
}
#endif
