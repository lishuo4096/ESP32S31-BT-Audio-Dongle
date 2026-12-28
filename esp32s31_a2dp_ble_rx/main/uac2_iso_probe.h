/*
 * UAC2 Isochronous Packet-Loss & Sample-Sequence Probe
 *
 * Layer 1 (ISR): Read-only DWC2 DSTS.SOFFN microframe gap counter, ISR timing,
 *                TinyUSB OUT FIFO rejection (delta_wr == 0), and read-only
 *                DOEPINT1 / GINTSTS snapshot.
 * Layer 2 (PCM): Real-time deterministic stereo sequence verifier (L=seq, R=~seq)
 *                capable of catching single-sample drops, duplicates, or zero gaps.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UAC2_ISO_JUMP_LOG_CAP   8u

typedef struct {
    uint64_t frame_index;
    uint32_t expected_seq;
    uint32_t got_seq;
    uint32_t got_r;
    uint8_t  kind; /* 1=jump/gap, 2=zero, 3=complement_mismatch */
} uac2_seq_event_t;

typedef struct {
    /* Layer 1: USB ISO RX ISR telemetry */
    uint32_t rx_pkts;
    uint32_t rx_bytes;
    uint32_t zlp_cnt;
    uint16_t min_pkt_bytes;
    uint16_t max_pkt_bytes;

    uint32_t sof_gap_events;
    uint32_t missed_uframes;
    uint32_t max_sof_gap;
    uint32_t pause_gaps;

    uint32_t max_isr_gap_us;
    uint32_t isr_gap_anom;
    uint32_t fifo_reject_cnt;
    uint32_t fifo_reject_bytes;

    /* Layer 1: Read-only DWC2 registers */
    uint32_t dwc2_dsts;
    uint32_t dwc2_doepint1;
    uint32_t dwc2_gintsts;
    uint32_t pktdrp_seen;
    uint32_t outpkterr_seen;
    uint32_t incompisoout_seen;

    /* Layer 2: Deterministic PCM sequence check */
    bool     seq_check_enabled;
    bool     seq_locked;
    uint64_t seq_frames_ok;
    uint32_t seq_jumps;
    uint64_t seq_missing_frames;
    uint32_t seq_corrupt_frames;
    uint32_t seq_zero_frames;
    uint32_t jump_log_count;
    uac2_seq_event_t jump_log[UAC2_ISO_JUMP_LOG_CAP];
} uac2_iso_probe_stats_t;

void uac2_iso_probe_reset(void);
void uac2_iso_probe_set_seq_check(bool enable);
bool uac2_iso_probe_get_seq_check(void);

/**
 * @brief Called from tud_audio_rx_done_isr() on every completed ISO OUT packet.
 */
void uac2_iso_probe_on_rx_isr(uint16_t n_bytes_received, bool high_speed);

/**
 * @brief Called from audio backend play_consume_pcm() when playcheck seq is active.
 */
void uac2_iso_probe_check_pcm(const uint8_t *data, size_t bytes, uint8_t subslot_bytes);

void uac2_iso_probe_get_stats(uac2_iso_probe_stats_t *out);

#ifdef __cplusplus
}
#endif
