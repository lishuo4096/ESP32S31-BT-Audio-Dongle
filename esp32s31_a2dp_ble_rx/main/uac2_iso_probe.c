/*
 * UAC2 Isochronous Packet-Loss & Sample-Sequence Probe
 */

#include "uac2_iso_probe.h"
#include "soc/usb_otghs_reg.h"
#include "esp_timer.h"
#include "tusb.h"

#include <string.h>

static portMUX_TYPE s_probe_mux = portMUX_INITIALIZER_UNLOCKED;

static struct {
    volatile bool seq_enabled;
    bool          seq_locked;
    uint32_t      seq_next;
    uint64_t      seq_frames_total;
    uint64_t      seq_frames_ok;
    uint32_t      seq_jumps;
    uint64_t      seq_missing_frames;
    uint32_t      seq_corrupt_frames;
    uint32_t      seq_zero_frames;
    uint32_t      jump_log_count;
    uac2_seq_event_t jump_log[UAC2_ISO_JUMP_LOG_CAP];

    /* ISR private state */
    uint32_t      prev_sof;
    bool          prev_sof_valid;
    uint32_t      prev_isr_us;
    uint16_t      prev_wr_idx;
    bool          prev_wr_valid;

    /* ISR counters */
    uint32_t      rx_pkts;
    uint32_t      rx_bytes;
    uint32_t      zlp_cnt;
    uint16_t      min_pkt_bytes;
    uint16_t      max_pkt_bytes;

    uint32_t      sof_gap_events;
    uint32_t      missed_uframes;
    uint32_t      max_sof_gap;
    uint32_t      pause_gaps;

    uint32_t      max_isr_gap_us;
    uint32_t      isr_gap_anom;
    uint32_t      fifo_reject_cnt;
    uint32_t      fifo_reject_bytes;

    uint32_t      pktdrp_seen;
    uint32_t      outpkterr_seen;
    uint32_t      incompisoout_seen;
} s_probe = {
    .min_pkt_bytes = 0xFFFFu,
};

static inline uint32_t rd_dwc2(uint32_t addr)
{
    return *(volatile uint32_t *)(uintptr_t)addr;
}

void uac2_iso_probe_reset(void)
{
    portENTER_CRITICAL(&s_probe_mux);
    const bool seq_en = s_probe.seq_enabled;
    memset(&s_probe, 0, sizeof(s_probe));
    s_probe.seq_enabled = seq_en;
    s_probe.min_pkt_bytes = 0xFFFFu;
    portEXIT_CRITICAL(&s_probe_mux);
}

void uac2_iso_probe_set_seq_check(bool enable)
{
    portENTER_CRITICAL(&s_probe_mux);
    s_probe.seq_enabled        = enable;
    s_probe.seq_locked         = false;
    s_probe.seq_next           = 0u;
    s_probe.seq_frames_total   = 0u;
    s_probe.seq_frames_ok      = 0u;
    s_probe.seq_jumps          = 0u;
    s_probe.seq_missing_frames = 0u;
    s_probe.seq_corrupt_frames = 0u;
    s_probe.seq_zero_frames    = 0u;
    s_probe.jump_log_count     = 0u;
    portEXIT_CRITICAL(&s_probe_mux);
}

bool uac2_iso_probe_get_seq_check(void)
{
    return s_probe.seq_enabled;
}

void uac2_iso_probe_on_rx_isr(uint16_t n_bytes_received, bool high_speed)
{
    const uint32_t now_us = (uint32_t)esp_timer_get_time();
    const uint32_t dsts   = rd_dwc2(USB_OTGHS_DSTS_REG);
    const uint32_t doep2  = rd_dwc2(USB_OTGHS_DOEPINT2_REG);
    const uint32_t gints  = rd_dwc2(USB_OTGHS_GINTSTS_REG);
    const uint32_t soffn  = (dsts & USB_OTGHS_DSTS_SOFFN_M) >> USB_OTGHS_DSTS_SOFFN_S;

    s_probe.rx_pkts++;
    s_probe.rx_bytes += n_bytes_received;
    if (n_bytes_received == 0u) {
        s_probe.zlp_cnt++;
    } else {
        if (n_bytes_received < s_probe.min_pkt_bytes) {
            s_probe.min_pkt_bytes = n_bytes_received;
        }
        if (n_bytes_received > s_probe.max_pkt_bytes) {
            s_probe.max_pkt_bytes = n_bytes_received;
        }
    }

    if (doep2 & (1u << 11)) {
        s_probe.pktdrp_seen++;
    }
    if (doep2 & (1u << 8)) {
        s_probe.outpkterr_seen++;
    }
    if (gints & (1u << 21)) {
        s_probe.incompisoout_seen++;
    }

    const uint32_t pause_us = high_speed ? 5000u : 20000u;
    const uint32_t anom_us  = high_speed ? 220u : 1500u;
    if (s_probe.prev_isr_us != 0u) {
        const uint32_t gap_us = now_us - s_probe.prev_isr_us;
        if (gap_us < pause_us) {
            if (gap_us > s_probe.max_isr_gap_us) {
                s_probe.max_isr_gap_us = gap_us;
            }
            if (gap_us >= anom_us) {
                s_probe.isr_gap_anom++;
            }
        }
    }
    s_probe.prev_isr_us = now_us;

    if (s_probe.prev_sof_valid) {
        const uint32_t expected_step = high_speed ? 1u : 8u; /* SOFFN counts 125 us uframes */
        const uint32_t dsof = (soffn - s_probe.prev_sof) & 0x3FFFu;
        if (dsof >= 64u) {
            s_probe.pause_gaps++;
        } else if (dsof > expected_step) {
            const uint32_t miss = (dsof - expected_step) / expected_step;
            if (miss > 0u) {
                s_probe.sof_gap_events++;
                s_probe.missed_uframes += miss;
                if (dsof > s_probe.max_sof_gap) {
                    s_probe.max_sof_gap = dsof;
                }
            }
        }
    }
    s_probe.prev_sof = soffn;
    s_probe.prev_sof_valid = true;

#if CFG_TUD_AUDIO_ENABLE_EP_OUT
    tu_fifo_t *ff = tud_audio_get_ep_out_ff();
    if (ff != NULL && ff->depth > 0u) {
        const uint16_t wr = ff->wr_idx;
        if (s_probe.prev_wr_valid && n_bytes_received > 0u) {
            const uint32_t span = (uint32_t)ff->depth * 2u;
            const uint32_t cur  = (uint32_t)wr % span;
            const uint32_t prv  = (uint32_t)s_probe.prev_wr_idx % span;
            const uint32_t dwr  = (cur + span - prv) % span;
            if (dwr == 0u) {
                s_probe.fifo_reject_cnt++;
                s_probe.fifo_reject_bytes += n_bytes_received;
            }
        }
        s_probe.prev_wr_idx = wr;
        s_probe.prev_wr_valid = true;
    }
#else
    (void)n_bytes_received;
#endif
}

static void record_jump_event(uint8_t kind, uint64_t fidx, uint32_t exp, uint32_t got, uint32_t got_r)
{
    if (s_probe.jump_log_count < UAC2_ISO_JUMP_LOG_CAP) {
        s_probe.jump_log[s_probe.jump_log_count++] = (uac2_seq_event_t){
            .frame_index  = fidx,
            .expected_seq = exp,
            .got_seq      = got,
            .got_r        = got_r,
            .kind         = kind,
        };
    }
}

void uac2_iso_probe_check_pcm(const uint8_t *data, size_t bytes, uint8_t subslot_bytes)
{
    if (!s_probe.seq_enabled || !data || bytes == 0u || subslot_bytes < 2u || subslot_bytes > 4u) {
        return;
    }

    const size_t frame_b = (size_t)subslot_bytes * 2u;
    const size_t frames  = bytes / frame_b;
    const uint32_t mask  = (subslot_bytes == 4u) ? 0xFFFFFFFFu :
                           (subslot_bytes == 3u) ? 0x00FFFFFFu : 0x0000FFFFu;

    for (size_t i = 0; i < frames; i++) {
        const uint8_t *f = data + i * frame_b;
        uint32_t l = 0, r = 0;
        if (subslot_bytes == 4u) {
            memcpy(&l, f, 4u);
            memcpy(&r, f + 4u, 4u);
        } else if (subslot_bytes == 3u) {
            l = (uint32_t)f[0] | ((uint32_t)f[1] << 8) | ((uint32_t)f[2] << 16);
            r = (uint32_t)f[3] | ((uint32_t)f[4] << 8) | ((uint32_t)f[5] << 16);
        } else {
            uint16_t l16 = 0, r16 = 0;
            memcpy(&l16, f, 2u);
            memcpy(&r16, f + 2u, 2u);
            l = l16;
            r = r16;
        }

        const uint64_t fidx = s_probe.seq_frames_total++;
        const uint32_t exp_r = (~l) & mask;
        const bool pair_ok = (l != 0u) && (r == exp_r);

        if (!s_probe.seq_locked) {
            if (pair_ok) {
                s_probe.seq_locked = true;
                s_probe.seq_next   = (l + 1u) & mask;
                if (s_probe.seq_next == 0u) {
                    s_probe.seq_next = 1u;
                }
                s_probe.seq_frames_ok++;
            } else if (l == 0u && r == 0u) {
                s_probe.seq_zero_frames++;
            }
            continue;
        }

        if (l == 0u && r == 0u) {
            s_probe.seq_zero_frames++;
            s_probe.seq_jumps++;
            record_jump_event(2u, fidx, s_probe.seq_next, l, r);
            s_probe.seq_locked = false;
            continue;
        }

        if (!pair_ok) {
            s_probe.seq_corrupt_frames++;
            record_jump_event(3u, fidx, s_probe.seq_next, l, r);
            s_probe.seq_locked = false;
            continue;
        }

        if (l == s_probe.seq_next) {
            s_probe.seq_frames_ok++;
        } else {
            const uint32_t diff = (l - s_probe.seq_next) & mask;
            s_probe.seq_jumps++;
            if (diff > 0u && diff < (mask / 2u)) {
                s_probe.seq_missing_frames += diff;
            }
            record_jump_event(1u, fidx, s_probe.seq_next, l, r);
        }

        s_probe.seq_next = (l + 1u) & mask;
        if (s_probe.seq_next == 0u) {
            s_probe.seq_next = 1u;
        }
    }
}

void uac2_iso_probe_get_stats(uac2_iso_probe_stats_t *out)
{
    if (!out) {
        return;
    }
    portENTER_CRITICAL(&s_probe_mux);
    out->rx_pkts            = s_probe.rx_pkts;
    out->rx_bytes           = s_probe.rx_bytes;
    out->zlp_cnt            = s_probe.zlp_cnt;
    out->min_pkt_bytes      = (s_probe.min_pkt_bytes == 0xFFFFu) ? 0u : s_probe.min_pkt_bytes;
    out->max_pkt_bytes      = s_probe.max_pkt_bytes;

    out->sof_gap_events     = s_probe.sof_gap_events;
    out->missed_uframes     = s_probe.missed_uframes;
    out->max_sof_gap        = s_probe.max_sof_gap;
    out->pause_gaps         = s_probe.pause_gaps;

    out->max_isr_gap_us     = s_probe.max_isr_gap_us;
    out->isr_gap_anom       = s_probe.isr_gap_anom;
    out->fifo_reject_cnt    = s_probe.fifo_reject_cnt;
    out->fifo_reject_bytes  = s_probe.fifo_reject_bytes;

    out->pktdrp_seen        = s_probe.pktdrp_seen;
    out->outpkterr_seen     = s_probe.outpkterr_seen;
    out->incompisoout_seen  = s_probe.incompisoout_seen;

    out->seq_check_enabled  = s_probe.seq_enabled;
    out->seq_locked         = s_probe.seq_locked;
    out->seq_frames_ok      = s_probe.seq_frames_ok;
    out->seq_jumps          = s_probe.seq_jumps;
    out->seq_missing_frames = s_probe.seq_missing_frames;
    out->seq_corrupt_frames = s_probe.seq_corrupt_frames;
    out->seq_zero_frames    = s_probe.seq_zero_frames;
    out->jump_log_count     = s_probe.jump_log_count;
    memcpy(out->jump_log, s_probe.jump_log, sizeof(s_probe.jump_log));
    portEXIT_CRITICAL(&s_probe_mux);

    out->dwc2_dsts     = rd_dwc2(USB_OTGHS_DSTS_REG);
    out->dwc2_doepint1 = rd_dwc2(USB_OTGHS_DOEPINT2_REG);
    out->dwc2_gintsts  = rd_dwc2(USB_OTGHS_GINTSTS_REG);
}
