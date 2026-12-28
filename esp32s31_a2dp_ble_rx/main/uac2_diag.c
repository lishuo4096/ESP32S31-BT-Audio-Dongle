/*
 * UAC2 Firmware Telemetry & Read-Only DWC2 Diagnostics
 */

#include "uac2_diag.h"
#include "audio_backend.h"
#include "esp_log.h"

static const char *TAG = "uac2_diag";

void uac2_diag_log_heartbeat(const uac2_diag_snapshot_t *s)
{
    if (s == NULL) {
        return;
    }

    audio_backend_stats_t bstats;
    audio_backend_get_stats(&bstats);

    const uint32_t soffn = (s->dwc2_dsts >> 8) & 0x3FFFu;
    const bool pkt_drp = (s->dwc2_doepint1 & (1u << 11)) != 0u;

    ESP_LOGI(TAG,
             "usb=%s(%s) susp=%u | PLAY[act=%u alt=%u %luHz/%ub m=%u %ddB rxP=%lu rxB=%lu ff=%lu(%u..%u) short=%lu] "
             "| CAP[act=%u alt=%u %luHz/%ub m=%u %ddB txP=%lu txB=%lu short=%lu] "
             "| stub[pf=%llu cf=%llu ovr=%lu und=%lu ring=%lu] | soffn=%lu drp=%u",
             s->mounted ? "UP" : "DOWN",
             s->high_speed ? "HS" : "FS",
             (unsigned)s->suspended,
             (unsigned)s->play_active,
             (unsigned)s->play_alt,
             (unsigned long)s->play_rate,
             (unsigned)s->play_bits,
             (unsigned)s->play_mute,
             (int)(s->play_vol_q8 / 256),
             (unsigned long)s->iso_rx_pkts,
             (unsigned long)s->iso_rx_bytes,
             (unsigned long)s->play_fifo_avail,
             (unsigned)s->play_fifo_min,
             (unsigned)s->play_fifo_max,
             (unsigned long)s->play_short_reads,
             (unsigned)s->cap_active,
             (unsigned)s->cap_alt,
             (unsigned long)s->cap_rate,
             (unsigned)s->cap_bits,
             (unsigned)s->cap_mute,
             (int)(s->cap_vol_q8 / 256),
             (unsigned long)s->iso_tx_pkts,
             (unsigned long)s->iso_tx_bytes,
             (unsigned long)s->cap_short_writes,
             (unsigned long long)bstats.play_frames,
             (unsigned long long)bstats.cap_frames,
             (unsigned long)bstats.play_overruns,
             (unsigned long)bstats.cap_underruns,
             (unsigned long)bstats.loopback_ring_used,
             (unsigned long)soffn,
             (unsigned)pkt_drp);
}
