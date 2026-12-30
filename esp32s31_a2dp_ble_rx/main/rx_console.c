/*
 * CDC-ACM Interactive Diagnostics Console & WinUSB IAP Control Channel
 */

#include "rx_console.h"
#include "audio_backend_a2dp_rx.h"
#include "audio_decoder_pipeline.h"
#include "audio_dsp.h"
#include "bt_a2dp_sink_app.h"
#include "bt_le_audio_rx.h"
#include "cpu_oc.h"
#include "cpu_prof.h"
#include "panic_capture.h"
#include "s31_ctrl_proto.h"
#include "s31_iap_boot.h"
#include "s31_iap_proto.h"
#include "tusb.h"
#include "uac2_config.h"
#include "uac2_device.h"
#include "uac2_diag.h"
#include "uac2_led.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "esp_avrc_api.h"
#include "esp_gap_bt_api.h"
#include "esp_gap_ble_api.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_flash.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_phy_init.h"
#include "esp_private/phy.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "esp_timer.h"

static const char *TAG = "rx_cli";

static uint8_t s_running_slot = 0xFFu;
static char    s_line[160];
static size_t  s_line_len = 0;
static SemaphoreHandle_t s_cdc_mtx = NULL;

#define RX_EVT_RING_CAP 32u
#define RX_EVT_LINE_LEN 96u
static portMUX_TYPE s_evt_mux = portMUX_INITIALIZER_UNLOCKED;
static EXT_RAM_BSS_ATTR char s_evt_ring[RX_EVT_RING_CAP][RX_EVT_LINE_LEN];
static uint32_t     s_evt_head = 0;
static uint32_t     s_evt_cnt = 0;

#define CONSOLE_LOG_CAP 32768u
static portMUX_TYPE s_log_mux = portMUX_INITIALIZER_UNLOCKED;
static EXT_RAM_BSS_ATTR char s_log_ring[CONSOLE_LOG_CAP];
static size_t       s_log_head = 0;
static size_t       s_log_len = 0;
static vprintf_like_t s_orig_vprintf = NULL;

static int log_vprintf_hook(const char *fmt, va_list ap)
{
    char tmp[320];
    va_list ap_copy;
    va_copy(ap_copy, ap);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap_copy);
    va_end(ap_copy);

    if (n > 0) {
        size_t wlen = ((size_t)n < sizeof(tmp)) ? (size_t)n : (sizeof(tmp) - 1u);
        portENTER_CRITICAL(&s_log_mux);
        for (size_t i = 0; i < wlen; i++) {
            s_log_ring[(s_log_head + s_log_len) % CONSOLE_LOG_CAP] = tmp[i];
            if (s_log_len < CONSOLE_LOG_CAP) {
                s_log_len++;
            } else {
                s_log_head = (s_log_head + 1u) % CONSOLE_LOG_CAP;
            }
        }
        portEXIT_CRITICAL(&s_log_mux);
    }

    if (s_orig_vprintf) {
        return s_orig_vprintf(fmt, ap);
    }
    return vprintf(fmt, ap);
}

void rx_console_capture_init(void)
{
    if (s_orig_vprintf == NULL) {
        s_orig_vprintf = esp_log_set_vprintf(log_vprintf_hook);
    }
}

static char  *s_cli_cap_buf = NULL;
static size_t s_cli_cap_len = 0;
static size_t s_cli_cap_max = 0;

static void cli_printf(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    const size_t len = ((size_t)n < sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1u);

    if (s_cli_cap_buf && s_cli_cap_len < s_cli_cap_max) {
        size_t avail = s_cli_cap_max - s_cli_cap_len;
        size_t cp = (len < avail) ? len : avail;
        memcpy(s_cli_cap_buf + s_cli_cap_len, buf, cp);
        s_cli_cap_len += cp;
    }

    if (s_cdc_mtx) {
        xSemaphoreTake(s_cdc_mtx, portMAX_DELAY);
    }

    fwrite(buf, 1, len, stdout);
    fflush(stdout);

    if (tud_cdc_connected()) {
        size_t off = 0;
        int wait_loops = 0;
        while (off < len) {
            const uint32_t avail = tud_cdc_write_available();
            if (avail == 0u) {
                tud_cdc_write_flush();
                if (++wait_loops >= 25) {
                    /* 50 ms timeout prevents deadlock when Windows leaves DTR=1 without reader */
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(2));
                if (!tud_cdc_connected()) {
                    break;
                }
                continue;
            }
            wait_loops = 0;
            const size_t chunk = ((len - off) < avail) ? (len - off) : avail;
            const uint32_t w = tud_cdc_write(buf + off, (uint32_t)chunk);
            off += w;
        }
        tud_cdc_write_flush();
    }

    if (s_cdc_mtx) {
        xSemaphoreGive(s_cdc_mtx);
    }
}

void rx_console_record_event(const char *fmt, ...)
{
    char msg[80];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    const uint64_t ms = (uint64_t)(esp_timer_get_time() / 1000LL);
    char line[RX_EVT_LINE_LEN];
    snprintf(line, sizeof(line), "[%lu.%03lus] %s",
             (unsigned long)(ms / 1000ULL), (unsigned long)(ms % 1000ULL), msg);

    portENTER_CRITICAL(&s_evt_mux);
    const uint32_t slot = (s_evt_head + s_evt_cnt) % RX_EVT_RING_CAP;
    memcpy(s_evt_ring[slot], line, sizeof(line));
    if (s_evt_cnt < RX_EVT_RING_CAP) {
        s_evt_cnt++;
    } else {
        s_evt_head = (s_evt_head + 1u) % RX_EVT_RING_CAP;
    }
    portEXIT_CRITICAL(&s_evt_mux);

    if (tud_cdc_connected()) {
        cli_printf("\r\n[EVT] %s\r\n> ", line);
    }
}

static void clean_reboot_prepare(void)
{
    uac2_led_set_state(UAC2_LED_REBOOTING);
    vTaskDelay(pdMS_TO_TICKS(40));
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(80));
}

static void print_help(void)
{
    cli_printf("\r\n=== ESP32-S31 A2DP Sink (7-Codec -> UAC2 Capture) ===\r\n");
    cli_printf("  help               - Show commands\r\n");
    cli_printf("  info               - Device, USB UAC2 Capture & BT Sink summary\r\n");
    cli_printf("  stats              - A2DP RX, Decoder, CPU & USB Capture counters\r\n");
    cli_printf("  cpu                - Live dual-core CPU load & per-task breakdown\r\n");
    cli_printf("  oc [320|340|360|380|400|stress [s]|dbias <24..31>] - Runtime CPLL OC & stress\r\n");
    cli_printf("  temp               - Show CPU clock, dbias & internal die temperature\r\n");
    cli_printf("  rf                 - PHY version, RF calibration & BR/EDR TX power\r\n");
    cli_printf("  log [clear]        - Dump or clear buffered ESP_LOG\r\n");
    cli_printf("  events [clear]     - Show or clear recent BT/BLE connect & disconnect events (HCI reason)\r\n");
    cli_printf("  volmode [bypass|dsp] - Toggle 0 dB bypass vs AVRCP/VCS digital PCM volume (NVS)\r\n");
    cli_printf("  dsp [on|off|save|reset] - Modular DSP V2 rack status & control\r\n");
    cli_printf("  disc <on|off>      - Set Classic BT discoverable mode\r\n");
    cli_printf("  reconnect          - Reconnect to last remembered A2DP peer\r\n");
    cli_printf("  autoconnect <on|off> - Enable/disable boot auto-reconnect (NVS)\r\n");
    cli_printf("  disconnect         - Disconnect current A2DP peer\r\n");
    cli_printf("  vol <0..127>       - Update local AVRCP volume & notify peer TX\r\n");
    cli_printf("  btn <play|pause|next|prev|stop|volup|voldown|mute> - Send AVRCP key to TX\r\n");
    cli_printf("  ble <status|adv on|adv off|disconnect> - BLE Audio BAP Unicast Server\r\n");
    cli_printf("  bonds / clearbond  - List or clear all BR/EDR + BLE bond records\r\n");
    cli_printf("  paniclog [clear]   - Show or clear RTC_NOINIT panic capture\r\n");
    cli_printf("  iap / loader       - Reboot into Factory USB IAP Bootloader\r\n");
    cli_printf("  romdl              - Reboot into ESP32-S31 ROM USBHS Download Mode\r\n");
    cli_printf("  reboot             - Soft restart\r\n\r\n");
}

static void print_info(void)
{
    uac2_diag_snapshot_t diag;
    uac2_device_get_diag(&diag);
    bt_a2dp_sink_status_t st;
    bt_a2dp_sink_app_get_status(&st);
    const esp_app_desc_t *app = esp_app_get_description();
    uint32_t flash_sz = 0;
    (void)esp_flash_get_size(NULL, &flash_sz);
    const uint8_t *own = esp_bt_dev_get_address();

    cli_printf("\r\n=== Device Info ===\r\n");
    cli_printf("App       : %s (%s) | Slot: ota_%u | Reset: %d | VolMode: %s\r\n",
               app ? app->project_name : "?",
               app ? app->version : "?",
               (unsigned)s_running_slot,
               (int)esp_reset_reason(),
               audio_backend_a2dp_rx_get_vol_dsp_mode() ? "DSP" : "BYPASS(0dB)");
    cpu_oc_info_t oc;
    cpu_oc_get_info(&oc);
    cli_printf("Clock/Die : CPLL=%lu MHz (meas=%lu MHz, MEM=%lu SYS=%lu APB=%lu) dbias=%u die=%.1f C\r\n",
               (unsigned long)oc.target_mhz, (unsigned long)oc.measured_mhz,
               (unsigned long)oc.mem_mhz, (unsigned long)oc.sys_mhz, (unsigned long)oc.apb_mhz,
               (unsigned)oc.hp_dbias, oc.temp_valid ? (double)oc.temp_c : -99.0);
    cli_printf("Memory    : Flash %lu MB | PSRAM %lu MB (free heap=%lu, free psram=%lu)\r\n",
               (unsigned long)(flash_sz / (1024u * 1024u)),
               (unsigned long)(esp_psram_get_size() / (1024u * 1024u)),
               (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
               (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    cli_printf("USB       : %s (%s) VID=0x%04X PID=0x%04X\r\n",
               diag.mounted ? "MOUNTED" : "UNMOUNTED",
               diag.high_speed ? "HS 480M" : "FS 12M",
               (unsigned)CONFIG_UAC2_USB_VID,
               (unsigned)CONFIG_UAC2_USB_PID);
    cli_printf("UAC2 Cap  : active=%u alt=%u %lu Hz / %u-bit mute=%u\r\n",
               (unsigned)diag.cap_active, (unsigned)diag.cap_alt,
               (unsigned long)diag.cap_rate, (unsigned)diag.cap_bits,
               (unsigned)diag.cap_mute);
    if (own) {
        cli_printf("Own BDA   : %02X:%02X:%02X:%02X:%02X:%02X (ESP32S31 USB Dongle RX)\r\n",
                   own[0], own[1], own[2], own[3], own[4], own[5]);
    }
    cli_printf("A2DP Sink : init=%u disc=%u conn=%u stream=%u codec=%s rate=%lu Hz\r\n",
               (unsigned)st.initialized, (unsigned)st.discoverable,
               (unsigned)st.connected, (unsigned)st.streaming,
               rx_codec_kind_str(st.active_codec),
               (unsigned long)st.sample_rate_hz);
    cli_printf("AutoReconn: %s | LastPeer: ", st.auto_reconnect ? "ON" : "OFF");
    if (st.has_last_peer) {
        cli_printf("%02X:%02X:%02X:%02X:%02X:%02X\r\n",
                   st.last_peer_bda[0], st.last_peer_bda[1], st.last_peer_bda[2],
                   st.last_peer_bda[3], st.last_peer_bda[4], st.last_peer_bda[5]);
    } else {
        cli_printf("(none)\r\n");
    }
    if (st.connected) {
        cli_printf("Peer      : %02X:%02X:%02X:%02X:%02X:%02X (%s)\r\n",
                   st.peer_bda[0], st.peer_bda[1], st.peer_bda[2],
                   st.peer_bda[3], st.peer_bda[4], st.peer_bda[5],
                   st.peer_name[0] ? st.peer_name : "-");
    }
    cli_printf("AVRCP     : TG=%u CT=%u ntf_reg=%u vol=%u/127 rx_cnt=%lu\r\n",
               (unsigned)st.avrc_tg_connected,
               (unsigned)st.avrc_ct_connected,
               (unsigned)st.avrc_vol_ntf_registered,
               (unsigned)st.avrc_vol,
               (unsigned long)st.avrc_vol_rx_count);
    cli_printf("\r\n");
}

static void print_stats(void)
{
    bt_a2dp_sink_status_t st;
    bt_a2dp_sink_app_get_status(&st);
    a2dp_rx_backend_info_t rx;
    audio_backend_a2dp_rx_get_info(&rx);
    rx_dec_stats_t dec;
    audio_decoder_pipeline_get_stats(&dec);
    uac2_diag_snapshot_t diag;
    uac2_device_get_diag(&diag);
    cpu_prof_snapshot_t cpu;
    cpu_prof_get_snapshot(&cpu);
    const uint32_t budget_pct_x10 = (dec.frame_budget_us > 0u)
        ? (uint32_t)(((uint64_t)dec.dec_avg_us * 1000ULL) / dec.frame_budget_us) : 0u;
    cli_printf("\r\n=== Stats ===\r\n");
    cli_printf("BT RX     : pkts=%lu bytes=%llu codec=%s a2dp_rate=%lu Hz stream=%u\r\n",
               (unsigned long)st.rx_packets, (unsigned long long)st.rx_bytes,
               rx_codec_kind_str(dec.active_codec),
               (unsigned long)rx.a2dp_rate_hz, (unsigned)rx.a2dp_streaming);
    cli_printf("Decoder   : frames=%lu errors=%lu drops=%lu avg=%lu us max=%lu us budget=%lu us (%lu.%lu%%)\r\n",
               (unsigned long)dec.dec_frames, (unsigned long)dec.dec_errors,
               (unsigned long)dec.pkt_drops, (unsigned long)dec.dec_avg_us,
               (unsigned long)dec.dec_max_us, (unsigned long)dec.frame_budget_us,
               (unsigned long)(budget_pct_x10 / 10u), (unsigned long)(budget_pct_x10 % 10u));
    cli_printf("CPU Load  : Core0=%u.%u%% Core1=%u.%u%% Total=%u.%u%% | FreeHeap=%lu B (min=%lu B)\r\n",
               (unsigned)(cpu.core0_pct_x10 / 10u), (unsigned)(cpu.core0_pct_x10 % 10u),
               (unsigned)(cpu.core1_pct_x10 / 10u), (unsigned)(cpu.core1_pct_x10 % 10u),
               (unsigned)(cpu.total_pct_x10 / 10u), (unsigned)(cpu.total_pct_x10 % 10u),
               (unsigned long)cpu.free_internal_b, (unsigned long)cpu.min_internal_b);
    cli_printf("Audio Ring: used=%lu / 262144 B rx_frames=%llu rx_overruns=%lu trim=%ld ppm (ASRC=%s%u%s %lu/%lu us)\r\n",
               (unsigned long)rx.ring_used_bytes, (unsigned long long)rx.rx_frames,
               (unsigned long)rx.rx_overruns, (long)rx.asrc_trim_ppm,
               audio_backend_a2dp_rx_get_asrc_enable() ? "ON-64x" : "OFF-async/",
               (unsigned)(rx.asrc_taps ? rx.asrc_taps : 12u),
               rx.asrc_hb_active ? "+HB71" : "",
               (unsigned long)rx.asrc_avg_us, (unsigned long)rx.asrc_max_us);
    cli_printf("UAC2 Cap  : active=%u %lu Hz/%u-bit cap_frames=%llu underruns=%lu\r\n",
               (unsigned)rx.cap_active, (unsigned long)rx.cap_rate_hz, (unsigned)rx.cap_bits,
               (unsigned long long)rx.cap_frames, (unsigned long)rx.cap_underruns);
    cli_printf("USB IN FF : free=%lu cap_short=%lu fifo=(%u..%u) txP=%lu\r\n\r\n",
               (unsigned long)diag.cap_fifo_free, (unsigned long)diag.cap_short_writes,
               (unsigned)diag.cap_fifo_min, (unsigned)diag.cap_fifo_max,
               (unsigned long)diag.iso_tx_pkts);
}

static void print_cpu_prof(void)
{
    cpu_prof_snapshot_t cpu;
    cpu_prof_measure_window(500u, &cpu);
    rx_dec_stats_t dec;
    audio_decoder_pipeline_get_stats(&dec);
    const uint32_t budget_pct_x10 = (dec.frame_budget_us > 0u)
        ? (uint32_t)(((uint64_t)dec.dec_avg_us * 1000ULL) / dec.frame_budget_us) : 0u;

    const uint32_t cur_mhz = cpu_oc_get_freq_mhz();
    float die_c = 0.0f;
    const bool tok = cpu_oc_get_temp_c(&die_c);
    cli_printf("\r\n=== RX Dual-Core CPU Profiler (%lu MHz, die=%.1f C, win=%lu ms) ===\r\n",
               (unsigned long)cur_mhz, tok ? (double)die_c : -99.0,
               (unsigned long)cpu.sample_window_ms);
    cli_printf("Core 0     : %u.%u%%\r\n", (unsigned)(cpu.core0_pct_x10 / 10u), (unsigned)(cpu.core0_pct_x10 % 10u));
    cli_printf("Core 1     : %u.%u%%\r\n", (unsigned)(cpu.core1_pct_x10 / 10u), (unsigned)(cpu.core1_pct_x10 % 10u));
    cli_printf("Total Avg  : %u.%u%%\r\n", (unsigned)(cpu.total_pct_x10 / 10u), (unsigned)(cpu.total_pct_x10 % 10u));
    cli_printf("Codec Time : %s @ %lu Hz avg=%lu us max=%lu us / budget=%lu us (%lu.%lu%%)\r\n",
               rx_codec_kind_str(dec.active_codec), (unsigned long)dec.sample_rate_hz,
               (unsigned long)dec.dec_avg_us, (unsigned long)dec.dec_max_us,
               (unsigned long)dec.frame_budget_us,
               (unsigned long)(budget_pct_x10 / 10u), (unsigned long)(budget_pct_x10 % 10u));
    cli_printf("Heap       : internal=%lu B (min=%lu B) | psram=%lu B\r\n",
               (unsigned long)cpu.free_internal_b, (unsigned long)cpu.min_internal_b,
               (unsigned long)cpu.free_psram_b);
    cli_printf("Top Tasks  :\r\n");
    for (uint8_t i = 0; i < cpu.top_count; i++) {
        cli_printf("  %-16s  core=%d  %3u.%u%%\r\n",
                   cpu.top[i].name, (int)cpu.top[i].core_id,
                   (unsigned)(cpu.top[i].pct_x10 / 10u), (unsigned)(cpu.top[i].pct_x10 % 10u));
    }
    cli_printf("\r\n");
}

static void handle_cdc_command(const char *raw)
{
    char buf[160];
    snprintf(buf, sizeof(buf), "%s", raw);
    char *cmd = buf;
    while (*cmd == ' ' || *cmd == '\t') cmd++;
    size_t len = strlen(cmd);
    while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\t')) {
        cmd[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        print_help();
    } else if (strcmp(cmd, "info") == 0) {
        print_info();
    } else if (strcmp(cmd, "stats") == 0) {
        print_stats();
    } else if (strcmp(cmd, "cpu") == 0) {
        print_cpu_prof();
    } else if (strcmp(cmd, "rf") == 0) {
        int8_t min_p = 0, max_p = 0;
        esp_err_t r_err = esp_bredr_tx_power_range_get(&min_p, &max_p);
        cli_printf("\r\n=== RF / PHY Diagnostics ===\r\n");
        cli_printf("PHY Version   : %s\r\n", get_phy_version_str());
        cli_printf("RF Cal Version: 0x%08lx | CalMode=%d\r\n",
                   (unsigned long)phy_get_rf_cal_version(),
                   (int)CONFIG_ESP_PHY_CALIBRATION_MODE);
        cli_printf("BR/EDR PwrRng : %s (min=%d dBm, max=%d dBm)\r\n",
                   esp_err_to_name(r_err), (int)min_p, (int)max_p);
        cli_printf("Kconfig Pwr   : PAGE=%d ISCAN=%d PSCAN=%d ACL_MAX=%d\r\n\r\n",
                   (int)CONFIG_BT_CTRL_BR_EDR_TX_PWR_PAGE,
                   (int)CONFIG_BT_CTRL_BR_EDR_TX_PWR_ISCAN,
                   (int)CONFIG_BT_CTRL_BR_EDR_TX_PWR_PSCAN,
                   (int)CONFIG_BT_CTRL_BR_EDR_TX_PWR_ACL_MAX);
    } else if (strcmp(cmd, "log") == 0) {
        char dump[257];
        size_t pos = 0;
        portENTER_CRITICAL(&s_log_mux);
        size_t total = s_log_len;
        size_t head = s_log_head;
        portEXIT_CRITICAL(&s_log_mux);
        cli_printf("\r\n=== Buffered ESP_LOG (%u bytes) ===\r\n", (unsigned)total);
        while (pos < total) {
            size_t chunk = total - pos;
            if (chunk > 256u) chunk = 256u;
            portENTER_CRITICAL(&s_log_mux);
            for (size_t i = 0; i < chunk; i++) {
                dump[i] = s_log_ring[(head + pos + i) % CONSOLE_LOG_CAP];
            }
            portEXIT_CRITICAL(&s_log_mux);
            dump[chunk] = '\0';
            cli_printf("%s", dump);
            pos += chunk;
        }
        cli_printf("\r\n=== End Log ===\r\n");
    } else if (strcmp(cmd, "log clear") == 0) {
        portENTER_CRITICAL(&s_log_mux);
        s_log_head = 0;
        s_log_len = 0;
        portEXIT_CRITICAL(&s_log_mux);
        cli_printf("Buffered ESP_LOG cleared.\r\n");
    } else if (strcmp(cmd, "events") == 0) {
        portENTER_CRITICAL(&s_evt_mux);
        const uint32_t cnt = s_evt_cnt;
        const uint32_t head = s_evt_head;
        portEXIT_CRITICAL(&s_evt_mux);
        cli_printf("\r\n=== Recent BT/BLE Events (%lu) ===\r\n", (unsigned long)cnt);
        for (uint32_t i = 0; i < cnt; i++) {
            char line[RX_EVT_LINE_LEN];
            portENTER_CRITICAL(&s_evt_mux);
            memcpy(line, s_evt_ring[(head + i) % RX_EVT_RING_CAP], sizeof(line));
            portEXIT_CRITICAL(&s_evt_mux);
            cli_printf("  %s\r\n", line);
        }
        cli_printf("\r\n");
    } else if (strcmp(cmd, "events clear") == 0) {
        portENTER_CRITICAL(&s_evt_mux);
        s_evt_head = 0;
        s_evt_cnt = 0;
        portEXIT_CRITICAL(&s_evt_mux);
        cli_printf("Event history cleared.\r\n");
    } else if (strcmp(cmd, "volmode") == 0 || strncmp(cmd, "volmode ", 8) == 0) {
        const char *arg = (strlen(cmd) > 8) ? (cmd + 8) : "";
        while (*arg == ' ') arg++;
        if (*arg == '\0') {
            cli_printf("RX VolMode: %s\r\n", audio_backend_a2dp_rx_get_vol_dsp_mode() ? "dsp" : "bypass");
        } else if (strcasecmp(arg, "bypass") == 0) {
            audio_backend_a2dp_rx_set_vol_dsp_mode(false);
            cli_printf("RX VolMode -> bypass (0 dB bit-perfect, saved to NVS)\r\n");
        } else if (strcasecmp(arg, "dsp") == 0) {
            audio_backend_a2dp_rx_set_vol_dsp_mode(true);
            cli_printf("RX VolMode -> dsp (AVRCP/VCS logarithmic gain active, saved to NVS)\r\n");
        } else {
            cli_printf("Usage: volmode [bypass|dsp]\r\n");
        }
    } else if (strcmp(cmd, "asrc") == 0 || strncmp(cmd, "asrc ", 5) == 0) {
        const char *arg = (strlen(cmd) > 5) ? (cmd + 5) : "";
        while (*arg == ' ') arg++;
        if (*arg == '\0') {
            cli_printf("ASRC mode : %s (s31_asrc HB71 + Adaptive 64x32/64x12 Q28 Kaiser Sinc)\r\n",
                       audio_backend_a2dp_rx_get_asrc_enable() ? "ON" : "OFF (bit-perfect async IN)");
        } else if (strcasecmp(arg, "on") == 0) {
            audio_backend_a2dp_rx_set_asrc_enable(true);
            cli_printf("ASRC -> ON (s31_asrc HB71 + Adaptive 64x32/12 Q28, constant USB packet size)\r\n");
        } else if (strcasecmp(arg, "off") == 0) {
            audio_backend_a2dp_rx_set_asrc_enable(false);
            cli_printf("ASRC -> OFF (bit-perfect same-rate Async IN)\r\n");
        } else {
            cli_printf("Usage: asrc [on|off]\r\n");
        }
    } else if (strcmp(cmd, "dsp") == 0 || strncmp(cmd, "dsp ", 4) == 0) {
        const char *arg = (strlen(cmd) > 4) ? (cmd + 4) : "";
        while (*arg == ' ') arg++;
        if (*arg == '\0') {
            s31_dspv2_cfg_t v2;
            audio_dsp_telemetry_t dt;
            audio_dsp_v2_get_config(&v2);
            audio_dsp_get_telemetry(&dt);
            cli_printf("\r\n=== RX Modular DSP V2 ===\r\n");
            cli_printf("Master    : %s | Preamp: %.1f dB | Rate: %lu Hz | Slots: %u/%u\r\n",
                       v2.master_enable ? "ON" : "BYPASS", (double)v2.preamp_db,
                       (unsigned long)dt.active_rate_hz, (unsigned)v2.slot_count,
                       (unsigned)S31_DSPV2_MAX_SLOTS);
            cli_printf("Timing    : avg=%lu us max=%lu us | PeakIn=%.1f/%.1f PeakOut=%.1f/%.1f CompGR=%.1f LimGR=%.1f dB\r\n",
                       (unsigned long)dt.avg_us, (unsigned long)dt.max_us,
                       (double)dt.peak_in_l_x10 * 0.1, (double)dt.peak_in_r_x10 * 0.1,
                       (double)dt.peak_out_l_x10 * 0.1, (double)dt.peak_out_r_x10 * 0.1,
                       (double)dt.comp_gr_x10 * 0.1, (double)dt.limiter_gr_x10 * 0.1);
            for (uint8_t i = 0; i < v2.slot_count && i < S31_DSPV2_MAX_SLOTS; i++) {
                cli_printf("  [%u] %-10s (%s) uid=%u \"%s\"\r\n",
                           (unsigned)i, audio_dsp_v2_mod_str(v2.slots[i].type),
                           v2.slots[i].enabled ? "ON " : "OFF",
                           (unsigned)v2.slots[i].uid, v2.slots[i].label);
            }
            cli_printf("\r\n");
        } else if (strcasecmp(arg, "on") == 0) {
            audio_dsp_set_master(true);
            cli_printf("RX DSP Master -> ON\r\n");
        } else if (strcasecmp(arg, "off") == 0) {
            audio_dsp_set_master(false);
            cli_printf("RX DSP Master -> BYPASS (0 dB)\r\n");
        } else if (strcasecmp(arg, "save") == 0) {
            cli_printf("RX DSP Save NVS: %s\r\n", esp_err_to_name(audio_dsp_v2_save_nvs()));
        } else if (strcasecmp(arg, "reset") == 0) {
            audio_dsp_v2_reset_defaults();
            cli_printf("RX DSP reset to flat defaults.\r\n");
        } else {
            cli_printf("Usage: dsp [on|off|save|reset]\r\n");
        }
    } else if (strncmp(cmd, "disc ", 5) == 0) {
        const char *arg = cmd + 5;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "on") == 0) {
            cli_printf("Discoverable ON: %s\r\n", esp_err_to_name(bt_a2dp_sink_app_set_discoverable(true)));
        } else if (strcasecmp(arg, "off") == 0) {
            cli_printf("Discoverable OFF: %s\r\n", esp_err_to_name(bt_a2dp_sink_app_set_discoverable(false)));
        } else {
            cli_printf("Usage: disc <on|off>\r\n");
        }
    } else if (strcmp(cmd, "reconnect") == 0) {
        cli_printf("Reconnect last peer: %s\r\n", esp_err_to_name(bt_a2dp_sink_app_reconnect_last()));
    } else if (strncmp(cmd, "autoconnect ", 12) == 0) {
        const char *arg = cmd + 12;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "on") == 0) {
            cli_printf("Auto-reconnect ON: %s\r\n", esp_err_to_name(bt_a2dp_sink_app_set_auto_reconnect(true)));
        } else if (strcasecmp(arg, "off") == 0) {
            cli_printf("Auto-reconnect OFF: %s\r\n", esp_err_to_name(bt_a2dp_sink_app_set_auto_reconnect(false)));
        } else {
            cli_printf("Usage: autoconnect <on|off>\r\n");
        }
    } else if (strcmp(cmd, "disconnect") == 0) {
        cli_printf("Disconnect: %s\r\n", esp_err_to_name(bt_a2dp_sink_app_disconnect()));
    } else if (strncmp(cmd, "vol ", 4) == 0) {
        int v = atoi(cmd + 4);
        if (v < 0) v = 0;
        if (v > 127) v = 127;
        esp_err_t err = bt_a2dp_sink_app_set_volume((uint8_t)v);
        cli_printf("AVRCP TG volume=%d notify: %s\r\n", v, esp_err_to_name(err));
    } else if (strncmp(cmd, "btn ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        uint8_t pt = 0xFFu;
        if (strcasecmp(arg, "play") == 0) pt = ESP_AVRC_PT_CMD_PLAY;
        else if (strcasecmp(arg, "pause") == 0) pt = ESP_AVRC_PT_CMD_PAUSE;
        else if (strcasecmp(arg, "next") == 0) pt = ESP_AVRC_PT_CMD_FORWARD;
        else if (strcasecmp(arg, "prev") == 0) pt = ESP_AVRC_PT_CMD_BACKWARD;
        else if (strcasecmp(arg, "stop") == 0) pt = ESP_AVRC_PT_CMD_STOP;
        else if (strcasecmp(arg, "volup") == 0) pt = ESP_AVRC_PT_CMD_VOL_UP;
        else if (strcasecmp(arg, "voldown") == 0) pt = ESP_AVRC_PT_CMD_VOL_DOWN;
        else if (strcasecmp(arg, "mute") == 0) pt = ESP_AVRC_PT_CMD_MUTE;
        else {
            cli_printf("Usage: btn <play|pause|next|prev|stop|volup|voldown|mute>\r\n");
            return;
        }
        esp_err_t err = bt_a2dp_sink_app_send_key(pt);
        cli_printf("AVRCP CT key '%s' (0x%02X): %s\r\n", arg, (unsigned)pt, esp_err_to_name(err));
    } else if (strcmp(cmd, "temp") == 0 || strcmp(cmd, "oc") == 0) {
        cpu_oc_info_t oc;
        cpu_oc_get_info(&oc);
        cli_printf("CPU Clock : CPLL=%lu MHz (fb=%u ref=%u) | Measured=%lu MHz | MEM=%lu SYS=%lu APB=%lu MHz\r\n",
                   (unsigned long)oc.target_mhz, (unsigned)oc.fb_div, (unsigned)oc.ref_div,
                   (unsigned long)oc.measured_mhz,
                   (unsigned long)oc.mem_mhz, (unsigned long)oc.sys_mhz, (unsigned long)oc.apb_mhz);
        cli_printf("Power/Die : HP_DBIAS=%u/31 | Die Temp=%s%.1f C\r\n",
                   (unsigned)oc.hp_dbias,
                   oc.temp_valid ? "" : "N/A ",
                   oc.temp_valid ? (double)oc.temp_c : 0.0);
    } else if (strncmp(cmd, "oc ", 3) == 0) {
        const char *arg = cmd + 3;
        while (*arg == ' ') arg++;
        if (strncmp(arg, "stress", 6) == 0) {
            uint32_t sec = 5u;
            const char *p = arg + 6;
            while (*p == ' ') p++;
            if (*p != '\0') sec = (uint32_t)strtoul(p, NULL, 10);
            cli_printf("Running dual-core CPU+FPU+SRAM stress test for %lu s @ %lu MHz...\r\n",
                       (unsigned long)sec, (unsigned long)cpu_oc_get_freq_mhz());
            cpu_oc_stress_result_t res;
            if (cpu_oc_run_stress(sec, &res) == ESP_OK) {
                cli_printf("STRESS %s: dur=%lu ms, iters=%lu, errors=%lu, meas=%lu MHz, die=%.1f->%.1f C\r\n",
                           res.passed ? "PASS" : "FAIL",
                           (unsigned long)res.duration_ms, (unsigned long)res.iterations,
                           (unsigned long)res.errors, (unsigned long)res.measured_mhz,
                           (double)res.temp_start_c, (double)res.temp_peak_c);
            } else {
                cli_printf("STRESS ERROR\r\n");
            }
        } else if (strncmp(arg, "dbias", 5) == 0) {
            const char *p = arg + 5;
            while (*p == ' ') p++;
            uint32_t d = (uint32_t)strtoul(p, NULL, 10);
            esp_err_t err = cpu_oc_set_dbias((uint8_t)d);
            cli_printf("Set HP_DBIAS=%lu -> %s (readback=%u)\r\n",
                       (unsigned long)d, esp_err_to_name(err), (unsigned)cpu_oc_get_dbias());
        } else {
            uint32_t mhz = (uint32_t)strtoul(arg, NULL, 10);
            esp_err_t err = cpu_oc_set_freq_mhz(mhz);
            cpu_oc_info_t oc;
            cpu_oc_get_info(&oc);
            cli_printf("OC -> %lu MHz: %s | reg=%lu MHz meas=%lu MHz (MEM=%lu SYS=%lu APB=%lu) dbias=%u die=%.1f C\r\n",
                       (unsigned long)mhz, esp_err_to_name(err),
                       (unsigned long)oc.target_mhz, (unsigned long)oc.measured_mhz,
                       (unsigned long)oc.mem_mhz, (unsigned long)oc.sys_mhz, (unsigned long)oc.apb_mhz,
                       (unsigned long)oc.hp_dbias, oc.temp_valid ? (double)oc.temp_c : -99.0);
        }
    } else if (strcmp(cmd, "ble") == 0 || strcmp(cmd, "ble status") == 0) {
        ble_audio_rx_status_t bs;
        bt_le_audio_rx_get_status(&bs);
        cli_printf("\r\n=== BLE Audio (BAP Unicast Server) ===\r\n");
        cli_printf("Init/Adv   : init=%u adv_en=%u adv_act=%u | conn=%u (hdl=%u) stream=%u\r\n",
                   (unsigned)bs.initialized, (unsigned)bs.adv_enabled, (unsigned)bs.adv_active,
                   (unsigned)bs.connected, (unsigned)bs.conn_handle, (unsigned)bs.streaming);
        if (bs.connected) {
            cli_printf("Peer       : %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                       bs.peer_addr_msb[0], bs.peer_addr_msb[1], bs.peer_addr_msb[2],
                       bs.peer_addr_msb[3], bs.peer_addr_msb[4], bs.peer_addr_msb[5]);
        }
        if (bs.streaming) {
            cli_printf("Active     : %s @ %lu Hz, %.1f ms, %u B/ch, %u CIS (%u ch)\r\n",
                       bt_le_audio_rx_codec_str(bs.active_codec), (unsigned long)bs.sample_rate_hz,
                       (double)bs.frame_us / 1000.0, (unsigned)bs.frame_bytes,
                       (unsigned)bs.active_cis_cnt, (unsigned)bs.channels);
        }
        cli_printf("RX Stats   : sdus=%llu dec=%llu plc=%lu drops=%lu err=%lu | dec=%lu/%lu us\r\n\r\n",
                   (unsigned long long)bs.rx_sdus, (unsigned long long)bs.dec_frames,
                   (unsigned long)bs.plc_frames, (unsigned long)bs.rx_drops,
                   (unsigned long)bs.dec_errors, (unsigned long)bs.dec_avg_us,
                   (unsigned long)bs.dec_max_us);
    } else if (strncmp(cmd, "ble ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "adv on") == 0) {
            esp_err_t err = bt_le_audio_rx_set_adv(true);
            cli_printf("BLE Audio advertising ON: %s\r\n", esp_err_to_name(err));
        } else if (strcasecmp(arg, "adv off") == 0) {
            esp_err_t err = bt_le_audio_rx_set_adv(false);
            cli_printf("BLE Audio advertising OFF: %s\r\n", esp_err_to_name(err));
        } else if (strcasecmp(arg, "disconnect") == 0) {
            esp_err_t err = bt_le_audio_rx_disconnect();
            cli_printf("BLE Audio disconnect: %s\r\n", esp_err_to_name(err));
        } else {
            cli_printf("Usage: ble <status|adv on|adv off|disconnect>\r\n");
        }
    } else if (strcmp(cmd, "bonds") == 0) {
        int bt_n = esp_bt_gap_get_bond_device_num();
        int le_n = esp_ble_get_bond_device_num();
        cli_printf("\r\n=== Bonded Devices (BR/EDR=%d, BLE=%d) ===\r\n", bt_n, le_n);
        if (bt_n > 0) {
            esp_bd_addr_t list[16];
            int cnt = (bt_n > 16) ? 16 : bt_n;
            if (esp_bt_gap_get_bond_device_list(&cnt, list) == ESP_OK) {
                for (int i = 0; i < cnt; i++) {
                    cli_printf("  [BR %d] %02X:%02X:%02X:%02X:%02X:%02X\r\n", i,
                               list[i][0], list[i][1], list[i][2], list[i][3], list[i][4], list[i][5]);
                }
            }
        }
        if (le_n > 0) {
            esp_ble_bond_dev_t list[16];
            int cnt = (le_n > 16) ? 16 : le_n;
            if (esp_ble_get_bond_device_list(&cnt, list) == ESP_OK) {
                for (int i = 0; i < cnt; i++) {
                    cli_printf("  [LE %d] %02X:%02X:%02X:%02X:%02X:%02X (type=%u key_mask=0x%02x)\r\n", i,
                               list[i].bd_addr[0], list[i].bd_addr[1], list[i].bd_addr[2],
                               list[i].bd_addr[3], list[i].bd_addr[4], list[i].bd_addr[5],
                               (unsigned)list[i].bd_addr_type, (unsigned)list[i].bond_key.key_mask);
                }
            }
        }
        cli_printf("\r\n");
    } else if (strcmp(cmd, "clearbond") == 0) {
        int bt_n = esp_bt_gap_get_bond_device_num();
        int le_n = esp_ble_get_bond_device_num();
        int bt_rm = 0, le_rm = 0;
        if (bt_n > 0) {
            esp_bd_addr_t list[16];
            int cnt = (bt_n > 16) ? 16 : bt_n;
            if (esp_bt_gap_get_bond_device_list(&cnt, list) == ESP_OK) {
                for (int i = 0; i < cnt; i++) {
                    if (esp_bt_gap_remove_bond_device(list[i]) == ESP_OK) bt_rm++;
                }
            }
        }
        if (le_n > 0) {
            esp_ble_bond_dev_t list[16];
            int cnt = (le_n > 16) ? 16 : le_n;
            if (esp_ble_get_bond_device_list(&cnt, list) == ESP_OK) {
                for (int i = 0; i < cnt; i++) {
                    if (esp_ble_remove_bond_device(list[i].bd_addr) == ESP_OK) le_rm++;
                }
            }
        }
        cli_printf("Cleared bonds: BR/EDR=%d/%d, BLE=%d/%d\r\n", bt_rm, bt_n, le_rm, le_n);
    } else if (strcmp(cmd, "paniclog") == 0) {
        panic_capture_dump(cli_printf);
    } else if (strcmp(cmd, "paniclog clear") == 0) {
        panic_capture_clear();
        cli_printf("Panic log cleared.\r\n");
    } else if (strcmp(cmd, "iap") == 0 || strcmp(cmd, "loader") == 0) {
        cli_printf("Rebooting into Factory USB IAP Bootloader...\r\n");
        clean_reboot_prepare();
        s31_iap_reboot_to_loader();
    } else if (strcmp(cmd, "romdl") == 0) {
        cli_printf("Entering ESP32-S31 ROM USBHS Download Mode...\r\n");
        clean_reboot_prepare();
        s31_iap_reboot_to_rom_download();
    } else if (strcmp(cmd, "reboot") == 0) {
        cli_printf("Rebooting...\r\n");
        clean_reboot_prepare();
        esp_restart();
    } else {
        cli_printf("Unknown command '%s'. Type 'help'.\r\n", cmd);
    }
}

static EXT_RAM_BSS_ATTR uint8_t s_vnd_rx[2048];
static EXT_RAM_BSS_ATTR uint8_t s_vnd_tx[2048];

static void process_vendor_iap(void)
{
    if (!tud_vendor_mounted() || tud_vendor_available() < S31_IAP_HDR_SIZE) {
        return;
    }

    uint32_t n = tud_vendor_read(s_vnd_rx, sizeof(s_vnd_rx));
    if (n < S31_IAP_HDR_SIZE || s_vnd_rx[0] != S31_IAP_MAGIC0 || s_vnd_rx[1] != S31_IAP_MAGIC1) {
        return;
    }

    s31_iap_hdr_t req, rep;
    memcpy(&req, s_vnd_rx, sizeof(req));
    const uint32_t need = (uint32_t)S31_IAP_HDR_SIZE + (uint32_t)req.len;
    if (need <= sizeof(s_vnd_rx)) {
        for (int w = 0; w < 20 && n < need; w++) {
            vTaskDelay(pdMS_TO_TICKS(1));
            n += tud_vendor_read(s_vnd_rx + n, sizeof(s_vnd_rx) - n);
        }
    }
    memset(&rep, 0, sizeof(rep));
    rep.magic[0] = S31_IAP_MAGIC0;
    rep.magic[1] = S31_IAP_MAGIC1;
    rep.op       = (uint8_t)(req.op | 0x80u);
    rep.seq      = req.seq;

    uint16_t plen = 0;
    bool reboot_iap = false;
    bool reboot_romdl = false;

    if (req.op == S31_OP_INFO) {
        s31_iap_info_t info;
        memset(&info, 0, sizeof(info));
        info.proto_ver    = S31_IAP_PROTO_VER;
        info.run_mode     = S31_MODE_USER_APP;
        info.active_slot  = s_running_slot;
        info.running_slot = s_running_slot;
        info.sd_present   = 0u;
        info.fw_version   = S31_IAP_FW_VER_U32;
        uint32_t flash_sz = 0;
        (void)esp_flash_get_size(NULL, &flash_sz);
        info.flash_size   = flash_sz;
#if CONFIG_SPIRAM
        info.psram_size   = (uint32_t)esp_psram_get_size();
#endif
        strncpy(info.chip_name, "ESP32-S31", sizeof(info.chip_name) - 1u);
        const esp_app_desc_t *d = esp_app_get_description();
        if (d) {
            snprintf(info.app_name, sizeof(info.app_name), "%s", d->project_name);
            snprintf(info.app_ver, sizeof(info.app_ver), "%s", d->version);
        }
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &info, sizeof(info));
        plen     = sizeof(info);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_LOADER) {
        rep.arg0   = S31_ST_OK;
        reboot_iap = true;
    } else if (req.op == S31_OP_ROM_DL) {
        rep.arg0     = S31_ST_OK;
        reboot_romdl = true;
    } else if (req.op == S31_OP_ECHO && req.len <= 128u && (size_t)(S31_IAP_HDR_SIZE + req.len) <= n) {
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, s_vnd_rx + S31_IAP_HDR_SIZE, req.len);
        plen     = req.len;
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_SYS_TELEM) {
        cpu_prof_snapshot_t cpu;
        rx_dec_stats_t dec;
        ble_audio_rx_status_t bs;
        a2dp_rx_backend_info_t rxb;
        cpu_oc_info_t oc;
        audio_dsp_telemetry_t dt;
        cpu_prof_get_fast_snapshot(&cpu);
        audio_decoder_pipeline_get_stats(&dec);
        bt_le_audio_rx_get_status(&bs);
        audio_backend_a2dp_rx_get_info(&rxb);
        cpu_oc_get_info(&oc);
        audio_dsp_get_telemetry(&dt);

        s31_ctrl_sys_telem_t out;
        memset(&out, 0, sizeof(out));
        out.core0_pct_x10    = cpu.core0_pct_x10;
        out.core1_pct_x10    = cpu.core1_pct_x10;
        out.total_pct_x10    = cpu.total_pct_x10;
        out.die_temp_x10     = oc.temp_valid ? (int16_t)(oc.temp_c * 10.0f) : -990;
        out.cpu_mhz          = (uint16_t)oc.measured_mhz;
        out.dsp_active       = dt.master_enable ? 1u : 0u;
        if (bs.streaming) {
            out.enc_avg_us      = bs.dec_avg_us;
            out.enc_max_us      = bs.dec_max_us;
            out.frame_budget_us = bs.frame_us;
        } else {
            out.enc_avg_us      = dec.dec_avg_us;
            out.enc_max_us      = dec.dec_max_us;
            out.frame_budget_us = dec.frame_budget_us;
        }
        out.dsp_avg_us       = dt.avg_us;
        out.dsp_max_us       = dt.max_us;
        out.dsp_rate_hz      = dt.active_rate_hz;
        out.peak_in_l_x10    = dt.peak_in_l_x10;
        out.peak_in_r_x10    = dt.peak_in_r_x10;
        out.peak_out_l_x10   = dt.peak_out_l_x10;
        out.peak_out_r_x10   = dt.peak_out_r_x10;
        out.lim_gr_x10       = dt.limiter_gr_x10;
        out.comp_gr_x10      = dt.comp_gr_x10;
        out.free_internal_b  = cpu.free_internal_b;
        out.free_psram_b     = cpu.free_psram_b;
        out.tx_pkts_ok       = (uint32_t)rxb.rx_frames;
        out.tx_drops         = dec.dec_errors + dec.pkt_drops + bs.dec_errors;
        out.ring_used_b      = rxb.ring_used_bytes;
        out.ring_cap_b       = 262144u;
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &out, sizeof(out));
        plen     = (uint16_t)sizeof(out);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_RX_STATUS) {
        bt_a2dp_sink_status_t st;
        ble_audio_rx_status_t bs;
        a2dp_rx_backend_info_t rxb;
        rx_dec_stats_t dec;
        bt_a2dp_sink_app_get_status(&st);
        bt_le_audio_rx_get_status(&bs);
        audio_backend_a2dp_rx_get_info(&rxb);
        audio_decoder_pipeline_get_stats(&dec);

        s31_ctrl_rx_status_t out;
        memset(&out, 0, sizeof(out));
        out.classic_connected = st.connected ? 1u : 0u;
        out.classic_streaming = st.streaming ? 1u : 0u;
        out.classic_codec     = (uint8_t)st.active_codec;
        out.discoverable      = st.discoverable ? 1u : 0u;
        out.auto_reconnect    = st.auto_reconnect ? 1u : 0u;
        out.vol_dsp_mode      = audio_backend_a2dp_rx_get_vol_dsp_mode() ? 1u : 0u;
        out.avrc_vol          = st.avrc_vol;
        out.ble_streaming     = bs.streaming ? 1u : 0u;
        out.ble_connected     = bs.connected ? 1u : 0u;
        out.ble_is_lc3plus    = (bs.active_codec == BLE_RX_CODEC_LC3PLUS) ? 1u : 0u;
        out.ble_cis_count     = bs.active_cis_cnt;
        out.usb_cap_active    = rxb.cap_active ? 1u : 0u;
        out.bt_rate_hz        = st.sample_rate_hz ? st.sample_rate_hz : rxb.a2dp_rate_hz;
        out.usb_cap_rate_hz   = rxb.cap_rate_hz;
        out.ble_rate_hz       = bs.sample_rate_hz;
        out.ble_frame_us      = bs.frame_us;
        out.asrc_trim_ppm     = rxb.asrc_trim_ppm;
        out.rx_frames_lo      = (uint32_t)rxb.rx_frames;
        out.rx_errors         = dec.dec_errors + dec.pkt_drops + bs.dec_errors;
        memcpy(out.peer_bda, st.peer_bda, 6u);
        const uint8_t *own = esp_bt_dev_get_address();
        if (own) memcpy(out.own_bda, own, 6u);
        strlcpy(out.peer_name, st.peer_name, sizeof(out.peer_name));

        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &out, sizeof(out));
        plen     = (uint16_t)sizeof(out);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_RX_CTRL) {
        esp_err_t err = ESP_OK;
        switch (req.arg0) {
        case 0u: audio_backend_a2dp_rx_set_vol_dsp_mode(req.arg1 != 0u); break;
        case 1u: err = bt_a2dp_sink_app_set_discoverable(req.arg1 != 0u); break;
        case 2u: err = bt_a2dp_sink_app_set_auto_reconnect(req.arg1 != 0u); break;
        case 3u: err = bt_a2dp_sink_app_disconnect(); break;
        case 4u: err = bt_a2dp_sink_app_reconnect_last(); break;
        case 5u: err = bt_le_audio_rx_set_adv(req.arg1 != 0u); break;
        case 6u: err = bt_le_audio_rx_disconnect(); break;
        default: err = ESP_ERR_INVALID_ARG; break;
        }
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_DSP_GET) {
        s31_dsp_config_t dc;
        audio_dsp_get_config(&dc);
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &dc, sizeof(dc));
        plen     = (uint16_t)sizeof(dc);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_DSP_SET) {
        if (req.len == sizeof(s31_dsp_config_t) && (size_t)(S31_IAP_HDR_SIZE + sizeof(s31_dsp_config_t)) <= n) {
            s31_dsp_config_t dc;
            memcpy(&dc, s_vnd_rx + S31_IAP_HDR_SIZE, sizeof(dc));
            esp_err_t err = audio_dsp_set_config(&dc);
            rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_BAD_REQUEST;
        } else {
            rep.arg0 = S31_ST_BAD_REQUEST;
        }
    } else if (req.op == S31_OP_DSP_SAVE) {
        esp_err_t err = ESP_OK;
        if (req.arg0 == 0u) err = audio_dsp_save_nvs();
        else if (req.arg0 == 1u) audio_dsp_reset_defaults();
        else if (req.arg0 == 2u) err = audio_dsp_load_nvs();
        else err = ESP_ERR_INVALID_ARG;
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_DSPV2_GET) {
        s31_dspv2_cfg_t v2;
        audio_dsp_v2_get_config(&v2);
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &v2, sizeof(v2));
        plen     = (uint16_t)sizeof(v2);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_DSPV2_SET) {
        if (req.len == sizeof(s31_dspv2_cfg_t) && (size_t)(S31_IAP_HDR_SIZE + sizeof(s31_dspv2_cfg_t)) <= n) {
            s31_dspv2_cfg_t v2;
            memcpy(&v2, s_vnd_rx + S31_IAP_HDR_SIZE, sizeof(v2));
            esp_err_t err = audio_dsp_v2_set_config(&v2);
            rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_BAD_REQUEST;
        } else {
            rep.arg0 = S31_ST_BAD_REQUEST;
        }
    } else if (req.op == S31_OP_DSPV2_SAVE) {
        esp_err_t err = ESP_OK;
        if (req.arg0 == 0u) err = audio_dsp_v2_save_nvs();
        else if (req.arg0 == 1u) audio_dsp_v2_reset_defaults();
        else if (req.arg0 == 2u) err = audio_dsp_v2_load_nvs();
        else err = ESP_ERR_INVALID_ARG;
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_CLI_EXEC) {
        if (req.len > 0u && req.len < 150u && (size_t)(S31_IAP_HDR_SIZE + req.len) <= n) {
            char cmd_buf[160];
            memcpy(cmd_buf, s_vnd_rx + S31_IAP_HDR_SIZE, req.len);
            cmd_buf[req.len] = '\0';
            s_cli_cap_buf = (char *)(s_vnd_tx + S31_IAP_HDR_SIZE);
            s_cli_cap_len = 0u;
            s_cli_cap_max = sizeof(s_vnd_tx) - S31_IAP_HDR_SIZE - 1u;
            handle_cdc_command(cmd_buf);
            s_cli_cap_buf[s_cli_cap_len] = '\0';
            plen = (uint16_t)s_cli_cap_len;
            s_cli_cap_buf = NULL;
            s_cli_cap_len = 0u;
            s_cli_cap_max = 0u;
            rep.arg0 = S31_ST_OK;
            rep.arg1 = plen;
        } else {
            rep.arg0 = S31_ST_BAD_REQUEST;
        }
    } else {
        rep.arg0 = S31_ST_LOADER_ONLY;
    }

    rep.len = plen;
    memcpy(s_vnd_tx, &rep, sizeof(rep));
    const uint32_t total_tx = S31_IAP_HDR_SIZE + plen;
    uint32_t sent = 0;
    for (int w = 0; w < 20 && sent < total_tx; w++) {
        uint32_t chunk = tud_vendor_write(s_vnd_tx + sent, total_tx - sent);
        sent += chunk;
        (void)tud_vendor_write_flush();
        if (sent < total_tx) vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (reboot_iap) {
        vTaskDelay(pdMS_TO_TICKS(80));
        clean_reboot_prepare();
        s31_iap_reboot_to_loader();
    } else if (reboot_romdl) {
        vTaskDelay(pdMS_TO_TICKS(80));
        clean_reboot_prepare();
        s31_iap_reboot_to_rom_download();
    }
}

static void console_task(void *arg)
{
    (void)arg;
    bool prev_cdc = false;

    while (1) {
        process_vendor_iap();

        const bool cdc_up = tud_cdc_connected();
        if (cdc_up && !prev_cdc) {
            vTaskDelay(pdMS_TO_TICKS(40));
            cli_printf("\r\nESP32-S31 A2DP RX (Official SBC Sink) Console ready. Type 'help'.\r\n> ");
        }
        prev_cdc = cdc_up;

        while (tud_cdc_available() > 0u) {
            uint8_t ch = 0;
            if (tud_cdc_read(&ch, 1u) != 1u) {
                break;
            }
            if (ch == '\r' || ch == '\n') {
                cli_printf("\r\n");
                s_line[s_line_len] = '\0';
                handle_cdc_command(s_line);
                s_line_len = 0u;
                cli_printf("> ");
            } else if (ch == 0x08u || ch == 0x7Fu) {
                if (s_line_len > 0u) {
                    s_line_len--;
                    cli_printf("\b \b");
                }
            } else if (ch >= 0x20u && ch < 0x7Fu && s_line_len + 1u < sizeof(s_line)) {
                s_line[s_line_len++] = (char)ch;
                if (s_cdc_mtx) xSemaphoreTake(s_cdc_mtx, portMAX_DELAY);
                tud_cdc_write(&ch, 1u);
                tud_cdc_write_flush();
                if (s_cdc_mtx) xSemaphoreGive(s_cdc_mtx);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

esp_err_t rx_console_init(void)
{
    s_cdc_mtx = xSemaphoreCreateMutex();
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run && run->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN &&
        run->subtype < ESP_PARTITION_SUBTYPE_APP_OTA_MAX) {
        s_running_slot = (uint8_t)(run->subtype - ESP_PARTITION_SUBTYPE_APP_OTA_MIN);
    }
    ESP_LOGI(TAG, "Starting CDC/WinUSB console (running in ota_%u)", (unsigned)s_running_slot);

    if (xTaskCreatePinnedToCore(console_task, "rx_cli", 10240, NULL, 5, NULL, 0) != pdPASS) {
        return ESP_FAIL;
    }
    return ESP_OK;
}
