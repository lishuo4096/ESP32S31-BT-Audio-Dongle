/*
 * CDC-ACM Interactive Bluetooth A2DP TX Console & WinUSB IAP Control Channel
 *
 * Commands:
 *   help                                  - Show command list
 *   info                                  - USB / BT / Codec / Memory summary
 *   stats [reset]                         - UAC2 ISO + Encoder + TX statistics
 *   scan [sec|stop]                       - Classic BT inquiry scan
 *   list                                  - List discovered devices
 *   connect <idx|XX:XX:XX:XX:XX:XX>       - Connect A2DP sink device
 *   disconnect                            - Disconnect current A2DP sink
 *   paired                                - List bonded devices
 *   unpair <XX:XX:XX:XX:XX:XX|all>        - Remove bonded device(s)
 *   caps                                  - Inspect peer sink SEP codec capabilities
 *   codec <auto|ldac|aac|sbc> [rate] [hq|sq|mq]
 *   ldac <hq|sq|mq>                       - Live switch LDAC quality bitrate
 *   stream <start|stop>                   - Start/suspend A2DP audio stream
 *   source <usb|tone>                     - Select USB PCM or built-in 440 Hz tone
 *   vol <0..127>                          - Set AVRCP absolute volume
 *   disc <on|off>                         - Toggle Classic BT discoverable mode
 *   rf                                    - Show PHY version & BR/EDR TX power
 *   log [clear]                           - Dump or clear buffered ESP_LOG output
 *   paniclog [clear]                      - Show/clear RTC_NOINIT panic dump
 *   iap / loader / reboot                 - Reboot to IAP Bootloader / reboot
 */

#include "uac2_console.h"
#include "uac2_config.h"
#include "uac2_device.h"
#include "uac2_iso_probe.h"
#include "uac2_led.h"
#include "audio_dsp.h"
#include "audio_encoder_pipeline.h"
#include "bt_a2dp_mgr.h"
#include "bt_le_audio_tx.h"
#include "bt_a2dp_ldac_ext.h"
#include "cpu_oc.h"
#include "cpu_prof.h"
#include "panic_capture.h"
#include "s31_ctrl_proto.h"
#include "s31_iap_proto.h"
#include "s31_iap_boot.h"
#include "tusb.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_flash.h"
#include "esp_gap_bt_api.h"
#include "esp_gap_ble_api.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_phy_init.h"
#include "esp_private/phy.h"
#include "esp_psram.h"
#include "esp_system.h"

static const char *TAG = "a2dp_cli";

static uint8_t s_running_slot = 0xFFu;
static char    s_line[160];
static size_t  s_line_len = 0;
static SemaphoreHandle_t s_cdc_mtx = NULL;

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

void uac2_console_capture_init(void)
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

void uac2_console_log_line(const char *line)
{
    if (line == NULL) {
        return;
    }
    cli_printf("\r\n%s\r\n> ", line);
}

static bool parse_bda(const char *str, esp_bd_addr_t out)
{
    if (str == NULL || out == NULL) {
        return false;
    }
    unsigned int b[6] = { 0 };
    if (sscanf(str, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6 ||
        sscanf(str, "%x-%x-%x-%x-%x-%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
        for (int i = 0; i < 6; i++) {
            if (b[i] > 0xFFu) return false;
            out[i] = (uint8_t)b[i];
        }
        return true;
    }
    return false;
}

static void clean_reboot_prepare(void)
{
    uac2_led_set_state(UAC2_LED_REBOOTING);
    (void)bt_le_audio_tx_stream_stop();
    audio_encoder_pipeline_stop();
    vTaskDelay(pdMS_TO_TICKS(50));
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(80));
}

static void print_help(void)
{
    cli_printf("\r\n=== ESP32-S31 A2DP TX USB Dongle Console ===\r\n");
    cli_printf("  help                             - Show this help\r\n");
    cli_printf("  info                             - Board, USB, BT & negotiated codec summary\r\n");
    cli_printf("  stats [reset]                    - USB ISO, Ring, Encoder, CPU & A2DP TX counters\r\n");
    cli_printf("  cpu                              - Live dual-core CPU load & per-task breakdown\r\n");
    cli_printf("  oc [320|340|360|380|400|stress [s]|dbias <24..31>] - Runtime CPLL overclock & stress\r\n");
    cli_printf("  temp                             - Show CPU clock, dbias & internal die temperature\r\n");
    cli_printf("  scan [sec|stop]                  - Start Classic BT inquiry scan (default 8s)\r\n");
    cli_printf("  list                             - List cached discovered BT devices\r\n");
    cli_printf("  connect <idx|MAC>                - Connect to scanned device index or MAC\r\n");
    cli_printf("  disconnect                       - Disconnect current A2DP sink\r\n");
    cli_printf("  paired                           - List bonded BT devices\r\n");
    cli_printf("  mem                              - List NVS remembered devices (with CoD category)\r\n");
    cli_printf("  forget <MAC|all>                 - Remove remembered device(s) & BT bonds\r\n");
    cli_printf("  unpair <MAC|all>                 - Delete bonded BT device(s)\r\n");
    cli_printf("  caps                             - Show peer sink SEP codec capabilities\r\n");
    cli_printf("  codec <auto|ldac|lhdc|aptxhd|aptx|aptxll|aac|sbc|lc3|lc3plus> [rate] [param]\r\n");
    cli_printf("                                   - Switch Classic A2DP or Dual-Mode BLE Audio codec\r\n");
    cli_printf("  ldac <hq|sq|mq>                  - Live switch LDAC quality mode\r\n");
    cli_printf("  lhdc <256|320|400|500|900|1000|auto> - Live switch LHDC V5 bitrate / ABR\r\n");
    cli_printf("  aac <kbps:24..320> [cbr|vbr] [force] - Live set AAC bitrate & CBR/VBR mode\r\n");
    cli_printf("  sbc <bitpool:2..76> [js|dual]    - Set SBC bitpool & JointStereo/Dual-Ch(XQ)\r\n");
    cli_printf("  stream <start|stop>              - Start or suspend A2DP media stream\r\n");
    cli_printf("  source <usb|tone>                - Select USB audio or 440 Hz test tone\r\n");
    cli_printf("  vol <0..127>                     - Set AVRCP absolute volume\r\n");
    cli_printf("  hid <play|next|prev|stop|volup|voldown|mute> - Send HID Consumer key\r\n");
    cli_printf("  ble <status|scan [s|stop]|list|connect <idx|MAC> [idx2|MAC2]|disconnect>\r\n");
    cli_printf("  ble codec <lc3|lc3plus> [48000|96000] [10|7.5|5] [kbps]\r\n");
    cli_printf("  ble stream <start|stop>          - BLE Audio BAP Unicast Client control\r\n");
    cli_printf("  dsp [on|off|reset|save|eq <0..9> <peak|lshelf|hshelf|lpf|hpf|bpf|notch> <Hz> <dB> <Q>]\r\n");
    cli_printf("  dsp <vbass|exciter|limiter> <on|off> [p1] [p2] [p3] | dsp preamp <dB>\r\n");
    cli_printf("  disc <on|off>                    - Toggle Classic BT discoverable mode\r\n");
    cli_printf("  autoreconn [cycle|last|off|resume] - Active Master auto-reconnect mode (NVS)\r\n");
    cli_printf("  rf                               - Show PHY version & BR/EDR TX power\r\n");
    cli_printf("  log [clear]                      - Dump or clear buffered ESP_LOG output\r\n");
    cli_printf("  paniclog [clear]                 - Show or clear RTC_NOINIT panic capture\r\n");
    cli_printf("  iap / loader                     - Reboot into Factory USB IAP Bootloader\r\n");
    cli_printf("  reboot                           - Soft restart\r\n\r\n");
}

static const char *link_state_str(bt_link_state_t s)
{
    switch (s) {
    case BT_LINK_IDLE:          return "IDLE";
    case BT_LINK_CONNECTING:    return "CONNECTING";
    case BT_LINK_CONNECTED:     return "CONNECTED";
    case BT_LINK_DISCONNECTING: return "DISCONNECTING";
    default:                    return "?";
    }
}

static const char *media_state_str(bt_media_state_t s)
{
    switch (s) {
    case BT_MEDIA_IDLE:     return "IDLE";
    case BT_MEDIA_STARTING: return "STARTING";
    case BT_MEDIA_STARTED:  return "STARTED";
    case BT_MEDIA_STOPPING: return "STOPPING";
    default:                return "?";
    }
}

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "OTHER";
    }
}

static void print_info(void)
{
    uac2_diag_snapshot_t diag;
    uac2_device_get_diag(&diag);
    bt_a2dp_status_t bt;
    bt_a2dp_mgr_get_status(&bt);
    const esp_app_desc_t *app = esp_app_get_description();
    uint32_t flash_sz = 0;
    (void)esp_flash_get_size(NULL, &flash_sz);
    const uint8_t *own = esp_bt_dev_get_address();

    cli_printf("\r\n=== Device Info ===\r\n");
    cli_printf("App       : %s (%s) | Slot: ota_%u | Reset: %s (%d)\r\n",
               app ? app->project_name : "?",
               app ? app->version : "?",
               (unsigned)s_running_slot,
               reset_reason_str(esp_reset_reason()), (int)esp_reset_reason());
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
    uint32_t hid_sent = 0, ac_int_sent = 0;
    uac2_device_get_ctrl_stats(&hid_sent, &ac_int_sent);
    cli_printf("UAC2 Play : active=%u alt=%u %lu Hz / %u-bit mute=%u vol=%.1f dB (AC_INT=%lu HID=%lu)\r\n",
               (unsigned)diag.play_active, (unsigned)diag.play_alt,
               (unsigned long)diag.play_rate, (unsigned)diag.play_bits,
               (unsigned)diag.play_mute, (double)diag.play_vol_q8 / 256.0,
               (unsigned long)ac_int_sent, (unsigned long)hid_sent);
    cli_printf("UAC2 Mic  : active=%u alt=%u %lu Hz / %u-bit\r\n",
               (unsigned)diag.cap_active, (unsigned)diag.cap_alt,
               (unsigned long)diag.cap_rate, (unsigned)diag.cap_bits);
    if (own) {
        cli_printf("Own BDA   : %02X:%02X:%02X:%02X:%02X:%02X | Scanning=%u | AutoReconn=%s%s\r\n",
                   own[0], own[1], own[2], own[3], own[4], own[5], (unsigned)bt.scanning,
                   bt_autoreconn_mode_str(bt_a2dp_mgr_get_autoreconn_mode()),
                   bt_a2dp_mgr_is_autoreconn_paused() ? "(paused)" : "");
    }
    cli_printf("A2DP Link : %s | Media: %s | Source: %s\r\n",
               link_state_str(bt.link_state),
               media_state_str(bt.media_state),
               audio_encoder_pipeline_get_source() == AUDIO_PIPE_SRC_TONE ? "TONE (440Hz)" : "USB");
    if (bt.link_state == BT_LINK_CONNECTED) {
        cli_printf("Peer      : %02X:%02X:%02X:%02X:%02X:%02X (%s) [%s] hdl=%u mtu=%u delay=%u.%u ms\r\n",
                   bt.peer_bda[0], bt.peer_bda[1], bt.peer_bda[2],
                   bt.peer_bda[3], bt.peer_bda[4], bt.peer_bda[5],
                   bt.peer_name[0] ? bt.peer_name : "-",
                   bt_cod_category_str(bt.peer_cod),
                   (unsigned)bt.conn_hdl, (unsigned)bt.audio_mtu,
                   (unsigned)(bt.delay_tenth_ms / 10u), (unsigned)(bt.delay_tenth_ms % 10u));
        cli_printf("BT Codec  : %s @ %lu Hz, %u ch, %lu bps (LDAC=%s, LHDC=%s, AAC=%luk %s%s)\r\n",
                   bt_codec_kind_str(bt.active_codec),
                   (unsigned long)bt.sample_rate_hz,
                   (unsigned)bt.channels,
                   (unsigned long)bt.bitrate_bps,
                   bt_ldac_eqmid_str(bt.ldac_eqmid),
                   bt_lhdc_quality_str(bt.lhdc_quality),
                   (unsigned long)(bt.aac_pref_bitrate / 1000u),
                   bt.aac_pref_vbr ? "VBR" : "CBR",
                   bt.aac_pref_force ? "+FORCE" : "");
        cli_printf("AVRCP     : CT=%u TG=%u AbsVol=%u vol=%u/127 pt_rx=%lu\r\n",
                   (unsigned)bt.avrc_connected,
                   (unsigned)bt.avrc_tg_connected,
                   (unsigned)bt.avrc_abs_vol_supported,
                   (unsigned)bt.avrc_vol,
                   (unsigned long)bt.avrc_pt_rx_count);
    }
    if (panic_capture_has_data()) {
        cli_printf("WARNING   : RTC_NOINIT panic log present! Run 'paniclog'.\r\n");
    }
    cli_printf("\r\n");
}

static void print_stats(void)
{
    uac2_diag_snapshot_t diag;
    uac2_device_get_diag(&diag);
    uac2_iso_probe_stats_t iso;
    uac2_iso_probe_get_stats(&iso);
    audio_pipe_stats_t ps;
    audio_encoder_pipeline_get_stats(&ps);
    cpu_prof_snapshot_t cpu;
    cpu_prof_get_snapshot(&cpu);

    const uint32_t budget_pct_x10 = (ps.frame_budget_us > 0u)
        ? (uint32_t)(((uint64_t)ps.enc_avg_us * 1000ULL) / ps.frame_budget_us) : 0u;

    cli_printf("\r\n=== USB & Encoder Pipeline Stats ===\r\n");
    cli_printf("USB ISO RX : pkts=%lu bytes=%lu missed_uf=%lu fifo_rej=%lu avail=%lu\r\n",
               (unsigned long)iso.rx_pkts, (unsigned long)iso.rx_bytes,
               (unsigned long)iso.missed_uframes, (unsigned long)iso.fifo_reject_cnt,
               (unsigned long)diag.play_fifo_avail);
    cli_printf("PCM Ring   : used=%lu / %lu B | overruns=%lu underruns=%lu\r\n",
               (unsigned long)ps.ring_used_bytes, (unsigned long)ps.ring_capacity_bytes,
               (unsigned long)ps.ring_overruns, (unsigned long)ps.ring_underruns);
    cli_printf("Encoder    : %s (%lu Hz, br=%lu) frames=%llu avg=%lu us max=%lu us budget=%lu us (%lu.%lu%%)\r\n",
               bt_codec_kind_str(ps.bt_codec),
               (unsigned long)ps.bt_rate_hz,
               (unsigned long)ps.ldac_actual_bitrate,
               (unsigned long long)ps.encoded_frames,
               (unsigned long)ps.enc_avg_us,
               (unsigned long)ps.enc_max_us,
               (unsigned long)ps.frame_budget_us,
               (unsigned long)(budget_pct_x10 / 10u), (unsigned long)(budget_pct_x10 % 10u));
    cli_printf("CPU Load   : Core0=%u.%u%% Core1=%u.%u%% Total=%u.%u%% | FreeHeap=%lu B (min=%lu B)\r\n",
               (unsigned)(cpu.core0_pct_x10 / 10u), (unsigned)(cpu.core0_pct_x10 % 10u),
               (unsigned)(cpu.core1_pct_x10 / 10u), (unsigned)(cpu.core1_pct_x10 % 10u),
               (unsigned)(cpu.total_pct_x10 / 10u), (unsigned)(cpu.total_pct_x10 % 10u),
               (unsigned long)cpu.free_internal_b, (unsigned long)cpu.min_internal_b);
    cli_printf("A2DP TX    : pkts_ok=%llu retries=%lu drops=%lu\r\n\r\n",
               (unsigned long long)ps.tx_packets_ok,
               (unsigned long)ps.tx_retries,
               (unsigned long)ps.tx_drops);
}

static void print_cpu_prof(void)
{
    cpu_prof_snapshot_t cpu;
    cpu_prof_measure_window(500u, &cpu);
    audio_pipe_stats_t ps;
    audio_encoder_pipeline_get_stats(&ps);
    const uint32_t budget_pct_x10 = (ps.frame_budget_us > 0u)
        ? (uint32_t)(((uint64_t)ps.enc_avg_us * 1000ULL) / ps.frame_budget_us) : 0u;

    const uint32_t cur_mhz = cpu_oc_get_freq_mhz();
    float die_c = 0.0f;
    const bool tok = cpu_oc_get_temp_c(&die_c);
    cli_printf("\r\n=== TX Dual-Core CPU Profiler (%lu MHz, die=%.1f C, win=%lu ms) ===\r\n",
               (unsigned long)cur_mhz, tok ? (double)die_c : -99.0,
               (unsigned long)cpu.sample_window_ms);
    cli_printf("Core 0     : %u.%u%%\r\n", (unsigned)(cpu.core0_pct_x10 / 10u), (unsigned)(cpu.core0_pct_x10 % 10u));
    cli_printf("Core 1     : %u.%u%%\r\n", (unsigned)(cpu.core1_pct_x10 / 10u), (unsigned)(cpu.core1_pct_x10 % 10u));
    cli_printf("Total Avg  : %u.%u%%\r\n", (unsigned)(cpu.total_pct_x10 / 10u), (unsigned)(cpu.total_pct_x10 % 10u));
    cli_printf("Codec Time : %s @ %lu Hz avg=%lu us max=%lu us / budget=%lu us (%lu.%lu%%)\r\n",
               bt_codec_kind_str(ps.bt_codec), (unsigned long)ps.bt_rate_hz,
               (unsigned long)ps.enc_avg_us, (unsigned long)ps.enc_max_us,
               (unsigned long)ps.frame_budget_us,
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

static void print_scan_list(void)
{
    bt_scan_dev_t devs[BT_SCAN_MAX_DEVICES];
    const size_t n = bt_a2dp_mgr_get_scan_results(devs, BT_SCAN_MAX_DEVICES);
    cli_printf("\r\n=== Discovered BT Devices (%u) ===\r\n", (unsigned)n);
    for (size_t i = 0; i < n; i++) {
        cli_printf("  [%2u] %02X:%02X:%02X:%02X:%02X:%02X  RSSI=%4d  COD=0x%06lX [%-14s]  \"%s\"\r\n",
                   (unsigned)i,
                   devs[i].bda[0], devs[i].bda[1], devs[i].bda[2],
                   devs[i].bda[3], devs[i].bda[4], devs[i].bda[5],
                   (int)devs[i].rssi,
                   (unsigned long)devs[i].cod,
                   bt_cod_category_str(devs[i].cod),
                   devs[i].name[0] ? devs[i].name : "(unknown)");
    }
    cli_printf("\r\n");
}

static void print_mem_list(void)
{
    bt_mem_dev_t devs[BT_MEM_MAX_DEVICES];
    const size_t n = bt_a2dp_mgr_get_remembered(devs, BT_MEM_MAX_DEVICES);
    cli_printf("\r\n=== Remembered BT Devices (%u) ===\r\n", (unsigned)n);
    for (size_t i = 0; i < n; i++) {
        cli_printf("  [%u] %02X:%02X:%02X:%02X:%02X:%02X  [%-14s]  %s @ %lu Hz  \"%s\"\r\n",
                   (unsigned)i,
                   devs[i].bda[0], devs[i].bda[1], devs[i].bda[2],
                   devs[i].bda[3], devs[i].bda[4], devs[i].bda[5],
                   bt_cod_category_str(devs[i].cod),
                   bt_codec_kind_str((bt_codec_kind_t)devs[i].pref_codec),
                   (unsigned long)devs[i].pref_rate_hz,
                   devs[i].name[0] ? devs[i].name : "(unknown)");
    }
    cli_printf("\r\n");
}

static void print_peer_caps(void)
{
    bt_a2dp_peer_sep_info_t seps[BT_A2DP_MAX_PEER_SEPS];
    const size_t n = bt_a2dp_ldac_get_peer_seps(seps, BT_A2DP_MAX_PEER_SEPS);
    cli_printf("\r\n=== Peer Sink SEPs (%u) ===\r\n", (unsigned)n);
    for (size_t i = 0; i < n; i++) {
        const bt_a2dp_peer_sep_info_t *s = &seps[i];
        if (s->vendor_id == BT_VENDOR_LDAC) {
            const uint8_t sf = s->raw_info[BT_LDAC_AVDT_SF_IDX];
            const uint8_t cm = s->raw_info[BT_LDAC_AVDT_CM_IDX];
            cli_printf("  SEID %2u: LDAC (Sony 0x012D/0x00AA) SF=0x%02X [%s%s%s%s%s] CM=0x%02X\r\n",
                       (unsigned)s->seid, (unsigned)sf,
                       (sf & BT_LDAC_SF_44100) ? "44.1k " : "",
                       (sf & BT_LDAC_SF_48000) ? "48k " : "",
                       (sf & BT_LDAC_SF_88200) ? "88.2k " : "",
                       (sf & BT_LDAC_SF_96000) ? "96k " : "",
                       (sf & (BT_LDAC_SF_176400 | BT_LDAC_SF_192000)) ? "176/192k" : "",
                       (unsigned)cm);
        } else if (s->vendor_id == BT_VENDOR_LHDCV5) {
            const uint8_t sf = s->raw_info[9];
            cli_printf("  SEID %2u: LHDC-V5 (Savitech 0x053A/0x4C35) SF=0x%02X [%s%s%s%s] B10=0x%02X\r\n",
                       (unsigned)s->seid, (unsigned)sf,
                       (sf & BT_LHDCV5_SF_44100) ? "44.1k " : "",
                       (sf & BT_LHDCV5_SF_48000) ? "48k " : "",
                       (sf & BT_LHDCV5_SF_96000) ? "96k " : "",
                       (sf & BT_LHDCV5_SF_192000) ? "192k" : "",
                       (unsigned)s->raw_info[10]);
        } else if (s->vendor_id == BT_VENDOR_APTX_HD ||
                   s->vendor_id == BT_VENDOR_APTX ||
                   s->vendor_id == BT_VENDOR_APTX_LL) {
            const uint8_t sf = s->raw_info[9];
            cli_printf("  SEID %2u: %-7s SF=0x%02X [%s%s]\r\n",
                       (unsigned)s->seid, bt_a2dp_vendor_name(s->vendor_id), (unsigned)sf,
                       (sf & BT_APTX_SF_44100) ? "44.1k " : "",
                       (sf & BT_APTX_SF_48000) ? "48k " : "");
        } else if (s->codec_type == ESP_A2D_MCT_M24) {
            cli_printf("  SEID %2u: AAC (M24) obj=0x%02X sf1=0x%02X sf2=0x%02X ch=0x%02X\r\n",
                       (unsigned)s->seid, (unsigned)s->raw_info[3],
                       (unsigned)s->raw_info[4], (unsigned)s->raw_info[5], (unsigned)s->raw_info[6]);
        } else if (s->codec_type == ESP_A2D_MCT_SBC) {
            cli_printf("  SEID %2u: SBC info=[%02X %02X %02X %02X]\r\n",
                       (unsigned)s->seid, s->raw_info[3], s->raw_info[4],
                       s->raw_info[5], s->raw_info[6]);
        } else {
            const uint32_t vid = ((uint32_t)s->raw_info[3]) |
                                 ((uint32_t)s->raw_info[4] << 8) |
                                 ((uint32_t)s->raw_info[5] << 16) |
                                 ((uint32_t)s->raw_info[6] << 24);
            const uint16_t cid = (uint16_t)(((uint16_t)s->raw_info[7]) |
                                            ((uint16_t)s->raw_info[8] << 8));
            const char *vname = NULL;
            if (vid == 0x0000053Au && cid == 0x4C33u) vname = "LHDC-V3/V4 (Savitech, unsupported)";
            else if (vid == 0x0000053Au && cid == 0x4C32u) vname = "LHDC-V2 (Savitech, unsupported)";
            else if (vid == 0x0000053Au && cid == 0x4C34u) vname = "LLAC (Savitech, unsupported)";
            else if (vid == 0x0000038Fu && cid == 0x4D31u) vname = "MIHC (Xiaomi, unsupported)";
            else if (vid == 0x000000D7u && cid == 0x00ADu) vname = "aptX Adaptive (Qualcomm, unsupported)";
            else if (vid == 0x00000075u && cid == 0x0103u) vname = "Samsung Scalable (SSC, unsupported)";
            else if (vid == 0x00000075u && cid == 0x0104u) vname = "Samsung Seamless (SSC-UHQ, unsupported)";
            else if (vid == 0x0000027Du) vname = "Huawei L2HC (unsupported)";
            else if (vid == 0x000000E0u && cid == 0x0001u) vname = "Opus (Google, unsupported)";

            if (vname != NULL) {
                cli_printf("  SEID %2u: %s [VID=0x%04lX CID=0x%04X]\r\n",
                           (unsigned)s->seid, vname, (unsigned long)vid, (unsigned)cid);
            } else {
                cli_printf("  SEID %2u: NON_A2DP (type=0x%02X) VID=0x%08lX CID=0x%04X\r\n",
                           (unsigned)s->seid, (unsigned)s->codec_type,
                           (unsigned long)vid, (unsigned)cid);
            }
        }
    }
    cli_printf("\r\n");
}

static void print_bonded_devices(void)
{
    int bt_cnt = esp_bt_gap_get_bond_device_num();
    int le_cnt = esp_ble_get_bond_device_num();
    cli_printf("\r\n=== Bonded Devices (BR/EDR=%d, BLE=%d) ===\r\n", bt_cnt, le_cnt);
    if (bt_cnt > 0) {
        esp_bd_addr_t *list = calloc((size_t)bt_cnt, sizeof(esp_bd_addr_t));
        if (list && esp_bt_gap_get_bond_device_list(&bt_cnt, list) == ESP_OK) {
            for (int i = 0; i < bt_cnt; i++) {
                cli_printf("  [BR %d] %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                           i, list[i][0], list[i][1], list[i][2], list[i][3], list[i][4], list[i][5]);
            }
        }
        free(list);
    }
    if (le_cnt > 0) {
        esp_ble_bond_dev_t *llist = calloc((size_t)le_cnt, sizeof(esp_ble_bond_dev_t));
        if (llist && esp_ble_get_bond_device_list(&le_cnt, llist) == ESP_OK) {
            for (int i = 0; i < le_cnt; i++) {
                cli_printf("  [LE %d] %02X:%02X:%02X:%02X:%02X:%02X (type=%u key_mask=0x%02x)\r\n",
                           i, llist[i].bd_addr[0], llist[i].bd_addr[1], llist[i].bd_addr[2],
                           llist[i].bd_addr[3], llist[i].bd_addr[4], llist[i].bd_addr[5],
                           (unsigned)llist[i].bd_addr_type, (unsigned)llist[i].bond_key.key_mask);
            }
        }
        free(llist);
    }
    cli_printf("\r\n");
}

static void clear_all_bonds(void)
{
    int bt_cnt = esp_bt_gap_get_bond_device_num();
    int le_cnt = esp_ble_get_bond_device_num();
    int bt_rm = 0, le_rm = 0;
    if (bt_cnt > 0) {
        esp_bd_addr_t *list = calloc((size_t)bt_cnt, sizeof(esp_bd_addr_t));
        if (list && esp_bt_gap_get_bond_device_list(&bt_cnt, list) == ESP_OK) {
            for (int i = 0; i < bt_cnt; i++) {
                if (esp_bt_gap_remove_bond_device(list[i]) == ESP_OK) bt_rm++;
            }
        }
        free(list);
    }
    if (le_cnt > 0) {
        esp_ble_bond_dev_t *llist = calloc((size_t)le_cnt, sizeof(esp_ble_bond_dev_t));
        if (llist && esp_ble_get_bond_device_list(&le_cnt, llist) == ESP_OK) {
            for (int i = 0; i < le_cnt; i++) {
                if (esp_ble_remove_bond_device(llist[i].bd_addr) == ESP_OK) le_rm++;
            }
        }
        free(llist);
    }
    cli_printf("Cleared bonds: BR/EDR=%d/%d, BLE=%d/%d\r\n", bt_rm, bt_cnt, le_rm, le_cnt);
}

static void handle_cdc_command(char *cmd)
{
    while (*cmd == ' ' || *cmd == '\t') cmd++;
    size_t len = strlen(cmd);
    while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\t' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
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
    } else if (strcmp(cmd, "stats reset") == 0) {
        uac2_iso_probe_reset();
        audio_encoder_pipeline_reset_stats();
        cli_printf("Counters reset.\r\n");
    } else if (strcmp(cmd, "scan") == 0 || strncmp(cmd, "scan ", 5) == 0) {
        const char *arg = (len > 5) ? (cmd + 5) : "";
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "stop") == 0) {
            esp_err_t err = bt_a2dp_mgr_scan_stop();
            cli_printf("Scan stop: %s\r\n", esp_err_to_name(err));
        } else {
            int sec = (*arg != '\0') ? atoi(arg) : 8;
            if (sec <= 0) sec = 8;
            if (sec > 60) sec = 60;
            esp_err_t err = bt_a2dp_mgr_scan_start((uint8_t)sec);
            cli_printf("Scan started for %d s: %s\r\n", sec, esp_err_to_name(err));
        }
    } else if (strcmp(cmd, "list") == 0) {
        print_scan_list();
    } else if (strncmp(cmd, "connect ", 8) == 0) {
        const char *arg = cmd + 8;
        while (*arg == ' ') arg++;
        esp_bd_addr_t bda;
        if (parse_bda(arg, bda)) {
            esp_err_t err = bt_a2dp_mgr_connect(bda);
            cli_printf("Connect %s: %s\r\n", arg, esp_err_to_name(err));
        } else if (isdigit((unsigned char)arg[0])) {
            size_t idx = (size_t)atoi(arg);
            esp_err_t err = bt_a2dp_mgr_connect_index(idx);
            cli_printf("Connect #%u: %s\r\n", (unsigned)idx, esp_err_to_name(err));
        } else {
            cli_printf("Usage: connect <idx|XX:XX:XX:XX:XX:XX>\r\n");
        }
    } else if (strcmp(cmd, "disconnect") == 0) {
        esp_err_t err = bt_a2dp_mgr_disconnect();
        cli_printf("Disconnect: %s\r\n", esp_err_to_name(err));
    } else if (strcmp(cmd, "paired") == 0 || strcmp(cmd, "bonds") == 0) {
        print_bonded_devices();
    } else if (strcmp(cmd, "clearbond") == 0 || strncmp(cmd, "unpair ", 7) == 0) {
        const char *arg = (strcmp(cmd, "clearbond") == 0) ? "all" : (cmd + 7);
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "all") == 0) {
            clear_all_bonds();
        } else {
            esp_bd_addr_t bda;
            if (parse_bda(arg, bda)) {
                esp_err_t err1 = esp_bt_gap_remove_bond_device(bda);
                esp_err_t err2 = esp_ble_remove_bond_device(bda);
                cli_printf("Unpair %s: BR=%s, BLE=%s\r\n", arg, esp_err_to_name(err1), esp_err_to_name(err2));
            } else {
                cli_printf("Usage: unpair <MAC|all> | clearbond\r\n");
            }
        }
    } else if (strcmp(cmd, "caps") == 0) {
        print_peer_caps();
    } else if (strncmp(cmd, "codec ", 6) == 0) {
        char buf[64];
        snprintf(buf, sizeof(buf), "%s", cmd + 6);
        char *tok1 = strtok(buf, " \t");
        char *tok2 = strtok(NULL, " \t");
        char *tok3 = strtok(NULL, " \t");
        char *tok4 = strtok(NULL, " \t");
        if (tok1 == NULL) {
            cli_printf("Usage: codec <auto|ldac|lhdc|aptxhd|aptx|aptxll|aac|sbc|lc3|lc3plus> [rate] [param]\r\n");
            return;
        }
        /* Unified Dual-Mode BLE Audio switch: 'codec lc3 [48000] [10|7.5] [kbps]' / 'codec lc3plus ...' */
        if (strcasecmp(tok1, "lc3") == 0 || strcasecmp(tok1, "lc3plus") == 0) {
            const ble_audio_codec_mode_t bm = (strcasecmp(tok1, "lc3plus") == 0)
                                                  ? BLE_AUDIO_CODEC_LC3PLUS : BLE_AUDIO_CODEC_LC3;
            uint32_t rate = tok2 ? (uint32_t)strtoul(tok2, NULL, 10) : 0u;
            if (rate == 48u) rate = 48000u;
            else if (rate == 96u) rate = 96000u;
            uint32_t fus = 0u;
            if (tok3) {
                if (strcmp(tok3, "7.5") == 0 || strcmp(tok3, "7500") == 0) fus = 7500u;
                else if (strcmp(tok3, "5") == 0 || strcmp(tok3, "5000") == 0) fus = 5000u;
                else if (strcmp(tok3, "10") == 0 || strcmp(tok3, "10000") == 0) fus = 10000u;
            }
            uint32_t kbps = tok4 ? (uint32_t)strtoul(tok4, NULL, 10) : 0u;

            /* Pause Classic A2DP stream first so BLE Audio takes exclusive ownership of audio path */
            bt_a2dp_status_t bt;
            bt_a2dp_mgr_get_status(&bt);
            if (bt.link_state == BT_LINK_CONNECTED && bt.media_state != BT_MEDIA_IDLE) {
                (void)bt_a2dp_mgr_stream_stop();
            }
            (void)bt_le_audio_tx_set_codec(bm, rate, fus, kbps);

            ble_audio_tx_status_t bs;
            bt_le_audio_tx_get_status(&bs);
            if (bs.connected) {
                cli_printf("Dual-mode BLE Audio %s active/reconfiguring on connected peer.\r\n",
                           bt_le_audio_codec_str(bm));
            } else if (bt.link_state == BT_LINK_CONNECTED) {
                /* Save peer identity before cleanly tearing down Classic A2DP ACL (avoids BTDM radio race) */
                esp_bd_addr_t saved_bda;
                char saved_name[64];
                memcpy(saved_bda, bt.peer_bda, ESP_BD_ADDR_LEN);
                strlcpy(saved_name, bt.peer_name, sizeof(saved_name));
                esp_err_t berr = bt_le_audio_tx_connect_dual_mode(saved_bda, saved_name);
                cli_printf("Dual-mode switch -> BLE %s on %02X:%02X:%02X:%02X:%02X:%02X: %s\r\n",
                           bt_le_audio_codec_str(bm),
                           saved_bda[0], saved_bda[1], saved_bda[2],
                           saved_bda[3], saved_bda[4], saved_bda[5],
                           esp_err_to_name(berr));
            } else {
                cli_printf("BLE codec pref set to %s (no Classic/BLE peer connected; run 'connect' or 'ble connect').\r\n",
                           bt_le_audio_codec_str(bm));
            }
            return;
        }

        /* Switching back to Classic A2DP: if currently on BLE Audio, disconnect BLE cleanly and reconnect Classic A2DP */
        ble_audio_tx_status_t bs_cur;
        bt_le_audio_tx_get_status(&bs_cur);
        bool reconnect_classic_from_ble = false;
        esp_bd_addr_t ble_peer_bda = {0};
        if (bs_cur.connected) {
            memcpy(ble_peer_bda, bs_cur.peer_addr_msb, ESP_BD_ADDR_LEN);
            (void)bt_le_audio_tx_disconnect();
            for (int w = 0; w < 12; w++) {
                vTaskDelay(pdMS_TO_TICKS(50));
                bt_le_audio_tx_get_status(&bs_cur);
                if (!bs_cur.connected) break;
            }
            vTaskDelay(pdMS_TO_TICKS(150));
            bt_a2dp_status_t bt_now;
            bt_a2dp_mgr_get_status(&bt_now);
            if (bt_now.link_state == BT_LINK_IDLE) {
                reconnect_classic_from_ble = true;
            }
        } else if (bt_le_audio_tx_is_active()) {
            (void)bt_le_audio_tx_stream_stop();
        }
        bt_codec_kind_t c = BT_CODEC_AUTO;
        if (strcasecmp(tok1, "ldac") == 0) c = BT_CODEC_LDAC;
        else if (strcasecmp(tok1, "lhdc") == 0 || strcasecmp(tok1, "lhdcv5") == 0) c = BT_CODEC_LHDCV5;
        else if (strcasecmp(tok1, "aptxhd") == 0 || strcasecmp(tok1, "aptx-hd") == 0) c = BT_CODEC_APTX_HD;
        else if (strcasecmp(tok1, "aptxll") == 0 || strcasecmp(tok1, "aptx-ll") == 0) c = BT_CODEC_APTX_LL;
        else if (strcasecmp(tok1, "aptx") == 0) c = BT_CODEC_APTX;
        else if (strcasecmp(tok1, "aac") == 0) c = BT_CODEC_AAC;
        else if (strcasecmp(tok1, "sbc") == 0) c = BT_CODEC_SBC;
        else if (strcasecmp(tok1, "auto") == 0) c = BT_CODEC_AUTO;
        else {
            cli_printf("Unknown codec '%s'\r\n", tok1);
            return;
        }

        uint32_t rate = 0;
        bt_ldac_eqmid_t eq = BT_LDAC_EQMID_HQ;
        if (tok2) {
            if (c == BT_CODEC_LHDCV5 && strcasecmp(tok2, "auto") == 0) {
                bt_a2dp_mgr_set_lhdc_quality(13u);
            } else if (isdigit((unsigned char)tok2[0])) {
                uint32_t v = (uint32_t)atoi(tok2);
                if (c == BT_CODEC_LHDCV5 &&
                    (v == 256u || v == 320u || v == 400u || v == 500u || v == 900u || v == 1000u)) {
                    uint8_t q = (v <= 256u) ? 3u : (v <= 320u) ? 4u : (v <= 400u) ? 5u
                              : (v <= 500u) ? 6u : (v <= 900u) ? 7u : 8u;
                    bt_a2dp_mgr_set_lhdc_quality(q);
                } else {
                    rate = v;
                    if (rate == 44) rate = 44100;
                    else if (rate == 48) rate = 48000;
                    else if (rate == 88) rate = 88200;
                    else if (rate == 96) rate = 96000;
                }
            } else if (strcasecmp(tok2, "sq") == 0) eq = BT_LDAC_EQMID_SQ;
            else if (strcasecmp(tok2, "mq") == 0) eq = BT_LDAC_EQMID_MQ;
        }
        if (tok3) {
            if (c == BT_CODEC_LDAC) {
                if (strcasecmp(tok3, "sq") == 0) eq = BT_LDAC_EQMID_SQ;
                else if (strcasecmp(tok3, "mq") == 0) eq = BT_LDAC_EQMID_MQ;
                else if (strcasecmp(tok3, "hq") == 0) eq = BT_LDAC_EQMID_HQ;
            } else if (c == BT_CODEC_LHDCV5) {
                if (strcasecmp(tok3, "auto") == 0) {
                    bt_a2dp_mgr_set_lhdc_quality(13u);
                } else {
                    int kb = atoi(tok3);
                    uint8_t q = 7u;
                    if (kb <= 256) q = 3u;
                    else if (kb <= 320) q = 4u;
                    else if (kb <= 400) q = 5u;
                    else if (kb <= 500) q = 6u;
                    else if (kb <= 900) q = 7u;
                    else q = 8u;
                    bt_a2dp_mgr_set_lhdc_quality(q);
                }
            } else if (c == BT_CODEC_SBC) {
                if (strcasecmp(tok3, "xq") == 0 || strcasecmp(tok3, "dual") == 0) {
                    bt_a2dp_mgr_set_sbc_params(47u, true);
                } else if (strcasecmp(tok3, "js") == 0) {
                    bt_a2dp_mgr_set_sbc_params(53u, false);
                } else if (isdigit((unsigned char)tok3[0])) {
                    bt_a2dp_mgr_set_sbc_params((uint8_t)atoi(tok3), false);
                }
            } else if (c == BT_CODEC_AAC && isdigit((unsigned char)tok3[0])) {
                uint32_t kb = (uint32_t)atoi(tok3);
                bt_a2dp_mgr_set_aac_params(kb * 1000u, false, false);
            }
        }
        if (reconnect_classic_from_ble) {
            esp_err_t cerr = bt_a2dp_mgr_connect_with_codec(ble_peer_bda, c, rate, eq);
            cli_printf("Dual-mode switch -> Classic A2DP (%s) on %02X:%02X:%02X:%02X:%02X:%02X: %s\r\n",
                       bt_codec_kind_str(c),
                       ble_peer_bda[0], ble_peer_bda[1], ble_peer_bda[2],
                       ble_peer_bda[3], ble_peer_bda[4], ble_peer_bda[5],
                       esp_err_to_name(cerr));
        } else {
            esp_err_t err = bt_a2dp_mgr_set_codec(c, rate, eq);
            cli_printf("Codec request (%s, rate=%lu): %s\r\n",
                       bt_codec_kind_str(c), (unsigned long)rate, esp_err_to_name(err));
        }
    } else if (strncmp(cmd, "lhdc ", 5) == 0) {
        const char *arg = cmd + 5;
        while (*arg == ' ') arg++;
        uint8_t q = 7u;
        if (strcasecmp(arg, "auto") == 0) {
            q = 13u;
        } else {
            int kb = atoi(arg);
            if (kb <= 256) q = 3u;
            else if (kb <= 320) q = 4u;
            else if (kb <= 400) q = 5u;
            else if (kb <= 500) q = 6u;
            else if (kb <= 900) q = 7u;
            else q = 8u;
        }
        bt_a2dp_mgr_set_lhdc_quality(q);
        cli_printf("LHDC-V5 quality -> %s (idx=%u)\r\n", bt_lhdc_quality_str(q), (unsigned)q);
    } else if (strncmp(cmd, "aac ", 4) == 0) {
        char buf[64];
        snprintf(buf, sizeof(buf), "%s", cmd + 4);
        char *t1 = strtok(buf, " \t");
        char *t2 = strtok(NULL, " \t");
        char *t3 = strtok(NULL, " \t");
        uint32_t kb = t1 ? (uint32_t)atoi(t1) : 256u;
        if (kb < 24u) kb = 24u;
        if (kb > 320u) kb = 320u;
        bool vbr = false; /* CBR default so target bitrate lands accurately */
        bool force = false;
        if (t2) {
            if (strcasecmp(t2, "vbr") == 0) vbr = true;
            else if (strcasecmp(t2, "cbr") == 0) vbr = false;
            else if (strcasecmp(t2, "force") == 0) force = true;
        }
        if (t3) {
            if (strcasecmp(t3, "vbr") == 0) vbr = true;
            else if (strcasecmp(t3, "cbr") == 0) vbr = false;
            else if (strcasecmp(t3, "force") == 0) force = true;
        }
        bt_a2dp_mgr_set_aac_params(kb * 1000u, vbr, force);
        cli_printf("AAC params -> %lu kbps (%s%s) [live applied if AAC active]\r\n",
                   (unsigned long)kb, vbr ? "VBR" : "CBR", force ? " +FORCE" : "");
    } else if (strncmp(cmd, "sbc ", 4) == 0) {
        char buf[48];
        snprintf(buf, sizeof(buf), "%s", cmd + 4);
        char *t1 = strtok(buf, " \t");
        char *t2 = strtok(NULL, " \t");
        uint8_t bp = t1 ? (uint8_t)atoi(t1) : 53u;
        bool dual = (t2 && (strcasecmp(t2, "dual") == 0 || strcasecmp(t2, "xq") == 0));
        bt_a2dp_mgr_set_sbc_params(bp, dual);
        cli_printf("SBC params -> bitpool=%u (%s) [apply with 'codec sbc <rate>']\r\n",
                   (unsigned)bp, dual ? "Dual-Ch XQ" : "JointStereo");
    } else if (strncmp(cmd, "ldac ", 5) == 0) {
        const char *arg = cmd + 5;
        while (*arg == ' ') arg++;
        bt_ldac_eqmid_t eq = BT_LDAC_EQMID_HQ;
        if (strcasecmp(arg, "sq") == 0) eq = BT_LDAC_EQMID_SQ;
        else if (strcasecmp(arg, "mq") == 0) eq = BT_LDAC_EQMID_MQ;
        else if (strcasecmp(arg, "hq") == 0) eq = BT_LDAC_EQMID_HQ;
        else {
            cli_printf("Usage: ldac <hq|sq|mq>\r\n");
            return;
        }
        bt_a2dp_mgr_set_ldac_eqmid(eq);
        cli_printf("LDAC quality -> %s\r\n", bt_ldac_eqmid_str(eq));
    } else if (strncmp(cmd, "stream ", 7) == 0) {
        const char *arg = cmd + 7;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "start") == 0) {
            cli_printf("Stream start: %s\r\n", esp_err_to_name(bt_a2dp_mgr_stream_start()));
        } else if (strcasecmp(arg, "stop") == 0) {
            cli_printf("Stream stop: %s\r\n", esp_err_to_name(bt_a2dp_mgr_stream_stop()));
        } else {
            cli_printf("Usage: stream <start|stop>\r\n");
        }
    } else if (strncmp(cmd, "source ", 7) == 0) {
        const char *arg = cmd + 7;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "tone") == 0) {
            audio_encoder_pipeline_set_source(AUDIO_PIPE_SRC_TONE);
            cli_printf("Audio source -> 440 Hz test tone\r\n");
        } else if (strcasecmp(arg, "usb") == 0) {
            audio_encoder_pipeline_set_source(AUDIO_PIPE_SRC_USB);
            cli_printf("Audio source -> USB UAC2 Play\r\n");
        } else {
            cli_printf("Usage: source <usb|tone>\r\n");
        }
    } else if (strncmp(cmd, "vol ", 4) == 0) {
        int v = atoi(cmd + 4);
        if (v < 0) v = 0;
        if (v > 127) v = 127;
        esp_err_t err = bt_a2dp_mgr_set_volume((uint8_t)v);
        cli_printf("AVRCP volume=%d: %s\r\n", v, esp_err_to_name(err));
    } else if (strcmp(cmd, "mem") == 0) {
        print_mem_list();
    } else if (strncmp(cmd, "forget ", 7) == 0) {
        const char *arg = cmd + 7;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "all") == 0) {
            bt_a2dp_mgr_forget_remembered(NULL);
            clear_all_bonds();
            cli_printf("All remembered devices & BT bonds cleared.\r\n");
        } else {
            esp_bd_addr_t bda;
            if (parse_bda(arg, bda)) {
                bt_a2dp_mgr_forget_remembered(bda);
                esp_err_t err1 = esp_bt_gap_remove_bond_device(bda);
                esp_err_t err2 = esp_ble_remove_bond_device(bda);
                cli_printf("Forgot %s (NVS cleared, bonds BR=%s BLE=%s)\r\n",
                           arg, esp_err_to_name(err1), esp_err_to_name(err2));
            } else {
                cli_printf("Usage: forget <XX:XX:XX:XX:XX:XX|all>\r\n");
            }
        }
    } else if (strncmp(cmd, "hid ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        uint16_t usage = 0;
        if (strcasecmp(arg, "play") == 0 || strcasecmp(arg, "pause") == 0) usage = 0x00CDu;
        else if (strcasecmp(arg, "next") == 0) usage = 0x00B5u;
        else if (strcasecmp(arg, "prev") == 0) usage = 0x00B6u;
        else if (strcasecmp(arg, "stop") == 0) usage = 0x00B7u;
        else if (strcasecmp(arg, "volup") == 0) usage = 0x00E9u;
        else if (strcasecmp(arg, "voldown") == 0) usage = 0x00EAu;
        else if (strcasecmp(arg, "mute") == 0) usage = 0x00E2u;
        else {
            cli_printf("Usage: hid <play|pause|next|prev|stop|volup|voldown|mute>\r\n");
            return;
        }
        bool ok = uac2_device_send_hid_consumer(usage);
        cli_printf("HID Consumer 0x%04X (%s): %s\r\n", (unsigned)usage, arg, ok ? "QUEUED" : "FAIL");
    } else if (strcmp(cmd, "ble") == 0 || strcmp(cmd, "ble status") == 0) {
        ble_audio_tx_status_t bs;
        bt_le_audio_tx_get_status(&bs);
        cli_printf("\r\n=== BLE Audio (BAP Unicast Client) ===\r\n");
        cli_printf("State      : %s | Connected=%d (hdl=%u) | Scan=%d\r\n",
                   bt_le_audio_state_str(bs.state), bs.connected ? 1 : 0,
                   (unsigned)bs.conn_handle, bs.scanning ? 1 : 0);
        if (bs.connected) {
            cli_printf("Peer #0    : %02X:%02X:%02X:%02X:%02X:%02X (%s) | hdl=%u ASE=%u | LC3=%d LC3plus=%d\r\n",
                       bs.peer_addr_msb[0], bs.peer_addr_msb[1], bs.peer_addr_msb[2],
                       bs.peer_addr_msb[3], bs.peer_addr_msb[4], bs.peer_addr_msb[5],
                       bs.peer_name[0] ? bs.peer_name : "?",
                       (unsigned)bs.conn_handle,
                       (unsigned)bs.sink_ep_count,
                       bs.peer_has_lc3 ? 1 : 0, bs.peer_has_lc3plus ? 1 : 0);
        }
        if (bs.peer2_connected) {
            cli_printf("Peer #1    : %02X:%02X:%02X:%02X:%02X:%02X (%s) | hdl=%u | TWS Stereo=%d\r\n",
                       bs.peer2_addr_msb[0], bs.peer2_addr_msb[1], bs.peer2_addr_msb[2],
                       bs.peer2_addr_msb[3], bs.peer2_addr_msb[4], bs.peer2_addr_msb[5],
                       bs.peer2_name[0] ? bs.peer2_name : "?",
                       (unsigned)bs.peer2_conn_handle,
                       bs.tws_stereo ? 1 : 0);
        }
        if (bs.vcp_active) {
            cli_printf("BLE VCP    : Active | vol=%u/255 mute=%d\r\n",
                       (unsigned)bs.vcp_vol, bs.vcp_mute ? 1 : 0);
        }
        cli_printf("Pref Codec : %s @ %lu Hz, %.1f ms, %lu kbps\r\n",
                   bt_le_audio_codec_str(bs.pref_codec), (unsigned long)bs.pref_rate_hz,
                   (double)bs.pref_frame_us / 1000.0, (unsigned long)(bs.pref_bitrate_bps / 1000u));
        if (bs.active_cis_count > 0u) {
            cli_printf("Active CIS : %u CIS | %s @ %lu Hz, %.1f ms, %u B/ch (%u B/SDU, %lu kbps)\r\n",
                       (unsigned)bs.active_cis_count, bt_le_audio_codec_str(bs.active_codec),
                       (unsigned long)bs.active_rate_hz, (double)bs.active_frame_us / 1000.0,
                       (unsigned)bs.active_frame_bytes, (unsigned)bs.active_sdu_bytes,
                       (unsigned long)(bs.active_bitrate_bps / 1000u));
            cli_printf("TX Stats   : enc=%llu sdus_ok=%llu err=%lu late=%lu lead=%ld us | enc=%lu/%lu us (budget %lu us) | usb=%d\r\n",
                       (unsigned long long)bs.enc_frames, (unsigned long long)bs.tx_sdus_ok,
                       (unsigned long)bs.tx_sdus_err, (unsigned long)bs.tx_sdus_late,
                       (long)bs.tx_lead_us, (unsigned long)bs.enc_avg_us,
                       (unsigned long)bs.enc_max_us, (unsigned long)bs.active_frame_us,
                       bs.usb_feeding ? 1 : 0);
        }
        cli_printf("\r\n");
    } else if (strncmp(cmd, "ble ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        if (strncmp(arg, "scan", 4) == 0) {
            const char *p = arg + 4;
            while (*p == ' ') p++;
            if (strcasecmp(p, "stop") == 0) {
                esp_err_t err = bt_le_audio_tx_scan_stop();
                cli_printf("BLE scan stop: %s\r\n", esp_err_to_name(err));
            } else {
                uint8_t sec = (*p != '\0') ? (uint8_t)strtoul(p, NULL, 10) : 8u;
                if (sec < 1u) sec = 8u;
                if (sec > 30u) sec = 30u;
                esp_err_t err = bt_le_audio_tx_scan_start(sec);
                cli_printf("BLE ASCS scan (%u s): %s\r\n", (unsigned)sec, esp_err_to_name(err));
            }
        } else if (strcmp(arg, "list") == 0) {
            ble_audio_scan_dev_t devs[BLE_AUDIO_MAX_SCAN_DEVS];
            size_t cnt = bt_le_audio_tx_get_scan_results(devs, BLE_AUDIO_MAX_SCAN_DEVS);
            cli_printf("\r\nBLE Audio LE devices (%u):\r\n", (unsigned)cnt);
            for (size_t i = 0; i < cnt; i++) {
                char fbuf[48];
                bt_le_audio_tx_format_lea_flags(devs[i].lea_flags, fbuf, sizeof(fbuf));
                cli_printf("  [%u] %02X:%02X:%02X:%02X:%02X:%02X (type=%u) RSSI=%d [%s] ctx=0x%04lx \"%s\"\r\n",
                           (unsigned)i,
                           devs[i].addr_msb[0], devs[i].addr_msb[1], devs[i].addr_msb[2],
                           devs[i].addr_msb[3], devs[i].addr_msb[4], devs[i].addr_msb[5],
                           (unsigned)devs[i].addr_type, (int)devs[i].rssi,
                           fbuf,
                           (unsigned long)devs[i].audio_contexts,
                           devs[i].name[0] ? devs[i].name : "(unnamed)");
            }
            cli_printf("\r\n");
        } else if (strncmp(arg, "connect ", 8) == 0) {
            const char *p = arg + 8;
            while (*p == ' ') p++;
            char a0[32] = {0}, a1[32] = {0};
            int ntok = sscanf(p, "%31s %31s", a0, a1);
            esp_bd_addr_t bda0, bda1;
            esp_err_t err = ESP_ERR_INVALID_ARG;
            if (ntok >= 2) {
                if (parse_bda(a0, bda0) && parse_bda(a1, bda1)) {
                    err = bt_le_audio_tx_connect_pair(bda0, 0u, bda1, 0u);
                } else {
                    size_t i0 = (size_t)strtoul(a0, NULL, 10);
                    size_t i1 = (size_t)strtoul(a1, NULL, 10);
                    err = bt_le_audio_tx_connect_pair_index(i0, i1);
                }
            } else if (ntok == 1) {
                if (parse_bda(a0, bda0)) {
                    err = bt_le_audio_tx_connect_addr(bda0, 0u);
                } else {
                    size_t idx = (size_t)strtoul(a0, NULL, 10);
                    err = bt_le_audio_tx_connect_index(idx);
                }
            }
            cli_printf("BLE connect '%s': %s\r\n", p, esp_err_to_name(err));
        } else if (strcmp(arg, "disconnect") == 0) {
            esp_err_t err = bt_le_audio_tx_disconnect();
            cli_printf("BLE disconnect: %s\r\n", esp_err_to_name(err));
        } else if (strncmp(arg, "codec ", 6) == 0) {
            char c_str[16] = {0}, r_str[16] = {0}, d_str[16] = {0}, k_str[16] = {0};
            int ntok = sscanf(arg + 6, "%15s %15s %15s %15s", c_str, r_str, d_str, k_str);
            if (ntok < 1) {
                cli_printf("Usage: ble codec <lc3|lc3plus> [48000|96000] [10|7.5|5] [kbps]\r\n");
            } else {
                ble_audio_codec_mode_t mode = BLE_AUDIO_CODEC_LC3;
                if (strcasecmp(c_str, "lc3plus") == 0 || strcasecmp(c_str, "lc3+") == 0 ||
                    strcasecmp(c_str, "hr") == 0) {
                    mode = BLE_AUDIO_CODEC_LC3PLUS;
                } else if (strcasecmp(c_str, "lc3") != 0) {
                    cli_printf("Unknown BLE codec '%s' (use lc3 or lc3plus)\r\n", c_str);
                    return;
                }
                uint32_t rate_hz = (ntok >= 2) ? (uint32_t)strtoul(r_str, NULL, 10) : 0u;
                uint32_t dur_us = 0u;
                if (ntok >= 3) {
                    if (strcmp(d_str, "7.5") == 0 || strcmp(d_str, "7500") == 0) dur_us = 7500u;
                    else if (strcmp(d_str, "5") == 0 || strcmp(d_str, "5.0") == 0 || strcmp(d_str, "5000") == 0) dur_us = 5000u;
                    else dur_us = 10000u;
                }
                uint32_t kbps = (ntok >= 4) ? (uint32_t)strtoul(k_str, NULL, 10) : 0u;
                esp_err_t err = bt_le_audio_tx_set_codec(mode, rate_hz, dur_us, kbps);
                cli_printf("BLE codec set (%s): %s\r\n", bt_le_audio_codec_str(mode), esp_err_to_name(err));
            }
        } else if (strncmp(arg, "stream ", 7) == 0) {
            const char *p = arg + 7;
            while (*p == ' ') p++;
            if (strcasecmp(p, "start") == 0) {
                esp_err_t err = bt_le_audio_tx_stream_start();
                cli_printf("BLE stream start: %s\r\n", esp_err_to_name(err));
            } else if (strcasecmp(p, "stop") == 0) {
                esp_err_t err = bt_le_audio_tx_stream_stop();
                cli_printf("BLE stream stop: %s\r\n", esp_err_to_name(err));
            } else {
                cli_printf("Usage: ble stream <start|stop>\r\n");
            }
        } else {
            cli_printf("Usage: ble <status|scan [s|stop]|list|connect <idx|MAC>|disconnect|codec ...|stream ...>\r\n");
        }
    } else if (strncmp(cmd, "disc ", 5) == 0) {
        const char *arg = cmd + 5;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "on") == 0) {
            esp_err_t err = bt_a2dp_mgr_set_discoverable(true);
            cli_printf("Discoverable ON: %s\r\n", esp_err_to_name(err));
        } else if (strcasecmp(arg, "off") == 0) {
            esp_err_t err = bt_a2dp_mgr_set_discoverable(false);
            cli_printf("Discoverable OFF: %s\r\n", esp_err_to_name(err));
        } else {
            cli_printf("Usage: disc <on|off>\r\n");
        }
    } else if (strcmp(cmd, "autoreconn") == 0) {
        cli_printf("AutoReconn: %s%s (Pure Active Master, 2.5s page timeout)\r\n",
                   bt_autoreconn_mode_str(bt_a2dp_mgr_get_autoreconn_mode()),
                   bt_a2dp_mgr_is_autoreconn_paused() ? " [PAUSED]" : "");
        cli_printf("Usage: autoreconn <cycle|last|off|resume>\r\n");
    } else if (strncmp(cmd, "autoreconn ", 11) == 0) {
        const char *arg = cmd + 11;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "cycle") == 0 || strcasecmp(arg, "on") == 0) {
            (void)bt_a2dp_mgr_set_autoreconn_mode(BT_AUTORECONN_CYCLE);
            cli_printf("AutoReconn -> CYCLE (top 3 remembered headsets, saved to NVS)\r\n");
        } else if (strcasecmp(arg, "last") == 0) {
            (void)bt_a2dp_mgr_set_autoreconn_mode(BT_AUTORECONN_LAST);
            cli_printf("AutoReconn -> LAST (most recent headset, saved to NVS)\r\n");
        } else if (strcasecmp(arg, "off") == 0) {
            (void)bt_a2dp_mgr_set_autoreconn_mode(BT_AUTORECONN_OFF);
            cli_printf("AutoReconn -> OFF (saved to NVS)\r\n");
        } else if (strcasecmp(arg, "resume") == 0) {
            bt_a2dp_mgr_pause_autoreconn(false);
            cli_printf("AutoReconn resumed (%s)\r\n",
                       bt_autoreconn_mode_str(bt_a2dp_mgr_get_autoreconn_mode()));
        } else {
            cli_printf("Usage: autoreconn <cycle|last|off|resume>\r\n");
        }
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
#if UC_BR_EDR_DYNAMIC_TX_PWR_EN
        int8_t d_min = 0, d_max = 0;
        esp_err_t d_err = esp_bredr_acl_dft_tx_power_range_get(&d_min, &d_max);
        cli_printf("ACL Dft Range : %s (min=%d dBm, max=%d dBm)\r\n",
                   esp_err_to_name(d_err), (int)d_min, (int)d_max);
#endif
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
            if (*p != '\0') {
                sec = (uint32_t)strtoul(p, NULL, 10);
            }
            cli_printf("Running dual-core CPU+FPU+SRAM stress test for %lu s @ %lu MHz...\r\n",
                       (unsigned long)sec, (unsigned long)cpu_oc_get_freq_mhz());
            cpu_oc_stress_result_t res;
            if (cpu_oc_run_stress(sec, &res) == ESP_OK) {
                cli_printf("STRESS %s: dur=%lu ms, iters=%lu, errors=%lu, meas=%lu MHz, die=%.1f->%.1f C\r\n",
                           res.passed ? "PASS" : "FAIL",
                           (unsigned long)res.duration_ms,
                           (unsigned long)res.iterations,
                           (unsigned long)res.errors,
                           (unsigned long)res.measured_mhz,
                           (double)res.temp_start_c, (double)res.temp_peak_c);
            } else {
                cli_printf("STRESS ERROR: failed to start\r\n");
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
    } else if (strcmp(cmd, "dsp") == 0 || strcmp(cmd, "dsp status") == 0) {
        s31_dsp_config_t dc;
        audio_dsp_telemetry_t dt;
        audio_dsp_get_config(&dc);
        audio_dsp_get_telemetry(&dt);
        cli_printf("\r\n=== Audio DSP Engine (Core 1 FPU) ===\r\n");
        cli_printf("Master : %s | Preamp: %.1f dB | Rate: %lu Hz | Cost: avg=%lu max=%lu us\r\n",
                   dc.master_enable ? "ON" : "BYPASS", (double)dc.preamp_db,
                   (unsigned long)dt.active_rate_hz,
                   (unsigned long)dt.avg_us, (unsigned long)dt.max_us);
        cli_printf("Chain  : %s -> %s -> %s -> %s\r\n",
                   audio_dsp_mod_str(dc.order[0]), audio_dsp_mod_str(dc.order[1]),
                   audio_dsp_mod_str(dc.order[2]), audio_dsp_mod_str(dc.order[3]));
        cli_printf("Modules: EQ=%s | VBass=%s (fc=%.0fHz drv=%.2f mix=%.2f) | Exciter=%s (fc=%.0fHz drv=%.2f mix=%.2f) | Limiter=%s (ceil=%.1fdB GR=%.1fdB)\r\n",
                   dc.eq_enable ? "ON" : "OFF",
                   dc.vbass_enable ? "ON" : "OFF", (double)dc.vbass_cutoff_hz, (double)dc.vbass_drive, (double)dc.vbass_mix,
                   dc.exciter_enable ? "ON" : "OFF", (double)dc.exciter_freq_hz, (double)dc.exciter_drive, (double)dc.exciter_mix,
                   dc.limiter_enable ? "ON" : "OFF", (double)dc.limiter_ceil_db, (double)dt.limiter_gr_x10 / 10.0);
        cli_printf("Meters : In L/R=%.1f/%.1f dBFS | Out L/R=%.1f/%.1f dBFS\r\n",
                   (double)dt.peak_in_l_x10 / 10.0, (double)dt.peak_in_r_x10 / 10.0,
                   (double)dt.peak_out_l_x10 / 10.0, (double)dt.peak_out_r_x10 / 10.0);
        for (uint32_t i = 0; i < S31_DSP_EQ_BANDS; i++) {
            cli_printf("  B%u [%c] %-6s %7.1f Hz  %+5.1f dB  Q=%.2f\r\n",
                       (unsigned)i, dc.bands[i].enabled ? '*' : ' ',
                       audio_dsp_bq_type_str((s31_bq_type_t)dc.bands[i].type),
                       (double)dc.bands[i].freq_hz, (double)dc.bands[i].gain_db, (double)dc.bands[i].q);
        }
        cli_printf("\r\n");
    } else if (strncmp(cmd, "dsp ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        if (strcasecmp(arg, "on") == 0) {
            audio_dsp_set_master(true);
            cli_printf("DSP master -> ON\r\n");
        } else if (strcasecmp(arg, "off") == 0 || strcasecmp(arg, "bypass") == 0) {
            audio_dsp_set_master(false);
            cli_printf("DSP master -> BYPASS (bit-perfect)\r\n");
        } else if (strcasecmp(arg, "reset") == 0) {
            audio_dsp_reset_defaults();
            audio_dsp_reset_telemetry();
            cli_printf("DSP reset to flat defaults.\r\n");
        } else if (strcasecmp(arg, "save") == 0) {
            esp_err_t err = audio_dsp_save_nvs();
            cli_printf("DSP save NVS: %s\r\n", esp_err_to_name(err));
        } else if (strncmp(arg, "preamp ", 7) == 0) {
            s31_dsp_config_t dc;
            audio_dsp_get_config(&dc);
            dc.preamp_db = strtof(arg + 7, NULL);
            (void)audio_dsp_set_config(&dc);
            cli_printf("DSP preamp -> %.1f dB\r\n", (double)dc.preamp_db);
        } else if (strncmp(arg, "eq ", 3) == 0) {
            unsigned idx = 0;
            char tstr[16] = {0};
            float hz = 1000.0f, gdb = 0.0f, q = 1.41f;
            if (sscanf(arg + 3, "%u %15s %f %f %f", &idx, tstr, &hz, &gdb, &q) >= 4 && idx < S31_DSP_EQ_BANDS) {
                s31_bq_type_t bt = S31_BQ_PEAKING;
                if (strcasecmp(tstr, "lshelf") == 0) bt = S31_BQ_LOWSHELF;
                else if (strcasecmp(tstr, "hshelf") == 0) bt = S31_BQ_HIGHSHELF;
                else if (strcasecmp(tstr, "lpf") == 0) bt = S31_BQ_LOWPASS;
                else if (strcasecmp(tstr, "hpf") == 0) bt = S31_BQ_HIGHPASS;
                else if (strcasecmp(tstr, "bpf") == 0) bt = S31_BQ_BANDPASS;
                else if (strcasecmp(tstr, "notch") == 0) bt = S31_BQ_NOTCH;
                bool en = (strcasecmp(tstr, "off") != 0);
                esp_err_t err = audio_dsp_set_band((uint8_t)idx, en, bt, hz, gdb, q);
                cli_printf("DSP EQ B%u -> %s %.1f Hz %+.1f dB Q=%.2f: %s\r\n",
                           idx, en ? audio_dsp_bq_type_str(bt) : "OFF",
                           (double)hz, (double)gdb, (double)q, esp_err_to_name(err));
            } else {
                cli_printf("Usage: dsp eq <0..9> <peak|lshelf|hshelf|lpf|hpf|bpf|notch|off> <Hz> <dB> [Q]\r\n");
            }
        } else if (strncmp(arg, "vbass ", 6) == 0) {
            s31_dsp_config_t dc;
            audio_dsp_get_config(&dc);
            char sw[16] = {0};
            float fc = dc.vbass_cutoff_hz, drv = dc.vbass_drive, mix = dc.vbass_mix;
            int n = sscanf(arg + 6, "%15s %f %f %f", sw, &fc, &drv, &mix);
            if (n >= 1) {
                dc.vbass_enable = (strcasecmp(sw, "on") == 0 || strcmp(sw, "1") == 0) ? 1u : 0u;
                dc.vbass_cutoff_hz = fc; dc.vbass_drive = drv; dc.vbass_mix = mix;
                (void)audio_dsp_set_config(&dc);
                cli_printf("DSP VBass -> %s (fc=%.0fHz drv=%.2f mix=%.2f)\r\n",
                           dc.vbass_enable ? "ON" : "OFF", (double)dc.vbass_cutoff_hz,
                           (double)dc.vbass_drive, (double)dc.vbass_mix);
            }
        } else if (strncmp(arg, "exciter ", 8) == 0) {
            s31_dsp_config_t dc;
            audio_dsp_get_config(&dc);
            char sw[16] = {0};
            float fc = dc.exciter_freq_hz, drv = dc.exciter_drive, mix = dc.exciter_mix;
            int n = sscanf(arg + 8, "%15s %f %f %f", sw, &fc, &drv, &mix);
            if (n >= 1) {
                dc.exciter_enable = (strcasecmp(sw, "on") == 0 || strcmp(sw, "1") == 0) ? 1u : 0u;
                dc.exciter_freq_hz = fc; dc.exciter_drive = drv; dc.exciter_mix = mix;
                (void)audio_dsp_set_config(&dc);
                cli_printf("DSP Exciter -> %s (fc=%.0fHz drv=%.2f mix=%.2f)\r\n",
                           dc.exciter_enable ? "ON" : "OFF", (double)dc.exciter_freq_hz,
                           (double)dc.exciter_drive, (double)dc.exciter_mix);
            }
        } else if (strncmp(arg, "limiter ", 8) == 0) {
            s31_dsp_config_t dc;
            audio_dsp_get_config(&dc);
            char sw[16] = {0};
            float ceil_db = dc.limiter_ceil_db;
            if (sscanf(arg + 8, "%15s %f", sw, &ceil_db) >= 1) {
                dc.limiter_enable = (strcasecmp(sw, "on") == 0 || strcmp(sw, "1") == 0) ? 1u : 0u;
                dc.limiter_ceil_db = ceil_db;
                (void)audio_dsp_set_config(&dc);
                cli_printf("DSP Limiter -> %s (ceil=%.1f dB)\r\n",
                           dc.limiter_enable ? "ON" : "OFF", (double)dc.limiter_ceil_db);
            }
        } else {
            cli_printf("Unknown dsp subcommand. Run 'dsp' or 'help'.\r\n");
        }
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
    } else if (req.op == S31_OP_BT_STATUS) {
        bt_a2dp_status_t bt;
        uac2_diag_snapshot_t diag;
        audio_pipe_stats_t ps;
        uint32_t hid_sent = 0, ac_int_sent = 0;
        bt_a2dp_mgr_get_status(&bt);
        uac2_device_get_diag(&diag);
        audio_encoder_pipeline_get_stats(&ps);
        uac2_device_get_ctrl_stats(&hid_sent, &ac_int_sent);

        s31_ctrl_bt_status_t st;
        memset(&st, 0, sizeof(st));
        st.link_state        = (uint8_t)bt.link_state;
        st.media_state       = (uint8_t)bt.media_state;
        st.active_codec      = (uint8_t)bt.active_codec;
        st.ldac_eqmid        = (uint8_t)bt.ldac_eqmid;
        st.scanning          = bt.scanning ? 1u : 0u;
        st.avrc_connected    = bt.avrc_connected ? 1u : 0u;
        st.avrc_abs_vol      = bt.avrc_abs_vol_supported ? 1u : 0u;
        st.avrc_vol          = bt.avrc_vol;
        st.usb_mounted       = diag.mounted ? 1u : 0u;
        st.usb_hs            = diag.high_speed ? 1u : 0u;
        st.usb_play_active   = diag.play_active ? 1u : 0u;
        st.usb_play_mute     = diag.play_mute ? 1u : 0u;
        st.usb_play_vol_q8   = diag.play_vol_q8;
        st.audio_mtu         = bt.audio_mtu;
        st.bt_rate_hz        = bt.sample_rate_hz;
        st.bt_bitrate_bps    = (audio_encoder_pipeline_is_running() && ps.ldac_actual_bitrate > 0u)
                               ? ps.ldac_actual_bitrate : bt.bitrate_bps;
        st.usb_play_rate_hz  = diag.play_rate;
        st.peer_cod          = bt.peer_cod;
        st.hid_reports_sent  = hid_sent;
        st.ac_int_sent       = ac_int_sent;
        st.avrc_pt_rx_count  = bt.avrc_pt_rx_count;
        memcpy(st.peer_bda, bt.peer_bda, 6u);
        st.avrc_tg_connected = bt.avrc_tg_connected ? 1u : 0u;
        st.peer_battery_pct  = bt.peer_battery_pct;
        strlcpy(st.peer_name, bt.peer_name, sizeof(st.peer_name));

        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &st, sizeof(st));
        plen     = (uint16_t)sizeof(st);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_BT_SCAN) {
        esp_err_t err = (req.arg0 == 0u)
            ? bt_a2dp_mgr_scan_stop()
            : bt_a2dp_mgr_scan_start((uint8_t)(req.arg0 > 30u ? 30u : req.arg0));
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BT_SCAN_LIST) {
        bt_scan_dev_t devs[12];
        const size_t cnt = bt_a2dp_mgr_get_scan_results(devs, 12u);
        uint8_t *dst = s_vnd_tx + S31_IAP_HDR_SIZE;
        for (size_t i = 0; i < cnt; i++) {
            s31_ctrl_scan_entry_t e;
            memset(&e, 0, sizeof(e));
            memcpy(e.bda, devs[i].bda, 6u);
            e.rssi     = devs[i].rssi;
            e.is_audio = devs[i].is_audio ? 1u : 0u;
            e.cod      = devs[i].cod;
            strlcpy(e.name, devs[i].name, sizeof(e.name));
            memcpy(dst + i * sizeof(e), &e, sizeof(e));
        }
        plen     = (uint16_t)(cnt * sizeof(s31_ctrl_scan_entry_t));
        rep.arg0 = S31_ST_OK;
        rep.arg1 = (uint32_t)cnt;
    } else if (req.op == S31_OP_BT_MEM_LIST) {
        bt_mem_dev_t devs[BT_MEM_MAX_DEVICES];
        const size_t cnt = bt_a2dp_mgr_get_remembered(devs, BT_MEM_MAX_DEVICES);
        uint8_t *dst = s_vnd_tx + S31_IAP_HDR_SIZE;
        for (size_t i = 0; i < cnt; i++) {
            s31_ctrl_mem_entry_t e;
            memset(&e, 0, sizeof(e));
            memcpy(e.bda, devs[i].bda, 6u);
            e.pref_codec   = devs[i].pref_codec;
            e.pref_eqmid   = devs[i].pref_eqmid;
            e.pref_rate_hz = devs[i].pref_rate_hz;
            e.cod          = devs[i].cod;
            strlcpy(e.name, devs[i].name, sizeof(e.name));
            memcpy(dst + i * sizeof(e), &e, sizeof(e));
        }
        plen     = (uint16_t)(cnt * sizeof(s31_ctrl_mem_entry_t));
        rep.arg0 = S31_ST_OK;
        rep.arg1 = (uint32_t)cnt;
    } else if (req.op == S31_OP_BT_CONNECT) {
        esp_err_t err = ESP_ERR_INVALID_ARG;
        if (req.len == 6u && (size_t)(S31_IAP_HDR_SIZE + 6u) <= n) {
            esp_bd_addr_t bda;
            memcpy(bda, s_vnd_rx + S31_IAP_HDR_SIZE, 6u);
            err = bt_a2dp_mgr_connect(bda);
        } else {
            err = bt_a2dp_mgr_connect_index((size_t)req.arg0);
        }
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BT_DISCONNECT) {
        esp_err_t err = bt_a2dp_mgr_disconnect();
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BT_SET_CODEC) {
        const bt_codec_kind_t c = (bt_codec_kind_t)(req.arg0 & 0xFFu);
        const bt_ldac_eqmid_t eq = (bt_ldac_eqmid_t)((req.arg0 >> 8) & 0xFFu);
        esp_err_t err = bt_a2dp_mgr_set_codec(c, req.arg1, eq);
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BT_SET_VOL) {
        const uint8_t v = (uint8_t)(req.arg0 > 127u ? 127u : req.arg0);
        esp_err_t err = bt_a2dp_mgr_set_volume(v);
        if (req.arg1 & 1u) {
            uac2_device_notify_play_volume(bt_a2dp_avrc_vol_to_q8(v), v == 0u);
        }
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BT_HID_KEY) {
        const bool ok = uac2_device_send_hid_consumer((uint16_t)(req.arg0 & 0xFFFFu));
        rep.arg0 = ok ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BT_FORGET) {
        if (req.len == 6u && (size_t)(S31_IAP_HDR_SIZE + 6u) <= n) {
            esp_bd_addr_t bda;
            memcpy(bda, s_vnd_rx + S31_IAP_HDR_SIZE, 6u);
            bt_a2dp_mgr_forget_remembered(bda);
            (void)esp_bt_gap_remove_bond_device(bda);
            (void)esp_ble_remove_bond_device(bda);
            rep.arg0 = S31_ST_OK;
        } else if (req.arg0 == 0xFFFFFFFFu) {
            bt_a2dp_mgr_forget_remembered(NULL);
            clear_all_bonds();
            rep.arg0 = S31_ST_OK;
        } else {
            rep.arg0 = S31_ST_BAD_REQUEST;
        }
    } else if (req.op == S31_OP_BT_CPU_LOAD) {
        cpu_prof_snapshot_t cpu;
        audio_pipe_stats_t ps;
        cpu_prof_get_fast_snapshot(&cpu);
        audio_encoder_pipeline_get_stats(&ps);
        s31_ctrl_cpu_load_t out;
        memset(&out, 0, sizeof(out));
        out.core0_pct_x10   = cpu.core0_pct_x10;
        out.core1_pct_x10   = cpu.core1_pct_x10;
        out.total_pct_x10   = cpu.total_pct_x10;
        out.enc_avg_us      = ps.enc_avg_us;
        out.enc_max_us      = ps.enc_max_us;
        out.frame_budget_us = ps.frame_budget_us;
        out.free_internal_b = cpu.free_internal_b;
        out.free_psram_b    = cpu.free_psram_b;
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &out, sizeof(out));
        plen     = (uint16_t)sizeof(out);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_BT_SET_AAC) {
        const uint32_t bps = (req.arg0 < 24000u) ? 24000u : ((req.arg0 > 320000u) ? 320000u : req.arg0);
        const bool vbr   = (req.arg1 & 1u) != 0u;
        const bool force = (req.arg1 & 2u) != 0u;
        bt_a2dp_mgr_set_aac_params(bps, vbr, force);
        rep.arg0 = S31_ST_OK;
    } else if (req.op == S31_OP_BT_SET_SBC) {
        const uint8_t bp   = (uint8_t)(req.arg0 & 0xFFu);
        const bool    dual = ((req.arg0 >> 8) & 0xFFu) != 0u;
        bt_a2dp_mgr_set_sbc_params(bp, dual);
        rep.arg0 = S31_ST_OK;
    } else if (req.op == S31_OP_BT_SET_LHDC) {
        bt_a2dp_mgr_set_lhdc_quality((uint8_t)(req.arg0 & 0xFFu));
        rep.arg0 = S31_ST_OK;
    } else if (req.op == S31_OP_SYS_TELEM) {
        cpu_prof_snapshot_t cpu;
        audio_pipe_stats_t ps;
        bt_a2dp_status_t bt;
        cpu_oc_info_t oc;
        audio_dsp_telemetry_t dt;
        cpu_prof_get_fast_snapshot(&cpu);
        audio_encoder_pipeline_get_stats(&ps);
        bt_a2dp_mgr_get_status(&bt);
        cpu_oc_get_info(&oc);
        audio_dsp_get_telemetry(&dt);

        s31_ctrl_sys_telem_t out;
        memset(&out, 0, sizeof(out));
        out.core0_pct_x10    = cpu.core0_pct_x10;
        out.core1_pct_x10    = cpu.core1_pct_x10;
        out.total_pct_x10    = cpu.total_pct_x10;
        out.die_temp_x10     = oc.temp_valid ? (int16_t)(oc.temp_c * 10.0f) : -990;
        out.cpu_mhz          = (uint16_t)oc.measured_mhz;
        out.aac_vbr          = bt.aac_pref_vbr ? 1u : 0u;
        out.aac_force        = bt.aac_pref_force ? 1u : 0u;
        out.aac_pref_bitrate = bt.aac_pref_bitrate;
        out.sbc_bitpool      = bt.sbc_pref_bitpool;
        out.sbc_dual_ch      = bt.sbc_pref_dual_ch ? 1u : 0u;
        out.lhdc_quality     = bt.lhdc_quality;
        out.dsp_active       = dt.master_enable ? 1u : 0u;
        out.enc_avg_us       = ps.enc_avg_us;
        out.enc_max_us       = ps.enc_max_us;
        out.frame_budget_us  = ps.frame_budget_us;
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
        out.tx_pkts_ok       = ps.tx_packets_ok;
        out.tx_drops         = ps.tx_drops;
        out.ring_used_b      = ps.ring_used_bytes;
        out.ring_cap_b       = ps.ring_capacity_bytes;
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &out, sizeof(out));
        plen     = (uint16_t)sizeof(out);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_BLE_STATUS) {
        ble_audio_tx_status_t bs;
        bt_le_audio_tx_get_status(&bs);
        s31_ctrl_ble_status_t out;
        memset(&out, 0, sizeof(out));
        out.state             = (uint8_t)bs.state;
        out.scanning          = bs.scanning ? 1u : 0u;
        out.connected         = bs.connected ? 1u : 0u;
        out.tws_stereo        = bs.tws_stereo ? 1u : 0u;
        out.peer2_connected   = bs.peer2_connected ? 1u : 0u;
        out.peer_has_lc3      = bs.peer_has_lc3 ? 1u : 0u;
        out.peer_has_lc3plus  = bs.peer_has_lc3plus ? 1u : 0u;
        out.sink_ep_count     = bs.sink_ep_count;
        out.active_cis_count  = bs.active_cis_count;
        out.pref_codec        = (uint8_t)bs.pref_codec;
        out.active_codec      = (uint8_t)bs.active_codec;
        out.usb_feeding       = bs.usb_feeding ? 1u : 0u;
        out.vcp_active        = bs.vcp_active ? 1u : 0u;
        out.vcp_vol           = bs.vcp_vol;
        out.vcp_mute          = bs.vcp_mute ? 1u : 0u;
        out.peer_battery_pct  = bs.peer_battery_pct;
        out.conn_handle       = bs.conn_handle;
        out.peer2_conn_handle = bs.peer2_conn_handle;
        out.pref_rate_hz      = bs.pref_rate_hz;
        out.pref_frame_us     = bs.pref_frame_us;
        out.pref_bitrate_bps  = bs.pref_bitrate_bps;
        out.active_rate_hz    = bs.active_rate_hz;
        out.active_frame_us   = bs.active_frame_us;
        out.active_bitrate_bps= bs.active_bitrate_bps;
        out.enc_avg_us        = bs.enc_avg_us;
        out.enc_max_us        = bs.enc_max_us;
        out.tx_sdus_err       = bs.tx_sdus_err;
        out.tx_sdus_late      = bs.tx_sdus_late;
        out.tx_lead_us        = bs.tx_lead_us;
        out.tx_sdus_ok_lo     = (uint32_t)bs.tx_sdus_ok;
        memcpy(out.peer_addr_msb, bs.peer_addr_msb, 6u);
        memcpy(out.peer2_addr_msb, bs.peer2_addr_msb, 6u);
        strlcpy(out.peer_name, bs.peer_name, sizeof(out.peer_name));
        strlcpy(out.peer2_name, bs.peer2_name, sizeof(out.peer2_name));
        memcpy(s_vnd_tx + S31_IAP_HDR_SIZE, &out, sizeof(out));
        plen     = (uint16_t)sizeof(out);
        rep.arg0 = S31_ST_OK;
        rep.arg1 = plen;
    } else if (req.op == S31_OP_BLE_SCAN) {
        esp_err_t err = (req.arg0 == 0u)
            ? bt_le_audio_tx_scan_stop()
            : bt_le_audio_tx_scan_start((uint8_t)(req.arg0 > 30u ? 30u : req.arg0));
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BLE_SCAN_LIST) {
        ble_audio_scan_dev_t devs[BLE_AUDIO_MAX_SCAN_DEVS];
        const size_t cnt = bt_le_audio_tx_get_scan_results(devs, BLE_AUDIO_MAX_SCAN_DEVS);
        uint8_t *dst = s_vnd_tx + S31_IAP_HDR_SIZE;
        for (size_t i = 0; i < cnt; i++) {
            s31_ctrl_ble_scan_entry_t e;
            memset(&e, 0, sizeof(e));
            memcpy(e.addr_msb, devs[i].addr_msb, 6u);
            e.addr_type      = devs[i].addr_type;
            e.rssi           = devs[i].rssi;
            e.lea_flags      = devs[i].lea_flags;
            e.has_ascs       = devs[i].has_ascs ? 1u : 0u;
            e.has_rsi        = devs[i].has_rsi ? 1u : 0u;
            e.audio_contexts = devs[i].audio_contexts;
            strlcpy(e.name, devs[i].name, sizeof(e.name));
            memcpy(dst + i * sizeof(e), &e, sizeof(e));
        }
        plen     = (uint16_t)(cnt * sizeof(s31_ctrl_ble_scan_entry_t));
        rep.arg0 = S31_ST_OK;
        rep.arg1 = (uint32_t)cnt;
    } else if (req.op == S31_OP_BLE_CONNECT) {
        esp_err_t err = ESP_ERR_INVALID_ARG;
        if (req.len == 14u && (size_t)(S31_IAP_HDR_SIZE + 14u) <= n) {
            const uint8_t *pl = s_vnd_rx + S31_IAP_HDR_SIZE;
            err = bt_le_audio_tx_connect_pair(pl, pl[6], pl + 7, pl[13]);
        } else if (req.len == 7u && (size_t)(S31_IAP_HDR_SIZE + 7u) <= n) {
            const uint8_t *pl = s_vnd_rx + S31_IAP_HDR_SIZE;
            err = bt_le_audio_tx_connect_addr(pl, pl[6]);
        } else if (req.arg1 != 0xFFFFu && req.arg1 != 0xFFFFFFFFu) {
            err = bt_le_audio_tx_connect_pair_index((size_t)req.arg0, (size_t)req.arg1);
        } else {
            err = bt_le_audio_tx_connect_index((size_t)req.arg0);
        }
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BLE_DISCONNECT) {
        esp_err_t err = bt_le_audio_tx_disconnect();
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BLE_SET_CODEC) {
        const ble_audio_codec_mode_t mode = (req.arg0 & 0xFFu) ? BLE_AUDIO_CODEC_LC3PLUS : BLE_AUDIO_CODEC_LC3;
        const uint8_t dcode = (uint8_t)((req.arg0 >> 8) & 0xFFu);
        const uint32_t dur_us = (dcode == 2u) ? 5000u : ((dcode == 1u) ? 7500u : 10000u);
        const uint32_t kbps = (req.arg0 >> 16) & 0xFFFFu;
        esp_err_t err = bt_le_audio_tx_set_codec(mode, req.arg1, dur_us, kbps);
        rep.arg0 = (err == ESP_OK) ? S31_ST_OK : S31_ST_STATE;
    } else if (req.op == S31_OP_BLE_SET_VOL) {
        esp_err_t err = bt_le_audio_tx_set_volume((uint8_t)(req.arg0 & 0xFFu), (req.arg1 & 1u) != 0u);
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
            cli_printf("\r\nESP32-S31 A2DP TX (LDAC/AAC/SBC) Console ready. Type 'help'.\r\n> ");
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

esp_err_t uac2_console_init(void)
{
    s_cdc_mtx = xSemaphoreCreateMutex();
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run && run->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN &&
        run->subtype < ESP_PARTITION_SUBTYPE_APP_OTA_MAX) {
        s_running_slot = (uint8_t)(run->subtype - ESP_PARTITION_SUBTYPE_APP_OTA_MIN);
    }
    ESP_LOGI(TAG, "Starting CDC/WinUSB console (running in ota_%u)", (unsigned)s_running_slot);

    if (xTaskCreatePinnedToCore(console_task, "uac2_cli", 10240, NULL, 5, NULL, 0) != pdPASS) {
        return ESP_FAIL;
    }
    return ESP_OK;
}
