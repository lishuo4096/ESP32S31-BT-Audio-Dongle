/*
 * UAC2 Dual-Clock-Source Full-Duplex Device Core - ESP32-S31
 *
 * Design:
 *   - Core 0: TinyUSB device task (tud_task) + USB OTG HS ISR + Control worker
 *   - Core 1: 1 ms esp_timer-paced audio pump task draining USB OUT FIFO and
 *             feeding USB IN FIFO via hardware-agnostic audio_backend.h
 *   - Dual Clock Sources:
 *       CS4 (0x04) -> Playback IT1/FU2/OT3
 *       CS5 (0x05) -> Capture  IT7/FU8/OT6
 *     Both implement SAM_FREQ (GET_CUR/SET_CUR/GET_RANGE) and CLK_VALID (GET_CUR=1).
 *   - Dual Feature Units:
 *       FU2 (0x02) -> Master Mute + Volume (Play)
 *       FU8 (0x08) -> Master Mute + Volume (Capture)
 *   - Independent AS alternate settings:
 *       AS Play (if 1): alt 0=off, 1=32b, 2=24b, 3=16b
 *       AS Cap  (if 2): alt 0=off, 1=32b, 2=24b, 3=16b
 */

#include "uac2_device.h"
#include "uac2_config.h"
#include "uac2_descriptors.h"
#include "uac2_diag.h"
#include "uac2_iso_probe.h"
#include "uac2_led.h"
#include "audio_backend.h"
#include "audio_dsp.h"

#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_private/usb_phy.h"
#include "esp_timer.h"
#include "soc/usb_otghs_reg.h"
#include "tusb.h"

static const char *TAG = "uac2_dev";

/* Target ~3 ms @ 96 kHz / 24-bit stereo (1728 B) inside the 5,880 B SW OUT FIFO.
 * Keeping fifo_threshold <= 2048 prevents TinyUSB's HS FIFO_COUNT integer division
 * ((max_value - nominal) / fifo_threshold / 8) from truncating to 0 at 44.1 kHz. */
#define UAC2_FB_TARGET_BYTES    1728u

/* Max 1 ms chunk = 96 frames @ 96 kHz * 2 ch * 3 B = 576 B */
#define UAC2_PUMP_MAX_FRAMES_1MS    96u
#define UAC2_PUMP_MAX_BYTES_1MS     (UAC2_PUMP_MAX_FRAMES_1MS * UAC2_AUDIO_CHANNELS * 3u)

/* Control task notification bits */
#define EVT_PLAY_FMT    (1u << 0)
#define EVT_CAP_FMT     (1u << 1)
#define EVT_PLAY_VOL    (1u << 2)
#define EVT_CAP_VOL     (1u << 3)
#define EVT_BUS_RESET   (1u << 4)
#define EVT_VOL_NOTIFY  (1u << 5)
#define EVT_HID_KEY     (1u << 6)

typedef struct {
    volatile bool     mounted;
    volatile bool     high_speed;
    volatile bool     suspended;

    volatile uint32_t play_rate;
    volatile uint8_t  play_alt;
    volatile bool     play_active;
    volatile bool     play_mute;
    volatile int16_t  play_vol_q8;

    volatile uint32_t cap_rate;
    volatile uint8_t  cap_alt;
    volatile bool     cap_active;
    volatile bool     cap_mute;
    volatile int16_t  cap_vol_q8;

    volatile uint32_t iso_rx_pkts;
    volatile uint32_t iso_rx_bytes;
    volatile uint32_t iso_tx_pkts;
    volatile uint32_t iso_tx_bytes;

    volatile uint16_t play_fifo_min;
    volatile uint16_t play_fifo_max;
    volatile uint32_t play_short_reads;
    volatile uint32_t cap_short_writes;
    volatile uint32_t pump_ticks;

    /* Fractional Bresenham frame accumulators for exact 44.1k-family 1ms pacing */
    uint32_t          play_frac_acc;
    uint32_t          cap_frac_acc;

    /* Phase 1: AVRCP <-> UAC2 FU2 sync & HID Consumer Control */
    volatile int64_t  vol_notify_us;
    volatile bool     vol_notify_mute_dirty;
    volatile uint32_t ac_int_sent;
    volatile uint32_t hid_reports_sent;
    QueueHandle_t     hid_queue;

    usb_phy_handle_t  phy_hdl;
    TaskHandle_t      ctrl_task;
    TaskHandle_t      pump_task;
    esp_timer_handle_t pump_timer;
} uac2_ctx_t;

static uac2_ctx_t s_ctx = {
    .play_rate     = UAC2_DEFAULT_RATE,
    .cap_rate      = UAC2_DEFAULT_RATE,
    .play_fifo_min = 0xFFFFu,
    .play_fifo_max = 0u,
};

static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t s_play_staging[UAC2_PUMP_MAX_BYTES_1MS] __attribute__((aligned(4)));
static uint8_t s_cap_staging[UAC2_PUMP_MAX_BYTES_1MS]  __attribute__((aligned(4)));

/* ---------------- Helper Utilities ---------------- */

static inline uint32_t read_reg_ro(uint32_t addr)
{
    return *(volatile uint32_t *)(uintptr_t)addr;
}

static bool is_bus_high_speed(void)
{
    return (tud_speed_get() == TUSB_SPEED_HIGH);
}

static void notify_ctrl(uint32_t bits)
{
    if (s_ctx.ctrl_task != NULL) {
        xTaskNotify(s_ctx.ctrl_task, bits, eSetBits);
    }
}

static uint32_t calc_frames_for_1ms(uint32_t rate_hz, uint32_t *frac_acc)
{
    uint32_t frames = rate_hz / 1000u;
    *frac_acc += rate_hz % 1000u;
    if (*frac_acc >= 1000u) {
        *frac_acc -= 1000u;
        frames++;
    }
    if (frames > UAC2_PUMP_MAX_FRAMES_1MS) {
        frames = UAC2_PUMP_MAX_FRAMES_1MS;
    }
    return frames;
}

/* ---------------- TinyUSB Device & Audio Callbacks ---------------- */

void tud_mount_cb(void)
{
    const bool hs = is_bus_high_speed();
    portENTER_CRITICAL(&s_state_mux);
    s_ctx.mounted    = true;
    s_ctx.high_speed = hs;
    s_ctx.suspended  = false;
    /* Clamp rates if enumerated at Full Speed */
    if (!hs) {
        if (!uac2_desc_is_rate_supported(false, s_ctx.play_rate)) {
            s_ctx.play_rate = UAC2_MAX_RATE_FS;
        }
        if (!uac2_desc_is_cap_rate_supported(false, s_ctx.cap_rate)) {
            s_ctx.cap_rate = UAC2_DEFAULT_RATE;
        }
    }
    s_ctx.play_fifo_min = 0xFFFFu;
    s_ctx.play_fifo_max = 0u;
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(EVT_PLAY_FMT | EVT_CAP_FMT);
    uac2_led_notify_usb_bus(true, false);
    ESP_LOGI(TAG, "USB mounted (%s speed)", hs ? "HIGH" : "FULL");
}

void tud_umount_cb(void)
{
    portENTER_CRITICAL(&s_state_mux);
    s_ctx.mounted     = false;
    s_ctx.suspended   = false;
    s_ctx.play_active = false;
    s_ctx.play_alt    = UAC2_ALT_OFF;
    s_ctx.cap_active  = false;
    s_ctx.cap_alt     = UAC2_ALT_OFF;
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(EVT_BUS_RESET);
    uac2_led_notify_usb_bus(false, false);
    ESP_LOGI(TAG, "USB unmounted");
}

void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;
    portENTER_CRITICAL(&s_state_mux);
    s_ctx.suspended   = true;
    s_ctx.play_active = false;
    s_ctx.cap_active  = false;
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(EVT_PLAY_FMT | EVT_CAP_FMT);
    uac2_led_notify_usb_bus(s_ctx.mounted, true);
    ESP_LOGI(TAG, "USB suspended");
}

void tud_resume_cb(void)
{
    portENTER_CRITICAL(&s_state_mux);
    s_ctx.suspended   = false;
    s_ctx.play_active = (s_ctx.play_alt != UAC2_ALT_OFF) && s_ctx.mounted;
    s_ctx.cap_active  = (s_ctx.cap_alt != UAC2_ALT_OFF) && s_ctx.mounted;
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(EVT_PLAY_FMT | EVT_CAP_FMT);
    uac2_led_notify_usb_bus(s_ctx.mounted, false);
    ESP_LOGI(TAG, "USB resumed");
}

bool tud_audio_rx_done_isr(uint8_t rhport, uint16_t n_bytes_received, uint8_t func_id,
                           uint8_t ep_out, uint8_t cur_alt_setting)
{
    (void)rhport;
    (void)func_id;
    (void)ep_out;
    (void)cur_alt_setting;
    s_ctx.iso_rx_pkts++;
    s_ctx.iso_rx_bytes += n_bytes_received;
    uac2_iso_probe_on_rx_isr(n_bytes_received, s_ctx.high_speed);
    return true;
}

bool tud_audio_tx_done_post_load_cb(uint8_t rhport, uint16_t n_bytes_copied, uint8_t func_id,
                                    uint8_t ep_in, uint8_t cur_alt_setting)
{
    (void)rhport;
    (void)func_id;
    (void)ep_in;
    (void)cur_alt_setting;
    s_ctx.iso_tx_pkts++;
    s_ctx.iso_tx_bytes += n_bytes_copied;
    return true;
}

void tud_audio_feedback_params_cb(uint8_t func_id, uint8_t alt_itf,
                                  audio_feedback_params_t *feedback_param)
{
    (void)func_id;
    (void)alt_itf;
    feedback_param->method      = AUDIO_FEEDBACK_METHOD_FIFO_COUNT;
    feedback_param->sample_freq = s_ctx.play_rate;
    feedback_param->fifo_count.fifo_threshold = UAC2_FB_TARGET_BYTES;
}

/* ---------------- UAC2 Clock Source Requests (CS4 Play / CS5 Cap) ---------------- */

static bool handle_clock_get(uint8_t rhport, audio_control_request_t const *req)
{
    const bool is_play = (req->bEntityID == UAC2_ENTITY_PLAY_CLK);

    if (req->bControlSelector == AUDIO20_CS_CTRL_SAM_FREQ) {
        if (req->bRequest == AUDIO20_CS_REQ_CUR) {
            const uint32_t rate = is_play ? s_ctx.play_rate : s_ctx.cap_rate;
            audio_control_cur_4_t cur = { .bCur = (int32_t)tu_htole32(rate) };
            return tud_audio_buffer_and_schedule_control_xfer(
                rhport, (tusb_control_request_t const *)req, &cur, sizeof(cur));
        }
        if (req->bRequest == AUDIO20_CS_REQ_RANGE) {
            size_t count = 0;
            const uint32_t *rates = is_play
                ? uac2_desc_get_rates(is_bus_high_speed(), &count)
                : uac2_desc_get_cap_rates(is_bus_high_speed(), &count);
            /* Maximum 8 discrete rates fit in CFG_TUD_AUDIO_FUNC_1_CTRL_BUF_SZ (128 B) */
            audio_control_range_4_n_t(8) range;
            memset(&range, 0, sizeof(range));
            if (count > 8u) {
                count = 8u;
            }
            range.wNumSubRanges = tu_htole16((uint16_t)count);
            for (size_t i = 0; i < count; i++) {
                range.subrange[i].bMin = (int32_t)tu_htole32(rates[i]);
                range.subrange[i].bMax = (int32_t)tu_htole32(rates[i]);
                range.subrange[i].bRes = 0;
            }
            const uint16_t xfer_len = (uint16_t)(2u + count * sizeof(range.subrange[0]));
            return tud_audio_buffer_and_schedule_control_xfer(
                rhport, (tusb_control_request_t const *)req, &range, xfer_len);
        }
    } else if (req->bControlSelector == AUDIO20_CS_CTRL_CLK_VALID &&
               req->bRequest == AUDIO20_CS_REQ_CUR) {
        /* Must answer GET_CUR(CLK_VALID) when bmControls D3..2 != 0 */
        audio_control_cur_1_t valid = { .bCur = 1 };
        return tud_audio_buffer_and_schedule_control_xfer(
            rhport, (tusb_control_request_t const *)req, &valid, sizeof(valid));
    }

    return false;
}

static bool handle_clock_set(audio_control_request_t const *req, uint8_t const *buf)
{
    if (req->bRequest != AUDIO20_CS_REQ_CUR ||
        req->bControlSelector != AUDIO20_CS_CTRL_SAM_FREQ ||
        req->wLength != sizeof(audio_control_cur_4_t)) {
        return false;
    }

    const uint32_t target = tu_le32toh((uint32_t)((audio_control_cur_4_t const *)buf)->bCur);
    const bool is_play = (req->bEntityID == UAC2_ENTITY_PLAY_CLK);
    const bool supported = is_play
        ? uac2_desc_is_rate_supported(is_bus_high_speed(), target)
        : uac2_desc_is_cap_rate_supported(is_bus_high_speed(), target);
    if (!supported) {
        ESP_LOGW(TAG, "CS0x%02X unsupported rate %lu Hz -> STALL",
                 req->bEntityID, (unsigned long)target);
        return false;
    }

    portENTER_CRITICAL(&s_state_mux);
    if (is_play) {
        s_ctx.play_rate = target;
    } else {
        s_ctx.cap_rate = target;
    }
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(is_play ? EVT_PLAY_FMT : EVT_CAP_FMT);
    ESP_LOGI(TAG, "%s clock SET_CUR: %lu Hz", is_play ? "PLAY" : "CAP", (unsigned long)target);
    return true;
}

/* ---------------- UAC2 Feature Unit Requests (FU2 Play / FU8 Cap) ---------------- */

static bool handle_fu_get(uint8_t rhport, audio_control_request_t const *req)
{
    const bool is_play = (req->bEntityID == UAC2_ENTITY_PLAY_FU);
    const uint8_t ch = req->bChannelNumber;
    if (ch > UAC2_AUDIO_CHANNELS) {
        return false;
    }

    if (req->bControlSelector == AUDIO20_FU_CTRL_MUTE &&
        req->bRequest == AUDIO20_CS_REQ_CUR) {
        const uint8_t m = is_play ? (uint8_t)s_ctx.play_mute : (uint8_t)s_ctx.cap_mute;
        audio_control_cur_1_t cur = { .bCur = (int8_t)m };
        return tud_audio_buffer_and_schedule_control_xfer(
            rhport, (tusb_control_request_t const *)req, &cur, sizeof(cur));
    }

    if (req->bControlSelector == AUDIO20_FU_CTRL_VOLUME) {
        if (req->bRequest == AUDIO20_CS_REQ_CUR) {
            const int16_t v = is_play ? s_ctx.play_vol_q8 : s_ctx.cap_vol_q8;
            audio_control_cur_2_t cur = { .bCur = (int16_t)tu_htole16((uint16_t)v) };
            return tud_audio_buffer_and_schedule_control_xfer(
                rhport, (tusb_control_request_t const *)req, &cur, sizeof(cur));
        }
        if (req->bRequest == AUDIO20_CS_REQ_RANGE) {
            const int16_t vmin = is_play ? UAC2_PLAY_VOL_MIN_Q8 : UAC2_CAP_VOL_MIN_Q8;
            const int16_t vmax = is_play ? UAC2_PLAY_VOL_MAX_Q8 : UAC2_CAP_VOL_MAX_Q8;
            const int16_t vres = is_play ? UAC2_PLAY_VOL_RES_Q8 : UAC2_CAP_VOL_RES_Q8;
            audio_control_range_2_n_t(1) range = {
                .wNumSubRanges = tu_htole16(1),
                .subrange[0] = {
                    .bMin = (int16_t)tu_htole16((uint16_t)vmin),
                    .bMax = (int16_t)tu_htole16((uint16_t)vmax),
                    .bRes = (int16_t)tu_htole16((uint16_t)vres),
                },
            };
            return tud_audio_buffer_and_schedule_control_xfer(
                rhport, (tusb_control_request_t const *)req, &range, sizeof(range));
        }
    }

    return false;
}

static bool handle_fu_set(audio_control_request_t const *req, uint8_t const *buf)
{
    if (req->bRequest != AUDIO20_CS_REQ_CUR || req->bChannelNumber > UAC2_AUDIO_CHANNELS) {
        return false;
    }

    const bool is_play = (req->bEntityID == UAC2_ENTITY_PLAY_FU);

    if (req->bControlSelector == AUDIO20_FU_CTRL_MUTE &&
        req->wLength == sizeof(audio_control_cur_1_t)) {
        const bool m = (((audio_control_cur_1_t const *)buf)->bCur != 0);
        bool suppress_echo = false;
        const int64_t now_us = esp_timer_get_time();
        portENTER_CRITICAL(&s_state_mux);
        if (is_play) {
            if ((now_us - s_ctx.vol_notify_us) < 300000LL && m == s_ctx.play_mute) {
                suppress_echo = true;
            }
            s_ctx.play_mute = m;
        } else {
            s_ctx.cap_mute = m;
        }
        portEXIT_CRITICAL(&s_state_mux);

        if (!suppress_echo) {
            notify_ctrl(is_play ? EVT_PLAY_VOL : EVT_CAP_VOL);
        }
        return true;
    }

    if (req->bControlSelector == AUDIO20_FU_CTRL_VOLUME &&
        req->wLength == sizeof(audio_control_cur_2_t)) {
        int16_t v = (int16_t)tu_le16toh((uint16_t)((audio_control_cur_2_t const *)buf)->bCur);
        const int16_t vmin = is_play ? UAC2_PLAY_VOL_MIN_Q8 : UAC2_CAP_VOL_MIN_Q8;
        const int16_t vmax = is_play ? UAC2_PLAY_VOL_MAX_Q8 : UAC2_CAP_VOL_MAX_Q8;
        if (v < vmin) {
            v = vmin;
        }
        if (v > vmax) {
            v = vmax;
        }
        bool suppress_echo = false;
        const int64_t now_us = esp_timer_get_time();
        portENTER_CRITICAL(&s_state_mux);
        if (is_play) {
            int32_t diff = (int32_t)v - (int32_t)s_ctx.play_vol_q8;
            if (diff < 0) diff = -diff;
            if ((now_us - s_ctx.vol_notify_us) < 300000LL && diff <= 256) {
                suppress_echo = true;
            }
            s_ctx.play_vol_q8 = v;
        } else {
            s_ctx.cap_vol_q8 = v;
        }
        portEXIT_CRITICAL(&s_state_mux);

        if (is_play) {
            audio_dsp_set_playback_volume_db((float)v * (1.0f / 256.0f));
        }

        if (!suppress_echo) {
            notify_ctrl(is_play ? EVT_PLAY_VOL : EVT_CAP_VOL);
        }
        return true;
    }

    return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    audio_control_request_t const *req = (audio_control_request_t const *)p_request;

    switch (req->bEntityID) {
    case UAC2_ENTITY_PLAY_CLK:
    case UAC2_ENTITY_CAP_CLK:
        return handle_clock_get(rhport, req);

    case UAC2_ENTITY_PLAY_FU:
    case UAC2_ENTITY_CAP_FU:
        return handle_fu_get(rhport, req);

    default:
        return false;
    }
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *buf)
{
    (void)rhport;
    audio_control_request_t const *req = (audio_control_request_t const *)p_request;

    switch (req->bEntityID) {
    case UAC2_ENTITY_PLAY_CLK:
    case UAC2_ENTITY_CAP_CLK:
        return handle_clock_set(req, buf);

    case UAC2_ENTITY_PLAY_FU:
    case UAC2_ENTITY_CAP_FU:
        return handle_fu_set(req, buf);

    default:
        return false;
    }
}

/* ---------------- AS Interface Selection ---------------- */

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    const uint8_t itf = tu_u16_low(tu_le16toh(p_request->wIndex));
    const uint8_t alt = tu_u16_low(tu_le16toh(p_request->wValue));

    if (alt >= UAC2_ALT_COUNT) {
        return false;
    }

    if (itf == UAC2_ITF_AS_PLAY) {
        portENTER_CRITICAL(&s_state_mux);
        s_ctx.play_alt    = alt;
        s_ctx.play_active = (alt != UAC2_ALT_OFF) && !s_ctx.suspended;
        s_ctx.play_frac_acc = 0u;
        portEXIT_CRITICAL(&s_state_mux);

        notify_ctrl(EVT_PLAY_FMT);
        ESP_LOGI(TAG, "AS PLAY alt=%u (%u-bit)", alt, uac2_desc_alt_to_bit_depth(alt));
        return true;
    }

    if (itf == UAC2_ITF_AS_CAP) {
        portENTER_CRITICAL(&s_state_mux);
        s_ctx.cap_alt    = alt;
        s_ctx.cap_active = (alt != UAC2_ALT_OFF) && !s_ctx.suspended;
        s_ctx.cap_frac_acc = 0u;
        portEXIT_CRITICAL(&s_state_mux);

        notify_ctrl(EVT_CAP_FMT);
        ESP_LOGI(TAG, "AS CAP  alt=%u (%u-bit)", alt, uac2_desc_alt_to_bit_depth(alt));
        return true;
    }

    return false;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    (void)p_request;
    return true;
}

/* ---------------- Tasks & Virtual 1 ms Audio Pump ---------------- */

typedef struct {
    SemaphoreHandle_t done_sem;
    bool              ok;
} tusb_init_sync_t;

static void tusb_device_task(void *arg)
{
    tusb_init_sync_t *sync = (tusb_init_sync_t *)arg;
    /* Call tusb_init() on Core 1 so DWC2 USB OTG HS ISR is allocated on Core 1,
     * completely isolated from Core 0's BLE ISO / BT controller real-time ISRs. */
    const bool ok = tusb_init();
    if (ok) {
        tud_disconnect();
        vTaskDelay(pdMS_TO_TICKS(100));
        tud_connect();
    }
    if (sync != NULL) {
        sync->ok = ok;
        xSemaphoreGive(sync->done_sem);
    }
    if (!ok) {
        vTaskDelete(NULL);
        return;
    }
    while (1) {
        tud_task();
    }
}

static void pump_timer_cb(void *arg)
{
    (void)arg;
    if (s_ctx.pump_task != NULL) {
        xTaskNotifyGive(s_ctx.pump_task);
    }
}

static void uac_audio_pump_task(void *arg)
{
    (void)arg;
    while (1) {
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (ticks > 8u) {
            ticks = 8u;
        }
        while (ticks-- > 0u) {
            s_ctx.pump_ticks++;

            if (!tud_audio_mounted() || s_ctx.suspended) {
                break;
            }

        /* Snapshot active formats atomically */
        bool play_act, cap_act;
        uint32_t play_rate, cap_rate;
        uint8_t play_alt, cap_alt;
        portENTER_CRITICAL(&s_state_mux);
        play_act  = s_ctx.play_active;
        play_rate = s_ctx.play_rate;
        play_alt  = s_ctx.play_alt;
        cap_act   = s_ctx.cap_active;
        cap_rate  = s_ctx.cap_rate;
        cap_alt   = s_ctx.cap_alt;
        portEXIT_CRITICAL(&s_state_mux);

        /* 1. Playback OUT path: drain USB OUT FIFO -> backend */
        if (play_act && play_alt != UAC2_ALT_OFF) {
            const uint8_t bits    = uac2_desc_alt_to_bit_depth(play_alt);
            const uint8_t subslot = (uint8_t)(bits / 8u);
            const size_t  frame_b = (size_t)UAC2_AUDIO_CHANNELS * subslot;

            const uint16_t avail = tud_audio_available();
            if (avail < s_ctx.play_fifo_min) {
                s_ctx.play_fifo_min = avail;
            }
            if (avail > s_ctx.play_fifo_max) {
                s_ctx.play_fifo_max = avail;
            }

            const uint32_t nom_frames = calc_frames_for_1ms(play_rate, &s_ctx.play_frac_acc);
            size_t want_bytes = (size_t)nom_frames * frame_b;
            if (want_bytes > sizeof(s_play_staging)) {
                want_bytes = (sizeof(s_play_staging) / frame_b) * frame_b;
            }

            const audio_format_t pfmt = {
                .sample_rate   = play_rate,
                .bit_depth     = bits,
                .channels      = UAC2_AUDIO_CHANNELS,
                .subslot_bytes = subslot,
            };

            if (avail >= want_bytes && want_bytes > 0u) {
                const uint16_t got = tud_audio_read(s_play_staging, (uint16_t)want_bytes);
                if (got < want_bytes) {
                    s_ctx.play_short_reads++;
                }
                if (got > 0u) {
                    audio_backend_play_consume_pcm(s_play_staging, got, &pfmt);
                }
            } else if (avail >= frame_b) {
                const size_t aligned = (avail / frame_b) * frame_b;
                const uint16_t got = tud_audio_read(s_play_staging, (uint16_t)aligned);
                if (got > 0u) {
                    audio_backend_play_consume_pcm(s_play_staging, got, &pfmt);
                }
            }
        }

        /* 2. Capture IN path: backend -> USB IN FIFO */
        if (cap_act && cap_alt != UAC2_ALT_OFF) {
            const uint8_t bits    = uac2_desc_alt_to_bit_depth(cap_alt);
            const uint8_t subslot = (uint8_t)(bits / 8u);
            const size_t  frame_b = (size_t)UAC2_AUDIO_CHANNELS * subslot;

            const uint32_t nom_frames = calc_frames_for_1ms(cap_rate, &s_ctx.cap_frac_acc);
            size_t want_bytes = (size_t)nom_frames * frame_b;
            if (want_bytes > sizeof(s_cap_staging)) {
                want_bytes = (sizeof(s_cap_staging) / frame_b) * frame_b;
            }

            const audio_format_t cfmt = {
                .sample_rate   = cap_rate,
                .bit_depth     = bits,
                .channels      = UAC2_AUDIO_CHANNELS,
                .subslot_bytes = subslot,
            };

            const size_t produced = audio_backend_cap_produce_pcm(s_cap_staging, want_bytes, &cfmt);
            if (produced > 0u) {
                const uint16_t written = tud_audio_write(s_cap_staging, (uint16_t)produced);
                if (written < produced) {
                    s_ctx.cap_short_writes++;
                }
            }
        }
        }
    }
}

static void uac_ctrl_task(void *arg)
{
    (void)arg;
    const TickType_t wait_ticks = (CONFIG_UAC2_DIAG_INTERVAL_MS > 0)
                                  ? pdMS_TO_TICKS(CONFIG_UAC2_DIAG_INTERVAL_MS)
                                  : portMAX_DELAY;
    bool prev_play_active = false;
    bool prev_cap_active  = false;
    uint32_t prev_play_rate = UAC2_DEFAULT_RATE;
    uint32_t prev_cap_rate  = UAC2_DEFAULT_RATE;
    uint8_t  prev_play_alt  = UAC2_ALT_OFF;
    uint8_t  prev_cap_alt   = UAC2_ALT_OFF;

    while (1) {
        uint32_t notify_val = 0;
        xTaskNotifyWait(0, UINT32_MAX, &notify_val, wait_ticks);

        if (notify_val & EVT_BUS_RESET) {
            audio_backend_set_play_active(false);
            audio_backend_set_cap_active(false);
            prev_play_active = false;
            prev_cap_active  = false;
        }

        if (notify_val & EVT_PLAY_FMT) {
            bool act;
            uint32_t rate;
            uint8_t alt;
            portENTER_CRITICAL(&s_state_mux);
            act  = s_ctx.play_active;
            rate = s_ctx.play_rate;
            alt  = s_ctx.play_alt;
            portEXIT_CRITICAL(&s_state_mux);

            if (alt != UAC2_ALT_OFF && (rate != prev_play_rate || alt != prev_play_alt)) {
                const audio_format_t fmt = {
                    .sample_rate   = rate,
                    .bit_depth     = uac2_desc_alt_to_bit_depth(alt),
                    .channels      = UAC2_AUDIO_CHANNELS,
                    .subslot_bytes = uac2_desc_alt_to_subslot_bytes(alt),
                };
                audio_backend_set_play_format(&fmt);
                prev_play_rate = rate;
                prev_play_alt  = alt;
            }
            if (act != prev_play_active) {
                audio_backend_set_play_active(act);
                prev_play_active = act;
            }
        }

        if (notify_val & EVT_CAP_FMT) {
            bool act;
            uint32_t rate;
            uint8_t alt;
            portENTER_CRITICAL(&s_state_mux);
            act  = s_ctx.cap_active;
            rate = s_ctx.cap_rate;
            alt  = s_ctx.cap_alt;
            portEXIT_CRITICAL(&s_state_mux);

            if (alt != UAC2_ALT_OFF && (rate != prev_cap_rate || alt != prev_cap_alt)) {
                const audio_format_t fmt = {
                    .sample_rate   = rate,
                    .bit_depth     = uac2_desc_alt_to_bit_depth(alt),
                    .channels      = UAC2_AUDIO_CHANNELS,
                    .subslot_bytes = uac2_desc_alt_to_subslot_bytes(alt),
                };
                audio_backend_set_cap_format(&fmt);
                prev_cap_rate = rate;
                prev_cap_alt  = alt;
            }
            if (act != prev_cap_active) {
                audio_backend_set_cap_active(act);
                prev_cap_active = act;
            }
        }

        if (notify_val & EVT_PLAY_VOL) {
            const audio_volume_state_t vol = {
                .mute = s_ctx.play_mute,
                .volume_q8_8_db = s_ctx.play_vol_q8,
            };
            audio_backend_set_play_volume(&vol);
        }

        if (notify_val & EVT_CAP_VOL) {
            const audio_volume_state_t vol = {
                .mute = s_ctx.cap_mute,
                .volume_q8_8_db = s_ctx.cap_vol_q8,
            };
            audio_backend_set_cap_volume(&vol);
        }

        if (notify_val & EVT_VOL_NOTIFY) {
            bool notify_mute = false;
            portENTER_CRITICAL(&s_state_mux);
            notify_mute = s_ctx.vol_notify_mute_dirty;
            s_ctx.vol_notify_mute_dirty = false;
            portEXIT_CRITICAL(&s_state_mux);

            if (tud_audio_mounted() && !s_ctx.suspended) {
                audio_interrupt_data_t msg;
                memset(&msg, 0, sizeof(msg));
                msg.v2.bInfo = 0x00u;
                msg.v2.bAttribute = AUDIO20_CS_REQ_CUR;
                msg.v2.wValue_cn_or_mcn = 0x00u;
                msg.v2.wValue_cs = AUDIO20_FU_CTRL_VOLUME;
                msg.v2.wIndex_ep_or_int = UAC2_ITF_AC;
                msg.v2.wIndex_entity_id = UAC2_ENTITY_PLAY_FU;
                for (int tries = 0; tries < 10; tries++) {
                    if (tud_audio_int_write(&msg)) {
                        s_ctx.ac_int_sent++;
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(5));
                }
                if (notify_mute) {
                    vTaskDelay(pdMS_TO_TICKS(25));
                    msg.v2.wValue_cs = AUDIO20_FU_CTRL_MUTE;
                    for (int tries = 0; tries < 10; tries++) {
                        if (tud_audio_int_write(&msg)) {
                            s_ctx.ac_int_sent++;
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(5));
                    }
                }
            }
        }

        if ((notify_val & EVT_HID_KEY) && s_ctx.hid_queue != NULL) {
            uint16_t usage = 0;
            while (xQueueReceive(s_ctx.hid_queue, &usage, 0) == pdTRUE) {
                if (!tud_mounted() || s_ctx.suspended) {
                    continue;
                }
                uint8_t pkt[2] = { (uint8_t)(usage & 0xFFu), (uint8_t)(usage >> 8) };
                for (int tries = 0; tries < 10 && !tud_hid_ready(); tries++) {
                    vTaskDelay(pdMS_TO_TICKS(5));
                }
                if (tud_hid_ready() && tud_hid_report(0, pkt, sizeof(pkt))) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                    uint8_t rel[2] = { 0, 0 };
                    for (int tries = 0; tries < 10 && !tud_hid_ready(); tries++) {
                        vTaskDelay(pdMS_TO_TICKS(5));
                    }
                    if (tud_hid_ready()) {
                        (void)tud_hid_report(0, rel, sizeof(rel));
                    }
                    s_ctx.hid_reports_sent++;
                }
            }
        }

#if CONFIG_UAC2_DIAG_INTERVAL_MS > 0
        if (notify_val == 0) {
            uac2_diag_snapshot_t snap;
            uac2_device_get_diag(&snap);
            uac2_diag_log_heartbeat(&snap);
        }
#endif
    }
}

/* ---------------- Public Init & Diagnostics ---------------- */

void uac2_device_notify_play_volume(int16_t vol_q8, bool mute)
{
    if (vol_q8 < UAC2_PLAY_VOL_MIN_Q8) vol_q8 = UAC2_PLAY_VOL_MIN_Q8;
    if (vol_q8 > UAC2_PLAY_VOL_MAX_Q8) vol_q8 = UAC2_PLAY_VOL_MAX_Q8;

    portENTER_CRITICAL(&s_state_mux);
    if (mute != s_ctx.play_mute) {
        s_ctx.vol_notify_mute_dirty = true;
    }
    s_ctx.play_vol_q8 = vol_q8;
    s_ctx.play_mute   = mute;
    s_ctx.vol_notify_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_state_mux);

    audio_dsp_set_playback_volume_db(mute ? -60.0f : ((float)vol_q8 * (1.0f / 256.0f)));

    notify_ctrl(EVT_VOL_NOTIFY);
}

void uac2_device_get_play_vol(int16_t *out_vol_q8, bool *out_mute)
{
    portENTER_CRITICAL(&s_state_mux);
    if (out_vol_q8) *out_vol_q8 = s_ctx.play_vol_q8;
    if (out_mute)   *out_mute   = s_ctx.play_mute;
    portEXIT_CRITICAL(&s_state_mux);
}

bool uac2_device_send_hid_consumer(uint16_t usage_code)
{
    if (usage_code == 0u || s_ctx.hid_queue == NULL) {
        return false;
    }
    if (xQueueSend(s_ctx.hid_queue, &usage_code, 0) != pdTRUE) {
        return false;
    }
    notify_ctrl(EVT_HID_KEY);
    return true;
}

void uac2_device_get_ctrl_stats(uint32_t *hid_sent, uint32_t *ac_int_sent)
{
    if (hid_sent)    *hid_sent    = s_ctx.hid_reports_sent;
    if (ac_int_sent) *ac_int_sent = s_ctx.ac_int_sent;
}

void uac2_device_get_diag(uac2_diag_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    portENTER_CRITICAL(&s_state_mux);
    out->mounted     = s_ctx.mounted;
    out->high_speed  = s_ctx.high_speed;
    out->suspended   = s_ctx.suspended;
    out->play_active = s_ctx.play_active;
    out->play_alt    = s_ctx.play_alt;
    out->play_rate   = s_ctx.play_rate;
    out->play_bits   = uac2_desc_alt_to_bit_depth(s_ctx.play_alt);
    out->play_mute   = s_ctx.play_mute;
    out->play_vol_q8 = s_ctx.play_vol_q8;

    out->cap_active  = s_ctx.cap_active;
    out->cap_alt     = s_ctx.cap_alt;
    out->cap_rate    = s_ctx.cap_rate;
    out->cap_bits    = uac2_desc_alt_to_bit_depth(s_ctx.cap_alt);
    out->cap_mute    = s_ctx.cap_mute;
    out->cap_vol_q8  = s_ctx.cap_vol_q8;

    out->iso_rx_pkts      = s_ctx.iso_rx_pkts;
    out->iso_rx_bytes     = s_ctx.iso_rx_bytes;
    out->iso_tx_pkts      = s_ctx.iso_tx_pkts;
    out->iso_tx_bytes     = s_ctx.iso_tx_bytes;
    out->play_fifo_min    = s_ctx.play_fifo_min;
    out->play_fifo_max    = s_ctx.play_fifo_max;
    out->play_short_reads = s_ctx.play_short_reads;
    out->cap_short_writes = s_ctx.cap_short_writes;
    out->pump_ticks       = s_ctx.pump_ticks;

    /* Reset min/max watermark per diagnostic window */
    s_ctx.play_fifo_min = 0xFFFFu;
    s_ctx.play_fifo_max = 0u;
    portEXIT_CRITICAL(&s_state_mux);

    if (tud_audio_mounted()) {
        out->play_fifo_avail = tud_audio_available();
    }

    /* Read-only DWC2 snapshots (never clear W1C flags) */
    out->dwc2_dsts     = read_reg_ro(USB_OTGHS_DSTS_REG);
    out->dwc2_doepint1 = read_reg_ro(USB_OTGHS_DOEPINT2_REG);
}

static esp_err_t init_usb_phy(void)
{
    usb_phy_config_t phy_conf = {
        .controller = USB_PHY_CTRL_OTG,
        .otg_mode   = USB_OTG_MODE_DEVICE,
        .target     = USB_PHY_TARGET_INT,
        .otg_speed  = USB_PHY_SPEED_HIGH,
    };
    return usb_new_phy(&phy_conf, &s_ctx.phy_hdl);
}

esp_err_t uac2_device_init(void)
{
    uac2_descriptors_init();

    ESP_RETURN_ON_ERROR(init_usb_phy(), TAG, "ESP32-S31 UTMI HS PHY init failed");

    s_ctx.hid_queue = xQueueCreate(8, sizeof(uint16_t));
    ESP_RETURN_ON_FALSE(s_ctx.hid_queue != NULL, ESP_ERR_NO_MEM, TAG, "create hid_queue failed");

    tusb_init_sync_t init_sync = {
        .done_sem = xSemaphoreCreateBinary(),
        .ok = false,
    };
    ESP_RETURN_ON_FALSE(init_sync.done_sem != NULL, ESP_ERR_NO_MEM, TAG, "create init_sem failed");

    BaseType_t ok;
    ok = xTaskCreatePinnedToCore(tusb_device_task, "tud", 4096, &init_sync, 22, NULL, 1);
    if (ok != pdPASS) {
        vSemaphoreDelete(init_sync.done_sem);
        return ESP_FAIL;
    }
    xSemaphoreTake(init_sync.done_sem, portMAX_DELAY);
    vSemaphoreDelete(init_sync.done_sem);
    ESP_RETURN_ON_FALSE(init_sync.ok, ESP_FAIL, TAG, "TinyUSB init on Core 1 failed");

    ok = xTaskCreatePinnedToCore(uac_ctrl_task, "uac_ctrl", 4096, NULL, 6, &s_ctx.ctrl_task, 0);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "create uac_ctrl failed");

    /* Pin uac_pump (96 kHz PCM staging + Modular DSP V2) to Core 0 with 8 KB stack so
     * Core 1 is dedicated to TinyUSB HS + high-bitrate BT encoders (LDAC/LHDC/AAC/LC3). */
    ok = xTaskCreatePinnedToCore(uac_audio_pump_task, "uac_pump", 8192, NULL, 20, &s_ctx.pump_task, 0);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "create uac_pump failed");

    const esp_timer_create_args_t targs = {
        .callback = pump_timer_cb,
        .name     = "uac_pump_1ms",
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&targs, &s_ctx.pump_timer), TAG, "create pump timer failed");
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(s_ctx.pump_timer, 1000u), TAG, "start pump timer failed");

    ESP_LOGI(TAG, "UAC2 device framework ready: HS 44.1k..96k 16/24-bit full-duplex (Play CS4, Cap CS5)");
    return ESP_OK;
}
