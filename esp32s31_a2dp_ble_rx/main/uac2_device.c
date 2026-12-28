/*
 * UAC2 Dual-Clock-Source Full-Duplex Device Core - ESP32-S31
 *
 * Design:
 *   - Core 0: Control worker + USB OTG HS ISR (tud_audio_tx_done_isr)
 *   - Core 1: TinyUSB device task (tud_task, prio 22)
 *   - Capture-only Clock Source:
 *       CS5 (0x05) -> Capture  IT7/FU8/OT6 (44.1 / 48 / 88.2 / 96 kHz, 16/24-bit)
 *     Implements SAM_FREQ (GET_CUR/SET_CUR/GET_RANGE) and CLK_VALID (GET_CUR=1).
 *   - Capture Feature Unit:
 *       FU8 (0x08) -> Master Mute + Volume (Capture)
 *   - AS Capture interface (IF 1): alt 0=off, 1=24-bit, 2=16-bit
 */

#include "uac2_device.h"
#include "uac2_config.h"
#include "uac2_descriptors.h"
#include "uac2_diag.h"
#include "uac2_iso_probe.h"
#include "uac2_led.h"
#include "audio_backend.h"
#include "audio_backend_a2dp_rx.h"

#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_private/usb_phy.h"
#include "esp_timer.h"
#include "soc/usb_otghs_reg.h"
#include "tusb.h"

static const char *TAG = "uac2_dev";

/* Max 1 ms chunk = 96 frames @ 96 kHz * 2 ch * 3 B = 576 B */
#define UAC2_PUMP_MAX_FRAMES_1MS    96u
#define UAC2_PUMP_MAX_BYTES_1MS     (UAC2_PUMP_MAX_FRAMES_1MS * UAC2_AUDIO_CHANNELS * 3u)

/* Control task notification bits */
#define EVT_CAP_FMT     (1u << 1)
#define EVT_CAP_VOL     (1u << 3)
#define EVT_BUS_RESET   (1u << 4)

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
    volatile uint16_t cap_fifo_min;
    volatile uint16_t cap_fifo_max;
    volatile uint32_t cap_short_writes;
    volatile uint32_t pump_ticks;

    /* Fractional Bresenham frame accumulators for exact 44.1k-family & async ppm uframe pacing */
    uint32_t          play_frac_acc;
    uint32_t          cap_frac_acc;
    volatile uint64_t cap_uframe_acc;

    usb_phy_handle_t  phy_hdl;
    TaskHandle_t      ctrl_task;
} uac2_ctx_t;

static uac2_ctx_t s_ctx = {
    .play_rate     = UAC2_DEFAULT_RATE,
    .cap_rate      = UAC2_DEFAULT_RATE,
    .play_fifo_min = 0xFFFFu,
    .play_fifo_max = 0u,
    .cap_fifo_min  = 0xFFFFu,
    .cap_fifo_max  = 0u,
};

static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t s_cap_isr_staging[UAC2_PUMP_MAX_BYTES_1MS] __attribute__((aligned(4)));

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
        if (!uac2_desc_is_rate_supported(false, s_ctx.cap_rate)) {
            s_ctx.cap_rate = UAC2_MAX_RATE_FS;
        }
    }
    s_ctx.cap_fifo_min = 0xFFFFu;
    s_ctx.cap_fifo_max = 0u;
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(EVT_CAP_FMT);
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

    notify_ctrl(EVT_CAP_FMT);
    uac2_led_notify_usb_bus(s_ctx.mounted, true);
    ESP_LOGI(TAG, "USB suspended");
}

void tud_resume_cb(void)
{
    portENTER_CRITICAL(&s_state_mux);
    s_ctx.suspended   = false;
    s_ctx.cap_active  = (s_ctx.cap_alt != UAC2_ALT_OFF) && s_ctx.mounted;
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(EVT_CAP_FMT);
    uac2_led_notify_usb_bus(s_ctx.mounted, false);
    ESP_LOGI(TAG, "USB resumed");
}

bool tud_audio_tx_done_isr(uint8_t rhport, uint16_t n_bytes_copied, uint8_t func_id,
                           uint8_t ep_in, uint8_t cur_alt_setting)
{
    (void)rhport;
    (void)func_id;
    (void)ep_in;
    s_ctx.iso_tx_pkts++;
    s_ctx.iso_tx_bytes += n_bytes_copied;

    if (!s_ctx.cap_active || s_ctx.suspended || cur_alt_setting == UAC2_ALT_OFF) {
        return true;
    }

    const uint32_t rate    = s_ctx.cap_rate;
    const uint32_t div     = s_ctx.high_speed ? 8000u : 1000u;
    const uint8_t  bits    = uac2_desc_alt_to_bit_depth(cur_alt_setting);
    const uint8_t  subslot = (uint8_t)(bits / 8u);
    const size_t   frame_b = (size_t)UAC2_AUDIO_CHANNELS * subslot;
    if (frame_b == 0u) {
        return true;
    }

    const int32_t trim_ppm = audio_backend_a2dp_rx_get_async_trim_ppm(rate);
    const uint64_t eff_num = (uint64_t)rate * (uint64_t)(1000000LL + (int64_t)trim_ppm);
    const uint64_t eff_den = (uint64_t)div * 1000000ULL;
    uint64_t acc = s_ctx.cap_uframe_acc + eff_num;
    uint32_t frames = (uint32_t)(acc / eff_den);
    s_ctx.cap_uframe_acc = acc % eff_den;
    const uint32_t max_uframe_frames = (uint32_t)(UAC2_MPS_24BIT / frame_b);
    if (frames > max_uframe_frames) {
        frames = max_uframe_frames;
    }
    if (frames > UAC2_PUMP_MAX_FRAMES_1MS) {
        frames = UAC2_PUMP_MAX_FRAMES_1MS;
    }

    const size_t want_bytes = (size_t)frames * frame_b;
    const audio_format_t cfmt = {
        .sample_rate   = rate,
        .bit_depth     = bits,
        .channels      = UAC2_AUDIO_CHANNELS,
        .subslot_bytes = subslot,
    };

    const size_t produced = audio_backend_cap_produce_pcm(s_cap_isr_staging, want_bytes, &cfmt);
    if (produced > 0u) {
        const uint16_t written = tud_audio_write(s_cap_isr_staging, (uint16_t)produced);
        if (written < produced) {
            s_ctx.cap_short_writes++;
        }
    }

    tu_fifo_t *in_ff = tud_audio_get_ep_in_ff();
    if (in_ff != NULL) {
        const uint16_t in_cnt = tu_fifo_count(in_ff);
        if (in_cnt < s_ctx.cap_fifo_min) s_ctx.cap_fifo_min = in_cnt;
        if (in_cnt > s_ctx.cap_fifo_max) s_ctx.cap_fifo_max = in_cnt;
    }
    return true;
}

/* ---------------- UAC2 Clock Source Requests (CS5 Cap) ---------------- */

static bool handle_clock_get(uint8_t rhport, audio_control_request_t const *req)
{
    if (req->bEntityID != UAC2_ENTITY_CAP_CLK) {
        return false;
    }

    if (req->bControlSelector == AUDIO20_CS_CTRL_SAM_FREQ) {
        if (req->bRequest == AUDIO20_CS_REQ_CUR) {
            const uint32_t rate = s_ctx.cap_rate;
            audio_control_cur_4_t cur = { .bCur = (int32_t)tu_htole32(rate) };
            return tud_audio_buffer_and_schedule_control_xfer(
                rhport, (tusb_control_request_t const *)req, &cur, sizeof(cur));
        }
        if (req->bRequest == AUDIO20_CS_REQ_RANGE) {
            size_t count = 0;
            const uint32_t *rates = uac2_desc_get_rates(is_bus_high_speed(), &count);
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
    if (req->bEntityID != UAC2_ENTITY_CAP_CLK ||
        req->bRequest != AUDIO20_CS_REQ_CUR ||
        req->bControlSelector != AUDIO20_CS_CTRL_SAM_FREQ ||
        req->wLength != sizeof(audio_control_cur_4_t)) {
        return false;
    }

    const uint32_t target = tu_le32toh((uint32_t)((audio_control_cur_4_t const *)buf)->bCur);
    if (!uac2_desc_is_rate_supported(is_bus_high_speed(), target)) {
        ESP_LOGW(TAG, "CS0x%02X unsupported rate %lu Hz -> STALL",
                 req->bEntityID, (unsigned long)target);
        return false;
    }

    portENTER_CRITICAL(&s_state_mux);
    s_ctx.cap_rate = target;
    portEXIT_CRITICAL(&s_state_mux);

    notify_ctrl(EVT_CAP_FMT);
    ESP_LOGI(TAG, "CAP clock SET_CUR: %lu Hz", (unsigned long)target);
    return true;
}

/* ---------------- UAC2 Feature Unit Requests (FU8 Cap) ---------------- */

static bool handle_fu_get(uint8_t rhport, audio_control_request_t const *req)
{
    if (req->bEntityID != UAC2_ENTITY_CAP_FU) {
        return false;
    }
    const uint8_t ch = req->bChannelNumber;
    if (ch > UAC2_AUDIO_CHANNELS) {
        return false;
    }

    if (req->bControlSelector == AUDIO20_FU_CTRL_MUTE &&
        req->bRequest == AUDIO20_CS_REQ_CUR) {
        audio_control_cur_1_t cur = { .bCur = (int8_t)(uint8_t)s_ctx.cap_mute };
        return tud_audio_buffer_and_schedule_control_xfer(
            rhport, (tusb_control_request_t const *)req, &cur, sizeof(cur));
    }

    if (req->bControlSelector == AUDIO20_FU_CTRL_VOLUME) {
        if (req->bRequest == AUDIO20_CS_REQ_CUR) {
            audio_control_cur_2_t cur = { .bCur = (int16_t)tu_htole16((uint16_t)s_ctx.cap_vol_q8) };
            return tud_audio_buffer_and_schedule_control_xfer(
                rhport, (tusb_control_request_t const *)req, &cur, sizeof(cur));
        }
        if (req->bRequest == AUDIO20_CS_REQ_RANGE) {
            audio_control_range_2_n_t(1) range = {
                .wNumSubRanges = tu_htole16(1),
                .subrange[0] = {
                    .bMin = (int16_t)tu_htole16((uint16_t)UAC2_CAP_VOL_MIN_Q8),
                    .bMax = (int16_t)tu_htole16((uint16_t)UAC2_CAP_VOL_MAX_Q8),
                    .bRes = (int16_t)tu_htole16((uint16_t)UAC2_CAP_VOL_RES_Q8),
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
    if (req->bEntityID != UAC2_ENTITY_CAP_FU ||
        req->bRequest != AUDIO20_CS_REQ_CUR ||
        req->bChannelNumber > UAC2_AUDIO_CHANNELS) {
        return false;
    }

    if (req->bControlSelector == AUDIO20_FU_CTRL_MUTE &&
        req->wLength == sizeof(audio_control_cur_1_t)) {
        const bool m = (((audio_control_cur_1_t const *)buf)->bCur != 0);
        portENTER_CRITICAL(&s_state_mux);
        s_ctx.cap_mute = m;
        portEXIT_CRITICAL(&s_state_mux);

        notify_ctrl(EVT_CAP_VOL);
        return true;
    }

    if (req->bControlSelector == AUDIO20_FU_CTRL_VOLUME &&
        req->wLength == sizeof(audio_control_cur_2_t)) {
        int16_t v = (int16_t)tu_le16toh((uint16_t)((audio_control_cur_2_t const *)buf)->bCur);
        if (v < UAC2_CAP_VOL_MIN_Q8) {
            v = UAC2_CAP_VOL_MIN_Q8;
        }
        if (v > UAC2_CAP_VOL_MAX_Q8) {
            v = UAC2_CAP_VOL_MAX_Q8;
        }
        portENTER_CRITICAL(&s_state_mux);
        s_ctx.cap_vol_q8 = v;
        portEXIT_CRITICAL(&s_state_mux);

        notify_ctrl(EVT_CAP_VOL);
        return true;
    }

    return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    audio_control_request_t const *req = (audio_control_request_t const *)p_request;

    switch (req->bEntityID) {
    case UAC2_ENTITY_CAP_CLK:
        return handle_clock_get(rhport, req);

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
    case UAC2_ENTITY_CAP_CLK:
        return handle_clock_set(req, buf);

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

    if (itf == UAC2_ITF_AS_CAP) {
        portENTER_CRITICAL(&s_state_mux);
        s_ctx.cap_alt        = alt;
        s_ctx.cap_active     = false;
        s_ctx.cap_frac_acc   = 0u;
        s_ctx.cap_uframe_acc = 0u;
        portEXIT_CRITICAL(&s_state_mux);

        tud_audio_clear_ep_in_ff();

        portENTER_CRITICAL(&s_state_mux);
        s_ctx.cap_active     = (alt != UAC2_ALT_OFF) && !s_ctx.suspended;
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
    /* Allocate DWC2 USB OTG HS ISR on Core 1 so Core 0 BT/BLE ISO ISRs never delay USB */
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

static void uac_ctrl_task(void *arg)
{
    (void)arg;
    const TickType_t wait_ticks = (CONFIG_UAC2_DIAG_INTERVAL_MS > 0)
                                  ? pdMS_TO_TICKS(CONFIG_UAC2_DIAG_INTERVAL_MS)
                                  : portMAX_DELAY;
    bool prev_cap_active = false;
    uint32_t prev_cap_rate = UAC2_DEFAULT_RATE;
    uint8_t prev_cap_alt = UAC2_ALT_OFF;

    while (1) {
        uint32_t notify_val = 0;
        xTaskNotifyWait(0, UINT32_MAX, &notify_val, wait_ticks);

        if (notify_val & EVT_BUS_RESET) {
            audio_backend_set_cap_active(false);
            prev_cap_active = false;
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

        if (notify_val & EVT_CAP_VOL) {
            const audio_volume_state_t vol = {
                .mute = s_ctx.cap_mute,
                .volume_q8_8_db = s_ctx.cap_vol_q8,
            };
            audio_backend_set_cap_volume(&vol);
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
    out->cap_fifo_min     = s_ctx.cap_fifo_min;
    out->cap_fifo_max     = s_ctx.cap_fifo_max;
    out->cap_short_writes = s_ctx.cap_short_writes;
    out->pump_ticks       = s_ctx.pump_ticks;

    /* Reset min/max watermark per diagnostic window */
    s_ctx.play_fifo_min = 0xFFFFu;
    s_ctx.play_fifo_max = 0u;
    s_ctx.cap_fifo_min  = 0xFFFFu;
    s_ctx.cap_fifo_max  = 0u;
    portEXIT_CRITICAL(&s_state_mux);

    if (tud_audio_mounted()) {
        out->play_fifo_avail = 0u;
        tu_fifo_t *in_ff = tud_audio_get_ep_in_ff();
        out->cap_fifo_free = in_ff ? tu_fifo_remaining(in_ff) : 0u;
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

    ESP_LOGI(TAG, "UAC2 Capture-only ready: HS 44.1k..96k 16/24-bit (Cap CS5)");
    return ESP_OK;
}
