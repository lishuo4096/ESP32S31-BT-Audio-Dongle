#include "usb_composite.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_cdc_acm.h"
#include "tusb.h"
#include "s31_iap_proto.h"
#include "s31_iap_boot.h"
#include "iap_protocol.h"
#include "cdc_console.h"
#include "status_led.h"

static const char *TAG = "usb_comp";

/* Interface numbers */
enum {
    ITF_NUM_VENDOR = 0,
    ITF_NUM_CDC    = 1,
    ITF_NUM_CDC_DATA = 2,
    ITF_NUM_MSC    = 3,
    ITF_NUM_TOTAL  = 4,
};

/* Endpoint addresses */
enum {
    EPNUM_VENDOR_OUT = 0x01,
    EPNUM_VENDOR_IN  = 0x81,
    EPNUM_CDC_NOTIF  = 0x82,
    EPNUM_CDC_OUT    = 0x03,
    EPNUM_CDC_IN     = 0x83,
    EPNUM_MSC_OUT    = 0x04,
    EPNUM_MSC_IN     = 0x84,
};

#define VENDOR_REQUEST_MICROSOFT 0x20u
#define CONFIG_TOTAL_LEN         (TUD_CONFIG_DESC_LEN + TUD_VENDOR_DESC_LEN + TUD_CDC_DESC_LEN + TUD_MSC_DESC_LEN)

/* USB 2.10 Device Descriptor (enables BOS + MS OS 2.0 driverless WinUSB binding on Windows 10/11) */
static const tusb_desc_device_t s_desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0210,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = S31_IAP_USB_VID,
    .idProduct          = S31_IAP_USB_PID_BOOTLOADER,
    .bcdDevice          = (uint16_t)((S31_IAP_FW_VER_MAJOR << 8) | S31_IAP_FW_VER_MINOR),
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01,
};

static const uint8_t s_desc_fs_config[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 250),
    TUD_VENDOR_DESCRIPTOR(ITF_NUM_VENDOR, 4, EPNUM_VENDOR_OUT, EPNUM_VENDOR_IN, 64),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 5, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 64),
    TUD_MSC_DESCRIPTOR(ITF_NUM_MSC, 6, EPNUM_MSC_OUT, EPNUM_MSC_IN, 64),
};

#if (TUD_OPT_HIGH_SPEED)
static const tusb_desc_device_qualifier_t s_desc_qualifier = {
    .bLength            = sizeof(tusb_desc_device_qualifier_t),
    .bDescriptorType    = TUSB_DESC_DEVICE_QUALIFIER,
    .bcdUSB             = 0x0210,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .bNumConfigurations = 0x01,
    .bReserved          = 0x00,
};

static const uint8_t s_desc_hs_config[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 250),
    TUD_VENDOR_DESCRIPTOR(ITF_NUM_VENDOR, 4, EPNUM_VENDOR_OUT, EPNUM_VENDOR_IN, 512),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 5, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 512),
    TUD_MSC_DESCRIPTOR(ITF_NUM_MSC, 6, EPNUM_MSC_OUT, EPNUM_MSC_IN, 512),
};
#endif

static const char *s_string_desc[] = {
    (const char[]){ 0x09, 0x04 },     /* 0: English (0x0409) */
    "ESP32-S31 Open Hardware",        /* 1: Manufacturer */
    "ESP32-S31 USB IAP Bootloader",   /* 2: Product */
    "S31IAP0001",                     /* 3: Serial */
    "ESP32-S31 IAP Bulk",             /* 4: Vendor IF0 */
    "ESP32-S31 IAP Console",          /* 5: CDC IF1/2 */
    "ESP32-S31 IAP Storage",          /* 6: MSC IF3 */
};

/* ---------------- BOS + MS OS 2.0 WinUSB Descriptor ---------------- */
/* DeviceInterfaceGUID: {7E2A91B4-4F62-4C31-A8D5-E31B00000001} */
#define MS_OS_20_DESC_LEN  178u
#define BOS_TOTAL_LEN      (TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN)

static const uint8_t s_desc_bos[] = {
    TUD_BOS_DESCRIPTOR(BOS_TOTAL_LEN, 1),
    TUD_BOS_MS_OS_20_DESCRIPTOR(MS_OS_20_DESC_LEN, VENDOR_REQUEST_MICROSOFT),
};

static const uint8_t s_desc_ms_os_20[] = {
    /* Set header: length (10), type (0x0000), Win 8.1+ (0x06030000), total length */
    U16_TO_U8S_LE(0x000A), U16_TO_U8S_LE(MS_OS_20_SET_HEADER_DESCRIPTOR),
    U32_TO_U8S_LE(0x06030000), U16_TO_U8S_LE(MS_OS_20_DESC_LEN),

    /* Configuration subset header: length (8), type (0x0001), cfg 0, rsv 0, total length */
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_CONFIGURATION),
    0, 0, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 10u),

    /* Function subset header: length (8), type (0x0002), first interface = IF0, rsv 0, subset length */
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_FUNCTION),
    ITF_NUM_VENDOR, 0, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 10u - 8u),

    /* Compatible ID descriptor: WINUSB */
    U16_TO_U8S_LE(0x0014), U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID),
    'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,

    /* Registry property descriptor: DeviceInterfaceGUIDs (REG_MULTI_SZ = 7) */
    U16_TO_U8S_LE(132u), U16_TO_U8S_LE(MS_OS_20_FEATURE_REG_PROPERTY),
    U16_TO_U8S_LE(0x0007), U16_TO_U8S_LE(42u),
    'D', 0, 'e', 0, 'v', 0, 'i', 0, 'c', 0, 'e', 0, 'I', 0, 'n', 0, 't', 0, 'e', 0,
    'r', 0, 'f', 0, 'a', 0, 'c', 0, 'e', 0, 'G', 0, 'U', 0, 'I', 0, 'D', 0, 's', 0, 0, 0,
    U16_TO_U8S_LE(80u),
    '{', 0, '7', 0, 'E', 0, '2', 0, 'A', 0, '9', 0, '1', 0, 'B', 0, '4', 0, '-', 0,
    '4', 0, 'F', 0, '6', 0, '2', 0, '-', 0, '4', 0, 'C', 0, '3', 0, '1', 0, '-', 0,
    'A', 0, '8', 0, 'D', 0, '5', 0, '-', 0, 'E', 0, '3', 0, '1', 0, 'B', 0, '0', 0,
    '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '1', 0, '}', 0, 0, 0, 0, 0,
};

_Static_assert(sizeof(s_desc_ms_os_20) == MS_OS_20_DESC_LEN, "MS OS 2.0 descriptor length mismatch");

uint8_t const *tud_descriptor_bos_cb(void)
{
    return s_desc_bos;
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    if (stage != CONTROL_STAGE_SETUP) {
        return true;
    }
    if (request->bmRequestType_bit.type == TUSB_REQ_TYPE_VENDOR &&
        request->bRequest == VENDOR_REQUEST_MICROSOFT &&
        request->wIndex == 7u) {
        return tud_control_xfer(rhport, request, (void *)(uintptr_t)s_desc_ms_os_20, MS_OS_20_DESC_LEN);
    }
    return false;
}

/* ---------------- Vendor Bulk IAP Task & CDC Callbacks ---------------- */

static SemaphoreHandle_t s_vendor_rx_sem = NULL;
static TaskHandle_t s_vendor_task = NULL;
static volatile bool s_usb_mounted = false;
static volatile bool s_running = false;

void tud_vendor_rx_cb(uint8_t itf, uint8_t const *buffer, uint16_t bufsize)
{
    (void)itf;
    (void)buffer;
    (void)bufsize;
    if (s_vendor_rx_sem) {
        xSemaphoreGive(s_vendor_rx_sem);
    }
}

static void usb_event_cb(tinyusb_event_t *event, void *arg)
{
    (void)arg;
    if (!event) {
        return;
    }
    if (event->id == TINYUSB_EVENT_ATTACHED) {
        s_usb_mounted = true;
        status_led_set_state(S31_LED_IAP_IDLE);
        ESP_LOGI(TAG, "USB attached (%s)", (tud_speed_get() == TUSB_SPEED_HIGH) ? "HS 480M" : "FS 12M");
    } else if (event->id == TINYUSB_EVENT_DETACHED) {
        s_usb_mounted = false;
        status_led_set_state(S31_LED_WAIT_USB);
        ESP_LOGI(TAG, "USB detached");
    }
}

static void cdc_rx_cb(int itf, cdcacm_event_t *event)
{
    (void)event;
    uint8_t buf[128];
    size_t rx_size = 0;
    while (tinyusb_cdcacm_read(itf, buf, sizeof(buf), &rx_size) == ESP_OK && rx_size > 0) {
        cdc_console_feed_rx(buf, rx_size);
    }
}

static void cdc_line_state_cb(int itf, cdcacm_event_t *event)
{
    (void)itf;
    if (event && event->line_state_changed_data.dtr) {
        cdc_console_printf("\r\nESP32-S31 USB IAP Bootloader ready. Type 'help'.\r\n> ");
    }
}

static bool vendor_read_exact(uint8_t *dst, size_t len, uint32_t timeout_ms)
{
    size_t got = 0;
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (got < len && s_running) {
        uint32_t avail = tud_vendor_available();
        if (avail > 0) {
            uint32_t want = (uint32_t)(len - got);
            uint32_t rd = tud_vendor_read(dst + got, (avail < want) ? avail : want);
            got += rd;
            continue;
        }
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(deadline - now) <= 0) {
            return false;
        }
        TickType_t rem = deadline - now;
        if (rem > pdMS_TO_TICKS(50)) {
            rem = pdMS_TO_TICKS(50);
        }
        (void)xSemaphoreTake(s_vendor_rx_sem, rem);
    }
    return (got == len);
}

static bool vendor_write_all(const uint8_t *src, size_t len, uint32_t timeout_ms)
{
    size_t sent = 0;
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (sent < len && s_running) {
        uint32_t space = tud_vendor_write_available();
        if (space > 0) {
            uint32_t chunk = (uint32_t)(len - sent);
            if (chunk > space) {
                chunk = space;
            }
            sent += tud_vendor_write(src + sent, chunk);
            (void)tud_vendor_write_flush();
            continue;
        }
        if ((int32_t)(deadline - xTaskGetTickCount()) <= 0) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    (void)tud_vendor_write_flush();
    return (sent == len);
}

static void vendor_iap_task(void *arg)
{
    (void)arg;
    uint8_t *rx_frame = heap_caps_malloc(S31_IAP_MAX_FRAME_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t *tx_frame = heap_caps_malloc(S31_IAP_MAX_FRAME_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rx_frame) rx_frame = malloc(S31_IAP_MAX_FRAME_SIZE);
    if (!tx_frame) tx_frame = malloc(S31_IAP_MAX_FRAME_SIZE);
    if (!rx_frame || !tx_frame) {
        ESP_LOGE(TAG, "Failed to allocate IAP frame buffers");
        vTaskDelete(NULL);
        return;
    }

    while (s_running) {
        if (tud_vendor_available() < S31_IAP_HDR_SIZE) {
            (void)xSemaphoreTake(s_vendor_rx_sem, pdMS_TO_TICKS(50));
            continue;
        }

        /* Sync on 2-byte frame magic 'S','3' */
        uint8_t b0 = 0;
        if (tud_vendor_read(&b0, 1) != 1 || b0 != S31_IAP_MAGIC0) {
            continue;
        }
        if (!vendor_read_exact(&rx_frame[1], 1, 500) || rx_frame[1] != S31_IAP_MAGIC1) {
            continue;
        }
        rx_frame[0] = S31_IAP_MAGIC0;

        if (!vendor_read_exact(&rx_frame[2], S31_IAP_HDR_SIZE - 2u, 1000)) {
            continue;
        }

        s31_iap_hdr_t hdr;
        memcpy(&hdr, rx_frame, sizeof(hdr));
        if (hdr.len > S31_IAP_MAX_PAYLOAD) {
            tud_vendor_read_flush();
            size_t rlen = iap_proto_handle_frame(rx_frame, S31_IAP_HDR_SIZE, tx_frame, S31_IAP_MAX_FRAME_SIZE);
            (void)vendor_write_all(tx_frame, rlen, 1000);
            continue;
        }

        if (hdr.len > 0 && !vendor_read_exact(rx_frame + S31_IAP_HDR_SIZE, hdr.len, 3000)) {
            ESP_LOGW(TAG, "Vendor payload timeout (op=0x%02x, expect=%u)", hdr.op, hdr.len);
            continue;
        }

        size_t reply_len = iap_proto_handle_frame(rx_frame, S31_IAP_HDR_SIZE + hdr.len,
                                                  tx_frame, S31_IAP_MAX_FRAME_SIZE);
        if (reply_len > 0) {
            (void)vendor_write_all(tx_frame, reply_len, 2000);
        }

        uint8_t slot_id = 0xFFu;
        bool skip_arm = false;
        iap_deferred_action_t act = iap_proto_take_deferred_action(&slot_id, &skip_arm);
        if (act != IAP_ACTION_NONE) {
            status_led_set_state(S31_LED_REBOOTING);
            vTaskDelay(pdMS_TO_TICKS(100)); /* Let USB IN ACK finish on host */
            usb_composite_deinit();
            vTaskDelay(pdMS_TO_TICKS(50));
            if (act == IAP_ACTION_REBOOT_SLOT) {
                s31_iap_reboot_to_slot(slot_id, skip_arm);
            } else if (act == IAP_ACTION_REBOOT_ROM_DL) {
                s31_iap_reboot_to_rom_download();
            } else {
                s31_iap_reboot_to_loader();
            }
        }
    }

    free(rx_frame);
    free(tx_frame);
    vTaskDelete(NULL);
}

esp_err_t usb_composite_init(void)
{
    s_vendor_rx_sem = xSemaphoreCreateBinary();
    if (!s_vendor_rx_sem) {
        return ESP_ERR_NO_MEM;
    }

    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG(&usb_event_cb);
    tusb_cfg.descriptor.device = &s_desc_device;
    tusb_cfg.descriptor.string = s_string_desc;
    tusb_cfg.descriptor.string_count = (int)(sizeof(s_string_desc) / sizeof(s_string_desc[0]));
    tusb_cfg.descriptor.full_speed_config = s_desc_fs_config;
#if (TUD_OPT_HIGH_SPEED)
    tusb_cfg.descriptor.qualifier = &s_desc_qualifier;
    tusb_cfg.descriptor.high_speed_config = s_desc_hs_config;
#endif

    esp_err_t err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }

    const tinyusb_config_cdcacm_t acm_cfg = {
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = &cdc_rx_cb,
        .callback_rx_wanted_char = NULL,
        .callback_line_state_changed = &cdc_line_state_cb,
        .callback_line_coding_changed = NULL,
    };
    err = tinyusb_cdcacm_init(&acm_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_cdcacm_init failed: %s", esp_err_to_name(err));
        return err;
    }

    s_running = true;
    BaseType_t ok = xTaskCreate(vendor_iap_task, "vendor_iap", 6144, NULL, 5, &s_vendor_task);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "USB OTG_HS composite started (VID=%04x PID=%04x, WinUSB+CDC+MSC)",
             S31_IAP_USB_VID, S31_IAP_USB_PID_BOOTLOADER);
    return ESP_OK;
}

void usb_composite_deinit(void)
{
    s_running = false;
    s_usb_mounted = false;
    (void)tinyusb_driver_uninstall();
}

bool usb_composite_is_mounted(void)
{
    return s_usb_mounted;
}
