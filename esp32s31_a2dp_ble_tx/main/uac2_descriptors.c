/*
 * UAC2 + HID Consumer + CDC-ACM + WinUSB Composite Descriptor Builder & TinyUSB Callbacks
 *
 * Interfaces:
 *   - IF 0..2: UAC2 Audio Function (IAD #1)
 *       IF 0: AudioControl (CS4 Play Clock + CS5 Cap 48k Clock + IT1/FU2/OT3 + IT7/FU8/OT6 + EP 0x82 INT)
 *       IF 1: AS Playback  (EP 0x02 OUT ISO + EP 0x83 IN Feedback, 44.1..96 kHz)
 *       IF 2: AS Capture   (EP 0x84 IN  ISO Mic, 48 kHz only)
 *   - IF 3: HID Consumer Control (EP 0x87 INT 8B, Play/Pause/Next/Prev/Vol)
 *   - IF 4..5: CDC-ACM Console (IAD #2)
 *       IF 4: CDC Comm (EP 0x85 INT 8B)
 *       IF 5: CDC Data (EP 0x06 OUT + EP 0x86 IN Bulk 512B HS / 64B FS)
 *   - IF 6: WinUSB IAP/Control (MS OS 2.0 GUID {7E2A91B4-4F62-4C31-A8D5-E31B00000001})
 *       EP 0x01 OUT + EP 0x81 IN Bulk 512B HS / 64B FS
 */

#include "uac2_descriptors.h"
#include "uac2_config.h"

#include <stdio.h>
#include <string.h>

#ifndef UAC2_DESC_HOST_TEST
#include "tusb.h"
#include "esp_mac.h"
#else
#include "uac2_host_shim.h"
#endif

#define UAC2_CFG_DESC_BUF_SIZE  1024u

enum {
    STRID_LANGID = 0,
    STRID_MANUFACTURER,
    STRID_PRODUCT,
    STRID_SERIAL,
    STRID_AUDIO_IF,
    STRID_PLAY_TERM,
    STRID_MIC_TERM,
    STRID_HID_IF,
    STRID_CDC_IF,
    STRID_VENDOR_IF,
    STRID_COUNT
};

/* Standard 16-bit Array HID Consumer Control Report Descriptor (23 bytes, no Report ID) */
static const uint8_t s_hid_report_desc[] = {
    0x05, 0x0C,       /* Usage Page (Consumer) */
    0x09, 0x01,       /* Usage (Consumer Control) */
    0xA1, 0x01,       /* Collection (Application) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x26, 0xFF, 0x03, /*   Logical Maximum (0x03FF) */
    0x19, 0x00,       /*   Usage Minimum (0x0000) */
    0x2A, 0xFF, 0x03, /*   Usage Maximum (0x03FF) */
    0x95, 0x01,       /*   Report Count (1) */
    0x75, 0x10,       /*   Report Size (16) */
    0x81, 0x00,       /*   Input (Data, Array, Abs) */
    0xC0              /* End Collection */
};

#ifndef UAC2_DESC_HOST_TEST
static const tusb_desc_device_t s_device_desc = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0210, /* USB 2.10 required for BOS / MS OS 2.0 WinUSB */
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = CONFIG_UAC2_USB_VID,
    .idProduct          = CONFIG_UAC2_USB_PID,
    .bcdDevice          = 0x0200,
    .iManufacturer      = STRID_MANUFACTURER,
    .iProduct           = STRID_PRODUCT,
    .iSerialNumber      = STRID_SERIAL,
    .bNumConfigurations = 0x01,
};

static const tusb_desc_device_qualifier_t s_qualifier_desc = {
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

#define MS_OS_20_LEN    178u
#define BOS_TOTAL_LEN   (TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN)

static const uint8_t s_bos_desc[] = {
    TUD_BOS_DESCRIPTOR(BOS_TOTAL_LEN, 1),
    TUD_BOS_MS_OS_20_DESCRIPTOR(MS_OS_20_LEN, UAC2_VENDOR_REQ_MS_OS20),
};

/* Same DeviceInterfaceGUID {7E2A91B4-4F62-4C31-A8D5-E31B00000001} as esp32s31_bootloader */
static const uint8_t s_ms_os_20[] = {
    U16_TO_U8S_LE(0x000A), U16_TO_U8S_LE(MS_OS_20_SET_HEADER_DESCRIPTOR),
    U32_TO_U8S_LE(0x06030000), U16_TO_U8S_LE(MS_OS_20_LEN),
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_CONFIGURATION),
    0, 0, U16_TO_U8S_LE(MS_OS_20_LEN - 10u),
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_FUNCTION),
    UAC2_ITF_VENDOR, 0, U16_TO_U8S_LE(MS_OS_20_LEN - 10u - 8u),
    U16_TO_U8S_LE(0x0014), U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID),
    'W', 'I', 'N', 'U', 'S', 'B', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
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

_Static_assert(sizeof(s_ms_os_20) == MS_OS_20_LEN, "MS OS 2.0 descriptor size mismatch");
#endif /* !UAC2_DESC_HOST_TEST */

static const uint32_t s_rates_hs[] = {
#ifdef CONFIG_UAC2_SUPPORT_44K1_FAMILY
    44100u,
#endif
    48000u,
#ifdef CONFIG_UAC2_SUPPORT_44K1_FAMILY
    88200u,
#endif
    96000u,
};

static const uint32_t s_rates_fs[] = {
#ifdef CONFIG_UAC2_SUPPORT_44K1_FAMILY
    44100u,
#endif
    48000u,
};

/* Headset microphone uplink supports 48 kHz only */
static const uint32_t s_cap_rates[] = {
    48000u,
};

static uint8_t  s_cfg_hs[UAC2_CFG_DESC_BUF_SIZE];
static uint8_t  s_cfg_fs[UAC2_CFG_DESC_BUF_SIZE];
static uint16_t s_cfg_len;
static bool     s_built;

static char     s_serial_str[64];
#ifndef UAC2_DESC_HOST_TEST
static uint8_t  s_cfg_other[UAC2_CFG_DESC_BUF_SIZE];
static uint16_t s_str_buf[65];
#endif

/* ---------------- Byte-Stream Builder ---------------- */
typedef struct {
    uint8_t *buf;
    size_t   cap;
    size_t   pos;
} desc_writer_t;

static void dw_u8(desc_writer_t *w, uint8_t v)
{
    if (w->pos < w->cap) {
        w->buf[w->pos] = v;
    }
    w->pos++;
}

static void dw_u16(desc_writer_t *w, uint16_t v)
{
    dw_u8(w, (uint8_t)(v & 0xFFu));
    dw_u8(w, (uint8_t)(v >> 8));
}

static void dw_u32(desc_writer_t *w, uint32_t v)
{
    dw_u8(w, (uint8_t)(v & 0xFFu));
    dw_u8(w, (uint8_t)((v >> 8) & 0xFFu));
    dw_u8(w, (uint8_t)((v >> 16) & 0xFFu));
    dw_u8(w, (uint8_t)((v >> 24) & 0xFFu));
}

static void dw_patch_u16(desc_writer_t *w, size_t offset, uint16_t v)
{
    if (offset + 1u < w->cap) {
        w->buf[offset]      = (uint8_t)(v & 0xFFu);
        w->buf[offset + 1u] = (uint8_t)(v >> 8);
    }
}

static uint16_t alt_mps(uint8_t bit_depth)
{
    switch (bit_depth) {
    case 24u: return UAC2_MPS_24BIT;
    case 16u: return UAC2_MPS_16BIT;
    default:  return 0u;
    }
}

static void emit_as_alt(desc_writer_t *w,
                        uint8_t itf_num,
                        uint8_t alt,
                        uint8_t terminal_link,
                        uint8_t ep_data,
                        uint8_t ep_fb,
                        uint8_t bit_depth,
                        bool high_speed)
{
    const uint8_t subslot = (uint8_t)(bit_depth / 8u);
    const uint16_t data_mps = alt_mps(bit_depth);

    /* Standard AS Interface Descriptor (9B) */
    dw_u8(w, 0x09);
    dw_u8(w, TUSB_DESC_INTERFACE);
    dw_u8(w, itf_num);
    dw_u8(w, alt);
    dw_u8(w, ep_fb ? 0x02u : 0x01u);  /* bNumEndpoints */
    dw_u8(w, 0x01);                     /* Audio */
    dw_u8(w, 0x02);                     /* AudioStreaming */
    dw_u8(w, 0x20);                     /* IP_VERSION_02_00 */
    dw_u8(w, 0x00);

    /* Class-Specific AS General Interface Descriptor (16B) */
    dw_u8(w, 0x10);
    dw_u8(w, 0x24);                     /* CS_INTERFACE */
    dw_u8(w, 0x01);                     /* AS_GENERAL */
    dw_u8(w, terminal_link);
    dw_u8(w, 0x00);                     /* bmControls */
    dw_u8(w, 0x01);                     /* bFormatType = FORMAT_TYPE_I */
    dw_u32(w, 0x00000001u);             /* bmFormats = PCM */
    dw_u8(w, UAC2_AUDIO_CHANNELS);      /* bNrChannels */
    dw_u32(w, 0x00000003u);             /* bmChannelConfig = FL | FR */
    dw_u8(w, 0x00);                     /* iChannelNames */

    /* Type I Format Type Descriptor (6B, UAC2 fixed length) */
    dw_u8(w, 0x06);
    dw_u8(w, 0x24);                     /* CS_INTERFACE */
    dw_u8(w, 0x02);                     /* FORMAT_TYPE */
    dw_u8(w, 0x01);                     /* FORMAT_TYPE_I */
    dw_u8(w, subslot);                  /* bSubslotSize */
    dw_u8(w, bit_depth);                /* bBitResolution */

    /* Standard AS Isochronous Audio Data Endpoint Descriptor (7B) */
    dw_u8(w, 0x07);
    dw_u8(w, TUSB_DESC_ENDPOINT);
    dw_u8(w, ep_data);
    dw_u8(w, 0x05);                     /* Isochronous | Asynchronous | Data */
    dw_u16(w, data_mps);
    dw_u8(w, 0x01);                     /* bInterval = 1 (125 us HS / 1 ms FS) */

    /* Class-Specific AS Isochronous Audio Data Endpoint Descriptor (8B) */
    dw_u8(w, 0x08);
    dw_u8(w, 0x25);                     /* CS_ENDPOINT */
    dw_u8(w, 0x01);                     /* EP_GENERAL */
    dw_u8(w, 0x00);                     /* bmAttributes */
    dw_u8(w, 0x00);                     /* bmControls */
    dw_u8(w, 0x00);                     /* bLockDelayUnits = 0 (required for async) */
    dw_u16(w, 0x0000u);                 /* wLockDelay      = 0 (required for async) */

    if (ep_fb != 0u) {
        dw_u8(w, 0x07);
        dw_u8(w, TUSB_DESC_ENDPOINT);
        dw_u8(w, ep_fb);
        dw_u8(w, 0x11);                 /* Isochronous | No Sync | Feedback */
        dw_u16(w, high_speed ? UAC2_FB_MPS_HS : UAC2_FB_MPS_FS);
        dw_u8(w, high_speed ? UAC2_FB_BINTERVAL_HS : UAC2_FB_BINTERVAL_FS);
    }
}

static void emit_hid_consumer(desc_writer_t *w, bool high_speed)
{
    /* Standard HID Interface Descriptor (IF 3, 9B) */
    dw_u8(w, 0x09);
    dw_u8(w, TUSB_DESC_INTERFACE);
    dw_u8(w, UAC2_ITF_HID);
    dw_u8(w, 0x00);                     /* bAlternateSetting */
    dw_u8(w, 0x01);                     /* bNumEndpoints = 1 (INT IN) */
    dw_u8(w, 0x03);                     /* TUSB_CLASS_HID */
    dw_u8(w, 0x00);                     /* SubClass: None */
    dw_u8(w, 0x00);                     /* Protocol: None */
    dw_u8(w, STRID_HID_IF);

    /* HID Class Descriptor (9B) */
    dw_u8(w, 0x09);
    dw_u8(w, 0x21);                     /* HID Descriptor */
    dw_u16(w, 0x0111u);                 /* bcdHID = 1.11 */
    dw_u8(w, 0x00);                     /* bCountryCode */
    dw_u8(w, 0x01);                     /* bNumDescriptors = 1 */
    dw_u8(w, 0x22);                     /* bDescriptorType = Report */
    dw_u16(w, (uint16_t)sizeof(s_hid_report_desc));

    /* HID Interrupt IN Endpoint Descriptor (7B) */
    dw_u8(w, 0x07);
    dw_u8(w, TUSB_DESC_ENDPOINT);
    dw_u8(w, UAC2_EP_HID_IN);
    dw_u8(w, 0x03);                     /* Interrupt */
    dw_u16(w, UAC2_HID_MPS);            /* 8 bytes */
    dw_u8(w, high_speed ? 7u : 10u);    /* HS: 2^(7-1)=64 uframes=8 ms; FS: 10 ms */
}

static void emit_cdc_acm(desc_writer_t *w, bool high_speed)
{
    const uint16_t bulk_mps = high_speed ? 512u : 64u;
    const uint8_t notif_interval = high_speed ? 16u : 16u;

    /* IAD #2: CDC-ACM (IF 3..4) */
    dw_u8(w, 0x08);
    dw_u8(w, TUSB_DESC_INTERFACE_ASSOCIATION);
    dw_u8(w, UAC2_ITF_CDC_COMM);
    dw_u8(w, 0x02);                     /* bInterfaceCount */
    dw_u8(w, 0x02);                     /* TUSB_CLASS_CDC */
    dw_u8(w, 0x02);                     /* CDC_COMM_SUBCLASS_ABSTRACT_CONTROL_MODEL */
    dw_u8(w, 0x00);                     /* CDC_COMM_PROTOCOL_NONE */
    dw_u8(w, STRID_CDC_IF);

    /* CDC Control Interface (IF 3) */
    dw_u8(w, 0x09);
    dw_u8(w, TUSB_DESC_INTERFACE);
    dw_u8(w, UAC2_ITF_CDC_COMM);
    dw_u8(w, 0x00);
    dw_u8(w, 0x01);
    dw_u8(w, 0x02);                     /* CDC */
    dw_u8(w, 0x02);                     /* ACM */
    dw_u8(w, 0x00);
    dw_u8(w, STRID_CDC_IF);

    /* CDC Header Functional Descriptor (5B) */
    dw_u8(w, 0x05); dw_u8(w, 0x24); dw_u8(w, 0x00); dw_u16(w, 0x0120u);
    /* CDC Call Management Functional Descriptor (5B) */
    dw_u8(w, 0x05); dw_u8(w, 0x24); dw_u8(w, 0x01); dw_u8(w, 0x00); dw_u8(w, UAC2_ITF_CDC_DATA);
    /* CDC ACM Functional Descriptor (4B) */
    dw_u8(w, 0x04); dw_u8(w, 0x24); dw_u8(w, 0x02); dw_u8(w, 0x06);
    /* CDC Union Functional Descriptor (5B) */
    dw_u8(w, 0x05); dw_u8(w, 0x24); dw_u8(w, 0x06); dw_u8(w, UAC2_ITF_CDC_COMM); dw_u8(w, UAC2_ITF_CDC_DATA);

    /* Notification Endpoint (EP 0x84 INT 8B) */
    dw_u8(w, 0x07);
    dw_u8(w, TUSB_DESC_ENDPOINT);
    dw_u8(w, UAC2_EP_CDC_NOTIF);
    dw_u8(w, 0x03);                     /* Interrupt */
    dw_u16(w, 8u);
    dw_u8(w, notif_interval);

    /* CDC Data Interface (IF 4) */
    dw_u8(w, 0x09);
    dw_u8(w, TUSB_DESC_INTERFACE);
    dw_u8(w, UAC2_ITF_CDC_DATA);
    dw_u8(w, 0x00);
    dw_u8(w, 0x02);
    dw_u8(w, 0x0A);                     /* TUSB_CLASS_CDC_DATA */
    dw_u8(w, 0x00);
    dw_u8(w, 0x00);
    dw_u8(w, 0x00);

    /* Bulk OUT (EP 0x05) */
    dw_u8(w, 0x07);
    dw_u8(w, TUSB_DESC_ENDPOINT);
    dw_u8(w, UAC2_EP_CDC_OUT);
    dw_u8(w, 0x02);                     /* Bulk */
    dw_u16(w, bulk_mps);
    dw_u8(w, 0x00);

    /* Bulk IN (EP 0x85) */
    dw_u8(w, 0x07);
    dw_u8(w, TUSB_DESC_ENDPOINT);
    dw_u8(w, UAC2_EP_CDC_IN);
    dw_u8(w, 0x02);                     /* Bulk */
    dw_u16(w, bulk_mps);
    dw_u8(w, 0x00);
}

static void emit_vendor_iap(desc_writer_t *w, bool high_speed)
{
    const uint16_t bulk_mps = high_speed ? 512u : 64u;

    /* Vendor Interface (IF 5) - WinUSB matched via MS OS 2.0 */
    dw_u8(w, 0x09);
    dw_u8(w, TUSB_DESC_INTERFACE);
    dw_u8(w, UAC2_ITF_VENDOR);
    dw_u8(w, 0x00);
    dw_u8(w, 0x02);
    dw_u8(w, 0xFF);                     /* TUSB_CLASS_VENDOR_SPECIFIC */
    dw_u8(w, 0x00);
    dw_u8(w, 0x00);
    dw_u8(w, STRID_VENDOR_IF);

    /* Bulk OUT (EP 0x06) */
    dw_u8(w, 0x07);
    dw_u8(w, TUSB_DESC_ENDPOINT);
    dw_u8(w, UAC2_EP_VENDOR_OUT);
    dw_u8(w, 0x02);                     /* Bulk */
    dw_u16(w, bulk_mps);
    dw_u8(w, 0x00);

    /* Bulk IN (EP 0x86) */
    dw_u8(w, 0x07);
    dw_u8(w, TUSB_DESC_ENDPOINT);
    dw_u8(w, UAC2_EP_VENDOR_IN);
    dw_u8(w, 0x02);                     /* Bulk */
    dw_u16(w, bulk_mps);
    dw_u8(w, 0x00);
}

static uint16_t build_cfg_for_speed(uint8_t *dst, size_t cap, bool high_speed)
{
    desc_writer_t w = { .buf = dst, .cap = cap, .pos = 0 };
    memset(dst, 0, cap);

    /* Configuration Descriptor (9B) */
    dw_u8(&w, 0x09);
    dw_u8(&w, TUSB_DESC_CONFIGURATION);
    const size_t off_cfg_total = w.pos;
    dw_u16(&w, 0);                      /* wTotalLength (backfilled) */
    dw_u8(&w, UAC2_ITF_TOTAL);          /* bNumInterfaces = 6 */
    dw_u8(&w, 0x01);                    /* bConfigurationValue */
    dw_u8(&w, 0x00);                    /* iConfiguration */
    dw_u8(&w, 0x80);                    /* Bus-powered (USB dongle), no remote wakeup */
    dw_u8(&w, 0xFA);                    /* bMaxPower = 500 mA */

    /* IAD #1: UAC2 Audio Function (IF 0..2) */
    dw_u8(&w, 0x08);
    dw_u8(&w, TUSB_DESC_INTERFACE_ASSOCIATION);
    dw_u8(&w, UAC2_ITF_AC);             /* bFirstInterface */
    dw_u8(&w, 0x03);                    /* bInterfaceCount = 3 (AC + AS_PLAY + AS_CAP) */
    dw_u8(&w, 0x01);                    /* Audio */
    dw_u8(&w, 0x00);                    /* Undefined */
    dw_u8(&w, 0x20);                    /* AF_VERSION_02_00 */
    dw_u8(&w, STRID_AUDIO_IF);

    /* Standard AC Interface Descriptor (9B) */
    dw_u8(&w, 0x09);
    dw_u8(&w, TUSB_DESC_INTERFACE);
    dw_u8(&w, UAC2_ITF_AC);
    dw_u8(&w, 0x00);                    /* bAlternateSetting = 0 */
    dw_u8(&w, 0x01);                    /* bNumEndpoints = 1 (AC Status Interrupt IN) */
    dw_u8(&w, 0x01);                    /* Audio */
    dw_u8(&w, 0x01);                    /* AudioControl */
    dw_u8(&w, 0x20);                    /* IP_VERSION_02_00 */
    dw_u8(&w, STRID_AUDIO_IF);

    /* Class-Specific AC Interface Header Descriptor (9B) */
    const size_t ac_start = w.pos;
    dw_u8(&w, 0x09);
    dw_u8(&w, 0x24);                    /* CS_INTERFACE */
    dw_u8(&w, 0x01);                    /* HEADER */
    dw_u16(&w, 0x0200);                 /* bcdADC = 2.00 */
    dw_u8(&w, UAC2_FUNC_CATEGORY);
    const size_t off_ac_total = w.pos;
    dw_u16(&w, 0);                      /* wTotalLength (backfilled) */
    dw_u8(&w, 0x00);                    /* bmControls */

    /* Clock Source 4: Playback Clock (8B) */
    dw_u8(&w, 0x08);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x0A);
    dw_u8(&w, UAC2_ENTITY_PLAY_CLK);
    dw_u8(&w, 0x03);                    /* Internal programmable clock */
    dw_u8(&w, 0x07);                    /* D1..0=11 Freq RW, D3..2=01 Validity R */
    dw_u8(&w, 0x00);
    dw_u8(&w, 0x00);

    /* Clock Source 5: Capture Clock (8B) */
    dw_u8(&w, 0x08);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x0A);
    dw_u8(&w, UAC2_ENTITY_CAP_CLK);
    dw_u8(&w, 0x03);                    /* Internal programmable clock */
    dw_u8(&w, 0x07);                    /* D1..0=11 Freq RW, D3..2=01 Validity R */
    dw_u8(&w, 0x00);
    dw_u8(&w, 0x00);

    /* Input Terminal 1: USB Streaming -> Playback (17B) */
    dw_u8(&w, 0x11);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x02);
    dw_u8(&w, UAC2_ENTITY_PLAY_IT);
    dw_u16(&w, 0x0101u);                /* USB Streaming */
    dw_u8(&w, 0x00);
    dw_u8(&w, UAC2_ENTITY_PLAY_CLK);
    dw_u8(&w, UAC2_AUDIO_CHANNELS);
    dw_u32(&w, 0x00000003u);            /* FL | FR */
    dw_u8(&w, 0x00);
    dw_u16(&w, 0x0000u);
    dw_u8(&w, 0x00);

    /* Feature Unit 2: Playback Master Mute + Volume (18B = 6 + 3*4) */
    dw_u8(&w, 0x12);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x06);
    dw_u8(&w, UAC2_ENTITY_PLAY_FU);
    dw_u8(&w, UAC2_ENTITY_PLAY_IT);
    dw_u32(&w, 0x0000000Fu);            /* bmaControls[0] Master: Mute RW + Vol RW */
    dw_u32(&w, 0x00000000u);
    dw_u32(&w, 0x00000000u);
    dw_u8(&w, 0x00);

    /* Output Terminal 3: Playback -> Headphone / Speaker (12B) */
    dw_u8(&w, 0x0C);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x03);
    dw_u8(&w, UAC2_ENTITY_PLAY_OT);
    dw_u16(&w, UAC2_TERM_TYPE_PLAY_OUT);
    dw_u8(&w, 0x00);
    dw_u8(&w, UAC2_ENTITY_PLAY_FU);
    dw_u8(&w, UAC2_ENTITY_PLAY_CLK);
    dw_u16(&w, 0x0000u);
    dw_u8(&w, STRID_PLAY_TERM);

    /* Input Terminal 7: Microphone -> Capture (17B) */
    dw_u8(&w, 0x11);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x02);
    dw_u8(&w, UAC2_ENTITY_CAP_IT);
    dw_u16(&w, UAC2_TERM_TYPE_CAP_IN);
    dw_u8(&w, 0x00);
    dw_u8(&w, UAC2_ENTITY_CAP_CLK);
    dw_u8(&w, UAC2_AUDIO_CHANNELS);
    dw_u32(&w, 0x00000003u);            /* FL | FR */
    dw_u8(&w, 0x00);
    dw_u16(&w, 0x0000u);
    dw_u8(&w, STRID_MIC_TERM);

    /* Feature Unit 8: Capture Master Mute + Volume (18B = 6 + 3*4) */
    dw_u8(&w, 0x12);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x06);
    dw_u8(&w, UAC2_ENTITY_CAP_FU);
    dw_u8(&w, UAC2_ENTITY_CAP_IT);
    dw_u32(&w, 0x0000000Fu);            /* bmaControls[0] Master: Mute RW + Vol RW */
    dw_u32(&w, 0x00000000u);
    dw_u32(&w, 0x00000000u);
    dw_u8(&w, 0x00);

    /* Output Terminal 6: Capture -> USB Streaming (12B) */
    dw_u8(&w, 0x0C);
    dw_u8(&w, 0x24);
    dw_u8(&w, 0x03);
    dw_u8(&w, UAC2_ENTITY_CAP_OT);
    dw_u16(&w, 0x0101u);                /* USB Streaming */
    dw_u8(&w, 0x00);
    dw_u8(&w, UAC2_ENTITY_CAP_FU);
    dw_u8(&w, UAC2_ENTITY_CAP_CLK);
    dw_u16(&w, 0x0000u);
    dw_u8(&w, 0x00);

    dw_patch_u16(&w, off_ac_total, (uint16_t)(w.pos - ac_start));

    /* Standard AC Interrupt Endpoint Descriptor (7B, NOT inside CS AC wTotalLength) */
    dw_u8(&w, 0x07);
    dw_u8(&w, TUSB_DESC_ENDPOINT);
    dw_u8(&w, UAC2_EP_AC_INT);
    dw_u8(&w, 0x03);                    /* Interrupt */
    dw_u16(&w, UAC2_AC_INT_MPS);        /* 6 bytes (UAC2 Interrupt Data Message) */
    dw_u8(&w, high_speed ? 8u : 16u);   /* HS: 128 uframes = 16 ms; FS: 16 ms */

    /* ---------------- AS Playback Interface (IF 1) ---------------- */
    dw_u8(&w, 0x09);
    dw_u8(&w, TUSB_DESC_INTERFACE);
    dw_u8(&w, UAC2_ITF_AS_PLAY);
    dw_u8(&w, UAC2_ALT_OFF);
    dw_u8(&w, 0x00);
    dw_u8(&w, 0x01);
    dw_u8(&w, 0x02);
    dw_u8(&w, 0x20);
    dw_u8(&w, 0x00);

    emit_as_alt(&w, UAC2_ITF_AS_PLAY, UAC2_ALT_24BIT, UAC2_ENTITY_PLAY_IT,
                UAC2_EP_PLAY_OUT, UAC2_EP_PLAY_FB, 24u, high_speed);
    emit_as_alt(&w, UAC2_ITF_AS_PLAY, UAC2_ALT_16BIT, UAC2_ENTITY_PLAY_IT,
                UAC2_EP_PLAY_OUT, UAC2_EP_PLAY_FB, 16u, high_speed);

    /* ---------------- AS Capture Interface (IF 2) ---------------- */
    dw_u8(&w, 0x09);
    dw_u8(&w, TUSB_DESC_INTERFACE);
    dw_u8(&w, UAC2_ITF_AS_CAP);
    dw_u8(&w, UAC2_ALT_OFF);
    dw_u8(&w, 0x00);
    dw_u8(&w, 0x01);
    dw_u8(&w, 0x02);
    dw_u8(&w, 0x20);
    dw_u8(&w, 0x00);

    emit_as_alt(&w, UAC2_ITF_AS_CAP, UAC2_ALT_24BIT, UAC2_ENTITY_CAP_OT,
                UAC2_EP_CAP_IN, 0x00u, 24u, high_speed);
    emit_as_alt(&w, UAC2_ITF_AS_CAP, UAC2_ALT_16BIT, UAC2_ENTITY_CAP_OT,
                UAC2_EP_CAP_IN, 0x00u, 16u, high_speed);

    /* ---------------- HID Consumer (IF 3), CDC-ACM (IF 4..5), WinUSB (IF 6) ---------------- */
    emit_hid_consumer(&w, high_speed);
    emit_cdc_acm(&w, high_speed);
    emit_vendor_iap(&w, high_speed);

    dw_patch_u16(&w, off_cfg_total, (uint16_t)w.pos);
    return (uint16_t)w.pos;
}

static void build_serial_string(void)
{
    uint8_t mac[6] = { 0x31, 0x53, 0x00, 0x38, 0x40, 0x01 };
#ifndef UAC2_DESC_HOST_TEST
    if (esp_efuse_mac_get_default(mac) != ESP_OK) {
        (void)esp_read_mac(mac, ESP_MAC_WIFI_STA);
    }
#endif
    snprintf(s_serial_str, sizeof(s_serial_str),
             "%s-%02X%02X%02X%02X%02X%02X",
             CONFIG_UAC2_SERIAL_PREFIX,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void uac2_descriptors_init(void)
{
    if (s_built) {
        return;
    }
    build_serial_string();
    const uint16_t len_hs = build_cfg_for_speed(s_cfg_hs, sizeof(s_cfg_hs), true);
    const uint16_t len_fs = build_cfg_for_speed(s_cfg_fs, sizeof(s_cfg_fs), false);
    s_cfg_len = (len_hs == len_fs) ? len_hs : len_hs;
    s_built = true;
}

const uint32_t *uac2_desc_get_rates(bool high_speed, size_t *out_count)
{
    if (out_count != NULL) {
        *out_count = high_speed ? (sizeof(s_rates_hs) / sizeof(s_rates_hs[0]))
                                : (sizeof(s_rates_fs) / sizeof(s_rates_fs[0]));
    }
    return high_speed ? s_rates_hs : s_rates_fs;
}

bool uac2_desc_is_rate_supported(bool high_speed, uint32_t rate_hz)
{
    size_t count = 0;
    const uint32_t *rates = uac2_desc_get_rates(high_speed, &count);
    for (size_t i = 0; i < count; i++) {
        if (rates[i] == rate_hz) {
            return true;
        }
    }
    return false;
}

const uint32_t *uac2_desc_get_cap_rates(bool high_speed, size_t *out_count)
{
    (void)high_speed;
    if (out_count != NULL) {
        *out_count = sizeof(s_cap_rates) / sizeof(s_cap_rates[0]);
    }
    return s_cap_rates;
}

bool uac2_desc_is_cap_rate_supported(bool high_speed, uint32_t rate_hz)
{
    size_t count = 0;
    const uint32_t *rates = uac2_desc_get_cap_rates(high_speed, &count);
    for (size_t i = 0; i < count; i++) {
        if (rates[i] == rate_hz) {
            return true;
        }
    }
    return false;
}

const uint8_t *uac2_desc_get_hid_report_desc(uint16_t *out_len)
{
    if (out_len != NULL) {
        *out_len = (uint16_t)sizeof(s_hid_report_desc);
    }
    return s_hid_report_desc;
}

uint8_t uac2_desc_alt_to_bit_depth(uint8_t alt)
{
    switch (alt) {
    case UAC2_ALT_24BIT: return 24u;
    case UAC2_ALT_16BIT: return 16u;
    default:             return 0u;
    }
}

uint8_t uac2_desc_alt_to_subslot_bytes(uint8_t alt)
{
    return (uint8_t)(uac2_desc_alt_to_bit_depth(alt) / 8u);
}

const uint8_t *uac2_desc_get_cfg_buf(bool high_speed, uint16_t *out_len)
{
    if (!s_built) {
        uac2_descriptors_init();
    }
    if (out_len != NULL) {
        *out_len = s_cfg_len;
    }
    return high_speed ? s_cfg_hs : s_cfg_fs;
}

#ifndef UAC2_DESC_HOST_TEST

/* ---------------- TinyUSB Descriptor & BOS Callbacks ---------------- */

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&s_device_desc;
}

uint8_t const *tud_descriptor_device_qualifier_cb(void)
{
    return (uint8_t const *)&s_qualifier_desc;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    if (!s_built) {
        uac2_descriptors_init();
    }
    const bool hs = (tud_speed_get() == TUSB_SPEED_HIGH);
    return hs ? s_cfg_hs : s_cfg_fs;
}

uint8_t const *tud_descriptor_other_speed_configuration_cb(uint8_t index)
{
    (void)index;
    if (!s_built) {
        uac2_descriptors_init();
    }
    const bool currently_hs = (tud_speed_get() == TUSB_SPEED_HIGH);
    const uint8_t *src = currently_hs ? s_cfg_fs : s_cfg_hs;
    memcpy(s_cfg_other, src, s_cfg_len);
    s_cfg_other[1] = TUSB_DESC_OTHER_SPEED_CONFIG;
    return s_cfg_other;
}

uint8_t const *tud_descriptor_bos_cb(void)
{
    return s_bos_desc;
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    if (stage != CONTROL_STAGE_SETUP) {
        return true;
    }
    if (request->bmRequestType_bit.type == TUSB_REQ_TYPE_VENDOR &&
        request->bRequest == UAC2_VENDOR_REQ_MS_OS20 &&
        request->wIndex == 7u) {
        return tud_control_xfer(rhport, request, (void *)(uintptr_t)s_ms_os_20, MS_OS_20_LEN);
    }
    return false;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    size_t chr_count = 0;

    if (index == STRID_LANGID) {
        s_str_buf[1] = 0x0409u;
        chr_count = 1u;
    } else {
        const char *str = NULL;
        switch (index) {
        case STRID_MANUFACTURER: str = CONFIG_UAC2_MANUFACTURER_NAME; break;
        case STRID_PRODUCT:      str = CONFIG_UAC2_PRODUCT_NAME;      break;
        case STRID_SERIAL:
            if (!s_built) {
                uac2_descriptors_init();
            }
            str = s_serial_str;
            break;
        case STRID_AUDIO_IF:     str = CONFIG_UAC2_PRODUCT_NAME;         break;
        case STRID_PLAY_TERM:    str = "TX Play";                        break;
        case STRID_MIC_TERM:     str = "TX Mic";                         break;
        case STRID_HID_IF:       str = "ESP32S31 USB Dongle Media HID";  break;
        case STRID_CDC_IF:       str = "ESP32S31 USB Dongle TX Console"; break;
        case STRID_VENDOR_IF:    str = "ESP32S31 USB Dongle TX Control"; break;
        default:
            return NULL;
        }
        chr_count = strlen(str);
        if (chr_count > 63u) {
            chr_count = 63u;
        }
        for (size_t i = 0; i < chr_count; i++) {
            s_str_buf[1 + i] = (uint16_t)(uint8_t)str[i];
        }
    }

    s_str_buf[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2u * chr_count + 2u));
    return s_str_buf;
}

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return s_hid_report_desc;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type,
                               uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    if (report_type == HID_REPORT_TYPE_INPUT && reqlen >= 2u) {
        buffer[0] = 0;
        buffer[1] = 0;
        return 2u;
    }
    return 0u;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type,
                           uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)bufsize;
}

#endif /* !UAC2_DESC_HOST_TEST */
