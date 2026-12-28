#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* USB identity (local development PID under pid.codes test VID 0x1209) */
#define S31_IAP_USB_VID             0x1209u
#define S31_IAP_USB_PID_BOOTLOADER  0x31B0u
#define S31_IAP_USB_PID_DEMO_APP    0x31B1u

/* Protocol version & framing */
#define S31_IAP_MAGIC0              'S'
#define S31_IAP_MAGIC1              '3'
#define S31_IAP_PROTO_VER           1u
#define S31_IAP_FW_VER_MAJOR        1u
#define S31_IAP_FW_VER_MINOR        1u
#define S31_IAP_FW_VER_PATCH        0u
#define S31_IAP_FW_VER_U32          ((S31_IAP_FW_VER_MAJOR << 16) | (S31_IAP_FW_VER_MINOR << 8) | S31_IAP_FW_VER_PATCH)

#define S31_IAP_HDR_SIZE            16u
#define S31_IAP_MAX_PAYLOAD         4096u
#define S31_IAP_MAX_FRAME_SIZE      (S31_IAP_HDR_SIZE + S31_IAP_MAX_PAYLOAD)
#define S31_IAP_MAX_SLOTS           8u

/* Running mode reported by OP_INFO */
typedef enum {
    S31_MODE_FACTORY_IAP = 1,
    S31_MODE_USER_APP    = 2,
} s31_run_mode_t;

/* Protocol Opcodes */
typedef enum {
    S31_OP_INFO        = 0x01,
    S31_OP_SLOT_LIST   = 0x02,
    S31_OP_BEGIN       = 0x03,
    S31_OP_WRITE       = 0x04,
    S31_OP_COMMIT      = 0x05,
    S31_OP_SELECT_SLOT = 0x06,
    S31_OP_ERASE_SLOT  = 0x07,
    S31_OP_RUN         = 0x08,
    S31_OP_LOADER      = 0x09,
    S31_OP_ECHO        = 0x0A,
    S31_OP_CONFIG      = 0x0B,
    S31_OP_ROM_DL      = 0x0C,
    S31_OP_TF_LIST     = 0x10,
    S31_OP_TF_FLASH    = 0x11,
    S31_OP_MSC_CTRL    = 0x12,
} s31_iap_opcode_t;

/* Protocol Status Codes */
typedef enum {
    S31_ST_OK            = 0,
    S31_ST_BAD_REQUEST   = 1,
    S31_ST_RANGE         = 2,
    S31_ST_STATE         = 3,
    S31_ST_FLASH         = 4,
    S31_ST_CRC           = 5,
    S31_ST_INVALID_IMAGE = 6,
    S31_ST_NO_SLOT       = 7,
    S31_ST_PROTECTED     = 8,
    S31_ST_LOADER_ONLY   = 9,
    S31_ST_NO_SD         = 10,
    S31_ST_IO_ERROR      = 11,
    S31_ST_BUSY          = 12,
    S31_ST_UNSUPPORTED   = 13,
} s31_iap_status_t;

/* Slot flags */
#define S31_SLOT_FLAG_VALID       (1u << 0)
#define S31_SLOT_FLAG_BOOT        (1u << 1)
#define S31_SLOT_FLAG_RUNNING     (1u << 2)
#define S31_SLOT_FLAG_PENDING     (1u << 3)
#define S31_SLOT_FLAG_ABORTED     (1u << 4)
#define S31_SLOT_FLAG_FACTORY     (1u << 5)

/* Request / Response common 16-byte header (little-endian) */
typedef struct __attribute__((packed)) {
    uint8_t  magic[2];   /* 'S', '3' */
    uint8_t  op;         /* request: opcode; response: opcode | 0x80 */
    uint8_t  seq;        /* host sequence number echoed back */
    uint32_t arg0;       /* request: slot/offset/flags; response: status (s31_iap_status_t) */
    uint32_t arg1;       /* request: image_len/aux;     response: result value (e.g. received bytes) */
    uint16_t len;        /* payload byte count following header (0..S31_IAP_MAX_PAYLOAD) */
    uint16_t hdr_flags;  /* reserved / sub-flags */
} s31_iap_hdr_t;

typedef char s31_iap_hdr_size_check[(sizeof(s31_iap_hdr_t) == S31_IAP_HDR_SIZE) ? 1 : -1];

/* Payload of OP_INFO response */
typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;
    uint8_t  run_mode;         /* s31_run_mode_t */
    uint8_t  active_slot;      /* 0xFF if factory or none */
    uint8_t  running_slot;     /* 0xFF if factory */
    uint8_t  slot_count;       /* number of user ota_x slots */
    uint8_t  sd_present;       /* 1 if TF card mounted */
    uint8_t  msc_mounted;      /* 1 if USB MSC owns TF card */
    uint8_t  double_plug_en;   /* 1 if 3s double-plug IAP detection enabled */
    uint32_t fw_version;       /* S31_IAP_FW_VER_U32 */
    uint32_t flash_size;       /* bytes (8 MB = 0x800000) */
    uint32_t psram_size;       /* bytes (16 MB = 0x1000000) */
    uint32_t rx_received;      /* active IAP transfer bytes received */
    uint32_t rx_total;         /* active IAP transfer total bytes */
    uint8_t  updating_slot;    /* active IAP target slot or 0xFF */
    uint8_t  reserved[3];
    char     chip_name[16];    /* "ESP32-S31" */
    char     app_name[32];     /* running app project_name */
    char     app_ver[32];      /* running app version */
} s31_iap_info_t;

/* Per-slot record returned by OP_SLOT_LIST (128 bytes each) */
typedef struct __attribute__((packed)) {
    uint8_t  slot_id;          /* 0 = ota_0, 1 = ota_1, ... ; 0xFE = factory */
    uint8_t  subtype;          /* ESP partition subtype */
    uint16_t flags;            /* S31_SLOT_FLAG_* */
    uint32_t offset;           /* flash offset */
    uint32_t size;             /* partition size */
    uint32_t ota_state;        /* esp_ota_img_states_t */
    char     label[16];        /* partition label */
    char     project_name[32]; /* esp_app_desc_t.project_name */
    char     version[32];      /* esp_app_desc_t.version */
    char     date_time[24];    /* "YYYY-MM-DD HH:MM:SS" or build date/time */
    uint8_t  sha256_prefix[8]; /* first 8 bytes of ELF SHA-256 */
} s31_iap_slot_info_t;

typedef char s31_iap_slot_info_size_check[(sizeof(s31_iap_slot_info_t) == 128) ? 1 : -1];

/* Payload of OP_BEGIN request */
typedef struct __attribute__((packed)) {
    uint32_t crc32;
    uint8_t  sha256[32];       /* optional; all-zero = ignore SHA256 check */
    uint8_t  has_sha256;
    uint8_t  reserved[3];
} s31_iap_begin_req_t;

/* Payload of OP_TF_LIST entry (64 bytes each) */
typedef struct __attribute__((packed)) {
    uint32_t size;
    char     name[60];
} s31_iap_tf_entry_t;

typedef char s31_iap_tf_entry_size_check[(sizeof(s31_iap_tf_entry_t) == 64) ? 1 : -1];

/* Standard IEEE 802.3 CRC32 */
static inline uint32_t s31_iap_crc32_update(uint32_t crc, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t c = ~crc;
    while (len--) {
        c ^= *p++;
        for (unsigned k = 0; k < 8; k++) {
            c = (c >> 1) ^ ((0u - (c & 1u)) & 0xEDB88320u);
        }
    }
    return ~c;
}

static inline uint32_t s31_iap_crc32(const void *data, size_t len)
{
    return s31_iap_crc32_update(0u, data, len);
}

#ifdef __cplusplus
}
#endif
