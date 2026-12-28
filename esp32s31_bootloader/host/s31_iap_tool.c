/* ==========================================================================
 * ESP32S31_IAP_Tool — Native Windows Zero-Dependency USB IAP GUI & CLI Tool
 *
 * Built with MinGW64 C11 (links only OS-builtin winusb.dll / setupapi.dll).
 * Talks directly to the MS OS 2.0 driverless WinUSB Bulk interface
 * ({7E2A91B4-4F62-4C31-A8D5-E31B00000001}) in both Bootloader and User App.
 *
 * Double-click -> Native GUI (drag-and-drop .bin, multi-slot manager, MSC)
 * Command-line -> --info | --slots | --flash <bin> [--slot N] [--run]
 *                 --select N | --erase N | --run [N] | --loader | --msc usb|app
 * ========================================================================== */
#define WIN32_LEAN_AND_MEAN
#define _WIN32_WINNT 0x0601
#include <windows.h>
#include <setupapi.h>
#include <winusb.h>
#include <commctrl.h>
#include <commdlg.h>
#include <shellapi.h>
#include <dbt.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <wchar.h>

/* ---------------- Protocol Constants (matches s31_iap_proto.h) ---------------- */
#define S31_MAGIC0          'S'
#define S31_MAGIC1          '3'
#define S31_HDR_SIZE        16u
#define S31_MAX_PAYLOAD     4096u
#define S31_MAX_FRAME       (S31_HDR_SIZE + S31_MAX_PAYLOAD)
#define S31_EP_OUT          0x01u
#define S31_EP_IN           0x81u

enum {
    OP_INFO        = 0x01,
    OP_SLOT_LIST   = 0x02,
    OP_BEGIN       = 0x03,
    OP_WRITE       = 0x04,
    OP_COMMIT      = 0x05,
    OP_SELECT_SLOT = 0x06,
    OP_ERASE_SLOT  = 0x07,
    OP_RUN         = 0x08,
    OP_LOADER      = 0x09,
    OP_ECHO        = 0x0A,
    OP_CONFIG      = 0x0B,
    OP_TF_LIST     = 0x10,
    OP_TF_FLASH    = 0x11,
    OP_MSC_CTRL    = 0x12,
};

#define SLOT_FLAG_VALID    (1u << 0)
#define SLOT_FLAG_BOOT     (1u << 1)
#define SLOT_FLAG_RUNNING  (1u << 2)
#define SLOT_FLAG_PENDING  (1u << 3)
#define SLOT_FLAG_ABORTED  (1u << 4)
#define SLOT_FLAG_FACTORY  (1u << 5)

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic[2];
    uint8_t  op;
    uint8_t  seq;
    uint32_t arg0;
    uint32_t arg1;
    uint16_t len;
    uint16_t hdr_flags;
} S31Hdr;

typedef struct {
    uint8_t  proto_ver;
    uint8_t  run_mode;
    uint8_t  active_slot;
    uint8_t  running_slot;
    uint8_t  slot_count;
    uint8_t  sd_present;
    uint8_t  msc_mounted;
    uint8_t  double_plug_en;
    uint32_t fw_version;
    uint32_t flash_size;
    uint32_t psram_size;
    uint32_t rx_received;
    uint32_t rx_total;
    uint8_t  updating_slot;
    uint8_t  reserved[3];
    char     chip_name[16];
    char     app_name[32];
    char     app_ver[32];
} S31Info;

typedef struct {
    uint8_t  slot_id;
    uint8_t  subtype;
    uint16_t flags;
    uint32_t offset;
    uint32_t size;
    uint32_t ota_state;
    char     label[16];
    char     project_name[32];
    char     version[32];
    char     date_time[24];
    uint8_t  sha256_prefix[8];
} S31SlotInfo;

typedef struct {
    uint32_t crc32;
    uint8_t  sha256[32];
    uint8_t  has_sha256;
    uint8_t  reserved[3];
} S31BeginReq;

typedef struct {
    uint32_t size;
    char     name[60];
} S31TfEntry;
#pragma pack(pop)

typedef char s31_hdr_check[(sizeof(S31Hdr) == 16) ? 1 : -1];
typedef char s31_slot_check[(sizeof(S31SlotInfo) == 128) ? 1 : -1];

/* {7E2A91B4-4F62-4C31-A8D5-E31B00000001} */
static const GUID GUID_S31_WINUSB = {
    0x7e2a91b4, 0x4f62, 0x4c31, {0xa8, 0xd5, 0xe3, 0x1b, 0x00, 0x00, 0x00, 0x01}
};

static const char *status_name(uint32_t st)
{
    static const char *const k[] = {
        "OK", "BAD_REQUEST", "RANGE", "STATE", "FLASH", "CRC", "INVALID_IMAGE",
        "NO_SLOT", "PROTECTED", "LOADER_ONLY", "NO_SD", "IO_ERROR", "BUSY", "UNSUPPORTED"
    };
    return (st < sizeof(k) / sizeof(k[0])) ? k[st] : "ERR";
}

/* ---------------- CRC32 & Compact SHA-256 ---------------- */
static uint32_t calc_crc32(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (unsigned k = 0; k < 8; k++) c = (c >> 1) ^ ((0u - (c & 1u)) & 0xEDB88320u);
    }
    return ~c;
}

static uint32_t rotr32(uint32_t x, unsigned n) { return (x >> n) | (x << (32u - n)); }

static void calc_sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    static const uint32_t k[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
    };
    uint32_t h[8] = {
        0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19
    };
    uint64_t total_bits = (uint64_t)len * 8ULL;
    size_t padded = ((len + 9u + 63u) / 64u) * 64u;
    uint8_t *buf = (uint8_t *)calloc(1, padded);
    if (!buf) { memset(out, 0, 32); return; }
    if (len) memcpy(buf, data, len);
    buf[len] = 0x80u;
    for (int i = 0; i < 8; i++) buf[padded - 1 - i] = (uint8_t)(total_bits >> (i * 8));

    for (size_t off = 0; off < padded; off += 64u) {
        uint32_t w[64];
        for (int i = 0; i < 16; i++) {
            const uint8_t *p = buf + off + i * 4;
            w[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
        }
        for (int i = 16; i < 64; i++) {
            uint32_t s0 = rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
            uint32_t s1 = rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a=h[0], b=h[1], c=h[2], d=h[3], e=h[4], f=h[5], g=h[6], hh=h[7];
        for (int i = 0; i < 64; i++) {
            uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = hh + S1 + ch + k[i] + w[i];
            uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        h[0]+=a; h[1]+=b; h[2]+=c; h[3]+=d; h[4]+=e; h[5]+=f; h[6]+=g; h[7]+=hh;
    }
    free(buf);
    for (int i = 0; i < 8; i++) {
        out[i*4+0] = (uint8_t)(h[i] >> 24);
        out[i*4+1] = (uint8_t)(h[i] >> 16);
        out[i*4+2] = (uint8_t)(h[i] >> 8);
        out[i*4+3] = (uint8_t)(h[i]);
    }
}

/* ---------------- WinUSB Device Layer ---------------- */
typedef struct {
    HANDLE                  hFile;
    WINUSB_INTERFACE_HANDLE hUsb;
    uint8_t                 seq;
} UsbDev;

static void usb_close(UsbDev *d)
{
    if (d->hUsb) { WinUsb_Free(d->hUsb); d->hUsb = NULL; }
    if (d->hFile && d->hFile != INVALID_HANDLE_VALUE) { CloseHandle(d->hFile); d->hFile = INVALID_HANDLE_VALUE; }
}

static bool usb_open(UsbDev *d, ULONG timeout_ms)
{
    memset(d, 0, sizeof(*d));
    d->hFile = INVALID_HANDLE_VALUE;
    d->seq = 1;

    HDEVINFO hi = SetupDiGetClassDevsW(&GUID_S31_WINUSB, NULL, NULL, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (hi == INVALID_HANDLE_VALUE) return false;

    SP_DEVICE_INTERFACE_DATA did;
    did.cbSize = sizeof(did);
    bool ok = false;
    if (SetupDiEnumDeviceInterfaces(hi, NULL, &GUID_S31_WINUSB, 0, &did)) {
        DWORD req = 0;
        SetupDiGetDeviceInterfaceDetailW(hi, &did, NULL, 0, &req, NULL);
        if (req > sizeof(DWORD)) {
            SP_DEVICE_INTERFACE_DETAIL_DATA_W *det = (SP_DEVICE_INTERFACE_DETAIL_DATA_W *)calloc(1, req);
            if (det) {
                det->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
                if (SetupDiGetDeviceInterfaceDetailW(hi, &did, det, req, NULL, NULL)) {
                    HANDLE hf = CreateFileW(det->DevicePath, GENERIC_READ | GENERIC_WRITE,
                                            FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                                            OPEN_EXISTING, FILE_FLAG_OVERLAPPED, NULL);
                    if (hf != INVALID_HANDLE_VALUE) {
                        WINUSB_INTERFACE_HANDLE hu = NULL;
                        if (WinUsb_Initialize(hf, &hu)) {
                            WinUsb_SetPipePolicy(hu, S31_EP_OUT, PIPE_TRANSFER_TIMEOUT, sizeof(timeout_ms), &timeout_ms);
                            WinUsb_SetPipePolicy(hu, S31_EP_IN, PIPE_TRANSFER_TIMEOUT, sizeof(timeout_ms), &timeout_ms);
                            d->hFile = hf;
                            d->hUsb = hu;
                            ok = true;
                        } else {
                            CloseHandle(hf);
                        }
                    }
                }
                free(det);
            }
        }
    }
    SetupDiDestroyDeviceInfoList(hi);
    return ok;
}

static bool usb_read_exact(UsbDev *d, uint8_t *dst, ULONG len)
{
    ULONG got = 0;
    while (got < len) {
        ULONG n = 0;
        if (!WinUsb_ReadPipe(d->hUsb, S31_EP_IN, dst + got, len - got, &n, NULL) || n == 0) {
            return false;
        }
        got += n;
    }
    return true;
}

static bool usb_xfer(UsbDev *d, uint8_t op, uint32_t arg0, uint32_t arg1,
                     const void *tx_payload, uint16_t tx_len,
                     uint32_t *out_status, uint32_t *out_arg1,
                     void *rx_payload, uint16_t rx_cap, uint16_t *out_rx_len)
{
    uint8_t pkt[S31_MAX_FRAME];
    if (tx_len > S31_MAX_PAYLOAD) return false;
    uint8_t seq = d->seq++;
    S31Hdr hdr = { { S31_MAGIC0, S31_MAGIC1 }, op, seq, arg0, arg1, tx_len, 0 };
    memcpy(pkt, &hdr, sizeof(hdr));
    if (tx_len && tx_payload) memcpy(pkt + S31_HDR_SIZE, tx_payload, tx_len);

    ULONG written = 0;
    if (!WinUsb_WritePipe(d->hUsb, S31_EP_OUT, pkt, (ULONG)(S31_HDR_SIZE + tx_len), &written, NULL) ||
        written != (ULONG)(S31_HDR_SIZE + tx_len)) {
        return false;
    }

    S31Hdr rh;
    if (!usb_read_exact(d, (uint8_t *)&rh, sizeof(rh))) return false;
    if (rh.magic[0] != S31_MAGIC0 || rh.magic[1] != S31_MAGIC1 || rh.op != (uint8_t)(op | 0x80u) || rh.seq != seq) {
        return false;
    }
    if (rh.len > S31_MAX_PAYLOAD) return false;
    uint8_t rbuf[S31_MAX_PAYLOAD];
    if (rh.len > 0 && !usb_read_exact(d, rbuf, rh.len)) return false;

    if (out_status) *out_status = rh.arg0;
    if (out_arg1) *out_arg1 = rh.arg1;
    if (out_rx_len) *out_rx_len = rh.len;
    if (rx_payload && rh.len > 0) {
        uint16_t cp = (rh.len < rx_cap) ? rh.len : rx_cap;
        memcpy(rx_payload, rbuf, cp);
    }
    return true;
}

static bool wait_for_iap_mode(DWORD timeout_ms)
{
    DWORD start = GetTickCount();
    while (GetTickCount() - start < timeout_ms) {
        UsbDev d;
        if (usb_open(&d, 2000)) {
            S31Info info;
            uint32_t st = 1;
            uint16_t rl = 0;
            bool ok = usb_xfer(&d, OP_INFO, 0, 0, NULL, 0, &st, NULL, &info, sizeof(info), &rl);
            usb_close(&d);
            if (ok && st == 0 && rl >= sizeof(S31Info) && info.run_mode == 1) {
                return true;
            }
        }
        Sleep(250);
    }
    return false;
}

typedef void (*ProgressFn)(int pct, const char *msg, void *ctx);

static bool flash_bin_file(const wchar_t *path, uint8_t slot_id, bool set_boot, bool run_after,
                           ProgressFn cb, void *ctx, char *err_buf, size_t err_cap)
{
    HANDLE hf = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, 0, NULL);
    if (hf == INVALID_HANDLE_VALUE) {
        snprintf(err_buf, err_cap, "Cannot open firmware file");
        return false;
    }
    LARGE_INTEGER fsz;
    if (!GetFileSizeEx(hf, &fsz) || fsz.QuadPart < 64 || fsz.QuadPart > 0x400000) {
        CloseHandle(hf);
        snprintf(err_buf, err_cap, "Invalid firmware file size");
        return false;
    }
    uint32_t total = (uint32_t)fsz.QuadPart;
    uint8_t *img = (uint8_t *)malloc(total);
    if (!img) {
        CloseHandle(hf);
        snprintf(err_buf, err_cap, "Out of memory");
        return false;
    }
    DWORD rd = 0;
    BOOL okr = ReadFile(hf, img, total, &rd, NULL);
    CloseHandle(hf);
    if (!okr || rd != total) {
        free(img);
        snprintf(err_buf, err_cap, "Failed reading firmware file");
        return false;
    }

    uint32_t crc = calc_crc32(img, total);
    uint8_t sha[32];
    calc_sha256(img, total, sha);

    /* Ensure device is in Factory IAP mode (auto-switch from User App if needed) */
    UsbDev d;
    if (!usb_open(&d, 4000)) {
        free(img);
        snprintf(err_buf, err_cap, "No ESP32-S31 device found");
        return false;
    }
    S31Info info;
    uint32_t st = 1;
    uint16_t rl = 0;
    if (usb_xfer(&d, OP_INFO, 0, 0, NULL, 0, &st, NULL, &info, sizeof(info), &rl) && st == 0 && info.run_mode != 1) {
        if (cb) cb(0, "Switching device from USER_APP to FACTORY_IAP...", ctx);
        usb_xfer(&d, OP_LOADER, 0, 0, NULL, 0, &st, NULL, NULL, 0, NULL);
        usb_close(&d);
        if (!wait_for_iap_mode(10000)) {
            free(img);
            snprintf(err_buf, err_cap, "Timed out waiting for FACTORY_IAP mode");
            return false;
        }
        if (!usb_open(&d, 15000)) {
            free(img);
            snprintf(err_buf, err_cap, "Failed to reconnect to FACTORY_IAP");
            return false;
        }
    } else {
        ULONG to = 15000;
        WinUsb_SetPipePolicy(d.hUsb, S31_EP_OUT, PIPE_TRANSFER_TIMEOUT, sizeof(to), &to);
        WinUsb_SetPipePolicy(d.hUsb, S31_EP_IN, PIPE_TRANSFER_TIMEOUT, sizeof(to), &to);
    }

    S31BeginReq br;
    memset(&br, 0, sizeof(br));
    br.crc32 = crc;
    memcpy(br.sha256, sha, 32);
    br.has_sha256 = 1;

    if (cb) cb(1, "Erasing target OTA slot...", ctx);
    if (!usb_xfer(&d, OP_BEGIN, slot_id, total, &br, sizeof(br), &st, NULL, NULL, 0, NULL) || st != 0) {
        snprintf(err_buf, err_cap, "OP_BEGIN failed: %s", status_name(st));
        usb_close(&d);
        free(img);
        return false;
    }

    DWORD t0 = GetTickCount();
    uint32_t off = 0;
    while (off < total) {
        uint16_t chunk = (uint16_t)((total - off > S31_MAX_PAYLOAD) ? S31_MAX_PAYLOAD : (total - off));
        uint32_t recvd = 0;
        if (!usb_xfer(&d, OP_WRITE, off, 0, img + off, chunk, &st, &recvd, NULL, 0, NULL) || st != 0) {
            snprintf(err_buf, err_cap, "OP_WRITE @ 0x%X failed: %s", off, status_name(st));
            usb_close(&d);
            free(img);
            return false;
        }
        off = recvd;
        if (cb) {
            int pct = (int)(((uint64_t)off * 98ULL) / total);
            cb(pct, NULL, ctx);
        }
    }

    if (cb) cb(99, "Verifying CRC32 + SHA256 + ESP-IDF image...", ctx);
    uint32_t active = 0;
    if (!usb_xfer(&d, OP_COMMIT, set_boot ? 1u : 0u, 0, NULL, 0, &st, &active, NULL, 0, NULL) || st != 0) {
        snprintf(err_buf, err_cap, "OP_COMMIT failed: %s", status_name(st));
        usb_close(&d);
        free(img);
        return false;
    }

    double sec = (double)(GetTickCount() - t0) / 1000.0;
    if (sec < 0.001) sec = 0.001;
    char done_msg[128];
    snprintf(done_msg, sizeof(done_msg), "Flashed %u B to ota_%u in %.2fs (%.1f KB/s), CRC=0x%08X",
             total, (unsigned)slot_id, sec, ((double)total / 1024.0) / sec, crc);
    if (cb) cb(100, done_msg, ctx);

    if (run_after) {
        usb_xfer(&d, OP_RUN, slot_id, 0, NULL, 0, &st, NULL, NULL, 0, NULL);
    }
    usb_close(&d);
    free(img);
    return true;
}

/* ---------------- CLI Mode ---------------- */
static void cli_progress(int pct, const char *msg, void *ctx)
{
    (void)ctx;
    if (msg) {
        printf("\n%s\n", msg);
    } else {
        printf("\rProgress: %3d%%", pct);
        fflush(stdout);
    }
}

static int run_cli(int argc, wchar_t **argv)
{
    if (AttachConsole(ATTACH_PARENT_PROCESS) || AllocConsole()) {
        FILE *fp = NULL;
        freopen_s(&fp, "CONOUT$", "w", stdout);
        freopen_s(&fp, "CONOUT$", "w", stderr);
    }

    const wchar_t *cmd = argv[1];
    if (wcscmp(cmd, L"--info") == 0) {
        UsbDev d;
        if (!usb_open(&d, 3000)) { printf("No ESP32-S31 device found.\n"); return 1; }
        S31Info info; uint32_t st = 1; uint16_t rl = 0;
        if (!usb_xfer(&d, OP_INFO, 0, 0, NULL, 0, &st, NULL, &info, sizeof(info), &rl) || st != 0) {
            usb_close(&d); printf("OP_INFO failed (%s)\n", status_name(st)); return 1;
        }
        usb_close(&d);
        printf("Chip: %s | Mode: %s | App: %s %s\n",
               info.chip_name, info.run_mode == 1 ? "FACTORY_IAP" : "USER_APP", info.app_name, info.app_ver);
        printf("Flash: %u MB | PSRAM: %u MB | Slots: %u | ActiveBoot: %u | TF: %s | MSC: %s\n",
               info.flash_size / (1024u * 1024u), info.psram_size / (1024u * 1024u),
               info.slot_count, info.active_slot,
               info.sd_present ? "present" : "absent",
               info.msc_mounted ? "USB" : "MCU");
        return 0;
    }
    if (wcscmp(cmd, L"--slots") == 0) {
        UsbDev d;
        if (!usb_open(&d, 3000)) { printf("No ESP32-S31 device found.\n"); return 1; }
        S31SlotInfo slots[8]; uint32_t st = 1, cnt = 0; uint16_t rl = 0;
        if (!usb_xfer(&d, OP_SLOT_LIST, 0, 0, NULL, 0, &st, &cnt, slots, sizeof(slots), &rl) || st != 0) {
            usb_close(&d); printf("OP_SLOT_LIST failed (%s)\n", status_name(st)); return 1;
        }
        usb_close(&d);
        size_t n = rl / sizeof(S31SlotInfo);
        for (size_t i = 0; i < n; i++) {
            const S31SlotInfo *s = &slots[i];
            printf("%-4s %-9s 0x%06X %4uKB %c%c%c%c %s %s\n",
                   (s->flags & SLOT_FLAG_FACTORY) ? "FAC" : (s->slot_id == 0 ? "0" : (s->slot_id == 1 ? "1" : "2")),
                   s->label, s->offset, s->size / 1024u,
                   (s->flags & SLOT_FLAG_VALID) ? 'V' : '-',
                   (s->flags & SLOT_FLAG_BOOT) ? 'B' : '-',
                   (s->flags & SLOT_FLAG_RUNNING) ? 'R' : '-',
                   (s->flags & SLOT_FLAG_PENDING) ? 'P' : '-',
                   s->project_name[0] ? s->project_name : "(empty)", s->version);
        }
        return 0;
    }
    if (wcscmp(cmd, L"--flash") == 0 && argc >= 3) {
        uint8_t slot = 0;
        bool run_after = false;
        bool set_boot = true;
        for (int i = 3; i < argc; i++) {
            if (wcscmp(argv[i], L"--slot") == 0 && i + 1 < argc) slot = (uint8_t)_wtoi(argv[++i]);
            else if (wcscmp(argv[i], L"--run") == 0) run_after = true;
            else if (wcscmp(argv[i], L"--no-set-boot") == 0) set_boot = false;
        }
        char err[160] = {0};
        if (!flash_bin_file(argv[2], slot, set_boot, run_after, cli_progress, NULL, err, sizeof(err))) {
            printf("\nERROR: %s\n", err);
            return 1;
        }
        return 0;
    }
    if (wcscmp(cmd, L"--loader") == 0 || wcscmp(cmd, L"--run") == 0 ||
        wcscmp(cmd, L"--select") == 0 || wcscmp(cmd, L"--erase") == 0 || wcscmp(cmd, L"--msc") == 0) {
        UsbDev d;
        if (!usb_open(&d, 10000)) { printf("No ESP32-S31 device found.\n"); return 1; }
        uint32_t st = 1, res = 0;
        bool ok = false;
        if (wcscmp(cmd, L"--loader") == 0) ok = usb_xfer(&d, OP_LOADER, 0, 0, NULL, 0, &st, &res, NULL, 0, NULL);
        else if (wcscmp(cmd, L"--run") == 0) ok = usb_xfer(&d, OP_RUN, (argc >= 3) ? (uint32_t)_wtoi(argv[2]) : 0xFFu, 0, NULL, 0, &st, &res, NULL, 0, NULL);
        else if (wcscmp(cmd, L"--select") == 0 && argc >= 3) ok = usb_xfer(&d, OP_SELECT_SLOT, (uint32_t)_wtoi(argv[2]), 0, NULL, 0, &st, &res, NULL, 0, NULL);
        else if (wcscmp(cmd, L"--erase") == 0 && argc >= 3) ok = usb_xfer(&d, OP_ERASE_SLOT, (uint32_t)_wtoi(argv[2]), 0, NULL, 0, &st, &res, NULL, 0, NULL);
        else if (wcscmp(cmd, L"--msc") == 0 && argc >= 3) ok = usb_xfer(&d, OP_MSC_CTRL, wcscmp(argv[2], L"usb") == 0 ? 1u : 0u, 0, NULL, 0, &st, &res, NULL, 0, NULL);
        usb_close(&d);
        printf("Result: %s (val=%u)\n", ok ? status_name(st) : "IO_FAIL", res);
        return (ok && st == 0) ? 0 : 1;
    }

    printf("Usage: ESP32S31_IAP_Tool.exe [--info | --slots | --flash <bin> [--slot N] [--run] | --select N | --erase N | --run [N] | --loader | --msc usb|app]\n");
    return 0;
}

/* ---------------- Native Windows GUI ---------------- */
enum {
    ID_LBL_STATUS = 101,
    ID_LST_SLOTS  = 102,
    ID_EDT_PATH   = 103,
    ID_BTN_BROWSE = 104,
    ID_CMB_SLOT   = 105,
    ID_PRG_FLASH  = 106,
    ID_BTN_FLASH  = 107,
    ID_BTN_FLASHR = 108,
    ID_BTN_SELECT = 109,
    ID_BTN_ERASE  = 110,
    ID_BTN_RUN    = 111,
    ID_BTN_LOADER = 112,
    ID_BTN_MSCUSB = 113,
    ID_BTN_MSCAPP = 114,
    ID_BTN_REFR   = 115,
    ID_EDT_LOG    = 116,
};

#define WM_APP_PROGRESS (WM_APP + 1)
#define WM_APP_DONE     (WM_APP + 2)

static HWND g_hwnd, g_status, g_slots, g_path, g_cmb, g_prog, g_log;
static HFONT g_font, g_mono;
static volatile LONG g_busy = 0;

static void gui_log(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    wchar_t wbuf[540];
    MultiByteToWideChar(CP_UTF8, 0, buf, -1, wbuf, 530);
    wcscat(wbuf, L"\r\n");
    int len = GetWindowTextLengthW(g_log);
    SendMessageW(g_log, EM_SETSEL, (WPARAM)len, (LPARAM)len);
    SendMessageW(g_log, EM_REPLACESEL, FALSE, (LPARAM)wbuf);
}

static void gui_refresh(void)
{
    if (InterlockedCompareExchange(&g_busy, 0, 0) != 0) return;

    SendMessageW(g_slots, LB_RESETCONTENT, 0, 0);
    UsbDev d;
    if (!usb_open(&d, 1500)) {
        SetWindowTextW(g_status, L"Status: Disconnected — Plug in ESP32-S31 USB Dongle (WinUSB driverless)");
        return;
    }

    S31Info info;
    uint32_t st = 1;
    uint16_t rl = 0;
    if (usb_xfer(&d, OP_INFO, 0, 0, NULL, 0, &st, NULL, &info, sizeof(info), &rl) && st == 0) {
        wchar_t banner[256];
        swprintf(banner, 256, L"Connected: %hs | Mode: %s | Flash %uMB / PSRAM %uMB | TF: %s | MSC: %s",
                 info.chip_name,
                 info.run_mode == 1 ? L"FACTORY_IAP" : L"USER_APP",
                 info.flash_size / (1024u * 1024u),
                 info.psram_size / (1024u * 1024u),
                 info.sd_present ? L"Ready" : L"None",
                 info.msc_mounted ? L"USB" : L"MCU");
        SetWindowTextW(g_status, banner);

        if (info.run_mode == 1) {
            S31SlotInfo list[8];
            uint32_t cnt = 0;
            if (usb_xfer(&d, OP_SLOT_LIST, 0, 0, NULL, 0, &st, &cnt, list, sizeof(list), &rl) && st == 0) {
                size_t n = rl / sizeof(S31SlotInfo);
                for (size_t i = 0; i < n; i++) {
                    const S31SlotInfo *s = &list[i];
                    wchar_t row[220];
                    swprintf(row, 220, L"[%-3s] %-8hs  0x%06X (%4u KB)  %c%c%c%c  %hs %hs",
                             (s->flags & SLOT_FLAG_FACTORY) ? L"FAC" : (s->slot_id == 0 ? L"0" : (s->slot_id == 1 ? L"1" : L"2")),
                             s->label, s->offset, s->size / 1024u,
                             (s->flags & SLOT_FLAG_VALID) ? L'V' : L'-',
                             (s->flags & SLOT_FLAG_BOOT) ? L'B' : L'-',
                             (s->flags & SLOT_FLAG_RUNNING) ? L'R' : L'-',
                             (s->flags & SLOT_FLAG_PENDING) ? L'P' : L'-',
                             s->project_name[0] ? s->project_name : "(empty)",
                             s->version);
                    SendMessageW(g_slots, LB_ADDSTRING, 0, (LPARAM)row);
                }
            }
        } else {
            wchar_t row[160];
            swprintf(row, 160, L"Running User App '%hs' (%hs) in ota_%u — click 'Enter IAP' to manage slots",
                     info.app_name, info.app_ver, info.running_slot);
            SendMessageW(g_slots, LB_ADDSTRING, 0, (LPARAM)row);
        }
    }
    usb_close(&d);
}

typedef struct {
    wchar_t path[MAX_PATH];
    uint8_t slot;
    bool    run_after;
} FlashJob;

static void gui_progress_cb(int pct, const char *msg, void *ctx)
{
    (void)ctx;
    char *copy = msg ? _strdup(msg) : NULL;
    PostMessageW(g_hwnd, WM_APP_PROGRESS, (WPARAM)pct, (LPARAM)copy);
}

static DWORD WINAPI flash_worker(LPVOID param)
{
    FlashJob *job = (FlashJob *)param;
    char err[160] = {0};
    bool ok = flash_bin_file(job->path, job->slot, true, job->run_after, gui_progress_cb, NULL, err, sizeof(err));
    PostMessageW(g_hwnd, WM_APP_DONE, ok ? 1 : 0, (LPARAM)(ok ? NULL : _strdup(err)));
    free(job);
    return 0;
}

static void start_flash_job(bool run_after)
{
    if (InterlockedCompareExchange(&g_busy, 1, 0) != 0) return;
    FlashJob *job = (FlashJob *)calloc(1, sizeof(FlashJob));
    GetWindowTextW(g_path, job->path, MAX_PATH);
    if (!job->path[0]) {
        free(job);
        InterlockedExchange(&g_busy, 0);
        MessageBoxW(g_hwnd, L"Please select or drag-and-drop an ESP-IDF .bin file first.", L"ESP32-S31 IAP Tool", MB_ICONINFORMATION);
        return;
    }
    job->slot = (uint8_t)SendMessageW(g_cmb, CB_GETCURSEL, 0, 0);
    job->run_after = run_after;
    SendMessageW(g_prog, PBM_SETPOS, 0, 0);
    gui_log("Starting USB HS flash -> ota_%u ...", (unsigned)job->slot);
    HANDLE ht = CreateThread(NULL, 0, flash_worker, job, 0, NULL);
    if (ht) CloseHandle(ht);
    else { free(job); InterlockedExchange(&g_busy, 0); }
}

static void quick_cmd(uint8_t op, uint32_t arg0, const char *label)
{
    if (InterlockedCompareExchange(&g_busy, 0, 0) != 0) return;
    UsbDev d;
    if (!usb_open(&d, 10000)) { gui_log("%s: device not connected", label); return; }
    uint32_t st = 1, res = 0;
    bool ok = usb_xfer(&d, op, arg0, 0, NULL, 0, &st, &res, NULL, 0, NULL);
    usb_close(&d);
    gui_log("%s -> %s (val=%u)", label, ok ? status_name(st) : "IO_FAIL", res);
    Sleep(200);
    gui_refresh();
}

static LRESULT CALLBACK wnd_proc(HWND hw, UINT msg, WPARAM wp, LPARAM lp)
{
    switch (msg) {
    case WM_CREATE: {
        g_font = CreateFontW(-14, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
        g_mono = CreateFontW(-13, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, FIXED_PITCH, L"Consolas");

        g_status = CreateWindowW(L"STATIC", L"Scanning...", WS_CHILD | WS_VISIBLE, 14, 12, 650, 22, hw, (HMENU)ID_LBL_STATUS, NULL, NULL);
        g_slots = CreateWindowExW(WS_EX_CLIENTEDGE, L"LISTBOX", NULL, WS_CHILD | WS_VISIBLE | WS_VSCROLL | LBS_NOINTEGRALHEIGHT,
                                  14, 40, 650, 108, hw, (HMENU)ID_LST_SLOTS, NULL, NULL);

        CreateWindowW(L"STATIC", L"Firmware (.bin) — Drag & Drop anywhere on window:", WS_CHILD | WS_VISIBLE, 14, 158, 380, 20, hw, NULL, NULL, NULL);
        g_path = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"", WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 14, 180, 446, 26, hw, (HMENU)ID_EDT_PATH, NULL, NULL);
        HWND bBrowse = CreateWindowW(L"BUTTON", L"Browse...", WS_CHILD | WS_VISIBLE, 468, 179, 86, 28, hw, (HMENU)ID_BTN_BROWSE, NULL, NULL);
        g_cmb = CreateWindowW(L"COMBOBOX", NULL, WS_CHILD | WS_VISIBLE | CBS_DROPDOWNLIST, 562, 180, 102, 120, hw, (HMENU)ID_CMB_SLOT, NULL, NULL);
        SendMessageW(g_cmb, CB_ADDSTRING, 0, (LPARAM)L"Slot ota_0");
        SendMessageW(g_cmb, CB_ADDSTRING, 0, (LPARAM)L"Slot ota_1");
        SendMessageW(g_cmb, CB_ADDSTRING, 0, (LPARAM)L"Slot ota_2");
        SendMessageW(g_cmb, CB_SETCURSEL, 0, 0);

        g_prog = CreateWindowW(PROGRESS_CLASSW, NULL, WS_CHILD | WS_VISIBLE | PBS_SMOOTH, 14, 216, 650, 18, hw, (HMENU)ID_PRG_FLASH, NULL, NULL);
        SendMessageW(g_prog, PBM_SETRANGE, 0, MAKELPARAM(0, 100));

        HWND b1 = CreateWindowW(L"BUTTON", L"Flash && Run", WS_CHILD | WS_VISIBLE | BS_DEFPUSHBUTTON, 14, 244, 106, 30, hw, (HMENU)ID_BTN_FLASHR, NULL, NULL);
        HWND b2 = CreateWindowW(L"BUTTON", L"Flash Only", WS_CHILD | WS_VISIBLE, 126, 244, 92, 30, hw, (HMENU)ID_BTN_FLASH, NULL, NULL);
        HWND b3 = CreateWindowW(L"BUTTON", L"Select Boot", WS_CHILD | WS_VISIBLE, 224, 244, 92, 30, hw, (HMENU)ID_BTN_SELECT, NULL, NULL);
        HWND b4 = CreateWindowW(L"BUTTON", L"Erase Slot", WS_CHILD | WS_VISIBLE, 322, 244, 86, 30, hw, (HMENU)ID_BTN_ERASE, NULL, NULL);
        HWND b5 = CreateWindowW(L"BUTTON", L"Run App", WS_CHILD | WS_VISIBLE, 414, 244, 80, 30, hw, (HMENU)ID_BTN_RUN, NULL, NULL);
        HWND b6 = CreateWindowW(L"BUTTON", L"Enter IAP", WS_CHILD | WS_VISIBLE, 500, 244, 80, 30, hw, (HMENU)ID_BTN_LOADER, NULL, NULL);
        HWND b7 = CreateWindowW(L"BUTTON", L"Refresh", WS_CHILD | WS_VISIBLE, 586, 244, 78, 30, hw, (HMENU)ID_BTN_REFR, NULL, NULL);

        HWND b8 = CreateWindowW(L"BUTTON", L"Mount MSC (PC U-Disk)", WS_CHILD | WS_VISIBLE, 14, 282, 168, 26, hw, (HMENU)ID_BTN_MSCUSB, NULL, NULL);
        HWND b9 = CreateWindowW(L"BUTTON", L"Unmount MSC (MCU Mode)", WS_CHILD | WS_VISIBLE, 190, 282, 178, 26, hw, (HMENU)ID_BTN_MSCAPP, NULL, NULL);

        g_log = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"", WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_READONLY | ES_AUTOVSCROLL,
                                14, 316, 650, 126, hw, (HMENU)ID_EDT_LOG, NULL, NULL);

        HWND ctrls[] = { g_status, g_path, bBrowse, g_cmb, b1, b2, b3, b4, b5, b6, b7, b8, b9 };
        for (size_t i = 0; i < sizeof(ctrls) / sizeof(ctrls[0]); i++) SendMessageW(ctrls[i], WM_SETFONT, (WPARAM)g_font, TRUE);
        SendMessageW(g_slots, WM_SETFONT, (WPARAM)g_mono, TRUE);
        SendMessageW(g_log, WM_SETFONT, (WPARAM)g_mono, TRUE);

        DragAcceptFiles(hw, TRUE);
        SetTimer(hw, 1, 1500, NULL);
        gui_log("ESP32-S31 USB IAP Tool v1.0 ready. Drop a .bin file or click Browse.");
        gui_refresh();
        return 0;
    }
    case WM_TIMER:
        gui_refresh();
        return 0;
    case WM_DEVICECHANGE:
        if (wp == DBT_DEVNODES_CHANGED) gui_refresh();
        return 0;
    case WM_DROPFILES: {
        wchar_t file[MAX_PATH] = {0};
        if (DragQueryFileW((HDROP)wp, 0, file, MAX_PATH)) {
            SetWindowTextW(g_path, file);
            gui_log("Selected firmware via drag-and-drop.");
        }
        DragFinish((HDROP)wp);
        return 0;
    }
    case WM_APP_PROGRESS: {
        SendMessageW(g_prog, PBM_SETPOS, wp, 0);
        if (lp) {
            gui_log("%s", (const char *)lp);
            free((void *)lp);
        }
        return 0;
    }
    case WM_APP_DONE: {
        InterlockedExchange(&g_busy, 0);
        if (!wp && lp) {
            gui_log("ERROR: %s", (const char *)lp);
            MessageBoxA(hw, (const char *)lp, "Flash Error", MB_ICONERROR);
            free((void *)lp);
        }
        gui_refresh();
        return 0;
    }
    case WM_COMMAND: {
        uint8_t slot = (uint8_t)SendMessageW(g_cmb, CB_GETCURSEL, 0, 0);
        switch (LOWORD(wp)) {
        case ID_BTN_BROWSE: {
            wchar_t file[MAX_PATH] = {0};
            OPENFILENAMEW ofn;
            memset(&ofn, 0, sizeof(ofn));
            ofn.lStructSize = sizeof(ofn);
            ofn.hwndOwner = hw;
            ofn.lpstrFilter = L"ESP-IDF Firmware (*.bin)\0*.bin\0All Files (*.*)\0*.*\0";
            ofn.lpstrFile = file;
            ofn.nMaxFile = MAX_PATH;
            ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
            if (GetOpenFileNameW(&ofn)) SetWindowTextW(g_path, file);
            break;
        }
        case ID_BTN_FLASHR: start_flash_job(true); break;
        case ID_BTN_FLASH:  start_flash_job(false); break;
        case ID_BTN_SELECT: quick_cmd(OP_SELECT_SLOT, slot, "Select boot slot"); break;
        case ID_BTN_ERASE:  quick_cmd(OP_ERASE_SLOT, slot, "Erase slot"); break;
        case ID_BTN_RUN:    quick_cmd(OP_RUN, slot, "Run user app"); break;
        case ID_BTN_LOADER: quick_cmd(OP_LOADER, 0, "Enter Factory IAP"); break;
        case ID_BTN_MSCUSB: quick_cmd(OP_MSC_CTRL, 1, "MSC -> USB Host"); break;
        case ID_BTN_MSCAPP: quick_cmd(OP_MSC_CTRL, 0, "MSC -> MCU App"); break;
        case ID_BTN_REFR:   gui_refresh(); break;
        }
        return 0;
    }
    case WM_DESTROY:
        KillTimer(hw, 1);
        DeleteObject(g_font);
        DeleteObject(g_mono);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hw, msg, wp, lp);
}

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE hPrev, LPWSTR lpCmd, int nShow)
{
    (void)hPrev; (void)lpCmd;
    int argc = 0;
    wchar_t **argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (argv && argc > 1) {
        int rc = run_cli(argc, argv);
        LocalFree(argv);
        return rc;
    }
    if (argv) LocalFree(argv);

    INITCOMMONCONTROLSEX icc = { sizeof(icc), ICC_PROGRESS_CLASS | ICC_STANDARD_CLASSES };
    InitCommonControlsEx(&icc);

    WNDCLASSEXW wc;
    memset(&wc, 0, sizeof(wc));
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursorW(NULL, IDC_ARROW);
    wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1);
    wc.lpszClassName = L"ESP32S31IAPToolWnd";
    RegisterClassExW(&wc);

    g_hwnd = CreateWindowExW(0, wc.lpszClassName, L"ESP32-S31 USB IAP & Firmware Manager v1.0",
                             WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX,
                             CW_USEDEFAULT, CW_USEDEFAULT, 694, 492, NULL, NULL, hInst, NULL);
    ShowWindow(g_hwnd, nShow);
    UpdateWindow(g_hwnd);

    MSG m;
    while (GetMessageW(&m, NULL, 0, 0)) {
        TranslateMessage(&m);
        DispatchMessageW(&m);
    }
    return (int)m.wParam;
}
