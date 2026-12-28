/*
 * RTC_NOINIT Panic Capture - wraps esp_panic_handler & panic_print_*
 * Preserves crash context across resets so USB CDC can read it out.
 */

#include "panic_capture.h"
#include <stdint.h>
#include <stddef.h>
#include <inttypes.h>
#include "esp_attr.h"
#include "esp_private/panic_internal.h"

#define PANIC_CAP_MAGIC   0x50414E49u
#define PANIC_CAP_TEXT_SZ 2048u
#define PANIC_CAP_REGS    40u

typedef struct {
    uint32_t magic;
    uint32_t count;
    uint32_t len;
    int32_t  core;
    uint32_t exc;
    uint32_t addr;
    uint32_t is_abort;
    uint32_t regs[PANIC_CAP_REGS];
    char     reason[64];
    char     desc[128];
    char     abort_msg[256];
    char     text[PANIC_CAP_TEXT_SZ];
} panic_cap_buf_t;

static RTC_NOINIT_ATTR panic_cap_buf_t s_pcap;

static IRAM_ATTR void pcap_putc(char c)
{
    if (s_pcap.magic != PANIC_CAP_MAGIC) {
        s_pcap.magic = PANIC_CAP_MAGIC;
        s_pcap.len = 0;
    }
    if (s_pcap.len + 1u < PANIC_CAP_TEXT_SZ) {
        s_pcap.text[s_pcap.len++] = c;
        s_pcap.text[s_pcap.len] = '\0';
    }
}

static IRAM_ATTR void pcap_puts(const char *s)
{
    if (!s) {
        return;
    }
    while (*s) {
        pcap_putc(*s++);
    }
}

static IRAM_ATTR void pcap_copy_str(char *dst, size_t dst_sz, const char *src)
{
    if (dst_sz == 0) {
        return;
    }
    size_t i = 0;
    if (src) {
        while (i + 1u < dst_sz && src[i] != '\0') {
            dst[i] = src[i];
            i++;
        }
    }
    dst[i] = '\0';
}

void __real_esp_panic_handler(panic_info_t *info);
void __real_panic_print_char(const char c);
void __real_panic_print_str(const char *str);
void __real_panic_print_hex(int h);
void __real_panic_print_dec(int d);

void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info)
{
    uint32_t prev_cnt = (s_pcap.magic == PANIC_CAP_MAGIC) ? s_pcap.count : 0u;
    s_pcap.magic = PANIC_CAP_MAGIC;
    s_pcap.count = prev_cnt + 1u;
    s_pcap.len = 0;
    s_pcap.text[0] = '\0';
    s_pcap.is_abort = g_panic_abort ? 1u : 0u;
    pcap_copy_str(s_pcap.abort_msg, sizeof(s_pcap.abort_msg), g_panic_abort_details);

    if (info) {
        s_pcap.core = info->core;
        s_pcap.exc = (uint32_t)info->exception;
        s_pcap.addr = (uint32_t)(uintptr_t)info->addr;
        pcap_copy_str(s_pcap.reason, sizeof(s_pcap.reason), info->reason);
        pcap_copy_str(s_pcap.desc, sizeof(s_pcap.desc), info->description);
        if (info->frame) {
            const uint32_t *w = (const uint32_t *)info->frame;
            for (uint32_t i = 0; i < PANIC_CAP_REGS; i++) {
                s_pcap.regs[i] = w[i];
            }
        }
    }
    __real_esp_panic_handler(info);
}

void IRAM_ATTR __wrap_panic_print_char(const char c)
{
    pcap_putc(c);
    __real_panic_print_char(c);
}

void IRAM_ATTR __wrap_panic_print_str(const char *str)
{
    pcap_puts(str);
    __real_panic_print_str(str);
}

void IRAM_ATTR __wrap_panic_print_hex(int h)
{
    uint32_t u = (uint32_t)h;
    for (int i = 0; i < 8; i++) {
        uint32_t nib = (u >> 28) & 0xFu;
        pcap_putc((char)(nib < 10u ? ('0' + nib) : ('a' + nib - 10u)));
        u <<= 4;
    }
    __real_panic_print_hex(h);
}

void IRAM_ATTR __wrap_panic_print_dec(int d)
{
    int n1 = d % 10;
    int n2 = d / 10;
    pcap_putc((n2 == 0) ? ' ' : (char)('0' + n2));
    pcap_putc((char)('0' + n1));
    __real_panic_print_dec(d);
}

bool panic_capture_has_data(void)
{
    return (s_pcap.magic == PANIC_CAP_MAGIC && s_pcap.count > 0u);
}

void panic_capture_clear(void)
{
    s_pcap.magic = 0;
    s_pcap.count = 0;
    s_pcap.len = 0;
    s_pcap.text[0] = '\0';
}

void panic_capture_dump(uac_print_fn pr)
{
    if (!pr) {
        return;
    }
    if (!panic_capture_has_data()) {
        pr("No panic log captured in RTC_NOINIT.\r\n");
        return;
    }
    pr("\r\n=== Captured RTC_NOINIT Panic Log (count=%" PRIu32 ") ===\r\n", s_pcap.count);
    pr("Core=%" PRId32 " Exc=%" PRIu32 " Addr=0x%08" PRIx32 " Abort=%" PRIu32 "\r\n",
       s_pcap.core, s_pcap.exc, s_pcap.addr, s_pcap.is_abort);
    if (s_pcap.reason[0]) {
        pr("Reason : %s\r\n", s_pcap.reason);
    }
    if (s_pcap.desc[0]) {
        pr("Desc   : %s\r\n", s_pcap.desc);
    }
    if (s_pcap.abort_msg[0]) {
        pr("Abort  : %s\r\n", s_pcap.abort_msg);
    }
    pr("Frame[0..7]  : %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 "\r\n",
       s_pcap.regs[0], s_pcap.regs[1], s_pcap.regs[2], s_pcap.regs[3],
       s_pcap.regs[4], s_pcap.regs[5], s_pcap.regs[6], s_pcap.regs[7]);
    if (s_pcap.len > 0u) {
        pr("--- Panic Console Text (%" PRIu32 " bytes) ---\r\n", s_pcap.len);
        uint32_t off = 0;
        while (off < s_pcap.len) {
            uint32_t n = s_pcap.len - off;
            if (n > 200u) {
                n = 200u;
            }
            pr("%.*s", (int)n, s_pcap.text + off);
            off += n;
        }
        pr("\r\n--- End Panic Log ---\r\n");
    }
}
