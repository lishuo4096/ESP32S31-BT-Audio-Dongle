#include "cdc_console.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_flash.h"
#include "esp_psram.h"
#include "tinyusb_cdc_acm.h"
#include "tusb.h"
#include "slot_manager.h"
#include "tf_firmware.h"
#include "usb_composite.h"
#include "s31_iap_boot.h"
#include "s31_iap_proto.h"

static char s_line_buf[192];
static size_t s_line_len = 0;

void cdc_console_init(void)
{
    s_line_len = 0;
}

void cdc_console_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    size_t len = (size_t)n;
    if (len >= sizeof(buf)) {
        len = sizeof(buf) - 1u;
    }
    if (tud_cdc_n_connected(TINYUSB_CDC_ACM_0)) {
        tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, (const uint8_t *)buf, len);
        (void)tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0, pdMS_TO_TICKS(50));
    }
}

static void cmd_print_help(void)
{
    cdc_console_printf(
        "\r\n=== ESP32-S31 USB IAP Bootloader v%u.%u.%u ===\r\n"
        "Commands:\r\n"
        "  help                     Show this help\r\n"
        "  info                     Show chip/memory/storage status\r\n"
        "  slots                    List factory & ota_x slots\r\n"
        "  select <slot_id>         Set active boot slot (0..1)\r\n"
        "  erase <slot_id>          Erase user slot (0..1)\r\n"
        "  run [slot_id]            Reboot into target/active user app\r\n"
        "  tf list                  List .bin images in /fwstore\r\n"
        "  tf flash <file> <slot>   Flash .bin from storage to ota_<slot>\r\n"
        "  msc usb | msc app        Switch storage between PC U-disk and MCU\r\n"
        "  romdl                    Reboot into ESP32-S31 ROM USBHS Download Mode\r\n"
        "  reboot                   Reboot back into Factory IAP\r\n"
        "> ",
        S31_IAP_FW_VER_MAJOR, S31_IAP_FW_VER_MINOR, S31_IAP_FW_VER_PATCH);
}

static void cmd_info(void)
{
    uint32_t flash_sz = 0;
    (void)esp_flash_get_size(NULL, &flash_sz);
    uint32_t psram_sz = 0;
#if CONFIG_SPIRAM
    psram_sz = (uint32_t)esp_psram_get_size();
#endif
    cdc_console_printf(
        "Chip: ESP32-S31 | Flash: %u MB | PSRAM: %u MB\r\n"
        "Mode: FACTORY_IAP v%u.%u.%u | ActiveBootSlot: %d | UserSlots: %u\r\n"
        "Storage: %s | Owner: %s\r\n",
        (unsigned)(flash_sz / (1024u * 1024u)),
        (unsigned)(psram_sz / (1024u * 1024u)),
        S31_IAP_FW_VER_MAJOR, S31_IAP_FW_VER_MINOR, S31_IAP_FW_VER_PATCH,
        (slot_mgr_get_active_boot_slot() == 0xFFu) ? -1 : (int)slot_mgr_get_active_boot_slot(),
        (unsigned)slot_mgr_get_user_slot_count(),
        tf_fw_backend_name(),
        tf_fw_is_msc_usb_owner() ? "USB_MSC" : "MCU_APP");
}

static void cmd_slots(void)
{
    s31_iap_slot_info_t list[S31_IAP_MAX_SLOTS];
    size_t n = slot_mgr_list(list, S31_IAP_MAX_SLOTS);
    cdc_console_printf("ID   Label     Offset     Size       Flags  Project / Version\r\n");
    for (size_t i = 0; i < n; i++) {
        const s31_iap_slot_info_t *s = &list[i];
        char flg[8];
        snprintf(flg, sizeof(flg), "%c%c%c%c",
                 (s->flags & S31_SLOT_FLAG_VALID) ? 'V' : '-',
                 (s->flags & S31_SLOT_FLAG_BOOT) ? 'B' : '-',
                 (s->flags & S31_SLOT_FLAG_RUNNING) ? 'R' : '-',
                 (s->flags & S31_SLOT_FLAG_PENDING) ? 'P' : '-');
        cdc_console_printf("%-4s %-9s 0x%06" PRIx32 "  %4u KB   %-5s  %s %s\r\n",
                           (s->slot_id == 0xFEu) ? "FAC" : (s->slot_id == 0 ? "0" : (s->slot_id == 1 ? "1" : "2")),
                           s->label,
                           s->offset,
                           (unsigned)(s->size / 1024u),
                           flg,
                           s->project_name[0] ? s->project_name : "(empty)",
                           s->version);
    }
}

static void handle_line(char *line)
{
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        cdc_console_printf("> ");
        return;
    }

    char *argv[5] = {0};
    int argc = 0;
    char *tok = strtok(line, " \t");
    while (tok && argc < 5) {
        argv[argc++] = tok;
        tok = strtok(NULL, " \t");
    }

    if (strcmp(argv[0], "help") == 0 || strcmp(argv[0], "?") == 0) {
        cmd_print_help();
        return;
    } else if (strcmp(argv[0], "info") == 0) {
        cmd_info();
    } else if (strcmp(argv[0], "slots") == 0) {
        cmd_slots();
    } else if (strcmp(argv[0], "select") == 0 && argc >= 2) {
        uint8_t id = (uint8_t)atoi(argv[1]);
        s31_iap_status_t st = slot_mgr_select_boot(id);
        cdc_console_printf("select slot %u -> status=%d\r\n", (unsigned)id, (int)st);
    } else if (strcmp(argv[0], "erase") == 0 && argc >= 2) {
        uint8_t id = (uint8_t)atoi(argv[1]);
        s31_iap_status_t st = slot_mgr_erase_slot(id);
        cdc_console_printf("erase slot %u -> status=%d\r\n", (unsigned)id, (int)st);
    } else if (strcmp(argv[0], "run") == 0) {
        uint8_t id = (argc >= 2) ? (uint8_t)atoi(argv[1]) : slot_mgr_get_active_boot_slot();
        if (id == 0xFFu || !slot_mgr_is_slot_bootable(id)) {
            cdc_console_printf("ERR: slot %d is not bootable\r\n", (id == 0xFFu) ? -1 : (int)id);
        } else {
            cdc_console_printf("Booting ota_%u...\r\n", (unsigned)id);
            vTaskDelay(pdMS_TO_TICKS(80));
            usb_composite_deinit();
            vTaskDelay(pdMS_TO_TICKS(40));
            s31_iap_reboot_to_slot(id, false);
        }
    } else if (strcmp(argv[0], "tf") == 0 && argc >= 2) {
        if (strcmp(argv[1], "list") == 0) {
            s31_iap_tf_entry_t entries[16];
            size_t count = 0;
            s31_iap_status_t st = tf_fw_list_bins(entries, 16, &count);
            if (st != S31_ST_OK) {
                cdc_console_printf("tf list failed: status=%d (hint: run 'msc app' first)\r\n", (int)st);
            } else {
                cdc_console_printf("Found %u .bin file(s):\r\n", (unsigned)count);
                for (size_t i = 0; i < count; i++) {
                    cdc_console_printf("  %-40s %u bytes\r\n", entries[i].name, (unsigned)entries[i].size);
                }
            }
        } else if (strcmp(argv[1], "flash") == 0 && argc >= 4) {
            uint8_t id = (uint8_t)atoi(argv[3]);
            cdc_console_printf("Flashing '%s' -> ota_%u...\r\n", argv[2], (unsigned)id);
            s31_iap_status_t st = tf_fw_flash_file(argv[2], id, true);
            cdc_console_printf("tf flash result: status=%d\r\n", (int)st);
        } else {
            cdc_console_printf("Usage: tf list | tf flash <file> <slot>\r\n");
        }
    } else if (strcmp(argv[0], "msc") == 0 && argc >= 2) {
        bool to_usb = (strcmp(argv[1], "usb") == 0);
        s31_iap_status_t st = tf_fw_set_msc_usb(to_usb);
        cdc_console_printf("msc %s -> status=%d\r\n", to_usb ? "usb" : "app", (int)st);
    } else if (strcmp(argv[0], "romdl") == 0) {
        cdc_console_printf("Entering ESP32-S31 ROM USBHS Download Mode...\r\n");
        vTaskDelay(pdMS_TO_TICKS(80));
        usb_composite_deinit();
        vTaskDelay(pdMS_TO_TICKS(40));
        s31_iap_reboot_to_rom_download();
    } else if (strcmp(argv[0], "reboot") == 0) {
        cdc_console_printf("Rebooting into Factory IAP...\r\n");
        vTaskDelay(pdMS_TO_TICKS(80));
        usb_composite_deinit();
        vTaskDelay(pdMS_TO_TICKS(40));
        s31_iap_reboot_to_loader();
    } else {
        cdc_console_printf("Unknown command '%s'. Type 'help'.\r\n", argv[0]);
    }
    cdc_console_printf("> ");
}

void cdc_console_feed_rx(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        char ch = (char)data[i];
        if (ch == '\r' || ch == '\n') {
            if (s_line_len > 0) {
                cdc_console_printf("\r\n");
                s_line_buf[s_line_len] = '\0';
                handle_line(s_line_buf);
                s_line_len = 0;
            } else if (ch == '\r') {
                cdc_console_printf("\r\n> ");
            }
        } else if (ch == 0x08 || ch == 0x7F) {
            if (s_line_len > 0) {
                s_line_len--;
                cdc_console_printf("\b \b");
            }
        } else if (ch >= 0x20 && ch < 0x7F) {
            if (s_line_len + 1u < sizeof(s_line_buf)) {
                s_line_buf[s_line_len++] = ch;
                char echo[2] = { ch, '\0' };
                cdc_console_printf("%s", echo);
            }
        }
    }
}
