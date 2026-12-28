#include "tf_firmware.h"
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>
#include <sys/stat.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "wear_levelling.h"
#include "driver/sdmmc_host.h"
#include "esp_private/sd_host_private.h"
#include "hal/sdmmc_ll.h"
#include "soc/sdmmc_struct.h"
#include "soc/hp_sys_clkrst_struct.h"
#include "sdmmc_cmd.h"
#include "tinyusb_msc.h"
#include "slot_manager.h"

extern sd_host_slot_handle_t sdmmc_get_slot_handle(int slot_id);

static const char *TAG = "tf_fw";

static tinyusb_msc_storage_handle_t s_msc_hdl = NULL;
static sdmmc_card_t *s_sd_card = NULL;
static wl_handle_t s_wl_hdl = WL_INVALID_HANDLE;
static bool s_sd_present = false;
static bool s_usb_owner = false;

static void msc_event_cb(tinyusb_msc_storage_handle_t handle, tinyusb_msc_event_t *event, void *arg)
{
    (void)handle;
    (void)arg;
    if (!event) {
        return;
    }
    if (event->id == TINYUSB_MSC_EVENT_MOUNT_COMPLETE) {
        s_usb_owner = (event->mount_point == TINYUSB_MSC_STORAGE_MOUNT_USB);
        ESP_LOGI(TAG, "MSC storage owner changed -> %s", s_usb_owner ? "USB_HOST" : "MCU_APP");
    }
}

static esp_err_t probe_sdmmc_tier(int max_freq_khz, uint8_t width, sdmmc_card_t **out_card)
{
    /* Workaround ESP-IDF v6.1.1 ESP32-S31 bug: clear sticky reg_sdio_hs_mode before init */
    HP_SYS_CLKRST.sdio_host_ctrl0.reg_sdio_hs_mode = 0;

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = max_freq_khz;
    host.io_voltage = 3.3f;
    host.pwr_ctrl_handle = NULL;
    host.flags = (width == 1) ? SDMMC_HOST_FLAG_1BIT : (host.flags & ~SDMMC_HOST_FLAG_DDR);
    sdmmc_ll_switch_io_power_control_src(SDMMC_LL_IO_POWER_CONTROL_SRC_INTERNAL);

    sdmmc_slot_config_t slot_cfg = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_cfg.width = width;
    slot_cfg.clk = S31_SD_PIN_CLK;
    slot_cfg.cmd = S31_SD_PIN_CMD;
    slot_cfg.d0 = S31_SD_PIN_D0;
    slot_cfg.d1 = S31_SD_PIN_D1;
    slot_cfg.d2 = S31_SD_PIN_D2;
    slot_cfg.d3 = S31_SD_PIN_D3;
    slot_cfg.cd = SDMMC_SLOT_NO_CD;
    slot_cfg.wp = SDMMC_SLOT_NO_WP;
    /* Required when external R5~R9 10k pull-ups are unpopulated */
    slot_cfg.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_err_t err = sdmmc_host_init();
    if (err != ESP_OK) {
        return err;
    }
    err = sdmmc_host_init_slot(host.slot, &slot_cfg);
    if (err != ESP_OK) {
        sdmmc_host_deinit();
        return err;
    }

    /* Workaround ESP-IDF v6.1.1 sd_trans_sdmmc.c DMA ISR refill bug (default 4 desc = 16 KB) */
    {
        sd_host_slot_handle_t slot_hdl = sdmmc_get_slot_handle(host.slot);
        if (slot_hdl) {
            sd_host_sdmmc_slot_t *slot_ctx = __containerof(slot_hdl, sd_host_sdmmc_slot_t, drv);
            sd_host_sdmmc_ctlr_t *ctlr = slot_ctx->ctlr;
            if (ctlr && ctlr->dma_desc_num < 64) {
                sdmmc_desc_t *big_desc = heap_caps_calloc(64, sizeof(sdmmc_desc_t), SD_HOST_SDMMC_DMA_ALLOC_CAPS);
                if (big_desc) {
                    free(ctlr->dma_desc);
                    ctlr->dma_desc = big_desc;
                    ctlr->dma_desc_num = 64;
                }
            }
        }
    }

    sdmmc_card_t *card = calloc(1, sizeof(sdmmc_card_t));
    if (!card) {
        sdmmc_host_deinit();
        return ESP_ERR_NO_MEM;
    }

    err = sdmmc_card_init(&host, card);
    if (err != ESP_OK) {
        free(card);
        sdmmc_host_deinit();
        return err;
    }

    /* Maximize 24-bit HW data timeout (~419 ms @ 40 MHz) to tolerate aged/slow card ECC retries */
    sdmmc_ll_set_data_timeout(&SDMMC, 0xFFFFFFu);

    *out_card = card;
    return ESP_OK;
}

static esp_err_t probe_sdmmc_card(sdmmc_card_t **out_card)
{
    /* Default 3.3V tiered negotiation: HS 40 MHz 4-bit -> DS 20 MHz 4-bit -> DS 20 MHz 1-bit */
    static const struct { int freq_khz; uint8_t width; } k_tiers[] = {
        { SDMMC_FREQ_HIGHSPEED, 4 },
        { SDMMC_FREQ_DEFAULT,   4 },
        { SDMMC_FREQ_DEFAULT,   1 },
    };
    esp_err_t last_err = ESP_FAIL;
    for (size_t i = 0; i < sizeof(k_tiers) / sizeof(k_tiers[0]); i++) {
        last_err = probe_sdmmc_tier(k_tiers[i].freq_khz, k_tiers[i].width, out_card);
        if (last_err == ESP_OK) {
            return ESP_OK;
        }
    }
    return last_err;
}

esp_err_t tf_fw_init(void)
{
    const tinyusb_msc_driver_config_t drv_cfg = {
        .user_flags = {
            .auto_mount_off = 1, /* Explicit ownership switching to avoid FAT corruption */
        },
        .callback = &msc_event_cb,
        .callback_arg = NULL,
    };
    esp_err_t err = tinyusb_msc_install_driver(&drv_cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "tinyusb_msc_install_driver failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 1. Try 4-bit TF / MicroSD card first */
    if (probe_sdmmc_card(&s_sd_card) == ESP_OK) {
        s_sd_present = true;
        ESP_LOGI(TAG, "TF card detected: %s (%llu MB)",
                 s_sd_card->cid.name,
                 ((uint64_t)s_sd_card->csd.capacity * s_sd_card->csd.sector_size) / (1024ULL * 1024ULL));

        const tinyusb_msc_storage_config_t st_cfg = {
            .mount_point = TINYUSB_MSC_STORAGE_MOUNT_APP,
            .medium.card = s_sd_card,
            .fat_fs = {
                .base_path = S31_STORAGE_BASE_PATH,
                .do_not_format = true,
                .config = {
                    .max_files = 4,
                    .allocation_unit_size = 16 * 1024,
                },
            },
        };
        err = tinyusb_msc_new_storage_sdmmc(&st_cfg, &s_msc_hdl);
        if (err == ESP_OK) {
            s_usb_owner = false;
            return ESP_OK;
        }
        ESP_LOGW(TAG, "TF card FAT mount failed (%s); falling back to internal storage", esp_err_to_name(err));
        s_sd_present = false;
        free(s_sd_card);
        s_sd_card = NULL;
        sdmmc_host_deinit();
    } else {
        ESP_LOGI(TAG, "No TF card detected; using internal 'storage' FAT partition for MSC/fw");
    }

    /* 2. Fallback to internal 896 KB 'storage' FAT partition so MSC always stays healthy */
    const esp_partition_t *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                                           ESP_PARTITION_SUBTYPE_DATA_FAT,
                                                           "storage");
    if (!part) {
        ESP_LOGW(TAG, "No 'storage' FAT partition found");
        return ESP_ERR_NOT_FOUND;
    }
    err = wl_mount(part, &s_wl_hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "wl_mount failed: %s", esp_err_to_name(err));
        return err;
    }

    const tinyusb_msc_storage_config_t st_cfg = {
        .mount_point = TINYUSB_MSC_STORAGE_MOUNT_APP,
        .medium.wl_handle = s_wl_hdl,
        .fat_fs = {
            .base_path = S31_STORAGE_BASE_PATH,
            .do_not_format = false,
            .config = {
                .format_if_mount_failed = true,
                .max_files = 4,
                .allocation_unit_size = 4096,
            },
        },
    };
    err = tinyusb_msc_new_storage_spiflash(&st_cfg, &s_msc_hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_msc_new_storage_spiflash failed: %s", esp_err_to_name(err));
        return err;
    }
    s_usb_owner = false;
    return ESP_OK;
}

bool tf_fw_is_sd_present(void)
{
    return s_sd_present;
}

bool tf_fw_is_msc_usb_owner(void)
{
    return s_usb_owner;
}

const char *tf_fw_backend_name(void)
{
    if (!s_msc_hdl) {
        return "none";
    }
    return s_sd_present ? "sdmmc_4bit_3v3" : "internal_fat";
}

s31_iap_status_t tf_fw_set_msc_usb(bool to_usb)
{
    if (!s_msc_hdl) {
        return S31_ST_NO_SD;
    }
    tinyusb_msc_mount_point_t target = to_usb ? TINYUSB_MSC_STORAGE_MOUNT_USB : TINYUSB_MSC_STORAGE_MOUNT_APP;
    esp_err_t err = tinyusb_msc_set_storage_mount_point(s_msc_hdl, target);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_storage_mount_point(%d) failed: %s", (int)target, esp_err_to_name(err));
        return S31_ST_IO_ERROR;
    }
    s_usb_owner = to_usb;
    return S31_ST_OK;
}

static bool has_bin_ext(const char *name)
{
    size_t n = strlen(name);
    return (n > 4u && strcasecmp(name + n - 4u, ".bin") == 0);
}

static void scan_dir_bins(const char *dir_path,
                          const char *prefix,
                          s31_iap_tf_entry_t *entries,
                          size_t max_entries,
                          size_t *io_count)
{
    DIR *dir = opendir(dir_path);
    if (!dir) {
        return;
    }
    struct dirent *ent;
    while (*io_count < max_entries && (ent = readdir(dir)) != NULL) {
        if (ent->d_name[0] == '.' || !has_bin_ext(ent->d_name)) {
            continue;
        }
        char full[300];
        snprintf(full, sizeof(full), "%.32s/%.255s", dir_path, ent->d_name);
        struct stat st;
        if (stat(full, &st) == 0 && S_ISREG(st.st_mode)) {
            s31_iap_tf_entry_t *dst = &entries[(*io_count)++];
            memset(dst, 0, sizeof(*dst));
            dst->size = (uint32_t)st.st_size;
            if (prefix && prefix[0]) {
                snprintf(dst->name, sizeof(dst->name), "%.3s/%.55s", prefix, ent->d_name);
            } else {
                snprintf(dst->name, sizeof(dst->name), "%.59s", ent->d_name);
            }
        }
    }
    closedir(dir);
}

s31_iap_status_t tf_fw_list_bins(s31_iap_tf_entry_t *entries, size_t max_entries, size_t *out_count)
{
    if (!s_msc_hdl) {
        return S31_ST_NO_SD;
    }
    if (s_usb_owner) {
        return S31_ST_BUSY;
    }
    size_t count = 0;
    scan_dir_bins(S31_STORAGE_BASE_PATH "/fw", "fw", entries, max_entries, &count);
    scan_dir_bins(S31_STORAGE_BASE_PATH, "", entries, max_entries, &count);
    if (out_count) {
        *out_count = count;
    }
    return S31_ST_OK;
}

s31_iap_status_t tf_fw_flash_file(const char *filename, uint8_t slot_id, bool set_boot)
{
    if (!s_msc_hdl) {
        return S31_ST_NO_SD;
    }
    if (s_usb_owner) {
        return S31_ST_BUSY;
    }
    if (!filename || !filename[0] || strstr(filename, "..") != NULL) {
        return S31_ST_BAD_REQUEST;
    }

    char path[256];
    if (filename[0] == '/') {
        snprintf(path, sizeof(path), "%s%s", S31_STORAGE_BASE_PATH, filename);
    } else {
        snprintf(path, sizeof(path), "%s/%s", S31_STORAGE_BASE_PATH, filename);
    }

    struct stat st;
    if (stat(path, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 64) {
        /* Convenience retry under /fw/<filename> */
        snprintf(path, sizeof(path), "%s/fw/%s", S31_STORAGE_BASE_PATH, filename);
        if (stat(path, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 64) {
            return S31_ST_IO_ERROR;
        }
    }

    FILE *f = fopen(path, "rb");
    if (!f) {
        return S31_ST_IO_ERROR;
    }

    const size_t chunk_sz = 32768u;
    uint8_t *buf = heap_caps_malloc(chunk_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        buf = malloc(4096u);
    }
    if (!buf) {
        fclose(f);
        return S31_ST_IO_ERROR;
    }
    size_t use_chunk = heap_caps_get_allocated_size(buf) >= chunk_sz ? chunk_sz : 4096u;

    /* Pass 1: compute CRC32 to guard against card read glitches */
    uint32_t file_crc = 0;
    size_t n;
    while ((n = fread(buf, 1, use_chunk, f)) > 0) {
        file_crc = s31_iap_crc32_update(file_crc, buf, n);
    }
    rewind(f);

    s31_iap_status_t rc = slot_mgr_begin(slot_id, (uint32_t)st.st_size, file_crc, false, NULL);
    if (rc != S31_ST_OK) {
        free(buf);
        fclose(f);
        return rc;
    }

    uint32_t offset = 0;
    while ((n = fread(buf, 1, use_chunk, f)) > 0) {
        rc = slot_mgr_write(offset, buf, n, NULL);
        if (rc != S31_ST_OK) {
            free(buf);
            fclose(f);
            return rc;
        }
        offset += (uint32_t)n;
    }
    free(buf);
    fclose(f);

    return slot_mgr_commit(set_boot);
}
