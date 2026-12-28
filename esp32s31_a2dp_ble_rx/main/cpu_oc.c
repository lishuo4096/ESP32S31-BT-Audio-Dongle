/*
 * ESP32-S31 Runtime CPLL Overclocking, Core Voltage (dbias),
 * Die Temperature Sensor & Dual-Core Stability Stress Utility.
 *
 * Clock tree isolation on ESP32-S31 (verified against ESP-IDF v6.1.1):
 *   - USB HS PHY / 48M  <- BBPLL 480 MHz (unaffected by CPLL)
 *   - BT / BLE Modem    <- BBPLL / XTAL  (unaffected by CPLL)
 *   - MSPI Flash (80M)  <- SPLL 480 MHz  (unaffected by CPLL)
 *   - MSPI PSRAM (200M) <- MPLL          (unaffected by CPLL)
 *   - SYSTIMER / Tick   <- XTAL 40 MHz   (unaffected by CPLL)
 *   - UART              <- REF_80M/XTAL  (unaffected by CPLL)
 *   - CPU / MEM / SYS / APB <- CPLL (fb_div / ref_div * 40 MHz)
 */

#include "cpu_oc.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "driver/temperature_sensor.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_private/regi2c_ctrl.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hal/clk_tree_ll.h"
#include "soc/lp_clkrst_struct.h"
#include "soc/pmu_reg.h"

static const char *TAG = "cpu_oc";

static temperature_sensor_handle_t s_tsens = NULL;
static portMUX_TYPE s_oc_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_target_mhz = 320u;
static uint32_t s_measured_mhz = 320u;
static volatile bool s_low_power = false;

typedef struct {
    uint32_t mhz;
    uint8_t  fb_div;
    uint8_t  ref_div;
} cpll_preset_t;

static const cpll_preset_t s_presets[] = {
    { 320u,  8u, 1u }, /* 40 *  8 / 1 = 320 MHz (stock) */
    { 340u, 17u, 2u }, /* 40 * 17 / 2 = 340 MHz (+6.25%) */
    { 360u,  9u, 1u }, /* 40 *  9 / 1 = 360 MHz (+12.5%) */
    { 380u, 19u, 2u }, /* 40 * 19 / 2 = 380 MHz (+18.75%) */
    { 400u, 10u, 1u }, /* 40 * 10 / 1 = 400 MHz (+25.0%) */
};

esp_err_t cpu_oc_init(void)
{
    s_target_mhz = clk_ll_cpll_get_freq_mhz(40u);
    if (s_target_mhz == 0u) {
        s_target_mhz = 320u;
    }

    if (s_tsens == NULL) {
        temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
        esp_err_t err = temperature_sensor_install(&cfg, &s_tsens);
        if (err != ESP_OK) {
            temperature_sensor_config_t cfg_fb = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
            err = temperature_sensor_install(&cfg_fb, &s_tsens);
        }
        if (err == ESP_OK && s_tsens != NULL) {
            err = temperature_sensor_enable(s_tsens);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "tsens enable failed: %s", esp_err_to_name(err));
                (void)temperature_sensor_uninstall(s_tsens);
                s_tsens = NULL;
            }
        } else {
            ESP_LOGW(TAG, "tsens install failed: %s", esp_err_to_name(err));
        }
    }

    float t = 0.0f;
    bool tok = cpu_oc_get_temp_c(&t);
    s_measured_mhz = cpu_oc_measure_mhz();
    ESP_LOGI(TAG, "CPU OC ready: CPLL=%lu MHz (meas=%lu MHz, fb=%u ref=%u) dbias=%u die=%.1f C",
             (unsigned long)s_target_mhz,
             (unsigned long)s_measured_mhz,
             (unsigned)HAL_FORCE_READ_U32_REG_FIELD(LP_CLKRST.cpll_div, cpll_fb_div),
             (unsigned)LP_CLKRST.cpll_div.cpll_ref_div,
             (unsigned)cpu_oc_get_dbias(),
             tok ? (double)t : -99.0);
    return ESP_OK;
}

uint32_t cpu_oc_get_freq_mhz(void)
{
    if (s_low_power) {
        return 40u;
    }
    const uint32_t f = clk_ll_cpll_get_freq_mhz(40u);
    return (f > 0u) ? f : s_target_mhz;
}

static void IRAM_ATTR set_low_power_iram(bool enable, uint32_t target_mhz)
{
    if (enable) {
        clk_ll_cpu_set_divider(1, 0, 0);
        clk_ll_mem_set_divider(1);
        clk_ll_sys_set_divider(1);
        clk_ll_apb_set_divider(1);
        clk_ll_cpu_set_src(SOC_CPU_CLK_SRC_XTAL);
        clk_ll_bus_update();
        esp_rom_set_cpu_ticks_per_us(40);
    } else {
        clk_ll_cpu_set_divider(1, 0, 0);
        clk_ll_mem_set_divider(2);
        clk_ll_sys_set_divider(3);
        clk_ll_apb_set_divider(2);
        clk_ll_cpu_set_src(SOC_CPU_CLK_SRC_CPLL);
        clk_ll_bus_update();
        esp_rom_set_cpu_ticks_per_us(target_mhz);
    }
}

void cpu_oc_set_low_power(bool enable)
{
    if (s_low_power == enable) {
        return;
    }
    portENTER_CRITICAL(&s_oc_mux);
    set_low_power_iram(enable, s_target_mhz);
    s_low_power = enable;
    portEXIT_CRITICAL(&s_oc_mux);
    ESP_LOGI(TAG, "USB No-SOF Low-Power Mode -> %s (%lu MHz)",
             enable ? "ENTER (XTAL)" : "EXIT (CPLL)",
             (unsigned long)(enable ? 40u : s_target_mhz));
}

bool cpu_oc_is_low_power(void)
{
    return s_low_power;
}

uint32_t cpu_oc_measure_mhz(void)
{
    /* Both RISC-V mcycle and XTAL-clocked esp_timer are free-running hardware
     * counters, so their ratio stays exact even with interrupts enabled.
     * NEVER mask interrupts here (USB OTGHS HS runs 125 us microframes!). */
    const int64_t t0 = esp_timer_get_time();
    const uint32_t c0 = esp_cpu_get_cycle_count();
    while ((esp_timer_get_time() - t0) < 2000) {
        __asm__ volatile ("nop");
    }
    const uint32_t c1 = esp_cpu_get_cycle_count();
    const int64_t dt = esp_timer_get_time() - t0;

    if (dt <= 0) {
        return cpu_oc_get_freq_mhz();
    }
    const uint32_t dc = c1 - c0;
    return (uint32_t)(((uint64_t)dc + (uint64_t)dt / 2ULL) / (uint64_t)dt);
}

uint8_t cpu_oc_get_dbias(void)
{
    return (uint8_t)GET_PERI_REG_BITS2(PMU_HP_ACTIVE_HP_REGULATOR0_REG,
                                       PMU_HP_ACTIVE_HP_REGULATOR_DBIAS_V,
                                       PMU_HP_ACTIVE_HP_REGULATOR_DBIAS_S);
}

esp_err_t cpu_oc_set_dbias(uint8_t dbias)
{
    if (dbias < 24u || dbias > 31u) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_oc_mux);
    SET_PERI_REG_BITS(PMU_HP_ACTIVE_HP_REGULATOR0_REG,
                      PMU_HP_ACTIVE_HP_REGULATOR_DBIAS_V,
                      dbias,
                      PMU_HP_ACTIVE_HP_REGULATOR_DBIAS_S);
    esp_rom_delay_us(20);
    portEXIT_CRITICAL(&s_oc_mux);
    return ESP_OK;
}

bool cpu_oc_get_temp_c(float *out_c)
{
    if (s_tsens == NULL || out_c == NULL) {
        return false;
    }
    float t = 0.0f;
    if (temperature_sensor_get_celsius(s_tsens, &t) == ESP_OK) {
        *out_c = t;
        return true;
    }
    return false;
}

static bool IRAM_ATTR switch_cpll_iram(uint8_t fb_div, uint8_t ref_div, uint32_t target_mhz)
{
    /* 1. Park CPU + bus glitchlessly on XTAL (40 MHz) while CPLL re-locks */
    clk_ll_cpu_set_divider(1, 0, 0);
    clk_ll_mem_set_divider(1);
    clk_ll_sys_set_divider(1);
    clk_ll_apb_set_divider(1);
    clk_ll_cpu_set_src(SOC_CPU_CLK_SRC_XTAL);
    clk_ll_bus_update();
    esp_rom_set_cpu_ticks_per_us(40);

    /* 2. Update digital CPLL divider & run hardware self-calibration */
    HAL_FORCE_MODIFY_U32_REG_FIELD(LP_CLKRST.cpll_div, cpll_fb_div, fb_div);
    LP_CLKRST.cpll_div.cpll_ref_div = ref_div;
    esp_rom_delay_us(5);

    clk_ll_cpll_calibration_start();
    bool locked = false;
    for (uint32_t i = 0; i < 3000u; i++) {
        if (clk_ll_cpll_calibration_is_done()) {
            locked = true;
            break;
        }
        esp_rom_delay_us(1);
    }
    esp_rom_delay_us(10);
    clk_ll_cpll_calibration_stop();

    if (!locked) {
        /* Safe fallback back to stock 320 MHz */
        HAL_FORCE_MODIFY_U32_REG_FIELD(LP_CLKRST.cpll_div, cpll_fb_div, 8u);
        LP_CLKRST.cpll_div.cpll_ref_div = 1u;
        esp_rom_delay_us(5);
        clk_ll_cpll_calibration_start();
        for (uint32_t i = 0; i < 3000u; i++) {
            if (clk_ll_cpll_calibration_is_done()) {
                break;
            }
            esp_rom_delay_us(1);
        }
        esp_rom_delay_us(10);
        clk_ll_cpll_calibration_stop();
        target_mhz = 320u;
    }

    /* 3. Switch CPU back to CPLL: CPU=1, MEM=/2, SYS=/3, APB=/6 */
    clk_ll_cpu_set_divider(1, 0, 0);
    clk_ll_mem_set_divider(2);
    clk_ll_sys_set_divider(3);
    clk_ll_apb_set_divider(2);
    clk_ll_cpu_set_src(SOC_CPU_CLK_SRC_CPLL);
    clk_ll_bus_update();
    esp_rom_set_cpu_ticks_per_us(target_mhz);

    return locked;
}

esp_err_t cpu_oc_set_freq_mhz(uint32_t target_mhz)
{
    const cpll_preset_t *p = NULL;
    for (size_t i = 0; i < sizeof(s_presets) / sizeof(s_presets[0]); i++) {
        if (s_presets[i].mhz == target_mhz) {
            p = &s_presets[i];
            break;
        }
    }
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    ANALOG_CLOCK_ENABLE();
    portENTER_CRITICAL(&s_oc_mux);
    const bool locked = switch_cpll_iram(p->fb_div, p->ref_div, p->mhz);
    portEXIT_CRITICAL(&s_oc_mux);
    ANALOG_CLOCK_DISABLE();

    if (!locked) {
        s_target_mhz = 320u;
        ESP_LOGE(TAG, "CPLL failed to lock at %lu MHz, restored 320 MHz", (unsigned long)target_mhz);
        return ESP_ERR_TIMEOUT;
    }

    s_target_mhz = p->mhz;
    s_measured_mhz = cpu_oc_measure_mhz();
    ESP_LOGI(TAG, "CPLL switched to %lu MHz (fb=%u ref=%u) -> measured=%lu MHz (MEM=%lu SYS=%lu APB=%lu)",
             (unsigned long)p->mhz, (unsigned)p->fb_div, (unsigned)p->ref_div,
             (unsigned long)s_measured_mhz,
             (unsigned long)(p->mhz / 2u),
             (unsigned long)(p->mhz / 3u),
             (unsigned long)(p->mhz / 6u));
    return ESP_OK;
}

void cpu_oc_get_info(cpu_oc_info_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->fb_div       = (uint8_t)HAL_FORCE_READ_U32_REG_FIELD(LP_CLKRST.cpll_div, cpll_fb_div);
    out->ref_div      = (uint8_t)LP_CLKRST.cpll_div.cpll_ref_div;
    out->cpll_reg_mhz = clk_ll_cpll_get_freq_mhz(40u);
    out->target_mhz   = out->cpll_reg_mhz ? out->cpll_reg_mhz : s_target_mhz;
    out->measured_mhz = s_measured_mhz ? s_measured_mhz : out->target_mhz;
    out->mem_mhz      = out->target_mhz / 2u;
    out->sys_mhz      = out->target_mhz / 3u;
    out->apb_mhz      = out->target_mhz / 6u;
    out->hp_dbias     = cpu_oc_get_dbias();
    out->temp_valid   = cpu_oc_get_temp_c(&out->temp_c);
}

/* Deterministic CPU + FPU + SRAM worker for dual-core overclock validation */
typedef struct {
    volatile bool     stop;
    uint32_t          seed;
    uint32_t          iters;
    uint32_t          errors;
    SemaphoreHandle_t done_sem;
} stress_worker_t;

static uint32_t stress_one_pass(uint32_t *buf, size_t words, uint32_t seed)
{
    uint32_t x = seed ^ 0xA5C35A3Cu;
    uint32_t crc = 0x811C9DC5u;
    for (size_t i = 0; i < words; i++) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        buf[i] = x;
        crc = (crc ^ x) * 16777619u;
    }

    /* Verify HP SRAM readback + integer MAC */
    uint32_t crc_rb = 0x811C9DC5u;
    for (size_t i = 0; i < words; i++) {
        crc_rb = (crc_rb ^ buf[i]) * 16777619u;
    }
    if (crc_rb != crc) {
        return 0xFFFFFFFFu;
    }

    /* Deterministic FPU biquad-like MAC chain */
    float a = 0.70710678f;
    float b = -0.35355339f;
    float c = 0.125f;
    for (int k = 0; k < 2048; k++) {
        float y = a * 0.9993f - b * 0.0374f + c * 0.0012f;
        float z = b * 0.9993f + a * 0.0374f;
        a = y;
        b = z;
        c = (float)((buf[k & (words - 1u)] & 0xFFu)) * 0.0001f - 0.0128f;
    }
    uint32_t fb = 0;
    memcpy(&fb, &a, sizeof(fb));
    return crc ^ fb;
}

static void stress_worker_task(void *arg)
{
    stress_worker_t *w = (stress_worker_t *)arg;
    const size_t words = 4096u; /* 16 KB internal HP SRAM per core */
    uint32_t *buf = heap_caps_malloc(words * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (buf == NULL) {
        w->errors++;
        xSemaphoreGive(w->done_sem);
        vTaskDelete(NULL);
        return;
    }

    const uint32_t golden = stress_one_pass(buf, words, w->seed);
    while (!w->stop) {
        const uint32_t got = stress_one_pass(buf, words, w->seed);
        if (got != golden || got == 0xFFFFFFFFu) {
            w->errors++;
        }
        w->iters++;
        /* Yield briefly every 4 passes so Idle/WDT/USB/BT remain responsive */
        if ((w->iters & 3u) == 0u) {
            vTaskDelay(1);
        }
    }

    free(buf);
    xSemaphoreGive(w->done_sem);
    vTaskDelete(NULL);
}

esp_err_t cpu_oc_run_stress(uint32_t seconds, cpu_oc_stress_result_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (seconds < 1u) seconds = 1u;
    if (seconds > 60u) seconds = 60u;

    memset(out, 0, sizeof(*out));
    float t0 = 0.0f;
    if (cpu_oc_get_temp_c(&t0)) {
        out->temp_start_c = t0;
        out->temp_peak_c = t0;
    }

    stress_worker_t w0 = { .stop = false, .seed = 0x13579BDFu, .done_sem = xSemaphoreCreateBinary() };
    stress_worker_t w1 = { .stop = false, .seed = 0x2468ACE0u, .done_sem = xSemaphoreCreateBinary() };
    if (!w0.done_sem || !w1.done_sem) {
        if (w0.done_sem) vSemaphoreDelete(w0.done_sem);
        if (w1.done_sem) vSemaphoreDelete(w1.done_sem);
        return ESP_ERR_NO_MEM;
    }

    const int64_t start_us = esp_timer_get_time();
    xTaskCreatePinnedToCore(stress_worker_task, "oc_st0", 4096, &w0, 2, NULL, 0);
    xTaskCreatePinnedToCore(stress_worker_task, "oc_st1", 4096, &w1, 2, NULL, 1);

    const uint32_t steps = seconds * 4u;
    for (uint32_t s = 0; s < steps; s++) {
        vTaskDelay(pdMS_TO_TICKS(250));
        float t = 0.0f;
        if (cpu_oc_get_temp_c(&t) && t > out->temp_peak_c) {
            out->temp_peak_c = t;
        }
    }

    w0.stop = true;
    w1.stop = true;
    xSemaphoreTake(w0.done_sem, pdMS_TO_TICKS(2000));
    xSemaphoreTake(w1.done_sem, pdMS_TO_TICKS(2000));
    vSemaphoreDelete(w0.done_sem);
    vSemaphoreDelete(w1.done_sem);

    out->duration_ms  = (uint32_t)((esp_timer_get_time() - start_us) / 1000LL);
    out->iterations   = w0.iters + w1.iters;
    out->errors       = w0.errors + w1.errors;
    out->measured_mhz = cpu_oc_measure_mhz();
    out->passed       = (out->errors == 0u && out->iterations > 0u);
    return ESP_OK;
}
