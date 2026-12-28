#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t target_mhz;      /* Nominal CPLL/CPU target frequency (MHz) */
    uint32_t cpll_reg_mhz;    /* Computed from LP_CLKRST.cpll_div (40 * fb / ref) */
    uint32_t measured_mhz;    /* Hardware measured via mcycle / XTAL esp_timer */
    uint32_t mem_mhz;         /* HP SRAM / Cache bus clock */
    uint32_t sys_mhz;         /* HP SYS clock */
    uint32_t apb_mhz;         /* HP APB clock */
    uint8_t  fb_div;          /* LP_CLKRST.cpll_div.cpll_fb_div */
    uint8_t  ref_div;         /* LP_CLKRST.cpll_div.cpll_ref_div */
    uint8_t  hp_dbias;        /* PMU_HP_ACTIVE_HP_REGULATOR_DBIAS (0..31) */
    bool     temp_valid;
    float    temp_c;          /* Internal die temperature (Celsius) */
} cpu_oc_info_t;

typedef struct {
    bool     passed;
    uint32_t duration_ms;
    uint32_t iterations;
    uint32_t errors;
    uint32_t measured_mhz;
    float    temp_start_c;
    float    temp_peak_c;
} cpu_oc_stress_result_t;

/* Initialize internal temperature sensor and capture stock clock/dbias state. */
esp_err_t cpu_oc_init(void);

/* Dynamically switch CPLL/CPU clock (supports 320, 340, 360, 380, 400 MHz).
 * Automatically falls back to 320 MHz if CPLL calibration fails to lock. */
esp_err_t cpu_oc_set_freq_mhz(uint32_t target_mhz);

/* Glitchlessly park CPU/MEM/SYS/APB on XTAL 40 MHz during USB Suspend (no SOF),
 * or restore the active CPLL clock (360 MHz) immediately on USB Resume/Mount. */
void cpu_oc_set_low_power(bool enable);
bool cpu_oc_is_low_power(void);

/* Read current nominal CPU frequency in MHz from hardware CPLL divider. */
uint32_t cpu_oc_get_freq_mhz(void);

/* Measure actual physical CPU clock (MHz) using RISC-V mcycle vs XTAL esp_timer. */
uint32_t cpu_oc_measure_mhz(void);

/* Read/set PMU HP Active LDO dbias (24..31; stock default = 28). */
uint8_t cpu_oc_get_dbias(void);
esp_err_t cpu_oc_set_dbias(uint8_t dbias);

/* Read internal die temperature in Celsius. */
bool cpu_oc_get_temp_c(float *out_c);

/* Gather full clock, voltage & temperature snapshot. */
void cpu_oc_get_info(cpu_oc_info_t *out);

/* Run dual-core CPU + FPU + 64KB HP SRAM deterministic integrity stress test. */
esp_err_t cpu_oc_run_stress(uint32_t seconds, cpu_oc_stress_result_t *out);

#ifdef __cplusplus
}
#endif
