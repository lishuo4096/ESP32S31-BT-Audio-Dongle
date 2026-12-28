/*
 * Dual-Core Real-Time CPU Load Profiler (On-Demand FreeRTOS Run-Time Stats)
 *
 * IMPORTANT: No background periodic task! uxTaskGetSystemState() suspends the
 * SMP scheduler briefly, so sampling is performed ONLY on explicit user/host
 * request (CLI 'cpu' or WinUSB 0x2A), keeping audio playback 100% glitch-free.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CPU_PROF_MAX_TOP_TASKS  10u

typedef struct {
    char     name[16];
    int8_t   core_id;    /* 0, 1, or -1 (no affinity) */
    uint16_t pct_x10;    /* 0..1000 -> 0.0% .. 100.0% of 1 core */
} cpu_prof_task_t;

typedef struct {
    bool     valid;
    uint32_t sample_window_ms;
    uint16_t core0_pct_x10;   /* 0..1000 */
    uint16_t core1_pct_x10;   /* 0..1000 */
    uint16_t total_pct_x10;   /* 0..1000 (average of both cores) */
    uint32_t free_internal_b;
    uint32_t min_internal_b;
    uint32_t free_psram_b;
    uint8_t  top_count;
    cpu_prof_task_t top[CPU_PROF_MAX_TOP_TASKS];
} cpu_prof_snapshot_t;

esp_err_t cpu_prof_init(void);
void      cpu_prof_get_snapshot(cpu_prof_snapshot_t *out);
void      cpu_prof_get_fast_snapshot(cpu_prof_snapshot_t *out);
void      cpu_prof_measure_window(uint32_t window_ms, cpu_prof_snapshot_t *out);

#ifdef __cplusplus
}
#endif
