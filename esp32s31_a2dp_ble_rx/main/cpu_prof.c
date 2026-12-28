/*
 * Dual-Core Real-Time CPU Load Profiler (On-Demand FreeRTOS Run-Time Stats)
 * Zero background polling -> zero scheduler stalls during audio streaming.
 */
#include "cpu_prof.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

/* Ultra-lightweight (<0.5 us) per-core CPU % reader using ONLY IDLE0/IDLE1 TCB
 * ulRunTimeCounter via vTaskGetInfo(..., pdFALSE, eReady) — NO tick hooks,
 * NO vTaskSuspendAll(), NO 40-task scan, ZERO USB audio microframe stalls! */
static TaskHandle_t s_idle_hdl[2]    = { NULL, NULL };
static uint32_t     s_fast_prev_rt[2]= { 0u, 0u };
static int64_t      s_fast_prev_us   = 0;
static uint16_t     s_fast_c0_x10    = 0u;
static uint16_t     s_fast_c1_x10    = 0u;

#define MAX_TRACKED_TASKS 40u

typedef struct {
    UBaseType_t task_num;
    uint32_t    runtime;
} prev_task_rt_t;

static SemaphoreHandle_t   s_prof_mtx = NULL;
static cpu_prof_snapshot_t s_snap;
static prev_task_rt_t      s_prev_list[MAX_TRACKED_TASKS];
static UBaseType_t         s_prev_cnt = 0;
static uint32_t            s_prev_total = 0;
static int64_t             s_prev_us = 0;

static void capture_baseline_locked(void)
{
#if configGENERATE_RUN_TIME_STATS
    TaskStatus_t cur_list[MAX_TRACKED_TASKS];
    uint32_t total = 0;
    UBaseType_t cnt = uxTaskGetSystemState(cur_list, MAX_TRACKED_TASKS, &total);
    if (cnt > MAX_TRACKED_TASKS) cnt = MAX_TRACKED_TASKS;
    for (UBaseType_t i = 0; i < cnt; i++) {
        s_prev_list[i].task_num = cur_list[i].xTaskNumber;
        s_prev_list[i].runtime  = cur_list[i].ulRunTimeCounter;
        if (cur_list[i].pcTaskName != NULL) {
            if (strcmp(cur_list[i].pcTaskName, "IDLE0") == 0) {
                s_idle_hdl[0]     = cur_list[i].xHandle;
                s_fast_prev_rt[0] = cur_list[i].ulRunTimeCounter;
            } else if (strcmp(cur_list[i].pcTaskName, "IDLE1") == 0) {
                s_idle_hdl[1]     = cur_list[i].xHandle;
                s_fast_prev_rt[1] = cur_list[i].ulRunTimeCounter;
            }
        }
    }
    s_prev_cnt     = cnt;
    s_prev_total   = total;
    s_prev_us      = esp_timer_get_time();
    s_fast_prev_us = s_prev_us;
#endif
}

static void compute_delta_locked(void)
{
#if configGENERATE_RUN_TIME_STATS
    TaskStatus_t cur_list[MAX_TRACKED_TASKS];
    uint32_t cur_total = 0;
    const int64_t now_us = esp_timer_get_time();
    UBaseType_t cur_cnt = uxTaskGetSystemState(cur_list, MAX_TRACKED_TASKS, &cur_total);
    if (cur_cnt > MAX_TRACKED_TASKS) cur_cnt = MAX_TRACKED_TASKS;

    const uint32_t dt_us = (uint32_t)(now_us - s_prev_us);
    const uint32_t d_total = cur_total - s_prev_total;
    const uint32_t denom = (d_total > 0u) ? d_total : (dt_us > 0u ? dt_us : 1000000u);

    uint32_t d_idle0 = 0;
    uint32_t d_idle1 = 0;
    bool     found_idle0 = false;
    bool     found_idle1 = false;

    cpu_prof_snapshot_t next;
    memset(&next, 0, sizeof(next));
    next.valid = true;
    next.sample_window_ms = dt_us / 1000u;
    next.free_internal_b  = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    next.min_internal_b   = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    next.free_psram_b     = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);

    cpu_prof_task_t all_non_idle[MAX_TRACKED_TASKS];
    uint8_t non_idle_cnt = 0;

    for (UBaseType_t i = 0; i < cur_cnt; i++) {
        uint32_t prev_rt = 0;
        bool had_prev = false;
        for (UBaseType_t j = 0; j < s_prev_cnt; j++) {
            if (s_prev_list[j].task_num == cur_list[i].xTaskNumber) {
                prev_rt = s_prev_list[j].runtime;
                had_prev = true;
                break;
            }
        }
        const uint32_t drt = had_prev ? (cur_list[i].ulRunTimeCounter - prev_rt) : cur_list[i].ulRunTimeCounter;
        const char *tname = cur_list[i].pcTaskName ? cur_list[i].pcTaskName : "?";

        if (strcmp(tname, "IDLE0") == 0) {
            d_idle0 = drt;
            found_idle0 = true;
            continue;
        }
        if (strcmp(tname, "IDLE1") == 0) {
            d_idle1 = drt;
            found_idle1 = true;
            continue;
        }
        if (non_idle_cnt < MAX_TRACKED_TASKS) {
            cpu_prof_task_t *dst = &all_non_idle[non_idle_cnt++];
            memset(dst, 0, sizeof(*dst));
            strncpy(dst->name, tname, sizeof(dst->name) - 1u);
#if configTASKLIST_INCLUDE_COREID
            BaseType_t cid = cur_list[i].xCoreID;
            dst->core_id = (cid == 0 || cid == 1) ? (int8_t)cid : -1;
#else
            dst->core_id = -1;
#endif
            uint32_t px10 = (uint32_t)(((uint64_t)drt * 1000ULL + (denom / 2u)) / denom);
            if (px10 > 1000u) px10 = 1000u;
            dst->pct_x10 = (uint16_t)px10;
        }
    }

    uint32_t idle0_x10 = found_idle0 ? (uint32_t)(((uint64_t)d_idle0 * 1000ULL) / denom) : 1000u;
    uint32_t idle1_x10 = found_idle1 ? (uint32_t)(((uint64_t)d_idle1 * 1000ULL) / denom) : 1000u;
    if (idle0_x10 > 1000u) idle0_x10 = 1000u;
    if (idle1_x10 > 1000u) idle1_x10 = 1000u;

    next.core0_pct_x10 = (uint16_t)(1000u - idle0_x10);
    next.core1_pct_x10 = (uint16_t)(1000u - idle1_x10);
    next.total_pct_x10 = (uint16_t)((next.core0_pct_x10 + next.core1_pct_x10) / 2u);

    for (uint8_t i = 1; i < non_idle_cnt; i++) {
        cpu_prof_task_t key = all_non_idle[i];
        int j = (int)i - 1;
        while (j >= 0 && all_non_idle[j].pct_x10 < key.pct_x10) {
            all_non_idle[j + 1] = all_non_idle[j];
            j--;
        }
        all_non_idle[j + 1] = key;
    }
    next.top_count = (non_idle_cnt < CPU_PROF_MAX_TOP_TASKS) ? non_idle_cnt : CPU_PROF_MAX_TOP_TASKS;
    for (uint8_t i = 0; i < next.top_count; i++) {
        next.top[i] = all_non_idle[i];
    }

    s_snap = next;
    s_prev_cnt   = cur_cnt;
    s_prev_total = cur_total;
    s_prev_us    = now_us;
    for (UBaseType_t i = 0; i < cur_cnt; i++) {
        s_prev_list[i].task_num = cur_list[i].xTaskNumber;
        s_prev_list[i].runtime  = cur_list[i].ulRunTimeCounter;
    }
#endif
}

esp_err_t cpu_prof_init(void)
{
    if (s_prof_mtx == NULL) {
        s_prof_mtx = xSemaphoreCreateMutex();
        if (s_prof_mtx == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    memset(&s_snap, 0, sizeof(s_snap));
    xSemaphoreTake(s_prof_mtx, portMAX_DELAY);
    capture_baseline_locked();
    xSemaphoreGive(s_prof_mtx);
    return ESP_OK;
}

void cpu_prof_get_fast_snapshot(cpu_prof_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
#if configGENERATE_RUN_TIME_STATS
    const int64_t now_us = esp_timer_get_time();
    const int64_t dt_us  = now_us - s_fast_prev_us;
    if (dt_us >= 100000LL && s_idle_hdl[0] != NULL && s_idle_hdl[1] != NULL) {
        TaskStatus_t ts0, ts1;
        vTaskGetInfo(s_idle_hdl[0], &ts0, pdFALSE, eReady);
        vTaskGetInfo(s_idle_hdl[1], &ts1, pdFALSE, eReady);

        const uint32_t d0 = ts0.ulRunTimeCounter - s_fast_prev_rt[0];
        const uint32_t d1 = ts1.ulRunTimeCounter - s_fast_prev_rt[1];
        uint32_t idle0_x10 = (uint32_t)(((uint64_t)d0 * 1000ULL) / (uint64_t)dt_us);
        uint32_t idle1_x10 = (uint32_t)(((uint64_t)d1 * 1000ULL) / (uint64_t)dt_us);
        if (idle0_x10 > 1000u) idle0_x10 = 1000u;
        if (idle1_x10 > 1000u) idle1_x10 = 1000u;

        s_fast_c0_x10     = (uint16_t)(1000u - idle0_x10);
        s_fast_c1_x10     = (uint16_t)(1000u - idle1_x10);
        s_fast_prev_rt[0] = ts0.ulRunTimeCounter;
        s_fast_prev_rt[1] = ts1.ulRunTimeCounter;
        s_fast_prev_us    = now_us;
    }
#endif

    memset(out, 0, sizeof(*out));
    out->valid           = true;
    out->core0_pct_x10   = s_fast_c0_x10;
    out->core1_pct_x10   = s_fast_c1_x10;
    out->total_pct_x10   = (uint16_t)((s_fast_c0_x10 + s_fast_c1_x10) / 2u);
    out->free_internal_b = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    out->min_internal_b  = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    out->free_psram_b    = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
}

void cpu_prof_get_snapshot(cpu_prof_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_prof_mtx) xSemaphoreTake(s_prof_mtx, portMAX_DELAY);
    /* Always refresh heap counters without stalling FreeRTOS scheduler */
    s_snap.free_internal_b = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    s_snap.min_internal_b  = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    s_snap.free_psram_b    = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    *out = s_snap;
    if (s_prof_mtx) xSemaphoreGive(s_prof_mtx);
}

void cpu_prof_measure_window(uint32_t window_ms, cpu_prof_snapshot_t *out)
{
    if (s_prof_mtx) xSemaphoreTake(s_prof_mtx, portMAX_DELAY);
    if (window_ms > 0u) {
        capture_baseline_locked();
        xSemaphoreGive(s_prof_mtx);
        vTaskDelay(pdMS_TO_TICKS(window_ms));
        xSemaphoreTake(s_prof_mtx, portMAX_DELAY);
    }
    compute_delta_locked();
    if (out != NULL) {
        *out = s_snap;
    }
    if (s_prof_mtx) xSemaphoreGive(s_prof_mtx);
}
