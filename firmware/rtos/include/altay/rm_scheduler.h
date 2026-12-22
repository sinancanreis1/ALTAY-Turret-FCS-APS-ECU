/**
 * @file rm_scheduler.h
 * @brief Zero-heap deterministic Rate-Monotonic Real-Time Scheduler (1 kHz base tick)
 *        with per-task WCET tracking, deadline overrun supervision, and hardware
 *        watchdog gating for safety-critical ALTAY Turret ECU execution.
 */

#ifndef ALTAY_RM_SCHEDULER_H
#define ALTAY_RM_SCHEDULER_H

#include "altay/altay_types.h"
#include "altay/hal_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ALTAY_RTOS_MAX_TASKS      8u
#define ALTAY_RTOS_BASE_TICK_US   1000u /* 1000 Hz minor frame (1 ms) */

typedef void (*altay_task_fn_t)(uint32_t tick_count, void *arg);

typedef struct {
    const char *name;
    altay_task_fn_t fn;
    void *arg;
    uint32_t period_ticks;   /**< Period in 1 ms ticks (e.g. 1 = 1 kHz, 10 = 100 Hz) */
    uint32_t phase_ticks;    /**< Initial phase offset in ticks to avoid harmonic spikes */
    uint32_t budget_us;      /**< Allocated WCET budget in microseconds */
    uint8_t priority;        /**< Lower number = higher RM priority */
    bool critical;           /**< Must execute within budget for watchdog kick */
    bool enabled;

    /* Runtime telemetry */
    uint32_t run_count;
    uint32_t last_exec_us;
    uint32_t wcet_us;
    uint32_t overrun_count;
    uint64_t total_exec_us;
} altay_rtos_task_t;

typedef struct {
    altay_rtos_task_t tasks[ALTAY_RTOS_MAX_TASKS];
    uint8_t task_count;
    uint32_t tick_count;
    uint32_t frame_last_us;
    uint32_t frame_wcet_us;
    uint32_t frame_overrun_count;
    uint32_t watchdog_kicks;
    float cpu_load_pct;
    const altay_hal_ops_t *hal;
} altay_rtos_t;

/**
 * @brief Initialize deterministic static scheduler.
 */
altay_status_t altay_rtos_init(altay_rtos_t *rtos, const altay_hal_ops_t *hal);

/**
 * @brief Register a periodic real-time task (statically sorted by RM period).
 */
altay_status_t altay_rtos_register_task(
    altay_rtos_t *rtos,
    const char *name,
    altay_task_fn_t fn,
    void *arg,
    uint32_t period_ticks,
    uint32_t phase_ticks,
    uint32_t budget_us,
    bool critical);

/**
 * @brief Execute one deterministic 1 ms minor frame (called from SysTick or HIL clock).
 */
altay_status_t altay_rtos_step_tick(altay_rtos_t *rtos);

/**
 * @brief Compute Liu & Layland schedulability utilization sum (sum of budget_i / period_i).
 */
float altay_rtos_planned_utilization(const altay_rtos_t *rtos);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_RM_SCHEDULER_H */
