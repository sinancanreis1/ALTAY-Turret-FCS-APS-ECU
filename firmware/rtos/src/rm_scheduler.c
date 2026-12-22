#include "altay/rm_scheduler.h"

#include <string.h>

static uint64_t rtos_now_us(const altay_rtos_t *rtos) {
    if ((rtos != NULL) && (rtos->hal != NULL) && (rtos->hal->get_time_us != NULL)) {
        return rtos->hal->get_time_us(rtos->hal->ctx);
    }
    return 0u;
}

altay_status_t altay_rtos_init(altay_rtos_t *rtos, const altay_hal_ops_t *hal) {
    if (rtos == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(rtos, 0, sizeof(*rtos));
    rtos->hal = hal;
    return ALTAY_OK;
}

altay_status_t altay_rtos_register_task(
    altay_rtos_t *rtos,
    const char *name,
    altay_task_fn_t fn,
    void *arg,
    uint32_t period_ticks,
    uint32_t phase_ticks,
    uint32_t budget_us,
    bool critical) {
    if ((rtos == NULL) || (fn == NULL) || (name == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }
    if ((period_ticks == 0u) || (budget_us == 0u)) {
        return ALTAY_ERR_INVALID_ARG;
    }
    if (rtos->task_count >= ALTAY_RTOS_MAX_TASKS) {
        return ALTAY_ERR_FULL;
    }

    altay_rtos_task_t task;
    (void)memset(&task, 0, sizeof(task));
    task.name = name;
    task.fn = fn;
    task.arg = arg;
    task.period_ticks = period_ticks;
    task.phase_ticks = phase_ticks % period_ticks;
    task.budget_us = budget_us;
    task.critical = critical;
    task.enabled = true;

    /* Insertion sort by period_ticks ascending (Rate-Monotonic priority) */
    uint8_t idx = rtos->task_count;
    while ((idx > 0u) && (rtos->tasks[idx - 1u].period_ticks > task.period_ticks)) {
        rtos->tasks[idx] = rtos->tasks[idx - 1u];
        idx--;
    }
    rtos->tasks[idx] = task;
    rtos->task_count++;

    for (uint8_t i = 0u; i < rtos->task_count; ++i) {
        rtos->tasks[i].priority = i;
    }
    return ALTAY_OK;
}

altay_status_t altay_rtos_step_tick(altay_rtos_t *rtos) {
    if (rtos == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }

    const uint64_t frame_start = rtos_now_us(rtos);
    bool critical_overrun = false;

    for (uint8_t i = 0u; i < rtos->task_count; ++i) {
        altay_rtos_task_t *t = &rtos->tasks[i];
        if (!t->enabled) {
            continue;
        }
        if ((rtos->tick_count % t->period_ticks) != t->phase_ticks) {
            continue;
        }

        const uint64_t t0 = rtos_now_us(rtos);
        t->fn(rtos->tick_count, t->arg);
        const uint64_t t1 = rtos_now_us(rtos);

        const uint32_t exec_us = (t1 >= t0) ? (uint32_t)(t1 - t0) : 0u;
        t->run_count++;
        t->last_exec_us = exec_us;
        t->total_exec_us += exec_us;
        if (exec_us > t->wcet_us) {
            t->wcet_us = exec_us;
        }
        if (exec_us > t->budget_us) {
            t->overrun_count++;
            if (t->critical) {
                critical_overrun = true;
            }
        }
    }

    const uint64_t frame_end = rtos_now_us(rtos);
    const uint32_t frame_us = (frame_end >= frame_start) ? (uint32_t)(frame_end - frame_start) : 0u;
    rtos->frame_last_us = frame_us;
    if (frame_us > rtos->frame_wcet_us) {
        rtos->frame_wcet_us = frame_us;
    }
    if (frame_us > ALTAY_RTOS_BASE_TICK_US) {
        rtos->frame_overrun_count++;
    }

    /* Exponential moving average CPU utilization over 1 ms tick */
    const float instant_load = ((float)frame_us / (float)ALTAY_RTOS_BASE_TICK_US) * 100.0f;
    rtos->cpu_load_pct = (0.95f * rtos->cpu_load_pct) + (0.05f * instant_load);

    /* Kick hardware watchdog only if critical real-time tasks met deadlines */
    if (!critical_overrun) {
        rtos->watchdog_kicks++;
        if ((rtos->hal != NULL) && (rtos->hal->watchdog_kick != NULL)) {
            rtos->hal->watchdog_kick(rtos->hal->ctx);
        }
    }

    rtos->tick_count++;
    return critical_overrun ? ALTAY_ERR_OVERRUN : ALTAY_OK;
}

float altay_rtos_planned_utilization(const altay_rtos_t *rtos) {
    if (rtos == NULL) {
        return 0.0f;
    }
    float util = 0.0f;
    for (uint8_t i = 0u; i < rtos->task_count; ++i) {
        if (rtos->tasks[i].enabled && (rtos->tasks[i].period_ticks > 0u)) {
            const float period_us = (float)rtos->tasks[i].period_ticks * (float)ALTAY_RTOS_BASE_TICK_US;
            util += ((float)rtos->tasks[i].budget_us / period_us);
        }
    }
    return util;
}
