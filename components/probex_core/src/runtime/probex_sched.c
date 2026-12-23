/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "probex_sched.h"
#include "probex_pal.h"

PROBER_DEBUG_RAMFUNC
void probex_sched_run(probex_task_t *tasks, size_t count, const probex_rt_source_t *source,
                      uint32_t cycles_per_us)
{
    const probex_rt_poll_t poll = source != NULL ? source->poll : NULL;
    for (size_t i = 0U; i < count; ++i) {
        probex_task_t *const task = &tasks[i];
        if (poll != NULL) {
            poll(true);
        }
        if (task->wcet_us != 0U && source != NULL && source->runway_cycles != NULL) {
            const uint32_t runway = source->runway_cycles();
            const uint32_t budget = (uint32_t)task->wcet_us * cycles_per_us;
            /* The observation includes preemption and explicit sample waits.
             * Keep it for audit without turning an outlier into a new budget. */
            if (runway < budget) {
                continue;
            }
        }
        const uint32_t start = probex_pal_cycles32_now();
        task->run(poll);
        const uint32_t elapsed = probex_pal_cycles32_now() - start;
        if (elapsed > task->max_observed_cycles) {
            task->max_observed_cycles = elapsed;
        }
    }
}

#ifdef PROBEX_SCHED_AUDIT
static uint32_t s_span_peaks[PROBEX_SCHED_AUDIT_SPANS];

PROBER_DEBUG_RAMFUNC
void probex_sched_record_span(probex_sched_span_t span, uint32_t cycles)
{
    uint32_t peak = __atomic_load_n(&s_span_peaks[span], __ATOMIC_RELAXED);
    while (cycles > peak &&
           !__atomic_compare_exchange_n(&s_span_peaks[span], &peak, cycles, true,
                                        __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
    }
}

void probex_sched_span_peaks(uint32_t cycles[PROBEX_SCHED_AUDIT_SPANS], bool clear)
{
    for (size_t i = 0U; i < PROBEX_SCHED_AUDIT_SPANS; ++i) {
        cycles[i] = clear ? __atomic_exchange_n(&s_span_peaks[i], 0U, __ATOMIC_RELAXED)
                          : __atomic_load_n(&s_span_peaks[i], __ATOMIC_RELAXED);
    }
}
#endif
