/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_SCHED_H
#define PROBEX_SCHED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*probex_rt_poll_t)(bool wait);

typedef struct {
    /** Service a due event; wait allows synchronization to a short-period tick. */
    probex_rt_poll_t poll;
    /** Cycles available for a bounded task. UINT32_MAX means no deadline. */
    uint32_t (*runway_cycles)(void);
} probex_rt_source_t;

typedef struct {
    void (*run)(probex_rt_poll_t sample_poll);
    /** Zero denotes required service with its own cooperative checkpoints. */
    uint16_t wcet_us;
    /** Largest elapsed invocation, including interrupt and checkpoint time. Audit only. */
    uint32_t max_observed_cycles;
} probex_task_t;

/** Run one pass over a fixed foreground task table.
 * @param[in,out] tasks Ordered task descriptors and accumulated statistics.
 * @param[in] count Number of tasks.
 * @param[in] source Sampling source for this pass, or NULL.
 * @param[in] cycles_per_us Cycle-counter rate rounded up to cycles per microsecond.
 */
void probex_sched_run(probex_task_t *tasks, size_t count, const probex_rt_source_t *source,
                      uint32_t cycles_per_us);

#ifdef PROBEX_SCHED_AUDIT
typedef enum {
    PROBEX_SCHED_AUDIT_CDC_TX_COPY,
    PROBEX_SCHED_AUDIT_STREAM_COPY_SLICE,
    PROBEX_SCHED_AUDIT_STREAM_COPY_FRAME,
    PROBEX_SCHED_AUDIT_STREAM_TIMER_SLOT,
    PROBEX_SCHED_AUDIT_SPANS,
} probex_sched_span_t;

/** Record elapsed cycles for one measured span.
 * @param[in] span Instrumented operation.
 * @param[in] cycles Elapsed cycles, including any interrupt that preempted the operation.
 */
void probex_sched_record_span(probex_sched_span_t span, uint32_t cycles);

/** Read the span peaks in enumeration order.
 * @param[out] cycles Peak elapsed cycles per operation.
 * @param[in] clear Clear the stored peaks after reading them.
 */
void probex_sched_span_peaks(uint32_t cycles[PROBEX_SCHED_AUDIT_SPANS], bool clear);

#define PROBEX_SCHED_AUDIT_TASKS 5U
/** Snapshot the USB, board, protocol, CDC, and status LED invocation peaks.
 * @param[out] cycles Peak elapsed cycles in foreground task order.
 * @param[in] clear Clear the stored peaks after reading them.
 */
void probex_sched_task_peaks(uint32_t cycles[PROBEX_SCHED_AUDIT_TASKS], bool clear);
#endif

#endif
