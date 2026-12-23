/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_PACED_TRACE_H
#define PROBEX_PACED_TRACE_H

#include <stdint.h>

#ifndef PROBEX_PACED_TRACE
#define PROBEX_PACED_TRACE 0
#endif

enum {
    PACED_TRACE_START = 1,
    PACED_TRACE_READY,
    PACED_TRACE_TAKE,
    PACED_TRACE_FREED,
    PACED_TRACE_QUEUED,
    PACED_TRACE_USB_BEGIN,
    PACED_TRACE_USB_ARMED,
    PACED_TRACE_USB_DONE,
    PACED_TRACE_OVERFLOW,
    PACED_TRACE_TICK_MAX,
    PACED_TRACE_LATE_PC_LOW,
    PACED_TRACE_LATE_PC_HIGH,
    PACED_TRACE_FOREGROUND_PC_LOW,
    PACED_TRACE_FOREGROUND_PC_HIGH,
    PACED_TRACE_LATE_ENTRY_SLACK,
    PACED_TRACE_LATE_ENTRY_TO_SAMPLE,
    PACED_TRACE_SBA_OUT,
    PACED_TRACE_SBA_DISPATCH,
    PACED_TRACE_SBA_DMI_START,
    PACED_TRACE_SBA_DMI_DONE,
};

#if PROBEX_PACED_TRACE
/** Start a new frame-level capture in the diagnostic build.
 * @param[in] period_us Sample interval in microseconds, logged in the low 16 bits.
 */
void paced_trace_start(uint32_t period_us);
/** Record an event from foreground, GPTMR, or the USB callback.
 * @param[in] event Event ID from the PACED_TRACE enumeration.
 * @param[in] detail Event-specific slot index or transfer length in bytes.
 */
void paced_trace_event(uint16_t event, uint16_t detail);
/** Freeze the log and encode it for the diagnostic control reply.
 * @param[out] body Buffer for the encoded reply body.
 * @param[in] capacity Size of the buffer in bytes.
 * @return Encoded byte count, or zero if the fixed header cannot fit.
 */
uint16_t paced_trace_read(uint8_t *body, uint16_t capacity);
/** Override the streaming lead for diagnostics until the next probe reset.
 * @param[in] cycles Advance in probe CPU cycles. UINT16_MAX selects the firmware default.
 */
void paced_trace_set_lead(uint16_t cycles);
/** Resolve the diagnostic override before starting a stream.
 * @param[in] default_cycles Firmware lead in probe CPU cycles.
 * @return Lead to use for the next stream. */
uint16_t paced_trace_lead(uint16_t default_cycles);
extern uint32_t g_paced_trace_tick_max;
extern uint32_t g_paced_trace_late_pc;
extern int16_t g_paced_trace_late_slack;
extern uint16_t g_paced_trace_late_entry_to_sample;
#else
#define paced_trace_start(period_us) ((void)0)
#define paced_trace_event(event, detail) ((void)0)
#define paced_trace_lead(default_cycles) (default_cycles)
#endif

#endif
