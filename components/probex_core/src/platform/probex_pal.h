/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file probex_pal.h @brief Portable MCU service contracts. */
/**
 * @defgroup probex_platform Platform abstraction
 * @brief MCU services used by the portable firmware.
 * @details Each port provides `probex_pal_port.h` for hot inline primitives and
 * placement macros, and a C implementation of the lifecycle functions below.
 */
/** @addtogroup probex_platform
 * @{ */
#ifndef PROBEX_PAL_H
#define PROBEX_PAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "probex_pal_port.h"

#if defined(PROBEX_PAL_HAS_USB_IRQ_LOCK)
/** Mask the USB interrupt while leaving unrelated sources eligible.
 * @return Saved interrupt state for the matching unlock on the same core. */
uint32_t probex_pal_usb_irq_lock(void);
/** Restore the state returned by probex_pal_usb_irq_lock().
 * @param[in] state State returned by probex_pal_usb_irq_lock() on the calling core.
 */
void probex_pal_usb_irq_unlock(uint32_t state);
#else
/** Ports without a separate USB lock use their global IRQ lock. */
#define probex_pal_usb_irq_lock probex_pal_irq_lock
#define probex_pal_usb_irq_unlock probex_pal_irq_unlock
#endif

#if defined(PROBEX_PAL_DEFERRED_USB)
/** Service one pending USB controller operation from foreground.
 * @return true when this call consumed a controller event or completion.
 */
bool probex_pal_usb_poll(void);
/** Defer controller callbacks to foreground USB polling.
 * @param[in] deferred Whether to keep callbacks in foreground until released.
 */
void probex_pal_usb_defer_callbacks(bool deferred);
#else
static inline bool probex_pal_usb_link_event_pending(void)
{
    return false;
}
static inline bool probex_pal_usb_irq_deferred(void)
{
    return false;
}
#endif

#ifndef PROBER_DEBUG_RAMFUNC
#define PROBER_DEBUG_RAMFUNC
#endif

#ifndef PROBER_DEBUG_COLD_RAMFUNC
#define PROBER_DEBUG_COLD_RAMFUNC PROBER_DEBUG_RAMFUNC
#endif

#ifndef PROBER_DEBUG_RAMFUNC_WITH_ALIGNMENT
#define PROBER_DEBUG_RAMFUNC_WITH_ALIGNMENT(alignment)
#endif

#ifndef PROBER_EXECUTABLE_ILM
#define PROBER_EXECUTABLE_ILM
#endif

#ifndef PROBER_NONCACHEABLE_BSS
#define PROBER_NONCACHEABLE_BSS(alignment) __attribute__((aligned(alignment)))
#endif

#ifndef PROBER_AHB_DMA
#define PROBER_AHB_DMA
#endif

/** Busy-wait for the requested number of microseconds.
 * @param[in] delay_us Duration in microseconds.
 */
void probex_pal_delay_us(uint32_t delay_us);

#ifdef PROBEX_MIE_LATENCY_AUDIT
/** Read machine-interrupt masking peaks for each sampling phase.
 * @param[out] active_peak_cycles Longest critical section during TIMER_PREEMPT sampling.
 * @param[out] active_samples Number of critical sections during active sampling.
 * @param[out] idle_peak_cycles Longest critical section outside active sampling.
 * @param[out] idle_samples Number of critical sections outside active sampling.
 */
void probex_pal_irq_lock_audit_read(uint32_t *active_peak_cycles, uint32_t *active_samples,
                                    uint32_t *idle_peak_cycles, uint32_t *idle_samples);
#endif
/** Return the CPU cycle-counter rate in Hz.
 * @return Cycle-counter ticks per second.
 */
uint32_t probex_pal_cycles_hz(void);
/** Read the monotonic timer. The epoch is platform-specific.
 * @return Current platform timer count.
 */
uint64_t probex_pal_timer_ticks(void);
/** Read the low 32 bits for wrap-safe deadline arithmetic.
 * @return Low word of the monotonic timer.
 */
#ifdef PROBEX_PAL_HAS_TIMER_LOW
uint32_t probex_pal_timer_low(void);
#else
static inline uint32_t probex_pal_timer_low(void)
{
    return (uint32_t)probex_pal_timer_ticks();
}
#endif
/** Return the rate of probex_pal_timer_ticks() in Hz.
 * @return Monotonic-timer ticks per second.
 */
uint32_t probex_pal_timer_hz(void);

/* Reset diagnostics, retained fault record, and unique serial identity. */
/* Standard cross-platform reset-reason masks for generic MCU ports
 * (architecture ports with host-decoded raw hardware bits, e.g. HPM PPOR, may
 * forward the SoC register directly). */
#define PROBEX_RESET_REASON_POWER_ON  (1UL << 0)
#define PROBEX_RESET_REASON_BROWNOUT  (1UL << 1)
#define PROBEX_RESET_REASON_PIN       (1UL << 2)
#define PROBEX_RESET_REASON_WATCHDOG  (1UL << 3)
#define PROBEX_RESET_REASON_SOFTWARE  (1UL << 4)
#define PROBEX_RESET_REASON_LOCKUP    (1UL << 5)

/** Read and acknowledge the latched reset cause. HPM returns raw PPOR flags.
 * @return Platform reset-cause bitmask, or zero when no cause is available.
 */
uint32_t probex_pal_take_reset_flags(void);
/** Read the retained fault record, optionally consuming it.
 * Each output pointer can be NULL to skip that field.
 * @param[out] cause Platform exception cause, written when a record is present.
 * @param[out] pc Address of the faulting instruction, written when a record is present.
 * @param[out] value Platform exception data, such as RISC-V `mtval`, written when a record is present.
 * @param[in] clear Clear the record after reading it.
 * @return true if a valid record was present. */
bool probex_pal_fault_read(uint32_t *cause, uint32_t *pc, uint32_t *value, bool clear);
/** Write a fault record that can be read after reset.
 * @param[in] cause Platform exception-cause word.
 * @param[in] pc Address of the faulting instruction.
 * @param[in] value Architecture-specific exception data, such as RISC-V mtval.
 */
void probex_pal_fault_write(uint32_t cause, uint32_t pc, uint32_t value);
/** Read the platform's unique ID as 32-bit words.
 * @param[out] words Writable array. Only use the returned number of entries.
 * @param[in] max_words Capacity of the array in 32-bit words.
 * @return Number of valid words, or zero if no UID could be returned.
 */
size_t probex_pal_read_uid_words(uint32_t *words, size_t max_words);

/** Start the platform watchdog before entering the service loop. */
void probex_pal_watchdog_start(void);
/** Service the watchdog at a point that demonstrates firmware progress. */
void probex_pal_watchdog_kick(void);
/** Initialize the hardware for logical USB bus @p busid and return its MMIO base in @p reg_base.
 * @param[in] busid Logical USB bus ID.
 * @param[out] reg_base Writable destination for the controller's MMIO base address.
 */
void probex_pal_usb_hw_init(uint8_t busid, uintptr_t *reg_base);
/** Perform fatal recovery using the supplied exception context. Does not return.
 * @param[in] cause Platform exception-cause word.
 * @param[in] pc Address of the faulting instruction.
 * @param[in] value Architecture-specific exception data to retain for diagnosis.
 */
_Noreturn void probex_pal_fatal_reset(uint32_t cause, uint32_t pc, uint32_t value);

#endif /* PROBEX_PAL_H */
/** @} */
