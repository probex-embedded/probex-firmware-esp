/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "debug_transport.h"
#include "executor_abort.h"
#include "debug_transport_stream.h"

#include <string.h>

#include "board_hal.h"
#include "cjtag_gpio.h"
#include "jtag_gpio.h"
#include "jtag_tap.h"
#include "probex_pal.h"
#include "probex_transport.h"
#include "riscv_debug.h"
#include "riscv_dtm.h"
#include "wch_sdi.h"
#include "wch_rvswd.h"
#ifdef PROBEX_ENABLE_SPI0_DMA
#include "spi0_dma.h"
#endif

static debug_transport_status_t s_transport;
static uint32_t s_generation;
static bool s_rvswd_narrow_reply;
#if PROBEX_ENABLE_CJTAG
/* OScan1 is target state. Releasing pins or starting a new USB session
 * does not clear it. Consume this flag only after a successful handoff. */
static bool s_cjtag_sync_pending;
#endif
static volatile uint32_t s_drive_generation;
static volatile bool s_emergency_disabled;

PROBER_DEBUG_RAMFUNC
static void advance_drive_generation(void)
{
    ++s_drive_generation;
    if (s_drive_generation == 0U) {
        ++s_drive_generation;
    }
}

PROBER_DEBUG_RAMFUNC
void debug_transport_delay_us(uint32_t delay_us)
{
    probex_pal_delay_us(delay_us);
}

PROBER_DEBUG_RAMFUNC
uint32_t debug_transport_get_cpu_clock_hz(void)
{
    return jtag_gpio_get_cpu_clock_hz();
}

PROBER_DEBUG_RAMFUNC
void debug_transport_init(void)
{
    memset(&s_transport, 0, sizeof(s_transport));
    s_generation = 0U;
    s_drive_generation = 0U;
    s_emergency_disabled = false;
    jtag_tap_set_backend(NULL);
    jtag_gpio_release();
    cjtag_gpio_release();
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_type_available(debug_transport_type_t type)
{
    switch (type) {
    case DEBUG_TRANSPORT_JTAG_GPIO:
        return jtag_gpio_is_available();
    case DEBUG_TRANSPORT_CJTAG_GPIO:
        return cjtag_gpio_is_available();
    case DEBUG_TRANSPORT_WCH_SDI:
    case DEBUG_TRANSPORT_WCH_RVSWD:
        return PROBEX_ENABLE_WCH && probex_board_info()->wch_transports_supported;
    case DEBUG_TRANSPORT_NONE:
    default:
        return false;
    }
}

static probex_status_t configure_transport(debug_transport_type_t type, uint32_t clock_hz,
                                           bool arm, bool long_frame, bool reset_tap)
{
#ifdef PROBEX_ENABLE_SPI0_DMA
    if (probex_spi_clock_hz(0U) != 0U)
        return PROBER_STATUS_RESOURCE_CONFLICT;
#endif
    const bool narrow_reply = type == DEBUG_TRANSPORT_WCH_RVSWD && s_transport.configured &&
        ((s_transport.type == DEBUG_TRANSPORT_WCH_SDI && wch_sdi_rvswd_narrow_reply()) ||
         (s_transport.type == DEBUG_TRANSPORT_WCH_RVSWD && s_rvswd_narrow_reply));
    debug_transport_release();

    if (s_emergency_disabled || probex_core1_abort_pending())
        return PROBER_STATUS_CANCELLED;

    /* P5 Arm JTAG can fall back to GPIO. It must not inherit
     * a failed RV JTAG PLB preflight merely because both use a four-wire TAP. */
    const bool available = arm && type == DEBUG_TRANSPORT_JTAG_GPIO
        ? probex_board_debug_gpio_available() && probex_board_info()->arm_jtag_max_clock_hz != 0U
        : debug_transport_type_available(type);
    if (!available)
        return PROBER_STATUS_UNAVAILABLE;

#ifdef PROBEX_ETH_P5
    /* The P5 board interlock also covers the shared two-wire pads. */
    if (!probex_board_voltage_matched_for_debug()) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
#endif

    switch (type) {
    case DEBUG_TRANSPORT_JTAG_GPIO:
        if (!probex_board_voltage_matched_for_debug()) {
            return PROBER_STATUS_SAFETY_INTERLOCK;
        }
        if (!jtag_gpio_acquire(clock_hz, arm)) {
            /* Acquisition can fail after the board has enabled outputs. */
            jtag_gpio_release();
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        jtag_tap_set_backend(jtag_gpio_tap_backend());
        bool ready = !reset_tap || jtag_tap_reset();
#if PROBEX_ENABLE_CJTAG
        if (ready && reset_tap && s_cjtag_sync_pending) {
            /* Match the host recovery vector: 23 high TMS clocks with
             * TDI low, then one low TMS clock back to Run-Test/Idle. */
            ready = jtag_gpio_repeat(true, false, 23U) && jtag_gpio_repeat(false, false, 1U);
            if (ready)
                s_cjtag_sync_pending = false;
        }
#endif
        if (!ready) {
            jtag_gpio_release();
            jtag_tap_set_backend(NULL);
            return PROBER_STATUS_IO_FAULT;
        }
        s_transport.clock_hz = jtag_gpio_get_clock_hz();
        break;
    case DEBUG_TRANSPORT_CJTAG_GPIO:
        /* Acquire sends activation but cannot acknowledge target presence.
         * DTM discovery subsequently validates IDCODE and DTMCS. */
#if PROBEX_ENABLE_CJTAG
        /* Activation may reach the target even if acquisition is interrupted. */
        s_cjtag_sync_pending = true;
#endif
        if (!cjtag_gpio_acquire(clock_hz)) {
            cjtag_gpio_release();
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        jtag_tap_set_backend(cjtag_gpio_tap_backend());
        if (!jtag_tap_reset()) {
            cjtag_gpio_release();
            jtag_tap_set_backend(NULL);
            return PROBER_STATUS_IO_FAULT;
        }
        s_transport.clock_hz = cjtag_gpio_get_clock_hz();
        break;
    case DEBUG_TRANSPORT_WCH_SDI: {
        const probex_status_t status = wch_sdi_acquire(clock_hz);
        if (status != PROBER_STATUS_OK)
            return status;
        s_transport.clock_hz = clock_hz;
        break;
    }
    case DEBUG_TRANSPORT_WCH_RVSWD: {
        const probex_status_t status = wch_rvswd_acquire(clock_hz, long_frame, narrow_reply);
        if (status != PROBER_STATUS_OK)
            return status;
        s_rvswd_narrow_reply = narrow_reply;
        s_transport.clock_hz = clock_hz;
        break;
    }
    default:
        return PROBER_STATUS_UNAVAILABLE;
    }

    ++s_generation;
    if (s_generation == 0U) {
        ++s_generation;
    }
    s_transport.configured = true;
    s_transport.type = type;
    s_transport.generation = s_generation;
    /* A reset arriving during acquisition has already revoked this drive. */
    if (s_emergency_disabled) {
        debug_transport_release();
        return PROBER_STATUS_CANCELLED;
    }
    return PROBER_STATUS_OK;
}

probex_status_t debug_transport_configure(debug_transport_type_t type, uint32_t clock_hz)
{
    return configure_transport(type, clock_hz, false, false, true);
}

probex_status_t debug_transport_configure_rvswd(uint32_t clock_hz, bool long_frame)
{
#if !PROBEX_ENABLE_WCH
    (void)clock_hz;
    (void)long_frame;
    return PROBER_STATUS_UNAVAILABLE;
#else
    if (!wch_rvswd_clock_supported(clock_hz) || long_frame)
        return PROBER_STATUS_INVALID_ARGUMENT;
    return configure_transport(DEBUG_TRANSPORT_WCH_RVSWD, clock_hz, false, long_frame, true);
#endif
}

probex_status_t debug_transport_configure_arm_jtag(uint32_t clock_hz, bool reset_tap)
{
#if !PROBEX_ENABLE_ARM
    (void)clock_hz;
    (void)reset_tap;
    return PROBER_STATUS_UNAVAILABLE;
#else
    return configure_transport(DEBUG_TRANSPORT_JTAG_GPIO, clock_hz, true, false, reset_tap);
#endif
}

void debug_transport_release(void)
{
#if !defined(ESP_PLATFORM)
    const uint32_t irq = probex_pal_irq_lock();
#endif
    /* ESP: only the engine task owns the wire. IDF peripheral teardown may
     * block on RTOS/driver synchronization, so keep local IRQs enabled. */
    s_emergency_disabled = true;
    advance_drive_generation();
    if (s_transport.configured) {
        switch (s_transport.type) {
        case DEBUG_TRANSPORT_CJTAG_GPIO:
            cjtag_gpio_release();
            break;
        case DEBUG_TRANSPORT_WCH_SDI:
            wch_sdi_release();
            break;
        case DEBUG_TRANSPORT_WCH_RVSWD:
            probex_wch_rvswd_stop();
            break;
        case DEBUG_TRANSPORT_JTAG_GPIO:
        default:
            jtag_gpio_release();
            break;
        }
        ++s_generation;
        if (s_generation == 0U) {
            ++s_generation;
        }
    }
    /* Disarm the TAP layer before clearing the transport it was driving. */
    probex_board_debug_pins_clear_park();
    jtag_tap_set_backend(NULL);
    memset(&s_transport, 0, sizeof(s_transport));
    s_rvswd_narrow_reply = false;
    s_emergency_disabled = probex_transport_protocol_reset_pending();
#if !defined(ESP_PLATFORM)
    probex_pal_irq_unlock(irq);
#endif
}

PROBER_DEBUG_RAMFUNC
void debug_transport_emergency_disable(void)
{
    s_emergency_disabled = true;
    advance_drive_generation();
#ifdef PROBEX_ENABLE_SPI0_DMA
    probex_spi_close_all();
#endif
    wch_sdi_release(); /* Also covers USB reset during acquisition. */
    probex_wch_rvswd_stop();
    jtag_gpio_emergency_disable();
    cjtag_gpio_emergency_disable();
    jtag_tap_invalidate();
    riscv_dtm_invalidate();
    riscv_debug_invalidate();
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_drive_allowed(uint32_t generation)
{
    return !probex_core1_abort_pending() && !s_emergency_disabled && s_transport.configured && s_transport.generation == generation;
}

PROBER_DEBUG_RAMFUNC
debug_transport_status_t debug_transport_get_status(void)
{
    return s_transport;
}

void debug_transport_get_supported_frequency_bitmap(debug_transport_type_t type, uint32_t words[4])
{
    if (words == NULL) {
        return;
    }
    memset(words, 0, sizeof(uint32_t) * 4U);
    if (type == DEBUG_TRANSPORT_JTAG_GPIO) {
        jtag_gpio_get_supported_frequency_bitmap(words);
    } else if (type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        cjtag_gpio_get_supported_frequency_bitmap(words);
    } else if (type == DEBUG_TRANSPORT_WCH_SDI) {
        words[0] = WCH_SDI_CLOCK_BITMAP;
        words[3] = WCH_DEBUG_SUB_MHZ_BITMAP_WORD3;
    } else if (type == DEBUG_TRANSPORT_WCH_RVSWD) {
        words[0] = WCH_RVSWD_CLOCK_BITMAP;
        words[3] = WCH_DEBUG_SUB_MHZ_BITMAP_WORD3;
    }
}

/* A transport is DMI-capable when its backend can supply the scan callbacks. */
PROBER_DEBUG_RAMFUNC
static bool debug_transport_bind_dmi_backend(jtag_dmi_stream_backend_t *backend)
{
    switch (s_transport.type) {
    case DEBUG_TRANSPORT_JTAG_GPIO:
        return jtag_gpio_bind_dmi_stream_backend(backend);
    case DEBUG_TRANSPORT_CJTAG_GPIO:
        return cjtag_gpio_bind_dmi_stream_backend(backend);
    default:
        return false;
    }
}

PROBER_DEBUG_RAMFUNC
static bool debug_transport_is_dmi_capable(void)
{
    return (s_transport.type == DEBUG_TRANSPORT_JTAG_GPIO) || (s_transport.type == DEBUG_TRANSPORT_CJTAG_GPIO);
}

PROBER_DEBUG_RAMFUNC
probex_status_t debug_transport_dmi_stream_bind(debug_transport_dmi_stream_t *stream)
{
    jtag_tap_state_t tap_state;
    uint32_t drive_generation;

    if (stream == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    memset(stream, 0, sizeof(*stream));
    if (!s_transport.configured) {
        return PROBER_STATUS_NOT_CONFIGURED;
    }
    if (probex_core1_abort_pending() || s_emergency_disabled) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    if (!debug_transport_is_dmi_capable()) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (!jtag_tap_get_state(&tap_state)) {
        return PROBER_STATUS_INVALID_STATE;
    }
    if (tap_state != JTAG_TAP_RUN_TEST_IDLE) {
        /*
         * A completed fixed-frequency scan must return the TAP to RTI, but
         * deferred-TDO kernels have a longer Exit1-DR -> Update-DR boundary
         * and a cancelled/partially completed transfer can leave the cached
         * TAP state outside RTI.  Recover the known TAP state before binding
         * the next stream instead of exposing a transient INVALID_STATE to a
         * higher-level memory/RTT operation.  This does not hide an unknown
         * state: jtag_tap_idle_cycles() only walks a state that the TAP model
         * knows, and failure remains a hard bind failure.
         */
        if (!jtag_tap_idle_cycles(0U) || !jtag_tap_get_state(&tap_state) || (tap_state != JTAG_TAP_RUN_TEST_IDLE)) {
            return PROBER_STATUS_INVALID_STATE;
        }
    }

    drive_generation = s_drive_generation;
    if ((drive_generation == 0U) || !debug_transport_bind_dmi_backend(&stream->backend)) {
        memset(stream, 0, sizeof(*stream));
        return PROBER_STATUS_UNAVAILABLE;
    }

    if (s_emergency_disabled || !s_transport.configured || !debug_transport_is_dmi_capable() || (drive_generation != s_drive_generation)) {
        memset(stream, 0, sizeof(*stream));
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    stream->drive_generation = drive_generation;
    stream->emergency_disabled = &s_emergency_disabled;
    stream->drive_generation_source = &s_drive_generation;
    return PROBER_STATUS_OK;
}

/*
 * Do not add a wrapper-level interrupt mask around the bound scan. USB reset
 * and disconnect emergency-disable the target-facing GPIO output enables. The
 * eligible fixed kernels access only GPIO input and output-latch SET/CLEAR
 * registers, never output enable, so an interrupt between this guard and the
 * indirect call leaves the pins high-Z even if the kernel later changes latch
 * values. Kernel-internal timing/IRQ policy remains a separate concern.
 */
PROBER_DEBUG_RAMFUNC
static bool debug_transport_dmi_stream_guard(const debug_transport_dmi_stream_t *stream)
{
    return (stream != NULL) && !probex_core1_abort_pending() && !s_emergency_disabled && (stream->drive_generation != 0U) &&
           (stream->drive_generation == s_drive_generation);
}

/*
 * These hot-path entry points deliberately keep the safety guard on every
 * scan. Binding proves the callback exists and the stream callers use local
 * six-byte buffers, so repeating the public API's nullable-argument checks
 * would only add control-plane validation to every DMI transfer.
 */
PROBER_DEBUG_RAMFUNC
bool debug_transport_dmi_stream_scan_data_fast(const debug_transport_dmi_stream_t *stream, const uint8_t tdi[6], uint8_t tdo[6],
                                               uint32_t additional_idle_cycles)
{
    if (!debug_transport_dmi_stream_guard(stream)) {
        return false;
    }
    return stream->backend.scan_data(tdi, tdo, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_dmi_stream_scan_status_fast(const debug_transport_dmi_stream_t *stream, const uint8_t tdi[6], uint8_t *response,
                                                 uint32_t additional_idle_cycles)
{
    if (!debug_transport_dmi_stream_guard(stream)) {
        return false;
    }
    return stream->backend.scan_status(tdi, response, additional_idle_cycles);
}

/*
 * The TAP entry points below no longer dispatch on the transport type. The TAP
 * layer owns the state machine for every backend and reaches the physical
 * layer through the backend the configure step installed, so adding a
 * transport stops being a change to this file.
 */

PROBER_DEBUG_RAMFUNC
bool debug_transport_tap_reset(void)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled) {
        return false;
    }

    return jtag_tap_reset();
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_tap_scan_ir(const uint8_t *tdi, uint8_t *tdo, size_t bit_count)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled) {
        return false;
    }
    return jtag_tap_scan_ir(tdi, tdo, bit_count);
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_tap_scan_dr(const uint8_t *tdi, uint8_t *tdo, size_t bit_count)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled) {
        return false;
    }
    return jtag_tap_scan_dr(tdi, tdo, bit_count);
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_tap_scan_dr_idle(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, uint32_t additional_idle_cycles)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled) {
        return false;
    }
    return jtag_tap_scan_dr_idle(tdi, tdo, bit_count, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_tap_scan_dr_41_idle_data(const uint8_t tdi[6], uint8_t tdo[5], uint32_t additional_idle_cycles)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled) {
        return false;
    }
    return jtag_tap_scan_dr_41_idle_data(tdi, tdo, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_tap_scan_dr_41_idle_status(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled) {
        return false;
    }
    return jtag_tap_scan_dr_41_idle_status(tdi, response, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_tap_idle_cycles(uint32_t cycles)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled) {
        return false;
    }
    return jtag_tap_idle_cycles(cycles);
}

PROBER_DEBUG_RAMFUNC
static void forget_raw_tap(void)
{
    /* Raw OpenOCD traffic owns the TAP state machine until the next reset. */
    jtag_tap_invalidate();
    riscv_dtm_invalidate();
    riscv_debug_invalidate();
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count)
{
    bool ok;

    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled ||
        !cycles || !bit_count || (!tdo && s_transport.type != DEBUG_TRANSPORT_JTAG_GPIO)) {
        return false;
    }

    switch (s_transport.type) {
    case DEBUG_TRANSPORT_JTAG_GPIO:
        ok = jtag_gpio_execute(cycles, tdo, bit_count);
        break;
    case DEBUG_TRANSPORT_CJTAG_GPIO:
#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
        return cjtag_gpio_execute_overlap(cycles, tdo, bit_count, forget_raw_tap);
#else
        ok = cjtag_gpio_execute(cycles, tdo, bit_count);
        break;
#endif
    default:
        return false;
    }

    forget_raw_tap();
    return ok;
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_jtag_execute_sequence(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool tms)
{
    if (probex_core1_abort_pending() || !s_transport.configured || s_emergency_disabled || (s_transport.type != DEBUG_TRANSPORT_JTAG_GPIO) || (tdi == NULL) ||
        (bit_count == 0U)) {
        return false;
    }

    bool handled;
    bool ok = jtag_gpio_sequence(tdi, tdo, bit_count, tms, &handled);
    if (!handled && !tms) {
        ok = jtag_gpio_shift(tdi, tdo, bit_count, false);
    } else if (!handled) {
        ok = true;
        if (tdo != NULL) {
            memset(tdo, 0, (bit_count + 7U) / 8U);
        }
        for (size_t bit = 0U; bit < bit_count; ++bit) {
            if (probex_core1_abort_pending()) {
                ok = false;
                break;
            }
            bool sample = jtag_gpio_clock(true, ((tdi[bit / 8U] >> (bit % 8U)) & 1U) != 0U);
            if (sample && (tdo != NULL)) {
                tdo[bit / 8U] |= (uint8_t)(1U << (bit % 8U));
            }
        }
    }
    jtag_tap_invalidate();
    riscv_dtm_invalidate();
    riscv_debug_invalidate();
    return ok && !s_emergency_disabled && !probex_core1_abort_pending();
}

void debug_transport_set_compatibility_shifts(bool enabled)
{
    if (s_transport.type == DEBUG_TRANSPORT_JTAG_GPIO) {
        jtag_gpio_set_compatibility_shifts(enabled);
    }
}

PROBER_DEBUG_RAMFUNC
bool debug_transport_jtag_repeat(bool tms, bool tdi, size_t count)
{
    if (!s_transport.configured || s_emergency_disabled || s_transport.type != DEBUG_TRANSPORT_JTAG_GPIO || count == 0U) {
        return false;
    }
    bool ok = jtag_gpio_repeat(tms, tdi, count);
    jtag_tap_invalidate();
    riscv_dtm_invalidate();
    riscv_debug_invalidate();
    return ok && !s_emergency_disabled;
}
