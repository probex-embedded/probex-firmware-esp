/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file debug_transport.h @brief Debug wire configuration and scan operations. */
/** @defgroup probex_transport Debug transport
 * @brief Wire selection, TAP scans, and generation-bound DMI acceleration.
 * @details A configuration change invalidates state bound to the previous
 * drive generation. Foreground users must serialize transport changes with
 * active transactions and captures. */
/** @addtogroup probex_transport
 * @{ */
#ifndef DEBUG_TRANSPORT_H
#define DEBUG_TRANSPORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "probex_layout.h"
#include "probex_protocol.h"

#include "lite_debug_clocks.h"
#define ARM_DEBUG_CLOCK_BITMAP LITE_DEBUG_CLOCK_BITMAP
#define ARM_DEBUG_SUB_MHZ_BITMAP_WORD3 0x0001ffe0U

/** Physical RISC-V debug transports understood by the transport manager. */
typedef enum debug_transport_type {
    DEBUG_TRANSPORT_NONE = 0x00,
    DEBUG_TRANSPORT_JTAG_GPIO = 0x01,
    DEBUG_TRANSPORT_CJTAG_GPIO = 0x02,
    DEBUG_TRANSPORT_WCH_SDI = 0x05,
    DEBUG_TRANSPORT_WCH_RVSWD = 0x06,
} debug_transport_type_t;

/** Whether @p type exchanges complete DMI operations without a JTAG TAP.
 * @param[in] type Transport to classify.
 * @return true for a wire protocol that sends DMI transactions without a TAP.
 */
static inline bool debug_transport_is_direct_dmi(debug_transport_type_t type)
{
    return type == DEBUG_TRANSPORT_WCH_SDI || type == DEBUG_TRANSPORT_WCH_RVSWD;
}

/** Current configuration and drive generation. Clock rate is in Hz. */
typedef struct debug_transport_status {
    debug_transport_type_t type;
    uint32_t generation;
    uint32_t clock_hz;
    bool configured;
    uint8_t reserved[3];
} debug_transport_status_t;

PROBER_LAYOUT_ASSERT_SIZE(debug_transport_status_t, 16U);
PROBER_LAYOUT_ASSERT_ALIGN(debug_transport_status_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(debug_transport_status_t, type, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(debug_transport_status_t, generation, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(debug_transport_status_t, configured, 12U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(debug_transport_status_t, reserved);

typedef struct debug_transport_timing {
    uint64_t elapsed_cycles;
    debug_transport_type_t type;
    uint32_t clock_hz;
    uint32_t cpu_hz;
    uint32_t bit_count;
    uint32_t half_period_cycles;
    uint32_t reserved;
} debug_transport_timing_t;

PROBER_LAYOUT_ASSERT_SIZE(debug_transport_timing_t, 32U);
PROBER_LAYOUT_ASSERT_ALIGN(debug_transport_timing_t, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(debug_transport_timing_t, elapsed_cycles, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(debug_transport_timing_t, type, 8U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(debug_transport_timing_t, reserved);

#define DEBUG_TRANSPORT_TAP_DIAG_RESET_OK        (1U << 0)
#define DEBUG_TRANSPORT_TAP_DIAG_RESET_IDCODE_OK (1U << 1)
#define DEBUG_TRANSPORT_TAP_DIAG_IDCODE_IR_OK    (1U << 2)
#define DEBUG_TRANSPORT_TAP_DIAG_IDCODE_DR_OK    (1U << 3)
#define DEBUG_TRANSPORT_TAP_DIAG_DTMCS_IR_OK     (1U << 4)
#define DEBUG_TRANSPORT_TAP_DIAG_DTMCS_DR_OK     (1U << 5)
#define DEBUG_TRANSPORT_TAP_DIAG_BYPASS_IR_OK    (1U << 6)
#define DEBUG_TRANSPORT_TAP_DIAG_BYPASS_DR_OK    (1U << 7)

typedef struct debug_transport_tap_diagnostic {
    uint32_t reset_idcode;
    uint32_t selected_idcode;
    uint32_t dtmcs;
    uint8_t flags;
    uint8_t ir_length;
    uint8_t idcode_ir_capture;
    uint8_t dtmcs_ir_capture;
    uint8_t bypass_ir_capture;
    uint8_t bypass_tdo;
    uint8_t reserved[2];
} debug_transport_tap_diagnostic_t;

PROBER_LAYOUT_ASSERT_SIZE(debug_transport_tap_diagnostic_t, 20U);
PROBER_LAYOUT_ASSERT_ALIGN(debug_transport_tap_diagnostic_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(debug_transport_tap_diagnostic_t, reset_idcode, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(debug_transport_tap_diagnostic_t, flags, 12U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(debug_transport_tap_diagnostic_t, reserved);

/** Initialize transport state before serving host requests. */
void debug_transport_init(void);
/** Whether the active board supports @p type.
 * @param[in] type Requested transport identifier.
 * @return true if the active board profile exposes the transport.
 */
bool debug_transport_type_available(debug_transport_type_t type);
/** Configure @p type at the requested rate in Hz and establish wire ownership.
 * @param[in] type Requested physical transport.
 * @param[in] clock_hz Requested wire frequency in Hz.
 * @return ProbeX status for configuration and wire acquisition.
 */
probex_status_t debug_transport_configure(debug_transport_type_t type, uint32_t clock_hz);
/** Configure WCH RVSWD and select short or long wire framing.
 * @param[in] clock_hz Requested RVSWD clock in Hz.
 * @param[in] long_frame true for long RVSWD frames, false for short frames.
 * @return ProbeX status for selection and acquisition.
 */
probex_status_t debug_transport_configure_rvswd(uint32_t clock_hz, bool long_frame);
/** Configure Arm JTAG at @p clock_hz and optionally reset its TAP.
 * @param[in] clock_hz Requested Arm TCK in Hz.
 * @param[in] reset_tap Whether to issue a TAP reset after acquisition.
 * @return ProbeX status for setup and any requested reset.
 */
probex_status_t debug_transport_configure_arm_jtag(uint32_t clock_hz, bool reset_tap);
/** Release the active transport and invalidate retained wire operations. */
void debug_transport_release(void);
/** Disable active target drivers and revoke the current drive generation. */
void debug_transport_emergency_disable(void);
/** Return a snapshot of transport configuration and generation.
 * @return Current configuration, configured rate and drive generation by value.
 */
debug_transport_status_t debug_transport_get_status(void);
/** Check the current generation and safety state without driving the wire.
 * @param[in] generation Drive generation captured when the operation acquired the wire.
 * @return true if the generation is still valid and driving is permitted.
 */
bool debug_transport_drive_allowed(uint32_t generation);
/** Fill four bitmap words describing the supported public clock rates for @p type.
 * @param[in] type Transport whose rates are queried.
 * @param[out] words Four writable 32-bit words in the protocol's clock bitmap order.
 */
void debug_transport_get_supported_frequency_bitmap(debug_transport_type_t type, uint32_t words[4]);

/** Reset the IEEE 1149.1 TAP for a configured JTAG-family transport.
 * @return true if the TAP reset sequence completed.
 */
bool debug_transport_tap_reset(void);
/** Select compatibility shifts for subsequent TAP scans.
 * @param[in] enabled true to use the compatibility shift path.
 */
void debug_transport_set_compatibility_shifts(bool enabled);
/** Scan the instruction register with LSB-first packed bits. @p tdo may be NULL.
 * @param[in] tdi Packed LSB-first bits in ceil(bit_count / 8) bytes. NULL shifts zeros.
 * @param[out] tdo Writable buffer of ceil(bit_count / 8) bytes, or NULL to discard TDO.
 * @param[in] bit_count Number of IR bits to shift.
 * @return true if the scan completed.
 */
bool debug_transport_tap_scan_ir(const uint8_t *tdi, uint8_t *tdo, size_t bit_count);
/** Scan the data register with LSB-first packed bits. @p tdo may be NULL.
 * @param[in] tdi Packed LSB-first bits in ceil(bit_count / 8) bytes. NULL shifts zeros.
 * @param[out] tdo Writable buffer of ceil(bit_count / 8) bytes, or NULL to discard TDO.
 * @param[in] bit_count Number of DR bits to shift.
 * @return true if the scan completed.
 */
bool debug_transport_tap_scan_dr(const uint8_t *tdi, uint8_t *tdo, size_t bit_count);
/** Scan the data register and add @p additional_idle_cycles Run-Test/Idle TCKs.
 * @param[in] tdi Packed LSB-first bits in ceil(bit_count / 8) bytes. NULL shifts zeros.
 * @param[out] tdo Writable buffer of ceil(bit_count / 8) bytes, or NULL to discard TDO.
 * @param[in] bit_count Number of DR bits to shift.
 * @param[in] additional_idle_cycles Extra TCK pulses after returning to Run-Test/Idle.
 * @return true if the scan and idle interval completed.
 */
bool debug_transport_tap_scan_dr_idle(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, uint32_t additional_idle_cycles);
/** Scan a fixed DMI request and return the two status bits and 32 data bits.
 * @param[in] tdi Six bytes containing the 41-bit DMI request, LSB-first.
 * @param[out] tdo Five writable bytes for status in bits 1:0 and data in bits 33:2.
 * @param[in] additional_idle_cycles Extra TCK pulses in Run-Test/Idle.
 * @return true if the wire scan completed.
 */
bool debug_transport_tap_scan_dr_41_idle_data(const uint8_t tdi[6], uint8_t tdo[5], uint32_t additional_idle_cycles);
/** Scan a fixed DMI request and return only its two status bits.
 * @param[in] tdi Six bytes containing the 41-bit DMI request, LSB-first.
 * @param[out] response Writable byte for the two DMI response status bits.
 * @param[in] additional_idle_cycles Extra TCK pulses in Run-Test/Idle.
 * @return true if the wire scan completed.
 */
bool debug_transport_tap_scan_dr_41_idle_status(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles);
/** Issue @p cycles additional Run-Test/Idle clocks.
 * @param[in] cycles Number of TCK pulses while idle.
 * @return true if the requested clocks completed.
 */
bool debug_transport_tap_idle_cycles(uint32_t cycles);
/** Wait the specified number of microseconds.
 * @param[in] delay_us Delay in microseconds.
 */
void debug_transport_delay_us(uint32_t delay_us);
/** Return the CPU cycle-counter rate in Hz.
 * @return Probe CPU cycle-counter ticks per second.
 */
uint32_t debug_transport_get_cpu_clock_hz(void);

/** Issue packed raw JTAG cycles. Each clock is a two-bit TMS/TDI symbol, LSB-first.
 * @param[in] cycles Packed TMS/TDI symbols, four per byte, starting in the low bits.
 * @param[out] tdo Writable LSB-first TDO buffer of at least ceil(bit_count / 8) bytes,
 * or NULL for a four-wire JTAG sequence with capture disabled.
 * @param[in] bit_count Nonzero number of raw clock pulses.
 * @return true if the sequence completed. The next managed TAP operation must reestablish its state.
 */
bool debug_transport_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count);
/** Issue one constant-TMS raw sequence. @p bit_count is independent of the DR width.
 * tdo may be NULL when capture is disabled. No TAP state is assumed.
 * @param[in] tdi Packed LSB-first TDI buffer of at least ceil(bit_count / 8) bytes.
 * @param[out] tdo Packed LSB-first TDO buffer of the same size, or NULL to skip capture.
 * @param[in] bit_count Nonzero number of clocks on a four-wire JTAG link.
 * @param[in] tms Constant TMS level during the sequence.
 * @return true if the sequence completed.
 */
bool debug_transport_jtag_execute_sequence(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool tms);
/** Hold TMS and TDI at their requested levels for @p count uncaptured clocks.
 * @param[in] tms Constant TMS level.
 * @param[in] tdi Constant TDI level.
 * @param[in] count Number of uncaptured wire clocks.
 * @return true if the requested clocks completed.
 */
bool debug_transport_jtag_repeat(bool tms, bool tdi, size_t count);

#endif
/** @} */
