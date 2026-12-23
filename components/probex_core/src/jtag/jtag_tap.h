/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef JTAG_TAP_H
#define JTAG_TAP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * IEEE 1149.1 TAP state machine layered over whichever raw debug-transport
 * backend the session selected. Scan data is packed least-significant bit
 * first in each byte.
 *
 * The TAP state machine itself is shared by every backend, because IEEE 1149.7
 * keeps the 1149.1 state machine and only changes how bits reach it. Backends
 * therefore supply raw clocks and shifts; they do not reimplement the states.
 *
 * The fixed-width entry points (five-bit IR, eight-bit DR, 41-bit DR) are
 * optional optimizations a backend may leave NULL. A NULL member is not an
 * error: the TAP layer falls back to the generic clock/shift path, which is
 * correct for any backend but slower per bit.
 */
typedef struct jtag_tap_backend {
    /* Optional physical-link reset ending in Run-Test/Idle with IDCODE selected. */
    bool (*reset)(void);
    /* Returns false when the backend is not acquired or the clock failed. */
    bool (*clock)(bool tms, bool tdi, bool *tdo);
    /* Shifts bit_count bits, driving TMS low except on the last bit when
     * exit_on_last is set. Returns false when the backend is not acquired. */
    bool (*shift)(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool exit_on_last);

    bool (*scan_ir_5)(uint8_t tdi, uint8_t *tdo);
    bool (*scan_dr_8)(uint8_t tdi, uint8_t *tdo);
    bool (*scan_dr_41_idle)(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles);
    bool (*scan_dr_41_idle_data)(const uint8_t tdi[6], uint8_t tdo[5], uint32_t additional_idle_cycles);
    bool (*scan_dr_41_idle_status)(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles);
    /* The caller supplies the complete idle count, excluding entry to RTI. */
    bool exact_idle;
} jtag_tap_backend_t;

/*
 * Select the backend every subsequent TAP operation runs on. Passing NULL
 * disables the TAP layer, which is what a transport release does. Changing the
 * backend invalidates the cached TAP state, because a new physical layer does
 * not inherit the previous one's position in the state machine.
 */
void jtag_tap_set_backend(const jtag_tap_backend_t *backend);

typedef enum jtag_tap_state {
    JTAG_TAP_TEST_LOGIC_RESET = 0,
    JTAG_TAP_RUN_TEST_IDLE,
    JTAG_TAP_SELECT_DR_SCAN,
    JTAG_TAP_CAPTURE_DR,
    JTAG_TAP_SHIFT_DR,
    JTAG_TAP_EXIT1_DR,
    JTAG_TAP_PAUSE_DR,
    JTAG_TAP_EXIT2_DR,
    JTAG_TAP_UPDATE_DR,
    JTAG_TAP_SELECT_IR_SCAN,
    JTAG_TAP_CAPTURE_IR,
    JTAG_TAP_SHIFT_IR,
    JTAG_TAP_EXIT1_IR,
    JTAG_TAP_PAUSE_IR,
    JTAG_TAP_EXIT2_IR,
    JTAG_TAP_UPDATE_IR,
    JTAG_TAP_STATE_COUNT,
} jtag_tap_state_t;

jtag_tap_state_t jtag_tap_follow_tms(jtag_tap_state_t state, uint64_t tms, unsigned bits);
void jtag_tap_invalidate(void);
bool jtag_tap_reset(void);
bool jtag_tap_scan_ir(const uint8_t *tdi, uint8_t *tdo, size_t bit_count);
bool jtag_tap_scan_dr(const uint8_t *tdi, uint8_t *tdo, size_t bit_count);
/* Scan DR, return to Run-Test/Idle, then issue additional idle clocks. */
bool jtag_tap_scan_dr_idle(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, uint32_t additional_idle_cycles);
/* Optimized common RISC-V DMI scan width; generic DR scan remains available. */
bool jtag_tap_scan_dr_41_idle(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles);
bool jtag_tap_scan_dr_41_idle_data(const uint8_t tdi[6], uint8_t tdo[5], uint32_t additional_idle_cycles);
bool jtag_tap_scan_dr_41_idle_status(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles);
bool jtag_tap_idle_cycles(uint32_t cycles);
bool jtag_tap_get_state(jtag_tap_state_t *state);

#endif
