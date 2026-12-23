/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "jtag_tap.h"

#include <string.h>

#include "probex_layout.h"

#define JTAG_TAP_RESET_CLOCKS 6U

/* Indexed by [current state][TMS]. */
static const jtag_tap_state_t s_next_state[JTAG_TAP_STATE_COUNT][2] = {
    [JTAG_TAP_TEST_LOGIC_RESET] = { JTAG_TAP_RUN_TEST_IDLE, JTAG_TAP_TEST_LOGIC_RESET },
    [JTAG_TAP_RUN_TEST_IDLE] = { JTAG_TAP_RUN_TEST_IDLE, JTAG_TAP_SELECT_DR_SCAN },
    [JTAG_TAP_SELECT_DR_SCAN] = { JTAG_TAP_CAPTURE_DR, JTAG_TAP_SELECT_IR_SCAN },
    [JTAG_TAP_CAPTURE_DR] = { JTAG_TAP_SHIFT_DR, JTAG_TAP_EXIT1_DR },
    [JTAG_TAP_SHIFT_DR] = { JTAG_TAP_SHIFT_DR, JTAG_TAP_EXIT1_DR },
    [JTAG_TAP_EXIT1_DR] = { JTAG_TAP_PAUSE_DR, JTAG_TAP_UPDATE_DR },
    [JTAG_TAP_PAUSE_DR] = { JTAG_TAP_PAUSE_DR, JTAG_TAP_EXIT2_DR },
    [JTAG_TAP_EXIT2_DR] = { JTAG_TAP_SHIFT_DR, JTAG_TAP_UPDATE_DR },
    [JTAG_TAP_UPDATE_DR] = { JTAG_TAP_RUN_TEST_IDLE, JTAG_TAP_SELECT_DR_SCAN },
    [JTAG_TAP_SELECT_IR_SCAN] = { JTAG_TAP_CAPTURE_IR, JTAG_TAP_TEST_LOGIC_RESET },
    [JTAG_TAP_CAPTURE_IR] = { JTAG_TAP_SHIFT_IR, JTAG_TAP_EXIT1_IR },
    [JTAG_TAP_SHIFT_IR] = { JTAG_TAP_SHIFT_IR, JTAG_TAP_EXIT1_IR },
    [JTAG_TAP_EXIT1_IR] = { JTAG_TAP_PAUSE_IR, JTAG_TAP_UPDATE_IR },
    [JTAG_TAP_PAUSE_IR] = { JTAG_TAP_PAUSE_IR, JTAG_TAP_EXIT2_IR },
    [JTAG_TAP_EXIT2_IR] = { JTAG_TAP_SHIFT_IR, JTAG_TAP_UPDATE_IR },
    [JTAG_TAP_UPDATE_IR] = { JTAG_TAP_RUN_TEST_IDLE, JTAG_TAP_SELECT_DR_SCAN },
};

jtag_tap_state_t jtag_tap_follow_tms(jtag_tap_state_t state, uint64_t tms, unsigned bits)
{
    for (unsigned bit = 0U; bit < bits; ++bit) {
        state = s_next_state[state][tms & 1U];
        tms >>= 1U;
    }
    return state;
}

typedef struct jtag_tap_context {
    uint32_t state; /* jtag_tap_state_t stored fixed-width for ABI-independent layout */
    bool state_known;
    uint8_t reserved[3];
} jtag_tap_context_t;

PROBER_LAYOUT_ASSERT_SIZE(jtag_tap_context_t, 8U);
PROBER_LAYOUT_ASSERT_ALIGN(jtag_tap_context_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(jtag_tap_context_t, state, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(jtag_tap_context_t, state_known, 4U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(jtag_tap_context_t, reserved);

static jtag_tap_context_t s_tap;
static const jtag_tap_backend_t *s_backend;

void jtag_tap_set_backend(const jtag_tap_backend_t *backend)
{
    s_backend = backend;
    /*
     * The physical layer changed. Whatever state the previous backend left the
     * TAP in says nothing about the new one, so the next operation has to
     * resynchronize through Test-Logic-Reset rather than assume a position.
     */
    jtag_tap_invalidate();
}

PROBER_DEBUG_RAMFUNC
static bool tap_clock(bool tms, bool tdi, bool *tdo)
{
    bool sampled;
    const jtag_tap_backend_t *backend = s_backend;

    if ((backend == NULL) || (backend->clock == NULL) || !backend->clock(tms, tdi, &sampled)) {
        jtag_tap_invalidate();
        return false;
    }

    if (tdo != NULL) {
        *tdo = sampled;
    }
    if (s_tap.state_known) {
        s_tap.state = s_next_state[s_tap.state][tms ? 1U : 0U];
    }
    return true;
}

PROBER_DEBUG_RAMFUNC
void jtag_tap_invalidate(void)
{
    memset(&s_tap, 0, sizeof(s_tap));
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_reset(void)
{
    uint32_t i;

    if ((s_backend == NULL) || (s_backend->clock == NULL)) {
        jtag_tap_invalidate();
        return false;
    }

    if (s_backend->reset != NULL) {
        jtag_tap_invalidate();
        if (!s_backend->reset()) {
            return false;
        }
        s_tap.state_known = true;
        s_tap.state = JTAG_TAP_RUN_TEST_IDLE;
        return true;
    }

    /* Five clocks are sufficient from any legal state; use six defensively. */
    s_tap.state_known = false;
    for (i = 0U; i < JTAG_TAP_RESET_CLOCKS; ++i) {
        if (!tap_clock(true, true, NULL)) {
            return false;
        }
    }
    s_tap.state_known = true;
    s_tap.state = JTAG_TAP_TEST_LOGIC_RESET;

    /* The common resting state for scans is Run-Test/Idle. */
    return tap_clock(false, true, NULL);
}

PROBER_DEBUG_RAMFUNC
static bool tap_move_to(jtag_tap_state_t target)
{
    uint8_t queue[JTAG_TAP_STATE_COUNT];
    int8_t parent[JTAG_TAP_STATE_COUNT];
    uint8_t parent_tms[JTAG_TAP_STATE_COUNT];
    bool visited[JTAG_TAP_STATE_COUNT];
    uint8_t path[JTAG_TAP_STATE_COUNT];
    size_t head = 0U;
    size_t tail = 0U;
    size_t path_length = 0U;
    jtag_tap_state_t cursor;

    if (target >= JTAG_TAP_STATE_COUNT) {
        return false;
    }
    if (!s_tap.state_known && !jtag_tap_reset()) {
        return false;
    }
    if (s_tap.state == target) {
        return true;
    }

    memset(visited, 0, sizeof(visited));
    memset(parent, -1, sizeof(parent));
    queue[tail++] = (uint8_t)s_tap.state;
    visited[s_tap.state] = true;

    while (head < tail) {
        jtag_tap_state_t state = (jtag_tap_state_t)queue[head++];
        uint8_t tms;

        for (tms = 0U; tms <= 1U; ++tms) {
            jtag_tap_state_t next = s_next_state[state][tms];
            if (!visited[next]) {
                visited[next] = true;
                parent[next] = (int8_t)state;
                parent_tms[next] = tms;
                queue[tail++] = (uint8_t)next;
            }
        }
    }

    if (!visited[target]) {
        return false;
    }

    cursor = target;
    while (cursor != s_tap.state) {
        if ((parent[cursor] < 0) || (path_length >= sizeof(path))) {
            jtag_tap_invalidate();
            return false;
        }
        path[path_length++] = parent_tms[cursor];
        cursor = (jtag_tap_state_t)parent[cursor];
    }

    while (path_length != 0U) {
        --path_length;
        if (!tap_clock(path[path_length] != 0U, true, NULL)) {
            return false;
        }
    }
    return s_tap.state == target;
}

PROBER_DEBUG_RAMFUNC
static bool tap_scan(jtag_tap_state_t shift_state, const uint8_t *tdi, uint8_t *tdo, size_t bit_count, uint32_t additional_idle_cycles)
{
    if (bit_count == 0U) {
        return false;
    }
    if ((s_backend == NULL) || (s_backend->shift == NULL)) {
        jtag_tap_invalidate();
        return false;
    }

    /*
     * DMI traffic overwhelmingly scans DR from the common Run-Test/Idle
     * resting state. Avoid constructing a shortest path with the generic TAP
     * graph search for this fixed three-clock transition:
     *
     *   IDLE --1--> SELECT_DR --0--> CAPTURE_DR --0--> SHIFT_DR
     *
     * Retain tap_move_to() for IR scans, recovery, and every non-standard
     * starting state.
     */
    if (s_tap.state_known && (s_tap.state == JTAG_TAP_RUN_TEST_IDLE) && (shift_state == JTAG_TAP_SHIFT_DR)) {
        if (!tap_clock(true, true, NULL) || !tap_clock(false, true, NULL) || !tap_clock(false, true, NULL)) {
            return false;
        }
    } else if (!tap_move_to(shift_state)) {
        return false;
    }

    /*
     * Keep TMS low for all but the last bit and execute the scan in the
     * selected backend. This removes TAP dispatch, bit packing, and
     * acquisition checks from the per-bit hot loop.
     */
    if (!s_backend->shift(tdi, tdo, bit_count, true)) {
        jtag_tap_invalidate();
        return false;
    }
    s_tap.state = s_next_state[shift_state][1U];

    /* EXIT1 -> UPDATE -> RUN-TEST/IDLE. */
    if (!tap_clock(true, true, NULL) || !tap_clock(false, true, NULL)) {
        return false;
    }
    /* Give the target and probe pipeline time to retire consecutive DR
     * transactions before starting the next scan. */
    while (additional_idle_cycles-- != 0U) {
        if (!tap_clock(false, true, NULL)) {
            return false;
        }
    }
    uint32_t recovery_idle_cycles = s_backend->exact_idle ? 0U : 2U;
    while (recovery_idle_cycles-- != 0U) {
        if (!tap_clock(false, true, NULL)) {
            return false;
        }
    }
    return s_tap.state == JTAG_TAP_RUN_TEST_IDLE;
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_scan_ir(const uint8_t *tdi, uint8_t *tdo, size_t bit_count)
{
    if (s_tap.state_known && (s_tap.state == JTAG_TAP_RUN_TEST_IDLE) && (bit_count == 5U) && (s_backend != NULL) && (s_backend->scan_ir_5 != NULL) &&
        s_backend->scan_ir_5((tdi != NULL) ? tdi[0] : 0U, tdo)) {
        s_tap.state = JTAG_TAP_RUN_TEST_IDLE;
        for (uint32_t idle = s_backend->exact_idle ? 0U : 2U; idle != 0U; --idle) {
            if (!tap_clock(false, true, NULL)) {
                return false;
            }
        }
        return true;
    }
    return tap_scan(JTAG_TAP_SHIFT_IR, tdi, tdo, bit_count, 0U);
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_scan_dr(const uint8_t *tdi, uint8_t *tdo, size_t bit_count)
{
    if (s_tap.state_known && (s_tap.state == JTAG_TAP_RUN_TEST_IDLE) && (bit_count == 8U) && (s_backend != NULL) && (s_backend->scan_dr_8 != NULL) &&
        s_backend->scan_dr_8((tdi != NULL) ? tdi[0] : 0U, tdo)) {
        s_tap.state = JTAG_TAP_RUN_TEST_IDLE;
        return true;
    }
    return tap_scan(JTAG_TAP_SHIFT_DR, tdi, tdo, bit_count, 0U);
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_scan_dr_idle(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, uint32_t additional_idle_cycles)
{
    /* SBA response fences rely on the generic TAP timing, including for 41-bit scans. */
    return tap_scan(JTAG_TAP_SHIFT_DR, tdi, tdo, bit_count, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_scan_dr_41_idle(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles)
{
    /*
     * A version-1 DTM with abits=7 uses a 41-bit DMI DR. DMI traffic normally
     * starts in Run-Test/Idle, so avoid the per-clock TAP wrapper and state
     * update overhead for the fixed entry/exit path. The backend's byte shifter
     * and its validated timing profiles are unchanged.
     */
    if (!s_tap.state_known || (s_tap.state != JTAG_TAP_RUN_TEST_IDLE) || (s_backend == NULL) || (s_backend->scan_dr_41_idle == NULL)) {
        return tap_scan(JTAG_TAP_SHIFT_DR, tdi, tdo, 41U, additional_idle_cycles);
    }

    if (!s_backend->scan_dr_41_idle(tdi, tdo, additional_idle_cycles)) {
        jtag_tap_invalidate();
        return false;
    }

    s_tap.state = JTAG_TAP_RUN_TEST_IDLE;
    return true;
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_scan_dr_41_idle_data(const uint8_t tdi[6], uint8_t tdo[5], uint32_t additional_idle_cycles)
{
    uint8_t full_tdo[6];

    if ((tdi == NULL) || (tdo == NULL)) {
        return false;
    }
    if (!s_tap.state_known || (s_tap.state != JTAG_TAP_RUN_TEST_IDLE) || (s_backend == NULL) || (s_backend->scan_dr_41_idle_data == NULL)) {
        if (!tap_scan(JTAG_TAP_SHIFT_DR, tdi, full_tdo, 41U, additional_idle_cycles)) {
            return false;
        }
        memcpy(tdo, full_tdo, 5U);
        tdo[4] &= 0x03U;
        return true;
    }
    if (!s_backend->scan_dr_41_idle_data(tdi, tdo, additional_idle_cycles)) {
        jtag_tap_invalidate();
        return false;
    }

    s_tap.state = JTAG_TAP_RUN_TEST_IDLE;
    return true;
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_scan_dr_41_idle_status(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles)
{
    uint8_t tdo[6];

    if ((tdi == NULL) || (response == NULL)) {
        return false;
    }
    if (!s_tap.state_known || (s_tap.state != JTAG_TAP_RUN_TEST_IDLE) || (s_backend == NULL) || (s_backend->scan_dr_41_idle_status == NULL)) {
        if (!tap_scan(JTAG_TAP_SHIFT_DR, tdi, tdo, 41U, additional_idle_cycles)) {
            return false;
        }
        *response = tdo[0] & 0x03U;
        return true;
    }
    if (!s_backend->scan_dr_41_idle_status(tdi, response, additional_idle_cycles)) {
        jtag_tap_invalidate();
        return false;
    }

    s_tap.state = JTAG_TAP_RUN_TEST_IDLE;
    return true;
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_idle_cycles(uint32_t cycles)
{
    if (!tap_move_to(JTAG_TAP_RUN_TEST_IDLE)) {
        return false;
    }
    while (cycles-- != 0U) {
        if (!tap_clock(false, true, NULL)) {
            return false;
        }
    }
    return true;
}

PROBER_DEBUG_RAMFUNC
bool jtag_tap_get_state(jtag_tap_state_t *state)
{
    if (!s_tap.state_known) {
        return false;
    }
    if (state != NULL) {
        *state = s_tap.state;
    }
    return true;
}
