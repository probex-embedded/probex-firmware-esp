/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "jtag_gpio.h"

#include <string.h>

#include "board_hal.h"
#include "probex_layout.h"
#include "probex_pal.h"
#include "tunnel_jtag.h"

#define JTAG_GPIO_DEFAULT_CLOCK_HZ     100000U
#define JTAG_GPIO_GENERIC_MAX_CLOCK_HZ 1000000U

typedef struct jtag_gpio_state {
    uint32_t clock_hz;
    uint32_t profile_clock_hz;
    uint32_t half_period_cycles;
    bool acquired;
    uint8_t reserved[3];
} jtag_gpio_state_t;

PROBER_LAYOUT_ASSERT_SIZE(jtag_gpio_state_t, 16U);
PROBER_LAYOUT_ASSERT_ALIGN(jtag_gpio_state_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(jtag_gpio_state_t, clock_hz, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(jtag_gpio_state_t, profile_clock_hz, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(jtag_gpio_state_t, half_period_cycles, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(jtag_gpio_state_t, acquired, 12U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(jtag_gpio_state_t, reserved);

static jtag_gpio_state_t s_jtag;
static bool s_compatibility_shifts;

void jtag_gpio_set_compatibility_shifts(bool enabled)
{
    s_compatibility_shifts = enabled;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_is_available(void)
{
#ifdef PROBEX_ETH_P5
    return probex_board_info()->jtag_max_clock_hz != 0U;
#else
    return probex_board_debug_gpio_available();
#endif
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_bind_dmi_stream_backend(jtag_dmi_stream_backend_t *backend)
{
    if (!s_jtag.acquired || (backend == NULL)) {
        return false;
    }
    return probex_board_jtag_bind_dmi_stream_backend(s_jtag.profile_clock_hz, backend);
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_acquire(uint32_t clock_hz, bool arm)
{
    uint32_t profile_clock_hz;

    if (arm ? !probex_board_debug_gpio_available() : !jtag_gpio_is_available()) {
        return false;
    }
    if (clock_hz == 0U) {
        clock_hz = JTAG_GPIO_DEFAULT_CLOCK_HZ;
    }
    if (arm) {
#if PROBEX_ENABLE_ARM
        if (!probex_board_arm_jtag_rate_supported(clock_hz) || !probex_wire_arm_jtag_start(clock_hz)) {
            return false;
        }
        profile_clock_hz = clock_hz;
#else
        return false;
#endif
    } else {
        if (!probex_board_jtag_clock_supported(clock_hz)) {
            return false;
        }
        profile_clock_hz = clock_hz;
        if (!probex_wire_jtag_prepare(profile_clock_hz)) {
            return false;
        }
        if (!probex_board_debug_pins_acquire(profile_clock_hz)) {
            return false;
        }
    }
    s_jtag.clock_hz = clock_hz;
    s_jtag.profile_clock_hz = profile_clock_hz;
    s_jtag.half_period_cycles = probex_board_jtag_half_period_cycles(profile_clock_hz);
    s_jtag.acquired = true;
    return true;
}

PROBER_DEBUG_RAMFUNC
void jtag_gpio_release(void)
{
    if (s_jtag.acquired || jtag_gpio_is_available()) {
        probex_board_debug_pins_release();
    }
    memset(&s_jtag, 0, sizeof(s_jtag));
}

PROBER_DEBUG_RAMFUNC
void jtag_gpio_emergency_disable(void)
{
    probex_board_debug_pins_emergency_disable();
    s_jtag.acquired = false;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_clock(bool tms, bool tdi)
{
    bool sampled = false;
    if (!s_jtag.acquired) {
        return false;
    }
    return probex_board_jtag_clock_sample(tms, tdi, s_jtag.half_period_cycles, s_jtag.profile_clock_hz, &sampled) && sampled;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_repeat(bool tms, bool tdi, size_t count)
{
    return s_jtag.acquired && count != 0U && probex_board_jtag_repeat(tms, tdi, count, s_jtag.half_period_cycles, s_jtag.profile_clock_hz);
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_sequence(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool tms, bool *handled)
{
    if (!handled) {
        return false;
    }
    *handled = false;
    if (s_jtag.acquired) {
        *handled = true;
        for (size_t offset = 0U; offset < bit_count; offset += 64U) {
            const size_t count = MIN(bit_count - offset, 64U);
            uint8_t cycles[16] = {0};
            uint8_t samples[8] = {0};
            for (size_t i = 0U; i < count; ++i) {
                const unsigned bit = tdi ? (tdi[(offset+i)/8U] >> (i%8U)) & 1U : 0U;
                cycles[i/4U] |= ((tms ? 2U : 0U) | bit) << (2U * (i%4U));
            }
            if (!probex_board_jtag_execute(cycles, samples, count, s_jtag.half_period_cycles, s_jtag.profile_clock_hz))
                return false;
            if (tdo)
                memcpy(tdo + offset/8U, samples, (count+7U)/8U);
        }
        return true;
    }
    (void)tdi;
    (void)tdo;
    (void)bit_count;
    (void)tms;
    return false;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count)
{
    if (!s_jtag.acquired || (cycles == NULL) || (tdo == NULL) || (bit_count == 0U)) {
        return false;
    }
    return probex_board_jtag_execute(cycles, tdo, bit_count, s_jtag.half_period_cycles, s_jtag.profile_clock_hz);
}


/* TMS/TDI pairs for the conservative 41-bit SBDATA0 read. Keep these
 * in DLM because the existing raw shifter fetches TX during TCK phases. */
static __attribute__((section(".data.jtag_sba"))) uint8_t s_sba_read_cycles[11] = {
    [0] = 1U,           /* DMI READ in bit 0. */
    [9] = 0x55U,        /* SBDATA0 (0x3c) in the DMI address field. */
    [10] = 2U,          /* TMS high on the final DR bit. */
};

/* Three TAP entry clocks, the 41-bit SBDATA0 read, then Update-DR,
 * Run-Test/Idle and up to 18 additional idle clocks. The raw shifter
 * uses DLM for TX fetches inside the TCK phases. */
static __attribute__((section(".data.jtag_sba"))) uint8_t s_sba_read_frame[16] = {
    [0] = 0x57U, [9] = 0x40U, [10] = 0x95U, [11] = 0x57U,
    [12] = 0x55U, [13] = 0x55U, [14] = 0x55U, [15] = 0x55U,
};

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_rtt_read_sba(uint8_t tdo[6], uint32_t idle)
{
    uint8_t captured[8];
    if (idle > 18U) {
        return false;
    }
    if (!jtag_gpio_execute(s_sba_read_frame, captured, 46U + idle)) {
        jtag_tap_invalidate();
        return false;
    }
    for (unsigned byte = 0U; byte < 5U; ++byte) {
        tdo[byte] = (uint8_t)((captured[byte] >> 3U) | (captured[byte + 1U] << 5U));
    }
    tdo[5] = (captured[5] >> 3U) & 1U;
    return true;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_shift(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool exit_on_last)
{
    if (!s_jtag.acquired || (bit_count == 0U)) {
        return false;
    }
    if (s_jtag.profile_clock_hz == 30000000U && bit_count == 41U && exit_on_last &&
        tdi != NULL && tdo != NULL &&
        tdi[0] == 1U && tdi[1] == 0U && tdi[2] == 0U && tdi[3] == 0U &&
        tdi[4] == 0xf0U && (tdi[5] & 1U) == 0U) {
        return jtag_gpio_execute(s_sba_read_cycles, tdo, bit_count);
    }
    if (s_compatibility_shifts && bit_count <= 64U) {
        uint8_t cycles[16] = { 0 };
        uint8_t ignored[8];
        for (size_t bit = 0; bit < bit_count; ++bit) {
            uint8_t value = tdi == NULL ? 1U : (tdi[bit / 8U] >> (bit % 8U)) & 1U;
            if (exit_on_last && bit + 1U == bit_count) {
                value |= 2U;
            }
            cycles[bit / 4U] |= value << (2U * (bit % 4U));
        }
        return jtag_gpio_execute(cycles, tdo != NULL ? tdo : ignored, bit_count);
    }
    for (size_t offset = 0; offset < bit_count; offset += 64U) {
        const size_t count = MIN(bit_count - offset, 64U);
        uint8_t cycles[16] = { 0 };
        uint8_t discard[8];
        for (size_t i = 0; i < count; ++i) {
            unsigned symbol = tdi ? (tdi[(offset + i) / 8U] >> (i % 8U)) & 1U : 0U;
            if (exit_on_last && offset + i + 1U == bit_count) {
                symbol |= 2U;
            }
            cycles[i / 4U] |= symbol << (2U * (i % 4U));
        }
        if (!probex_board_jtag_execute(cycles, tdo ? tdo + offset / 8U : discard, count,
                                       s_jtag.half_period_cycles, s_jtag.profile_clock_hz)) {
            return false;
        }
    }
    return true;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_scan_ir_5(uint8_t tdi, uint8_t *tdo)
{
    if (!s_jtag.acquired) {
        return false;
    }
    if (s_compatibility_shifts) {
        /* Idle -> Shift-IR, five instruction bits, then Update-IR -> Idle.
         * Use the same cycle engine as the independently checked raw scans. */
        uint8_t cycles[3] = { 0x0a, 0, 0x0a };
        uint8_t captured[2];
        for (size_t bit = 0; bit < 5U; ++bit) {
            size_t at = bit + 4U;
            cycles[at / 4U] |= ((tdi >> bit) & 1U) << (2U * (at % 4U));
        }
        const uint32_t active_hz = s_jtag.profile_clock_hz;
        const uint32_t ir_hz = active_hz > 25000000U ? 25000000U : active_hz;
        if (ir_hz != active_hz && !probex_wire_jtag_prepare(ir_hz)) {
            return false;
        }
        const bool ok = probex_board_jtag_execute(cycles, captured, 11U,
                                                   s_jtag.half_period_cycles, ir_hz);
        const bool restored = ir_hz == active_hz || probex_wire_jtag_prepare(active_hz);
        if (!ok || !restored) {
            return false;
        }
        if (tdo != NULL) {
            *tdo = (captured[0] >> 4U) | ((captured[1] & 1U) << 4U);
        }
        return true;
    }
    return false;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_scan_dr_8(uint8_t tdi, uint8_t *tdo)
{
    (void)tdi;
    (void)tdo;
    return false;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_scan_dr_41_idle(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles)
{
    if (!s_jtag.acquired) {
        return false;
    }
    return probex_board_jtag_scan_dr_41_idle(tdi, tdo, additional_idle_cycles, s_jtag.half_period_cycles, s_jtag.profile_clock_hz);
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_scan_dr_41_idle_data(const uint8_t tdi[6], uint8_t tdo[5], uint32_t additional_idle_cycles)
{
    if (!s_jtag.acquired || (tdi == NULL) || (tdo == NULL)) {
        return false;
    }
    uint8_t captured[6];
    if (!probex_board_jtag_scan_dr_41_idle(tdi, captured, additional_idle_cycles, s_jtag.half_period_cycles, s_jtag.profile_clock_hz)) {
        return false;
    }
    memcpy(tdo, captured, 5U);
    tdo[4] &= 3U;
    return true;
}

PROBER_DEBUG_RAMFUNC
bool jtag_gpio_scan_dr_41_idle_status(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles)
{
    if (!s_jtag.acquired || (tdi == NULL) || (response == NULL)) {
        return false;
    }
    uint8_t captured[6];
    if (!probex_board_jtag_scan_dr_41_idle(tdi, captured, additional_idle_cycles, s_jtag.half_period_cycles, s_jtag.profile_clock_hz)) {
        return false;
    }
    *response = captured[0] & 3U;
    return true;
}

PROBER_DEBUG_RAMFUNC
uint32_t jtag_gpio_get_clock_hz(void)
{
    return s_jtag.clock_hz;
}

PROBER_DEBUG_RAMFUNC
uint32_t jtag_gpio_get_cpu_clock_hz(void)
{
    return probex_pal_cycles_hz();
}

void jtag_gpio_get_supported_frequency_bitmap(uint32_t words[4])
{
    if (words == NULL) {
        return;
    }
    probex_board_jtag_get_supported_frequency_bitmap(words);
}

/*
 * The TAP layer needs a status-returning clock: jtag_gpio_clock() overloads
 * false to mean both "not acquired" and "TDO was low", and the TAP layer can
 * only distinguish those by asking this wrapper instead.
 */
PROBER_DEBUG_RAMFUNC
static bool jtag_gpio_backend_reset(void)
{
    if (!s_jtag.acquired) {
        return false;
    }

    return jtag_gpio_repeat(true, true, 7U) && jtag_gpio_repeat(false, true, 1U);
}

PROBER_DEBUG_RAMFUNC
static bool jtag_gpio_backend_clock(bool tms, bool tdi, bool *tdo)
{
    if (!s_jtag.acquired) {
        return false;
    }
    return probex_board_jtag_clock_sample(tms, tdi, s_jtag.half_period_cycles, s_jtag.profile_clock_hz, tdo);
}

static const jtag_tap_backend_t s_jtag_gpio_tap_backend = {
    .clock = jtag_gpio_backend_clock,
    .reset = jtag_gpio_backend_reset,
    .shift = jtag_gpio_shift,
    .scan_ir_5 = jtag_gpio_scan_ir_5,
    .scan_dr_8 = jtag_gpio_scan_dr_8,
    .scan_dr_41_idle = jtag_gpio_scan_dr_41_idle,
    .scan_dr_41_idle_data = jtag_gpio_scan_dr_41_idle_data,
    .scan_dr_41_idle_status = jtag_gpio_scan_dr_41_idle_status,
};

const jtag_tap_backend_t *jtag_gpio_tap_backend(void)
{
    return &s_jtag_gpio_tap_backend;
}
