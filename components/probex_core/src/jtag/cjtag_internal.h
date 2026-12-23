/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_CJTAG_INTERNAL_H
#define PROBEX_CJTAG_INTERNAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* No pin fallback: default EVK pin files can address a different board. */
#ifndef PROBEX_CJTAG_BOARD_HEADER
#error "A qualified cJTAG board profile must define PROBEX_CJTAG_BOARD_HEADER"
#else
#include PROBEX_CJTAG_BOARD_HEADER
#endif

/* The historic calibrated scanner is opt-in; toolchain support is not evidence
 * that a new board's pin driver, core clock or waveform was qualified. */
#ifndef PROBEX_CJTAG_QUALIFIED_FAST
#define PROBEX_CJTAG_QUALIFIED_FAST 0
#endif
#if PROBEX_CJTAG_QUALIFIED_FAST && (!defined(__riscv_zba) || !defined(__riscv_zbs))
#error "The calibrated cJTAG scanner requires a board-qualified Zba/Zbs build"
#endif
#if !PROBEX_CJTAG_QUALIFIED_FAST && !defined(PROBER_BOARD_CJTAG_OSCAN1) && PROBER_BOARD_CJTAG_MAX_CLOCK_HZ > 1000000U
#error "Start the uncalibrated cJTAG profile at or below 1 MHz"
#endif

#define CJTAG_TCKC_MASK (1UL << PROBER_BOARD_CJTAG_TCKC_PIN)
#define CJTAG_TMSC_MASK (1UL << PROBER_BOARD_CJTAG_TMSC_PIN)
#define PROBER_CJTAG_SAME_PORT_PA06_PA07 \
    ((PROBER_BOARD_CJTAG_TCKC_PORT == PROBER_BOARD_CJTAG_TMSC_PORT) && \
     (PROBER_BOARD_CJTAG_TCKC_PIN == 6U) && \
     (PROBER_BOARD_CJTAG_TMSC_PIN == 7U))

bool cjtag_internal_raw_active(void);
bool cjtag_raw_execute(const uint8_t *tx, uint8_t *rx, size_t count,
                       uint32_t clock_hz, uint32_t period_cycles);

#endif
