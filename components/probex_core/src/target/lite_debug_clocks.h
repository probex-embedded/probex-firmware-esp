/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef LITE_DEBUG_CLOCKS_H
#define LITE_DEBUG_CLOCKS_H

/* MHz advertised over USB, half-period in CPU cycles, and whether the
 * high half-cycle is one cycle shorter. The 25 MHz setting uses /14. */
#define LITE_DEBUG_SHORT_PHASE_BASE_CLOCKS(X) \
    X(12, 15, 0) X(15, 12, 0) X(18, 10, 0) X(20, 9, 0) X(25, 7, 0)
#define LITE_DEBUG_SHORT_PHASE_CLOCKS(X) LITE_DEBUG_SHORT_PHASE_BASE_CLOCKS(X) X(30, 6, 0)
/* Generic SWD TX/RX. 30 MHz uses a separate register-packing RX. */
#define LITE_SWD_SCALAR_CLOCKS(X) X(8, 23, 1) X(9, 20, 0) X(10, 18, 0) LITE_DEBUG_SHORT_PHASE_BASE_CLOCKS(X)
#define LITE_DEBUG_FAST_CLOCKS(X) LITE_SWD_SCALAR_CLOCKS(X) X(30, 6, 0)
#define LITE_RAW_JTAG_CLOCKS(X) X(4, 45, 0) X(5, 36, 0) X(6, 30, 0) LITE_DEBUG_FAST_CLOCKS(X)
#define LITE_DEBUG_CLOCK_BIT(mhz, half, odd) | (1U << (mhz))
#define LITE_DEBUG_CLOCK_BITMAP (0x7fU LITE_DEBUG_FAST_CLOCKS(LITE_DEBUG_CLOCK_BIT))

#define LITE_PERIODIC_JTAG_PROFILES(X) X(12, 0) X(10, 0) X(9, 0) X(7, 0) X(6, 2)

#ifndef __ASSEMBLER__
#include "wch_clocks.h"

static inline bool lite_debug_clock_supported(uint32_t hz)
{
    if (hz < 1000000U)
        return wch_clock_supported(hz);
    return hz <= 30000000U && hz % 1000000U == 0U &&
        (LITE_DEBUG_CLOCK_BITMAP & (1U << (hz / 1000000U))) != 0U;
}

#endif

#endif
