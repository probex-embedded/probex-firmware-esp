/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef CJTAG_SCAN_H
#define CJTAG_SCAN_H

#include <stdint.h>
#include <string.h>

/* Idle -> Shift-DR -> 41 data bits -> Idle. The physical scanner accepts
 * up to eight logical OScan1 bits, with independently specified TDI and TMS.
 * Bit 31 signals failure; bit 63 on our result signals a complete scan.
 * Keep TAP entry/exit and the first idle clocks inside byte-sized bursts. */
static inline uint64_t cjtag_scan_41(uint32_t low, uint32_t high, uint32_t idle, uint32_t (*shift)(uint32_t, uint32_t, uint32_t))
{
    uint8_t captured[6];
    uint32_t captured_low;
    uint32_t captured_high;
    uint32_t carry = 0U;
    uint32_t i;

    for (i = 0U; i < 6U; ++i) {
        uint32_t input = ((low << 3U) | carry) & 0xffU;
        uint32_t tms = (i == 0U) ? 1U : ((i == 5U) ? 0x18U : 0U);
        uint32_t count = 8U;
        uint32_t output;
        carry = (low >> 5U) & 7U;
        low = (low >> 8U) | (high << 24U);
        high >>= 8U;
        if (i == 5U) {
            /* Only the final data bit is meaningful; padding TDI is zero. */
            input &= 0x0fU;
            count = 6U;
            if (idle >= 2U) {
                idle -= 2U;
                count = 8U;
            } else {
                count += idle;
                idle = 0U;
            }
        }
        output = shift(input, count, tms);
        if ((output & 0x80000000U) != 0U) {
            return 0U;
        }
        captured[i] = (uint8_t)output;
    }
    while (idle != 0U) {
        uint32_t count = (idle > 8U) ? 8U : idle;
        if ((shift(0U, count, 0U) & 0x80000000U) != 0U) {
            return 0U;
        }
        idle -= count;
    }
    memcpy(&captured_low, captured, sizeof(captured_low));
    captured_high = (uint32_t)captured[4] | ((uint32_t)captured[5] << 8U);
    return (((uint64_t)(captured_high & 0xfffU) << 29U) | (captured_low >> 3U)) | (UINT64_C(1) << 63U);
}
#endif
