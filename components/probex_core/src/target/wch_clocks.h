/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef WCH_CLOCKS_H
#define WCH_CLOCKS_H

#include <stdbool.h>
#include <stdint.h>

#define WCH_MAX_CLOCK_HZ 10000000U
#define WCH_CLOCK_BITMAP ((1U << (WCH_MAX_CLOCK_HZ / 1000000U + 1U)) - 1U)
/* Exact sub-MHz rates are advertised in bitmap bits 101–112. */
#define WCH_SUB_MHZ_BITMAP_WORD3 0x0001ffe0U

#if defined(PROBEX_ESP_WCH_CLKS)
#include "sdkconfig.h"
#define PROBEX_WCH_SDI_NATIVE_CLOCK 1
#define WCH_DEBUG_SUB_MHZ_BITMAP_WORD3 0x00000820U /* 100 kHz and 500 kHz */
#define WCH_SDI_CLOCK_BITMAP WCH_CLOCK_BITMAP      /* up to 10 MHz (RMT 80 MHz) */
#define WCH_SDI_MAX_CLOCK_HZ 10000000U
#if defined(CONFIG_IDF_TARGET_ESP32C6) && CONFIG_PROBEX_TWOWIRE_SPI
#define WCH_RVSWD_MAX_CLOCK_HZ 10000000U
#define WCH_RVSWD_CLOCK_BITMAP 0x537U /* sub-MHz + 1, 2, 4, 5, 8, 10 MHz */
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
#define WCH_RVSWD_MAX_CLOCK_HZ 1000000U
#define WCH_RVSWD_CLOCK_BITMAP 0x3U /* bare-wire C6: 100 kHz, 500 kHz, 1 MHz */
#else
#define WCH_RVSWD_MAX_CLOCK_HZ 20000000U
#define WCH_RVSWD_CLOCK_BITMAP 0x0010957FU
#endif
#elif defined(PROBEX_P5_WCH_GPIO)
#define PROBEX_WCH_SDI_NATIVE_CLOCK 1
#define WCH_DEBUG_SUB_MHZ_BITMAP_WORD3 WCH_SUB_MHZ_BITMAP_WORD3
#define WCH_SDI_CLOCK_BITMAP WCH_CLOCK_BITMAP
#define WCH_RVSWD_CLOCK_BITMAP 0x7U
#define WCH_SDI_MAX_CLOCK_HZ WCH_MAX_CLOCK_HZ
#define WCH_RVSWD_MAX_CLOCK_HZ 2000000U
#elif defined(PROBEX_COMPACT_ILM)
#define WCH_DEBUG_SUB_MHZ_BITMAP_WORD3 ((1U << 5U) | (1U << 11U)) /* 100 kHz and 500 kHz. */
#define WCH_SDI_CLOCK_BITMAP (0x7U | (1U << 5U) | (1U << 6U) | (1U << 9U))
#define WCH_SDI_MAX_CLOCK_HZ 9000000U
#define WCH_RVSWD_MAX_CLOCK_HZ 20000000U
/* MHz, rounded-up half-period in CPU cycles, and one short half-cycle. */
#define WCH_RVSWD_LITE_FAST_CLOCKS(X) X(5, 36, 0) X(10, 18, 0) X(15, 12, 0) X(20, 9, 0)
#else
#define WCH_DEBUG_SUB_MHZ_BITMAP_WORD3 WCH_SUB_MHZ_BITMAP_WORD3
#define WCH_SDI_CLOCK_BITMAP WCH_CLOCK_BITMAP
#define WCH_SDI_MAX_CLOCK_HZ WCH_MAX_CLOCK_HZ
#define WCH_RVSWD_COMMON_FAST_CLOCKS(X) \
    X(3, 60, 0) X(4, 45, 0) X(5, 36, 0) X(6, 30, 0) \
    X(8, 23, 1) X(9, 20, 0) X(10, 18, 0) \
    X(12, 15, 0) X(15, 12, 0) X(18, 10, 0) X(20, 9, 0)
#ifdef PROBEX_WCH_PACKED_RVSWD
#define WCH_RVSWD_MAX_CLOCK_HZ 30000000U
#define WCH_RVSWD_CLOCK_BITMAP (0x7U WCH_RVSWD_COMMON_FAST_CLOCKS(WCH_RVSWD_LITE_CLOCK_BIT) | (1U << 25) | (1U << 30))
#else
#define WCH_RVSWD_MAX_CLOCK_HZ 24000000U
#define WCH_RVSWD_LITE_FAST_CLOCKS(X) WCH_RVSWD_COMMON_FAST_CLOCKS(X) X(24, 8, 1)
#endif
#endif
#define WCH_RVSWD_LITE_CLOCK_BIT(mhz, half, odd) | (1U << (mhz))
#ifndef WCH_RVSWD_CLOCK_BITMAP
#define WCH_RVSWD_CLOCK_BITMAP (0x7U WCH_RVSWD_LITE_FAST_CLOCKS(WCH_RVSWD_LITE_CLOCK_BIT))
#endif

static inline bool wch_clock_supported(uint32_t hz)
{
    return (hz >= 100000U && hz < 1000000U && hz % 100000U == 0U) ||
        hz == 125000U || hz == 250000U || hz == 750000U ||
        (hz >= 1000000U && hz <= WCH_MAX_CLOCK_HZ && hz % 1000000U == 0U);
}

static inline bool wch_debug_sub_mhz_clock_supported(uint32_t hz)
{
#if defined(PROBEX_ESP_WCH_CLKS)
    return hz == 100000U || hz == 500000U;
#elif defined(PROBEX_P5_WCH_GPIO)
    return hz < 1000000U && wch_clock_supported(hz);
#elif defined(PROBEX_COMPACT_ILM)
    return hz == 100000U || hz == 500000U;
#else
    return hz < 1000000U && wch_clock_supported(hz);
#endif
}

static inline bool wch_sdi_clock_supported(uint32_t hz)
{
    if (hz < 1000000U)
        return wch_debug_sub_mhz_clock_supported(hz);
    return hz <= WCH_SDI_MAX_CLOCK_HZ && hz % 1000000U == 0U &&
        (WCH_SDI_CLOCK_BITMAP & (1U << (hz / 1000000U))) != 0U;
}

static inline bool wch_rvswd_clock_supported(uint32_t hz)
{
    if (hz < 1000000U)
        return wch_debug_sub_mhz_clock_supported(hz);
    return hz <= WCH_RVSWD_MAX_CLOCK_HZ && hz % 1000000U == 0U &&
        (WCH_RVSWD_CLOCK_BITMAP & (1U << (hz / 1000000U))) != 0U;
}

#endif
