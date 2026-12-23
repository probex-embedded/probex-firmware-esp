/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef CJTAG_GPIO_H
#define CJTAG_GPIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "jtag_dmi_backend.h"
#include "jtag_tap.h"
#include "probex_features.h"

/*
 * IEEE 1149.7 two-wire (Star-2) debug transport, Class T4 with scan format
 * OScan1 and a single TAP. See docs/adr/0006-cjtag-support.md.
 *
 * The TAP state machine is not reimplemented here: IEEE 1149.7 keeps the
 * 1149.1 state machine and only changes how bits reach it, so this backend
 * supplies raw clocks and shifts to the shared layer in jtag_tap.c.
 */

#if PROBEX_ENABLE_CJTAG
bool cjtag_gpio_is_available(void);
bool cjtag_gpio_is_acquired(void);
bool cjtag_gpio_acquire(uint32_t clock_hz);
void cjtag_gpio_release(void);
void cjtag_gpio_emergency_disable(void);
uint32_t cjtag_gpio_get_clock_hz(void);
void cjtag_gpio_get_supported_frequency_bitmap(uint32_t words[4]);
const jtag_tap_backend_t *cjtag_gpio_tap_backend(void);

bool cjtag_gpio_bind_dmi_stream_backend(jtag_dmi_stream_backend_t *backend);
void cjtag_gpio_bind_continuous_scanner(jtag_dmi_stream_backend_t *backend, bool periodic);
/* Execute packed logical TMS/TDI clocks and return one TDO bit per clock. */
bool cjtag_gpio_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count);

#ifdef PROBEX_CJTAG_FRAME_SCAN
/* Call forget once while the first DMA scan runs, or before returning
 * on an early failure. The callback must only touch software state. */
bool cjtag_gpio_execute_overlap(const uint8_t *cycles, uint8_t *tdo, size_t bit_count, void (*forget)(void));
#endif

/*
 * Re-send the 2-wire entry sequence. Exiting a Type-0..4 reset returns the
 * target to standard 4-pin protocol, so every path that resets the target has
 * to put the link back into OScan1 before the next scan. The TAP backend reset
 * callback performs this activation and synchronizes Idle without appending
 * conventional reset clocks.
 */
bool cjtag_gpio_reenter(void);
bool cjtag_gpio_escape_sequence(uint8_t edges);
bool cjtag_gpio_zero_bit_scans(uint16_t count);
#else
static inline bool cjtag_gpio_is_available(void) { return false; }
static inline bool cjtag_gpio_is_acquired(void) { return false; }
static inline bool cjtag_gpio_acquire(uint32_t clock_hz) { (void)clock_hz; return false; }
static inline void cjtag_gpio_release(void) {}
static inline void cjtag_gpio_emergency_disable(void) {}
static inline uint32_t cjtag_gpio_get_clock_hz(void) { return 0U; }
static inline void cjtag_gpio_get_supported_frequency_bitmap(uint32_t words[4])
{
    words[0] = words[1] = words[2] = words[3] = 0U;
}
static inline const jtag_tap_backend_t *cjtag_gpio_tap_backend(void) { return NULL; }
static inline bool cjtag_gpio_bind_dmi_stream_backend(jtag_dmi_stream_backend_t *backend)
{
    (void)backend;
    return false;
}
static inline void cjtag_gpio_bind_continuous_scanner(jtag_dmi_stream_backend_t *backend, bool periodic)
{
    (void)backend;
    (void)periodic;
}
static inline bool cjtag_gpio_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count)
{
    (void)cycles;
    (void)tdo;
    (void)bit_count;
    return false;
}
static inline bool cjtag_gpio_reenter(void) { return false; }
static inline bool cjtag_gpio_escape_sequence(uint8_t edges) { (void)edges; return false; }
static inline bool cjtag_gpio_zero_bit_scans(uint16_t count) { (void)count; return false; }
#endif

#endif
