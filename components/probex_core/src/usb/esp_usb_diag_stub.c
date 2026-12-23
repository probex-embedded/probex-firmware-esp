/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <string.h>

#include "probex_pal.h"
#include "probex_usb.h"

/* Minimal diagnostics provider for tunnel_control.c when USB Vendor Bulk is
 * not enabled (e.g. ESP32-C6 TCP-over-Wi-Fi builds). */
void probex_usb_get_diagnostics(probex_usb_diagnostics_t *diagnostics)
{
    if (!diagnostics) {
        return;
    }
    memset(diagnostics, 0, sizeof(*diagnostics));
    const uint64_t ticks = probex_pal_timer_ticks();
    const uint32_t hz = probex_pal_timer_hz();
    diagnostics->uptime_ms = hz ? (uint32_t)((ticks * 1000ULL) / hz) : 0U;
    diagnostics->reset_flags = probex_pal_take_reset_flags();
}
