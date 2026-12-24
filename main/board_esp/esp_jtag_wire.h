/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef PROBEX_ESP_JTAG_WIRE_H
#define PROBEX_ESP_JTAG_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Minimum wait only, for DMI and JTAG-DP scans that end in Run-Test/Idle.
 * The caller supplies a zero-initialized packed frame (40, 41 or 46 TCK). */
bool esp_jtag_scan_rti(const uint8_t *frame, uint8_t *captured, unsigned clocks, uint32_t min_idle);
void esp_jtag_release(void);
bool esp_jtag_select_gpio(void);
bool esp_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t count);

#endif
