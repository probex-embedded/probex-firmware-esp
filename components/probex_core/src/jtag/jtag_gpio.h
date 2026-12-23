/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef JTAG_GPIO_H
#define JTAG_GPIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "jtag_dmi_backend.h"
#include "jtag_tap.h"

/* Four-wire IEEE 1149.1 backend for the shared TAP layer. */
const jtag_tap_backend_t *jtag_gpio_tap_backend(void);

bool jtag_gpio_is_available(void);
void jtag_gpio_set_compatibility_shifts(bool enabled);
bool jtag_gpio_acquire(uint32_t clock_hz, bool arm);
void jtag_gpio_release(void);
void jtag_gpio_emergency_disable(void);
bool jtag_gpio_clock(bool tms, bool tdi);
bool jtag_gpio_repeat(bool tms, bool tdi, size_t count);
bool jtag_gpio_sequence(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool tms, bool *handled);
bool jtag_gpio_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count);
bool jtag_gpio_rtt_read_sba(uint8_t tdo[6], uint32_t idle);
bool jtag_gpio_shift(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool exit_on_last);
bool jtag_gpio_scan_ir_5(uint8_t tdi, uint8_t *tdo);
bool jtag_gpio_scan_dr_8(uint8_t tdi, uint8_t *tdo);
bool jtag_gpio_scan_dr_41_idle(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles);
bool jtag_gpio_scan_dr_41_idle_data(const uint8_t tdi[6], uint8_t tdo[5], uint32_t additional_idle_cycles);
bool jtag_gpio_scan_dr_41_idle_status(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles);
bool jtag_gpio_bind_dmi_stream_backend(jtag_dmi_stream_backend_t *backend);
uint32_t jtag_gpio_get_clock_hz(void);
uint32_t jtag_gpio_get_cpu_clock_hz(void);
void jtag_gpio_get_supported_frequency_bitmap(uint32_t words[4]);

#endif
