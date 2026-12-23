/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_ESP_STATUS_LED_H
#define PROBEX_ESP_STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

#include "board_hal.h"

/** Initialize the status LED (WS2812 over RMT TX or plain GPIO). Idempotent. */
bool probex_esp_status_led_init(void);

/** Refresh LED color/pattern from current Wi-Fi, TCP, debug, and error states.
 *  Call periodically (e.g. every 50 ms) from the housekeeping task. */
void probex_esp_status_led_poll(void);

/** Mark or clear a latched fatal/service error state (e.g. TCP bind failure). */
void probex_esp_status_led_set_error(bool error);

/** Brightness accessors for ProbeX control opcode 0x28 (0..100%). */
uint8_t probex_esp_status_led_get_brightness(void);
void probex_esp_status_led_set_brightness(uint8_t percent);

/** Logical state accessor for ProbeX control opcode 0x29. */
probex_status_led_state_t probex_esp_status_led_get_state(void);

#endif /* PROBEX_ESP_STATUS_LED_H */
