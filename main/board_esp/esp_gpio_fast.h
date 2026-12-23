/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_ESP_GPIO_FAST_H
#define PROBEX_ESP_GPIO_FAST_H

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_rom_gpio.h"
#include "hal/gpio_ll.h"
#include "probex_pal.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_sig_map.h"

/* Single-instruction register writes for bank-0 GPIOs (< 32, covering all
 * default ESP32-C6 debug/SPI/reset pins) with safe gpio_ll fallback for >= 32. */
static inline IRAM_ATTR void esp_fast_gpio_set(int pin, bool high)
{
    if (__builtin_expect((unsigned)pin < 32U, 1)) {
        const uint32_t mask = 1U << (unsigned)pin;
        if (high) {
            GPIO.out_w1ts.val = mask;
        } else {
            GPIO.out_w1tc.val = mask;
        }
        return;
    }
    gpio_ll_set_level(&GPIO, (gpio_num_t)pin, high ? 1 : 0);
}

static inline IRAM_ATTR bool esp_fast_gpio_get(int pin)
{
    return gpio_ll_get_level(&GPIO, (gpio_num_t)pin) != 0;
}

static inline IRAM_ATTR void esp_fast_gpio_output(int pin, bool enable)
{
    if (__builtin_expect((unsigned)pin < 32U, 1)) {
        const uint32_t mask = 1U << (unsigned)pin;
        if (enable) {
            GPIO.enable_w1ts.enable_w1ts = mask;
        } else {
            GPIO.enable_w1tc.enable_w1tc = mask;
        }
        return;
    }
    if (enable) {
        gpio_ll_output_enable(&GPIO, (gpio_num_t)pin);
    } else {
        gpio_ll_output_disable(&GPIO, (gpio_num_t)pin);
    }
}

/* Claim the pad only on mode changes, never per bit. IDF's peripheral
 * teardown can leave its matrix data source selected after tri-stating OE. */
static inline void esp_fast_gpio_setup_bidir(int pin, bool initial_out, bool initial_high)
{
    if (pin < 0) return;
    (void)gpio_output_disable((gpio_num_t)pin); /* Select software OE, high-Z first. */
    esp_fast_gpio_set(pin, initial_high);
    gpio_ll_set_output_signal_matrix_source(&GPIO, pin, SIG_GPIO_OUT_IDX, false);
    gpio_ll_od_disable(&GPIO, (gpio_num_t)pin);
    gpio_ll_pullup_dis(&GPIO, (gpio_num_t)pin);
    gpio_ll_pulldown_dis(&GPIO, (gpio_num_t)pin);
    gpio_ll_input_enable(&GPIO, (gpio_num_t)pin);
    if (initial_out) esp_fast_gpio_output(pin, true);
}

static inline void esp_fast_gpio_setup_input(int pin)
{
    esp_fast_gpio_setup_bidir(pin, false, false);
}

static inline IRAM_ATTR void esp_delay_cycles_until(uint32_t deadline)
{
    while ((int32_t)(probex_pal_cycles32_now() - deadline) < 0) {
    }
}

static inline IRAM_ATTR void esp_delay_cycles(uint32_t cycles)
{
    const uint32_t deadline = probex_pal_cycles32_now() + cycles;
    esp_delay_cycles_until(deadline);
}

static inline uint32_t esp_ceil_div_u32(uint32_t value, uint32_t divisor)
{
    return (value / divisor) + ((value % divisor) != 0U ? 1U : 0U);
}

#endif /* PROBEX_ESP_GPIO_FAST_H */
