/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Direct-wired OScan1. The target drives TMSC in phase three. */
#include "cjtag_gpio.h"

#include <string.h>

#include "board_hal.h"
#include "board_pins.h"
#include "esp_gpio_fast.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"

static bool s_acquired;
static uint32_t s_clock_hz = 100000U;
static uint32_t s_half = 800U;

static inline bool cjtag_rate_ok(uint32_t hz)
{
    return ESP_PIN_DATA_NOE < 0 && (hz == 100000U || hz == 500000U || hz == 1000000U);
}

static inline IRAM_ATTR void tckc_pulse_gpio(uint32_t half)
{
    esp_fast_gpio_set(ESP_PIN_TCK, false);
    if (half > 16U) esp_delay_cycles(half);
    esp_fast_gpio_set(ESP_PIN_TCK, true);
    if (half > 16U) esp_delay_cycles(half);
}

static inline IRAM_ATTR bool oscan1_bit_gpio(bool tms, bool tdi, uint32_t half)
{
    esp_fast_gpio_set(ESP_PIN_TCK, false);
    esp_fast_gpio_set(ESP_PIN_TMS, !tdi);
    esp_fast_gpio_output(ESP_PIN_TMS, true);
    if (half > 16U) esp_delay_cycles(half);
    esp_fast_gpio_set(ESP_PIN_TCK, true);
    if (half > 16U) esp_delay_cycles(half);

    esp_fast_gpio_set(ESP_PIN_TCK, false);
    esp_fast_gpio_set(ESP_PIN_TMS, tms);
    if (half > 16U) esp_delay_cycles(half);
    esp_fast_gpio_set(ESP_PIN_TCK, true);
    if (half > 16U) esp_delay_cycles(half);

    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_set(ESP_PIN_TCK, false);
    if (half > 16U) esp_delay_cycles(half);
    const bool tdo = esp_fast_gpio_get(ESP_PIN_TMS);
    esp_fast_gpio_set(ESP_PIN_TCK, true);
    if (half > 16U) esp_delay_cycles(half);
    return tdo;
}

bool cjtag_gpio_is_available(void) { return ESP_PIN_DATA_NOE < 0; }
bool cjtag_gpio_is_acquired(void) { return s_acquired; }
uint32_t cjtag_gpio_get_clock_hz(void) { return s_acquired ? s_clock_hz : 0U; }

void cjtag_gpio_get_supported_frequency_bitmap(uint32_t words[4])
{
    words[0] = cjtag_gpio_is_available() ? ESP_CJTAG_BM_W0 : 0;
    words[1] = 0U;
    words[2] = 0U;
    words[3] = cjtag_gpio_is_available() ? ESP_FREQ_BM_W3 : 0;
}

bool cjtag_gpio_escape_sequence(uint8_t edges)
{
    if (!s_acquired) return false;
    /* Escape toggles TMSC while TCKC is held high. */
    esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, true);
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, true, false);
    bool level = false;
    for (uint8_t i = 0; i < edges; ++i) {
        level = !level;
        esp_fast_gpio_set(ESP_PIN_TMS, level);
        esp_delay_cycles(s_half);
    }
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    return true;
}

bool cjtag_gpio_zero_bit_scans(uint16_t count)
{
    if (!s_acquired) return false;
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, true, true);
    for (uint16_t i = 0; i < count; ++i) {
        esp_fast_gpio_set(ESP_PIN_TMS, true);  tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, false); tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, true);  tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, true);  tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, false); tckc_pulse_gpio(s_half);
    }
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    return true;
}

bool cjtag_gpio_reenter(void)
{
    if (!s_acquired) return false;
    if (!cjtag_gpio_escape_sequence(6U)) return false;
    if (!cjtag_gpio_zero_bit_scans(1U)) return false;
    if (!cjtag_gpio_escape_sequence(8U)) return false;
    /* Online Activation Packet (OAC=0100, EC=1100, CP) */
    const uint16_t activation = 0x01C4U;
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, true, false);
    for (unsigned i = 0; i < 12U; ++i) {
        esp_fast_gpio_set(ESP_PIN_TMS, ((activation >> i) & 1U) != 0U);
        tckc_pulse_gpio(s_half);
    }
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    return true;
}

bool cjtag_gpio_acquire(uint32_t clock_hz)
{
    if (!cjtag_rate_ok(clock_hz) || !probex_board_voltage_matched_for_debug() ||
        probex_transport_protocol_reset_pending()) {
        return false;
    }
    if (probex_pin_require(PROBEX_PIN_CJTAG) != PROBER_STATUS_OK) {
        return false;
    }
    probex_board_debug_pins_release();
    s_clock_hz = clock_hz;
    s_half = esp_ceil_div_u32(probex_pal_cycles_hz(), 2U * clock_hz);

    esp_fast_gpio_setup_input(ESP_PIN_TDO);
    esp_fast_gpio_setup_input(ESP_PIN_TDI);
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, false, false);
    esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, true);
    s_acquired = true;
    return true;
}

void cjtag_gpio_release(void)
{
    if (!s_acquired) return;
    s_acquired = false;
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_output(ESP_PIN_TCK, false);
}

void cjtag_gpio_emergency_disable(void) { cjtag_gpio_release(); }
void esp_cjtag_emergency_disable(void) { cjtag_gpio_release(); }

IRAM_ATTR bool cjtag_gpio_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count)
{
    if (!s_acquired || (!cycles && bit_count > 0U)) return false;
    if (tdo && bit_count > 0U) {
        memset(tdo, 0, (bit_count + 7U) / 8U);
    }
    for (size_t i = 0; i < bit_count; ++i) {
        if ((i & 31U) == 0U && probex_transport_protocol_reset_pending()) return false;
        const uint8_t sym = (cycles[i >> 2] >> ((i & 3U) * 2U)) & 3U;
        const bool sample = oscan1_bit_gpio((sym & 2U) != 0U, (sym & 1U) != 0U, s_half);
        if (tdo && sample) tdo[i >> 3] |= (uint8_t)(1U << (i & 7U));
    }
    return true;
}

static bool cjtag_tap_clock(bool tms, bool tdi, bool *tdo)
{
    if (!s_acquired || probex_transport_protocol_reset_pending()) return false;
    const uint8_t sym = (uint8_t)((tdi ? 1U : 0U) | (tms ? 2U : 0U));
    uint8_t rx = 0U;
    if (!cjtag_gpio_execute(&sym, tdo ? &rx : NULL, 1U)) return false;
    if (tdo) *tdo = (rx & 1U) != 0U;
    return true;
}

static bool cjtag_tap_shift(const uint8_t *tdi, uint8_t *tdo, size_t bit_count, bool exit_on_last)
{
    if (!s_acquired) return false;
    if (tdo && bit_count > 0U) memset(tdo, 0, (bit_count + 7U) / 8U);
    for (size_t i = 0; i < bit_count; ++i) {
        if ((i & 31U) == 0U && probex_transport_protocol_reset_pending()) return false;
        const bool out = tdi ? (((tdi[i >> 3] >> (i & 7U)) & 1U) != 0U) : false;
        const bool tms = exit_on_last && (i + 1U == bit_count);
        const bool in = oscan1_bit_gpio(tms, out, s_half);
        if (tdo && in) tdo[i >> 3] |= (uint8_t)(1U << (i & 7U));
    }
    return true;
}

static const jtag_tap_backend_t s_cjtag_tap_backend = {
    .reset = cjtag_gpio_reenter,
    .clock = cjtag_tap_clock,
    .shift = cjtag_tap_shift,
};

const jtag_tap_backend_t *cjtag_gpio_tap_backend(void) { return &s_cjtag_tap_backend; }

bool cjtag_gpio_bind_dmi_stream_backend(jtag_dmi_stream_backend_t *backend)
{
    (void)backend;
    return false;
}

void cjtag_gpio_bind_continuous_scanner(jtag_dmi_stream_backend_t *backend, bool periodic)
{
    (void)backend; (void)periodic;
}
