/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* OScan1 with two host bits followed by one target bit. */
#include "cjtag_gpio.h"

#include <string.h>

#include "board_hal.h"
#include "board_pins.h"
#include "esp_gpio_fast.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"

#if CONFIG_PROBEX_TWOWIRE_SPI
#include "esp_twowire_spi.h"
#include "driver/pulse_cnt.h"
#include "hal/pcnt_periph.h"
static esp_twowire_spi_t s_cj_spi;
#endif

static bool s_acquired;
static uint32_t s_clock_hz = 100000U;
static uint32_t s_half = 800U;

static inline bool cjtag_rate_ok(uint32_t hz)
{
    if (ESP_PIN_DATA_NOE >= 0 || !hz || hz > ESP_CJTAG_MAX_HZ) return false;
    if (hz < 1000000U) return hz == 100000U || hz == 500000U;
    return hz % 1000000U == 0 && (ESP_CJTAG_BM_W0 & (1U << (hz / 1000000U)));
}

#if CONFIG_PROBEX_TWOWIRE_SPI
/* SPI2 SIO can sample after TCKC rises, when the target may already
 * have released TMSC. Count high TMSC at each rising edge in PCNT.
 * Subtracting the two known host levels leaves exactly one TDO bit. */
#define CJ_COUNT_LIMIT 16384
static pcnt_unit_handle_t s_cj_unit;
static pcnt_channel_handle_t s_cj_channel;
static int s_cj_counter;

/* IDF allocates the unit and owns its lifetime. Resolve the matrix routes
 * once, without assuming unit zero or reading private handle fields. */
static int cjtag_counter_index(void)
{
    int found = -1;
    for (int i = 0; i < PCNT_LL_UNITS_PER_INST; ++i) {
        for (int j = 0; j < PCNT_LL_CHANS_PER_UNIT; ++j) {
            const int edge = soc_pcnt_signals[0].units[i].channels[j].pulse_sig_id_matrix;
            const int level = soc_pcnt_signals[0].units[i].channels[j].ctl_sig_id_matrix;
            if (gpio_ll_get_in_signal_connected_io(&GPIO, edge) != ESP_PIN_TCK ||
                gpio_ll_get_in_signal_connected_io(&GPIO, level) != ESP_PIN_TMS) continue;
            if (found >= 0) return -1;
            found = i;
        }
    }
    return found;
}

/* PCNT counts only up. Ignore the unused high bits in the modulo delta.
 * An ambiguous route uses the IDF handle throughout the scan. */
static inline bool cjtag_counter_read(int index, unsigned *value)
{
    if (__builtin_expect(index >= 0, 1)) {
        *value = pcnt_ll_get_count(PCNT_LL_GET_HW(0), index);
        return true;
    }
    int count;
    if (pcnt_unit_get_count(s_cj_unit, &count) != ESP_OK) return false;
    *value = count;
    return true;
}

static bool cjtag_counter_open(void)
{
    const pcnt_unit_config_t unit = {.low_limit = -1, .high_limit = CJ_COUNT_LIMIT};
    const pcnt_chan_config_t chan = {.edge_gpio_num = ESP_PIN_TCK, .level_gpio_num = ESP_PIN_TMS};
    if (pcnt_new_unit(&unit, &s_cj_unit) != ESP_OK) return false;
    if (pcnt_new_channel(s_cj_unit, &chan, &s_cj_channel) != ESP_OK) goto free_unit;
    if (pcnt_channel_set_edge_action(s_cj_channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                     PCNT_CHANNEL_EDGE_ACTION_HOLD) != ESP_OK ||
        pcnt_channel_set_level_action(s_cj_channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                      PCNT_CHANNEL_LEVEL_ACTION_HOLD) != ESP_OK ||
        pcnt_unit_enable(s_cj_unit) != ESP_OK) goto free_channel;
    if (pcnt_unit_start(s_cj_unit) == ESP_OK) {
        s_cj_counter = cjtag_counter_index();
        return true;
    }
    (void)pcnt_unit_disable(s_cj_unit);
free_channel:
    (void)pcnt_del_channel(s_cj_channel);
free_unit:
    (void)pcnt_del_unit(s_cj_unit);
    return false;
}

static void cjtag_counter_close(void)
{
    (void)pcnt_unit_stop(s_cj_unit);
    (void)pcnt_unit_disable(s_cj_unit);
    (void)pcnt_del_channel(s_cj_channel);
    (void)pcnt_del_unit(s_cj_unit);
}

static bool cjtag_spi_ready(void)
{
    return s_acquired && s_cj_spi.device && !s_cj_spi.faulted && !probex_transport_protocol_reset_pending();
}

static bool cjtag_send(unsigned command, unsigned bits)
{
    if (!cjtag_spi_ready()) return false;
    tw_data_enable(true);
    const bool ok = tw_transfer(&s_cj_spi, command, bits, NULL, 0);
    tw_data_enable(false);
    return ok && !probex_transport_protocol_reset_pending();
}
#else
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

#endif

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
    if (!s_acquired || probex_transport_protocol_reset_pending()) return false;
    /* Escape toggles TMSC while TCKC is held high. */
#if CONFIG_PROBEX_TWOWIRE_SPI
    if (s_cj_spi.faulted) return false;
#else
    esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, true);
#endif
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, true, false);
    bool level = false;
    for (uint8_t i = 0; i < edges; ++i) {
        if (probex_transport_protocol_reset_pending()) break;
        level = !level;
        esp_fast_gpio_set(ESP_PIN_TMS, level);
        esp_delay_cycles(s_half);
    }
    esp_fast_gpio_output(ESP_PIN_TMS, false);
#if CONFIG_PROBEX_TWOWIRE_SPI
    tw_data_enable(false);
#endif
    return !probex_transport_protocol_reset_pending();
}

bool cjtag_gpio_zero_bit_scans(uint16_t count)
{
    if (!s_acquired) return false;
#if CONFIG_PROBEX_TWOWIRE_SPI
    /* 10110, up to three complete scans per command. */
    while (count) {
        const unsigned n = count >= 3U ? 3U : count;
        if (!cjtag_send(0x5ad6U, 5U * n)) return false;
        count -= n;
    }
#else
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, true, true);
    for (uint16_t i = 0; i < count; ++i) {
        esp_fast_gpio_set(ESP_PIN_TMS, true);  tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, false); tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, true);  tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, true);  tckc_pulse_gpio(s_half);
        esp_fast_gpio_set(ESP_PIN_TMS, false); tckc_pulse_gpio(s_half);
    }
    esp_fast_gpio_output(ESP_PIN_TMS, false);
#endif
    return true;
}

bool cjtag_gpio_reenter(void)
{
    if (!s_acquired) return false;
    if (!cjtag_gpio_escape_sequence(6U)) return false;
    if (!cjtag_gpio_zero_bit_scans(1U)) return false;
    if (!cjtag_gpio_escape_sequence(8U)) return false;
    /* Online Activation Packet (OAC=0100, EC=1100, CP) */
#if CONFIG_PROBEX_TWOWIRE_SPI
    return cjtag_send(0x238U, 12U); /* 0x1c4, LSB first */
#else
    const uint16_t activation = 0x01C4U;
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, true, false);
    for (unsigned i = 0; i < 12U; ++i) {
        esp_fast_gpio_set(ESP_PIN_TMS, ((activation >> i) & 1U) != 0U);
        tckc_pulse_gpio(s_half);
    }
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    return true;
#endif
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
    cjtag_gpio_release();
    probex_board_debug_pins_release();
    s_clock_hz = clock_hz;
    s_half = esp_ceil_div_u32(probex_pal_cycles_hz(), 2U * clock_hz);

    esp_fast_gpio_setup_input(ESP_PIN_TDO);
    esp_fast_gpio_setup_input(ESP_PIN_TDI);
#if CONFIG_PROBEX_TWOWIRE_SPI
    if (!tw_open(&s_cj_spi, clock_hz, false)) return false;
    if (!cjtag_counter_open()) {
        tw_close(&s_cj_spi);
        return false;
    }
#else
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, false, false);
    esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, true);
#endif
    s_acquired = true;
    return true;
}

void cjtag_gpio_release(void)
{
    if (!s_acquired) return;
    s_acquired = false;
#if CONFIG_PROBEX_TWOWIRE_SPI
    cjtag_counter_close();
    tw_close(&s_cj_spi);
#else
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_output(ESP_PIN_TCK, false);
#endif
}

void cjtag_gpio_emergency_disable(void) { cjtag_gpio_release(); }
void esp_cjtag_emergency_disable(void) { cjtag_gpio_release(); }

/* Return the two bits in wire order, nTDI then TMS (MSB first). */
static inline unsigned cjtag_pair(const uint8_t *cycles, const uint8_t *tdi,
                                  size_t i, bool exit)
{
    if (cycles) {
        const unsigned sym = (unsigned)cycles[i >> 2] >> ((i & 3U) * 2U);
        return ((~sym & 1U) << 1) | ((sym >> 1) & 1U);
    }
    const bool out = tdi && ((tdi[i >> 3] >> (i & 7U)) & 1U);
    return (!out << 1) | exit;
}

/* One transfer per logical clock, including TX-only scans. The MISO phase
 * is mandatory for the target to own TMSC during the third TCKC pulse. */
static IRAM_ATTR bool cjtag_scan(const uint8_t *cycles, const uint8_t *tdi,
                                 uint8_t *tdo, size_t count, bool exit_on_last)
{
    if (!s_acquired) return false;
    if (!count) return true;
    if (tdo) memset(tdo, 0, (count + 7U) / 8U);
#if CONFIG_PROBEX_TWOWIRE_SPI
    if (!cjtag_spi_ready()) return false;
    const int counter = s_cj_counter;
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    unsigned previous = 0;
    if (tdo && !cjtag_counter_read(counter, &previous)) return false;
    unsigned pair = cjtag_pair(cycles, tdi, 0, exit_on_last && count == 1U);
    tw_configure(pair, 2, NULL, 1);
    /* Keep long scans and the IDF PCNT fallback interruptible. */
    if (count > 1U && count <= 64U && (!tdo || counter >= 0)) tw_guard_begin(&s_cj_spi);
    tw_data_enable(true);
    if (!tw_launch(&s_cj_spi)) goto fail;
    unsigned sample = 0;
    for (size_t i = 0; i < count; ++i) {
        /* Account for the two driven levels while the transfer is active.
         * Keep this arithmetic ahead of the APB wait in optimized builds. */
        unsigned expected = previous + (pair >> 1) + (pair & 1U);
        __asm__ volatile ("" : "+r" (expected));
        const unsigned last = pair;
        const bool more = i + 1U < count;
        if (more) pair = cjtag_pair(cycles, tdi, i + 1U, exit_on_last && i + 2U == count);
        const bool changed = pair != last;
        if (changed) {
            hw->user2.val = (spi_user2_reg_t){
                .usr_command_bitlen = 1, .usr_command_value = pair << 6,
                .mst_rempty_err_end_en = 1,
            }.val;
        }
        if (!tw_wait(&s_cj_spi)) goto fail;
        if (changed && !tw_sync(&s_cj_spi)) goto fail;
        if (tdo) {
            if (!cjtag_counter_read(counter, &previous)) goto fail;
            sample = (previous - expected) & (CJ_COUNT_LIMIT - 1U);
            if (sample > 1U) goto fail;
        }
        if (__builtin_expect(more, 1) && !tw_trigger(&s_cj_spi, false)) goto fail;
        if (sample) tdo[i >> 3] |= (uint8_t)(1U << (i & 7U));
    }
    tw_data_enable(false);
    tw_guard_end(&s_cj_spi);
#else
    for (size_t i = 0; i < count; ++i) {
        if ((i & 31U) == 0U && probex_transport_protocol_reset_pending()) return false;
        const unsigned pair = cjtag_pair(cycles, tdi, i, exit_on_last && i + 1U == count);
        const bool sample = oscan1_bit_gpio(pair & 1U, !(pair & 2U), s_half);
        if (tdo && sample) tdo[i >> 3] |= (uint8_t)(1U << (i & 7U));
    }
#endif
    return !probex_transport_protocol_reset_pending();
#if CONFIG_PROBEX_TWOWIRE_SPI
fail:
    tw_data_enable(false);
    s_cj_spi.faulted = true;
    tw_guard_end(&s_cj_spi);
    return false;
#endif
}

IRAM_ATTR bool cjtag_gpio_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count)
{
    if (!cycles && bit_count) return false;
    return cjtag_scan(cycles, NULL, tdo, bit_count, false);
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
    return cjtag_scan(NULL, tdi, tdo, bit_count, exit_on_last);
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
