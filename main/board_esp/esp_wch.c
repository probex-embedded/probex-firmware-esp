/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Direct, open-drain SDI and bare-wire RVSWD for ESP32-C6. */
#include "board_hal.h"
#include "board_pins.h"
#if CONFIG_PROBEX_TWOWIRE_SPI
#include "esp_twowire_spi.h"
#else
#include "driver/dedic_gpio.h"
#include "hal/dedic_gpio_cpu_ll.h"
#endif
#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "esp_cpu.h"
#include "esp_gpio_fast.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"
#include "wch_rvswd.h"
#include "wch_sdi.h"

#include <string.h>

#define WCH_RMT_RES_HZ 80000000U /* 12.5 ns tick */

enum esp_wch_wire { WCH_PARKED = 0, WCH_SDI, WCH_RVSWD };

static volatile enum esp_wch_wire s_owner;
static uint32_t s_rvswd_half;
static bool s_rvswd_narrow;

/* The GPIO matrix inverts TX so a stopped channel (0) releases the
 * open-drain pad, including before the first transfer. RX sees the pad. */
enum { SDI_PULL_LOW = 1, SDI_RELEASE = 0 };

typedef struct {
    uint32_t resolution_hz, idle_ns;
    uint16_t short_low, long_low, threshold, end_high;
    uint16_t reset_half, reset_high_half;
    uint16_t slots[WCH_SDI_FRAME_SLOTS];
} sdi_timing_t;
static sdi_timing_t s_sdi;

static void sdi_set_timing(uint32_t hz)
{
    /* Keep 256T within the 15-bit RMT duration field. At 100 and 500 kHz
     * divide the 80 MHz source by 10 and 2 respectively. */
    const uint32_t res = hz < 1000000U ? 80U * hz : WCH_RMT_RES_HZ;
    s_sdi.resolution_hz = res;
    s_sdi.short_low = esp_ceil_div_u32(9U * res, 8U * hz);
    s_sdi.long_low = esp_ceil_div_u32(7U * res, hz);
    s_sdi.threshold = esp_ceil_div_u32(4U * res, hz);
    s_sdi.end_high = esp_ceil_div_u32(20U * res, hz);
    s_sdi.reset_half = (256ULL * res + hz - 1U) / hz;
    s_sdi.reset_high_half = esp_ceil_div_u32(18U * res, hz);
    /* RX starts before TX. Leave time for driver submission at fast rates. */
    s_sdi.idle_ns = (64000000000ULL + hz - 1U) / hz;
    if (s_sdi.idle_ns < 40000U) s_sdi.idle_ns = 40000U;

    /* Round cumulative 12T boundaries up once at setup. Fractional ticks
     * carry across slots instead of making 9 MHz identical to 10 MHz. */
    const uint32_t whole = 12U * res / hz;
    const uint32_t remainder = 12U * res % hz;
    uint32_t carry = hz - 1U;
    for (unsigned i = 0; i < WCH_SDI_FRAME_SLOTS; ++i) {
        carry += remainder;
        s_sdi.slots[i] = whole + (carry >= hz);
        if (carry >= hz) carry -= hz;
    }
}

static bool s_rmt_active;
static rmt_channel_handle_t s_rmt_tx;
static rmt_channel_handle_t s_rmt_rx;
static rmt_encoder_handle_t s_rmt_copy_enc;
static SemaphoreHandle_t s_rmt_rx_sem;
static volatile size_t s_rmt_rx_count;
static rmt_symbol_word_t s_rmt_rx_syms[48];
static rmt_symbol_word_t s_rmt_tx_syms[42]; /* IDF may own input until TX stops. */

static bool IRAM_ATTR rmt_rx_done_cb(rmt_channel_handle_t rx_chan,
                                     const rmt_rx_done_event_data_t *edata,
                                     void *user_ctx)
{
    (void)rx_chan; (void)user_ctx;
    s_rmt_rx_count = edata->num_symbols;
    BaseType_t woken = pdFALSE;
    if (s_rmt_rx_sem) xSemaphoreGiveFromISR(s_rmt_rx_sem, &woken);
    return woken == pdTRUE;
}

static void sdi_rmt_deinit(void)
{
    s_rmt_active = false;
    if (s_rmt_tx) { (void)rmt_disable(s_rmt_tx); (void)rmt_del_channel(s_rmt_tx); s_rmt_tx = NULL; }
    if (s_rmt_rx) { (void)rmt_disable(s_rmt_rx); (void)rmt_del_channel(s_rmt_rx); s_rmt_rx = NULL; }
    if (s_rmt_copy_enc) { (void)rmt_del_encoder(s_rmt_copy_enc); s_rmt_copy_enc = NULL; }
    (void)gpio_output_disable(ESP_PIN_TMS);
    (void)gpio_od_disable(ESP_PIN_TMS);
    (void)gpio_pullup_dis(ESP_PIN_TMS);
}

static bool sdi_rmt_init(void)
{
    if (!s_rmt_rx_sem) s_rmt_rx_sem = xSemaphoreCreateBinary();
    if (!s_rmt_rx_sem) return false;

    esp_fast_gpio_setup_input(ESP_PIN_TMS);
    (void)gpio_set_level(ESP_PIN_TMS, 1);
    (void)gpio_pullup_en(ESP_PIN_TMS);
    (void)gpio_od_enable(ESP_PIN_TMS);
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = (gpio_num_t)ESP_PIN_TMS,
        .clk_src = RMT_CLK_SRC_DEFAULT, /* 80 MHz PLL_F80M on ESP32-C6 */
        .resolution_hz = s_sdi.resolution_hz,
        .mem_block_symbols = 48,
        .trans_queue_depth = 2,
        .flags = {.invert_out = 1, .init_level = SDI_RELEASE},
    };
    if (rmt_new_tx_channel(&tx_cfg, &s_rmt_tx) != ESP_OK) {
        goto fail;
    }
    /* gpio_config(OUTPUT) here would detach the TX matrix signal. */
    rmt_rx_channel_config_t rx_cfg = {
        .gpio_num = (gpio_num_t)ESP_PIN_TMS,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = s_sdi.resolution_hz,
        .mem_block_symbols = 48,
    };
    if (rmt_new_rx_channel(&rx_cfg, &s_rmt_rx) != ESP_OK) {
        goto fail;
    }
    rmt_rx_event_callbacks_t cbs = {.on_recv_done = rmt_rx_done_cb};
    rmt_copy_encoder_config_t enc_cfg = {};
    if (rmt_rx_register_event_callbacks(s_rmt_rx, &cbs, NULL) != ESP_OK ||
        rmt_new_copy_encoder(&enc_cfg, &s_rmt_copy_enc) != ESP_OK ||
        rmt_enable(s_rmt_rx) != ESP_OK || rmt_enable(s_rmt_tx) != ESP_OK) goto fail;
    s_rmt_active = true;
    return true;
fail:
    sdi_rmt_deinit();
    return false;
}

static inline bool wch_active(enum esp_wch_wire wire)
{
    return s_owner == wire && !probex_transport_protocol_reset_pending();
}

#if CONFIG_PROBEX_TWOWIRE_SPI
static esp_twowire_spi_t s_rv_spi;
#else
/* Dedicated GPIO uses CPU-local CSRs on the single-core C6. Reserve
 * channels through IDF and touch only the assigned bits, including OE. */
static dedic_gpio_bundle_handle_t s_rv_bundle;
static uint32_t s_rv_clk, s_rv_out, s_rv_in;

static inline IRAM_ATTR void rvswd_output(bool enable)
{
    if (enable) RV_SET_CSR(CSR_GPIO_OEN_USER, s_rv_out);
    else RV_CLEAR_CSR(CSR_GPIO_OEN_USER, s_rv_out);
}

static inline IRAM_ATTR void rvswd_data(bool high)
{
    if (high) RV_SET_CSR(CSR_GPIO_OUT_USER, s_rv_out);
    else RV_CLEAR_CSR(CSR_GPIO_OUT_USER, s_rv_out);
}

static inline IRAM_ATTR void rvswd_clock(bool high)
{
    if (high) RV_SET_CSR(CSR_GPIO_OUT_USER, s_rv_clk);
    else RV_CLEAR_CSR(CSR_GPIO_OUT_USER, s_rv_clk);
}

static bool rvswd_init(void)
{
    const int pins[] = {ESP_PIN_TCK, ESP_PIN_TMS};
    const dedic_gpio_bundle_config_t cfg = {
        .gpio_array = pins, .array_size = 2, .flags = {.in_en = 1, .out_en = 1},
    };
    /* Bundle creation enables both outputs. Hold the pads until CLK is high
     * and DATA is released to avoid a low pulse during mux selection. */
    esp_fast_gpio_setup_input(ESP_PIN_TMS);
    esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, true);
    if (gpio_hold_en(ESP_PIN_TMS) != ESP_OK) goto fail;
    if (gpio_hold_en(ESP_PIN_TCK) != ESP_OK) goto release_data;
    if (dedic_gpio_new_bundle(&cfg, &s_rv_bundle) != ESP_OK) goto release_clock;
    uint32_t out, in;
    dedic_gpio_get_out_offset(s_rv_bundle, &out);
    dedic_gpio_get_in_offset(s_rv_bundle, &in);
    s_rv_clk = 1U << out;
    s_rv_out = 2U << out;
    s_rv_in = 2U << in;
    rvswd_output(false);
    rvswd_clock(true);
    gpio_hold_dis(ESP_PIN_TCK);
    gpio_hold_dis(ESP_PIN_TMS);
    return true;
release_clock:
    gpio_hold_dis(ESP_PIN_TCK);
release_data:
    gpio_hold_dis(ESP_PIN_TMS);
fail:
    esp_fast_gpio_output(ESP_PIN_TCK, false);
    return false;
}

#endif

static probex_status_t wch_start(enum esp_wch_wire wire, uint32_t bit_hz, bool narrow)
{
    if (ESP_PIN_DATA_NOE >= 0) return PROBER_STATUS_UNAVAILABLE;
    if (!probex_board_voltage_matched_for_debug()) return PROBER_STATUS_SAFETY_INTERLOCK;
    if (probex_pin_require(PROBEX_PIN_WCH) != PROBER_STATUS_OK) return PROBER_STATUS_RESOURCE_CONFLICT;
    const uint32_t hz = probex_pal_cycles_hz();
    if (!hz || !bit_hz) return PROBER_STATUS_UNAVAILABLE;

    const uint32_t irq = probex_pal_irq_lock();
    if (probex_transport_protocol_reset_pending()) {
        probex_pal_irq_unlock(irq);
        return PROBER_STATUS_CANCELLED;
    }
    if (s_owner != WCH_PARKED) {
        probex_pal_irq_unlock(irq);
        return PROBER_STATUS_RESOURCE_CONFLICT;
    }
    s_owner = wire;
    probex_pal_irq_unlock(irq);

    if (wire == WCH_SDI) {
        esp_fast_gpio_setup_input(ESP_PIN_TCK);
        sdi_set_timing(bit_hz);
        if (!sdi_rmt_init()) {
            s_owner = WCH_PARKED;
            return PROBER_STATUS_UNAVAILABLE;
        }
    } else {
        s_rvswd_half = esp_ceil_div_u32(hz, 2U * bit_hz);
        s_rvswd_narrow = narrow;
#if CONFIG_PROBEX_TWOWIRE_SPI
        if (!tw_open(&s_rv_spi, bit_hz, true)) {
#else
        if (!rvswd_init()) {
#endif
            s_owner = WCH_PARKED;
            return PROBER_STATUS_UNAVAILABLE;
        }
    }
    return PROBER_STATUS_OK;
}

static void wch_stop(enum esp_wch_wire wire)
{
    const uint32_t irq = probex_pal_irq_lock();
    if (s_owner != wire) {
        probex_pal_irq_unlock(irq);
        return;
    }
    s_owner = WCH_PARKED;
    probex_pal_irq_unlock(irq);

    if (s_rmt_active) sdi_rmt_deinit();
#if CONFIG_PROBEX_TWOWIRE_SPI
    tw_close(&s_rv_spi);
#else
    if (s_rv_bundle) {
        rvswd_output(false);
        (void)dedic_gpio_del_bundle(s_rv_bundle);
        s_rv_bundle = NULL;
    }
#endif
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_output(ESP_PIN_TCK, false);
#if ESP_PIN_DATA_NOE >= 0
    esp_fast_gpio_set(ESP_PIN_DATA_NOE, true);
#endif
}

void esp_wch_emergency_disable(void)
{
    wch_stop(s_owner);
}

static bool sdi_host_bit(unsigned slot, uint8_t address, bool write, bool bypass, uint32_t payload)
{
    const unsigned hdr = bypass ? 1U : WCH_SDI_HEADER_SLOTS;
    if (slot == 0U) return !bypass;
    if (slot < hdr) return (slot == 8U) ? write : (((address >> (7U - slot)) & 1U) != 0U);
    return !write || (((payload >> (31U - (slot - hdr))) & 1U) != 0U);
}

static probex_status_t sdi_exchange_rmt(uint8_t address, uint32_t payload, uint32_t *read, bool bypass)
{
    const unsigned hdr = bypass ? 1U : WCH_SDI_HEADER_SLOTS;
    const unsigned total_bits = hdr + 32U;
    rmt_symbol_word_t *tx_syms = s_rmt_tx_syms;
    for (unsigned slot = 0; slot < total_bits; ++slot) {
        const bool short_p = sdi_host_bit(slot, address, !read, bypass, payload);
        const uint16_t low = short_p ? s_sdi.short_low : s_sdi.long_low;
        tx_syms[slot] = (rmt_symbol_word_t){
            .level0 = SDI_PULL_LOW, .duration0 = low, .level1 = SDI_RELEASE,
            .duration1 = (slot + 1U == total_bits) ? s_sdi.end_high : s_sdi.slots[slot] - low,
        };
    }

    if (read) {
        (void)xSemaphoreTake(s_rmt_rx_sem, 0);
        s_rmt_rx_count = 0U;
        rmt_receive_config_t rcfg = {
            .signal_range_min_ns = 30U,
            .signal_range_max_ns = s_sdi.idle_ns,
        };
        if (rmt_receive(s_rmt_rx, s_rmt_rx_syms, sizeof(s_rmt_rx_syms), &rcfg) != ESP_OK) {
            return PROBER_STATUS_IO_FAULT;
        }
    }

    rmt_transmit_config_t tcfg = {.flags.eot_level = SDI_RELEASE};
    if (rmt_transmit(s_rmt_tx, s_rmt_copy_enc, tx_syms, total_bits * sizeof(tx_syms[0]), &tcfg) != ESP_OK ||
        rmt_tx_wait_all_done(s_rmt_tx, 50) != ESP_OK) {
        return PROBER_STATUS_IO_FAULT;
    }

    if (read) {
        if (xSemaphoreTake(s_rmt_rx_sem, pdMS_TO_TICKS(50)) != pdTRUE) return PROBER_STATUS_TIMEOUT;
        const size_t count = s_rmt_rx_count;
        if (count > sizeof(s_rmt_rx_syms) / sizeof(s_rmt_rx_syms[0])) return PROBER_STATUS_IO_FAULT;
        /* RX may begin with idle high. Consume actual low pulses. */
        unsigned lows = 0;
        uint32_t val = 0;
        for (size_t i = 0; i < count; ++i) {
            const rmt_symbol_word_t r = s_rmt_rx_syms[i];
            for (unsigned half = 0; half < 2; ++half) {
                unsigned dur = half ? r.duration1 : r.duration0;
                unsigned high = half ? r.level1 : r.level0;
                if (!dur || high) continue;
                if (lows >= total_bits || dur >= s_sdi.slots[lows]) return PROBER_STATUS_IO_FAULT;
                const bool bit = dur < s_sdi.threshold;
                /* A slow pull-up can turn every short pulse into a zero.
                 * Verify the known request before accepting any reply. */
                if (lows < hdr) {
                    if (bit != sdi_host_bit(lows, address, false, bypass, 0U)) return PROBER_STATUS_IO_FAULT;
                    /* BYPASS has only a long header pulse. Reject a rise
                     * delay that would stretch a short pulse past 4T. */
                    if (bypass && dur + s_sdi.short_low >= (unsigned)s_sdi.long_low + s_sdi.threshold)
                        return PROBER_STATUS_IO_FAULT;
                } else {
                    val = (val << 1) | bit;
                }
                ++lows;
            }
        }
        if (lows != total_bits) return PROBER_STATUS_IO_FAULT;
        *read = val;
    }
    return PROBER_STATUS_OK;
}

static probex_status_t sdi_exchange(uint8_t address, uint32_t payload, uint32_t *read, bool bypass)
{
    /* Keep servicing the transport between long sub-MHz frames. */
    if (s_sdi.resolution_hz < WCH_RMT_RES_HZ) probex_transport_poll_during_transfer();
    if (!wch_active(WCH_SDI)) return PROBER_STATUS_CANCELLED;
    const probex_status_t st = sdi_exchange_rmt(address, payload, read, bypass);
    if (st != PROBER_STATUS_OK) wch_stop(WCH_SDI);
    return st;
}

probex_status_t probex_wch_sdi_start(uint32_t reference_hz)
{
    if (!wch_sdi_clock_supported(reference_hz)) return PROBER_STATUS_INVALID_ARGUMENT;
    return wch_start(WCH_SDI, reference_hz, false);
}
void probex_wch_sdi_stop(void) { wch_stop(WCH_SDI); }
void probex_wch_sdi_set_frame_delay(uint32_t delay_us) { (void)delay_us; }

probex_status_t probex_wch_sdi_reset(void)
{
    if (!wch_active(WCH_SDI)) return PROBER_STATUS_CANCELLED;
    s_rmt_tx_syms[0] = (rmt_symbol_word_t){
        .level0 = SDI_PULL_LOW, .duration0 = s_sdi.reset_half,
        .level1 = SDI_PULL_LOW, .duration1 = s_sdi.reset_half,
    };
    s_rmt_tx_syms[1] = (rmt_symbol_word_t){
        .level0 = SDI_RELEASE, .duration0 = s_sdi.reset_high_half,
        .level1 = SDI_RELEASE, .duration1 = s_sdi.reset_high_half,
    };
    rmt_transmit_config_t cfg = {.flags.eot_level = SDI_RELEASE};
    if (rmt_transmit(s_rmt_tx, s_rmt_copy_enc, s_rmt_tx_syms, 2 * sizeof(*s_rmt_tx_syms), &cfg) != ESP_OK ||
        rmt_tx_wait_all_done(s_rmt_tx, 50) != ESP_OK) {
        wch_stop(WCH_SDI);
        return PROBER_STATUS_IO_FAULT;
    }
    return PROBER_STATUS_OK;
}

probex_status_t probex_wch_sdi_frame(uint8_t address, uint32_t payload, uint32_t *read, uint32_t *status_data)
{
    if (address >= 0x80U) return PROBER_STATUS_INVALID_ARGUMENT;
    const probex_status_t st = sdi_exchange(address, payload, read, false);
    return (st == PROBER_STATUS_OK && status_data) ? sdi_exchange(0x16U, 0U, status_data, false) : st;
}
probex_status_t probex_wch_sdi_bypass_read(uint32_t *read) { return read ? sdi_exchange(0U, 0U, read, true) : PROBER_STATUS_INVALID_ARGUMENT; }
probex_status_t probex_wch_sdi_bypass_write(uint32_t payload) { return sdi_exchange(0U, payload, NULL, true); }

probex_status_t probex_wch_sdi_data0_batch(uint32_t *read, const uint8_t *write, size_t words, uint32_t *abstractcs)
{
    if (words > WCH_SDI_BATCH_WORDS || (words && (read != NULL) == (write != NULL))) return PROBER_STATUS_INVALID_ARGUMENT;
    for (size_t i = 0; i < words; ++i) {
        const probex_status_t st = sdi_exchange(0x04U, write ? probex_load_le32(write + 4U * i) : 0U, read ? &read[i] : NULL, false);
        if (st != PROBER_STATUS_OK) return st;
    }
    return abstractcs ? sdi_exchange(0x16U, 0U, abstractcs, false) : PROBER_STATUS_OK;
}

/* RVSWD short frames on a shared, directly connected DATA pin. */
probex_status_t probex_wch_rvswd_start(uint32_t clock_hz, bool narrow_reply)
{
    if (!wch_rvswd_clock_supported(clock_hz)) return PROBER_STATUS_INVALID_ARGUMENT;
    return wch_start(WCH_RVSWD, clock_hz, narrow_reply);
}
void probex_wch_rvswd_stop(void) { wch_stop(WCH_RVSWD); }

#if CONFIG_PROBEX_TWOWIRE_SPI
/* In narrow mode the target can start driving *at* the rising edge of
 * slot 13. SPI releases on the next falling edge. Generate only these
 * two control clocks in GPIO and release DATA before starting RX. */
static inline bool rvswd_narrow_handoff(void)
{
    const uint32_t half = s_rvswd_half;
    if (tw_cancelled(&s_rv_spi)) {
        esp_fast_gpio_output(ESP_PIN_TMS, false);
        return false;
    }
    tw_route(ESP_PIN_TMS, SIG_GPIO_OUT_IDX, true);
    /* Both latches start high. Invert the GPIO clock so one W1TS write
     * can lower CLK and raise DATA together for slot 13. Selecting GPIO
     * supplies the first falling edge, restoring SPI supplies the last rise. */
    const uint32_t irq = probex_pal_irq_lock();
    GPIO.func_out_sel_cfg[ESP_PIN_TCK].val = (gpio_func_out_sel_cfg_reg_t){
        .out_sel = SIG_GPIO_OUT_IDX, .oen_sel = 1, .out_inv_sel = 1,
    }.val;
    esp_fast_gpio_set(ESP_PIN_TMS, false);
    tw_apply();
    esp_delay_cycles(half);
    esp_fast_gpio_set(ESP_PIN_TCK, false); /* inverted, first rising edge */
    const bool synced = !SPI_LL_GET_HW(SPI2_HOST)->cmd.update;
    esp_delay_cycles(half);
    GPIO.out_w1ts.val = (1U << ESP_PIN_TCK) | (1U << ESP_PIN_TMS);
    esp_delay_cycles(half);
    tw_route(ESP_PIN_TCK, FSPICLK_OUT_IDX, false);
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    probex_pal_irq_unlock(irq);
    return synced || tw_updated(&s_rv_spi) || tw_fault(&s_rv_spi);
}

static bool rvswd_wake_spi(unsigned clocks)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    while (clocks) {
        const unsigned n = clocks > 512U ? 512U : clocks;
        const unsigned cmd = (n & 7U) == 1U; /* Avoid a one-bit data remainder. */
        const spi_user_reg_t user = {.sio = 1, .usr_mosi = n > cmd, .usr_command = cmd};
        hw->user.val = user.val;
        if (cmd) {
            spi_ll_set_command_bitlen(hw, 1);
            spi_ll_set_command(hw, 1, 1, false);
        }
        if (n > cmd) {
            hw->ms_dlen.val = n - cmd - 1U;
            for (unsigned i = 0; i < (n - cmd + 31U) / 32U; ++i) hw->data_buf[i].val = UINT32_MAX;
        }
        if (!tw_start(&s_rv_spi)) return false;
        clocks -= n;
    }
    return true;
}

static IRAM_ATTR bool rvswd_frame_spi(const uint8_t *symbols, const uint32_t *payload, wch_rvswd_capture_t *result)
{
    unsigned header = 0;
    for (unsigned i = 0; i < 9U; ++i) header = (header << 1) | symbols[i];
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    tw_configure(header, 9, NULL, 3);
    if (!tw_launch(&s_rv_spi)) return false;
    const bool early = !payload && symbols[13] == WCH_RVSWD_RELEASE;
    const bool narrow = !payload && !early && s_rvswd_narrow;
    if (payload) {
        /* Split 01, 32 payload bits and parity across CMD and ADDR. */
        const uint32_t addr = (*payload << 1) | symbols[46];
        tw_configure(2U | (*payload >> 31), 3, &addr, 3);
    } else if (narrow) {
        esp_fast_gpio_output(ESP_PIN_TMS, true); /* Preload GPIO OE under SPI control. */
        tw_configure(0, 0, NULL, 36);
    } else {
        tw_configure(early ? 0 : 1, early ? 1 : 2, NULL, early ? 37 : 36);
    }
    if (!tw_wait(&s_rv_spi)) {
        if (narrow) esp_fast_gpio_output(ESP_PIN_TMS, false);
        return false;
    }
    if (narrow ? !rvswd_narrow_handoff() : !tw_sync(&s_rv_spi)) return false;
    if (!tw_trigger(&s_rv_spi, false)) return false;

    /* A falling CLK proves the commandless receive phase has started.
     * SPI now owns OE and keeps DATA high-Z through the last reply bit.
     * If the low phase is missed, reconnect only after USR goes idle. */
    bool reconnect = narrow;
    if (narrow) {
        /* Vary sample spacing to avoid polling at a multiple of TCK.
         * The search is bounded even when the clock is stuck high. */
        for (unsigned i = 0; i < 8U; ++i) {
            if (!esp_fast_gpio_get(ESP_PIN_TCK)) {
                if (!tw_cancelled(&s_rv_spi)) {
                    tw_data_enable(true);
                    reconnect = false;
                }
                break;
            }
            esp_delay_cycles(2U * i);
        }
    }
    /* Stage only the 110 command. Clearing usr_miso while USR is still
     * active loses the reply. The command-only stop leaves the FIFO intact. */
    hw->user2.val = (spi_user2_reg_t){
        .usr_command_bitlen = 2, .usr_command_value = 0xc0, .mst_rempty_err_end_en = 1,
    }.val;
    if (!tw_wait(&s_rv_spi)) return false;
    hw->user.val = (spi_user_reg_t){.sio = 1, .usr_command = 1}.val;
    if (!tw_sync(&s_rv_spi) || !tw_trigger(&s_rv_spi, reconnect) || !tw_wait(&s_rv_spi) ||
        tw_cancelled(&s_rv_spi)) return false;
    const uint32_t low = hw->data_buf[0].val;
    const uint8_t hi = payload ? 0 : hw->data_buf[1].val;
    if (payload) {
        result->payload = 0;
        result->tail = (low & 0xe0U) >> 1;
    } else {
        const uint32_t lo = __builtin_bswap32(low);
        result->payload = early ? (lo << 1) | (hi >> 7) : lo;
        result->tail = (hi << early) & 0xf0U;
    }
    return true;
}

#else
/* Schedule both phases against one CPU cycle counter. Count loop overhead
 * inside the half-period. Rebase after stalls instead of catching up with
 * a runt pulse. Signed subtraction also handles a counter wrap mid-frame. */
static inline IRAM_ATTR uint32_t rvswd_edge(uint32_t deadline, uint32_t half)
{
    uint32_t now;
    do {
        now = esp_cpu_get_cycle_count();
    } while ((int32_t)(now - deadline) < 0);
    return now - deadline > half / 4U ? now : deadline;
}

static IRAM_ATTR probex_status_t rvswd_frame_gpio(const uint8_t *symbols,
                                                  const uint32_t *write_payload,
                                                  wch_rvswd_capture_t *capture)
{
    const unsigned clocks = WCH_RVSWD_SHORT_FRAME_SLOTS;
    probex_transport_poll_during_transfer();
    /* Expand MSB-first payload bits before masking interrupts. The final
     * low bit is the stop clock, followed by a rise of DATA with CLK high. */
    uint8_t slots[WCH_RVSWD_SHORT_FRAME_SLOTS + 1U];
    uint32_t tx = write_payload ? *write_payload : 0U;
    for (unsigned i = 0; i < clocks; ++i) {
        slots[i] = symbols[i];
        if (slots[i] == WCH_RVSWD_PAYLOAD_BIT) {
            slots[i] = (uint8_t)(tx >> 31U);
            tx <<= 1U;
        }
    }
    slots[clocks] = 0;
    const uint32_t irq = probex_pal_irq_lock();
    const uint32_t half = s_rvswd_half;
    const bool narrow = s_rvswd_narrow && !write_payload;
    uint32_t rx = 0;
    uint8_t tail = 0;
    uint32_t edge = esp_cpu_get_cycle_count() + 4U * half;
    for (unsigned slot = 0; slot <= clocks; ++slot) {
        if (!wch_active(WCH_RVSWD)) {
            /* A cancelled first slot may already have lost the bundle. */
            if (slot != 0U) rvswd_output(false);
            probex_pal_irq_unlock(irq);
            return PROBER_STATUS_CANCELLED;
        }
        const uint8_t sym = slots[slot];
        const bool input = sym == WCH_RVSWD_RELEASE;
        edge = rvswd_edge(edge, half);
        if (input) rvswd_output(false);
        rvswd_clock(false);
        if (!input) {
            rvswd_data(sym != 0);
            rvswd_output(true);
        }

        edge = rvswd_edge(edge + half, half);
        rvswd_clock(true);
        if (narrow && slot == 13U) rvswd_output(false);
        if (input && slot >= WCH_RVSWD_SHORT_TX_DATA_START && slot < 50U) {
            (void)rvswd_edge(edge + half / 3U, half);
            const bool high = (dedic_gpio_cpu_ll_read_in() & s_rv_in) != 0U;
            if (slot >= 46U) tail = (uint8_t)((tail << 1) | high);
            else rx = (rx << 1) | high;
        }
        edge += half;
    }
    (void)rvswd_edge(edge, half);
    rvswd_data(true);
    esp_delay_cycles(half);
    rvswd_output(false);
    probex_pal_irq_unlock(irq);
    *capture = (wch_rvswd_capture_t){.payload = rx, .tail = (uint8_t)(tail << 4U)};
    return PROBER_STATUS_OK;
}

#endif

IRAM_ATTR probex_status_t probex_wch_rvswd_run(const uint8_t *symbols, unsigned clocks, bool stop,
                                     const uint32_t *write_payload, wch_rvswd_capture_t *capture)
{
    if (symbols) {
        if (!capture || clocks != WCH_RVSWD_SHORT_FRAME_SLOTS || !stop) return PROBER_STATUS_INVALID_ARGUMENT;
    } else if (write_payload || capture || !clocks) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
#if CONFIG_PROBEX_TWOWIRE_SPI
    probex_transport_poll_during_transfer();
    if (!wch_active(WCH_RVSWD)) return PROBER_STATUS_CANCELLED;
    wch_rvswd_capture_t staged;
    tw_data_enable(true);
    esp_delay_cycles(4U * s_rvswd_half);
    if (symbols) tw_guard_begin(&s_rv_spi);
    const bool ok = symbols ? rvswd_frame_spi(symbols, write_payload, &staged) : rvswd_wake_spi(clocks);
    if (ok) esp_delay_cycles(s_rvswd_half);
    tw_data_enable(false);
    tw_guard_end(&s_rv_spi);
    if (!ok) {
        const bool fault = s_rv_spi.faulted;
        wch_stop(WCH_RVSWD);
        return fault ? PROBER_STATUS_IO_FAULT : PROBER_STATUS_CANCELLED;
    }
    if (!wch_active(WCH_RVSWD)) return PROBER_STATUS_CANCELLED;
    if (capture) *capture = staged;
    return PROBER_STATUS_OK;
#else
    if (!symbols) {
        const uint32_t irq = probex_pal_irq_lock();
        if (!wch_active(WCH_RVSWD)) { probex_pal_irq_unlock(irq); return PROBER_STATUS_CANCELLED; }
        rvswd_data(true);
        rvswd_output(true);
        const uint32_t half = s_rvswd_half;
        uint32_t edge = esp_cpu_get_cycle_count();
        for (unsigned i = 0; i < clocks; ++i) {
            edge = rvswd_edge(edge, half);
            rvswd_clock(false);
            edge = rvswd_edge(edge + half, half);
            rvswd_clock(true);
            edge += half;
        }
        (void)rvswd_edge(edge, half);
        rvswd_output(false);
        probex_pal_irq_unlock(irq);
        return PROBER_STATUS_OK;
    }
    return rvswd_frame_gpio(symbols, write_payload, capture);
#endif
}

probex_status_t probex_wch_rvswd_data1_triple(uint32_t data[2], bool write, bool allow_pullup_ack,
                                              bool early, uint32_t *abstractcs)
{
    if (!data) return PROBER_STATUS_INVALID_ARGUMENT;
    if (!abstractcs) return PROBER_STATUS_UNAVAILABLE;
    uint32_t staged[3];
    uint8_t symbols[WCH_RVSWD_SHORT_FRAME_SLOTS];
    for (unsigned i = 0; i < 3U; ++i) {
        const bool sending = write && i < 2U;
        const unsigned addr = (i < 2U) ? (4U + i) : WCH_RVSWD_DMI_ABSTRACTCS;
        const uint32_t *payload = sending ? &data[i] : NULL;
        wch_rvswd_short_symbols(symbols, (addr << 1) | sending, payload, early);
        wch_rvswd_capture_t cap;
        probex_status_t st = probex_wch_rvswd_run(symbols, WCH_RVSWD_SHORT_FRAME_SLOTS, true, payload, &cap);
        if (st != PROBER_STATUS_OK) return st;
        st = wch_rvswd_short_status(&cap, sending, allow_pullup_ack);
        if (st != PROBER_STATUS_OK) return st;
        staged[i] = cap.payload;
    }
    if (!write) { data[0] = staged[0]; data[1] = staged[1]; }
    *abstractcs = staged[2];
    return PROBER_STATUS_OK;
}
