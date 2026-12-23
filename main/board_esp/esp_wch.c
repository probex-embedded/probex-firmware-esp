/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Direct, open-drain SDI and bare-wire RVSWD for ESP32-C6. */
#include "board_hal.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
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
static uint32_t s_ticks;
static uint32_t s_sdi_ref_hz;
static uint32_t s_sdi_sample;
static bool s_rvswd_narrow;

/* RMT TX+RX state for 10 MHz WCH SDI */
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
}

static bool sdi_rmt_init(void)
{
    if (!s_rmt_rx_sem) s_rmt_rx_sem = xSemaphoreCreateBinary();
    if (!s_rmt_rx_sem) return false;

    (void)gpio_output_disable(ESP_PIN_TMS);
    (void)gpio_set_level(ESP_PIN_TMS, 1);
    (void)gpio_pullup_en(ESP_PIN_TMS);
    (void)gpio_od_enable(ESP_PIN_TMS);
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = (gpio_num_t)ESP_PIN_TMS,
        .clk_src = RMT_CLK_SRC_DEFAULT, /* 80 MHz PLL_F80M on ESP32-C6 */
        .resolution_hz = WCH_RMT_RES_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 2,
        .flags = {.init_level = 1},
    };
    if (rmt_new_tx_channel(&tx_cfg, &s_rmt_tx) != ESP_OK) {
        goto fail;
    }
    /* gpio_config(OUTPUT) here would detach the TX matrix signal. */
    rmt_rx_channel_config_t rx_cfg = {
        .gpio_num = (gpio_num_t)ESP_PIN_TMS,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = WCH_RMT_RES_HZ,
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

static bool wch_wait_active(enum esp_wch_wire wire, uint32_t until)
{
    while ((int32_t)(probex_pal_cycles32_now() - until) < 0) {
        if (!wch_active(wire)) return false;
    }
    return wch_active(wire);
}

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

    s_sdi_ref_hz = bit_hz;
    s_ticks = esp_ceil_div_u32(hz, wire == WCH_SDI ? bit_hz : 2U * bit_hz);
    s_sdi_sample = 5U * s_ticks;
    s_rvswd_narrow = narrow;

    if (wire == WCH_SDI) {
        esp_fast_gpio_setup_input(ESP_PIN_TCK);
        if (bit_hz >= 1000000U) {
            if (!sdi_rmt_init()) {
                s_owner = WCH_PARKED;
                return PROBER_STATUS_UNAVAILABLE;
            }
        } else {
            esp_fast_gpio_setup_bidir(ESP_PIN_TMS, false, false);
        }
    } else {
        esp_fast_gpio_setup_bidir(ESP_PIN_TMS, false, false);
        esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, true);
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

static inline IRAM_ATTR void sdi_drive_low(void) { esp_fast_gpio_set(ESP_PIN_TMS, false); esp_fast_gpio_output(ESP_PIN_TMS, true); }
static inline IRAM_ATTR void sdi_release(void) { esp_fast_gpio_output(ESP_PIN_TMS, false); }
static inline IRAM_ATTR bool sdi_sample_pin(void) { return esp_fast_gpio_get(ESP_PIN_TMS); }

static bool sdi_host_bit(unsigned slot, uint8_t address, bool write, bool bypass, uint32_t payload)
{
    const unsigned hdr = bypass ? 1U : WCH_SDI_HEADER_SLOTS;
    if (slot == 0U) return !bypass;
    if (slot < hdr) return (slot == 8U) ? write : (((address >> (7U - slot)) & 1U) != 0U);
    return !write || (((payload >> (31U - (slot - hdr))) & 1U) != 0U);
}

/* Hardware RMT TX+RX SDI transfer (12.5 ns resolution up to 10 MHz) */
static probex_status_t sdi_exchange_rmt(uint8_t address, uint32_t payload, uint32_t *read, bool bypass)
{
    const unsigned hdr = bypass ? 1U : WCH_SDI_HEADER_SLOTS;
    const unsigned total_bits = hdr + 32U;
    uint32_t t = WCH_RMT_RES_HZ / s_sdi_ref_hz;
    if (t < 4U) t = 4U;
    const uint16_t low_short = (uint16_t)(t + (t >> 3));
    const uint16_t low_long  = (uint16_t)(7U * t);
    const uint16_t slot_ticks = (uint16_t)(12U * t);

    rmt_symbol_word_t *tx_syms = s_rmt_tx_syms;
    for (unsigned slot = 0; slot < total_bits; ++slot) {
        const bool short_p = sdi_host_bit(slot, address, !read, bypass, payload);
        tx_syms[slot].level0 = 0;
        tx_syms[slot].duration0 = short_p ? low_short : low_long;
        tx_syms[slot].level1 = 1;
        tx_syms[slot].duration1 = (slot + 1U == total_bits) ? (uint16_t)(20U * t) : slot_ticks - tx_syms[slot].duration0;
    }

    if (read) {
        (void)xSemaphoreTake(s_rmt_rx_sem, 0);
        s_rmt_rx_count = 0U;
        rmt_receive_config_t rcfg = {
            .signal_range_min_ns = 30U,
            .signal_range_max_ns = (uint32_t)((64ULL * t * 1000000000ULL) / WCH_RMT_RES_HZ),
        };
        if (rmt_receive(s_rmt_rx, s_rmt_rx_syms, sizeof(s_rmt_rx_syms), &rcfg) != ESP_OK) {
            return PROBER_STATUS_IO_FAULT;
        }
    }

    rmt_transmit_config_t tcfg = {.flags.eot_level = 1};
    if (rmt_transmit(s_rmt_tx, s_rmt_copy_enc, tx_syms, total_bits * sizeof(tx_syms[0]), &tcfg) != ESP_OK ||
        rmt_tx_wait_all_done(s_rmt_tx, 50) != ESP_OK) {
        return PROBER_STATUS_IO_FAULT;
    }

    if (read) {
        if (xSemaphoreTake(s_rmt_rx_sem, pdMS_TO_TICKS(50)) != pdTRUE) return PROBER_STATUS_TIMEOUT;
        /* RX may begin with idle high. Consume actual low pulses. */
        unsigned lows = 0;
        uint32_t val = 0;
        for (size_t i = 0; i < s_rmt_rx_count; ++i) {
            const rmt_symbol_word_t r = s_rmt_rx_syms[i];
            for (unsigned half = 0; half < 2; ++half) {
                unsigned dur = half ? r.duration1 : r.duration0;
                unsigned high = half ? r.level1 : r.level0;
                if (!dur || high) continue;
                if (lows >= total_bits || dur >= slot_ticks) return PROBER_STATUS_IO_FAULT;
                if (lows++ >= hdr) val = (val << 1) | (dur < 4U*t);
            }
        }
        if (lows != total_bits) return PROBER_STATUS_IO_FAULT;
        *read = val;
    }
    return PROBER_STATUS_OK;
}

static IRAM_ATTR probex_status_t sdi_exchange_gpio(uint8_t address, uint32_t payload,
                                                   uint32_t *read, bool bypass)
{
    probex_transport_poll_during_transfer();
    const unsigned hdr = bypass ? 1U : WCH_SDI_HEADER_SLOTS;
    const uint32_t t = s_ticks;
    uint32_t value = 0U;
    probex_status_t status = PROBER_STATUS_OK;
    uint32_t irq = probex_pal_irq_lock();
    if (!wch_active(WCH_SDI) || !sdi_sample_pin()) {
        probex_pal_irq_unlock(irq);
        return wch_active(WCH_SDI) ? PROBER_STATUS_IO_FAULT : PROBER_STATUS_CANCELLED;
    }
    uint32_t edge = probex_pal_cycles32_now() + t;
    for (unsigned slot = 0; slot < hdr + 32U; ++slot) {
        if (!wch_active(WCH_SDI)) { status = PROBER_STATUS_CANCELLED; break; }
        const bool receiving = read && (slot >= hdr);
        const bool short_p = sdi_host_bit(slot, address, !read, bypass, payload);
        esp_delay_cycles_until(edge);
        sdi_drive_low();
        const uint32_t fall = probex_pal_cycles32_now();
        esp_delay_cycles_until(fall + (short_p ? (t + t / 8U) : (7U * t)));
        sdi_release();
        const uint32_t timeout = fall + 64U * t;
        uint32_t earliest = fall + 5U * t + t / 2U, high_since = 0U;
        bool sampled = !receiving, high = false;
        for (;;) {
            const uint32_t now = probex_pal_cycles32_now();
            const bool lvl = sdi_sample_pin();
            if (lvl && !high) high_since = now;
            high = lvl;
            if (!sampled && (now - fall >= s_sdi_sample ||
                             (now - fall >= 5U * t && high && now - high_since >= t))) {
                value = (value << 1U) | (lvl ? 1U : 0U);
                sampled = true;
                earliest = now + t / 2U;
            }
            if (sampled && high && (now - high_since >= 2U * t) && (int32_t)(now - earliest) >= 0) {
                edge = now;
                break;
            }
            if ((int32_t)(now - timeout) >= 0 || !wch_active(WCH_SDI)) {
                status = wch_active(WCH_SDI) ? PROBER_STATUS_TIMEOUT : PROBER_STATUS_CANCELLED;
                break;
            }
        }
        if (status != PROBER_STATUS_OK) break;
    }
    probex_pal_irq_unlock(irq);
    if (status == PROBER_STATUS_OK && !wch_wait_active(WCH_SDI, edge + 20U * t)) return PROBER_STATUS_CANCELLED;
    if (status == PROBER_STATUS_OK && read) *read = value;
    return status;
}

static probex_status_t sdi_exchange(uint8_t address, uint32_t payload, uint32_t *read, bool bypass)
{
    if (!wch_active(WCH_SDI)) return PROBER_STATUS_CANCELLED;
    if (s_rmt_active) {
        probex_status_t st=sdi_exchange_rmt(address, payload, read, bypass);
        if (st != PROBER_STATUS_OK) wch_stop(WCH_SDI);
        return st;
    }
    return sdi_exchange_gpio(address, payload, read, bypass);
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
    if (s_rmt_active) {
        const uint32_t t = (WCH_RMT_RES_HZ / s_sdi_ref_hz) ? (WCH_RMT_RES_HZ / s_sdi_ref_hz) : 8U;
        /* Duration fields are 15 bits. Two adjacent low halves give
         * 512T even at 1 MHz without an extra transition. */
        s_rmt_tx_syms[0]=(rmt_symbol_word_t){.level0=0,.duration0=256U*t,.level1=0,.duration1=256U*t};
        s_rmt_tx_syms[1]=(rmt_symbol_word_t){.level0=1,.duration0=18U*t,.level1=1,.duration1=18U*t};
        rmt_transmit_config_t tcfg = {.flags.eot_level = 1};
        return (rmt_transmit(s_rmt_tx, s_rmt_copy_enc, s_rmt_tx_syms, 2*sizeof(*s_rmt_tx_syms), &tcfg) == ESP_OK &&
                rmt_tx_wait_all_done(s_rmt_tx, 50) == ESP_OK)
                   ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    }
    const uint32_t irq = probex_pal_irq_lock();
    sdi_drive_low();
    const uint32_t release_at = probex_pal_cycles32_now() + 512U * s_ticks;
    probex_pal_irq_unlock(irq);
    if (!wch_wait_active(WCH_SDI, release_at)) { wch_stop(WCH_SDI); return PROBER_STATUS_CANCELLED; }
    sdi_release();
    const uint32_t released = probex_pal_cycles32_now();
    return wch_wait_active(WCH_SDI, released + 36U * s_ticks) ? PROBER_STATUS_OK : PROBER_STATUS_CANCELLED;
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

/* RVSWD: bare-wire, software-controlled turnaround. */
probex_status_t probex_wch_rvswd_start(uint32_t clock_hz, bool narrow_reply)
{
    if (clock_hz > ESP_WCH_RVSWD_MAX_HZ || !wch_rvswd_clock_supported(clock_hz)) return PROBER_STATUS_INVALID_ARGUMENT;
    return wch_start(WCH_RVSWD, clock_hz, narrow_reply);
}
void probex_wch_rvswd_stop(void) { wch_stop(WCH_RVSWD); }

static IRAM_ATTR probex_status_t rvswd_frame_gpio(const uint8_t *symbols,
                                                    const uint32_t *write_payload,
                                                    wch_rvswd_capture_t *capture)
{
    const unsigned clocks = WCH_RVSWD_SHORT_FRAME_SLOTS;
    probex_transport_poll_during_transfer();
    const uint32_t irq = probex_pal_irq_lock();
    const uint32_t half = s_ticks;
    const unsigned data_start = WCH_RVSWD_SHORT_TX_DATA_START;
    const unsigned tail_start = 46U;
    uint32_t tx = write_payload ? *write_payload : 0U, rx = 0U;
    uint8_t tail = 0U;
    if (!wch_active(WCH_RVSWD)) { probex_pal_irq_unlock(irq); return PROBER_STATUS_CANCELLED; }
    probex_status_t status = PROBER_STATUS_OK;
    esp_delay_cycles(4U * half);
    for (unsigned slot = 0; slot <= clocks; ++slot) {
        if (!wch_active(WCH_RVSWD)) { status = PROBER_STATUS_CANCELLED; break; }
        const uint8_t sym = (slot == clocks) ? 0U : symbols[slot];
        const bool input = (sym == WCH_RVSWD_RELEASE);
        if (input) esp_fast_gpio_output(ESP_PIN_TMS, false);
        const uint32_t begin = probex_pal_cycles32_now();
        esp_fast_gpio_set(ESP_PIN_TCK, false);
        if (!input) {
            bool high = (sym != 0U);
            if (sym == WCH_RVSWD_PAYLOAD_BIT) { high = (tx & 0x80000000U) != 0U; tx <<= 1U; }
            esp_fast_gpio_set(ESP_PIN_TMS, high);
            esp_fast_gpio_output(ESP_PIN_TMS, true);
        }
        esp_delay_cycles_until(begin + half);
        esp_fast_gpio_set(ESP_PIN_TCK, true);
        const uint32_t high_at = probex_pal_cycles32_now();
        if (s_rvswd_narrow && !write_payload && slot == 13U) esp_fast_gpio_output(ESP_PIN_TMS, false);
        if (input && slot >= data_start && slot < 50U) {
            esp_delay_cycles_until(high_at + half / 3U);
            const bool high = esp_fast_gpio_get(ESP_PIN_TMS);
            if (slot >= tail_start) tail = (uint8_t)((tail << 1U) | (high ? 1U : 0U));
            else rx = (rx << 1U) | (high ? 1U : 0U);
        }
        esp_delay_cycles_until(high_at + half);
    }
    if (wch_active(WCH_RVSWD) && status == PROBER_STATUS_OK) {
        esp_fast_gpio_set(ESP_PIN_TMS, true);
        esp_fast_gpio_output(ESP_PIN_TMS, true);
        esp_delay_cycles(half);
        esp_fast_gpio_output(ESP_PIN_TMS, false);
    }
    probex_pal_irq_unlock(irq);
    if (status == PROBER_STATUS_OK) *capture = (wch_rvswd_capture_t){.payload = rx, .tail = (uint8_t)(tail << 4U)};
    return status;
}

probex_status_t probex_wch_rvswd_run(const uint8_t *symbols, unsigned clocks, bool stop,
                                     const uint32_t *write_payload, wch_rvswd_capture_t *capture)
{
    if (!symbols) {
        if (write_payload || capture || clocks == 0U) return PROBER_STATUS_INVALID_ARGUMENT;
        const uint32_t irq = probex_pal_irq_lock();
        if (!wch_active(WCH_RVSWD)) { probex_pal_irq_unlock(irq); return PROBER_STATUS_CANCELLED; }
        esp_fast_gpio_set(ESP_PIN_TMS, true);
        esp_fast_gpio_output(ESP_PIN_TMS, true);
        for (unsigned i = 0; i < clocks; ++i) {
            esp_fast_gpio_set(ESP_PIN_TCK, false); esp_delay_cycles(s_ticks);
            esp_fast_gpio_set(ESP_PIN_TCK, true);  esp_delay_cycles(s_ticks);
        }
        esp_fast_gpio_output(ESP_PIN_TMS, false);
        probex_pal_irq_unlock(irq);
        return PROBER_STATUS_OK;
    }
    if (!capture || clocks != WCH_RVSWD_SHORT_FRAME_SLOTS || !stop) return PROBER_STATUS_INVALID_ARGUMENT;
    return rvswd_frame_gpio(symbols, write_payload, capture);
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
