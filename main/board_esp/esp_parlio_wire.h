/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef PROBEX_ESP_PARLIO_WIRE_H
#define PROBEX_ESP_PARLIO_WIRE_H

#include <string.h>
#include "driver/gpio.h"
#include "driver/parlio_rx.h"
#include "driver/parlio_tx.h"
#include "esp_gpio_fast.h"
#include "esp_heap_caps.h"
#include "probex_transport.h"
#include "hal/parlio_periph.h"

#define ESP_PARLIO_MAX_BYTES 4096U
#define WIRE_MIN_CLOCKS 8U
/* Soft RX delimiter lengths, not separate GDMA descriptor rings. */
#define WIRE_DENSE_MAX 128U
#define WIRE_DENSE_COUNT ((WIRE_DENSE_MAX - WIRE_MIN_CLOCKS) / 8U + 1U)
#define WIRE_MAX_CLOCKS 512U

#if defined(CONFIG_PROBEX_JTAG_RAM_BURST_8)
#define WIRE_DMI_MAX_FRAMES 8U
#elif defined(CONFIG_PROBEX_JTAG_RAM_BURST_4)
#define WIRE_DMI_MAX_FRAMES 4U
#elif defined(CONFIG_PROBEX_JTAG_RAM_BURST_1)
#define WIRE_DMI_MAX_FRAMES 1U
#else
#define WIRE_DMI_MAX_FRAMES 2U
#endif

/* Two 48/56/64-clock frames already fit the dense table. Larger
 * groups must also have an exact EOF, with no split inside a frame. */
static const uint16_t wire_long_clocks[] = {
    256U, WIRE_MAX_CLOCKS,
#if WIRE_DMI_MAX_FRAMES >= 4
    192U, 224U,
#endif
#if WIRE_DMI_MAX_FRAMES >= 8
    384U, 448U,
#endif
};
#define WIRE_LENGTHS (WIRE_DENSE_COUNT + sizeof(wire_long_clocks) / sizeof(wire_long_clocks[0]))

static inline unsigned wire_block_clocks(unsigned index)
{
    return index < WIRE_DENSE_COUNT ? WIRE_MIN_CLOCKS + index * 8U
           : wire_long_clocks[index - WIRE_DENSE_COUNT];
}

/* Round the last byte up for RX. For longer vectors take a prebuilt
 * prefix, e.g. 520 clocks use 512 + 8. Only the last block can have padding. */
static inline unsigned wire_block_index(unsigned remaining)
{
    unsigned n = (remaining + 7U) & ~7U;
    if (n >= WIRE_MAX_CLOCKS) return WIRE_DENSE_COUNT + 1U;
#if WIRE_DMI_MAX_FRAMES >= 4
    if (n > WIRE_DENSE_MAX) {
        for (unsigned i = WIRE_DENSE_COUNT + 2U; i < WIRE_LENGTHS; ++i)
            if (wire_block_clocks(i) == n) return i;
    }
#endif
    if (n >= 256U) return WIRE_DENSE_COUNT;
    if (n > WIRE_DENSE_MAX) n = WIRE_DENSE_MAX;
    return (n - WIRE_MIN_CLOCKS) / 8U;
}

typedef struct {
    parlio_tx_unit_handle_t tx;
    parlio_rx_unit_handle_t rx;
    parlio_rx_delimiter_handle_t delim[WIRE_LENGTHS];
    uint8_t *tx_buf, *rx_buf, *wave, *samples;
    uint32_t clk_hz, half;
    int clk, d0, d1, sense;
    volatile size_t received;
    bool tx_enabled, rx_enabled, initialized, gpio, faulted;
} esp_parlio_wire_t;

static inline bool IRAM_ATTR wire_rx_done(parlio_rx_unit_handle_t unit,
                                         const parlio_rx_event_data_t *ev, void *ctx)
{
    (void)unit;
    ((esp_parlio_wire_t *)ctx)->received = ev->recv_bytes;
    return false;
}

static inline void esp_parlio_wire_deinit(esp_parlio_wire_t *w)
{
    w->faulted=true; w->initialized=false;
    /* A timed-out transaction can still own DMA memory. Retain the state
     * for a later release if IDF cannot stop the channel immediately. */
    if (w->tx_enabled) {
        if (parlio_tx_unit_disable(w->tx) != ESP_OK) return;
        w->tx_enabled=false;
    }
    if (w->rx_enabled) {
        if (parlio_rx_unit_disable(w->rx) != ESP_OK) return;
        w->rx_enabled=false;
    }
    for (unsigned i = 0; i < WIRE_LENGTHS; ++i)
        if (w->delim[i]) (void)parlio_del_rx_delimiter(w->delim[i]);
    if (w->rx) (void)parlio_del_rx_unit(w->rx);
    if (w->tx) (void)parlio_del_tx_unit(w->tx);
    heap_caps_free(w->tx_buf);           /* Single allocation, all DMA blocks aligned. */
    *w = (esp_parlio_wire_t){0};
}

static inline bool esp_parlio_wire_init(esp_parlio_wire_t *w, uint32_t hz,
                                        int clk, int d0, int d1, int sense)
{
    if (!w || !hz || clk < 0 || d0 < 0 || d1 < 0 || sense < 0 ||
        sense == d0 || sense == d1) return false;
    if (w->tx_buf) {
        esp_parlio_wire_deinit(w);
        if (w->tx_buf) return false;
    }
    w->tx_buf = heap_caps_aligned_calloc(64, 1, ESP_PARLIO_MAX_BYTES + ESP_PARLIO_MAX_BYTES/2 +
                                        WIRE_MAX_CLOCKS + WIRE_MAX_CLOCKS/8,
                                        MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!w->tx_buf) return false;
    w->rx_buf = w->tx_buf + ESP_PARLIO_MAX_BYTES;
    w->wave = w->rx_buf + ESP_PARLIO_MAX_BYTES/2;
    w->samples = w->wave + WIRE_MAX_CLOCKS;
    w->clk = clk; w->d0 = d0; w->d1 = d1; w->sense = sense;
    w->clk_hz = hz;
    w->half = esp_ceil_div_u32(probex_pal_cycles_hz(), 2U * hz);
    /* TCK is a DATA lane, NOT the free-running peripheral clock. Each byte
     * emits two 4-bit samples: data/TCK=0 then the same data/TCK=1.
     * Consequently TCK always rests low between DMA bursts and GPIO tails. */
    parlio_tx_unit_config_t tx = {
        .clk_src=PARLIO_CLK_SRC_DEFAULT, .clk_in_gpio_num=GPIO_NUM_NC,
        .output_clk_freq_hz=2U*hz, .data_width=4,
        .data_gpio_nums={d0,d1,clk,GPIO_NUM_NC}, .clk_out_gpio_num=GPIO_NUM_NC,
        .valid_gpio_num=GPIO_NUM_NC, .trans_queue_depth=1, .max_transfer_size=WIRE_MAX_CLOCKS,
        .shift_edge=PARLIO_SHIFT_EDGE_NEG, .bit_pack_order=PARLIO_BIT_PACK_ORDER_LSB,
    };
    parlio_rx_unit_config_t rx = {
        .trans_queue_depth=1, .max_recv_size=WIRE_MAX_CLOCKS/8, .data_width=1,
        .clk_src=PARLIO_CLK_SRC_EXTERNAL, .ext_clk_freq_hz=hz, .exp_clk_freq_hz=hz,
        .clk_in_gpio_num=clk, .clk_out_gpio_num=GPIO_NUM_NC, .valid_gpio_num=GPIO_NUM_NC,
        .data_gpio_nums={sense},
    };
    if (parlio_new_tx_unit(&tx, &w->tx) != ESP_OK ||
        parlio_new_rx_unit(&rx, &w->rx) != ESP_OK) goto fail;
    /* C6 external TCK, IDF 6.1.1 writes the enum directly to RX_CLK_EDGE_SEL.
     * A split-edge test (opposite data on each half-cycle) samples rising
     * TCK with selector 0. Selector 1 samples the falling edge. */
    _Static_assert(PARLIO_SAMPLE_EDGE_NEG == 0, "Recheck C6 PARLIO RX edge mapping");
    for (unsigned i=0; i<WIRE_LENGTHS; ++i) {
        parlio_rx_soft_delimiter_config_t cfg = {
            .sample_edge=PARLIO_SAMPLE_EDGE_NEG, .bit_pack_order=PARLIO_BIT_PACK_ORDER_LSB,
            .eof_data_len=wire_block_clocks(i) / 8U,
        };
        if (parlio_new_rx_soft_delimiter(&cfg, &w->delim[i]) != ESP_OK) goto fail;
    }
    const parlio_rx_event_callbacks_t cbs={.on_receive_done=wire_rx_done};
    if (parlio_rx_unit_register_event_callbacks(w->rx,&cbs,w) != ESP_OK ||
        parlio_rx_unit_enable(w->rx,true) != ESP_OK) goto fail;
    w->rx_enabled=true;
    if (parlio_tx_unit_enable(w->tx) != ESP_OK) goto fail;
    w->tx_enabled=w->initialized=true;
    return true;
fail:
    esp_parlio_wire_deinit(w);
    return false;
}

/* Both sources idle TCK low. Restore data routing before handing back TCK. */
static inline void wire_select_gpio(esp_parlio_wire_t *w, bool gpio)
{
    if (w->gpio == gpio) return;
    if (gpio) {
        esp_fast_gpio_set(w->clk,false);
        (void)gpio_output_enable(w->clk);
        (void)gpio_output_enable(w->d0);
        (void)gpio_output_enable(w->d1);
    } else {
        /* C6 has one group and one PARLIO TX unit. */
        const int *sig = soc_parlio_signals[0].tx_units[0].data_sigs;
        esp_rom_gpio_connect_out_signal(w->d0,sig[0],false,false);
        esp_rom_gpio_connect_out_signal(w->d1,sig[1],false,false);
        esp_rom_gpio_connect_out_signal(w->clk,sig[2],false,false);
    }
    w->gpio=gpio;
}

/* Four packed TDI/TMS pairs become four bytes with low and high TCK.
 * The waveform starts 6144 bytes into a 64-byte aligned allocation. */
static inline void wire_prepare_wave(esp_parlio_wire_t *w, const uint8_t *symbols, unsigned n)
{
    _Static_assert((ESP_PARLIO_MAX_BYTES + ESP_PARLIO_MAX_BYTES/2) % 4U == 0,
                   "PARLIO waveform offset must be word aligned");
    uint8_t *wave = __builtin_assume_aligned(w->wave, 4);
    for (unsigned k = 0; k < n; k += 4U) {
        uint32_t v = symbols[k / 4U];
        v = (v | (v << 12)) & 0x000f000fU;
        v = (v | (v << 6)) & 0x03030303U;
        v = v | (v << 4) | 0x40404040U;
        memcpy(wave + k, &v, 4);
    }
}

/* The C6 soft delimiter counts whole bytes. After TX is idle low, pulse
 * only the PARLIO RX clock input to finish a partial byte. Keep its source
 * connected to TCK throughout. Neither the output pad nor the TAP moves. */
static inline void wire_finish_rx_byte(unsigned bits)
{
    const int sig = soc_parlio_signals[0].rx_units[0].clk_in_sig;
    for (unsigned j = 0; j < bits; ++j) {
        GPIO.func_in_sel_cfg[sig].in_inv_sel = 1;
        GPIO.func_in_sel_cfg[sig].in_inv_sel = 0;
    }
}

/* The caller owns the wire. On success wave may be submitted again and
 * samples remains valid until the next receive. On failure both may be gone. */
static inline bool wire_dma_block(esp_parlio_wire_t *w, unsigned i, bool capture,
                                  uint32_t idle, unsigned pad)
{
    if (probex_transport_protocol_reset_pending()) return false;
    const unsigned n = wire_block_clocks(i);
    const unsigned eof_bytes = n / 8U;
    wire_select_gpio(w, false);
    if (capture) {
        parlio_receive_config_t cfg = {.delimiter = w->delim[i]};
        w->received = 0;
        /* For 48 clocks use 6-byte EOF and 8-byte GDMA capacity. */
        const unsigned capacity = (eof_bytes + 3U) & ~3U;
        if (parlio_rx_unit_receive(w->rx, w->samples, capacity, &cfg) != ESP_OK ||
            parlio_rx_soft_delimiter_start_stop(w->rx, w->delim[i], true) != ESP_OK) goto fail;
    }
    const parlio_transmit_config_t cfg = {.idle_value = idle & 3U};
    if (parlio_tx_unit_transmit(w->tx, w->wave, n * 8U, &cfg) != ESP_OK ||
        parlio_tx_unit_wait_all_done(w->tx, 50) != ESP_OK) goto fail;
    if (capture && pad) wire_finish_rx_byte(pad);
    if (capture && (parlio_rx_unit_wait_all_done(w->rx, 50) != ESP_OK || w->received != eof_bytes ||
                    parlio_rx_soft_delimiter_start_stop(w->rx, w->delim[i], false) != ESP_OK)) goto fail;
    return true;
fail:
    /* Prevent further target edges. Never retry a partial scan. */
    wire_select_gpio(w, true);
    esp_parlio_wire_deinit(w);
    return false;
}

/* No invented clocks: the target sees 'clocks' rising edges, including
 * non-byte TAP control traffic. A failed DMA transfer is never replayed. */
static inline bool esp_parlio_wire_xfer(esp_parlio_wire_t *w, size_t clocks,
                                        bool capture, uint32_t idle)
{
    if (!w || !w->initialized || w->faulted || !clocks || clocks>ESP_PARLIO_MAX_BYTES*4U)
        return false;
    size_t pos = 0;
    while (clocks - pos >= 2U) {
        const unsigned remaining = (unsigned)(clocks - pos);
        const unsigned i = wire_block_index(remaining);
        const unsigned span = wire_block_clocks(i);
        const unsigned n = remaining < span ? remaining : span;
        const unsigned pad = span - n;
        wire_prepare_wave(w, w->tx_buf + pos / 4U, n);
        /* Zero waveform bytes hold TCK low for both halves of each slot. */
        if (pad) memset(w->wave + n, 0, pad);
        if (!wire_dma_block(w, i, capture, idle, pad)) return false;
        if (capture) {
            if (pad) w->samples[span / 8U - 1U] &= 0xffU >> pad;
            memcpy(w->rx_buf + pos / 8U, w->samples, span / 8U);
        }
        pos += n;
    }
    /* A single control clock has no inter-edge period to maintain. */
    if (pos < clocks) {
        if (probex_transport_protocol_reset_pending()) return false;
        wire_select_gpio(w, true);
        const unsigned sym = w->tx_buf[pos / 4U];
        esp_fast_gpio_set(w->d0, sym & 1U);
        esp_fast_gpio_set(w->d1, sym & 2U);
        esp_delay_cycles(w->half);
        esp_fast_gpio_set(w->clk, true);
        if (capture) w->rx_buf[pos / 8U] = esp_fast_gpio_get(w->sense);
        esp_delay_cycles(w->half);
        esp_fast_gpio_set(w->clk, false);
    }
    return true;
}
#endif
