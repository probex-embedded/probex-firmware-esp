/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Four-wire JTAG: aligned DMA blocks plus exact GPIO control clocks. */
#include "board_hal.h"
#include "board_pins.h"
#include "debug_transport_stream.h"
#include "esp_gpio_fast.h"
#include "esp_jtag_wire.h"
#include "esp_parlio_wire.h"
#include "jtag_tap.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"

#include <string.h>

static bool s_active;
static bool s_use_parlio;
static uint32_t s_clock_hz = 100000U;
static uint32_t s_half_cycles = 800U;
static esp_parlio_wire_t s_parlio;

static bool esp_jtag_parlio_execute_raw(const uint8_t *cycles, uint8_t *tdo, size_t bit_count)
{
    if (!s_parlio.initialized || (!cycles && bit_count > 0U)) {
        return false;
    }
    size_t done = 0U;
    while (done < bit_count) {
        if (probex_transport_protocol_reset_pending()) {
            return false;
        }
        size_t chunk = bit_count - done;
        if (chunk > (ESP_PARLIO_MAX_BYTES * 4U)) {
            chunk = ESP_PARLIO_MAX_BYTES * 4U;
        }
        /* Align sub-chunk boundaries to whole bytes (4 clocks) except the last. */
        if (chunk < bit_count - done) {
            chunk &= ~3U;
        }
        const size_t tx_bytes = (chunk + 3U) / 4U;
        const size_t rx_bytes = (chunk + 7U) / 8U;
        /* `done` is always a multiple of 8 for intermediate chunks -> byte-aligned. */
        memcpy(s_parlio.tx_buf, cycles + (done >> 2), tx_bytes);
        if (!esp_parlio_wire_xfer(&s_parlio, chunk, tdo != NULL, 0U)) {
            return false;
        }
        if (tdo) {
            memcpy(tdo + (done >> 3), s_parlio.rx_buf, rx_bytes);
        }
        done += chunk;
    }
    return true;
}

/* SWJ_PINS shares the attached TAP. The next DMA scan restores its mux;
 * short GPIO scans already use the same routing. */
bool esp_jtag_select_gpio(void)
{
    if (!s_active || (s_use_parlio && !s_parlio.initialized)) return false;
    if (s_use_parlio && !s_parlio.gpio) {
        /* Both data lines idle low after DMA. Preserve unselected pins when
         * only TCK is requested, and enable real pad readback for SWJ_PINS. */
        esp_fast_gpio_set(ESP_PIN_TMS, false);
        esp_fast_gpio_set(ESP_PIN_TDI, false);
        wire_select_gpio(&s_parlio, true);
    }
    gpio_ll_input_enable(&GPIO, ESP_PIN_TMS);
    gpio_ll_input_enable(&GPIO, ESP_PIN_TDI);
    return true;
}

bool esp_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t count)
{
    return probex_board_jtag_execute(cycles, tdo, count, s_half_cycles, s_clock_hz);
}

bool esp_jtag_pins_active(void)
{
    return s_active;
}

void esp_jtag_release(void)
{
    if (!s_active) {
        return;
    }
    s_active = false;
    if (s_use_parlio) {
        esp_parlio_wire_deinit(&s_parlio);
        s_use_parlio = false;
    }
    esp_fast_gpio_output(ESP_PIN_TCK, false);
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_output(ESP_PIN_TDI, false);
#if ESP_PIN_DATA_NOE >= 0
    esp_fast_gpio_set(ESP_PIN_DATA_NOE, true);
#endif
}

bool probex_board_debug_pins_acquire(uint32_t clock_hz)
{
    if (!probex_board_voltage_matched_for_debug() || probex_transport_protocol_reset_pending()) {
        return false;
    }
    const uint32_t hz = clock_hz ? clock_hz : 100000U;
    if (!probex_board_jtag_clock_supported(hz)) {
        return false;
    }
    if (probex_pin_require(PROBEX_PIN_JTAG) != PROBER_STATUS_OK) {
        return false;
    }
    /* prepare() and acquire() can be consecutive; do not rebuild a live PHY
     * at the same clock. A failed DMA transaction must be reinitialized. */
    if (s_active && hz == s_clock_hz && (!s_use_parlio || s_parlio.initialized)) return true;
    esp_jtag_release();

    s_clock_hz = hz;
    s_half_cycles = probex_board_jtag_half_period_cycles(hz);
#if ESP_PIN_DATA_NOE >= 0
    /* Drive TMS directly to target when using external 74LVC1G125 buffer. */
    esp_fast_gpio_setup_bidir(ESP_PIN_DATA_NOE, true, false);
#endif
    /* Use PARLIO TX+RX DMA for >= 1 MHz (up to 20 MHz exact integer divide on C6). */
    if (hz >= 1000000U) {
        s_use_parlio = esp_parlio_wire_init(&s_parlio, hz, ESP_PIN_TCK,
                                            ESP_PIN_TDI, ESP_PIN_TMS, ESP_PIN_TDO,
                                            PARLIO_SAMPLE_EDGE_POS, PARLIO_SHIFT_EDGE_NEG);
    }
    if (!s_use_parlio) {
        if (hz > 1000000U) {
#if ESP_PIN_DATA_NOE >= 0
            esp_fast_gpio_set(ESP_PIN_DATA_NOE, true);
#endif
            return false;
        }
        esp_fast_gpio_setup_input(ESP_PIN_TDO);
        esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, false);
        esp_fast_gpio_setup_bidir(ESP_PIN_TMS, true, false);
        esp_fast_gpio_setup_bidir(ESP_PIN_TDI, true, false);
    }
    s_active = true;
    return true;
}

bool probex_board_jtag_clock_supported(uint32_t hz)
{
    return esp_rate_supported_20m(hz);
}

void probex_board_jtag_get_supported_frequency_bitmap(uint32_t words[4])
{
    words[0] = ESP_FREQ_BM_W0;
    words[1] = 0U;
    words[2] = 0U;
    words[3] = ESP_FREQ_BM_W3;
}

uint32_t probex_board_jtag_half_period_cycles(uint32_t clock_hz)
{
    const uint32_t cpu_hz = probex_pal_cycles_hz();
    const uint32_t hz = clock_hz ? clock_hz : 100000U;
    return esp_ceil_div_u32(cpu_hz, 2U * hz);
}

static inline IRAM_ATTR bool jtag_tick_gpio(bool tms, bool tdi, uint32_t half)
{
    esp_fast_gpio_set(ESP_PIN_TMS, tms);
    esp_fast_gpio_set(ESP_PIN_TDI, tdi);
    if (half > 16U) {
        esp_delay_cycles(half);
    }
    esp_fast_gpio_set(ESP_PIN_TCK, true);
    const bool tdo = esp_fast_gpio_get(ESP_PIN_TDO);
    if (half > 16U) {
        esp_delay_cycles(half);
    }
    esp_fast_gpio_set(ESP_PIN_TCK, false); /* Same idle level as DMA and SWJ_PINS. */
    return tdo;
}

static inline void pack_sym(uint8_t *buf, size_t idx, bool tdi, bool tms)
{
    const uint8_t sym = (uint8_t)((tdi ? 1U : 0U) | (tms ? 2U : 0U));
    const unsigned sh = (unsigned)((idx & 3U) * 2U);
    buf[idx >> 2] = (uint8_t)((buf[idx >> 2] & ~(3U << sh)) | (sym << sh));
}

bool probex_board_jtag_clock_sample(bool tms, bool tdi, uint32_t half_period_cycles,
                                    uint32_t clock_hz, bool *tdo)
{
    (void)clock_hz;
    if (!s_active || probex_transport_protocol_reset_pending()) {
        return false;
    }
    if (s_use_parlio) {
        uint8_t sym = (uint8_t)((tdi ? 1U : 0U) | (tms ? 2U : 0U));
        uint8_t rx = 0U;
        if (!esp_jtag_parlio_execute_raw(&sym, tdo ? &rx : NULL, 1U)) {
            return false;
        }
        if (tdo) {
            *tdo = (rx & 1U) != 0U;
        }
        return true;
    }
    const bool bit = jtag_tick_gpio(tms, tdi, half_period_cycles);
    if (tdo) {
        *tdo = bit;
    }
    return true;
}

bool probex_board_jtag_repeat(bool tms, bool tdi, size_t count,
                              uint32_t half_period_cycles, uint32_t clock_hz)
{
    (void)clock_hz;
    if (!s_active) {
        return false;
    }
    if (s_use_parlio && count > 0U) {
        /* A short capture can tear down the wire before the TAP is reset.
         * The buffer may have been freed or may still belong to DMA. */
        if (!s_parlio.initialized) return false;
        const uint8_t sym = (uint8_t)((tdi ? 1U : 0U) | (tms ? 2U : 0U));
        const uint8_t fill = (uint8_t)(sym | (sym << 2) | (sym << 4) | (sym << 6));
        size_t done = 0U;
        while (done < count) {
            if (probex_transport_protocol_reset_pending()) return false;
            size_t chunk = count - done;
            if (chunk > (ESP_PARLIO_MAX_BYTES * 4U)) {
                chunk = ESP_PARLIO_MAX_BYTES * 4U;
            }
            memset(s_parlio.tx_buf, fill, (chunk + 3U) / 4U);
            if (!esp_parlio_wire_xfer(&s_parlio, chunk, false, 0U)) {
                return false;
            }
            done += chunk;
        }
        return true;
    }
    for (size_t i = 0; i < count; ++i) {
        if ((i & 63U) == 0U && probex_transport_protocol_reset_pending()) {
            return false;
        }
        (void)jtag_tick_gpio(tms, tdi, half_period_cycles);
    }
    return true;
}

IRAM_ATTR bool probex_board_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count,
                                         uint32_t half_period_cycles, uint32_t clock_hz)
{
    (void)clock_hz;
    if (!s_active || (!cycles && bit_count > 0U)) {
        return false;
    }
    if (s_use_parlio) {
        return esp_jtag_parlio_execute_raw(cycles, tdo, bit_count);
    }
    if (tdo && bit_count > 0U) {
        memset(tdo, 0, (bit_count + 7U) / 8U);
    }
    for (size_t i = 0; i < bit_count; ++i) {
        if ((i & 63U) == 0U && probex_transport_protocol_reset_pending()) {
            return false;
        }
        const uint8_t sym = (cycles[i >> 2] >> ((i & 3U) * 2U)) & 3U;
        const bool sample = jtag_tick_gpio((sym & 2U) != 0U, (sym & 1U) != 0U, half_period_cycles);
        if (tdo && sample) {
            tdo[i >> 3] |= (uint8_t)(1U << (i & 7U));
        }
    }
    return true;
}

/* Protocol-specific scan; never use for raw vectors, DFP JTAG or exact fences. */
bool esp_jtag_scan_rti(const uint8_t *frame, uint8_t *captured, unsigned clocks, uint32_t min_idle)
{
    if (!s_active || probex_transport_protocol_reset_pending()) return false;
    if (s_use_parlio) {
        if (!s_parlio.initialized) return false;
        /* Pad only after Update-DR -> RTI. TMS=TDI=0 cannot shift or commit
         * another request. Bound the capture; larger waits use ordinary idle. */
        unsigned n = clocks + (min_idle < 256U - clocks ? min_idle : 256U - clocks);
        /* Seven spare RTI clocks at most; slower links stay exact. */
        if (s_clock_hz >= 8000000U) n = (n + 7U) & ~7U;
        const unsigned body = (clocks + 3U) / 4U;
        memcpy(s_parlio.tx_buf, frame, body);
        memset(s_parlio.tx_buf + body, 0, (n + 3U) / 4U - body);
        if (!esp_parlio_wire_xfer(&s_parlio, n, true, 0)) return false;
        memcpy(captured, s_parlio.rx_buf, (clocks + 7U) / 8U);
        const unsigned inserted = n - clocks;
        min_idle = min_idle > inserted ? min_idle - inserted : 0U;
    } else if (!esp_jtag_execute(frame, captured, clocks)) {
        return false;
    }
    return !min_idle || probex_board_jtag_repeat(false, false, min_idle, s_half_cycles, s_clock_hz);
}

/* Pack one RTI-to-RTI scan into a zeroed buffer. */
static inline void pack_dr41(uint8_t *buf, const uint8_t tdi[6])
{
    pack_sym(buf, 0, false, true);
    pack_sym(buf, 3, tdi[0] & 1U, false);
    /* TDI[1..40] occupy ten complete bytes of TMS:TDI pairs.
     * Insert each nibble into bits 0,2,4,6. Only bit 40 exits Shift-DR. */
    static const uint8_t spread[16] = {
        0x00, 0x01, 0x04, 0x05, 0x10, 0x11, 0x14, 0x15,
        0x40, 0x41, 0x44, 0x45, 0x50, 0x51, 0x54, 0x55,
    };
    for (unsigned i = 0; i < 5; ++i) {
        buf[1 + 2*i] = spread[(tdi[i] >> 1) & 15U];
        buf[2 + 2*i] = spread[(tdi[i] >> 5) | ((tdi[i+1] & 1U) << 3)];
    }
    buf[10] |= 0x80U;
    pack_sym(buf, 44, false, true);
}

bool probex_board_jtag_scan_dr_41_idle(const uint8_t tdi[6], uint8_t tdo[6],
                                       uint32_t additional_idle_cycles,
                                       uint32_t half_period_cycles, uint32_t clock_hz)
{
    (void)clock_hz;
    if (!s_active || !tdi || !tdo) {
        return false;
    }
    if (s_use_parlio) {
        /* 3 (enter Shift-DR) + 41 (data) + 2 (Exit1->Update->RTI) + idle */
        uint8_t buf[12] = {0};
        pack_dr41(buf, tdi);
        uint64_t raw = 0;
        if (!esp_jtag_scan_rti(buf, (uint8_t *)&raw, 46U, additional_idle_cycles)) return false;
        raw = (raw >> 3) & ((1ULL << 41) - 1);
        memcpy(tdo,&raw,6);
        return true;
    }

    memset(tdo, 0, 6);
    (void)jtag_tick_gpio(true, false, half_period_cycles);
    (void)jtag_tick_gpio(false, false, half_period_cycles);
    (void)jtag_tick_gpio(false, false, half_period_cycles);
    for (unsigned bit = 0; bit < 41U; ++bit) {
        const bool out = ((tdi[bit >> 3] >> (bit & 7U)) & 1U) != 0U;
        const bool in = jtag_tick_gpio(bit == 40U, out, half_period_cycles);
        if (in) {
            tdo[bit >> 3] |= (uint8_t)(1U << (bit & 7U));
        }
    }
    (void)jtag_tick_gpio(true, false, half_period_cycles);
    (void)jtag_tick_gpio(false, false, half_period_cycles);
    return probex_board_jtag_repeat(false, false, additional_idle_cycles, half_period_cycles, clock_hz);
}

bool probex_wire_jtag_prepare(uint32_t hz) { return probex_board_debug_pins_acquire(hz); }

bool probex_wire_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t count, uint32_t hz)
{
    return probex_board_jtag_execute(cycles, tdo, count,
                                     probex_board_jtag_half_period_cycles(hz), hz);
}

bool probex_wire_jtag_dmi_full(const uint8_t tdi[6], uint8_t tdo[6], uint32_t idle)
{
    return probex_board_jtag_scan_dr_41_idle(tdi, tdo, idle, s_half_cycles, s_clock_hz);
}

uint64_t probex_wire_jtag_dmi_data(uint32_t low, uint32_t high, uint32_t idle)
{
    uint8_t tdi[6] = {
        (uint8_t)low, (uint8_t)(low >> 8), (uint8_t)(low >> 16), (uint8_t)(low >> 24),
        (uint8_t)high, (uint8_t)((high >> 8) & 1U),
    };
    uint8_t tdo[6] = {0};
    if (!probex_wire_jtag_dmi_full(tdi, tdo, idle)) {
        return 0U;
    }
    uint64_t v = 0U;
    memcpy(&v, tdo, 6U);
    return jtag_dmi_pack_data(v);
}

uint32_t probex_wire_jtag_dmi_status(uint32_t low, uint32_t high, uint32_t idle)
{
    uint64_t r = probex_wire_jtag_dmi_data(low, high, idle);
    return r ? (4U | (uint32_t)(r & 3U)) : 0U;
}

uint32_t probex_wire_jtag_dmi_status_word(const uint8_t *data, uint32_t high, uint32_t idle)
{
    if (!data) {
        return 0U;
    }
    uint32_t low = ((uint32_t)data[0] << 2) | ((uint32_t)data[1] << 10) |
                   ((uint32_t)data[2] << 18) | ((uint32_t)data[3] << 26) | 2U;
    uint32_t hi = high | ((uint32_t)(data[3] >> 6));
    return probex_wire_jtag_dmi_status(low, hi, idle);
}

uint32_t probex_wire_jtag_rtt_read(const struct debug_transport_dmi_stream *stream,
                                   uint8_t *data, size_t count)
{
    (void)stream; (void)data; (void)count;
    return 0U;
}

uint32_t probex_wire_jtag_periodic_batch(const struct debug_transport_dmi_stream *stream,
    const struct debug_dmi_sample_region *regions, uint8_t region_count, uint16_t words, uint8_t width,
    uint8_t *records, uint32_t stride, uint16_t count, uint32_t idle, uint32_t period_cycles, bool *late)
{
    (void)stream; (void)regions; (void)region_count; (void)words; (void)width;
    (void)records; (void)stride; (void)count; (void)idle; (void)period_cycles;
    if (late) *late = false;
    return 0U;
}

static inline bool sba_burst_allowed(const debug_transport_dmi_stream_t *stream,
                                     const _Atomic uint32_t *abort_generation, uint32_t epoch)
{
    return s_active && s_parlio.initialized && !s_parlio.faulted &&
           debug_transport_dmi_stream_bound_guard_fast_inline(stream) &&
           (!abort_generation || atomic_load_explicit(abort_generation, memory_order_relaxed) == epoch) &&
           !probex_transport_protocol_reset_pending();
}

/* Only the middle of an already primed, incrementing RAM read. Each
 * response belongs to the preceding request, including across DMA blocks.
 * The caller drains the last pending response and checks SBCS. */
uint64_t probex_wire_jtag_sba_burst(const uint8_t *write_data, uint8_t *read_data, size_t count,
                                    uint32_t high, uint32_t idle,
                                    const struct debug_transport_dmi_stream *stream,
                                    const _Atomic uint32_t *abort_generation, uint32_t epoch)
{
    const uint64_t failed = UINT64_C(4) << 32;
    if (write_data || !read_data || high != (0x3cU << 2) || !stream ||
        !stream->emergency_disabled || !stream->drive_generation_source || !stream->drive_generation)
        return failed;
    /* A zero completed prefix lets the scalar scanner handle the entire
     * request. Never truncate a large adaptive idle or pad a slow scan. */
    if (WIRE_DMI_MAX_FRAMES < 2U || count < 2U || s_clock_hz < 8000000U || idle > 18U)
        return 0U;
    if (!s_use_parlio || !sba_burst_allowed(stream, abort_generation, epoch)) return failed;

    const unsigned clocks = (46U + idle + 7U) & ~7U;
    const uint8_t tdi[6] = {1U, 0U, 0U, 0U, (uint8_t)high, 0U};
    /* All requests are identical. Expand just one frame, double the
     * waveform in place and reuse its prefix for smaller final groups. */
    uint8_t frame[16] = {0};
    pack_dr41(frame, tdi);
    wire_prepare_wave(&s_parlio, frame, clocks);
    unsigned frames = 1U;
    while (frames < WIRE_DMI_MAX_FRAMES && frames * 2U <= count) {
        const unsigned bytes = frames * clocks;
        memcpy(s_parlio.wave + bytes, s_parlio.wave, bytes);
        frames *= 2U;
    }

    size_t done = 0U;
    while (count - done >= 2U) {
        while (frames > count - done) frames /= 2U;
        const unsigned block = wire_block_index(frames * clocks);
        if (wire_block_clocks(block) != frames * clocks ||
            !sba_burst_allowed(stream, abort_generation, epoch) ||
            !wire_dma_block(&s_parlio, block, true, 0U) ||
            !sba_burst_allowed(stream, abort_generation, epoch))
            return failed | done;

        for (unsigned i = 0; i < frames; ++i) {
            const uint8_t *rx = s_parlio.samples + i * (clocks / 8U);
            /* Three TAP entry clocks, two status bits, then 32 data bits. */
            const unsigned ack = (rx[0] >> 3U) & 3U;
            if (ack) return ((uint64_t)ack << 32) | done;
            const uint32_t value = (probex_load_le32(rx) >> 5U) | ((uint32_t)rx[4] << 27U);
            probex_store_le32(read_data + done * 4U, value);
            ++done;
        }
    }
    return done; /* A possible odd word stays on the single-frame scanner. */
}

bool probex_board_jtag_bind_dmi_stream_backend(uint32_t clock_hz,
                                               jtag_dmi_stream_backend_t *backend)
{
    if (!backend || !probex_board_jtag_clock_supported(clock_hz)) {
        return false;
    }
    *backend = (jtag_dmi_stream_backend_t){0};
    backend->scan_data_packed = probex_wire_jtag_dmi_data;
    backend->scan_status_packed = probex_wire_jtag_dmi_status;
    backend->scan_status_packed_word = probex_wire_jtag_dmi_status_word;
    /* The generic burst slot also serves writes and periodic sampling.
     * Only the RAM read path installs our read-only hook on its local copy. */
    return true;
}
