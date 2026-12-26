/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Hardware-accelerated Arm SWD (up to 20 MHz via SPI2 3-wire half-duplex on
 * native FSPI IO_MUX: SWCLK=GPIO6, SWDIO=GPIO7) and Arm JTAG (up to 20 MHz via
 * PARLIO TX+RX DMA) for ESP32-C6. */
#include "board_hal.h"
#include "board_pins.h"
#include "driver/spi_master.h"
#include "esp_gpio_fast.h"
#include "esp_jtag_wire.h"
#include "freertos/FreeRTOS.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"
#include "swd_wire.h"

#include <string.h>

#if CONFIG_PROBEX_SWD_SPI_FAST
#include "esp_swd_spi.h"
#endif
#if CONFIG_PROBEX_SWD_DEDIC_READ
#include "esp_swd_dedic.h"
static bool s_dap_batch, s_dap_pads;

static inline void dap_release_pads(void)
{
    if (s_dap_pads) {
        swd_dedic_end();
        s_dap_pads = false;
    }
}
#endif

enum {
    SWJ_CLOCK = 1U << 0,
    SWJ_MODE = 1U << 1,
    SWJ_TDI = 1U << 2,
    SWJ_TDO = 1U << 3,
};

typedef enum { ESP_ARM_NONE = 0, ESP_ARM_JTAG, ESP_ARM_SWD } esp_arm_link_t;

static volatile esp_arm_link_t s_link;
static uint32_t s_half = 800U;
static bool s_swdio_out;

/* Hardware SPI2 3-wire handle for SWD up to 20 MHz */
static bool s_spi_swd_active;
static bool s_spi_bus_acquired;
static spi_device_handle_t s_swd_dev;
/* SPI2 owns the wire through both phases of a packet. Its fourth RX
 * sample is already D0 on reads. Each request replaces this bit. */
static uint32_t s_spi_read_bit0;

static bool arm_rate_supported(uint32_t hz)
{
    return esp_rate_supported_20m(hz);
}

bool esp_arm_pins_active(void) { return s_link != ESP_ARM_NONE; }

static void spi_swd_deinit(void)
{
    if (!s_spi_swd_active) return;
    s_spi_swd_active = false;
    if (s_spi_bus_acquired && s_swd_dev) {
        spi_device_release_bus(s_swd_dev);
        s_spi_bus_acquired = false;
    }
    if (s_swd_dev) {
        (void)spi_bus_remove_device(s_swd_dev);
        s_swd_dev = NULL;
    }
    (void)spi_bus_free(SPI2_HOST);
}

static bool spi_swd_init(uint32_t hz)
{
    /* All advertised SWD rates use representable C6 dividers, including
     * 16 x 50 at 100 kHz. IDF's nearest-rate rounding overshoots 6 and 15 MHz. */
    const uint32_t pll = 80000000U;
    const uint32_t target_hz = pll / esp_ceil_div_u32(pll, hz);
    /* Each standalone transfer releases both pins. Match the target's idle
     * SWCLK level so that release cannot clock a spurious start bit when
     * SWDIO floats high (RP2350 pulls both lines up). Modes 0 and 3 both
     * sample on rising edges. */
    esp_fast_gpio_setup_input(ESP_PIN_TCK);
    const bool idle_high = esp_fast_gpio_get(ESP_PIN_TCK);
    spi_bus_config_t buscfg = {
        .mosi_io_num = ESP_PIN_TMS, /* Native FSPID (GPIO 7) */
        .miso_io_num = -1,
        .sclk_io_num = ESP_PIN_TCK, /* Native FSPICLK (GPIO 6) */
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 8, /* SWD phases are <= 64 bits: one SPI peripheral FIFO. */
        .flags = SPICOMMON_BUSFLAG_MASTER,
    };
    if (spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_DISABLED) != ESP_OK) {
        return false;
    }
    spi_device_interface_config_t devcfg = {
        .mode = idle_high ? 3 : 0,
        .clock_source = SPI_CLK_SRC_PLL_F80M,
        .clock_speed_hz = (int)target_hz,
        .spics_io_num = -1,
        .queue_size = 1,
        .flags = SPI_DEVICE_3WIRE | SPI_DEVICE_HALFDUPLEX |
                 SPI_DEVICE_TXBIT_LSBFIRST | SPI_DEVICE_RXBIT_LSBFIRST |
                 SPI_DEVICE_NO_DUMMY,
    };
    if (spi_bus_add_device(SPI2_HOST, &devcfg, &s_swd_dev) != ESP_OK) {
        (void)spi_bus_free(SPI2_HOST);
        return false;
    }
    /* Hold SPI2 bus lock for the whole SWD session so polling transfers skip mutex overhead. */
    int actual_khz;
    if (spi_device_get_actual_freq(s_swd_dev, &actual_khz) != ESP_OK ||
        actual_khz != (int)(target_hz / 1000U) ||
        spi_device_acquire_bus(s_swd_dev, portMAX_DELAY) != ESP_OK) {
        (void)spi_bus_remove_device(s_swd_dev);
        s_swd_dev = NULL;
        (void)spi_bus_free(SPI2_HOST);
        return false;
    }
#if CONFIG_PROBEX_SWD_SPI_FAST
    s_swd_spi_fault = false;
    s_swd_spi_timeout = probex_pal_cycles_hz() / 100U;
#endif
    s_spi_bus_acquired = true;
    s_spi_swd_active = true;
#if CONFIG_PROBEX_SWD_DEDIC_READ
    swd_dedic_prepare(hz, idle_high);
#endif
    return true;
}

void esp_arm_park(void)
{
    const uint32_t irq = probex_pal_irq_lock();
    const esp_arm_link_t prev = s_link;
    s_link = ESP_ARM_NONE;
    s_swdio_out = false;
    probex_pal_irq_unlock(irq);

    if (prev == ESP_ARM_NONE) return;
    if (s_spi_swd_active) {
#if CONFIG_PROBEX_SWD_DEDIC_READ
        dap_release_pads();
        s_dap_batch = false;
#endif
        spi_swd_deinit();
#if CONFIG_PROBEX_SWD_DEDIC_READ
        swd_dedic_release();
#endif
    }
    if (prev == ESP_ARM_JTAG) {
        esp_jtag_release();
        return;
    }
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_output(ESP_PIN_TCK, false);
    esp_fast_gpio_output(ESP_PIN_TDI, false);
#if ESP_PIN_DATA_NOE >= 0
    esp_fast_gpio_set(ESP_PIN_DATA_NOE, true);
#endif
}

static bool arm_acquire(uint32_t hz, esp_arm_link_t next, bool static_pins)
{
    if (!arm_rate_supported(hz) || !probex_board_voltage_matched_for_debug() ||
        probex_transport_protocol_reset_pending()) {
        return false;
    }
    /* A one-way buffer with no independent target-side sense cannot do SWD. */
    if (next == ESP_ARM_SWD && !probex_swd_rate_supported(hz)) return false;
    const unsigned owner = (next == ESP_ARM_JTAG) ? PROBEX_PIN_JTAG : PROBEX_PIN_SWD;
    if (probex_pin_require(owner) != PROBER_STATUS_OK) {
        return false;
    }
    esp_arm_park();

    s_half = esp_ceil_div_u32(probex_pal_cycles_hz(), 2U * hz);

    if (next == ESP_ARM_JTAG) {
        /* Both TAP clients must drive the same physical engine. */
        if (!probex_board_debug_pins_acquire(hz)) return false;
    } else if (static_pins || !spi_swd_init(hz)) {
        if (!static_pins && hz > 1000000U) return false;
        esp_fast_gpio_setup_input(ESP_PIN_TDO);
        esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, false);
        esp_fast_gpio_setup_bidir(ESP_PIN_TMS, false, false);
        esp_fast_gpio_setup_input(ESP_PIN_TDI);
    }
    s_swdio_out = (next == ESP_ARM_JTAG);
    s_link = next;
    return true;
}

bool probex_board_swj_pins(bool jtag, uint8_t output, uint8_t select, uint8_t *sample)
{
    if (!sample || s_link != (jtag ? ESP_ARM_JTAG : ESP_ARM_SWD)) return false;
    if (jtag && !esp_jtag_select_gpio()) return false;
    /* Drive data before a requested rising edge. */
    if ((select & SWJ_CLOCK) && !(output & SWJ_CLOCK)) {
        esp_fast_gpio_set(ESP_PIN_TCK, false);
        esp_fast_gpio_output(ESP_PIN_TCK, true);
    }
    if (select & SWJ_MODE) { esp_fast_gpio_set(ESP_PIN_TMS, (output & SWJ_MODE) != 0U); esp_fast_gpio_output(ESP_PIN_TMS, true); }
    if (select & SWJ_TDI)  { esp_fast_gpio_set(ESP_PIN_TDI, (output & SWJ_TDI) != 0U); esp_fast_gpio_output(ESP_PIN_TDI, true); }
    if ((select & SWJ_CLOCK) && (output & SWJ_CLOCK)) {
        esp_fast_gpio_set(ESP_PIN_TCK, true);
        esp_fast_gpio_output(ESP_PIN_TCK, true);
    }
    uint8_t s = 0U;
    if (esp_fast_gpio_get(ESP_PIN_TCK)) s |= SWJ_CLOCK;
    if (esp_fast_gpio_get(ESP_PIN_TMS)) s |= SWJ_MODE;
    if (esp_fast_gpio_get(ESP_PIN_TDI)) s |= SWJ_TDI;
    if (esp_fast_gpio_get(ESP_PIN_TDO)) s |= SWJ_TDO;
    *sample = s;
    return true;
}

bool probex_board_arm_jtag_rate_supported(uint32_t hz) { return arm_rate_supported(hz); }
bool probex_swd_rate_supported(uint32_t hz) { return ESP_PIN_DATA_NOE < 0 && arm_rate_supported(hz); }
bool probex_board_swd_prepare_clock(uint32_t hz) { return probex_swd_rate_supported(hz); }

static inline IRAM_ATTR bool swd_bit_gpio(bool drive, bool out_bit)
{
    if (drive) {
        esp_fast_gpio_set(ESP_PIN_TMS, out_bit);
        if (!s_swdio_out) {
            esp_fast_gpio_output(ESP_PIN_TMS, true);
            s_swdio_out = true;
        }
    } else if (s_swdio_out) {
        esp_fast_gpio_output(ESP_PIN_TMS, false);
        s_swdio_out = false;
    }
    esp_fast_gpio_set(ESP_PIN_TCK, false);
    if (s_half > 16U) esp_delay_cycles(s_half);
    const bool in = drive ? false : esp_fast_gpio_get(ESP_PIN_TMS);
    esp_fast_gpio_set(ESP_PIN_TCK, true);
    if (s_half > 16U) esp_delay_cycles(s_half);
    return in;
}

bool probex_swd_start(uint32_t hz) { return arm_acquire(hz, ESP_ARM_SWD, false); }
bool probex_swd_start_sequence(uint32_t hz) { return probex_swd_start(hz); }
bool probex_board_swd_pins_acquire(void) { return arm_acquire(PROBEX_SWD_MIN_HZ, ESP_ARM_SWD, true); }
void probex_swd_stop(void) { esp_arm_park(); }

IRAM_ATTR bool probex_swd_sequence(unsigned bits, bool drive, uint64_t tx, uint64_t *rx)
{
    if (s_link != ESP_ARM_SWD || !bits || bits > 64U || probex_transport_protocol_reset_pending()) return false;
#if CONFIG_PROBEX_SWD_DEDIC_READ
    dap_release_pads();
#endif
    if (s_spi_swd_active) {
#if CONFIG_PROBEX_SWD_SPI_FAST
        if (s_swd_spi_fault) return false;
        if (!drive || (bits & 7U) != 1U) return swd_spi_phase(bits, drive, tx, rx);
#endif
        if (drive) {
            if ((bits & 7U) == 1U) {
                /* C6 SPI rejects a one-bit data remainder. Shift that first bit
                 * as a command, followed by whole data bytes in the same transfer. */
                const uint64_t rest = tx >> 1;
                spi_transaction_ext_t t = {
                    .base = {.flags = SPI_TRANS_VARIABLE_CMD, .cmd = tx & 1U,
                             .length = bits - 1U, .tx_buffer = bits > 1U ? &rest : NULL},
                    .command_bits = 1U,
                };
                return spi_device_polling_transmit(s_swd_dev, &t.base) == ESP_OK;
            }
            if (bits <= 32U) {
                spi_transaction_t t = {
                    .flags = SPI_TRANS_USE_TXDATA,
                    .length = bits,
                };
                t.tx_data[0] = (uint8_t)tx;
                t.tx_data[1] = (uint8_t)(tx >> 8);
                t.tx_data[2] = (uint8_t)(tx >> 16);
                t.tx_data[3] = (uint8_t)(tx >> 24);
                return spi_device_polling_transmit(s_swd_dev, &t) == ESP_OK;
            }
            uint8_t buf[8] __attribute__((aligned(4)));
            memcpy(buf, &tx, sizeof(buf));
            spi_transaction_t t = {.length = bits, .tx_buffer = buf};
            return spi_device_polling_transmit(s_swd_dev, &t) == ESP_OK;
        }
        if (bits <= 32U) {
            spi_transaction_t r = {
                .flags = SPI_TRANS_USE_RXDATA,
                .rxlength = bits,
            };
            if (spi_device_polling_transmit(s_swd_dev, &r) != ESP_OK) return false;
            if (rx) {
                uint64_t acc = (uint32_t)r.rx_data[0] | ((uint32_t)r.rx_data[1] << 8) |
                               ((uint32_t)r.rx_data[2] << 16) | ((uint32_t)r.rx_data[3] << 24);
                if (bits < 32U) acc &= (1ULL << bits) - 1ULL;
                *rx = acc;
            }
            return true;
        }
        uint8_t buf[8] __attribute__((aligned(4))) = {0};
        spi_transaction_t r = {.rxlength = bits, .rx_buffer = buf};
        if (spi_device_polling_transmit(s_swd_dev, &r) != ESP_OK) return false;
        if (rx) {
            uint64_t acc = 0U;
            memcpy(&acc, buf, sizeof(acc));
            if (bits < 64U) acc &= (1ULL << bits) - 1ULL;
            *rx = acc;
        }
        return true;
    }

    uint64_t acc = 0U;
    for (unsigned i = 0; i < bits; ++i) {
        if ((i & 15U) == 0U && probex_transport_protocol_reset_pending()) return false;
        if (swd_bit_gpio(drive, ((tx >> i) & 1U) != 0U) && !drive) {
            acc |= (1ULL << i);
        }
    }
    if (rx) *rx = acc;
    return true;
}

/* The shared SWD state machine owns ACK, parity, turnaround and ORUNDETECT.
 * In a 34-clock read it expects the first two bits separately and the last
 * 32 in capture. Writes longer than a word consist of data, parity, idle. */
IRAM_ATTR bool swd_wire_phase(unsigned period, unsigned clocks, bool drive, uint32_t tx,
                              uint32_t *capture, uint32_t *prefix)
{
    (void)period; /* Already configured on acquire. */
    uint64_t word = tx;
    if (drive && clocks > 32U) word |= (uint64_t)__builtin_parity(tx) << 32;
    uint64_t rx = 0;
    if (!probex_swd_sequence(clocks, drive, word, capture ? &rx : NULL)) return false;
    /* Only the packet data phase uses prefix. Leave raw SWJ input alone. */
    if (s_spi_swd_active && prefix) rx = (rx << 1U) | s_spi_read_bit0;
    if (prefix) *prefix = (uint32_t)(rx & 3U);
    if (capture) *capture = (uint32_t)(prefix ? rx >> 2 : rx);
    return true;
}

IRAM_ATTR bool swd_wire_request(unsigned period, unsigned tx_bits, uint16_t tx,
                                unsigned rx_bits, uint32_t *capture)
{
#if CONFIG_PROBEX_SWD_COMBINE_REQUEST_ACK
    if (s_spi_swd_active) {
        if (s_link != ESP_ARM_SWD || probex_transport_protocol_reset_pending()) return false;
#if CONFIG_PROBEX_SWD_SPI_FAST
        if (!swd_spi_request(tx_bits, tx, rx_bits, capture)) return false;
#else
        /* C6 half-duplex supports a command followed by RX. */
        spi_transaction_ext_t t = {
            .base = {
                .flags = SPI_TRANS_VARIABLE_CMD | SPI_TRANS_USE_RXDATA,
                .cmd = tx,
                .rxlength = rx_bits,
            },
            .command_bits = tx_bits,
        };
        /* The request may already be on the wire. Never replay it on error. */
        if (spi_device_polling_transmit(s_swd_dev, &t.base) != ESP_OK) return false;
        *capture = t.base.rx_data[0];
#endif
    } else
#endif
    {
        if (!swd_wire_phase(period, tx_bits, true, tx, NULL, NULL) ||
            !swd_wire_phase(period, rx_bits, false, 0, capture, NULL)) return false;
    }
    if (s_spi_swd_active) {
        /* C6 SPI2 samples ACK at bits 0..2 in both transfer modes. Restore
         * the shared wire layout (turnaround, ACK) without changing clocks. */
        s_spi_read_bit0 = (*capture >> 3U) & 1U;
        *capture = (*capture & 7U) << 1U;
    }
    return true;
}

#if CONFIG_PROBEX_SWD_DEDIC_READ
void probex_swd_batch_enable(void)
{
    s_dap_batch = s_spi_swd_active && s_link == ESP_ARM_SWD;
}
#endif

IRAM_ATTR bool probex_swd_exchange(uint8_t request, uint32_t *data, uint8_t *ack)
{
    if (s_link != ESP_ARM_SWD || !ack) return false;
    uint32_t ignored = 0;
    *ack = SWD_NO_ACK;
#if CONFIG_PROBEX_SWD_DEDIC_READ
    /* ORUNDETECT needs a data phase even on WAIT/FAULT. Leave that case
     * and all writes on SPI2. Never retry after a request has been issued. */
    if (s_dap_batch && (request & SWD_REQ_READ) && !(request & SWD_REQ_ORUN) &&
        !s_swd_spi_fault && (s_dap_pads || swd_dedic_begin())) {
        s_dap_pads = true;
        const uint32_t bits = request & 15U;
        const uint32_t header = 0x81U | (bits << 1U) | (__builtin_parity(bits) << 5U);
        const bool ok = swd_dedic_dap_read(s_dedic.clk, s_dedic.data, s_dedic.input,
                                           data ? data : &ignored, header, s_dedic.output_bit, ack);
        if (!ok)
            dap_release_pads();
        return ok || *ack == SWD_ACK_WAIT || *ack == SWD_ACK_FAULT;
    }
    dap_release_pads();
#endif
    return swd_wire_packet(s_half, request, data ? data : &ignored, ack, 2U, false);
}

bool probex_swd_transfer(uint32_t hz, bool select_swd, uint8_t request, uint32_t *data, uint8_t *ack)
{
    if (ack) *ack = 0x07U;
    if (!probex_swd_start(hz)) return false;
    bool ok = true;
    if (select_swd) {
        ok = probex_swd_sequence(50U, true, 0x0003FFFFFFFFFFFFULL, NULL) &&
             probex_swd_sequence(16U, true, 0xE79EU, NULL) &&
             probex_swd_sequence(50U, true, 0x0003FFFFFFFFFFFFULL, NULL) &&
             probex_swd_sequence(4U, true, 0U, NULL);
    }
    if (ok) ok = probex_swd_exchange(request, data, ack);
    probex_swd_stop();
    return ok;
}

#if CONFIG_PROBEX_SWD_DEDIC_READ
/* Called once per group after masking interrupts, before any wire activity. */
IRAM_ATTR bool esp_swd_dedic_active(void)
{
    return s_link == ESP_ARM_SWD && !probex_transport_protocol_reset_pending();
}

IRAM_ATTR bool probex_swd_sample_acquire(void)
{
    return s_link == ESP_ARM_SWD && s_spi_swd_active && !s_swd_spi_fault && swd_dedic_begin();
}

IRAM_ATTR bool probex_swd_sample_post(uint8_t *previous)
{
    /* TAR stays fixed (CSW.AddrInc=Off). Use one checked 0x9f assembly
     * transfer per timestamp, with MIE restored between samples. The first
     * response belongs to the previous AP transaction, not this sample. */
    uint32_t discard;
    return swd_dedic_read_burst(s_dedic.clk, s_dedic.data, s_dedic.input,
                                previous ? previous : (uint8_t *)&discard, 1U);
}

IRAM_ATTR void probex_swd_sample_release(void)
{
    swd_dedic_end();
}
#endif

IRAM_ATTR bool probex_swd_mem_ap_burst(unsigned words, const uint8_t *write_data, uint8_t *read_data)
{
    if (s_link != ESP_ARM_SWD) return false;
#if CONFIG_PROBEX_SWD_DEDIC_READ
#if CONFIG_PROBEX_SWD_DEDIC_WRITE
    /* TAR is already set. Once a DRW is issued, never retry it on SPI2.
     * The DAP layer drains posted writes and checks sticky status. */
    if (write_data && !read_data && words > 1U && s_spi_swd_active &&
        !s_swd_spi_fault && swd_dedic_begin()) {
        const bool ok = swd_dedic_write_burst(s_dedic.clk, s_dedic.data, s_dedic.input,
                                              write_data, words, s_dedic.output_bit);
        swd_dedic_end();
        return ok;
    }
#endif
    /* Let SPI2 prime the posted read. Never replay a DRW after a wire error. */
    if (!write_data && read_data && words > 1U && s_spi_swd_active &&
        !s_swd_spi_fault && swd_dedic_begin()) {
        const bool ok = swd_dedic_read_burst(s_dedic.clk, s_dedic.data, s_dedic.input,
                                             read_data, words);
        swd_dedic_end();
        return ok;
    }
#endif
    const bool write = (write_data != NULL);
    const uint8_t req = write ? 0x0DU : 0x0FU;
    /* Only defer idle inside this burst. SPI2 sends the low bits first,
     * so each subsequent 10-bit command starts with the two idle clocks.
     * Keep the ACK and parity checks before issuing the next request. */
#if CONFIG_PROBEX_SWD_BURST_IDLE
    const bool fold_idle = !write && s_spi_swd_active && words > 1U;
#else
    const bool fold_idle = false;
#endif
    for (unsigned i = 0; i < words; ++i) {
        uint32_t w = write ? probex_load_le32(write_data + i * 4U) : 0U;
        uint8_t ack = SWD_NO_ACK;
        const unsigned lead = fold_idle && i != 0U ? 2U : 0U;
        const unsigned idle = fold_idle && i + 1U < words ? 0U : 2U;
        if (s_link != ESP_ARM_SWD ||
            !swd_wire_packet(s_half, req, &w, &ack, idle, lead) || ack != SWD_ACK_OK)
            return false;
        if (!write && read_data) probex_store_le32(read_data + i * 4U, w);
    }
    return true;
}

/* Arm JTAG (PARLIO TX+RX up to 20 MHz) */
bool probex_wire_arm_jtag_active(void) { return s_link == ESP_ARM_JTAG; }
bool probex_wire_arm_jtag_start(uint32_t hz) { return arm_acquire(hz, ESP_ARM_JTAG, false); }
void probex_wire_arm_jtag_stop(void) { esp_arm_park(); }

static inline void pack_ajtag_sym(uint8_t *buf, size_t idx, bool tdi, bool tms)
{
    const uint8_t sym = (uint8_t)((tdi ? 1U : 0U) | (tms ? 2U : 0U));
    const unsigned sh = (unsigned)((idx & 3U) * 2U);
    buf[idx >> 2] = (uint8_t)((buf[idx >> 2] & ~(3U << sh)) | (sym << sh));
}

bool probex_wire_arm_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t count)
{
    return s_link == ESP_ARM_JTAG && esp_jtag_execute(cycles, tdo, count);
}

/* Fast geometry puts the target next to TDO. An optional BYPASS TAP adds
 * one trailing shift clock, not a leading response bit. The final request
 * remains posted: the shared MEM-AP layer drains it before changing TAR. */
static bool arm_jtag_dr(uint64_t request, bool bypass, bool capture_data,
                        unsigned extra_idle, uint64_t *response)
{
    enum { MAX_IDLE = 128, MAX_CLOCKS = 5 + 36 };
    if (s_link != ESP_ARM_JTAG || !response || extra_idle > MAX_IDLE) return false;
    const unsigned bits = bypass ? 36U : 35U;
    const unsigned clocks = 5U + bits;
    uint8_t tx[(MAX_CLOCKS + 3) / 4] = {0};
    uint8_t rx[(MAX_CLOCKS + 7) / 8] = {0};
    pack_ajtag_sym(tx, 0, false, true);
    for (unsigned i = 0; i < bits; ++i) {
        pack_ajtag_sym(tx, 3U + i, ((request >> i) & 1U) != 0U, i + 1U == bits);
    }
    pack_ajtag_sym(tx, 3U + bits, false, true);
    if (!esp_jtag_scan_rti(tx, rx, clocks, extra_idle)) return false;
    uint64_t raw = 0;
    memcpy(&raw, rx, 5U); /* 3 entry clocks + 35 JTAG-DP bits */
    *response = (raw >> 3) & (capture_data ? (UINT64_C(1) << 35) - 1U : 7U);
    return true;
}

bool probex_arm_jtag_scan(uint64_t request, bool bypass, bool capture_data, uint64_t *response)
{
    return arm_jtag_dr(request, bypass, capture_data, 0, response);
}

unsigned probex_wire_arm_jtag_mem_batch(bool bypass, unsigned words, const uint8_t *write,
                                        uint8_t *read, unsigned extra_idle, uint8_t *ack)
{
    if (!ack) return 0;
    *ack = 0;
    for (unsigned i = 0; i < words; ++i) {
        const uint32_t w = write ? probex_load_le32(write + i * 4U) : 0;
        const uint64_t req = ((uint64_t)w << 3) | (write ? 6U : 7U); /* APACC.DRW */
        uint64_t resp;
        if (!arm_jtag_dr(req, bypass, read && i, extra_idle, &resp)) {
            *ack = 0; /* Acceptance unknown: never retry as WAIT. */
            return i;
        }
        *ack = (uint8_t)(resp & 7U);
        if (*ack != 2U) return i;
        if (read && i) probex_store_le32(read + (i - 1U) * 4U, (uint32_t)(resp >> 3));
    }
    return words;
}
