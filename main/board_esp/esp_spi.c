/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Hardware SPI2 (FSPI) + GDMA implementation of spi0_dma.h (tunnel 0x11).
 * Quad QSPI pins (DQ2/DQ3) have been removed to keep the header strapping-free.
 * Supports 1-lane and 2-lane SPI on native FSPI IO_MUX (CLK=GPIO6, MOSI=GPIO7,
 * MISO=GPIO2, CS#=GPIO18 on ESP32-C6). */
#include "spi0_dma.h"

#include <string.h>

#include "board_pins.h"
#include "driver/spi_master.h"
#include "esp_gpio_fast.h"
#include "probex_pin_arbiter.h"

#define ESP_SPI_HOST SPI2_HOST
#define ESP_SPI_MAX_TRANSFER (PROBER_MAX_WIRE_PAYLOAD - 4U)

static bool s_bus_open;
static uint32_t s_clock_hz;
static uint8_t s_mode;
static bool s_cs_asserted;
/* ESP-IDF fixes duplex mode on the device, not per transaction. Both views
 * share one SPI2 bus and one software CS; neither controls a hardware CS. */
static spi_device_handle_t s_dev;
static spi_device_handle_t s_duplex;

static bool s_xfer_done;
static probex_status_t s_xfer_status;

/* A one-way legacy buffer cannot support the bidirectional dual-I/O SPI profile. */
uint8_t probex_spi_count(void) { return ESP_PIN_DATA_NOE < 0 ? 1U : 0U; }
uint16_t probex_spi_rx_limit(void) { return (uint16_t)ESP_SPI_MAX_TRANSFER; }
uint8_t probex_spi_lane_mask(uint8_t id) { (void)id; return 0x03U; /* x1, x2 (no QSPI) */ }

static void cs_drive(bool asserted)
{
    esp_fast_gpio_set(ESP_PIN_TDI, !asserted);
    s_cs_asserted = asserted;
}

void probex_spi_close(uint8_t id)
{
    (void)id;
    if (!s_bus_open) {
        return;
    }
    cs_drive(false);
    if (s_duplex) {
        (void)spi_bus_remove_device(s_duplex);
        s_duplex = NULL;
    }
    if (s_dev) {
        (void)spi_bus_remove_device(s_dev);
        s_dev = NULL;
    }
    (void)spi_bus_free(ESP_SPI_HOST);
    esp_fast_gpio_setup_input(ESP_PIN_TCK);
    esp_fast_gpio_setup_input(ESP_PIN_TMS);
    esp_fast_gpio_setup_input(ESP_PIN_TDI);
    esp_fast_gpio_setup_input(ESP_PIN_TDO);
    s_bus_open = false;
    s_clock_hz = 0U;
    s_xfer_done = false;
}

void probex_spi_close_all(void) { probex_spi_close(0U); }

/* IDF rounds to the nearest rate. The tunnel supplies an upper bound.
 * C6 has a 1..16 prescaler, a 2..64 main divider and a bypass for 80 MHz.
 * Below 78.125 kHz, even the maximum divider needs a slower source. */
static uint32_t spi_rate_at_most(uint32_t limit, spi_clock_source_t *source)
{
    const uint32_t pll = 80000000U;
    const bool slow = limit < pll / (16U * 64U);
    const uint32_t hz = slow ? CONFIG_XTAL_FREQ * 1000000U : pll;
    *source = slow ? SPI_CLK_SRC_XTAL : SPI_CLK_SRC_PLL_F80M;
    if (limit >= hz) return hz;

    const uint32_t min_div = (hz + limit - 1U) / limit;
    uint32_t best = 0;
    for (unsigned pre = 1; pre <= 16; ++pre) {
        const unsigned n = (min_div + pre - 1U) / pre;
        if (n < 2 || n > 64) continue;
        const unsigned div = n * pre;
        if (!best || div < best) best = div;
    }
    return best ? hz / best : 0U;
}

probex_status_t probex_spi_open(uint8_t id, uint32_t requested_hz, uint8_t mode)
{
    if (id >= probex_spi_count() || mode > 3U || requested_hz < PROBEX_SPI_MIN_HZ || requested_hz > PROBEX_SPI_MAX_HZ) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (probex_pin_require(PROBEX_PIN_SPI) != PROBER_STATUS_OK) {
        return PROBER_STATUS_RESOURCE_CONFLICT;
    }
    spi_clock_source_t source;
    const uint32_t target_hz = spi_rate_at_most(requested_hz, &source);
    if (!target_hz) return PROBER_STATUS_INVALID_ARGUMENT;
    probex_spi_close(0U);

    esp_fast_gpio_setup_bidir(ESP_PIN_TDI, true, true); /* CS# idle high */
    spi_bus_config_t buscfg = {
        .mosi_io_num = ESP_PIN_TMS, /* Native FSPID (GPIO 7) */
        .miso_io_num = ESP_PIN_TDO, /* Native FSPIQ (GPIO 2) */
        .sclk_io_num = ESP_PIN_TCK, /* Native FSPICLK (GPIO 6) */
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = ESP_SPI_MAX_TRANSFER,
        .flags = SPICOMMON_BUSFLAG_MASTER,
    };
    if (spi_bus_initialize(ESP_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
        esp_fast_gpio_setup_input(ESP_PIN_TDI);
        return PROBER_STATUS_IO_FAULT;
    }

    spi_device_interface_config_t devcfg = {
        .mode = mode,
        .clock_source = source,
        .clock_speed_hz = (int)target_hz,
        .spics_io_num = -1,
        .queue_size = 1,
        .flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY,
    };
    if (spi_bus_add_device(ESP_SPI_HOST, &devcfg, &s_dev) != ESP_OK) {
        (void)spi_bus_free(ESP_SPI_HOST);
        esp_fast_gpio_setup_input(ESP_PIN_TDI);
        return PROBER_STATUS_IO_FAULT;
    }

    devcfg.flags = 0;
    if (spi_bus_add_device(ESP_SPI_HOST, &devcfg, &s_duplex) != ESP_OK) {
        (void)spi_bus_remove_device(s_dev);
        s_dev = NULL;
        (void)spi_bus_free(ESP_SPI_HOST);
        esp_fast_gpio_setup_input(ESP_PIN_TDI);
        return PROBER_STATUS_IO_FAULT;
    }

    s_bus_open = true;
    s_mode = mode;
    int actual_khz = 0;
    if (spi_device_get_actual_freq(s_dev, &actual_khz) != ESP_OK ||
        actual_khz != (int)(target_hz / 1000U)) {
        probex_spi_close(0U);
        return PROBER_STATUS_IO_FAULT;
    }
    s_clock_hz = target_hz;
    return PROBER_STATUS_OK;
}

uint32_t probex_spi_clock_hz(uint8_t id) { (void)id; return s_clock_hz; }
uint8_t probex_spi_mode(uint8_t id) { (void)id; return s_mode; }
bool probex_spi_selected(uint8_t id) { (void)id; return s_cs_asserted; }

static inline esp_err_t spi_fast_xfer(spi_device_handle_t dev, spi_transaction_t *t, size_t bytes)
{
    /* Use polling mode for short command/status frames to skip ISR/queue latency. */
    if (bytes <= 64U) {
        return spi_device_polling_transmit(dev, t);
    }
    return spi_device_transmit(dev, t);
}

probex_status_t probex_spi_transfer_start(uint8_t id, bool begin, bool end, bool duplex,
                                          const uint8_t *tx, uint16_t tx_len,
                                          uint8_t *rx, uint16_t rx_len)
{
    if (id != 0U || !s_bus_open || !s_dev) {
        return PROBER_STATUS_NOT_CONFIGURED;
    }
    if (duplex && (!tx || !rx || tx_len == 0 || tx_len != rx_len)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (begin) cs_drive(true);
    esp_err_t err = ESP_OK;
    if (duplex) {
        spi_transaction_t t = {.length = (size_t)tx_len * 8U, .rxlength = (size_t)rx_len * 8U, .tx_buffer = tx, .rx_buffer = rx};
        err = spi_fast_xfer(s_duplex, &t, tx_len);
    } else {
        if (tx_len > 0U && tx) {
            spi_transaction_t t = {.length = (size_t)tx_len * 8U, .tx_buffer = tx};
            err = spi_fast_xfer(s_dev, &t, tx_len);
        }
        if (err == ESP_OK && rx_len > 0U && rx) {
            spi_transaction_t r = {.rxlength = (size_t)rx_len * 8U, .rx_buffer = rx};
            err = spi_fast_xfer(s_dev, &r, rx_len);
        }
    }
    if (end || err != ESP_OK) cs_drive(false);
    s_xfer_status = (err == ESP_OK) ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    s_xfer_done = true;
    return PROBER_STATUS_OK;
}

/* In IDF, multiline address uses the data width; 2-lane address with
 * 1-lane data cannot be emitted by this single-transaction backend. */
static bool spi_phases_supported(const probex_spi_phases_t *p)
{
    if (!p || (p->data_lanes != 1U && p->data_lanes != 2U) ||
        (p->address_lanes != 1U && (!p->address_len || p->address_lanes != p->data_lanes))) {
        return false;
    }
    const unsigned clocks_per_unit = 8U / p->data_lanes;
    return p->dummy_clocks % clocks_per_unit == 0U &&
           p->dummy_clocks / clocks_per_unit <= PROBEX_SPI_MAX_DUMMY_UNITS;
}

probex_status_t probex_spi_read_phased_start(uint8_t id, const probex_spi_phases_t *phases,
                                             uint8_t *rx, uint16_t rx_length)
{
    if (id != 0U || !phases || !rx || rx_length == 0U || !s_bus_open || !s_dev ||
        !spi_phases_supported(phases)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    uint32_t f = SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
    if (phases->address_lanes == 2U) f |= SPI_TRANS_MULTILINE_ADDR;
    if (phases->data_lanes == 2U) f |= SPI_TRANS_MODE_DIO;
    cs_drive(true);
    spi_transaction_ext_t ext = {
        .base = {
            .flags = f,
            .cmd = phases->command,
            .addr = phases->address,
            .rxlength = (size_t)rx_length * 8U,
            .rx_buffer = rx,
        },
        .command_bits = 8U,
        .address_bits = (uint8_t)(phases->address_len * 8U),
        .dummy_bits = phases->dummy_clocks,
    };
    esp_err_t err = spi_device_transmit(s_dev, (spi_transaction_t *)&ext);
    cs_drive(false);
    s_xfer_status = (err == ESP_OK) ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    s_xfer_done = true;
    return PROBER_STATUS_OK;
}

probex_status_t probex_spi_write_phased_start(uint8_t id, const probex_spi_phases_t *phases,
                                              const uint8_t *tx, uint16_t tx_length)
{
    if (id != 0U || !phases || !tx || tx_length == 0U || !s_bus_open || !s_dev ||
        !spi_phases_supported(phases)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    uint32_t f = SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
    if (phases->address_lanes == 2U) f |= SPI_TRANS_MULTILINE_ADDR;
    if (phases->data_lanes == 2U) f |= SPI_TRANS_MODE_DIO;
    cs_drive(true);
    spi_transaction_ext_t ext = {
        .base = {
            .flags = f,
            .cmd = phases->command,
            .addr = phases->address,
            .length = (size_t)tx_length * 8U,
            .tx_buffer = tx,
        },
        .command_bits = 8U,
        .address_bits = (uint8_t)(phases->address_len * 8U),
        .dummy_bits = phases->dummy_clocks,
    };
    esp_err_t err = spi_device_transmit(s_dev, (spi_transaction_t *)&ext);
    cs_drive(false);
    s_xfer_status = (err == ESP_OK) ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    s_xfer_done = true;
    return PROBER_STATUS_OK;
}

void probex_spi_poll(void) {}

bool probex_spi_transfer_done(probex_status_t *status)
{
    if (!s_xfer_done) return false;
    if (status) *status = s_xfer_status;
    return true;
}

void probex_spi_transfer_reap(void) { s_xfer_done = false; }

void probex_spi_transfer_cancel(void)
{
    if (s_bus_open) cs_drive(false);
    s_xfer_done = false;
}

probex_status_t probex_spi_aux(uint8_t id, bool change, uint8_t drive, uint8_t *done)
{
    (void)id; (void)change; (void)drive;
    if (done) *done = 0U;
    return PROBER_STATUS_UNAVAILABLE;
}
