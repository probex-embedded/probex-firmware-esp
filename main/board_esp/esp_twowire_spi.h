/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_ESP_TWOWIRE_SPI_H
#define PROBEX_ESP_TWOWIRE_SPI_H

/* C6 SPI2 mode 3. The command and optional address drive DATA. SIO
 * releases it for MISO, even when only a single TDO bit is requested.
 * No CS, dummy bits or DMA padding on the wire. */
#include "board_pins.h"
#include "driver/spi_master.h"
#include "esp_cpu.h"
#include "esp_gpio_fast.h"
#include "freertos/FreeRTOS.h"
#include "hal/spi_ll.h"
#include "probex_transport.h"
#include "soc/gpio_pins.h"
#include "tcp_server.h"

typedef struct {
    spi_device_handle_t device;
    const atomic_bool *reset;
    uint32_t timeout_cycles;
    bool faulted;
} esp_twowire_spi_t;

/* Only observe cancellation here. No TCP state is consumed by the wire. */
static inline bool tw_cancelled(const esp_twowire_spi_t *bus)
{
    return atomic_load_explicit(bus->reset, memory_order_relaxed);
}

/* The wire owns both matrix outputs. Switch source and OE in one write
 * so a software handoff cannot briefly enable the wrong data source. */
static inline void tw_route(int pin, unsigned signal, bool software_oe)
{
    const gpio_func_out_sel_cfg_reg_t cfg = {.out_sel = signal, .oen_sel = software_oe};
    GPIO.func_out_sel_cfg[pin].val = cfg.val;
}

static inline void tw_data_enable(bool enable)
{
    /* GPIO_ENABLE for DATA is zero outside the narrow GPIO handoff. */
    tw_route(ESP_PIN_TMS, FSPID_OUT_IDX, !enable);
}

static inline bool tw_updated(uint32_t timeout)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    if (__builtin_expect(!hw->cmd.update, 1)) return true;
    const uint32_t start = esp_cpu_get_cycle_count();
    while (hw->cmd.update) {
        if (esp_cpu_get_cycle_count() - start >= timeout) return false;
    }
    return true;
}

static inline void tw_apply(void)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    hw->cmd.val = (spi_cmd_reg_t){.update = 1}.val;
}

static inline void tw_close(esp_twowire_spi_t *bus)
{
    if (!bus->device) return;
    esp_fast_gpio_setup_input(ESP_PIN_TMS);
    esp_fast_gpio_setup_input(ESP_PIN_TCK);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPID_IN_IDX, false);
    spi_device_release_bus(bus->device);
    (void)spi_bus_remove_device(bus->device);
    (void)spi_bus_free(SPI2_HOST);
    *bus = (esp_twowire_spi_t){0};
}

static inline bool tw_open(esp_twowire_spi_t *bus, uint32_t hz, bool idle_high)
{
    /* Let IDF own the host, power lock and clock setup. Route the pins
     * only after CPOL is high. Escape and narrow turnaround also need GPIO. */
    const spi_bus_config_t pins = {
        .mosi_io_num = -1, .miso_io_num = -1, .sclk_io_num = -1,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = 64, .flags = SPICOMMON_BUSFLAG_MASTER,
    };
    const spi_device_interface_config_t cfg = {
        .mode = 3, .clock_source = SPI_CLK_SRC_PLL_F80M, .clock_speed_hz = (int)hz,
        .spics_io_num = -1, .queue_size = 1,
        .flags = SPI_DEVICE_3WIRE | SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY,
    };
    if (bus->device || spi_bus_initialize(SPI2_HOST, &pins, SPI_DMA_DISABLED) != ESP_OK) return false;
    spi_device_handle_t dev;
    if (spi_bus_add_device(SPI2_HOST, &cfg, &dev) != ESP_OK) goto free_bus;
    int khz;
    if (spi_device_get_actual_freq(dev, &khz) != ESP_OK || khz * 1000U != hz ||
        spi_device_acquire_bus(dev, portMAX_DELAY) != ESP_OK) {
        (void)spi_bus_remove_device(dev);
        goto free_bus;
    }
    /* One 512-bit FIFO at 100 kHz needs 5.12 ms. Allow 10 ms. */
    *bus = (esp_twowire_spi_t){
        .device = dev, .reset = probex_tcp_reset_flag(), .timeout_cycles = probex_pal_cycles_hz() / 100U,
    };
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    spi_ll_set_data_pin_idle_level(hw, idle_high);
    hw->user.cs_hold = 0;
    /* The only address phase is the 32-bit RVSWD write field. */
    spi_ll_set_addr_bitlen(hw, 32);
    hw->user.usr_addr = 0;
    tw_apply();
    if (!tw_updated(bus->timeout_cycles) ||
        probex_transport_protocol_reset_pending()) {
        tw_close(bus);
        return false;
    }
    esp_fast_gpio_setup_bidir(ESP_PIN_TMS, false, idle_high);
    esp_fast_gpio_setup_bidir(ESP_PIN_TCK, true, true);
    esp_rom_gpio_connect_in_signal(ESP_PIN_TMS, FSPID_IN_IDX, false);
    esp_rom_gpio_connect_out_signal(ESP_PIN_TCK, FSPICLK_OUT_IDX, false, false);
    tw_data_enable(false);
    return true;

free_bus:
    (void)spi_bus_free(SPI2_HOST);
    return false;
}

/* Check cancellation at each launch boundary, including after UPDATE.
 * A failed transfer must be parked, never retried on the same wire. */
static inline bool tw_fault(esp_twowire_spi_t *bus)
{
    bus->faulted = true;
    (void)gpio_output_disable(ESP_PIN_TMS);
    (void)gpio_output_disable(ESP_PIN_TCK);
    return false;
}

/* Stage the next APB configuration while USR is active. Synchronize it
 * only after USR clears. A register update alone never generates clocks. */
static inline bool tw_sync(esp_twowire_spi_t *bus)
{
    tw_apply();
    return tw_updated(bus->timeout_cycles) || tw_fault(bus);
}

static inline bool IRAM_ATTR tw_trigger(esp_twowire_spi_t *bus, bool reconnect)
{
    if (__builtin_expect(tw_cancelled(bus), 0)) return false;
    if (reconnect) tw_data_enable(true);
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    hw->cmd.val = (spi_cmd_reg_t){.usr = 1}.val;
    return true;
}

static inline bool tw_launch(esp_twowire_spi_t *bus)
{
    return bus->device && !bus->faulted && tw_sync(bus) && tw_trigger(bus, false);
}

static inline bool IRAM_ATTR tw_wait(esp_twowire_spi_t *bus)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    const uint32_t start = esp_cpu_get_cycle_count();
    /* Poll in groups so the cycle counter is off the completion path.
     * Each volatile read is a new sample. The deadline bounds all groups. */
    while (hw->cmd.usr) {
        if (!hw->cmd.usr || !hw->cmd.usr) break;
        if (esp_cpu_get_cycle_count() - start >= bus->timeout_cycles) return tw_fault(bus);
    }
    return true;
}

static inline bool tw_start(esp_twowire_spi_t *bus)
{
    return tw_launch(bus) && tw_wait(bus);
}

/* 0..16 command bits, optionally followed by a 32-bit address field.
 * The C6 FIFO is dedicated to the reply. Both wire directions are MSB-first. */
static inline void tw_configure(unsigned cmd, unsigned bits,
                               const uint32_t *addr, unsigned rx)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    const spi_user_reg_t user = {
        .sio = 1, .usr_command = bits != 0, .usr_addr = addr != NULL, .usr_miso = rx != 0,
    };
    hw->user.val = user.val;
    if (bits) {
        const spi_user2_reg_t command = {
            .usr_command_bitlen = bits - 1U, .mst_rempty_err_end_en = 1,
            .usr_command_value = __builtin_bswap16((uint16_t)(cmd << (16U - bits))),
        };
        hw->user2.val = command.val;
    }
    if (addr) hw->addr.val = *addr;
    if (rx) hw->ms_dlen.val = rx - 1U;
}

static inline bool tw_transfer(esp_twowire_spi_t *bus, unsigned cmd, unsigned bits,
                               const uint32_t *addr, unsigned rx)
{
    tw_configure(cmd, bits, addr, rx);
    return tw_start(bus);
}
#endif
