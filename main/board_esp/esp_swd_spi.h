/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_ESP_SWD_SPI_H
#define PROBEX_ESP_SWD_SPI_H

#include "esp_cpu.h"
#include "hal/spi_ll.h"

/* IDF owns SPI2, its pins, clock, bit order and power lock throughout the
 * session. Only use the FIFO while the three-wire device owns the bus.
 * Modes 0 and 3 both use ck_out_edge=0. CS is disconnected. */
static bool s_swd_spi_fault;
static uint32_t s_swd_spi_timeout;

static inline bool swd_spi_trigger(spi_dev_t *hw)
{
    if (s_swd_spi_fault || probex_transport_protocol_reset_pending()) return false;
    const uint32_t start = esp_cpu_get_cycle_count();
    hw->cmd.val = (spi_cmd_reg_t){.update = 1}.val;
    while (hw->cmd.update) {
        if (esp_cpu_get_cycle_count() - start >= s_swd_spi_timeout) goto timeout;
    }
    hw->cmd.val = (spi_cmd_reg_t){.usr = 1}.val;
    while (hw->cmd.usr) {
        if (!hw->cmd.usr || !hw->cmd.usr) break;
        if (esp_cpu_get_cycle_count() - start >= s_swd_spi_timeout) goto timeout;
    }
    return true;
timeout:
    /* Never repeat a partially transmitted command. Block further launches
     * until teardown, including any raw SWJ sequences used in recovery. */
    s_swd_spi_fault = true;
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_output(ESP_PIN_TCK, false);
    return false;
}

static inline bool swd_spi_request(unsigned bits, uint16_t header, unsigned rx, uint32_t *capture)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    hw->user.val = (spi_user_reg_t){.sio = 1, .usr_command = 1, .usr_miso = 1}.val;
    hw->user2.val = (spi_user2_reg_t){
        .usr_command_bitlen = bits - 1U, .usr_command_value = header, .mst_rempty_err_end_en = 1,
    }.val;
    hw->ms_dlen.val = rx - 1U;
    if (!swd_spi_trigger(hw)) return false;
    *capture = hw->data_buf[0].buf;
    return true;
}

static inline bool swd_spi_phase(unsigned bits, bool drive, uint64_t tx, uint64_t *capture)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    hw->user.val = (spi_user_reg_t){.sio = 1, .usr_mosi = drive, .usr_miso = !drive}.val;
    hw->ms_dlen.val = bits - 1U;
    if (drive) {
        hw->data_buf[0].buf = (uint32_t)tx;
        if (bits > 32U) hw->data_buf[1].buf = (uint32_t)(tx >> 32U);
    }
    if (!swd_spi_trigger(hw)) return false;
    if (!drive && capture) {
        uint64_t raw = hw->data_buf[0].buf;
        if (bits > 32U) raw |= (uint64_t)hw->data_buf[1].buf << 32U;
        *capture = bits == 64U ? raw : raw & ((1ULL << bits) - 1U);
    }
    return true;
}

#endif
