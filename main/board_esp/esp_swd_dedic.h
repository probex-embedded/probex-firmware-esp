/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_ESP_SWD_DEDIC_H
#define PROBEX_ESP_SWD_DEDIC_H

#include "driver/dedic_gpio.h"
#include "hal/dedic_gpio_cpu_ll.h"
#include "hal/gpio_ll.h"
#include "soc/io_mux_reg.h"

/* The assembly loop stores only ACK- and parity-checked posted words. */
bool swd_dedic_read_burst(uint32_t clk, uint32_t data, uint32_t input,
                          uint8_t *destination, unsigned words);
bool swd_dedic_write_burst(uint32_t clk, uint32_t data, uint32_t input,
                           const uint8_t *source, unsigned words, uint32_t output_bit);
bool swd_dedic_dap_read(uint32_t clk, uint32_t data, uint32_t input, uint32_t *word,
                        uint32_t header, uint32_t output_bit, uint8_t *ack);
bool esp_swd_dedic_active(void);

static struct {
    dedic_gpio_bundle_handle_t bundle;
    uint32_t clk, data, input, output_bit;
    bool eligible, idle_high;
} s_dedic;

static void swd_dedic_prepare(uint32_t hz, bool idle_high)
{
    s_dedic.eligible = hz == 20000000U && probex_pal_cycles_hz() == 160000000U &&
                       ESP_PIN_TCK == 6 && ESP_PIN_TMS == 7 && ESP_PIN_DATA_NOE < 0;
    s_dedic.idle_high = idle_high;
}

/* Keep SPI2 acquired and idle. Native FSPI bypasses the matrix, so its
 * dedicated GPIO routes can stay allocated until the session is parked. */
static inline void swd_dedic_native(void)
{
    PIN_FUNC_SELECT(IO_MUX_GPIO6_REG, FUNC_MTCK_FSPICLK);
    PIN_FUNC_SELECT(IO_MUX_GPIO7_REG, FUNC_MTDO_FSPID);
}

static inline void swd_dedic_idle(void)
{
    RV_CLEAR_CSR(CSR_GPIO_OUT_USER, s_dedic.data);
    if (s_dedic.idle_high) RV_SET_CSR(CSR_GPIO_OUT_USER, s_dedic.clk);
    else RV_CLEAR_CSR(CSR_GPIO_OUT_USER, s_dedic.clk);
    RV_SET_CSR(CSR_GPIO_OEN_USER, s_dedic.clk | s_dedic.data);
}

static bool swd_dedic_allocate(void)
{
    /* Bundle creation switches the mux and enables both outputs. Freeze
     * the existing idle levels while IDF allocates channels, with IRQs on. */
    const int pins[] = {ESP_PIN_TCK, ESP_PIN_TMS};
    const dedic_gpio_bundle_config_t cfg = {
        .gpio_array = pins, .array_size = 2, .flags = {.in_en = 1, .out_en = 1},
    };
    if (gpio_hold_en(ESP_PIN_TCK) != ESP_OK) return false;
    if (gpio_hold_en(ESP_PIN_TMS) != ESP_OK) {
        gpio_hold_dis(ESP_PIN_TCK);
        return false;
    }
    bool ready = false;
    dedic_gpio_bundle_handle_t bundle = NULL;
    if (dedic_gpio_new_bundle(&cfg, &bundle) == ESP_OK) {
        uint32_t out, in;
        if (dedic_gpio_get_out_offset(bundle, &out) == ESP_OK &&
            dedic_gpio_get_in_offset(bundle, &in) == ESP_OK) {
            s_dedic.clk = 1U << out;
            s_dedic.data = 2U << out;
            s_dedic.input = in + 1U;
            s_dedic.output_bit = out + 1U;
            s_dedic.bundle = bundle;
            swd_dedic_idle();
            ready = true;
        } else {
            dedic_gpio_del_bundle(bundle);
        }
    }
    swd_dedic_native();
    gpio_hold_dis(ESP_PIN_TMS);
    gpio_hold_dis(ESP_PIN_TCK);
    return ready;
}

static IRAM_ATTR bool swd_dedic_begin(void)
{
    if (!s_dedic.eligible || probex_transport_protocol_reset_pending()) return false;
    if (REG_GET_FIELD(IO_MUX_GPIO6_REG, MCU_SEL) != FUNC_MTCK_FSPICLK ||
        REG_GET_FIELD(IO_MUX_GPIO7_REG, MCU_SEL) != FUNC_MTDO_FSPID) return false;
    /* Do not take over externally held pads or an unexpected clock phase. */
    if (gpio_ll_is_digital_io_hold(&GPIO, ESP_PIN_TCK) ||
        gpio_ll_is_digital_io_hold(&GPIO, ESP_PIN_TMS) ||
        esp_fast_gpio_get(ESP_PIN_TCK) != s_dedic.idle_high) return false;
    if (!s_dedic.bundle && !swd_dedic_allocate()) {
        s_dedic.eligible = false;
        return false;
    }
    const uint32_t irq = probex_pal_irq_lock();
    /* The preceding SPI2 read has completed its trailing idle. Freeze
     * SWCLK while switching the data pad and its output enable first. */
    gpio_ll_hold_en(&GPIO, ESP_PIN_TCK);
    swd_dedic_idle();
    PIN_FUNC_SELECT(IO_MUX_GPIO7_REG, FUNC_MTDO_GPIO7);
    PIN_FUNC_SELECT(IO_MUX_GPIO6_REG, FUNC_MTCK_GPIO6);
    gpio_ll_hold_dis(&GPIO, ESP_PIN_TCK);
    probex_pal_irq_unlock(irq);
    return true;
}

static IRAM_ATTR void swd_dedic_end(void)
{
    const uint32_t irq = probex_pal_irq_lock();
    /* Mode 0 needs the final falling edge while GPIO still owns both
     * pins. Mode 3 already ends high. Never drive an unrecognized ACK. */
    if (!s_dedic.idle_high) RV_CLEAR_CSR(CSR_GPIO_OUT_USER, s_dedic.clk);
    gpio_ll_hold_en(&GPIO, ESP_PIN_TCK);
    swd_dedic_native();
    RV_CLEAR_CSR(CSR_GPIO_OEN_USER, s_dedic.clk | s_dedic.data);
    gpio_ll_hold_dis(&GPIO, ESP_PIN_TCK);
    probex_pal_irq_unlock(irq);
}

static void swd_dedic_release(void)
{
    if (s_dedic.bundle) {
        RV_CLEAR_CSR(CSR_GPIO_OEN_USER, s_dedic.clk | s_dedic.data);
        dedic_gpio_del_bundle(s_dedic.bundle);
        s_dedic.bundle = NULL;
    }
    s_dedic.eligible = false;
}

#endif
