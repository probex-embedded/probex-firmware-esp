/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "board_hal.h"
#include "board_pins.h"
#include "esp_gpio_fast.h"
#include "esp_log.h"
#include "p5_protocol.h"
#include "probex_build_info.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"

extern void esp_arm_park(void);
extern bool esp_arm_pins_active(void);
extern void esp_cjtag_emergency_disable(void);
extern void esp_wch_emergency_disable(void);
extern void esp_jtag_release(void);
extern bool esp_jtag_pins_active(void);
extern void esp_spi_close_all(void);

static const char *TAG = "probex_board";

static const int s_gpios[P5_GPIO_COUNT] = {
    ESP_PIN_IO0, ESP_PIN_IO1, ESP_PIN_IO2, ESP_PIN_IO3, ESP_PIN_IO4, ESP_PIN_IO5,
};
static const int s_reset_pins[2] = {
    ESP_PIN_NRST, ESP_PIN_NTRST,
};

static probex_board_info_t s_board_info = {
    .jtag_max_clock_hz = ESP_JTAG_MAX_HZ,
    .dmi_41_variable_idle = true,
    .arm_jtag_max_clock_hz = ESP_SWD_MAX_HZ,
#if !defined(CONFIG_IDF_TARGET_ESP32C6) || ESP_PIN_DATA_NOE < 0
    .swd_max_clock_hz = ESP_SWD_MAX_HZ,
    .swd_clock_bitmap_word0 = ESP_FREQ_BM_W0,
    .swd_clock_bitmap_word3 = ESP_FREQ_BM_W3,
    .cjtag_max_clock_hz = ESP_CJTAG_MAX_HZ,
    .cjtag_supported = true,
    .wch_transports_supported = true,
#endif
    .arm_core_banked_reads = true,
    .arm_mem_burst_all_rates = true,
    .swd_burst_irq_safe = true,
    .arm_jtag_clock_bitmap_word0 = ESP_FREQ_BM_W0,
    .arm_jtag_clock_bitmap_word3 = ESP_FREQ_BM_W3,
    .vtref_default_preset = PROBEX_VOLTAGE_3V3,
    .vtref_preset_mask = 1U << PROBEX_VOLTAGE_3V3,
    .target_reset_supported = true,
    .jtag_trst_supported = true,
#if (CONFIG_PROBEX_STATUS_LED_GPIO >= 0) && !defined(CONFIG_PROBEX_STATUS_LED_IS_WS2812)
    .status_led_supported = true,
#else
    .status_led_supported = false,
#endif
};

const probex_board_info_t *probex_board_info(void)
{
    return &s_board_info;
}

void probex_board_debug_log(const char *text)
{
    if (text) {
        ESP_LOGI(TAG, "%s", text);
    }
}

void probex_board_init(void)
{
    s_board_info.cpu_clock_hz = probex_pal_cycles_hz();
    esp_fast_gpio_setup_input(ESP_PIN_TCK);
    esp_fast_gpio_setup_input(ESP_PIN_TMS);
    esp_fast_gpio_setup_input(ESP_PIN_TDI);
    esp_fast_gpio_setup_input(ESP_PIN_TDO);
#if ESP_PIN_DATA_NOE >= 0
    /* Active-low 74LVC1G125 output enable: idle HIGH (Hi-Z towards target). */
    esp_fast_gpio_setup_bidir(ESP_PIN_DATA_NOE, true, true);
#endif
    probex_p5_session_reset();
    ESP_LOGI(TAG, "Debug pins (strapping-free): TCK=%d TMS/SWDIO=%d TDI/CS#=%d TDO=%d nOE=%d nRST=%d nTRST=%d",
             ESP_PIN_TCK, ESP_PIN_TMS, ESP_PIN_TDI, ESP_PIN_TDO, ESP_PIN_DATA_NOE, ESP_PIN_NRST, ESP_PIN_NTRST);
    ESP_LOGI(TAG, "Target rates: JTAG %u MHz (PARLIO), SWD %u MHz (SPI2 3-wire), cJTAG %u MHz, SDI %u MHz (RMT), RVSWD %u MHz",
             ESP_JTAG_MAX_HZ / 1000000U, ESP_SWD_MAX_HZ / 1000000U,
             ESP_CJTAG_MAX_HZ / 1000000U, ESP_WCH_SDI_MAX_HZ / 1000000U,
             ESP_WCH_RVSWD_MAX_HZ / 1000000U);
}

void probex_board_mark_boot_success(void) {}

bool probex_board_poll(bool cdc_open)
{
    (void)cdc_open;
    return false;
}

probex_status_t probex_board_bootloader_status(probex_bootloader_t destination)
{
    (void)destination;
    return PROBER_STATUS_UNAVAILABLE;
}

probex_status_t probex_board_enter_bootloader(probex_bootloader_t destination)
{
    (void)destination;
    return PROBER_STATUS_UNAVAILABLE;
}

bool probex_board_cdc_tx_ready(bool cdc_open)
{
    (void)cdc_open;
    return false;
}

bool probex_board_get_voltage_status(probex_board_voltage_status_t *out)
{
    /* Fixed 3.3 V I/O: no target-voltage sensor is present. */
    (void)out;
    return false;
}

probex_voltage_preset_t probex_board_get_voltage_preset(void)
{
    return PROBEX_VOLTAGE_3V3;
}

probex_status_t probex_board_set_voltage_preset(probex_voltage_preset_t preset, bool *reconnect)
{
    if (reconnect) {
        *reconnect = false;
    }
    return preset == PROBEX_VOLTAGE_3V3 ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
}

bool probex_board_voltage_matched_for_debug(void)
{
    return true;
}

bool probex_board_status_led_init(void)
{
#if (CONFIG_PROBEX_STATUS_LED_GPIO >= 0) && !defined(CONFIG_PROBEX_STATUS_LED_IS_WS2812)
    esp_fast_gpio_setup_bidir(CONFIG_PROBEX_STATUS_LED_GPIO, true, false);
    return true;
#else
    return false;
#endif
}

void probex_board_status_led_poll(probex_status_led_state_t state)
{
#if (CONFIG_PROBEX_STATUS_LED_GPIO >= 0) && !defined(CONFIG_PROBEX_STATUS_LED_IS_WS2812)
    esp_fast_gpio_set(CONFIG_PROBEX_STATUS_LED_GPIO, state == PROBEX_STATUS_LED_READY);
#else
    (void)state;
#endif
}

void probex_status_led_init(void) { (void)probex_board_status_led_init(); }
void probex_status_led_poll(void) {}
bool probex_board_debug_gpio_available(void) { return true; }

void probex_board_debug_pins_park(void)
{
    probex_board_debug_pins_release();
}

void probex_board_debug_pins_clear_park(void) {}

void probex_board_debug_pins_release(void)
{
    esp_arm_park();
    esp_jtag_release();
#if ESP_PIN_DATA_NOE >= 0
    esp_fast_gpio_set(ESP_PIN_DATA_NOE, true);
#endif
}

void probex_board_debug_pins_emergency_disable(void)
{
    esp_arm_park();
    esp_jtag_release();
    esp_cjtag_emergency_disable();
    esp_wch_emergency_disable();
    esp_fast_gpio_output(ESP_PIN_TCK, false);
    esp_fast_gpio_output(ESP_PIN_TMS, false);
    esp_fast_gpio_output(ESP_PIN_TDI, false);
    esp_fast_gpio_output(ESP_PIN_TDO, false);
#if ESP_PIN_DATA_NOE >= 0
    esp_fast_gpio_set(ESP_PIN_DATA_NOE, true);
#endif
}

void probex_wire_emergency_disable(void)
{
    probex_board_debug_pins_emergency_disable();
}

/* Logical GPIO / Reset hooks for p5_protocol.c (0x80). QSPI (0x81) is disabled. */
void p5_gpio_config(unsigned line, bool output, bool high)
{
    if (line < P5_GPIO_COUNT) {
        esp_fast_gpio_setup_bidir(s_gpios[line], output, high);
    }
}

void p5_gpio_write(unsigned line, bool high)
{
    if (line < P5_GPIO_COUNT) {
        esp_fast_gpio_set(s_gpios[line], high);
    }
}

bool p5_gpio_read(unsigned line)
{
    return (line < P5_GPIO_COUNT) ? esp_fast_gpio_get(s_gpios[line]) : false;
}

void p5_reset_drive(unsigned line, bool asserted)
{
    if (line <= P5_NTRST) {
        esp_fast_gpio_setup_bidir(s_reset_pins[line], asserted, false);
    }
}

void p5_qspi_open(void) {}
void p5_qspi_select(void) {}
void p5_qspi_close(uint32_t half) { (void)half; }
void p5_qspi_direction(uint8_t mask) { (void)mask; }
uint8_t p5_qspi_cycle(uint8_t driven, uint8_t value, uint32_t half)
{
    (void)driven;
    (void)value;
    (void)half;
    return 0U;
}
