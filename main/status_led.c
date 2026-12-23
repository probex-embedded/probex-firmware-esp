/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "status_led.h"

#include <stdatomic.h>
#include <stdint.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "probex_pin_arbiter.h"
#include "sdkconfig.h"
#include "tcp_server.h"
#include "wifi_prov.h"

#if (CONFIG_PROBEX_STATUS_LED_GPIO >= 0) && defined(CONFIG_PROBEX_STATUS_LED_IS_WS2812)
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#define STATUS_LED_WS2812 1
#elif (CONFIG_PROBEX_STATUS_LED_GPIO >= 0)
#include "esp_gpio_fast.h"
#define STATUS_LED_GPIO 1
#endif

static const char *TAG = "probex_led";

#if defined(STATUS_LED_WS2812)
/* 10 MHz (100 ns/tick) WS2812B timing:
 *   T0H = 0.3 us (3), T0L = 0.9 us (9)
 *   T1H = 0.9 us (9), T1L = 0.3 us (3)
 */
#define WS2812_RMT_RES_HZ 10000000U

static rmt_channel_handle_t s_rmt_tx;
static rmt_encoder_handle_t s_bytes_enc;
static uint8_t s_last_grb[3];
static bool s_have_last;
#endif

static bool s_initialized;
static bool s_available;
static _Atomic bool s_error_flag;
static _Atomic uint8_t s_brightness = 20U; /* Comfortable default on DevKitC-1 */
static _Atomic uint8_t s_logical_state = (uint8_t)PROBEX_STATUS_LED_OFF;

#if defined(STATUS_LED_WS2812)
static void ws2812_write_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_available || !s_rmt_tx || !s_bytes_enc) {
        return;
    }
    const uint8_t pct = atomic_load(&s_brightness);
    uint8_t grb[3] = {
        (uint8_t)(((uint32_t)g * pct) / 100U),
        (uint8_t)(((uint32_t)r * pct) / 100U),
        (uint8_t)(((uint32_t)b * pct) / 100U),
    };
    if (s_have_last &&
        grb[0] == s_last_grb[0] &&
        grb[1] == s_last_grb[1] &&
        grb[2] == s_last_grb[2]) {
        return;
    }
    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags = { .eot_level = 0 },
    };
    if (rmt_transmit(s_rmt_tx, s_bytes_enc, grb, sizeof(grb), &tx_cfg) == ESP_OK) {
        (void)rmt_tx_wait_all_done(s_rmt_tx, 10);
        s_last_grb[0] = grb[0];
        s_last_grb[1] = grb[1];
        s_last_grb[2] = grb[2];
        s_have_last = true;
    }
}

static bool ws2812_hw_init(void)
{
    rmt_tx_channel_config_t chan_cfg = {
        .gpio_num = (gpio_num_t)CONFIG_PROBEX_STATUS_LED_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = WS2812_RMT_RES_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 1,
        .flags = { .init_level = 0 },
    };
    esp_err_t err = rmt_new_tx_channel(&chan_cfg, &s_rmt_tx);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "RMT TX channel init failed for WS2812 GPIO %d: %s",
                 CONFIG_PROBEX_STATUS_LED_GPIO, esp_err_to_name(err));
        return false;
    }

    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = {
            .level0 = 1, .duration0 = 3, /* 300 ns */
            .level1 = 0, .duration1 = 9, /* 900 ns */
        },
        .bit1 = {
            .level0 = 1, .duration0 = 9, /* 900 ns */
            .level1 = 0, .duration1 = 3, /* 300 ns */
        },
        .flags = { .msb_first = 1 },
    };
    err = rmt_new_bytes_encoder(&enc_cfg, &s_bytes_enc);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "RMT bytes encoder init failed: %s", esp_err_to_name(err));
        (void)rmt_del_channel(s_rmt_tx);
        s_rmt_tx = NULL;
        return false;
    }

    err = rmt_enable(s_rmt_tx);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "RMT enable failed: %s", esp_err_to_name(err));
        (void)rmt_del_encoder(s_bytes_enc);
        (void)rmt_del_channel(s_rmt_tx);
        s_bytes_enc = NULL;
        s_rmt_tx = NULL;
        return false;
    }

    s_available = true;
    s_have_last = false;
    ws2812_write_rgb(0U, 0U, 0U);
    ESP_LOGI(TAG, "WS2812 status RGB LED initialized on GPIO %d (brightness %u%%)",
             CONFIG_PROBEX_STATUS_LED_GPIO, (unsigned)atomic_load(&s_brightness));
    return true;
}
#endif /* STATUS_LED_WS2812 */

bool probex_esp_status_led_init(void)
{
    if (s_initialized) {
        return s_available;
    }
    s_initialized = true;

#if defined(STATUS_LED_WS2812)
    return ws2812_hw_init();
#elif defined(STATUS_LED_GPIO)
    esp_fast_gpio_setup_bidir(CONFIG_PROBEX_STATUS_LED_GPIO, true, false);
    s_available = true;
    ESP_LOGI(TAG, "GPIO status LED initialized on GPIO %d", CONFIG_PROBEX_STATUS_LED_GPIO);
    return true;
#else
    return false;
#endif
}

void probex_esp_status_led_set_error(bool error)
{
    atomic_store(&s_error_flag, error);
}

uint8_t probex_esp_status_led_get_brightness(void)
{
    return atomic_load(&s_brightness);
}

void probex_esp_status_led_set_brightness(uint8_t percent)
{
    if (percent > 100U) {
        percent = 100U;
    }
    atomic_store(&s_brightness, percent);
#if defined(STATUS_LED_WS2812)
    s_have_last = false;
#endif
}

probex_status_led_state_t probex_esp_status_led_get_state(void)
{
    return (probex_status_led_state_t)atomic_load(&s_logical_state);
}

void probex_esp_status_led_poll(void)
{
    if (!s_initialized) {
        (void)probex_esp_status_led_init();
    }
    if (!s_available) {
        return;
    }

    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    const bool err = atomic_load(&s_error_flag);
    const bool prov = probex_wifi_is_provisioning();
    const bool wifi_up = probex_wifi_is_connected();
    const bool tcp_client = probex_tcp_usb_rx_blocked();
    const bool debug_active = (probex_pin_current_owner() != 0U);

    uint8_t r = 0U, g = 0U, b = 0U;
    probex_status_led_state_t logical;

    if (err) {
        /* Error: red fast blink (200 ms on / 200 ms off) */
        logical = PROBEX_STATUS_LED_ERROR;
        if ((now_ms / 200U) % 2U == 0U) {
            r = 255U;
        }
    } else if (prov) {
        /* BLE provisioning: blue breathing (~1.6 s period) */
        logical = PROBEX_STATUS_LED_WAIT_TARGET;
        uint32_t phase = now_ms % 1600U;
        uint32_t level = (phase < 800U) ? (phase * 255U / 800U) : ((1600U - phase) * 255U / 800U);
        b = (uint8_t)level;
    } else if (!wifi_up) {
        /* Connecting to Wi-Fi: amber slow blink (500 ms on / 500 ms off) */
        logical = PROBEX_STATUS_LED_WAIT_TARGET;
        if ((now_ms / 500U) % 2U == 0U) {
            r = 255U;
            g = 120U;
        }
    } else if (debug_active) {
        /* Debug transport owns the pins: purple solid */
        logical = PROBEX_STATUS_LED_READY;
        r = 180U;
        b = 255U;
    } else if (tcp_client) {
        /* TCP client connected (idle): cyan solid */
        logical = PROBEX_STATUS_LED_READY;
        g = 220U;
        b = 255U;
    } else {
        /* Wi-Fi connected, TCP listening: green solid */
        logical = PROBEX_STATUS_LED_READY;
        g = 200U;
    }

    atomic_store(&s_logical_state, (uint8_t)logical);

#if defined(STATUS_LED_WS2812)
    ws2812_write_rgb(r, g, b);
#elif defined(STATUS_LED_GPIO)
    (void)r; (void)b;
    esp_fast_gpio_set(CONFIG_PROBEX_STATUS_LED_GPIO, (g > 0U) || (logical == PROBEX_STATUS_LED_READY));
#endif
}
