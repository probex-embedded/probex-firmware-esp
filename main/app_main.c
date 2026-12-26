/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <stdio.h>
#include <string.h>

#include "board_hal.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/tcpip.h"
#include "mdns_service.h"
#include "probex_pal.h"
#include "probex_stream.h"
#include "probex_transport.h"
#include "probex_watchdog.h"
#include "sdkconfig.h"
#include "spi0_dma.h"
#include "status_led.h"
#include "tcp_server.h"
#include "tunnel_spi.h"
#include "tunnel_arm.h"
#include "wifi_prov.h"

extern void probex_esp_transport_init(void);
extern void probex_esp_transport_bind_task(void);
extern void probex_esp_transport_set_link_up(bool up);
extern void probex_esp_transport_wait(uint32_t timeout_ms);

static const char *TAG = "probex_app";
static bool s_tcp_listening;

static void on_wifi_ip_change(bool connected, const char *ip_str)
{
    probex_esp_transport_set_link_up(connected);
    if (connected) {
        if (!s_tcp_listening) {
            LOCK_TCPIP_CORE();
            s_tcp_listening = probex_tcp_listen();
            UNLOCK_TCPIP_CORE();
            if (s_tcp_listening) {
                probex_esp_status_led_set_error(false);
                ESP_LOGI(TAG, "ProbeX TCP server listening on %s:%u", ip_str, CONFIG_PROBEX_TCP_PORT);
            } else {
                probex_esp_status_led_set_error(true);
                ESP_LOGE(TAG, "Failed to bind TCP port %u", CONFIG_PROBEX_TCP_PORT);
                return;
            }
        }
#if CONFIG_PROBEX_ENABLE_MDNS
        probex_mdns_start(probex_wifi_hostname(), probex_wifi_serial(), CONFIG_PROBEX_TCP_PORT);
#endif
    }
}

static void probex_engine_task(void *arg)
{
    (void)arg;
    probex_esp_transport_bind_task();
    probex_board_init();
    probex_protocol_engine_init();
    probex_board_mark_boot_success();
    probex_pal_watchdog_start();

    ESP_LOGI(TAG, "ProbeX engine running (core %d, CPU %lu MHz, profiles: RV-JTAG/cJTAG/Arm-SWD/Arm-JTAG/WCH-SDI/RVSWD/SPI/GPIO)",
             xPortGetCoreID(), (unsigned long)(probex_pal_cycles_hz() / 1000000U));

    TickType_t last_yield = xTaskGetTickCount();
    for (;;) {
        const bool busy = probex_service_transports();
        probex_protocol_engine_poll(NULL);
        probex_spi_poll();
        probex_board_poll(false);
        probex_watchdog_progress();
        if (tunnel_arm_sample_poll()) {
            /* Continuous acquisition must also let the idle watchdog run. */
            const TickType_t now = xTaskGetTickCount();
            if (now - last_yield >= pdMS_TO_TICKS(1000)) {
                last_yield = now;
                vTaskDelay(1);
            }
        } else if (!busy && !tunnel_spi_deferred()) {
            /* Service queued stream TX immediately. Empty subscriptions sleep
             * for one tick and can still be woken by a stop request. */
            if (!probex_stream_is_active())
                probex_esp_transport_wait(10U);
            else if (probex_transport_tx_ready())
                probex_esp_transport_wait(1U);
        }
    }
}

static void probex_housekeeping_task(void *arg)
{
    (void)arg;
    char line[64];
    size_t pos = 0U;

    for (;;) {
        probex_wifi_button_poll();
        probex_esp_status_led_poll();

        int ch = getchar();
        while (ch != EOF) {
            if (ch == '\r' || ch == '\n') {
                if (pos > 0U) {
                    line[pos] = '\0';
                    if (strcmp(line, "wifi-status") == 0) {
                        probex_wifi_print_status();
                    } else if (strcmp(line, "wifi-reset") == 0) {
                        probex_wifi_reset_provisioning();
                    } else if (strcmp(line, "help") == 0) {
                        printf("Commands: wifi-status, wifi-reset, help\n");
                    }
                    pos = 0U;
                }
            } else if (pos + 1U < sizeof(line)) {
                line[pos++] = (char)ch;
            }
            ch = getchar();
        }
        vTaskDelay(pdMS_TO_TICKS(50U));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "ProbeX ESP firmware booting...");
    (void)probex_esp_status_led_init();
    probex_esp_transport_init();
    /* The lwIP core must exist before the engine starts polling it. */
    probex_wifi_prov_init(on_wifi_ip_change);

#if CONFIG_PROBEX_ENGINE_CORE >= 0 && !CONFIG_FREERTOS_UNICORE
    BaseType_t created = xTaskCreatePinnedToCore(probex_engine_task, "probex_eng", 12288, NULL, 6, NULL,
                            CONFIG_PROBEX_ENGINE_CORE);
#else
    BaseType_t created = xTaskCreate(probex_engine_task, "probex_eng", 12288, NULL, 6, NULL);
#endif
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(probex_housekeeping_task, "probex_ctl", 4096, NULL, 2, NULL)
                    == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
