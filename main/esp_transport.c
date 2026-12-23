/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Low-latency TCP-only transport owner using FreeRTOS direct task notifications
 * instead of event groups for minimum wake-to-dispatch overhead. */
#include "probex_transport.h"

#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/tcpip.h"
#include "probex_pal.h"
#include "probex_watchdog.h"
#include "tcp_server.h"
#include "tunnel_reset.h"
#include "tunnel_riscv_debug.h"

#if !LWIP_TCPIP_CORE_LOCKING || !LWIP_TCPIP_CORE_LOCKING_INPUT
#error "probex-firmware-esp requires lwIP core locking (CONFIG_LWIP_TCPIP_CORE_LOCKING=y)"
#endif

static TaskHandle_t s_engine_task;
static volatile bool s_wifi_link_up;

void probex_esp_transport_init(void)
{
    s_engine_task = NULL;
}

void probex_esp_transport_bind_task(void)
{
    s_engine_task = xTaskGetCurrentTaskHandle();
}

void probex_esp_transport_set_link_up(bool up)
{
    s_wifi_link_up = up;
    probex_transport_wake();
}

void probex_esp_transport_wait(uint32_t timeout_ms)
{
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms ? timeout_ms : 1U));
}

IRAM_ATTR void probex_transport_wake(void)
{
    TaskHandle_t task = s_engine_task;
    if (!task) {
        return;
    }
    if (xPortInIsrContext()) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(task, &woken);
        portYIELD_FROM_ISR(woken);
    } else {
        xTaskNotifyGive(task);
    }
}

bool probex_transport_usb_owned(void)
{
    return false;
}

bool probex_transport_usb_rx_blocked(void)
{
    return probex_tcp_usb_rx_blocked();
}

void probex_transport_poll_during_transfer(void)
{
    probex_watchdog_progress();
    LOCK_TCPIP_CORE();
    probex_tcp_progress(s_wifi_link_up);
    UNLOCK_TCPIP_CORE();
}

bool probex_service_transports(void)
{
    uint8_t *data = NULL;
    const bool streaming = tunnel_riscv_debug_stream_active() || tunnel_reset_needs_poll();
    LOCK_TCPIP_CORE();
    probex_tcp_progress(s_wifi_link_up);
    const bool busy = streaming || probex_tcp_sending() || (probex_tcp_rx_peek(&data) != 0U) ||
                      probex_tcp_reset_pending();
    UNLOCK_TCPIP_CORE();
    return busy;
}

PROBER_DEBUG_RAMFUNC
bool probex_transport_protocol_reset_pending(void)
{
    return probex_tcp_reset_pending();
}

bool probex_transport_take_protocol_reset_request(void)
{
    LOCK_TCPIP_CORE();
    const bool reset = probex_tcp_take_reset();
    UNLOCK_TCPIP_CORE();
    return reset;
}

bool probex_transport_take_tx_abandoned(void)
{
    return false;
}

size_t probex_transport_rx_peek(uint8_t **data)
{
    LOCK_TCPIP_CORE();
    const size_t n = probex_tcp_rx_peek(data);
    UNLOCK_TCPIP_CORE();
    return n;
}

void probex_transport_rx_consume(size_t n)
{
    LOCK_TCPIP_CORE();
    probex_tcp_rx_consume(n);
    UNLOCK_TCPIP_CORE();
}

size_t probex_transport_rx_advance(size_t n, uint8_t **next)
{
    probex_transport_rx_consume(n);
    return probex_transport_rx_peek(next);
}

void probex_transport_rx_flush(void)
{
    LOCK_TCPIP_CORE();
    probex_tcp_rx_flush();
    UNLOCK_TCPIP_CORE();
}

bool probex_transport_tx_drained(void)
{
    LOCK_TCPIP_CORE();
    const bool drained = probex_tcp_tx_drained();
    UNLOCK_TCPIP_CORE();
    return drained;
}

bool probex_transport_tx_ready(void)
{
    LOCK_TCPIP_CORE();
    const bool ready = probex_tcp_tx_ready();
    UNLOCK_TCPIP_CORE();
    return ready;
}

bool probex_transport_submit_slot(probex_vendor_tx_slot_t *slot, probex_bootloader_t reboot)
{
    LOCK_TCPIP_CORE();
    const bool ok = probex_tcp_submit_slot(slot, reboot);
    UNLOCK_TCPIP_CORE();
    return ok;
}
