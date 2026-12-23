// SPDX-License-Identifier: BSD-3-Clause
#include <stdatomic.h>
#include "probex_transport.h"
#include "probex_pal.h"
#include "probex_usb.h"
#include "probex_watchdog.h"
#include "tcp_server.h"
#include "tunnel_control.h"
#include "tunnel_reset.h"
#include "tunnel_riscv_debug.h"
#include "lwip/tcpip.h"

#if !LWIP_TCPIP_CORE_LOCKING || !LWIP_TCPIP_CORE_LOCKING_INPUT
#error "The ENET driver and TCP callbacks require lwIP core locking"
#endif

/* Only the engine thread changes ownership, under the lwIP lock shared with
 * accept_client. A USB bus reset may read ownership in interrupt context. */
static atomic_bool usb_owner;
static atomic_bool release_after_reply;
static uint32_t last_usb;

bool probex_transport_usb_owned(void)
{
    return usb_owner;
}

bool probex_transport_usb_rx_blocked(void)
{
    return probex_tcp_usb_rx_blocked() || release_after_reply;
}

static void progress_tcp(void)
{
    probex_tcp_progress(netif_default && netif_is_link_up(netif_default));
}

void probex_transport_poll_during_transfer(void)
{
    probex_watchdog_progress();
    if (usb_owner) {
        probex_usb_poll_during_transfer();
    } else {
        LOCK_TCPIP_CORE();
        progress_tcp();
        UNLOCK_TCPIP_CORE();
    }
}

bool probex_service_transports(void)
{
    uint8_t *data;
    probex_usb_poll(NULL);
    const bool streaming = tunnel_riscv_debug_stream_active() || tunnel_reset_owned();
    const bool usb_data = probex_usb_vendor_rx_peek(&data) != 0;
    /* USB has no socket-close notification. Release after the reset ACK,
     * a bus reset, or an idle lease with no transfer in flight. */
    if (usb_owner && !probex_usb_protocol_reset_pending() && !streaming &&
        (!probex_usb_is_configured() || probex_usb_vendor_tx_ready()) &&
        (release_after_reply || (!usb_data && sys_now() - last_usb >= 30000U))) {
        /* Keep ingress closed while clearing the parser and flushing old RX. */
        release_after_reply = true;
        probex_protocol_engine_reset();
        LOCK_TCPIP_CORE();
        usb_owner = false;
        release_after_reply = false;
        UNLOCK_TCPIP_CORE();
        return true; /* Do not reuse the pre-flush snapshot for a new owner. */
    }
    /* accept_client rejects TCP until the engine releases USB ownership.
     * Avoid the lwIP mutex on every packet of an established USB session. */
    if (usb_owner) {
        if (usb_data)
            last_usb = sys_now();
        return streaming || usb_data || probex_usb_protocol_reset_pending();
    }
    LOCK_TCPIP_CORE();
    if (!probex_tcp_active() && usb_data && !probex_usb_protocol_reset_pending()) {
        release_after_reply = false;
        usb_owner = true;
        last_usb = sys_now();
        UNLOCK_TCPIP_CORE();
        return true;
    }
    progress_tcp();
    bool busy = streaming || probex_tcp_sending() || probex_tcp_rx_peek(&data) ||
                probex_tcp_reset_pending();
    UNLOCK_TCPIP_CORE();
    /* Never defer another host's requests for execution after a handoff. */
    if (usb_data)
        probex_usb_vendor_rx_flush();
    if (probex_usb_protocol_reset_pending())
        probex_usb_take_protocol_reset_request();
    probex_usb_take_vendor_tx_abandoned();
    return busy;
}

PROBER_DEBUG_RAMFUNC
bool probex_transport_protocol_reset_pending(void)
{
    return usb_owner ? probex_usb_protocol_reset_pending() : probex_tcp_reset_pending();
}

bool probex_transport_take_protocol_reset_request(void)
{
    if (usb_owner) {
        bool reset = probex_usb_take_protocol_reset_request();
        if (reset)
            release_after_reply = true;
        return reset;
    }
    LOCK_TCPIP_CORE();
    bool reset = probex_tcp_take_reset();
    UNLOCK_TCPIP_CORE();
    return reset;
}

bool probex_transport_take_tx_abandoned(void)
{
    return usb_owner && probex_usb_take_vendor_tx_abandoned();
}

size_t probex_transport_rx_peek(uint8_t **data)
{
    if (usb_owner)
        return release_after_reply ? 0 : probex_usb_vendor_rx_peek(data);
    LOCK_TCPIP_CORE();
    size_t n = probex_tcp_rx_peek(data);
    UNLOCK_TCPIP_CORE();
    return n;
}

void probex_transport_rx_consume(size_t n)
{
    if (usb_owner) {
        probex_usb_vendor_rx_consume(n);
        return;
    }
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
    if (usb_owner) {
        probex_usb_vendor_rx_flush();
        return;
    }
    LOCK_TCPIP_CORE();
    if (probex_tcp_usb_rx_blocked())
        probex_usb_vendor_rx_flush();
    probex_tcp_rx_flush();
    UNLOCK_TCPIP_CORE();
}

bool probex_transport_tx_drained(void)
{
    if (usb_owner)
        return probex_usb_vendor_tx_ready();
    LOCK_TCPIP_CORE();
    const bool drained = probex_tcp_tx_drained();
    UNLOCK_TCPIP_CORE();
    return drained;
}

bool probex_transport_tx_ready(void)
{
    if (usb_owner)
        return probex_usb_vendor_tx_ready();
    LOCK_TCPIP_CORE();
    bool ready = probex_tcp_tx_ready();
    UNLOCK_TCPIP_CORE();
    return ready;
}

bool probex_transport_submit_slot(probex_vendor_tx_slot_t *slot, probex_bootloader_t reboot)
{
    if (usb_owner) {
        const uint8_t *frame = probex_vendor_tx_slot_frame(slot);
        const bool releasing = frame && frame[0] == PROBER_TUNNEL_CONTROL &&
                               frame[6] == CONTROL_OP_RESET_SESSION && frame[7] == PROBER_STATUS_OK;
        last_usb = sys_now();
        const bool submitted = probex_usb_vendor_submit_slot(slot, reboot);
        if (submitted && releasing)
            release_after_reply = true;
        return submitted;
    }
    LOCK_TCPIP_CORE();
#ifdef PROBEX_TCP_READ_SLOT
    const uint8_t *frame = probex_vendor_tx_slot_frame(slot);
    const bool read = frame && frame[0] == PROBER_TUNNEL_RISCV_DEBUG &&
                      frame[6] == RISCV_DEBUG_OP_READ_MEMORY_SBA;
#endif
    bool ok = probex_tcp_submit_slot(slot, reboot);
#ifdef PROBEX_TCP_READ_SLOT
    if (ok && read)
        progress_tcp();
#endif
    UNLOCK_TCPIP_CORE();
    return ok;
}
