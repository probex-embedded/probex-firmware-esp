// SPDX-License-Identifier: BSD-3-Clause
#include "probex_transport.h"
#include "probex_pal.h"
#include "tunnel_control.h"
#include "tcp_server.h"
#include "tunnel_riscv_debug.h"
#include "lwip/tcp.h"
#include "lwip/sys.h"
#include <stdatomic.h>

_Static_assert(PROBEX_TCP_PORT > 0 && PROBEX_TCP_PORT <= 65535, "Invalid TCP port");
_Static_assert(TCP_WND <= UINT16_MAX, "RX ring requires an unscaled TCP window");
#define STALL_MS 5000U

/* The lwIP core mutex protects the PCB and ring. Only the ProbeX thread
 * consumes RX or releases slots. Callbacks never dispatch or reset the engine.
 * Advertise window credit only after the parser releases the borrowed bytes. */
static struct tcp_pcb *client;
static atomic_bool reset_requested;
static bool resetting;
static atomic_bool usb_rx_blocked;
static bool awaiting_hello;
static uint32_t hello_started;
#if defined(PROBEX_PLUS_SCAN)
/* Keep the CPU-only queue in DLM, leaving AXI for the hot lwIP code.
 * TCP callbacks copy here after ENET DMA completes. */
__attribute__((section(".fast_ram.bss")))
#endif
static uint8_t rx[TCP_WND];
static size_t head, used;
static uint32_t last_rx, last_tx;
static probex_vendor_tx_slot_t *sending;
static probex_vendor_tx_usb_transfer_t transfer;
static size_t offset;
static size_t unacked;
static unsigned grouped;
static uint32_t group_started;

static void lost(void *arg, err_t reason)
{
    (void)arg;
    (void)reason;
    client = NULL;
    reset_requested = true;
    probex_transport_wake();
}

static err_t disconnect(void)
{
    struct tcp_pcb *pcb = client;
    tcp_err(pcb, NULL);
    lost(NULL, ERR_ABRT);
    tcp_abort(pcb);
    return ERR_ABRT;
}

static err_t receive(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    (void)arg;
    (void)pcb;
    if (!p || err != ERR_OK) {
        if (p)
            pbuf_free(p);
        return disconnect();
    }
    const size_t n = p->tot_len;
    if (n > sizeof(rx) - used)
        return ERR_MEM;
    size_t tail = (head + used) % sizeof(rx);
    size_t first = LWIP_MIN(n, sizeof(rx) - tail);
    pbuf_copy_partial(p, rx + tail, first, 0);
    if (n > first)
        pbuf_copy_partial(p, rx, n - first, first);
    pbuf_free(p);
    used += n;
    last_rx = sys_now();
    probex_transport_wake();
    return ERR_OK;
}

static err_t acknowledged(void *arg, struct tcp_pcb *pcb, u16_t bytes)
{
    (void)arg;
    (void)pcb;
    unacked -= bytes;
    last_tx = sys_now();
    return ERR_OK;
}

static err_t accept_client(void *arg, struct tcp_pcb *pcb, err_t err)
{
    (void)arg;
    if (!pcb || err != ERR_OK)
        return ERR_VAL;
    if (probex_tcp_active() || probex_transport_usb_owned()) {
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    usb_rx_blocked = true;
    client = pcb;
    awaiting_hello = true;
    hello_started = last_rx = sys_now();
    probex_transport_wake();
    tcp_nagle_disable(pcb);
    ip_set_option(pcb, SOF_KEEPALIVE);
    pcb->keep_idle = 10000;
    pcb->keep_intvl = 3000;
    pcb->keep_cnt = 3;
    tcp_err(pcb, lost);
    tcp_recv(pcb, receive);
    tcp_sent(pcb, acknowledged);
    return ERR_OK;
}

bool probex_tcp_listen(void)
{
    struct tcp_pcb *pcb = tcp_new();
    if (!pcb)
        return false;
    struct tcp_pcb *listener =
        tcp_bind(pcb, IP_ADDR_ANY, PROBEX_TCP_PORT) == ERR_OK ? tcp_listen(pcb) : NULL;
    if (!listener) {
        tcp_abort(pcb);
        return false;
    }
    tcp_accept(listener, accept_client);
    return true;
}

size_t probex_tcp_rx_peek(uint8_t **data)
{
    *data = rx + head;
    return client ? LWIP_MIN(used, sizeof(rx) - head) : 0;
}

void probex_tcp_rx_consume(size_t n)
{
    head = (head + n) % sizeof(rx);
    used -= n;
    /* Keep the next independent window contiguous. A split header would
     * force the dispatcher to wait for the previous TCP ACK mid-window. */
    if (!used)
        head = 0;
    if (client && n)
        tcp_recved(client, n);
}

void probex_tcp_rx_flush(void)
{
    probex_tcp_rx_consume(used);
    head = 0;
    if (resetting) {
        resetting = false;
        usb_rx_blocked = false;
    }
}

bool probex_tcp_active(void)
{
    return client || reset_requested || resetting;
}
bool probex_tcp_usb_rx_blocked(void)
{
    return usb_rx_blocked;
}
bool probex_tcp_sending(void)
{
    return sending != NULL;
}
PROBER_DEBUG_RAMFUNC
bool probex_tcp_reset_pending(void)
{
    return reset_requested;
}

const atomic_bool *probex_tcp_reset_flag(void)
{
    return &reset_requested;
}

bool probex_tcp_take_reset(void)
{
    if (!reset_requested)
        return false;
    if (sending)
        probex_vendor_tx_slot_release_usb_hw(sending);
    sending = NULL;
    grouped = 0;
    unacked = 0;
    resetting = true; /* Refuse new clients until engine_reset flushes RX. */
    reset_requested = false;
    return true;
}

bool probex_tcp_tx_drained(void)
{
    return client && !sending && unacked == 0U;
}

bool probex_tcp_tx_ready(void)
{
    return client && !sending;
}

bool probex_tcp_submit_slot(probex_vendor_tx_slot_t *slot, probex_bootloader_t reboot)
{
    if (!probex_tcp_tx_ready() || reboot != PROBEX_BOOTLOADER_NONE)
        return false;
    transfer = probex_vendor_tx_slot_prepare_usb(slot);
    if (!transfer.frame)
        return false;
    if (transfer.frame[0] == PROBER_TUNNEL_CONTROL && transfer.frame[7] == PROBER_STATUS_OK) {
        if (transfer.frame[6] == CONTROL_OP_HELLO)
            awaiting_hello = false;
        else if (transfer.frame[6] == CONTROL_OP_RESET_SESSION) {
            awaiting_hello = true;
            hello_started = sys_now();
        }
    }
    sending = slot;
    offset = 0;
    if (!unacked)
        last_tx = sys_now();
    return true;
}

/* A primitive window is already in the RX ring. Pack replies into a
 * segment without waiting for more input or changing frame boundaries. */
static bool next_primitive(void)
{
    uint8_t *next;
    const size_t len = probex_tcp_rx_peek(&next);
    if (len < PROBER_FRAME_HEADER_SIZE || next[0] != PROBER_TUNNEL_RISCV_DEBUG ||
        transfer.frame[0] != next[0] || transfer.frame[6] != next[6] ||
        PROBER_FRAME_HEADER_SIZE + probex_load_le16(next + 4) > len)
        return false;
    return next[6] == RISCV_DEBUG_OP_DMI_READ || next[6] == RISCV_DEBUG_OP_GET_HART_STATUS ||
           next[6] == RISCV_DEBUG_OP_READ_REGISTER || next[6] == RISCV_DEBUG_OP_READ_REGISTERS_BATCH;
}

static void progress_tx(void)
{
    const size_t n = LWIP_MIN(tcp_sndbuf(client), transfer.length - offset);
    const bool more = grouped < 15U && !offset && n == transfer.length &&
                      n <= 128U && next_primitive();
    err_t err = n ? tcp_write(client, transfer.frame + offset, n,
                             TCP_WRITE_FLAG_COPY | (more ? TCP_WRITE_FLAG_MORE : 0)) : ERR_MEM;
    if (err == ERR_MEM) {
        if (grouped) {
            grouped = 0;
            tcp_output(client);
        }
        return;
    }
    if (err != ERR_OK) {
        disconnect();
        return;
    }
    offset += n;
    unacked += n;
    if (offset == transfer.length) {
        probex_vendor_tx_slot_release_usb_hw(sending);
        sending = NULL;
    }
    if (more) {
        if (!grouped)
            group_started = sys_now();
        ++grouped;
    } else {
        grouped = 0;
        tcp_output(client);
    }
}

void probex_tcp_progress(bool link_up)
{
    if (!client)
        return;
    uint32_t now = sys_now();
    if (!link_up || (awaiting_hello && now - hello_started >= STALL_MS) ||
        (!used && probex_protocol_partial_frame() && now - last_rx >= STALL_MS) ||
        ((unacked || sending) && now - last_tx >= STALL_MS)) {
        disconnect();
    } else if (sending) {
        progress_tx();
    } else if (grouped && now - group_started >= 2U) {
        /* A rejected or stalled successor must not hold earlier replies. */
        grouped = 0;
        tcp_output(client);
    }
}
