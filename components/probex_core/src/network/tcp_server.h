// SPDX-License-Identifier: BSD-3-Clause
/**
 * @file
 * @brief Single-client raw lwIP server for ProbeX frames.
 *
 * Hold the lwIP core lock for every call except the two atomic flag reads
 * explicitly identified below. The probe thread dispatches frames, not the
 * lwIP callbacks. RX credit is returned on consumption, not on arrival.
 */
#pragma once
#include <stdatomic.h>
#include "probex_vendor_tx_slots.h"

/** Bind the configured TCP port and register the accept callback.
 * @return True when listening; false on allocation, bind or listen failure.
 */
bool probex_tcp_listen(void);

/** Pump pending writes and abort a client on link loss or progress timeout.
 * @param[in] link_up Whether the network interface reports link up.
 */
void probex_tcp_progress(bool link_up);

/** @return True while a client is accepted or its session is being torn down. */
bool probex_tcp_active(void);

/** @return True while USB command ingress is blocked by TCP, including teardown.
 * @note Atomic read; may be called from the USB completion interrupt without the lwIP lock.
 */
bool probex_tcp_usb_rx_blocked(void);

/** @return True while a local TX slot is still being copied into lwIP (not an ACK indicator). */
bool probex_tcp_sending(void);

/** @return True if a disconnected client requested protocol cleanup; lock-free observation only. */
bool probex_tcp_reset_pending(void);

/** Read-only flag for per-clock polling on the TCP-only ESP port.
 * Stable for the lifetime of the firmware. Cleanup still requires the core lock.
 */
const atomic_bool *probex_tcp_reset_flag(void);

/** Start pending session cleanup and release an outstanding local TX slot.
 * @return True if a disconnect was consumed; flush RX after protocol reset to admit new clients.
 */
bool probex_tcp_take_reset(void);

/** Borrow the oldest contiguous segment; do not modify it or use it after a consume/flush.
 * @param[out] data Receives the ring pointer; do not dereference when the result is zero.
 * @return Number of readable contiguous bytes; zero if empty or no active client.
 */
size_t probex_tcp_rx_peek(uint8_t **data);

/** Release bytes already processed and return receive-window credit to lwIP.
 * @param[in] n Number of buffered bytes to consume; caller must not exceed what it received.
 */
void probex_tcp_rx_consume(size_t n);

/** Discard all buffered RX bytes; this is the final step in TCP teardown. */
void probex_tcp_rx_flush(void);

/** @return True if a connected client can accept a local TX slot; not a delivery guarantee. */
bool probex_tcp_tx_ready(void);

/** @return True only after the peer has acknowledged every previously submitted byte. */
bool probex_tcp_tx_drained(void);

/** Hand one queued frame to the server for incremental copying into lwIP.
 * @param[in,out] slot Pending TX slot; do not modify a successfully submitted slot.
 * @param[in] reboot Must be PROBEX_BOOTLOADER_NONE; TCP does not initiate a bootloader reboot.
 * @return True if accepted for sending, not necessarily sent or acknowledged.
 */
bool probex_tcp_submit_slot(probex_vendor_tx_slot_t *slot, probex_bootloader_t reboot);
