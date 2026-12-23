// SPDX-License-Identifier: BSD-3-Clause
/**
 * @file
 * @brief Receive and send ProbeX frames through the current USB or TCP owner.
 *
 * The probe thread is the only frame consumer; accepting a new transport is
 * separate from executing a command. The dual-transport functions acquire the
 * lwIP core lock internally when needed. USB-only builds retain direct aliases.
 */
#pragma once

/* USB-only builds use direct calls. RX pointers remain valid through dispatch,
 * including service calls during a long transfer, until consumed or flushed. */
#ifndef PROBEX_DUAL_TRANSPORT
#include "probex_usb.h"
#define probex_transport_protocol_reset_pending probex_usb_protocol_reset_pending
#define probex_transport_poll_during_transfer probex_usb_poll_during_transfer
#define probex_transport_take_protocol_reset_request probex_usb_take_protocol_reset_request
#define probex_transport_take_tx_abandoned probex_usb_take_vendor_tx_abandoned
#define probex_transport_rx_peek probex_usb_vendor_rx_peek
#define probex_transport_rx_consume probex_usb_vendor_rx_consume
#define probex_transport_rx_advance probex_usb_vendor_rx_advance
#define probex_transport_rx_flush probex_usb_vendor_rx_flush
#define probex_transport_tx_ready probex_usb_vendor_tx_ready
#define probex_transport_tx_drained probex_usb_vendor_tx_ready
#define probex_transport_submit_slot probex_usb_vendor_submit_slot
#else
#include "probex_protocol.h"
/** Opaque entry in the firmware's response-slot pool. */
typedef struct probex_vendor_tx_slot probex_vendor_tx_slot_t;

/** Poll links, select or release the owner, and advance a pending transfer.
 * @return True if the engine should run again without its idle wait.
 */
bool probex_service_transports(void);

/** Signal the engine thread that transport work is waiting; does not dispatch frames. */
void probex_transport_wake(void);

/** @return True when USB owns the command session; USB enumeration alone is insufficient. */
bool probex_transport_usb_owned(void);

/** @return True when USB command ingress must be rejected.
 * @note IRQ-safe; does not acquire the lwIP core lock or de-enumerate USB.
 */
bool probex_transport_usb_rx_blocked(void);

/** Service the watchdog and current link without dispatching another command. */
void probex_transport_poll_during_transfer(void);

/** @return True when the current transport has a pending protocol reset; does not consume it. */
bool probex_transport_protocol_reset_pending(void);

/** Consume the current transport's pending reset; the engine performs protocol cleanup.
 * @return True if a request was consumed.
 */
bool probex_transport_take_protocol_reset_request(void);

/** Borrow a contiguous readable span from the current owner; never modify the returned data.
 * @param[out] data Pointer to the span; only valid when the result is nonzero.
 * @return Bytes available until consumed or flushed; zero when no span is available.
 */
size_t probex_transport_rx_peek(uint8_t **data);

/** Release processed bytes from the active input.
 * @param[in] length Number of bytes processed; must fit the available input.
 */
void probex_transport_rx_consume(size_t length);

/** Consume bytes and borrow the next contiguous span in one call.
 * @param[in] length Number of processed bytes to release, within available input.
 * @param[out] next Receives the new borrow when the result is nonzero.
 * @return Length in bytes of the next contiguous span; zero if none.
 */
size_t probex_transport_rx_advance(size_t length, uint8_t **next);

/** Discard unconsumed input and invalidate borrows; complete pending ingress cleanup. */
void probex_transport_rx_flush(void);

/** @return True if the current transport can accept a response slot (not an acknowledgment). */
bool probex_transport_tx_ready(void);

/** @return True after USB IN completion or cumulative TCP acknowledgment. */
bool probex_transport_tx_drained(void);

/** Submit one queued response using the current owner.
 * @param[in,out] slot Queued response slot; leave its contents untouched on success.
 * @param[in] reboot USB post-send boot action; TCP accepts only PROBEX_BOOTLOADER_NONE.
 * @return True if the transport accepted the slot; does not imply peer receipt.
 */
bool probex_transport_submit_slot(probex_vendor_tx_slot_t *slot, probex_bootloader_t reboot);

/** @return True if an abandoned USB TX indication was consumed; always false for TCP. */
bool probex_transport_take_tx_abandoned(void);
#endif
