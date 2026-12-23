/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBER_VENDOR_TX_SLOTS_H
#define PROBER_VENDOR_TX_SLOTS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "tunnel_dispatch.h"


#include "usbd_core.h"
#define PROBER_VENDOR_TX_DMA_ALIGNMENT CONFIG_USB_ALIGN_SIZE

typedef struct probex_vendor_tx_slot probex_vendor_tx_slot_t;

typedef struct probex_vendor_tx_usb_transfer {
    const uint8_t *frame;
    uint16_t length;
    uint16_t reserved;
} probex_vendor_tx_usb_transfer_t;

void probex_vendor_tx_slots_init(void);
void probex_vendor_tx_slots_reset(void);
void probex_vendor_tx_slots_cancel_pending(void);

/** Check whether a synchronous producer may fill an unqueued inline reply.
 * @param[in] data Start of the requested body span.
 * @param[in] bytes Nonzero span length in bytes.
 * @return True if the entire span belongs to an active build slot.
 */
bool probex_vendor_tx_build_span(const void *data, size_t bytes);

tunnel_reply_t *probex_vendor_tx_slot_acquire(probex_vendor_tx_slot_t **slot);
#ifdef PROBEX_TCP_READ_SLOT
/** Only for CPU-produced TCP read replies. Never submit this slot to USB DMA. */
tunnel_reply_t *probex_vendor_tx_slot_acquire_tcp_read(probex_vendor_tx_slot_t **slot);
#endif
/** Append a second complete response without moving the first USB body.
 * @param[in,out] slot Owned build slot containing the first response.
 * @param[in] tunnel Tunnel ID for the second response.
 * @param[in] tag Independent non-zero tag for the second response.
 * @param[in] tail Complete non-deferred response held outside the slot.
 * @return Whether both responses fit. Queue normally with the first tag.
 */
bool probex_vendor_tx_slot_append(probex_vendor_tx_slot_t *slot, uint8_t tunnel, uint16_t tag,
                                  const tunnel_reply_t *tail);
/** Count application frames before submitting a pending slot.
 * @param[in] slot Pending slot.
 * @return Number of independently tagged frames.
 */
uint8_t probex_vendor_tx_slot_frame_count(const probex_vendor_tx_slot_t *slot);
bool probex_vendor_tx_slot_queue(probex_vendor_tx_slot_t *slot, uint8_t tunnel_id, uint8_t flags, uint16_t tag);
probex_vendor_tx_slot_t *probex_vendor_tx_slot_pending(void);
const uint8_t *probex_vendor_tx_slot_frame(const probex_vendor_tx_slot_t *slot);
probex_vendor_tx_usb_transfer_t probex_vendor_tx_slot_prepare_usb(probex_vendor_tx_slot_t *slot);
bool probex_vendor_tx_slot_is_pending(const probex_vendor_tx_slot_t *slot);
bool probex_vendor_tx_slot_mark_usb_hw(probex_vendor_tx_slot_t *slot);
bool probex_vendor_tx_slot_release_usb_hw(probex_vendor_tx_slot_t *slot);
void probex_vendor_tx_slot_release_build(probex_vendor_tx_slot_t *slot);

#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
/** Associate a DMA-accessible frame with a slot before queuing.
 * @param[in,out] slot Slot in the build state.
 * @param[in,out] frame DMA-aligned storage including space for the wire header.
 * @param[in] capacity Size of frame storage in bytes.
 * @return Whether the slot took ownership of the storage.
 */
bool probex_vendor_tx_slot_bind_frame(probex_vendor_tx_slot_t *slot, uint8_t *frame, uint16_t capacity);
/** True while a build, pending or hardware slot still references external storage. */
bool probex_vendor_tx_has_bound_frame(void);
/** Check whether a slot still owns a borrowed frame.
 * @param[in] frame Address of the storage passed when binding.
 * @return Whether writing to the storage must wait for release.
 */
bool probex_vendor_tx_frame_owned(const uint8_t *frame);
#endif

#endif
