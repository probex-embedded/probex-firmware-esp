/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBER_USB_RX_QUEUE_H
#define PROBER_USB_RX_QUEUE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* One USB transfer is active while the remaining slots can be consumed by
 * the protocol engine. No heap allocation is used by this queue. */
#ifndef PROBER_USB_RX_QUEUE_BUFFER_COUNT
#define PROBER_USB_RX_QUEUE_BUFFER_COUNT 3U
#endif
_Static_assert(PROBER_USB_RX_QUEUE_BUFFER_COUNT >= 2U, "USB RX queue requires at least 2 buffers");
/* Head == tail denotes empty, so keep a spare index, not a spare DMA buffer.
 * The parser may borrow one READY buffer while both others complete. */
#define PROBER_USB_RX_QUEUE_INDEX_COUNT (PROBER_USB_RX_QUEUE_BUFFER_COUNT + 1U)
_Static_assert(PROBER_USB_RX_QUEUE_INDEX_COUNT <= UINT8_MAX, "USB RX queue indices must fit in one byte");

typedef struct probex_usb_rx_queue_slot {
    uint8_t *data;
    uint16_t length;
    uint16_t offset;
    uint8_t state;
    uint8_t reserved[3];
} probex_usb_rx_queue_slot_t;

typedef struct probex_usb_rx_queue {
    probex_usb_rx_queue_slot_t slots[PROBER_USB_RX_QUEUE_BUFFER_COUNT];
    probex_usb_rx_queue_slot_t *ready_slot;
    uint16_t buffer_size;
    uint8_t ready_head;
    uint8_t ready_tail;
    uint8_t ready_indices[PROBER_USB_RX_QUEUE_INDEX_COUNT];
} probex_usb_rx_queue_t;

void probex_usb_rx_queue_init(probex_usb_rx_queue_t *queue, uint8_t *const buffers[], uint16_t buffer_size);
void probex_usb_rx_queue_reset(probex_usb_rx_queue_t *queue);

bool probex_usb_rx_queue_acquire_usb(probex_usb_rx_queue_t *queue, uint8_t *index, uint8_t **buffer);
void probex_usb_rx_queue_cancel_usb(probex_usb_rx_queue_t *queue, uint8_t index);
bool probex_usb_rx_queue_complete_usb(probex_usb_rx_queue_t *queue, uint8_t index, size_t length, bool *truncated);

size_t probex_usb_rx_queue_peek(const probex_usb_rx_queue_t *queue, uint8_t **data);
void probex_usb_rx_queue_consume(probex_usb_rx_queue_t *queue, size_t length);
void probex_usb_rx_queue_flush(probex_usb_rx_queue_t *queue);

size_t probex_usb_rx_queue_ready_count(const probex_usb_rx_queue_t *queue);
size_t probex_usb_rx_queue_free_count(const probex_usb_rx_queue_t *queue);

#endif
