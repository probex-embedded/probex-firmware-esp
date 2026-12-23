/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "probex_vendor_tx_slots.h"

#include <stddef.h>
#include "probex_memory.h"

#include "probex_layout.h"
#include "probex_protocol.h"

#define PROBER_VENDOR_TX_SLOT_STORAGE USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX

#ifndef PROBER_VENDOR_TX_SLOT_COUNT
#define PROBER_VENDOR_TX_SLOT_COUNT 2U
#endif
_Static_assert(PROBER_VENDOR_TX_SLOT_COUNT >= 1U, "vendor TX pool requires at least 1 slot");
#define PROBER_VENDOR_TX_SLOT_ALIGNMENT \
    ((PROBER_VENDOR_TX_DMA_ALIGNMENT < 8U) ? 8U : PROBER_VENDOR_TX_DMA_ALIGNMENT)

typedef uint8_t probex_vendor_tx_slot_state_t;

enum {
    PROBER_VENDOR_TX_SLOT_FREE = 0U,
    PROBER_VENDOR_TX_SLOT_BUILD,
    PROBER_VENDOR_TX_SLOT_PENDING,
    PROBER_VENDOR_TX_SLOT_USB_HW,
};

struct probex_vendor_tx_slot {
    /* Opcode and status occupy the last two bytes of the DMA header. */
    union {
        uint8_t header[PROBER_FRAME_HEADER_SIZE];
        struct {
            uint8_t prefix[PROBER_FRAME_HEADER_SIZE - 2U];
            tunnel_reply_t reply;
        };
    };
    probex_vendor_tx_slot_state_t state;
    uint8_t trailing_length;
#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
    uint16_t bound_capacity;
    uint8_t *volatile bound_frame;
#endif
} __attribute__((aligned(PROBER_VENDOR_TX_SLOT_ALIGNMENT)));

PROBER_LAYOUT_ASSERT_OFFSET(probex_vendor_tx_slot_t, header, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(probex_vendor_tx_slot_t, reply, PROBER_FRAME_HEADER_SIZE - 2U);
PROBER_LAYOUT_ASSERT_ALIGN(probex_vendor_tx_slot_t, PROBER_VENDOR_TX_SLOT_ALIGNMENT);
PROBER_LAYOUT_ASSERT_ADJACENT(probex_vendor_tx_slot_t, reply, state);
PROBER_LAYOUT_ASSERT_ADJACENT(probex_vendor_tx_slot_t, state, trailing_length);
_Static_assert((sizeof(probex_vendor_tx_slot_t) % PROBER_VENDOR_TX_SLOT_ALIGNMENT) == 0U, "every response slot must start at the USB DMA alignment");
_Static_assert(sizeof(probex_vendor_tx_slot_state_t) == 1U, "response slot state must remain byte sized");

#if UINTPTR_MAX == UINT32_MAX
PROBER_LAYOUT_ASSERT_SIZE(probex_vendor_tx_usb_transfer_t, 8U);
PROBER_LAYOUT_ASSERT_ALIGN(probex_vendor_tx_usb_transfer_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(probex_vendor_tx_usb_transfer_t, frame, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(probex_vendor_tx_usb_transfer_t, length, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(probex_vendor_tx_usb_transfer_t, reserved, 6U);
#endif

_Static_assert(offsetof(probex_vendor_tx_slot_t, reply) + offsetof(tunnel_reply_t, body) == PROBER_FRAME_HEADER_SIZE,
               "wire body must immediately follow opcode and status");

PROBER_VENDOR_TX_SLOT_STORAGE static probex_vendor_tx_slot_t s_slots[PROBER_VENDOR_TX_SLOT_COUNT];

#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_has_bound_frame(void)
{
    for (size_t i = 0U; i < PROBER_VENDOR_TX_SLOT_COUNT; ++i) {
        if (s_slots[i].bound_frame != NULL)
            return true;
    }
    return false;
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_frame_owned(const uint8_t *frame)
{
    if (frame == NULL) {
        return false;
    }
    for (size_t i = 0U; i < PROBER_VENDOR_TX_SLOT_COUNT; ++i) {
        if (s_slots[i].bound_frame == frame) {
            return true;
        }
    }
    return false;
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_slot_bind_frame(probex_vendor_tx_slot_t *slot, uint8_t *frame, uint16_t capacity)
{
    if (slot == NULL || slot->state != PROBER_VENDOR_TX_SLOT_BUILD || slot->bound_frame != NULL || slot->trailing_length ||
        frame == NULL || (uintptr_t)frame % PROBER_VENDOR_TX_DMA_ALIGNMENT != 0U ||
        capacity < PROBER_FRAME_HEADER_SIZE || probex_vendor_tx_frame_owned(frame)) {
        return false;
    }
    slot->bound_capacity = capacity;
    slot->bound_frame = frame;
    return true;
}
#endif

static inline uint8_t *slot_frame_bytes(const probex_vendor_tx_slot_t *slot)
{
#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
    uint8_t *const frame = slot->bound_frame;
    if (frame != NULL) {
        return frame;
    }
#endif
    return (uint8_t *)slot;
}

static __attribute__((always_inline)) inline void clear_slot_header(probex_vendor_tx_slot_t *slot)
{
    __builtin_memset(slot->header, 0, sizeof(slot->header));
}

PROBER_DEBUG_RAMFUNC
static void release_slot(probex_vendor_tx_slot_t *slot)
{
    clear_slot_header(slot);
    slot->reply.body_length = 0U;
    slot->reply.deferred = false;
#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
    slot->bound_frame = NULL;
#endif
    slot->state = PROBER_VENDOR_TX_SLOT_FREE;
    slot->trailing_length = 0U;
}

#ifdef PROBEX_TCP_READ_SLOT
/* TCP copies the completed reply into lwIP. Keep one CPU-only SBA
 * response in DLM so the scan and TCP copy avoid uncached USB RAM. */
static probex_vendor_tx_slot_t tcp_read_slot __attribute__((section(".fast_ram.bss")));

tunnel_reply_t *probex_vendor_tx_slot_acquire_tcp_read(probex_vendor_tx_slot_t **slot)
{
    if (!slot || tcp_read_slot.state != PROBER_VENDOR_TX_SLOT_FREE)
        return probex_vendor_tx_slot_acquire(slot);
    tcp_read_slot.state = PROBER_VENDOR_TX_SLOT_BUILD;
    *slot = &tcp_read_slot;
    return &tcp_read_slot.reply;
}
#endif

void probex_vendor_tx_slots_init(void)
{
    probex_vendor_tx_slots_reset();
}

void probex_vendor_tx_slots_reset(void)
{
    size_t index;

#ifdef PROBEX_TCP_READ_SLOT
    release_slot(&tcp_read_slot);
#endif
    for (index = 0U; index < PROBER_VENDOR_TX_SLOT_COUNT; ++index) {
        release_slot(&s_slots[index]);
    }
}

PROBER_DEBUG_RAMFUNC
void probex_vendor_tx_slots_cancel_pending(void)
{
    size_t index;

#ifdef PROBEX_TCP_READ_SLOT
    if (tcp_read_slot.state == PROBER_VENDOR_TX_SLOT_BUILD || tcp_read_slot.state == PROBER_VENDOR_TX_SLOT_PENDING)
        release_slot(&tcp_read_slot);
#endif
    for (index = 0U; index < PROBER_VENDOR_TX_SLOT_COUNT; ++index) {
        if ((s_slots[index].state == PROBER_VENDOR_TX_SLOT_BUILD) || (s_slots[index].state == PROBER_VENDOR_TX_SLOT_PENDING)) {
            release_slot(&s_slots[index]);
        }
    }
}

PROBER_DEBUG_RAMFUNC
tunnel_reply_t *probex_vendor_tx_slot_acquire(probex_vendor_tx_slot_t **slot)
{
    probex_vendor_tx_slot_t *candidate;

    if (slot == NULL) {
        return NULL;
    }
    *slot = NULL;
    candidate = &s_slots[0];
    if (candidate->state != PROBER_VENDOR_TX_SLOT_FREE) {
        candidate = &s_slots[1];
        if (candidate->state != PROBER_VENDOR_TX_SLOT_FREE) {
            return NULL;
        }
    }
    candidate->reply.body_length = 0U;
    candidate->reply.deferred = false;
    candidate->state = PROBER_VENDOR_TX_SLOT_BUILD;
    *slot = candidate;
    return &candidate->reply;
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_build_span(const void *data, size_t bytes)
{
    const uintptr_t address = (uintptr_t)data;
    for (unsigned i = 0; i < PROBER_VENDOR_TX_SLOT_COUNT; ++i) {
        const probex_vendor_tx_slot_t *slot = &s_slots[i];
        const uintptr_t start = (uintptr_t)slot->reply.body;
        if (address >= start && address - start < sizeof(slot->reply.body) &&
            bytes && bytes <= sizeof(slot->reply.body) - (address - start) &&
            slot->state == PROBER_VENDOR_TX_SLOT_BUILD && !slot->trailing_length &&
            !slot->reply.deferred && slot_frame_bytes(slot) == slot->header) {
            return true;
        }
    }
    return false;
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_slot_append(probex_vendor_tx_slot_t *slot, uint8_t tunnel, uint16_t tag,
                                  const tunnel_reply_t *tail)
{
    if (!slot || slot->state != PROBER_VENDOR_TX_SLOT_BUILD || slot->trailing_length || slot->reply.deferred ||
        !tail || tail == &slot->reply || tail->deferred || !tag || slot_frame_bytes(slot) != slot->header) {
        return false;
    }
    const unsigned trailing = PROBER_FRAME_HEADER_SIZE + tail->body_length;
    if (trailing > UINT8_MAX || slot->reply.body_length + trailing > sizeof(slot->reply.body)) {
        return false;
    }
    /* The first frame length stays independent of the total USB length. */
    uint8_t *frame = &slot->reply.body[slot->reply.body_length];
    frame[0] = tunnel;
    frame[1] = PROBER_FRAME_RESPONSE | (tail->status == PROBER_STATUS_OK ? 0U : PROBER_FRAME_ERROR);
    probex_store_le16(frame + 2U, tag);
    probex_store_le16(frame + 4U, tail->body_length);
    frame[6] = tail->opcode;
    frame[7] = tail->status;
    probex_memcpy(frame + PROBER_FRAME_HEADER_SIZE, tail->body, tail->body_length);
    slot->trailing_length = (uint8_t)trailing;
    return true;
}

PROBER_DEBUG_RAMFUNC
uint8_t probex_vendor_tx_slot_frame_count(const probex_vendor_tx_slot_t *slot)
{
    return slot->trailing_length ? 2U : 1U;
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_slot_queue(probex_vendor_tx_slot_t *slot, uint8_t tunnel_id, uint8_t flags, uint16_t tag)
{
    if ((slot == NULL) || (slot->state != PROBER_VENDOR_TX_SLOT_BUILD) || slot->reply.deferred ||
        (slot->reply.body_length + slot->trailing_length > PROBER_MAX_WIRE_PAYLOAD)) {
        return false;
    }
    uint8_t *const frame = slot_frame_bytes(slot);
#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
    if (frame != slot->header) {
        if (PROBER_FRAME_HEADER_SIZE + slot->reply.body_length > slot->bound_capacity) {
            return false;
        }
        frame[6] = slot->reply.opcode;
        frame[7] = slot->reply.status;
    }
#endif
    frame[0] = tunnel_id;
    frame[1] = flags;
    probex_store_le16(&frame[2], tag);
    probex_store_le16(&frame[4], (uint16_t)(slot->reply.body_length));
    slot->state = PROBER_VENDOR_TX_SLOT_PENDING;
    return true;
}

PROBER_DEBUG_RAMFUNC
probex_vendor_tx_slot_t *probex_vendor_tx_slot_pending(void)
{
    size_t index;

#ifdef PROBEX_TCP_READ_SLOT
    if (tcp_read_slot.state == PROBER_VENDOR_TX_SLOT_PENDING)
        return &tcp_read_slot;
#endif
    for (index = 0U; index < PROBER_VENDOR_TX_SLOT_COUNT; ++index) {
        if (s_slots[index].state == PROBER_VENDOR_TX_SLOT_PENDING) {
            return &s_slots[index];
        }
    }
    return NULL;
}

PROBER_DEBUG_RAMFUNC
const uint8_t *probex_vendor_tx_slot_frame(const probex_vendor_tx_slot_t *slot)
{
    if ((slot == NULL) || ((slot->state != PROBER_VENDOR_TX_SLOT_PENDING) && (slot->state != PROBER_VENDOR_TX_SLOT_USB_HW))) {
        return NULL;
    }
    return slot_frame_bytes(slot);
}

PROBER_DEBUG_RAMFUNC
probex_vendor_tx_usb_transfer_t probex_vendor_tx_slot_prepare_usb(probex_vendor_tx_slot_t *slot)
{
    probex_vendor_tx_usb_transfer_t transfer;

    transfer.frame = NULL;
    transfer.length = 0U;
    transfer.reserved = 0U;
    if ((slot == NULL) || (slot->state != PROBER_VENDOR_TX_SLOT_PENDING)) {
        return transfer;
    }

    transfer.frame = slot_frame_bytes(slot);
    transfer.length = (uint16_t)(PROBER_FRAME_HEADER_SIZE + slot->reply.body_length + slot->trailing_length);
    slot->state = PROBER_VENDOR_TX_SLOT_USB_HW;
    return transfer;
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_slot_is_pending(const probex_vendor_tx_slot_t *slot)
{
    return (slot != NULL) && (slot->state == PROBER_VENDOR_TX_SLOT_PENDING);
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_slot_mark_usb_hw(probex_vendor_tx_slot_t *slot)
{
    if ((slot == NULL) || (slot->state != PROBER_VENDOR_TX_SLOT_PENDING)) {
        return false;
    }
    slot->state = PROBER_VENDOR_TX_SLOT_USB_HW;
    return true;
}

PROBER_DEBUG_RAMFUNC
bool probex_vendor_tx_slot_release_usb_hw(probex_vendor_tx_slot_t *slot)
{
    if ((slot == NULL) || (slot->state != PROBER_VENDOR_TX_SLOT_USB_HW)) {
        return false;
    }
    release_slot(slot);
    return true;
}

PROBER_DEBUG_RAMFUNC
void probex_vendor_tx_slot_release_build(probex_vendor_tx_slot_t *slot)
{
    if ((slot != NULL) && (slot->state == PROBER_VENDOR_TX_SLOT_BUILD)) {
        release_slot(slot);
    }
}
