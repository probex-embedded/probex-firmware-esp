/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_arm.h"

#if PROBEX_ENABLE_ARM

#include <string.h>

#include "arm_dap.h"
#include "arm_jtag.h"
#include "board_hal.h"
#include "debug_transport.h"
#include "probex_pal.h"
#include "probex_transport.h"
#include "probex_stream.h"
#include "tunnel_control.h"
#include "tunnel_riscv_debug.h"

/* Probe-timed batches keep the Control tunnel responsive between replies. */
#define ARM_DUMP_REQUEST_SIZE 17U
#define ARM_DUMP_REGION_SIZE 6U
#define ARM_DUMP_REPLY_SIZE 8U
#define ARM_DUMP_BATCH_SPAN_US 250000U
#define ARM_RTT_REQUEST_SIZE 12U
/* Old peers reject both reserved bits. Require exactly the negotiated
 * transport so a stale request cannot advance a ring on a different DP. */
#define ARM_RTT_SWD_APV2  0x40U
#define ARM_RTT_JTAG_APV2 0x20U
#define ARM_RTT_REPLY_SIZE 12U
#define ARM_RTT_HEADER_SIZE 24U
#define ARM_RTT_DESCRIPTOR_SIZE 24U
#define ARM_RTT_MAX_CHANNELS 16U

/* Word-aligned storage for RTT metadata and payload fragments. */
PROBER_NONCACHEABLE_BSS(4)
static uint8_t s_arm_rtt_scratch[ARM_RTT_DESCRIPTOR_SIZE];

static probex_status_t reply_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status)
{
    reply->opcode = opcode;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

static probex_status_t arm_monitor_transport(uint32_t hz)
{
    const debug_transport_status_t transport = debug_transport_get_status();
    if (arm_jtag_selected()) {
        if (!arm_jtag_active())
            return PROBER_STATUS_NOT_CONFIGURED;
        return hz == transport.clock_hz ? PROBER_STATUS_OK : PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (transport.configured)
        return PROBER_STATUS_BUSY;
    return probex_swd_rate_supported(hz) ? PROBER_STATUS_OK : PROBER_STATUS_INVALID_ARGUMENT;
}

static uint64_t arm_monitor_ticks(void)
{
    return probex_pal_timer_ticks();
}

probex_status_t tunnel_arm_periodic_dump_handle(const probex_session_t *session, const tunnel_frame_t *request,
                                                tunnel_reply_t *reply)
{
    const uint8_t opcode = ARM_OP_PERIODIC_DUMP;
    if (request->body_length < ARM_DUMP_REQUEST_SIZE ||
        (request->body_length - ARM_DUMP_REQUEST_SIZE) % ARM_DUMP_REGION_SIZE)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const uint8_t *p = request->body;
    const uint32_t hz = probex_load_le32(p);
    const uint8_t ap = p[4];
    const unsigned samples = probex_load_le16(p + 11U);
    const uint32_t period_us = probex_load_le32(p + 13U);
    unsigned bytes = 0U;
    for (unsigned offset = 5U; offset < request->body_length;
         offset = offset == 5U ? ARM_DUMP_REQUEST_SIZE : offset + ARM_DUMP_REGION_SIZE) {
        const uint32_t address = probex_load_le32(p + offset);
        const unsigned width = probex_load_le16(p + offset + 4U);
        if (!width || ((width | address) & 3U) || address > UINT32_MAX - (width - 1U) ||
            width > ARM_DAP_MEMORY_MAX_WORDS * 4U - bytes)
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        bytes += width;
    }
    const unsigned record_size = 8U + bytes;
    if (!samples || (uint64_t)period_us * (samples - 1U) > ARM_DUMP_BATCH_SPAN_US)
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (ARM_DUMP_REPLY_SIZE + samples * record_size > tunnel_response_limit(session))
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);

    probex_status_t status = arm_monitor_transport(hz);
    if (status != PROBER_STATUS_OK)
        return reply_status(reply, opcode, status);
    const uint32_t timer_hz = probex_pal_timer_hz();
    if (!timer_hz)
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    const uint64_t period = ((uint64_t)period_us * timer_hz + 999999U) / 1000000U;
    const bool fixed = samples > 1U && request->body_length == ARM_DUMP_REQUEST_SIZE && bytes == 4U;
    if (fixed) {
        status = arm_dap_sample_begin(hz, ap, probex_load_le32(p + 5U));
    } else {
        status = arm_dap_prepare_read_batch(hz, ap);
    }
    if (status != PROBER_STATUS_OK)
        return reply_status(reply, opcode, status);
#if defined(PROBEX_PAL_DEFERRED_USB)
    /* Leave endpoint work between short posted-read batches. The UART DMA
     * continues with its current segment while the batch owns the foreground. */
    const bool defer_callbacks = fixed && arm_jtag_selected() && hz >= 20000000U &&
        period_us != 0U && period_us <= 16U && samples <= 1000U / period_us &&
        !probex_pal_usb_irq_deferred();
    if (defer_callbacks) {
        probex_pal_usb_defer_callbacks(true);
    }
#else
    const bool defer_callbacks = false;
#endif
    const uint64_t word_guard = defer_callbacks ? timer_hz / 1000000U * 3U : 0U;
    uint64_t next = arm_monitor_ticks();
    uint8_t *record = reply->body + ARM_DUMP_REPLY_SIZE;
    unsigned completed = 0U;
    if (fixed) {
        /* Publish a group only after the last posted value and sticky
         * status have been checked. Time each access at its issue point. */
        while (completed < samples) {
            /* Keep APACC selected across the entire JTAG reply. A DP
             * drain between chunks would delay the next timed request. */
            const unsigned count = arm_jtag_selected() ? samples : MIN(samples - completed, 64U);
            uint8_t *pending = NULL;
            for (unsigned i = 0U; i < count; ++i, record += record_size) {
                uint64_t now = arm_monitor_ticks();
                while (now < next && next - now > word_guard) {
                    if (probex_transport_protocol_reset_pending()) {
                        status = PROBER_STATUS_CANCELLED;
                        goto done;
                    }
                    now = arm_monitor_ticks();
                }
                uint32_t irq = 0U;
                if (defer_callbacks) {
                    /* A short interrupt may land just before the issue point
                     * even with SDK callbacks deferred. Protect the lead-in. */
                    irq = probex_pal_irq_lock();
                    do {
                        now = arm_monitor_ticks();
                    } while (now < next);
                }
                status = arm_dap_sample_post(pending);
                if (defer_callbacks) {
                    probex_pal_irq_unlock(irq);
                }
                if (status != PROBER_STATUS_OK)
                    goto done;
                probex_store_le64(record, now);
                pending = record + 8U;
                next = now + period;
            }
            status = arm_dap_sample_flush(pending);
            if (status != PROBER_STATUS_OK)
                goto done;
            completed += count;
        }
    }
    for (; completed < samples; ++completed) {
        uint64_t now;
        do {
            if (probex_transport_protocol_reset_pending()) {
                status = PROBER_STATUS_CANCELLED;
                goto done;
            }
            now = arm_monitor_ticks();
        } while (now < next);
        uint8_t *data = record + 8U;
        for (unsigned offset = 5U; offset < request->body_length;
             offset = offset == 5U ? ARM_DUMP_REQUEST_SIZE : offset + ARM_DUMP_REGION_SIZE) {
            const unsigned width = probex_load_le16(p + offset + 4U);
            status = arm_dap_memory(hz, ap, probex_load_le32(p + offset), width / 4U, NULL, data, true);
            if (status != PROBER_STATUS_OK)
                goto done;
            data += width;
        }
        probex_store_le64(record, now);
        record += record_size;
        /* Rephase after an overrun. Do not compress the next sample interval. */
        next = now + period;
    }
done:
#if defined(PROBEX_PAL_DEFERRED_USB)
    if (defer_callbacks) {
        probex_pal_usb_defer_callbacks(false);
    }
#endif
    if (fixed) {
        const probex_status_t cleanup = arm_dap_sample_end(ap, status == PROBER_STATUS_OK);
        if (status == PROBER_STATUS_OK)
            status = cleanup;
    }
    if (status == PROBER_STATUS_OK)
        arm_dap_finish_batch();
    else
        arm_dap_close_batch();
    reply_status(reply, opcode, status);
    probex_store_le32(reply->body, timer_hz);
    probex_store_le16(reply->body + 4U, (uint16_t)bytes);
    probex_store_le16(reply->body + 6U, (uint16_t)completed);
    reply->body_length = (uint16_t)(ARM_DUMP_REPLY_SIZE + completed * record_size);
    return status;
}

typedef struct {
    uint32_t hz;
    uint8_t ap;
    arm_dap_apv2_window_t *window;
} arm_rtt_route_t;

static probex_status_t arm_rtt_memory(const arm_rtt_route_t *route, uint32_t address, unsigned words,
                                      const uint8_t *write, uint8_t *read)
{
#if defined(PROBEX_ENABLE_ARM_PACED_RTT) && PROBEX_ENABLE_ARM
    if (arm_paced_active())
        return arm_paced_rtt_memory(address, words, write, read);
#endif
    const uint32_t hz = route->hz;
    const uint8_t ap = route->ap;
    if (route->window)
        return arm_dap_block_transfer(route->window, address, words, write, read);
    return arm_dap_rtt_memory(hz, ap, address, words, write, read);
}

/* Use word transfers for the aligned body and byte writes for edges. */
static probex_status_t arm_rtt_bytes(const arm_rtt_route_t *route, uint32_t buffer, uint32_t capacity,
                                    uint32_t offset, size_t length, const uint8_t *write, uint8_t *read)
{
    if (read && !((buffer | capacity) & 3U) && ((offset | length) & 3U)) {
        const uint32_t start = offset & ~3U;
        const size_t prefix = offset - start;
        const size_t span = (prefix + length + 3U) & ~(size_t)3U;
        if (span <= sizeof(s_arm_rtt_scratch) && span <= capacity - start) {
            const probex_status_t status = arm_rtt_memory(route, buffer + start, span / 4U,
                                                             NULL, s_arm_rtt_scratch);
            if (status == PROBER_STATUS_OK)
                memcpy(read, s_arm_rtt_scratch + prefix, length);
            return status;
        }
    }

    uint32_t address = buffer + offset;
    while (length) {
        const unsigned skip = address & 3U;
        const size_t count = skip || length < 4U ? MIN(length, 4U - skip) : length & ~(size_t)3U;
        probex_status_t status;
        if (!skip && count >= 4U) {
            status = arm_rtt_memory(route, address, (unsigned)count / 4U, write, read);
        } else if (write) {
            status = arm_dap_rtt_write_edge(address, write, (unsigned)count);
        } else {
            uint8_t *const word = s_arm_rtt_scratch;
            status = arm_rtt_memory(route, address & ~3U, 1U, NULL, word);
            if (status == PROBER_STATUS_OK)
                memcpy(read, word + skip, count);
        }
        if (status != PROBER_STATUS_OK)
            return status;
        address += (uint32_t)count;
        length -= count;
        if (write)
            write += count;
        else
            read += count;
    }
    return PROBER_STATUS_OK;
}

static probex_status_t arm_rtt_descriptor(const arm_rtt_route_t *route, uint32_t control, unsigned channel, bool down,
                                         uint8_t header[ARM_RTT_HEADER_SIZE], uint8_t descriptor[ARM_RTT_DESCRIPTOR_SIZE], uint32_t *address)
{
    probex_status_t status = arm_rtt_memory(route, control, ARM_RTT_HEADER_SIZE / 4U, NULL, s_arm_rtt_scratch);
    if (status != PROBER_STATUS_OK)
        return status;
    memcpy(header, s_arm_rtt_scratch, ARM_RTT_HEADER_SIZE);
    const uint32_t up_count = probex_load_le32(header + 16U);
    const uint32_t down_count = probex_load_le32(header + 20U);
    if (memcmp(header, "SEGGER RTT", sizeof("SEGGER RTT")) ||
        up_count > ARM_RTT_MAX_CHANNELS || down_count > ARM_RTT_MAX_CHANNELS ||
        channel >= (down ? down_count : up_count))
        return PROBER_STATUS_INVALID_STATE;
    *address = control + ARM_RTT_HEADER_SIZE + ARM_RTT_DESCRIPTOR_SIZE * (channel + (down ? up_count : 0U));
    status = arm_rtt_memory(route, *address, ARM_RTT_DESCRIPTOR_SIZE / 4U, NULL, s_arm_rtt_scratch);
    if (status == PROBER_STATUS_OK)
        memcpy(descriptor, s_arm_rtt_scratch, ARM_RTT_DESCRIPTOR_SIZE);
    return status;
}

typedef struct {
    uint8_t header[ARM_RTT_HEADER_SIZE];
    uint8_t desc[ARM_RTT_DESCRIPTOR_SIZE];
    uint32_t address;
} rtt_snapshot_t;

static bool rtt_valid(uint32_t control, const rtt_snapshot_t *snapshot)
{
    const uint8_t *header = snapshot->header;
    const uint8_t *desc = snapshot->desc;
    const uint32_t buffer = probex_load_le32(desc + 4U);
    const uint32_t capacity = probex_load_le32(desc + 8U);
    const uint32_t write_offset = probex_load_le32(desc + 12U);
    const uint32_t read_offset = probex_load_le32(desc + 16U);
    const uint64_t control_end = (uint64_t)control + ARM_RTT_HEADER_SIZE +
        ARM_RTT_DESCRIPTOR_SIZE * (probex_load_le32(header + 16U) + probex_load_le32(header + 20U));
    if (!buffer || capacity < 2U || buffer > UINT32_MAX - (capacity - 1U) ||
        write_offset >= capacity || read_offset >= capacity ||
        ((uint64_t)buffer < control_end && (uint64_t)buffer + capacity > control)) {
        return false;
    }

    return true;
}

static bool rtt_matches(const rtt_snapshot_t *saved, const rtt_snapshot_t *current, bool down)
{
    const unsigned owned = down ? 12U : 16U;
    return saved->address == current->address &&
           !memcmp(saved->header, current->header, sizeof(saved->header)) &&
           !memcmp(saved->desc, current->desc, 12U) &&
           !memcmp(saved->desc + 20U, current->desc + 20U, 4U) &&
           probex_load_le32(saved->desc + owned) == probex_load_le32(current->desc + owned);
}

static probex_status_t rtt_snapshot(const arm_rtt_route_t *route, uint32_t control, unsigned channel,
                                    bool down, rtt_snapshot_t *snapshot)
{
    probex_status_t status = arm_rtt_descriptor(route, control, channel, down,
                                               snapshot->header, snapshot->desc, &snapshot->address);
    if (status != PROBER_STATUS_OK)
        return status;
    return rtt_valid(control, snapshot) ? PROBER_STATUS_OK : PROBER_STATUS_INVALID_STATE;
}

/* Both the one-shot and stream paths revalidate target ownership before
 * publishing a cursor. The target may advance only its own cursor. */
static probex_status_t rtt_transfer(const arm_rtt_route_t *route, uint32_t control, unsigned channel,
                                    unsigned limit, const uint8_t *payload, rtt_snapshot_t *snapshot,
                                    tunnel_reply_t *reply)
{
    const bool down = payload != NULL;
    const uint8_t *desc = snapshot->desc;
    const uint32_t buffer = probex_load_le32(desc + 4U);
    const uint32_t capacity = probex_load_le32(desc + 8U);
    const uint32_t write_offset = probex_load_le32(desc + 12U);
    const uint32_t read_offset = probex_load_le32(desc + 16U);
    probex_status_t status;
    const uint32_t used = write_offset >= read_offset ? write_offset - read_offset : capacity - read_offset + write_offset;
    const uint32_t count = MIN(limit, down ? capacity - used - 1U : used);
    const uint32_t offset = down ? write_offset : read_offset;
    const uint32_t first = MIN(count, capacity - offset);
    const uint32_t next = first == capacity - offset ? count - first : offset + first;
    if (count) {
        const uint8_t *write = payload;
        uint8_t *read = down ? NULL : reply->body + ARM_RTT_REPLY_SIZE;
        status = arm_rtt_bytes(route, buffer, capacity, offset, first, write, read);
        if (status == PROBER_STATUS_OK && first < count)
            status = arm_rtt_bytes(route, buffer, capacity, 0U, count - first,
                                   write ? write + first : NULL, read ? read + first : NULL);
        if (status != PROBER_STATUS_OK)
            return status;

        rtt_snapshot_t current;
        status = rtt_snapshot(route, control, channel, down, &current);
        if (status != PROBER_STATUS_OK)
            return status;
        if (!rtt_matches(snapshot, &current, down))
            return PROBER_STATUS_INVALID_STATE;
        const unsigned owned = down ? 12U : 16U;
        probex_store_le32(current.desc + owned, next);
        status = arm_rtt_memory(route, snapshot->address + owned, 1U, current.desc + owned, NULL);
        if (status != PROBER_STATUS_OK)
            return status;
        *snapshot = current;
    }
    probex_store_le16(reply->body, (uint16_t)count);
    probex_store_le16(reply->body + 2U, 0U);
    probex_store_le32(reply->body + 4U, down ? read_offset : write_offset);
    probex_store_le32(reply->body + 8U, next);
    reply->body_length = (uint16_t)(ARM_RTT_REPLY_SIZE + (down ? 0U : count));
    return PROBER_STATUS_OK;
}

/* Owned exclusively by the foreground protocol task. Never keep a pointer
 * into the parser, a TCP span or a TX slot across calls. */
typedef struct {
    rtt_snapshot_t saved;
    uint64_t next_poll;
    arm_rtt_route_t route;
    uint32_t control, period_ms, polls, frames, bytes;
    uint16_t limit;
    uint8_t channel;
    bool active;
    probex_status_t error;
} rtt_stream_t;

static rtt_stream_t s_rtt;

static bool rtt_active(void *ctx)
{
    return ((rtt_stream_t *)ctx)->active;
}

static bool rtt_allow(const tunnel_frame_t *request)
{
    return (request->tunnel_id == PROBER_TUNNEL_ARM && request->opcode == ARM_OP_RTT_STREAM &&
            request->body_length == 0U) ||
           (request->tunnel_id == PROBER_TUNNEL_CONTROL && request->opcode == CONTROL_OP_RESET_SESSION);
}

static void rtt_reset(void *ctx)
{
    arm_dap_close_batch();
    memset(ctx, 0, sizeof(rtt_stream_t));
}

static void rtt_abort(void *ctx, probex_status_t status)
{
    ((rtt_stream_t *)ctx)->error = status;
}

static probex_stream_profile_t monitor_profile(void *ctx)
{
    (void)ctx;
    return PROBEX_STREAM_PROFILE_COOPERATIVE;
}

static probex_status_t rtt_refresh(rtt_stream_t *stream)
{
    rtt_snapshot_t current;
    probex_status_t status = rtt_snapshot(&stream->route, stream->control,
                                         stream->channel, false, &current);
    if (status != PROBER_STATUS_OK)
        return status;
    if (!rtt_matches(&stream->saved, &current, false))
        return PROBER_STATUS_INVALID_STATE;
    stream->saved = current;
    return PROBER_STATUS_OK;
}

static bool rtt_ready(void *ctx)
{
    rtt_stream_t *stream = ctx;
    if (!probex_transport_tx_ready() || probex_transport_protocol_reset_pending())
        return false;
    if (stream->error != PROBER_STATUS_OK)
        return true;
    const uint8_t *desc = stream->saved.desc;
    const uint32_t read = probex_load_le32(desc + 16U);
    /* A validated snapshot may still contain another complete chunk. */
    if (probex_load_le32(desc + 12U) != read)
        return true;
    const uint64_t now = arm_monitor_ticks();
    if (now < stream->next_poll)
        return false;
    stream->next_poll = now + (uint64_t)stream->period_ms * probex_pal_timer_hz() / 1000U;
    ++stream->polls;
    /* Only sample the two moving cursors while empty. Validate the full
     * control block on wake and periodically even if both offsets stay put. */
    uint8_t cursors[8];
    stream->error = arm_rtt_memory(&stream->route, stream->saved.address + 12U,
                                   2U, NULL, cursors);
    if (stream->error != PROBER_STATUS_OK)
        return true;
    if (!(stream->polls % 32U) || memcmp(cursors, desc + 12U, sizeof(cursors)))
        stream->error = rtt_refresh(stream);
    return stream->error != PROBER_STATUS_OK || probex_load_le32(desc + 12U) != read;
}

static probex_status_t rtt_take(void *ctx, struct probex_vendor_tx_slot *slot, tunnel_reply_t *reply)
{
    (void)slot;
    rtt_stream_t *stream = ctx;
    probex_status_t status = stream->error;
    reply_status(reply, ARM_OP_RTT_STREAM, status);
    if (status == PROBER_STATUS_OK)
        status = rtt_transfer(&stream->route, stream->control, stream->channel,
                              stream->limit, NULL, &stream->saved, reply);
    if (status != PROBER_STATUS_OK) {
        probex_stream_reset();
        return reply_status(reply, ARM_OP_RTT_STREAM, status);
    }
    ++stream->frames;
    stream->bytes += probex_load_le16(reply->body);
    return PROBER_STATUS_OK;
}

static const probex_stream_ops_t rtt_ops = {
    .name = "arm-rtt", .tunnel = PROBER_TUNNEL_ARM, .owns_debug_batch = true,
    .allows_request = rtt_allow, .is_active = rtt_active, .has_ready_frame = rtt_ready,
    .take_ready_frame = rtt_take, .abort = rtt_abort, .reset = rtt_reset, .profile = monitor_profile,
};

probex_status_t tunnel_arm_rtt_handle(const probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
    const bool subscribe = opcode == ARM_OP_RTT_STREAM;
    if (subscribe && !request->body_length) {
        if (!s_rtt.active)
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_STATE);
        probex_store_le32(reply->body, s_rtt.polls);
        probex_store_le32(reply->body + 4U, s_rtt.frames);
        probex_store_le32(reply->body + 8U, s_rtt.bytes);
        probex_stream_reset();
        reply_status(reply, opcode, PROBER_STATUS_OK);
        reply->body_length = 12U;
        return PROBER_STATUS_OK;
    }
    if (subscribe && request->body_length != ARM_RTT_REQUEST_SIZE + 4U)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    if (request->body_length < ARM_RTT_REQUEST_SIZE)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const uint8_t *p = request->body;
    const uint32_t control = probex_load_le32(p);
    const uint32_t hz = probex_load_le32(p + 4U);
    unsigned limit = probex_load_le16(p + 8U);
    const uint8_t ap = p[10];
    const uint8_t flags = p[11];
    const unsigned channel = flags & 0x0fU;
    const bool down = (flags & 0x80U) != 0U;
    const unsigned route_flag = flags & (ARM_RTT_SWD_APV2 | ARM_RTT_JTAG_APV2);
    const bool apv2 = route_flag != 0U;
    const unsigned header_size = ARM_RTT_REQUEST_SIZE + (apv2 ? 8U : 0U);
    if ((flags & 0x10U) || !limit || limit > ARM_DAP_MEMORY_MAX_WORDS * 4U ||
        (control & 3U) || control > UINT32_MAX - (ARM_RTT_HEADER_SIZE + 2U * ARM_RTT_MAX_CHANNELS * ARM_RTT_DESCRIPTOR_SIZE - 1U))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    /* Subscriptions use the 16-byte SWD APSEL form and never retain a window. */
    const uint32_t period = subscribe ? probex_load_le32(p + ARM_RTT_REQUEST_SIZE) : 0U;
    if (subscribe && (apv2 || down || !period || period > 1000U || arm_jtag_selected()))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (subscribe && (probex_stream_is_active() || tunnel_riscv_debug_any_stream_active()))
        return reply_status(reply, opcode, PROBER_STATUS_BUSY);
    if (!subscribe && request->body_length != header_size + (down ? limit : 0U))
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const uint64_t base = apv2 ? probex_load_le64(p + ARM_RTT_REQUEST_SIZE) : 0U;
    const unsigned expected = arm_jtag_selected() ? ARM_RTT_JTAG_APV2 : ARM_RTT_SWD_APV2;
    if (apv2 && (ap || route_flag != expected || (base & 0xfffU) || (base >> 52U)))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (ARM_RTT_REPLY_SIZE + (down ? 0U : limit) > tunnel_response_limit(session))
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
#if defined(PROBEX_ENABLE_ARM_PACED_RTT) && PROBEX_ENABLE_ARM
    const bool paced = arm_paced_active();
    if (paced) {
        if (apv2 || down || !arm_paced_rtt_available(hz, ap))
            return reply_status(reply, opcode, PROBER_STATUS_BUSY);
        /* Keep vendor OUT dispatch bounded while sample IN slots accumulate. */
        limit = MIN(limit, 64U);
    }
#else
    const bool paced = false;
#endif
    probex_status_t status = arm_monitor_transport(hz);
    if (status != PROBER_STATUS_OK)
        return reply_status(reply, opcode, status);

    arm_dap_apv2_window_t window;
    const arm_rtt_route_t path = {.hz = hz, .ap = ap, .window = apv2 ? &window : NULL};
    const arm_rtt_route_t *route = &path;
    if (apv2) {
        status = arm_dap_block_begin(&window, hz, base, true);
        if (status != PROBER_STATUS_OK)
            return reply_status(reply, opcode, status);
    }
    rtt_snapshot_t snapshot;
    status = rtt_snapshot(route, control, channel, down, &snapshot);
    reply_status(reply, opcode, status);
    if (status == PROBER_STATUS_OK && subscribe) {
        s_rtt = (rtt_stream_t){
            .active = true, .saved = snapshot, .route = {.hz = hz, .ap = ap}, .control = control,
            .channel = channel, .limit = limit, .period_ms = period,
        };
        if (probex_stream_register(&rtt_ops, &s_rtt))
            return PROBER_STATUS_OK;
        memset(&s_rtt, 0, sizeof(s_rtt));
        status = PROBER_STATUS_BUSY;
    } else if (status == PROBER_STATUS_OK) {
        status = rtt_transfer(route, control, channel, limit,
                              down ? p + header_size : NULL, &snapshot, reply);
    }
    if (apv2)
        status = arm_dap_block_end(&window, status);
    else if (!paced)
        arm_dap_close_batch();
    return status == PROBER_STATUS_OK ? status : reply_status(reply, opcode, status);
}

/* Only the engine task touches the producer. A completed buffer is immutable
 * until copied into a transport slot. Keep the other available during TCP TX. */
#define SAMPLE_REGIONS 8U
#define SAMPLE_BYTES 64U
typedef struct {
    uint32_t address;
    uint16_t words;
} sample_region_t;

typedef struct {
    sample_region_t regions[SAMPLE_REGIONS];
    uint32_t hz, timer_hz, frames, stalls;
    uint64_t next, period;
    uint16_t samples, width, used;
    uint8_t ap, count, head, ready;
    bool active, stalled;
    probex_status_t error;
} sample_stream_t;

static sample_stream_t s_sample;
static uint8_t s_buffers[2][PROBER_MAX_WIRE_PAYLOAD] __attribute__((aligned(4)));

static bool sample_active(void *ctx)
{
    return ((sample_stream_t *)ctx)->active;
}

static bool sample_allow(const tunnel_frame_t *request)
{
    return (request->tunnel_id == PROBER_TUNNEL_ARM && request->opcode == ARM_OP_SAMPLE_STREAM &&
            !request->body_length) ||
           (request->tunnel_id == PROBER_TUNNEL_CONTROL && request->opcode == CONTROL_OP_RESET_SESSION);
}

static probex_status_t sample_close(sample_stream_t *s)
{
    probex_status_t status = s->error;
    if (s->active) {
        s->active = false;
        if (s->width == 4U) {
            const probex_status_t cleanup = arm_dap_sample_end(s->ap, false);
            if (status == PROBER_STATUS_OK)
                status = cleanup;
        } else {
            arm_dap_close_batch();
        }
    }
    return status;
}

static void sample_reset(void *ctx)
{
    (void)sample_close(ctx);
    memset(ctx, 0, sizeof(sample_stream_t));
}

static void sample_abort(void *ctx, probex_status_t status)
{
    ((sample_stream_t *)ctx)->error = status;
}

static bool sample_ready(void *ctx)
{
    sample_stream_t *s = ctx;
    return (s->error || s->ready) && probex_transport_tx_ready();
}

static probex_status_t sample_take(void *ctx, struct probex_vendor_tx_slot *slot, tunnel_reply_t *reply)
{
    (void)slot;
    sample_stream_t *s = ctx;
    if (s->error) {
        const probex_status_t error = s->error;
        probex_stream_reset();
        return reply_status(reply, ARM_OP_SAMPLE_STREAM, error);
    }
    reply_status(reply, ARM_OP_SAMPLE_STREAM, PROBER_STATUS_OK);
    reply->body_length = ARM_DUMP_REPLY_SIZE + s->samples * (8U + s->width);
    memcpy(reply->body, s_buffers[s->head], reply->body_length);
    s->head ^= 1U;
    --s->ready;
    ++s->frames;
    s->stalled = false;
    return PROBER_STATUS_OK;
}

static const probex_stream_ops_t sample_ops = {
    .name = "arm-sample", .tunnel = PROBER_TUNNEL_ARM, .owns_debug_batch = true,
    .allows_request = sample_allow, .is_active = sample_active, .has_ready_frame = sample_ready,
    .take_ready_frame = sample_take, .abort = sample_abort, .reset = sample_reset,
    .profile = monitor_profile,
};

/* Acquire a bounded slice independently of TX readiness. Keep posted reads
 * within a slice so a stop or reset never inherits a pending RAM read. */
PROBER_DEBUG_RAMFUNC
bool tunnel_arm_sample_poll(void)
{
    sample_stream_t *s = &s_sample;
    if (!s->active || probex_transport_protocol_reset_pending())
        return false;
    if (s->error)
        return true;
    const uint64_t start = arm_monitor_ticks();
    if (s->ready == 2U) {
        if (start >= s->next && !s->stalled) {
            ++s->stalls;
            s->stalled = true;
        }
        return true;
    }
    if (s->next > start && s->next - start > s->timer_hz / 500U)
        return s->ready != 0U;

    /* Amortize TCP service while keeping stop requests responsive. */
    const uint64_t deadline = start + 3U * (s->timer_hz / 1000U);
    uint8_t *body = s_buffers[(s->head + s->ready) & 1U];
    uint8_t *pending = NULL;
    const unsigned limit = s->samples - s->used;
    for (unsigned i = 0; i < limit; ++i) {
        uint64_t now = arm_monitor_ticks();
        if (now >= deadline || s->next > deadline)
            break;
        while (now < s->next) {
            if (probex_transport_protocol_reset_pending())
                return false;
            now = arm_monitor_ticks();
        }
        uint8_t *record = body + ARM_DUMP_REPLY_SIZE + s->used * (8U + s->width);
        probex_store_le64(record, now);
        uint8_t *data = record + 8U;
        if (s->width == 4U) {
            s->error = arm_dap_sample_post(pending);
            pending = data;
        } else {
            for (unsigned j = 0; j < s->count && !s->error; ++j) {
                const sample_region_t *r = &s->regions[j];
                s->error = arm_dap_memory(s->hz, s->ap, r->address, r->words, NULL, data, true);
                data += r->words * 4U;
            }
        }
        if (s->error)
            return true;
        ++s->used;
        s->next = now + s->period;
    }
    if (pending)
        s->error = arm_dap_sample_flush(pending);
    if (!s->error && s->used == s->samples) {
        probex_store_le32(body, s->timer_hz);
        probex_store_le16(body + 4U, s->width);
        probex_store_le16(body + 6U, s->samples);
        ++s->ready;
        s->used = 0;
    }
    return true;
}

probex_status_t tunnel_arm_sample_handle(const probex_session_t *session, const tunnel_frame_t *request,
                                         tunnel_reply_t *reply)
{
    const uint8_t op = ARM_OP_SAMPLE_STREAM;
    sample_stream_t *s = &s_sample;
    if (!request->body_length) {
        if (!s->active)
            return reply_status(reply, op, PROBER_STATUS_INVALID_STATE);
        const probex_status_t status = sample_close(s);
        reply_status(reply, op, status);
        if (status == PROBER_STATUS_OK) {
            probex_store_le32(reply->body, s->frames);
            probex_store_le32(reply->body + 4U, s->ready * s->samples + s->used);
            probex_store_le32(reply->body + 8U, s->stalls);
            reply->body_length = 12U;
        }
        probex_stream_reset();
        return status;
    }
    if (probex_stream_is_active() || tunnel_riscv_debug_any_stream_active())
        return reply_status(reply, op, PROBER_STATUS_BUSY);
    if (request->body_length < ARM_DUMP_REQUEST_SIZE ||
        (request->body_length - ARM_DUMP_REQUEST_SIZE) % ARM_DUMP_REGION_SIZE)
        return reply_status(reply, op, PROBER_STATUS_LENGTH_MISMATCH);
    const uint8_t *p = request->body;
    const unsigned count = 1U + (request->body_length - ARM_DUMP_REQUEST_SIZE) / ARM_DUMP_REGION_SIZE;
    const unsigned samples = probex_load_le16(p + 11U);
    const uint32_t us = probex_load_le32(p + 13U);
    if (arm_jtag_selected() || count > SAMPLE_REGIONS || !samples ||
        (uint64_t)us * samples > ARM_DUMP_BATCH_SPAN_US)
        return reply_status(reply, op, PROBER_STATUS_INVALID_ARGUMENT);
    *s = (sample_stream_t){.hz = probex_load_le32(p), .ap = p[4], .count = count,
                           .samples = samples, .timer_hz = probex_pal_timer_hz()};
    for (unsigned i = 0; i < count; ++i) {
        const uint8_t *r = p + (i ? ARM_DUMP_REQUEST_SIZE + (i - 1U) * ARM_DUMP_REGION_SIZE : 5U);
        const uint32_t addr = probex_load_le32(r);
        const unsigned width = probex_load_le16(r + 4U);
        if (!width || ((addr | width) & 3U) || addr > UINT32_MAX - (width - 1U) ||
            width > SAMPLE_BYTES - s->width)
            return reply_status(reply, op, PROBER_STATUS_INVALID_ARGUMENT);
        s->regions[i] = (sample_region_t){addr, width / 4U};
        s->width += width;
    }
    if (ARM_DUMP_REPLY_SIZE + samples * (8U + s->width) > tunnel_response_limit(session))
        return reply_status(reply, op, PROBER_STATUS_OVERFLOW);
    if (!s->timer_hz)
        return reply_status(reply, op, PROBER_STATUS_UNAVAILABLE);
    s->period = ((uint64_t)us * s->timer_hz + 999999U) / 1000000U;
    probex_status_t status = arm_monitor_transport(s->hz);
    if (status == PROBER_STATUS_OK)
        status = s->width == 4U ? arm_dap_sample_begin(s->hz, s->ap, s->regions[0].address)
                                : arm_dap_prepare_read_batch(s->hz, s->ap);
    if (status != PROBER_STATUS_OK)
        return reply_status(reply, op, status);
    s->active = true;
    if (!probex_stream_register(&sample_ops, s)) {
        sample_reset(s);
        return reply_status(reply, op, PROBER_STATUS_BUSY);
    }
    return reply_status(reply, op, PROBER_STATUS_OK);
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_ARM */
