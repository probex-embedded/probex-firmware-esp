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

/* Probe-timed batches keep the Control tunnel responsive between replies. */
#define ARM_DUMP_REQUEST_SIZE 17U
#define ARM_DUMP_REGION_SIZE 6U
#define ARM_DUMP_REPLY_SIZE 8U
#define ARM_DUMP_BATCH_SPAN_US 250000U
#define ARM_RTT_REQUEST_SIZE 12U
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

static probex_status_t arm_rtt_memory(uint32_t hz, uint8_t ap, uint32_t address, unsigned words,
                                      const uint8_t *write, uint8_t *read)
{
#if defined(PROBEX_ENABLE_ARM_PACED_RTT) && PROBEX_ENABLE_ARM
    if (arm_paced_active())
        return arm_paced_rtt_memory(address, words, write, read);
#endif
    return arm_dap_rtt_memory(hz, ap, address, words, write, read);
}

/* Use word transfers for the aligned body and byte writes for edges. */
static probex_status_t arm_rtt_bytes(uint32_t hz, uint8_t ap, uint32_t buffer, uint32_t capacity,
                                    uint32_t offset, size_t length, const uint8_t *write, uint8_t *read)
{
    if (read && !((buffer | capacity) & 3U) && ((offset | length) & 3U)) {
        const uint32_t start = offset & ~3U;
        const size_t prefix = offset - start;
        const size_t span = (prefix + length + 3U) & ~(size_t)3U;
        if (span <= sizeof(s_arm_rtt_scratch) && span <= capacity - start) {
            const probex_status_t status = arm_rtt_memory(hz, ap, buffer + start, span / 4U,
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
            status = arm_rtt_memory(hz, ap, address, (unsigned)count / 4U, write, read);
        } else if (write) {
            status = arm_dap_rtt_write_edge(address, write, (unsigned)count);
        } else {
            uint8_t *const word = s_arm_rtt_scratch;
            status = arm_rtt_memory(hz, ap, address & ~3U, 1U, NULL, word);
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

static probex_status_t arm_rtt_descriptor(uint32_t hz, uint8_t ap, uint32_t control, unsigned channel, bool down,
                                         uint8_t header[ARM_RTT_HEADER_SIZE], uint8_t descriptor[ARM_RTT_DESCRIPTOR_SIZE], uint32_t *address)
{
    probex_status_t status = arm_rtt_memory(hz, ap, control, ARM_RTT_HEADER_SIZE / 4U, NULL, s_arm_rtt_scratch);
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
    status = arm_rtt_memory(hz, ap, *address, ARM_RTT_DESCRIPTOR_SIZE / 4U, NULL, s_arm_rtt_scratch);
    if (status == PROBER_STATUS_OK)
        memcpy(descriptor, s_arm_rtt_scratch, ARM_RTT_DESCRIPTOR_SIZE);
    return status;
}

probex_status_t tunnel_arm_rtt_handle(const probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = ARM_OP_RTT;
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
    if ((flags & 0x70U) || !limit || limit > ARM_DAP_MEMORY_MAX_WORDS * 4U ||
        (control & 3U) || control > UINT32_MAX - (ARM_RTT_HEADER_SIZE + 2U * ARM_RTT_MAX_CHANNELS * ARM_RTT_DESCRIPTOR_SIZE - 1U))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (request->body_length != ARM_RTT_REQUEST_SIZE + (down ? limit : 0U))
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    if (ARM_RTT_REPLY_SIZE + (down ? 0U : limit) > tunnel_response_limit(session))
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
#if defined(PROBEX_ENABLE_ARM_PACED_RTT) && PROBEX_ENABLE_ARM
    const bool paced = arm_paced_active();
    if (paced) {
        if (down || !arm_paced_rtt_available(hz, ap))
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

    uint8_t header[ARM_RTT_HEADER_SIZE], desc[ARM_RTT_DESCRIPTOR_SIZE];
    uint32_t descriptor_address;
    status = arm_rtt_descriptor(hz, ap, control, channel, down, header, desc, &descriptor_address);
    if (status != PROBER_STATUS_OK)
        goto done;
    const uint32_t buffer = probex_load_le32(desc + 4U);
    const uint32_t capacity = probex_load_le32(desc + 8U);
    const uint32_t write_offset = probex_load_le32(desc + 12U);
    const uint32_t read_offset = probex_load_le32(desc + 16U);
    const uint64_t control_end = (uint64_t)control + ARM_RTT_HEADER_SIZE +
        ARM_RTT_DESCRIPTOR_SIZE * (probex_load_le32(header + 16U) + probex_load_le32(header + 20U));
    if (!buffer || capacity < 2U || buffer > UINT32_MAX - (capacity - 1U) ||
        write_offset >= capacity || read_offset >= capacity ||
        ((uint64_t)buffer < control_end && (uint64_t)buffer + capacity > control)) {
        status = PROBER_STATUS_INVALID_STATE;
        goto done;
    }

    const uint32_t used = write_offset >= read_offset ? write_offset - read_offset : capacity - read_offset + write_offset;
    const uint32_t count = MIN(limit, down ? capacity - used - 1U : used);
    const uint32_t offset = down ? write_offset : read_offset;
    const uint32_t first = MIN(count, capacity - offset);
    const uint32_t next = first == capacity - offset ? count - first : offset + first;
    if (count) {
        const uint8_t *write = down ? p + ARM_RTT_REQUEST_SIZE : NULL;
        uint8_t *read = down ? NULL : reply->body + ARM_RTT_REPLY_SIZE;
        status = arm_rtt_bytes(hz, ap, buffer, capacity, offset, first, write, read);
        if (status == PROBER_STATUS_OK && first < count)
            status = arm_rtt_bytes(hz, ap, buffer, capacity, 0U, count - first,
                                   write ? write + first : NULL, read ? read + first : NULL);
        if (status != PROBER_STATUS_OK)
            goto done;

        uint8_t current_header[ARM_RTT_HEADER_SIZE], current[ARM_RTT_DESCRIPTOR_SIZE];
        uint32_t current_address;
        status = arm_rtt_descriptor(hz, ap, control, channel, down, current_header, current, &current_address);
        if (status != PROBER_STATUS_OK)
            goto done;
        const unsigned owned = down ? 12U : 16U;
        const unsigned peer = down ? 16U : 12U;
        if (current_address != descriptor_address || memcmp(header, current_header, sizeof(header)) ||
            memcmp(desc, current, 12U) || memcmp(desc + 20U, current + 20U, 4U) ||
            probex_load_le32(current + owned) != offset || probex_load_le32(current + peer) >= capacity) {
            status = PROBER_STATUS_INVALID_STATE;
            goto done;
        }
        uint8_t position[4];
        probex_store_le32(position, next);
        /* Publish only after the payload and descriptor have been checked. */
        status = arm_rtt_memory(hz, ap, descriptor_address + owned, 1U, position, NULL);
        if (status != PROBER_STATUS_OK)
            goto done;
    }
    reply_status(reply, opcode, PROBER_STATUS_OK);
    probex_store_le16(reply->body, (uint16_t)count);
    probex_store_le16(reply->body + 2U, 0U);
    probex_store_le32(reply->body + 4U, down ? read_offset : write_offset);
    probex_store_le32(reply->body + 8U, next);
    reply->body_length = (uint16_t)(ARM_RTT_REPLY_SIZE + (down ? 0U : count));
done:
    if (!paced)
        arm_dap_close_batch();
    return status == PROBER_STATUS_OK ? status : reply_status(reply, opcode, status);
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_ARM */
