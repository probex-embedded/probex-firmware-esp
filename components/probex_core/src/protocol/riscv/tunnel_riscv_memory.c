/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_riscv_internal.h"

#if PROBEX_ENABLE_RISCV

PROBER_DEBUG_RAMFUNC
static probex_status_t parse_readv(const tunnel_frame_t *request, riscv_stop_walk_t *plan)
{
    const uint8_t op = request->opcode;
    const bool indirect = op == RISCV_DEBUG_OP_DM_WALK;
    if (request->body_length < 5U) {
        return PROBER_STATUS_LENGTH_MISMATCH;
    }
    const uint8_t count = request->body[0];
    if ((!count && !indirect) || count > RISCV_DEBUG_READV_MAX_SPANS) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    const unsigned root_end = 5U + 5U * count;
    if (indirect) {
        if (request->body_length < root_end + 4U) {
            return PROBER_STATUS_LENGTH_MISMATCH;
        }
        const uint8_t *cursor = request->body + root_end;
        plan->walk.budget = probex_load_le16(cursor);
        plan->walk.range_count = cursor[2];
        plan->walk.path_count = cursor[3];
        if (plan->walk.range_count > 4U || !plan->walk.path_count || plan->walk.path_count > 64U) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        if (request->body_length != root_end + 4U + 8U * plan->walk.range_count + 20U * plan->walk.path_count) {
            return PROBER_STATUS_LENGTH_MISMATCH;
        }
        cursor += 4U;
        for (unsigned i = 0; i < plan->walk.range_count; ++i, cursor += 8U) {
            plan->walk.start[i] = probex_load_le32(cursor);
            plan->walk.length[i] = probex_load_le32(cursor + 4U);
        }
        for (unsigned i = 0; i < plan->walk.path_count; ++i, cursor += 20U) {
            riscv_walk_path_t *path = &plan->walk.paths[i];
            path->source = probex_load_le16(cursor);
            path->depth = cursor[2];
            path->width = cursor[3];
            path->literal = probex_load_le32(cursor + 4U);
            for (unsigned j = 0; j < 3U; ++j) {
                path->offsets[j] = probex_load_le32(cursor + 8U + 4U * j);
            }
        }
    } else if (request->body_length != root_end) {
        return PROBER_STATUS_LENGTH_MISMATCH;
    }
    plan->count = count;
    for (unsigned i = 0; i < count; ++i) {
        plan->spans[i].address = probex_load_le32(request->body + 5U + i * 5U);
        plan->spans[i].words = request->body[9U + i * 5U];
    }
    plan->gprs = probex_load_le32(request->body + 1U);
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t trv_handle_stop_snapshot(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    const uint8_t op = request->opcode;
    const bool fused = op == RISCV_DEBUG_OP_WAIT_STOP_SNAPSHOT;
    const unsigned prefix = fused ? 11U : 0U;
    const uint8_t *body = request->body + (unsigned)fused;
    if (request->body_length < 2U + fused || request->body_length < 2U + fused + 8U * body[1]) {
        return trv_reply_status(reply, op, PROBER_STATUS_LENGTH_MISMATCH);
    }
    riscv_stop_wait_t wait = { .limit = fused ? request->body[0] : 0U };
    const unsigned count = body[1];
    if (count > RISCV_STOP_MAX_RANGES) {
        return trv_reply_status(reply, op, PROBER_STATUS_INVALID_ARGUMENT);
    }
    riscv_stop_range_t ranges[RISCV_STOP_MAX_RANGES];
    for (unsigned i = 0; i < count; ++i) {
        ranges[i].start = probex_load_le32(body + 2U + i * 8U);
        ranges[i].end = probex_load_le32(body + 6U + i * 8U);
    }
    riscv_stop_snapshot_t result;
    const uint8_t depth = body[0];
    if (prefix + 34U + 8U * depth > response_limit) {
        return trv_reply_status(reply, op, PROBER_STATUS_OVERFLOW);
    }
    const unsigned fixed = 2U + 8U * count;
    const unsigned extra = request->body_length - (unsigned)fused - fixed;
    riscv_stop_walk_t plan;
    if (extra) {
        const uint8_t *guard = body + fixed;
        if (extra < 33U || !guard[0] || guard[0] > depth || guard[0] > RISCV_STOP_MAX_PAIRS) {
            return trv_reply_status(reply, op, PROBER_STATUS_INVALID_ARGUMENT);
        }
        const unsigned guard_size = 33U + 8U * guard[0];
        if (guard_size > extra) {
            return trv_reply_status(reply, op, PROBER_STATUS_LENGTH_MISMATCH);
        }
        plan.expected.count = guard[0];
        for (unsigned i = 0; i < 8U; ++i) {
            plan.expected.regs[i] = probex_load_le32(guard + 1U + 4U * i);
        }
        memcpy(plan.expected.pairs, guard + 33U, 8U * guard[0]);
        const unsigned offset = prefix + 34U + 8U * guard[0];
        plan.out = reply->body + offset;
        plan.capacity = response_limit - offset;
        tunnel_frame_t nested = *request;
        nested.body = guard + guard_size;
        nested.body_length = (uint16_t)(extra - guard_size);
        nested.opcode = RISCV_DEBUG_OP_DM_WALK;
        probex_status_t valid = parse_readv(&nested, &plan);
        if (valid != PROBER_STATUS_OK) {
            return trv_reply_status(reply, op, valid);
        }
    }
    riscv_dtm_packed_scope_begin(true);
    probex_status_t status = riscv_debug_stop_snapshot(ranges, count, depth, &result, fused ? &wait : NULL,
                                                        extra ? &plan : NULL);
    riscv_dtm_packed_scope_end();
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, op, status);
    }
    reply->opcode = op;
    reply->status = status;
    reply->body_length = (uint16_t)prefix;
    if (fused) {
        probex_store_le32(reply->body, wait.hart.hart_index);
        probex_store_le32(reply->body + 4U, wait.hart.dmstatus);
        reply->body[8] = wait.hart.flags;
        reply->body[9] = wait.polls;
        reply->body[10] = (uint8_t)wait.capture;
        if (!wait.captured) {
            return status;
        }
    }
    uint8_t *out = reply->body + prefix;
    out[0] = (uint8_t)((result.regs[6] >> 6U) & 7U);
    out[1] = result.count;
    for (unsigned i = 0; i < 8U; ++i) {
        probex_store_le32(out + 2U + 4U * i, result.regs[i]);
    }
    memcpy(out + 34U, result.pairs, 8U * result.count);
    reply->body_length = (uint16_t)(prefix + 34U + 8U * result.count + (extra ? plan.written : 0U));
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t trv_handle_readv(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    const uint8_t op = request->opcode;
    riscv_stop_walk_t plan;
    probex_status_t valid = parse_readv(request, &plan);
    if (valid != PROBER_STATUS_OK) {
        return trv_reply_status(reply, op, valid);
    }
    size_t written = 0;
    riscv_dtm_packed_scope_begin(true);
    probex_status_t status = riscv_debug_readv(plan.gprs, plan.spans, plan.count,
                                               op == RISCV_DEBUG_OP_DM_WALK ? &plan.walk : NULL,
                                               reply->body, response_limit, &written);
    riscv_dtm_packed_scope_end();
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, op, status);
    }
    reply->opcode = op;
    reply->status = status;
    reply->body_length = (uint16_t)written;
    return status;
}

#define FILL_BATCH_ITEMS 32U

#ifndef PROBEX_CDC_HOTPATH_ILM
PROBER_DEBUG_COLD_RAMFUNC
#endif
probex_status_t trv_handle_fill_memory(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint64_t address;
    uint32_t count;
    uint32_t completed = 0U;
    uint8_t flags;
    uint8_t width;

    if (request->body_length < RISCV_DEBUG_FILL_HEADER_SIZE) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_FILL_MEMORY, PROBER_STATUS_LENGTH_MISMATCH);
    }
    flags = request->body[0];
    width = request->body[1];
    count = probex_load_le32(&request->body[3]);
    address = probex_load_le64(&request->body[7]);
    if (((flags & ~RISCV_DEBUG_MEMORY_FLAGS_MASK) != 0U) || (request->body[2] != 0U) || !valid_memory_width(width) || (count == 0U) ||
        (count > RISCV_DEBUG_MEMORY_FILL_MAX_COUNT) || memory_range_overflows(address, width, count)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_FILL_MEMORY, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (request->body_length != (uint16_t)(RISCV_DEBUG_FILL_HEADER_SIZE + width)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_FILL_MEMORY, PROBER_STATUS_LENGTH_MISMATCH);
    }

    reply->opcode = RISCV_DEBUG_OP_FILL_MEMORY;
    reply->body_length = 4U;
    const uint8_t *pattern = request->body + RISCV_DEBUG_FILL_HEADER_SIZE;
    const bool physical = (flags & RISCV_DEBUG_MEMORY_FLAG_PHYSICAL) != 0U;
    /* Share the SBA setup across a batch, but confirm each item before issuing
     * the next one. A single end-of-burst status cannot locate a failed store. */
    bool checked = !debug_transport_is_direct_dmi(debug_transport_get_status().type);
    uint32_t batch = checked ? MIN(count, FILL_BATCH_ITEMS) : 1U;
    batch = MIN(batch, sizeof(g_tunnel_workspace.memory) / width);
    for (uint32_t i = 0U; i < batch; ++i) {
        memcpy(g_tunnel_workspace.memory + i * width, pattern, width);
    }
    probex_status_t status = PROBER_STATUS_OK;
    while (completed < count) {
        if (probex_transport_protocol_reset_pending()) {
            status = PROBER_STATUS_CANCELLED;
            break;
        }
        const uint64_t next = address + (uint64_t)completed * width;
        const uint32_t items = MIN(batch, count - completed);
        if (checked) {
            size_t committed = 0U;
            status = riscv_debug_write_memory_sba_checked(next, width, g_tunnel_workspace.memory, items * width,
                                                         &committed);
            if (!physical && status == PROBER_STATUS_UNAVAILABLE && committed == 0U) {
                checked = false;
                batch = 1U;
                continue;
            }
            if (committed > items * width || committed % width != 0U ||
                (status == PROBER_STATUS_OK && committed != items * width)) {
                status = PROBER_STATUS_INTERNAL_FAULT;
                break;
            }
            completed += (uint32_t)(committed / width);
        } else {
            status = physical ? riscv_debug_write_memory_sba(next, width, pattern, width) :
                                riscv_debug_write_memory(next, width, pattern, width);
            if (status == PROBER_STATUS_OK) {
                ++completed;
            }
        }
        if (status != PROBER_STATUS_OK || completed == count) {
            break;
        }
        if (batch == 1U && completed % FILL_BATCH_ITEMS != 0U) {
            continue;
        }
        probex_watchdog_progress();
        probex_transport_poll_during_transfer();
#ifndef PROBEX_DUAL_TRANSPORT
        cdc_uart_bridge_poll(NULL);
#endif
    }
    probex_store_le32(reply->body, completed);
    reply->status = (uint8_t)status;
    return status;
}

static probex_status_t validate_memory_write_batch(const tunnel_frame_t *request, uint16_t count)
{
    size_t offset = RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE;

    for (uint16_t index = 0U; index < count; ++index) {
        uint8_t width;
        uint64_t address;

        if (offset + 1U + RISCV_DEBUG_MEMORY_BATCH_ADDRESS_SIZE > request->body_length) {
            return PROBER_STATUS_LENGTH_MISMATCH;
        }
        width = request->body[offset];
        address = probex_load_le64(&request->body[offset + 1U]);
        if (!valid_memory_width(width) || !riscv_debug_aligned64(address, width) || memory_range_overflows(address, width, 1U)) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        offset += 1U + RISCV_DEBUG_MEMORY_BATCH_ADDRESS_SIZE + width;
        if (offset > request->body_length) {
            return PROBER_STATUS_LENGTH_MISMATCH;
        }
    }
    return (offset == request->body_length) ? PROBER_STATUS_OK : PROBER_STATUS_LENGTH_MISMATCH;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t trv_handle_write_memory_batch(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    size_t offset = RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE;
    uint16_t count;
    uint16_t completed = 0U;
    probex_status_t status;
    bool physical;

    if (request->body_length < RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if ((request->body[0] & ~RISCV_DEBUG_MEMORY_FLAGS_MASK) != 0U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
    }
    physical = (request->body[0] & RISCV_DEBUG_MEMORY_FLAG_PHYSICAL) != 0U;
    count = probex_load_le16(&request->body[1]);
    if ((count == 0U) || (count > ((PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE) / RISCV_DEBUG_MEMORY_BATCH_MIN_WRITE_ITEM))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
    }
    status = validate_memory_write_batch(request, count);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_BATCH, status);
    }

    reply->opcode = RISCV_DEBUG_OP_WRITE_MEMORY_BATCH;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], 0U);
    reply->body_length = RISCV_DEBUG_MEMORY_BATCH_REPLY_SIZE;
    while (completed < count) {
        uint8_t width = request->body[offset];
        uint64_t address = probex_load_le64(&request->body[offset + 1U]);
        const uint8_t *data = &request->body[offset + 1U + RISCV_DEBUG_MEMORY_BATCH_ADDRESS_SIZE];
        uint16_t run_count = 1U;
        size_t run_length = width;
        size_t run_offset = offset + 1U + RISCV_DEBUG_MEMORY_BATCH_ADDRESS_SIZE + width;

        if (physical) {
            memcpy(g_tunnel_workspace.memory, data, width);
            while ((completed + run_count) < count) {
                uint8_t next_width = request->body[run_offset];
                uint64_t next_address = probex_load_le64(&request->body[run_offset + 1U]);
                if ((next_width != width) || (address > UINT64_MAX - run_length) || (next_address != address + run_length) ||
                    (run_length + next_width > sizeof(g_tunnel_workspace.memory))) {
                    break;
                }
                memcpy(&g_tunnel_workspace.memory[run_length], &request->body[run_offset + 1U + RISCV_DEBUG_MEMORY_BATCH_ADDRESS_SIZE], next_width);
                run_length += next_width;
                run_offset += 1U + RISCV_DEBUG_MEMORY_BATCH_ADDRESS_SIZE + next_width;
                ++run_count;
            }
            data = g_tunnel_workspace.memory;
        }

        status = physical ? riscv_debug_write_memory_sba(address, width, data, run_length) : riscv_debug_write_memory(address, width, data, width);
        if (status != PROBER_STATUS_OK) {
            reply->status = (uint8_t)status;
            return status;
        }
        offset = run_offset;
        completed = (uint16_t)(completed + run_count);
        probex_store_le16(&reply->body[0], completed);
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t trv_handle_read_memory_batch(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    size_t request_offset = RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE;
    size_t reply_offset = RISCV_DEBUG_MEMORY_BATCH_REPLY_SIZE;
    uint16_t count;
    uint16_t completed = 0U;
    bool physical;

    if (request->body_length < RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if ((request->body[0] & ~RISCV_DEBUG_MEMORY_FLAGS_MASK) != 0U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
    }
    physical = (request->body[0] & RISCV_DEBUG_MEMORY_FLAG_PHYSICAL) != 0U;
    count = probex_load_le16(&request->body[1]);
    if ((count == 0U) || (count > ((PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE) / RISCV_DEBUG_MEMORY_BATCH_READ_ITEM_SIZE))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (request->body_length != (uint16_t)(RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE + ((size_t)count * RISCV_DEBUG_MEMORY_BATCH_READ_ITEM_SIZE))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
    }
    for (uint16_t index = 0U; index < count; ++index) {
        uint8_t width = request->body[request_offset];
        uint64_t address = probex_load_le64(&request->body[request_offset + 1U]);

        if (!valid_memory_width(width) || !riscv_debug_aligned64(address, width) || memory_range_overflows(address, width, 1U)) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
        }
        reply_offset += width;
        if (reply_offset > PROBER_MAX_WIRE_PAYLOAD) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
        }
        request_offset += RISCV_DEBUG_MEMORY_BATCH_READ_ITEM_SIZE;
    }

    if (reply_offset > response_limit) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }
    reply->opcode = RISCV_DEBUG_OP_READ_MEMORY_BATCH;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], 0U);
    reply->body_length = RISCV_DEBUG_MEMORY_BATCH_REPLY_SIZE;
    request_offset = RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE;
    reply_offset = RISCV_DEBUG_MEMORY_BATCH_REPLY_SIZE;
    while (completed < count) {
        uint8_t width = request->body[request_offset];
        uint64_t address = probex_load_le64(&request->body[request_offset + 1U]);
        uint16_t run_count = 1U;
        size_t run_length = width;
        size_t run_offset = request_offset + RISCV_DEBUG_MEMORY_BATCH_READ_ITEM_SIZE;
        uint8_t *data = &reply->body[reply_offset];
        probex_status_t status;

        if (physical) {
            while ((completed + run_count) < count) {
                uint8_t next_width = request->body[run_offset];
                uint64_t next_address = probex_load_le64(&request->body[run_offset + 1U]);
                if ((next_width != width) || (address > UINT64_MAX - run_length) || (next_address != address + run_length) ||
                    (run_length + next_width > sizeof(g_tunnel_workspace.memory))) {
                    break;
                }
                run_length += next_width;
                run_offset += RISCV_DEBUG_MEMORY_BATCH_READ_ITEM_SIZE;
                ++run_count;
            }
            if (run_count > 1U) {
                data = g_tunnel_workspace.memory;
            }
        }

        status = physical ? riscv_debug_read_memory_sba(address, width, data, run_length) : riscv_debug_read_memory(address, width, data, width);
        if (status != PROBER_STATUS_OK) {
            reply->status = (uint8_t)status;
            return status;
        }
        if (run_count > 1U) {
            size_t copied = 0U;
            size_t item_offset = request_offset;
            for (uint16_t item = 0U; item < run_count; ++item) {
                uint8_t item_width = request->body[item_offset];
                memcpy(&reply->body[reply_offset + copied], &g_tunnel_workspace.memory[copied], item_width);
                copied += item_width;
                item_offset += RISCV_DEBUG_MEMORY_BATCH_READ_ITEM_SIZE;
            }
        }
        request_offset = run_offset;
        reply_offset += run_length;
        completed = (uint16_t)(completed + run_count);
        probex_store_le16(&reply->body[0], completed);
        reply->body_length = (uint16_t)reply_offset;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t ring_sba_read(uint64_t address, uint8_t *data, size_t length)
{
    size_t head;
    size_t body;
    size_t tail;
    probex_status_t status;

    if (length == 0U) {
        return PROBER_STATUS_OK;
    }
    head = (size_t)((4U - (uint32_t)(address & 3U)) & 3U);
    if (head > length) {
        head = length;
    }
    body = (length - head) & ~(size_t)3U;
    tail = length - head - body;
    if (head != 0U) {
        status = riscv_debug_read_memory_sba(address, 1U, data, head);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    if (body != 0U) {
        status = riscv_debug_read_memory_sba(address + head, 4U, g_tunnel_workspace.memory, body);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        memcpy(&data[head], g_tunnel_workspace.memory, body);
    }
    if (tail != 0U) {
        status = riscv_debug_read_memory_sba(address + head + body, 1U, &data[head + body], tail);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return PROBER_STATUS_OK;
}

static probex_status_t rtt_ring_sba_read(uint64_t buffer, uint32_t capacity, uint32_t offset, uint8_t *data, size_t length)
{
    if (((buffer | capacity) & 3U) != 0U || ((offset | length) & 3U) == 0U) {
        return ring_sba_read(buffer + offset, data, length);
    }
    const uint32_t start = offset & ~3U;
    const size_t prefix = offset - start;
    const size_t span = (prefix + length + 3U) & ~(size_t)3U;
    if (span > capacity - start || span > sizeof(g_tunnel_workspace.memory)) {
        return ring_sba_read(buffer + offset, data, length);
    }
    /* RTT buffers are RAM. Limit the aligned read of each wrapped segment
     * to the descriptor's ring, then return only the bytes requested. */
    const probex_status_t status = riscv_debug_read_ram_sba32(buffer + start, g_tunnel_workspace.memory, span);
    if (status == PROBER_STATUS_OK) {
        memcpy(data, g_tunnel_workspace.memory + prefix, length);
    }
    return status;
}

/* Keep one RTT ring segment on the accelerated SBA path.  A wrapped read is
 * deliberately represented as two independent segments: each segment can
 * therefore use the backend's burst descriptor chain without reading past
 * the ring boundary. */
static probex_status_t rtt_ring_sba_read_segment(uint64_t buffer, uint32_t capacity, uint32_t offset,
                                                uint8_t *data, size_t length)
{
    if (length == 0U) {
        return PROBER_STATUS_OK;
    }
    if ((((buffer + offset) | length) & 3U) == 0U) {
        return riscv_debug_read_ram_sba32(buffer + offset, data, length);
    }
    return rtt_ring_sba_read(buffer, capacity, offset, data, length);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t ring_sba_write(uint64_t address, const uint8_t *data, size_t length)
{
    size_t head;
    size_t body;
    size_t tail;
    probex_status_t status;

    if (length == 0U) {
        return PROBER_STATUS_OK;
    }
    head = (size_t)((4U - (uint32_t)(address & 3U)) & 3U);
    if (head > length) {
        head = length;
    }
    body = (length - head) & ~(size_t)3U;
    tail = length - head - body;
    if (head != 0U) {
        status = riscv_debug_write_memory_sba(address, 1U, data, head);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    if (body != 0U) {
        memcpy(g_tunnel_workspace.memory, &data[head], body);
        status = riscv_debug_write_memory_sba(address + head, 4U, g_tunnel_workspace.memory, body);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    if (tail != 0U) {
        status = riscv_debug_write_memory_sba(address + head + body, 1U, &data[head + body], tail);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return PROBER_STATUS_OK;
}

static probex_status_t rtt_ring_sba_write_segment(uint64_t buffer, uint32_t offset, const uint8_t *data, size_t length)
{
    if (length == 0U) {
        return PROBER_STATUS_OK;
    }
    if ((((buffer + offset) | length) & 3U) == 0U) {
        return riscv_debug_write_memory_sba(buffer + offset, 4U, data, length);
    }
    return ring_sba_write(buffer + offset, data, length);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t ring_read_offsets(uint64_t producer_address, uint64_t consumer_address, uint32_t *producer, uint32_t *consumer)
{
    uint8_t offsets[8] __attribute__((aligned(4)));
    probex_status_t status;

    if (consumer_address == producer_address + 4U) {
        status = riscv_debug_read_memory_sba(producer_address, 4U, offsets, sizeof(offsets));
        if (status == PROBER_STATUS_OK) {
            *producer = probex_load_le32(offsets);
            *consumer = probex_load_le32(&offsets[4]);
        }
        return status;
    }
    status = riscv_debug_read_memory_sba(producer_address, 4U, offsets, 4U);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = riscv_debug_read_memory_sba(consumer_address, 4U, &offsets[4], 4U);
    if (status == PROBER_STATUS_OK) {
        *producer = probex_load_le32(offsets);
        *consumer = probex_load_le32(&offsets[4]);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t validate_memory_ring_request(const tunnel_frame_t *request, bool read, uint16_t *limit, uint32_t *capacity, uint64_t *buffer_address,
                                                    uint64_t *producer_address, uint64_t *consumer_address)
{
    size_t expected;

    if (request->body_length < RISCV_DEBUG_MEMORY_RING_HEADER_SIZE) {
        return PROBER_STATUS_LENGTH_MISMATCH;
    }
    if (request->body[0] != 0U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    *limit = probex_load_le16(&request->body[1]);
    *capacity = probex_load_le32(&request->body[3]);
    *buffer_address = probex_load_le64(&request->body[7]);
    *producer_address = probex_load_le64(&request->body[15]);
    *consumer_address = probex_load_le64(&request->body[23]);
    if ((*limit == 0U) || (*capacity < 2U) || ((*producer_address & 3U) != 0U) || ((*consumer_address & 3U) != 0U) || (*producer_address > UINT64_MAX - 4U) ||
        (*consumer_address > UINT64_MAX - 4U) || (*buffer_address > UINT64_MAX - *capacity)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (read) {
        if ((*limit > RISCV_DEBUG_MEMORY_RING_MAX_READ) || (request->body_length != RISCV_DEBUG_MEMORY_RING_HEADER_SIZE)) {
            return (*limit > RISCV_DEBUG_MEMORY_RING_MAX_READ) ? PROBER_STATUS_INVALID_ARGUMENT : PROBER_STATUS_LENGTH_MISMATCH;
        }
        return PROBER_STATUS_OK;
    }
    expected = RISCV_DEBUG_MEMORY_RING_HEADER_SIZE + (size_t)*limit;
    if (*limit > RISCV_DEBUG_MEMORY_RING_MAX_WRITE) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    return (request->body_length == expected) ? PROBER_STATUS_OK : PROBER_STATUS_LENGTH_MISMATCH;
}

enum {
    RTT_HEADER_SIZE = 24U,
    RTT_DESCRIPTOR_SIZE = 24U,
    RTT_WRITE_OFFSET = 12U,
    RTT_READ_OFFSET = 16U,
    RTT_FLAGS = 20U,
};

typedef struct {
    _Alignas(4) uint8_t header[RTT_HEADER_SIZE];
    uint8_t descriptor[RTT_DESCRIPTOR_SIZE];
} rtt_layout_t;

static probex_status_t read_rtt_layout(uint64_t control, uint8_t channel, bool down,
                                      rtt_layout_t *layout, uint64_t *descriptor_address)
{
    const probex_status_t status = riscv_debug_read_rtt_metadata(control, layout->header, RTT_HEADER_SIZE);
    if (status != PROBER_STATUS_OK)
        return status;
    const uint32_t up = probex_load_le32(layout->header + 16U);
    const uint32_t down_count = probex_load_le32(layout->header + 20U);
    if (memcmp(layout->header, "SEGGER RTT", 10U) != 0 || up > 16U || down_count > 16U ||
        channel >= (down ? down_count : up))
        return PROBER_STATUS_INVALID_STATE;

    *descriptor_address = control + RTT_HEADER_SIZE + RTT_DESCRIPTOR_SIZE * (channel + (down ? up : 0U));
    return riscv_debug_read_rtt_metadata(*descriptor_address, layout->descriptor, RTT_DESCRIPTOR_SIZE);
}

/* Recheck the live layout before committing a host-owned cursor. The
 * target-owned cursor may advance while a transfer is in flight. */
static probex_status_t verify_rtt_layout(uint64_t control, uint8_t channel, bool down,
                                        const rtt_layout_t *before, uint64_t descriptor, uint32_t capacity)
{
    rtt_layout_t current;
    uint64_t current_address;
    const probex_status_t status = read_rtt_layout(control, channel, down, &current, &current_address);
    if (status != PROBER_STATUS_OK)
        return status;
    const unsigned owner = down ? RTT_WRITE_OFFSET : RTT_READ_OFFSET;
    const unsigned peer = down ? RTT_READ_OFFSET : RTT_WRITE_OFFSET;
    if (current_address != descriptor || memcmp(before->header, current.header, RTT_HEADER_SIZE) != 0 ||
        memcmp(before->descriptor, current.descriptor, RTT_WRITE_OFFSET) != 0 ||
        probex_load_le32(before->descriptor + RTT_FLAGS) != probex_load_le32(current.descriptor + RTT_FLAGS) ||
        probex_load_le32(before->descriptor + owner) != probex_load_le32(current.descriptor + owner) ||
        probex_load_le32(current.descriptor + peer) >= capacity)
        return PROBER_STATUS_INVALID_STATE;
    return PROBER_STATUS_OK;
}

/* Keep layout and request handling in flash to leave ILM for the SBA wire routines. */
probex_status_t trv_handle_rtt_transfer(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    const uint8_t *body = request->body;
    const uint8_t opcode = request->opcode;
    const bool down = opcode == RISCV_DEBUG_OP_RTT_WRITE_DOWN_SBA;
    const unsigned header_size = 27U;
    if (request->body_length < header_size) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t channel = body[0];
    const uint16_t limit = probex_load_le16(body + 1U);
    const uint32_t cpu_buffer = probex_load_le32(body + 3U);
    const uint64_t control = probex_load_le64(body + 7U);
    const uint64_t buffer = probex_load_le64(body + 15U);
    if (request->body_length != header_size + (down ? limit : 0U)) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if (channel >= 16U || limit == 0U || limit > (down ? RISCV_DEBUG_MEMORY_RING_MAX_WRITE : RISCV_DEBUG_MEMORY_RING_MAX_READ) ||
        (control & 3U) != 0U || control > UINT64_MAX - (RTT_HEADER_SIZE + 32U * RTT_DESCRIPTOR_SIZE)) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (RISCV_DEBUG_MEMORY_RING_REPLY_SIZE + (down ? 0U : limit) > response_limit) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }

    const debug_transport_status_t transport = debug_transport_get_status();
    if (!down || limit <= 256U || (channel == 0U && transport.type == DEBUG_TRANSPORT_CJTAG_GPIO))
        riscv_dtm_packed_scope_begin(true);

    rtt_layout_t layout;
    uint64_t descriptor;
    probex_status_t status = read_rtt_layout(control, channel, down, &layout, &descriptor);
    if (status != PROBER_STATUS_OK)
        return trv_reply_status(reply, opcode, status);

    const uint32_t capacity = probex_load_le32(layout.descriptor + 8U);
    const uint32_t producer = probex_load_le32(layout.descriptor + RTT_WRITE_OFFSET);
    const uint32_t consumer = probex_load_le32(layout.descriptor + RTT_READ_OFFSET);
    const uint64_t control_end = control + RTT_HEADER_SIZE +
        RTT_DESCRIPTOR_SIZE * (probex_load_le32(layout.header + 16U) + probex_load_le32(layout.header + 20U));
    if (cpu_buffer == 0U || probex_load_le32(layout.descriptor + 4U) != cpu_buffer ||
        capacity != probex_load_le32(body + 23U) || capacity < 2U ||
        producer >= capacity || consumer >= capacity || buffer > UINT64_MAX - capacity ||
        (down && (capacity - 1U > UINT32_MAX - cpu_buffer || (buffer < control_end && buffer + capacity > control)))) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_INVALID_STATE);
    }

    const uint32_t used = producer >= consumer ? producer - consumer : capacity - consumer + producer;
    const size_t available = down ? capacity - 1U - used : used;
    const size_t count = MIN(available, limit);
    const uint32_t offset = down ? producer : consumer;
    uint32_t next = offset;

    if (count != 0U) {
        const size_t first = MIN(count, capacity - offset);
        bool chain_transport = transport.type == DEBUG_TRANSPORT_JTAG_GPIO ||
                               (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO && transport.clock_hz > 1000000U);
#ifdef PROBEX_CJTAG_FRAME_SCAN
        chain_transport |= transport.type == DEBUG_TRANSPORT_CJTAG_GPIO;
#endif
        bool chain_span = first == count;
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
        if (down && transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
            (buffer & 3U) == 0U && (first & 3U) == 0U) {
            chain_span = true;
        }
#endif
        const bool chain_geometry = count >= 16U && chain_span &&
                                    (((buffer + offset) | count) & 3U) == 0U;
        const bool chained = chain_transport && chain_geometry &&
                             riscv_debug_rtt_chain_begin();
        if (down) {
            const uint8_t *data = body + header_size;
            if (chained) {
                memcpy(g_tunnel_workspace.memory, data, count);
                status = riscv_debug_rtt_chain_write(buffer + offset, g_tunnel_workspace.memory, first);
                if (status == PROBER_STATUS_OK && first < count) {
                    status = riscv_debug_rtt_chain_write(buffer, g_tunnel_workspace.memory + first, count - first);
                }
            } else {
                status = rtt_ring_sba_write_segment(buffer, offset, data, first);
                if (status == PROBER_STATUS_OK && first < count) {
                    status = rtt_ring_sba_write_segment(buffer, 0U, data + first, count - first);
                }
            }
        } else {
            uint8_t *data = reply->body + RISCV_DEBUG_MEMORY_RING_REPLY_SIZE;
            /* On non-EVK JTAG, retire the packed scope before a wrap so
             * each segment uses the checked SBA setup and response path. */
            if (first < count && transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
                transport.clock_hz == 30000000U && !probex_board_info()->evk_jtag_acceleration) {
                riscv_dtm_packed_scope_end();
            }
            status = rtt_ring_sba_read_segment(buffer, capacity, offset, data, first);
            if (status == PROBER_STATUS_OK && first < count) {
                status = rtt_ring_sba_read_segment(buffer, capacity, 0U, data + first, count - first);
            }
        }

        if (status == PROBER_STATUS_OK)
            status = verify_rtt_layout(control, channel, down, &layout, descriptor, capacity);
        if (status != PROBER_STATUS_OK)
            return trv_reply_status(reply, opcode, chained ? riscv_debug_rtt_chain_finish(status) : status);

        next = first == capacity - offset ? (uint32_t)(count - first) : offset + (uint32_t)first;
        uint8_t encoded_next[4] __attribute__((aligned(4)));
        probex_store_le32(encoded_next, next);
        status = riscv_debug_write_rtt_offset(descriptor + (down ? RTT_WRITE_OFFSET : RTT_READ_OFFSET), encoded_next);
        if (chained) {
            status = riscv_debug_rtt_chain_finish(status);
        }

        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, opcode, status);
        }
    }
    reply->opcode = opcode;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(reply->body, (uint16_t)count);
    probex_store_le32(reply->body + 2U, down ? consumer : producer);
    probex_store_le32(reply->body + 6U, next);
    reply->body_length = (uint16_t)(RISCV_DEBUG_MEMORY_RING_REPLY_SIZE + (down ? 0U : count));
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t trv_handle_memory_ring(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    uint64_t buffer_address;
    uint64_t producer_address;
    uint64_t consumer_address;
    uint32_t capacity;
    uint32_t producer;
    uint32_t consumer;
    uint32_t next;
    uint16_t limit;
    size_t count;
    size_t first;
    uint8_t opcode = request->opcode;
    bool read = opcode == RISCV_DEBUG_OP_MEMORY_RING_READ_SBA;
    probex_status_t status = validate_memory_ring_request(request, read, &limit, &capacity, &buffer_address, &producer_address, &consumer_address);

    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, opcode, status);
    }
    if (RISCV_DEBUG_MEMORY_RING_REPLY_SIZE + (read ? limit : 0U) > response_limit) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }
    status = ring_read_offsets(producer_address, consumer_address, &producer, &consumer);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, opcode, status);
    }
    if ((producer >= capacity) || (consumer >= capacity)) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_INVALID_STATE);
    }
    if (read) {
        count = (producer >= consumer) ? (size_t)(producer - consumer) : (size_t)(capacity - consumer + producer);
        if (count > limit) {
            count = limit;
        }
        first = count;
        if (first > (size_t)(capacity - consumer)) {
            first = capacity - consumer;
        }
        uint8_t *const payload = &reply->body[RISCV_DEBUG_MEMORY_RING_REPLY_SIZE];
        status = ring_sba_read(buffer_address + consumer, payload, first);
        if ((status == PROBER_STATUS_OK) && (first < count)) {
            status = ring_sba_read(buffer_address, payload + first, count - first);
        }
        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, opcode, status);
        }
        next = (uint32_t)(((size_t)consumer + count) % capacity);
        if (count != 0U) {
            uint8_t encoded_next[4] __attribute__((aligned(4)));

            probex_store_le32(encoded_next, next);
            status = riscv_debug_write_memory_sba(consumer_address, 4U, encoded_next, sizeof(encoded_next));
            if (status != PROBER_STATUS_OK) {
                return trv_reply_status(reply, opcode, status);
            }
        }
    } else {
        size_t used = (producer >= consumer) ? (size_t)(producer - consumer) : (size_t)(capacity - consumer + producer);
        size_t free_space = (size_t)capacity - 1U - used;

        count = free_space;
        if (count > limit) {
            count = limit;
        }
        first = count;
        if (first > (size_t)(capacity - producer)) {
            first = capacity - producer;
        }
        status = ring_sba_write(buffer_address + producer, &request->body[31], first);
        if ((status == PROBER_STATUS_OK) && (first < count)) {
            status = ring_sba_write(buffer_address, &request->body[31 + first], count - first);
        }
        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, opcode, status);
        }
        next = (uint32_t)(((size_t)producer + count) % capacity);
        if (count != 0U) {
            uint8_t encoded_next[4] __attribute__((aligned(4)));

            probex_store_le32(encoded_next, next);
            status = riscv_debug_write_memory_sba(producer_address, 4U, encoded_next, sizeof(encoded_next));
            if (status != PROBER_STATUS_OK) {
                return trv_reply_status(reply, opcode, status);
            }
        }
    }
    reply->opcode = opcode;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], (uint16_t)count);
    probex_store_le32(&reply->body[2], producer);
    probex_store_le32(&reply->body[6], next);
    reply->body_length = (uint16_t)(RISCV_DEBUG_MEMORY_RING_REPLY_SIZE + (read ? count : 0U));
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t validate_memory_wire_request(const tunnel_frame_t *request, bool read, size_t *data_length)
{
    uint32_t count;
    uint8_t width;

    if (request->body_length < 11U) {
        return PROBER_STATUS_LENGTH_MISMATCH;
    }
    width = request->body[0] & ~RISCV_DEBUG_MEMORY_EXACT_FLAG;
    if ((width != 1U) && (width != 2U) && (width != 4U) && (width != 8U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    count = probex_load_le16(&request->body[1]);
    if ((count == 0U) || (count > (RISCV_DEBUG_MAX_MEMORY_TRANSFER / width))) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    *data_length = (size_t)count * width;
    if (read) {
        return (request->body_length == 11U) ? PROBER_STATUS_OK : PROBER_STATUS_LENGTH_MISMATCH;
    }
    if (request->body_length != (uint16_t)(12U + *data_length)) {
        return PROBER_STATUS_LENGTH_MISMATCH;
    }
    return request->body[11] == 0U ? PROBER_STATUS_OK : PROBER_STATUS_INVALID_ARGUMENT;
}

PROBER_DEBUG_RAMFUNC
probex_status_t trv_handle_memory(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    size_t data_length;
    uint64_t address;
    uint8_t opcode = request->opcode;
    uint8_t width;
    bool exact = request->body_length >= 1U && (request->body[0] & RISCV_DEBUG_MEMORY_EXACT_FLAG) != 0U;
    bool read = (opcode == RISCV_DEBUG_OP_READ_MEMORY) || (opcode == RISCV_DEBUG_OP_READ_MEMORY_PROGBUF) || (opcode == RISCV_DEBUG_OP_READ_MEMORY_SBA) ||
                (opcode == RISCV_DEBUG_OP_READ_MEMORY_ABSTRACT);
    bool progbuf = (opcode == RISCV_DEBUG_OP_READ_MEMORY_PROGBUF) || (opcode == RISCV_DEBUG_OP_WRITE_MEMORY_PROGBUF);
    bool sba = (opcode == RISCV_DEBUG_OP_READ_MEMORY_SBA) || (opcode == RISCV_DEBUG_OP_WRITE_MEMORY_SBA);
    bool abstract = (opcode == RISCV_DEBUG_OP_READ_MEMORY_ABSTRACT) || (opcode == RISCV_DEBUG_OP_WRITE_MEMORY_ABSTRACT);
    probex_status_t status = validate_memory_wire_request(request, read, &data_length);

    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, opcode, status);
    }
    if (exact && (g_trv_periodic_stream.active || g_trv_periodic_block_stream.active || g_trv_periodic_region_stream.active)) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_BUSY);
    }
    uint16_t header = exact ? RISCV_DEBUG_MEMORY_EXACT_REPLY_SIZE : 0U;
    if (header > response_limit || (read && header + data_length > response_limit)) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }
    width = request->body[0] & ~RISCV_DEBUG_MEMORY_EXACT_FLAG;
    address = probex_load_le64(&request->body[3]);
    if (exact) {
        riscv_debug_memory_result_t result = { 0 };
        if (progbuf || abstract) {
            result.primary_status = PROBER_STATUS_UNAVAILABLE;
            result.stage = RISCV_DEBUG_MEMORY_STAGE_VALIDATE;
        } else {
            (void)riscv_debug_memory_exact_sba(address, width, read ? g_tunnel_workspace.memory : NULL, read ? NULL : &request->body[12], data_length, &result);
        }
        reply->opcode = opcode;
        const probex_status_t status = result.primary_status != PROBER_STATUS_OK ?
            (probex_status_t)result.primary_status : (probex_status_t)result.cleanup_status;
        reply->status = status;
        reply->body[0] = result.primary_status;
        reply->body[1] = result.flags;
        probex_store_le16(&reply->body[2], result.completed_items);
        reply->body[4] = result.stage;
        reply->body[5] = result.cleanup_status;
        size_t returned = read ? (size_t)result.completed_items * width : 0U;
        memcpy(&reply->body[header], g_tunnel_workspace.memory, returned);
        reply->body_length = (uint16_t)(header + returned);
        return status;
    }
    if (read) {
        uint8_t *data = g_tunnel_workspace.memory;
#ifdef PROBEX_JTAG_SBA_DIRECT_TX
        if (sba && width == 4U && ((uintptr_t)reply->body & 3U) == 0U) {
            const debug_transport_status_t transport = debug_transport_get_status();
            if (transport.type == DEBUG_TRANSPORT_JTAG_GPIO
#ifndef PROBEX_JTAG_SBA_WRITE_CONTINUATION
                && transport.clock_hz == 50000000U
#endif
                ) {
                data = reply->body;
            }
        }
#endif
        if (progbuf) {
            status = riscv_debug_read_memory_progbuf(address, width, data, data_length);
        } else if (abstract) {
            status = riscv_debug_read_memory_abstract(address, width, data, data_length);
#ifdef PROBEX_JTAG_FRAME_DMA
        } else if (sba && width == 4U && data_length <= 64U) {
            status = riscv_debug_packet_sba32(address, data, NULL, data_length);
#endif
        } else if (sba) {
            status = width == 4U ? riscv_debug_read_ram_sba32(address, data, data_length)
                                 : riscv_debug_read_memory_sba(address, width, data, data_length);
        } else {
            status = riscv_debug_read_memory(address, width, data, data_length);
        }
        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, opcode, status);
        }
        if (data != reply->body) {
            probex_memcpy(reply->body, data, data_length);
        }
        reply->opcode = opcode;
        reply->status = PROBER_STATUS_OK;
        reply->body_length = (uint16_t)data_length;
        return PROBER_STATUS_OK;
    }
    if (progbuf) {
        status = riscv_debug_write_memory_progbuf(address, width, &request->body[12], data_length);
    } else if (abstract) {
        status = riscv_debug_write_memory_abstract(address, width, &request->body[12], data_length);
#ifdef PROBEX_JTAG_FRAME_DMA
    } else if (sba && width == 4U && data_length <= 64U) {
        status = riscv_debug_packet_sba32(address, NULL, &request->body[12], data_length);
#endif
    } else if (sba) {
        status = riscv_debug_write_memory_sba(address, width, &request->body[12], data_length);
    } else {
        status = riscv_debug_write_memory(address, width, &request->body[12], data_length);
    }
    return trv_reply_status(reply, opcode, status);
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
