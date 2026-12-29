/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_riscv_internal.h"
#include "probex_memory.h"
#include "probex_stream.h"
#include "tunnel_control.h"

#if PROBEX_ENABLE_RISCV

#if defined(PROBEX_JTAG25_DIAGNOSTICS) && defined(PROBEX_JTAG_FRAME_DMA)
extern void probex_board_jtag_lab_write_boundary(bool entering);
#endif

memory_read_stream_t g_trv_read_stream;
memory_write_stream_t g_trv_write_stream;
periodic_memory_dump_stream_t g_trv_periodic_stream;
periodic_memory_block_dump_stream_t g_trv_periodic_block_stream;
periodic_memory_region_dump_stream_t g_trv_periodic_region_stream;
uint8_t g_trv_stream_abort_opcode;
uint8_t g_trv_stream_abort_status;
uint8_t g_trv_last_stream_opcode;
/* The foreground sampler can fill this frame while USB owns both TX slots. */
static tunnel_reply_t *s_sample_prefetched;
static uint32_t s_sample_prefetch_start;
static bool s_sample_overflow;

static PROBER_DEBUG_RAMFUNC bool paced_stream_active(void *ctx)
{
    (void)ctx;
    return tunnel_riscv_debug_paced_sample_active();
}

static PROBER_DEBUG_RAMFUNC bool paced_stream_frame_ready(void *ctx)
{
    (void)ctx;
    return tunnel_riscv_debug_stream_abort_pending() || tunnel_riscv_debug_stream_ready();
}

static PROBER_DEBUG_RAMFUNC probex_status_t paced_stream_take(void *ctx, struct probex_vendor_tx_slot *slot, tunnel_reply_t *reply)
{
    (void)ctx;
    (void)slot;
    return tunnel_riscv_debug_stream_continue(reply);
}

static PROBER_DEBUG_RAMFUNC void paced_stream_poll(bool wait)
{
    probex_board_info()->paced_stream->rt_source.poll(wait);
}

static uint32_t paced_stream_runway(void)
{
    return probex_board_info()->paced_stream->rt_source.runway_cycles();
}

static void paced_stream_abort(void *ctx, probex_status_t status)
{
    (void)ctx;
    tunnel_riscv_debug_abort_stream(status, 0U);
}

static void paced_stream_reset(void *ctx)
{
    paced_stream_abort(ctx, PROBER_STATUS_CANCELLED);
}

static PROBER_DEBUG_RAMFUNC bool paced_stream_cdc_out_hold(void *ctx)
{
    (void)ctx;
    const probex_paced_stream_t *const paced = probex_board_info()->paced_stream;
    return paced->cdc_out_hold != NULL && paced->cdc_out_hold();
}

static PROBER_DEBUG_RAMFUNC probex_stream_profile_t paced_stream_profile(void *ctx)
{
    (void)ctx;
    const probex_paced_stream_t *const paced = probex_board_info()->paced_stream;
    return paced->timer_preempt != NULL && paced->timer_preempt() ?
        PROBEX_STREAM_PROFILE_TIMER_PREEMPT : PROBEX_STREAM_PROFILE_COOPERATIVE;
}

static PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os"))) bool paced_stream_allows_request(const tunnel_frame_t *request)
{
    if (request->tunnel_id == PROBER_TUNNEL_CONTROL)
        return request->opcode != CONTROL_OP_CONFIGURE_DEBUG_TRANSPORT;
    return request->tunnel_id == PROBER_TUNNEL_RISCV_DEBUG && request->opcode == RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM;
}

static const probex_stream_ops_t s_paced_stream_ops = {
    .name = "RISC-V",
    .rt_source = {paced_stream_poll, paced_stream_runway},
    .tunnel = PROBER_TUNNEL_RISCV_DEBUG,
    .allows_request = paced_stream_allows_request,
    .is_active = paced_stream_active,
    .has_ready_frame = paced_stream_frame_ready,
    .take_ready_frame = paced_stream_take,
    .abort = paced_stream_abort,
    .reset = paced_stream_reset,
    .cdc_out_hold = paced_stream_cdc_out_hold,
    .profile = paced_stream_profile,
};

void trv_discard_sample_prefetch(void)
{
    s_sample_prefetched = NULL;
    s_sample_overflow = false;
}

PROBER_DEBUG_RAMFUNC
bool tunnel_riscv_debug_paced_sample_active(void)
{
    return g_trv_periodic_region_stream.paced_stream;
}

static probex_status_t stop_paced_sample(void)
{
    if (!g_trv_periodic_region_stream.paced_stream)
        return PROBER_STATUS_OK;
    g_trv_periodic_region_stream.paced_stream = false;
    probex_stream_unregister(&s_paced_stream_ops, NULL);
    return riscv_debug_paced_sample_stop();
}

PROBER_DEBUG_RAMFUNC
static uint64_t stream_now(void)
{
    return probex_pal_cycles_now();
}

PROBER_DEBUG_RAMFUNC
static uint32_t stream_cpu_hz(void)
{
    return probex_pal_cycles_hz();
}

PROBER_DEBUG_RAMFUNC
static void touch_write_stream_deadline(void)
{
#ifdef PROBEX_JTAG_FRAME_DMA
    /* The CPU clock is fixed while the transport owns this stream.
     * Recalibrate on every new window, not on every OUT fragment. */
    static uint64_t timeout;
    if (g_trv_write_stream.inactivity_deadline == 0U) {
        timeout = (uint64_t)stream_cpu_hz() * RISCV_DEBUG_STREAM_TIMEOUT_SECONDS;
    }
    g_trv_write_stream.inactivity_deadline = stream_now() + timeout;
#else
    g_trv_write_stream.inactivity_deadline = stream_now() + ((uint64_t)stream_cpu_hz() * RISCV_DEBUG_STREAM_TIMEOUT_SECONDS);
#endif
}

#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
PROBER_DEBUG_RAMFUNC
probex_status_t tunnel_riscv_debug_pause_memory_write(void)
{
    if (!g_trv_write_stream.sba_continuing) {
        return PROBER_STATUS_OK;
    }
    g_trv_write_stream.sba_continuing = false;
    return riscv_debug_close_sba_stream(g_trv_bound_generation);
}
#endif

PROBER_DEBUG_RAMFUNC
static void abort_memory_write_stream(probex_status_t status)
{
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    (void)tunnel_riscv_debug_pause_memory_write();
#endif
    if (g_trv_write_stream.status == PROBER_STATUS_OK) {
        g_trv_write_stream.status = status;
    }
    g_trv_write_stream.active = false;
    g_trv_write_stream.reject_continuations = true;
    g_trv_stream_abort_opcode = RISCV_DEBUG_OP_WRITE_MEMORY_STREAM;
}

PROBER_DEBUG_RAMFUNC
static void touch_read_stream_deadline(void)
{
    g_trv_read_stream.inactivity_deadline = stream_now() + ((uint64_t)stream_cpu_hz() * RISCV_DEBUG_STREAM_TIMEOUT_SECONDS);
}

#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
PROBER_DEBUG_RAMFUNC
probex_status_t tunnel_riscv_debug_pause_memory_read(void)
{
    if (g_trv_read_stream.sba_state == RISCV_DEBUG_SBA_READ_CLOSED) {
        return PROBER_STATUS_OK;
    }
    g_trv_read_stream.sba_state = RISCV_DEBUG_SBA_READ_CLOSED;
    return riscv_debug_close_sba_stream(g_trv_bound_generation);
}
#endif

PROBER_DEBUG_RAMFUNC
void trv_expire_inactive_read_stream(void)
{
    if (g_trv_read_stream.active && ((int64_t)(stream_now() - g_trv_read_stream.inactivity_deadline) >= 0)) {
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
        (void)tunnel_riscv_debug_pause_memory_read();
#endif
        g_trv_read_stream.active = false;
    }
}

bool tunnel_riscv_debug_any_stream_active(void)
{
    return g_trv_write_stream.active || tunnel_riscv_debug_stream_active();
}

PROBER_DEBUG_RAMFUNC
void tunnel_riscv_debug_abort_stream(uint8_t status, uint8_t opcode)
{
    if (opcode == 0U && !tunnel_riscv_debug_stream_active()) {
        return;
    }
    /* Which stream died decides which opcode the fault frame is filed under;
     * the BUSY gate admits one stream at a time, so one opcode is enough. */
    g_trv_stream_abort_opcode = opcode != 0U                    ? opcode :
                            s_sample_prefetched                ? s_sample_prefetched->opcode :
                            g_trv_read_stream.active            ? RISCV_DEBUG_OP_READ_MEMORY_STREAM :
                            g_trv_periodic_block_stream.active  ? RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP :
                            g_trv_periodic_region_stream.active ? RISCV_DEBUG_OP_PERIODIC_REGION_DUMP :
                                                              RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP;
    g_trv_stream_abort_status = status;
    trv_discard_sample_prefetch();
    (void)stop_paced_sample();
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
    (void)tunnel_riscv_debug_pause_memory_read();
#endif
    g_trv_read_stream.active = false;
    g_trv_periodic_stream.active = false;
    g_trv_periodic_block_stream.active = false;
    g_trv_periodic_region_stream.active = false;
}

PROBER_DEBUG_RAMFUNC
bool tunnel_riscv_debug_stream_abort_pending(void)
{
    if (g_trv_stream_abort_opcode != 0U) {
        return true;
    }
    /* Close the old stream before dispatch can invalidate its context for a
     * request already queued behind RELEASE or CONFIGURE. */
    if (tunnel_riscv_debug_any_stream_active() && g_trv_bound_generation != debug_transport_get_status().generation) {
        if (g_trv_write_stream.active) {
            abort_memory_write_stream(PROBER_STATUS_CANCELLED);
        } else {
            tunnel_riscv_debug_abort_stream(PROBER_STATUS_CANCELLED, 0U);
        }
    } else if (g_trv_write_stream.active && (int64_t)(stream_now() - g_trv_write_stream.inactivity_deadline) >= 0) {
        abort_memory_write_stream(PROBER_STATUS_TIMEOUT);
    }
    return g_trv_stream_abort_opcode != 0U || (s_sample_overflow && !s_sample_prefetched);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t emit_memory_read_stream_chunk(tunnel_reply_t *reply)
{
    uint64_t span_offset;
    uint64_t stream_remaining;
    uint32_t span_remaining;
    uint32_t chunk;
    uint16_t sequence;
    uint64_t logical_offset;
    probex_status_t status;

    if (!g_trv_read_stream.active) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_STREAM, PROBER_STATUS_INVALID_STATE);
    }

    logical_offset = g_trv_read_stream.logical_offset;
    sequence = g_trv_read_stream.sequence;
    /* `span_offset = logical_offset % span_length` without the 64-bit
     * `__umoddi3` runtime helper: the span repeats, so the quotient form is the
     * same offset and the divide helper is already linked for host timing. */
    span_offset = (uint32_t)(logical_offset - ((logical_offset / g_trv_read_stream.span_length) * g_trv_read_stream.span_length));
    stream_remaining = g_trv_read_stream.total_length - logical_offset;
    span_remaining = g_trv_read_stream.span_length - (uint32_t)span_offset;
    chunk = g_trv_read_stream.chunk_length;
    if ((uint64_t)chunk > stream_remaining) {
        chunk = (uint32_t)stream_remaining;
    }
    if (chunk > span_remaining) {
        chunk = span_remaining;
    }

    uint8_t *const payload = &reply->body[RISCV_DEBUG_STREAM_RESPONSE_HEADER];
    uint8_t *data = g_tunnel_workspace.memory;
#ifdef PROBEX_JTAG_SBA_DIRECT_TX
    const debug_transport_status_t transport = debug_transport_get_status();
    if (g_trv_read_stream.access_size == 4U && transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
        ((uintptr_t)payload & 1U) == 0U) {
        data = payload;
    }
#endif
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
    const uint64_t *wrap_address = chunk == span_remaining && chunk < stream_remaining ? &g_trv_read_stream.address : NULL;
    status = riscv_debug_read_memory_chunk(g_trv_read_stream.address + span_offset, g_trv_read_stream.access_size,
                                          data, chunk, chunk < span_remaining, wrap_address,
                                          &g_trv_read_stream.sba_state);
#else
    status = riscv_debug_read_memory(g_trv_read_stream.address + span_offset, g_trv_read_stream.access_size,
                                     data, chunk);
#endif

    reply->opcode = RISCV_DEBUG_OP_READ_MEMORY_STREAM;
    reply->status = (uint8_t)status;
    probex_store_le16(&reply->body[0], sequence);
    probex_store_le64(&reply->body[2], logical_offset);
    if (status != PROBER_STATUS_OK) {
        reply->body_length = RISCV_DEBUG_STREAM_RESPONSE_HEADER;
        g_trv_read_stream.active = false;
        return status;
    }

    if (data != payload) {
        probex_memcpy(payload, data, chunk);
    }
    reply->body_length = (uint16_t)(RISCV_DEBUG_STREAM_RESPONSE_HEADER + chunk);
    g_trv_read_stream.logical_offset += chunk;
    ++g_trv_read_stream.sequence;
    /* Each emitted chunk is stream progress; the deadline only expires when
     * the host stops draining chunks (or never lets the first complete). */
    touch_read_stream_deadline();
    if (g_trv_read_stream.logical_offset == g_trv_read_stream.total_length) {
        g_trv_read_stream.active = false;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t trv_handle_memory_read_stream(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    uint64_t address;
    uint64_t total_length;
    uint32_t span_length;
    uint32_t repeat_count;
    uint32_t chunk_length;
    uint8_t access_size;

    if (request->body_length != 23U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_STREAM, PROBER_STATUS_LENGTH_MISMATCH);
    }
    access_size = request->body[0];
    span_length = probex_load_le32(&request->body[3]);
    repeat_count = probex_load_le32(&request->body[7]);
    chunk_length = probex_load_le32(&request->body[11]);
    address = probex_load_le64(&request->body[15]);
    if (chunk_length == 0U) {
        chunk_length = RISCV_DEBUG_STREAM_MAX_CHUNK;
    }
    if (((access_size != 1U) && (access_size != 2U) && (access_size != 4U) && (access_size != 8U)) || (request->body[1] != 0U) ||
        (request->body[2] != 0U) || (span_length == 0U) || (repeat_count == 0U) || ((span_length % access_size) != 0U) || (chunk_length == 0U) ||
        (chunk_length > RISCV_DEBUG_STREAM_MAX_CHUNK) || ((chunk_length % access_size) != 0U) || !riscv_debug_aligned64(address, access_size) ||
        (address > (UINT64_MAX - ((uint64_t)span_length - 1U))) || ((uint64_t)span_length > (UINT64_MAX / repeat_count))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_MEMORY_STREAM, PROBER_STATUS_INVALID_ARGUMENT);
    }

    if (response_limit <= RISCV_DEBUG_STREAM_RESPONSE_HEADER) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }
    /* A zero chunk asks firmware to choose; explicit chunks are never silently changed. */
    uint32_t available = response_limit - RISCV_DEBUG_STREAM_RESPONSE_HEADER;
    if (chunk_length > available) {
        if (probex_load_le32(&request->body[11]) != 0U || available < access_size) {
            return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
        }
        chunk_length = (available / access_size) * access_size;
    }
    total_length = (uint64_t)span_length * repeat_count;
    g_trv_read_stream.address = address;
    g_trv_read_stream.logical_offset = 0U;
    g_trv_read_stream.total_length = total_length;
    g_trv_read_stream.span_length = span_length;
    g_trv_read_stream.chunk_length = chunk_length;
    g_trv_read_stream.sequence = 0U;
    g_trv_read_stream.access_size = access_size;
    g_trv_read_stream.sba_state = 0U;
    g_trv_read_stream.active = true;
    g_trv_last_stream_opcode = RISCV_DEBUG_OP_READ_MEMORY_STREAM;
    return emit_memory_read_stream_chunk(reply);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t emit_periodic_memory_dump_chunk(tunnel_reply_t *reply)
{
    uint32_t remaining;
    uint16_t count;
    uint16_t record_size;
    probex_status_t status;

    if (!g_trv_periodic_stream.active) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP, PROBER_STATUS_INVALID_STATE);
    }
    remaining = g_trv_periodic_stream.total_samples - g_trv_periodic_stream.next_sample;
    count = g_trv_periodic_stream.samples_per_frame;
    if (count > remaining) {
        count = (uint16_t)remaining;
    }
    record_size = (uint16_t)(8U + g_trv_periodic_stream.access_size);

    status =
        riscv_debug_sample_memory_sba(g_trv_periodic_stream.address, g_trv_periodic_stream.access_size, &reply->body[RISCV_DEBUG_PERIODIC_RESPONSE_HEADER], count);
    reply->opcode = RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP;
    reply->status = (uint8_t)status;
    probex_store_le16(&reply->body[0], g_trv_periodic_stream.sequence);
    probex_store_le32(&reply->body[2], g_trv_periodic_stream.next_sample);
    probex_store_le32(&reply->body[6], g_trv_periodic_stream.probe_cpu_hz);
    probex_store_le16(&reply->body[10], record_size);
    probex_store_le16(&reply->body[12], (status == PROBER_STATUS_OK) ? count : 0U);
    if (status != PROBER_STATUS_OK) {
        reply->body_length = RISCV_DEBUG_PERIODIC_RESPONSE_HEADER;
        g_trv_periodic_stream.active = false;
        return status;
    }

    reply->body_length = (uint16_t)(RISCV_DEBUG_PERIODIC_RESPONSE_HEADER + ((uint32_t)count * record_size));
    g_trv_periodic_stream.next_sample += count;
    ++g_trv_periodic_stream.sequence;
    if (g_trv_periodic_stream.next_sample == g_trv_periodic_stream.total_samples) {
        g_trv_periodic_stream.active = false;
    }
    return PROBER_STATUS_OK;
}

#ifndef PROBEX_CDC_HOTPATH_ILM
PROBER_DEBUG_RAMFUNC
#endif
probex_status_t trv_handle_periodic_memory_dump(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    uint64_t address;
    uint32_t sample_count;
    uint16_t samples_per_frame;
    uint16_t maximum_per_frame;
    uint8_t access_size;

    if (request->body_length != 15U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP, PROBER_STATUS_LENGTH_MISMATCH);
    }
    access_size = request->body[0];
    samples_per_frame = probex_load_le16(&request->body[1]);
    sample_count = probex_load_le32(&request->body[3]);
    address = probex_load_le64(&request->body[7]);
    if (((access_size != 1U) && (access_size != 2U) && (access_size != 4U) && (access_size != 8U)) || (sample_count == 0U) ||
        !riscv_debug_aligned64(address, access_size) || (address > UINT64_MAX - (access_size - 1U))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }
    maximum_per_frame = (uint16_t)((PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_PERIODIC_RESPONSE_HEADER) / (8U + access_size));
    if (samples_per_frame == 0U) {
        samples_per_frame = maximum_per_frame;
    }
    if ((samples_per_frame == 0U) || (samples_per_frame > maximum_per_frame)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }

    if (response_limit < RISCV_DEBUG_PERIODIC_RESPONSE_HEADER || (8U + access_size) > (uint32_t)(response_limit - RISCV_DEBUG_PERIODIC_RESPONSE_HEADER)) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }
    uint32_t negotiated_samples = (response_limit - RISCV_DEBUG_PERIODIC_RESPONSE_HEADER) / (8U + access_size);
    if (samples_per_frame > negotiated_samples) {
        if (probex_load_le16(&request->body[1]) != 0U) {
            return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
        }
        samples_per_frame = (uint16_t)negotiated_samples;
    }

    memset(&g_trv_periodic_stream, 0, sizeof(g_trv_periodic_stream));
    g_trv_periodic_stream.address = address;
    g_trv_periodic_stream.total_samples = sample_count;
    g_trv_periodic_stream.probe_cpu_hz = probex_pal_cycles_hz();
    g_trv_periodic_stream.samples_per_frame = samples_per_frame;
    g_trv_periodic_stream.access_size = access_size;
    g_trv_periodic_stream.active = true;
    g_trv_last_stream_opcode = RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP;
    return emit_periodic_memory_dump_chunk(reply);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t emit_periodic_memory_block_dump_chunk(tunnel_reply_t *reply)
{
    uint32_t remaining;
    uint16_t count;
    uint16_t record_size;
    probex_status_t status;

    if (!g_trv_periodic_block_stream.active) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP, PROBER_STATUS_INVALID_STATE);
    }
    remaining = g_trv_periodic_block_stream.total_samples - g_trv_periodic_block_stream.next_sample;
    count = g_trv_periodic_block_stream.samples_per_frame;
    if (count > remaining) {
        count = (uint16_t)remaining;
    }
    record_size = (uint16_t)(RISCV_DEBUG_PERIODIC_BLOCK_TIMESTAMP_SIZE + g_trv_periodic_block_stream.plan.transfer_length);

    status = riscv_debug_sample_memory_block_sba(&g_trv_periodic_block_stream.plan, &reply->body[RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER], count);
    reply->opcode = RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP;
    reply->status = (uint8_t)status;
    probex_store_le16(&reply->body[0], g_trv_periodic_block_stream.sequence);
    probex_store_le32(&reply->body[2], g_trv_periodic_block_stream.next_sample);
    probex_store_le32(&reply->body[6], g_trv_periodic_block_stream.probe_cpu_hz);
    probex_store_le32(&reply->body[10], g_trv_periodic_block_stream.requested_length);
    probex_store_le32(&reply->body[14], g_trv_periodic_block_stream.plan.transfer_length);
    probex_store_le16(&reply->body[18], g_trv_periodic_block_stream.plan.data_offset);
    reply->body[20] = g_trv_periodic_block_stream.plan.access_size;
    reply->body[21] = g_trv_periodic_block_stream.options;
    probex_store_le16(&reply->body[22], record_size);
    probex_store_le16(&reply->body[24], (status == PROBER_STATUS_OK) ? count : 0U);
    if (status != PROBER_STATUS_OK) {
        reply->body_length = RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER;
        g_trv_periodic_block_stream.active = false;
        return status;
    }

    reply->body_length = (uint16_t)(RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER + ((uint32_t)count * record_size));
    g_trv_periodic_block_stream.next_sample += count;
    ++g_trv_periodic_block_stream.sequence;
    if (g_trv_periodic_block_stream.next_sample == g_trv_periodic_block_stream.total_samples) {
        g_trv_periodic_block_stream.active = false;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t trv_handle_periodic_memory_block_dump(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    uint64_t address;
    uint32_t sample_count;
    uint32_t block_length;
    uint16_t samples_per_frame;
    uint16_t maximum_per_frame;
    uint32_t record_size;
    uint8_t options;
    riscv_debug_memory_block_plan_t plan;
    probex_status_t status;

    if (request->body_length != 23U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP, PROBER_STATUS_LENGTH_MISMATCH);
    }
    samples_per_frame = probex_load_le16(&request->body[1]);
    options = request->body[0];
    sample_count = probex_load_le32(&request->body[3]);
    block_length = probex_load_le32(&request->body[7]);
    address = probex_load_le64(&request->body[15]);
    if ((options & ~RISCV_DEBUG_PERIODIC_BLOCK_ALIGNED_ENVELOPE) != 0U || (probex_load_le32(&request->body[11]) != 0U) || (sample_count == 0U) ||
        (block_length == 0U) || (block_length > RISCV_DEBUG_MAX_MEMORY_TRANSFER) || ((uint64_t)(block_length - 1U) > (UINT64_MAX - address))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }
    /* Planning refreshes DM discovery. Reserve the largest supported aligned
     * envelope (32-bit SBA) before even that target access. Narrower target
     * fallbacks may need less, but cannot exceed this conservative bound. */
    uint32_t envelope = (options & RISCV_DEBUG_PERIODIC_BLOCK_ALIGNED_ENVELOPE) != 0U ? (uint32_t)(((address & 3U) + block_length + 3U) & ~3ULL) : block_length;
    uint32_t requested_samples = samples_per_frame != 0U ? samples_per_frame : 1U;
    if (RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER + (uint64_t)requested_samples * (RISCV_DEBUG_PERIODIC_BLOCK_TIMESTAMP_SIZE + envelope) > response_limit) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }
    status = riscv_debug_plan_memory_block(address, block_length, (options & RISCV_DEBUG_PERIODIC_BLOCK_ALIGNED_ENVELOPE) != 0U, &plan);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP, status);
    }
    record_size = RISCV_DEBUG_PERIODIC_BLOCK_TIMESTAMP_SIZE + plan.transfer_length;
    if (record_size > (PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }
    maximum_per_frame = (uint16_t)((PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER) / record_size);
    if (samples_per_frame == 0U) {
        samples_per_frame = maximum_per_frame;
    }
    if ((samples_per_frame == 0U) || (samples_per_frame > maximum_per_frame)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }

    if (response_limit < RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER || record_size > (uint32_t)(response_limit - RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER)) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }
    uint32_t negotiated_samples = (response_limit - RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER) / record_size;
    if (samples_per_frame > negotiated_samples) {
        if (probex_load_le16(&request->body[1]) != 0U) {
            return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
        }
        samples_per_frame = (uint16_t)negotiated_samples;
    }

    memset(&g_trv_periodic_block_stream, 0, sizeof(g_trv_periodic_block_stream));
    g_trv_periodic_block_stream.plan = plan;
    g_trv_periodic_block_stream.requested_length = block_length;
    g_trv_periodic_block_stream.total_samples = sample_count;
    g_trv_periodic_block_stream.probe_cpu_hz = probex_pal_cycles_hz();
    g_trv_periodic_block_stream.samples_per_frame = samples_per_frame;
    g_trv_periodic_block_stream.options = options;
    g_trv_periodic_block_stream.active = true;
    g_trv_last_stream_opcode = RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP;
    return emit_periodic_memory_block_dump_chunk(reply);
}

/* Sample every watched range once, stamping the set when it begins.
 *
 * The timestamp is taken before the first range is read, not per range: a set of
 * ranges has no single completion instant, and the period below is defined on set
 * starts, so one honest timestamp per set is what the two need to agree. A range
 * that fails stops the stream and reports its index rather than a partially filled
 * set that would look like data. */
PROBER_DEBUG_RAMFUNC
static probex_status_t sample_periodic_region_set(uint8_t *record, uint16_t *frame_flags)
{
    uint32_t offset = RISCV_DEBUG_PERIODIC_REGION_TIMESTAMP_SIZE;
    uint8_t index;
    uint64_t now;
    uint64_t start;

    now = stream_now();
    if ((g_trv_periodic_region_stream.period_cycles != 0U) && (g_trv_periodic_region_stream.next_due_cycle != 0U) &&
        ((int64_t)(now - g_trv_periodic_region_stream.next_due_cycle) > 0)) {
        *frame_flags |= RISCV_DEBUG_PERIODIC_REGION_FLAG_LATE;
    }
    /* Wait for the sample deadline after preparing the frame. */
    while ((g_trv_periodic_region_stream.period_cycles != 0U) && (g_trv_periodic_region_stream.next_due_cycle != 0U) &&
           ((int64_t)(g_trv_periodic_region_stream.next_due_cycle - stream_now()) > 0)) {
        if (probex_transport_protocol_reset_pending()) {
            return PROBER_STATUS_CANCELLED;
        }
        probex_watchdog_progress();
    }
    start = stream_now();
    if (g_trv_periodic_region_stream.period_cycles != 0U) {
        g_trv_periodic_region_stream.next_due_cycle = start + g_trv_periodic_region_stream.period_cycles;
    }
    probex_store_le64(record, start);

    for (index = 0U; index < g_trv_periodic_region_stream.region_count; ++index) {
        const riscv_debug_sample_region_t *region = &g_trv_periodic_region_stream.regions[index];
        probex_status_t status = riscv_debug_read_memory_sba(region->address, region->access_size, &record[offset], region->length);

        if (status != PROBER_STATUS_OK) {
            g_trv_periodic_region_stream.failed_region = index;
            return status;
        }
        offset += region->length;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static bool paced_region_yield_requested(void)
{
    uint8_t *pending_request;
    if (probex_transport_rx_peek(&pending_request) != 0U) {
        return true;
    }
#ifndef PROBEX_DUAL_TRANSPORT
    cdc_uart_bridge_poll(NULL);
#endif
    return false;
}

static PROBER_DEBUG_RAMFUNC __attribute__((noinline)) probex_status_t
encode_region_frame(tunnel_reply_t *reply, probex_status_t status, uint16_t count, uint16_t frame_flags)
{
    const uint32_t record_size = RISCV_DEBUG_PERIODIC_REGION_TIMESTAMP_SIZE + g_trv_periodic_region_stream.sample_bytes;
    if (status != PROBER_STATUS_OK) {
        /* Name the range that failed; the sets already placed in this frame
         * are dropped rather than delivered without their neighbours. */
        reply->opcode = RISCV_DEBUG_OP_PERIODIC_REGION_DUMP;
        reply->status = (uint8_t)status;
        probex_store_le16(&reply->body[0], g_trv_periodic_region_stream.sequence);
        probex_store_le32(&reply->body[2], g_trv_periodic_region_stream.next_sample);
        probex_store_le32(&reply->body[6], g_trv_periodic_region_stream.probe_cpu_hz);
        probex_store_le16(&reply->body[10], g_trv_periodic_region_stream.region_count);
        probex_store_le16(&reply->body[12], 0U);
        probex_store_le16(&reply->body[14], 0U);
        probex_store_le32(&reply->body[16], g_trv_periodic_region_stream.sample_bytes);
        reply->body[20] = g_trv_periodic_region_stream.failed_region;
        reply->body_length = RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER + 1U;
        g_trv_periodic_region_stream.active = false;
        return status;
    }

    reply->opcode = RISCV_DEBUG_OP_PERIODIC_REGION_DUMP;
    reply->status = (uint8_t)PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], g_trv_periodic_region_stream.sequence);
    probex_store_le32(&reply->body[2], g_trv_periodic_region_stream.next_sample);
    probex_store_le32(&reply->body[6], g_trv_periodic_region_stream.probe_cpu_hz);
    probex_store_le16(&reply->body[10], g_trv_periodic_region_stream.region_count);
    probex_store_le16(&reply->body[12], count);
    probex_store_le16(&reply->body[14], frame_flags);
    probex_store_le32(&reply->body[16], g_trv_periodic_region_stream.sample_bytes);
    reply->body_length = (uint16_t)(RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER + ((uint32_t)count * record_size));
    g_trv_periodic_region_stream.next_sample += count;
    ++g_trv_periodic_region_stream.sequence;
    if ((g_trv_periodic_region_stream.total_samples != 0U &&
         g_trv_periodic_region_stream.next_sample == g_trv_periodic_region_stream.total_samples) ||
        g_trv_periodic_region_stream.next_sample == UINT32_MAX) {
        g_trv_periodic_region_stream.active = false;
    }
    return PROBER_STATUS_OK;
}

static PROBER_DEBUG_RAMFUNC probex_status_t emit_paced_region_frame(tunnel_reply_t *reply)
{
    bool late = false;
    uint16_t count = 0U;
    const probex_paced_stream_t *const paced = probex_board_info()->paced_stream;
    probex_status_t status = paced->take(&reply->body[RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER], &count, &late);
    if (status != PROBER_STATUS_OK)
        g_trv_periodic_region_stream.failed_region = 0xFFU;

    const uint32_t total = g_trv_periodic_region_stream.total_samples;
    const uint32_t remaining = (total == 0U ? UINT32_MAX : total) - g_trv_periodic_region_stream.next_sample;
    if (status != PROBER_STATUS_OK || remaining == count) {
        const probex_status_t cleanup = stop_paced_sample();
        if (status == PROBER_STATUS_OK)
            status = cleanup;
    }
    return encode_region_frame(reply, status, count, late ? RISCV_DEBUG_PERIODIC_REGION_FLAG_LATE : 0U);
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
static probex_status_t emit_periodic_memory_region_dump_chunk(tunnel_reply_t *reply)
{
    uint32_t remaining;
    uint32_t record_size;
    uint16_t count;
    uint16_t frame_flags = 0U;
    uint16_t sample;
    probex_status_t status = PROBER_STATUS_OK;

    if (!g_trv_periodic_region_stream.active) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_INVALID_STATE);
    }
    /* A zero total is the continuous watch: it never runs out of requested
     * samples, so the remaining window has no upper bound. */
    remaining = (g_trv_periodic_region_stream.total_samples == 0U ? UINT32_MAX :
        g_trv_periodic_region_stream.total_samples) - g_trv_periodic_region_stream.next_sample;
    count = g_trv_periodic_region_stream.samples_per_frame;
    if (count > remaining) {
        count = (uint16_t)remaining;
    }
    /* Return the first sample immediately. Following frames can amortize SBA
     * setup until the requested frame is full or USB OUT needs service. */
    if (g_trv_periodic_region_stream.period_cycles != 0U && g_trv_periodic_region_stream.next_sample == 0U &&
        !g_trv_periodic_region_stream.buffered_paced) {
        count = 1U;
    }
    record_size = (uint32_t)RISCV_DEBUG_PERIODIC_REGION_TIMESTAMP_SIZE + g_trv_periodic_region_stream.sample_bytes;

    bool pipelined = true;
    for (sample = 0U; sample < g_trv_periodic_region_stream.region_count; ++sample) {
        if (g_trv_periodic_region_stream.regions[sample].access_size > 4U) {
            pipelined = false;
        }
    }
    if (pipelined) {
        /* **One pipelined capture for the whole frame.**
         *
         * This is the path that made the region sampler usable. Reading each
         * range with its own `riscv_debug_read_memory_sba` paid a configure and
         * a teardown per range - measured at 43 us per four-byte range, which
         * held four ranges to 5.8 k sets/s while the single-address sampler next
         * door reached 194 k. Here the ranges are captured together, through one
         * DMI pipeline and one SBA configuration.
         *
         * A paced stream comes through here too: the period is handed to the
         * capture, which waits it out between sets, so a rate below what the
         * link gives is still the rate that was asked for. Mixed 1/2/4-byte
         * accesses change SBCS inside the pipeline; native 8-byte SBA retains
         * the per-range fallback. */
        bool late = false;

        status = riscv_debug_sample_regions_sba(g_trv_periodic_region_stream.regions, g_trv_periodic_region_stream.region_count, g_trv_periodic_region_stream.access_size,
                                                &reply->body[RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER], record_size, &count,
                                                g_trv_periodic_region_stream.period_cycles, &g_trv_periodic_region_stream.next_due_cycle, &late,
                                                paced_region_yield_requested, g_trv_periodic_region_stream.buffered_paced);
        if (late) {
            frame_flags |= RISCV_DEBUG_PERIODIC_REGION_FLAG_LATE;
        }
        if (status != PROBER_STATUS_OK) {
            /* A batched capture has no single range to name: it stops on
             * whichever one the pipeline was reading, and the failure is
             * reported against the set. `0xFF` is that, and is not a range
             * index. */
            g_trv_periodic_region_stream.failed_region = 0xFFU;
        }
    } else {
        for (sample = 0U; sample < count; ++sample) {
            if (g_trv_periodic_region_stream.period_cycles != 0U && sample != 0U && paced_region_yield_requested()) {
                count = sample;
                break;
            }
            status = sample_periodic_region_set(&reply->body[RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER + ((uint32_t)sample * record_size)], &frame_flags);
            if (status != PROBER_STATUS_OK) {
                break;
            }
        }
    }

    return encode_region_frame(reply, status, count, frame_flags);
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
probex_status_t trv_handle_periodic_memory_region_dump(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    uint32_t sample_count;
    uint32_t period_us;
    uint32_t sample_bytes = 0U;
    uint32_t record_size;
    uint32_t maximum_per_frame;
    uint64_t probe_cpu_hz;
    uint16_t samples_per_frame;
    uint8_t region_count;
    uint8_t index;
    uint8_t stream_access_size = 0U;

    if (request->body_length < RISCV_DEBUG_PERIODIC_REGION_REQUEST_HEADER) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_LENGTH_MISMATCH);
    }
    region_count = request->body[0];
    if ((request->body[1] != 0U) || (request->body[2] != 0U) || (region_count == 0U) || (region_count > RISCV_DEBUG_PERIODIC_REGION_MAX) ||
        (request->body_length !=
         (uint32_t)RISCV_DEBUG_PERIODIC_REGION_REQUEST_HEADER + ((uint32_t)region_count * RISCV_DEBUG_PERIODIC_REGION_REQUEST_ENTRY))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP,
                            (request->body_length !=
                             (uint32_t)RISCV_DEBUG_PERIODIC_REGION_REQUEST_HEADER + ((uint32_t)region_count * RISCV_DEBUG_PERIODIC_REGION_REQUEST_ENTRY)) ?
                                PROBER_STATUS_LENGTH_MISMATCH :
                                PROBER_STATUS_INVALID_ARGUMENT);
    }
    period_us = probex_load_le32(&request->body[3]);
    sample_count = probex_load_le32(&request->body[7]);
    samples_per_frame = probex_load_le16(&request->body[11]);
    /* A zero count is the continuous watch: sample until the host cancels. The
     * one-shot periodic/block dumps keep requiring a finite count. */
    if ((probex_load_le16(&request->body[13]) != 0U) || (period_us > RISCV_DEBUG_PERIODIC_REGION_PERIOD_MAX_US)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }

    for (index = 0U; index < region_count; ++index) {
        const uint8_t *entry = &request->body[RISCV_DEBUG_PERIODIC_REGION_REQUEST_HEADER + ((uint32_t)index * RISCV_DEBUG_PERIODIC_REGION_REQUEST_ENTRY)];
        uint64_t address = probex_load_le64(entry);
        uint32_t length = probex_load_le32(&entry[8]);
        uint8_t access_size = entry[12];

        if ((entry[13] != 0U) || (entry[14] != 0U) || (entry[15] != 0U) ||
            ((access_size != 1U) && (access_size != 2U) && (access_size != 4U) && (access_size != 8U)) || (length == 0U) || ((length % access_size) != 0U) ||
            !riscv_debug_aligned64(address, access_size) || ((uint64_t)(length - 1U) > (UINT64_MAX - address))) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
        }
        /* **One width per stream, when there is one.** The pipelined capture
         * starts with a shared width, or 0xFF to pipeline width changes for
         * a paced set. Native 8-byte SBA retains the per-range path. */
        if (stream_access_size == 0U) {
            stream_access_size = access_size;
        } else if (stream_access_size != access_size) {
            stream_access_size = 0xFFU;
        }
        g_trv_periodic_region_stream.regions[index].address = address;
        g_trv_periodic_region_stream.regions[index].length = length;
        g_trv_periodic_region_stream.regions[index].access_size = access_size;
        if (length > PROBER_MAX_WIRE_PAYLOAD - sample_bytes) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
        }
        sample_bytes += length;
    }
    record_size = (uint32_t)RISCV_DEBUG_PERIODIC_REGION_TIMESTAMP_SIZE + sample_bytes;
    /* A free-running set that disagrees on a width has no path at all: the
     * pipelined capture cannot carry it and the per-range path is exactly the
     * 5.8 k sets/s this opcode exists to leave behind. Refused, rather than
     * accepted and silently slow. */
    if ((period_us == 0U) && (stream_access_size == 0xFFU)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (record_size > (PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }
    maximum_per_frame = (PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER) / record_size;
    if (response_limit < RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER ||
        record_size > (uint32_t)(response_limit - RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER)) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }
    const uint32_t negotiated_samples = (response_limit - RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER) / record_size;
    const debug_transport_status_t transport = debug_transport_get_status();
    const bool fits_paced_batch = probex_board_info()->paced_jtag_word_batch && transport.configured &&
        transport.type == DEBUG_TRANSPORT_JTAG_GPIO && transport.clock_hz == 30000000U &&
        period_us == 5U && region_count == 1U && stream_access_size == 4U && sample_bytes == 4U &&
        sample_count > 1U && sample_count <= negotiated_samples && sample_count <= maximum_per_frame;
    bool fits_fixed_word = false;
    bool require_fixed_word = false;
#ifdef PROBEX_JTAG_FIXED_WORD_CAPTURE
#ifdef PROBEX_JTAG_FIXED_STREAM
    const probex_paced_stream_t *const scanner = probex_board_info()->paced_stream;
    const bool fixed_interval = riscv_debug_fixed_clocks(period_us) != 0U;
    /* A valid fixed scan takes priority. Reject short and off-grid periods
     * before starting a stream, but let long periods use ordinary SBA. */
    if (scanner != NULL && scanner->start_fixed != NULL && transport.configured &&
        transport.type == DEBUG_TRANSPORT_JTAG_GPIO && region_count == 1U &&
        stream_access_size == 4U && sample_bytes == 4U) {
        if (!fixed_interval && period_us != 0U &&
            !probex_board_jtag_capture_period_too_long(transport.clock_hz, period_us)) {
            return trv_reply_status(reply, request->opcode, PROBER_STATUS_INVALID_ARGUMENT);
        }
        require_fixed_word = fixed_interval;
    }
    fits_fixed_word = fixed_interval &&
#else
    fits_fixed_word = transport.configured && transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
        transport.clock_hz == 50000000U && period_us == PROBEX_JTAG_FIXED_WORD_PERIOD_US &&
#endif
        region_count == 1U && stream_access_size == 4U && sample_bytes == 4U &&
        sample_count > 1U && sample_count <= PROBEX_JTAG_FIXED_WORD_MAX_SAMPLES &&
        sample_count <= negotiated_samples && sample_count <= maximum_per_frame &&
        (samples_per_frame == 0U || sample_count <= samples_per_frame);
#endif
    if (samples_per_frame == 0U) {
        /* Buffer a finite short capture wholly in one reply. Other paced
         * streams return the first sample immediately. */
        samples_per_frame = fits_paced_batch || fits_fixed_word ? (uint16_t)sample_count :
            (period_us == 0U ? (uint16_t)maximum_per_frame : 1U);
    }
#ifdef PROBEX_CJTAG_FRAME_SCAN
    /* Keep the first response immediate. Bound later default frames to
     * 720 us of wire time, including the minimum OScan1 DR41 duration. */
    if (transport.configured && transport.type == DEBUG_TRANSPORT_CJTAG_GPIO &&
        transport.clock_hz == 50000000U && region_count == 1U && stream_access_size == 4U &&
        sample_bytes == 4U && period_us && period_us <= 50U &&
        probex_load_le16(&request->body[11]) == 0U) {
        samples_per_frame = (uint16_t)MIN(negotiated_samples, 720U / MAX(period_us, 4U));
    }
#endif
    if ((samples_per_frame == 0U) || (samples_per_frame > maximum_per_frame)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (samples_per_frame > negotiated_samples) {
        if (probex_load_le16(&request->body[11]) != 0U) {
            return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
        }
        samples_per_frame = (uint16_t)negotiated_samples;
    }

    probe_cpu_hz = probex_pal_cycles_hz();
    /* Bound the wait between USB service points. Long periods use one
     * sample per frame so the dispatcher stays available between samples. */
    if (!fits_fixed_word && period_us > RISCV_DEBUG_PACED_BATCH_PERIOD_US) {
        samples_per_frame = 1U;
    }

    g_trv_periodic_region_stream.total_samples = sample_count;
    g_trv_periodic_region_stream.next_sample = 0U;
    g_trv_periodic_region_stream.probe_cpu_hz = (uint32_t)probe_cpu_hz;
    g_trv_periodic_region_stream.period_cycles = period_us * probe_cpu_hz / 1000000U;
    g_trv_periodic_region_stream.next_due_cycle = 0U;
    g_trv_periodic_region_stream.prepare_cycles = 0U;
    g_trv_periodic_region_stream.sample_bytes = sample_bytes;
    g_trv_periodic_region_stream.samples_per_frame = samples_per_frame;
    g_trv_periodic_region_stream.sequence = 0U;
    g_trv_periodic_region_stream.region_count = region_count;
    g_trv_periodic_region_stream.failed_region = 0U;
    g_trv_periodic_region_stream.access_size = stream_access_size;
    g_trv_periodic_region_stream.buffered_paced = (fits_paced_batch || fits_fixed_word) && sample_count <= samples_per_frame;
    g_trv_periodic_region_stream.active = true;
    g_trv_last_stream_opcode = RISCV_DEBUG_OP_PERIODIC_REGION_DUMP;
    const probex_paced_stream_t *paced = probex_board_info()->paced_stream;
    bool start_paced = period_us != 0U;
#ifdef PROBEX_JTAG_FIXED_STREAM
    /* Fixed streams accept a zero count as a cancellable DMA watch. */
    if (paced != NULL && paced->start_fixed != NULL &&
        (!fixed_interval || sample_count == 1U ||
         transport.type != DEBUG_TRANSPORT_JTAG_GPIO || region_count != 1U || stream_access_size != 4U ||
         sample_bytes != 4U)) {
        paced = NULL;
    }
    start_paced |= paced != NULL && paced->start_fixed != NULL;
#endif
    if (!g_trv_periodic_region_stream.buffered_paced && paced != NULL && start_paced &&
        record_size <= paced->slot_bytes) {
        if (!probex_stream_register(&s_paced_stream_ops, NULL)) {
            g_trv_periodic_region_stream.active = false;
            return trv_reply_status(reply, request->opcode, PROBER_STATUS_BUSY);
        }
        probex_status_t status = PROBER_STATUS_UNAVAILABLE;
        const uint16_t slot_samples = (uint16_t)(paced->slot_bytes / record_size);
        const uint16_t max_frame = slot_samples < negotiated_samples ? slot_samples : (uint16_t)negotiated_samples;
        uint16_t frame = probex_load_le16(&request->body[11]);
        if (frame == 0U || frame > max_frame)
            frame = max_frame;
        const bool want_word = (sample_count == 0U || sample_count > frame ||
             (sample_count > 1U && probex_board_info()->paced_word_stream_short));
        bool word_available = paced->start_word != NULL;
#ifdef PROBEX_JTAG_FIXED_STREAM
        word_available |= paced->start_fixed != NULL;
#endif
        if (word_available && (transport.type == DEBUG_TRANSPORT_JTAG_GPIO ||
                                          transport.type == DEBUG_TRANSPORT_CJTAG_GPIO) &&
            region_count == 1U && stream_access_size == 4U && sample_bytes == 4U && want_word) {
            status = riscv_debug_paced_word_start(
                g_trv_periodic_region_stream.regions[0].address, period_us, sample_count, frame);
        }
        if (status == PROBER_STATUS_UNAVAILABLE && !require_fixed_word && paced->start_set != NULL) {
            /* Bound the time before a reply on long periods. */
            if (period_us != 0U) {
                const uint32_t limit = MAX(1U, 100000U / period_us);
                if (frame > limit) {
                    frame = (uint16_t)limit;
                }
            }
            status = riscv_debug_paced_set_start(g_trv_periodic_region_stream.regions, region_count, record_size,
                                                 period_us, sample_count, &frame);
        }
        if (status == PROBER_STATUS_OK) {
            g_trv_periodic_region_stream.paced_stream = true;
            g_trv_periodic_region_stream.samples_per_frame = frame;
            reply->opcode = RISCV_DEBUG_OP_PERIODIC_REGION_DUMP;
            reply->deferred = true;
            return PROBER_STATUS_OK;
        }
        probex_stream_unregister(&s_paced_stream_ops, NULL);
        if (status != PROBER_STATUS_UNAVAILABLE) {
            g_trv_periodic_region_stream.active = false;
            return trv_reply_status(reply, request->opcode, status);
        }
    }
    /* Do not hide a fixed-stream startup failure with slower reads. */
    if (require_fixed_word && sample_count != 1U && !fits_fixed_word) {
        g_trv_periodic_region_stream.active = false;
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_UNAVAILABLE);
    }
    /* The first foreground sample is immediate. Its timestamp includes SBA
     * setup but excludes data reads and transport time. Use the same clock
     * as the sample, including on ports with a separate delay counter. */
    periodic_memory_region_dump_stream_t *stream = &g_trv_periodic_region_stream;
    if (!period_us || stream->buffered_paced)
        return emit_periodic_memory_region_dump_chunk(reply);

    const uint32_t start = (uint32_t)stream_now();
    const probex_status_t status = emit_periodic_memory_region_dump_chunk(reply);
    if (status == PROBER_STATUS_OK && stream->active) {
        const uint8_t *first = &reply->body[RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER];
        const uint32_t setup = probex_load_le32(first) - start;
        const uint32_t margin = (stream->probe_cpu_hz / 1000000U) * RISCV_DEBUG_PACED_MARGIN_US;
        stream->prepare_cycles = MIN(stream->period_cycles, (uint64_t)setup + margin);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t finish_memory_write_stream(tunnel_reply_t *reply)
{
    g_trv_write_stream.active = false;
    reply->opcode = RISCV_DEBUG_OP_WRITE_MEMORY_STREAM;
    reply->status = (uint8_t)g_trv_write_stream.status;
    probex_store_le64(&reply->body[0], g_trv_write_stream.committed_offset);
    reply->body_length = 8U;
    return g_trv_write_stream.status;
}

void tunnel_riscv_debug_reject_write_window(void)
{
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    (void)tunnel_riscv_debug_pause_memory_write();
#endif
    g_trv_write_stream.active = false;
    g_trv_write_stream.reject_continuations = true;
}

bool tunnel_riscv_debug_discard_write_fragment(const tunnel_frame_t *request)
{
    return g_trv_write_stream.reject_continuations &&
           (request->body_length < 2U || (request->body[1] & RISCV_DEBUG_WRITE_STREAM_START) == 0U);
}

PROBER_DEBUG_RAMFUNC
probex_status_t trv_handle_memory_write_stream(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint64_t address;
    uint64_t logical_offset;
    uint64_t total_length;
    size_t data_length;
    uint16_t sequence;
    uint8_t access_size;
    uint8_t options;
    bool start;

    if (request->body_length < RISCV_DEBUG_WRITE_STREAM_HEADER) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_STREAM, PROBER_STATUS_LENGTH_MISMATCH);
    }

    const uint8_t *header = request->body;
#ifdef PROBEX_JTAG_FRAME_DMA
    /* Fetch the unaligned fields from a local header. Only the payload
     * following it stays borrowed by the data channel. */
    _Alignas(4) uint8_t local_header[RISCV_DEBUG_WRITE_STREAM_HEADER];
    if (((uintptr_t)header & 3U) == 0U) {
        __builtin_memcpy(local_header, __builtin_assume_aligned(header, 4U), sizeof(local_header));
        header = local_header;
    }
#endif
    access_size = header[0];
    options = header[1];
    start = (options & RISCV_DEBUG_WRITE_STREAM_START) != 0U;
    sequence = probex_load_le16(&header[3]);
    logical_offset = probex_load_le64(&header[7]);
    total_length = probex_load_le64(&header[15]);
    address = probex_load_le64(&header[23]);
    data_length = request->body_length - RISCV_DEBUG_WRITE_STREAM_HEADER;

    const bool valid = ((access_size == 1U) || (access_size == 2U) || (access_size == 4U) || (access_size == 8U)) &&
                       ((options & ~RISCV_DEBUG_WRITE_STREAM_START) == 0U) && header[2] == 0U && header[31] == 0U &&
                       probex_load_le16(&header[5]) == 0U && data_length != 0U && data_length % access_size == 0U;

    if (!g_trv_write_stream.active) {
        /* The dispatcher retains the last tag to drain queued fragments.
         * Only a new request can open a window, even for a matching tag. */
        if (!start || request->flags != PROBER_FRAME_REQUEST) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_STREAM, PROBER_STATUS_INVALID_STATE);
        }
        if (!valid || sequence != 0U || logical_offset != 0U || total_length == 0U ||
            !riscv_debug_aligned64(total_length, access_size) || !riscv_debug_aligned64(address, access_size) ||
            address > UINT64_MAX - (total_length - 1U) || data_length > total_length) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_STREAM, PROBER_STATUS_INVALID_ARGUMENT);
        }
        memset(&g_trv_write_stream, 0, sizeof(g_trv_write_stream));
        g_trv_write_stream.address = address;
        g_trv_write_stream.total_length = total_length;
        g_trv_write_stream.access_size = access_size;
        g_trv_write_stream.active = true;
        g_trv_last_stream_opcode = RISCV_DEBUG_OP_WRITE_MEMORY_STREAM;
        g_trv_write_stream.status = PROBER_STATUS_OK;
        touch_write_stream_deadline();
    } else if (start || request->flags != PROBER_FRAME_STREAM) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_MEMORY_STREAM, PROBER_STATUS_INVALID_ARGUMENT);
    }

    /* Every frame repeats the immutable stream metadata. This lets firmware
     * reject reordered/crossed streams without retaining a large staging
     * buffer. If a target-side write fails, keep draining the declared stream
     * and return one final error acknowledgement so pipelined OUT frames cannot
     * leak into the next protocol command. */
    if (!valid || (access_size != g_trv_write_stream.access_size) || (sequence != g_trv_write_stream.sequence) || (logical_offset != g_trv_write_stream.logical_offset) ||
        (total_length != g_trv_write_stream.total_length) || (address != g_trv_write_stream.address) ||
        (data_length > g_trv_write_stream.total_length - g_trv_write_stream.logical_offset)) {
        if (g_trv_write_stream.status == PROBER_STATUS_OK) {
            g_trv_write_stream.status = PROBER_STATUS_INVALID_ARGUMENT;
        }
    } else if (g_trv_write_stream.status == PROBER_STATUS_OK) {
        size_t frame_committed = 0U;

        const uint64_t remaining = g_trv_write_stream.total_length - g_trv_write_stream.logical_offset;
        const uint8_t *const data = &request->body[RISCV_DEBUG_WRITE_STREAM_HEADER];
#if defined(PROBEX_JTAG25_DIAGNOSTICS) && defined(PROBEX_JTAG_FRAME_DMA)
        probex_board_jtag_lab_write_boundary(true);
#endif
        g_trv_write_stream.status = riscv_debug_write_memory_stream_chunk(
            g_trv_write_stream.address + g_trv_write_stream.committed_offset, g_trv_write_stream.access_size,
            data, data_length, &frame_committed, remaining, &g_trv_write_stream.sba_continuing);
        if (frame_committed > data_length) {
            g_trv_write_stream.status = PROBER_STATUS_INTERNAL_FAULT;
        } else {
            g_trv_write_stream.committed_offset += frame_committed;
            if ((g_trv_write_stream.status == PROBER_STATUS_OK) && (frame_committed != data_length)) {
                g_trv_write_stream.status = PROBER_STATUS_INTERNAL_FAULT;
            }
        }
    }

    if (data_length > g_trv_write_stream.total_length - g_trv_write_stream.logical_offset) {
        g_trv_write_stream.logical_offset = g_trv_write_stream.total_length;
    } else {
        g_trv_write_stream.logical_offset += data_length;
    }
    ++g_trv_write_stream.sequence;

#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    if (g_trv_write_stream.status != PROBER_STATUS_OK) {
        (void)tunnel_riscv_debug_pause_memory_write();
    }
#endif
    if (g_trv_write_stream.logical_offset < g_trv_write_stream.total_length) {
        touch_write_stream_deadline();
#if defined(PROBEX_JTAG25_DIAGNOSTICS) && defined(PROBEX_JTAG_FRAME_DMA)
        probex_board_jtag_lab_write_boundary(false);
#endif
        /* A zero-length reply explicitly defers the response. The protocol
         * engine may immediately consume the next USB OUT frame while this
         * frame's SBA work overlaps host transmission. */
        reply->deferred = true;
        return PROBER_STATUS_OK;
    }

    /* Report target-side commits, not merely USB bytes drained. This prefix is
     * exact because the response-tracked SBA writer advances it only after the
     * preceding SBDATA request and SBCS status both complete successfully. */
    return finish_memory_write_stream(reply);
}

PROBER_DEBUG_RAMFUNC
probex_status_t trv_handle_cancel_memory_stream(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint64_t completed;

    if (request->body_length != 0U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM, PROBER_STATUS_LENGTH_MISMATCH);
    }
    /* Cancellation is idempotent. The final response may already have been
     * prepared behind USB IN DMA and marked the stream inactive before the
     * host's CANCEL request is dispatched. Return the last completed offset so
     * that this normal race is not reported as a protocol failure. */
    switch (g_trv_last_stream_opcode) {
    case RISCV_DEBUG_OP_WRITE_MEMORY_STREAM:
        completed = g_trv_write_stream.committed_offset;
        break;
    case RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP:
        if (s_sample_prefetched)
            g_trv_periodic_block_stream.next_sample = s_sample_prefetch_start;
        completed = g_trv_periodic_block_stream.next_sample;
        break;
    case RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP:
        if (s_sample_prefetched)
            g_trv_periodic_stream.next_sample = s_sample_prefetch_start;
        completed = g_trv_periodic_stream.next_sample;
        break;
    case RISCV_DEBUG_OP_PERIODIC_REGION_DUMP:
        if (s_sample_prefetched)
            g_trv_periodic_region_stream.next_sample = s_sample_prefetch_start;
        completed = g_trv_periodic_region_stream.next_sample;
        break;
    case RISCV_DEBUG_OP_READ_MEMORY_STREAM:
        completed = g_trv_read_stream.logical_offset;
        break;
    default:
        completed = 0U;
        break;
    }
    trv_discard_sample_prefetch();
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    const probex_status_t write_cleanup = tunnel_riscv_debug_pause_memory_write();
#endif
    g_trv_write_stream.reject_continuations |= g_trv_write_stream.active;
    g_trv_read_stream.active = false;
    g_trv_write_stream.active = false;
    g_trv_periodic_stream.active = false;
    g_trv_periodic_block_stream.active = false;
    g_trv_periodic_region_stream.active = false;
    const probex_status_t cleanup = stop_paced_sample();
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    if (write_cleanup != PROBER_STATUS_OK)
        return trv_reply_status(reply, RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM, write_cleanup);
#endif
    if (cleanup != PROBER_STATUS_OK)
        return trv_reply_status(reply, RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM, cleanup);
    reply->opcode = RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM;
    reply->status = PROBER_STATUS_OK;
    probex_store_le64(&reply->body[0], completed);
    reply->body_length = 8U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
bool tunnel_riscv_debug_write_stream_active(void)
{
    return g_trv_write_stream.active;
}

PROBER_DEBUG_RAMFUNC bool tunnel_riscv_debug_stream_active(void)
{
    return s_sample_prefetched || s_sample_overflow || g_trv_read_stream.active || g_trv_periodic_stream.active ||
        g_trv_periodic_block_stream.active || g_trv_periodic_region_stream.active;
}

PROBER_DEBUG_RAMFUNC
bool tunnel_riscv_debug_stream_ready(void)
{
    if (s_sample_prefetched)
        return true;
    if (g_trv_periodic_region_stream.paced_stream)
        return probex_board_info()->paced_stream->ready();
    if (!g_trv_periodic_region_stream.active || g_trv_periodic_region_stream.next_due_cycle == 0U) {
        return tunnel_riscv_debug_stream_active();
    }
    return (int64_t)(g_trv_periodic_region_stream.next_due_cycle - stream_now()) <=
           (int64_t)g_trv_periodic_region_stream.prepare_cycles;
}

PROBER_DEBUG_RAMFUNC
bool tunnel_riscv_debug_sample_buffered(void)
{
    return s_sample_prefetched != NULL;
}

void tunnel_riscv_debug_prefetch_samples(tunnel_reply_t *storage)
{
    if (g_trv_stream_abort_opcode != 0U || s_sample_overflow || g_trv_periodic_region_stream.paced_stream)
        return;
    if (!tunnel_riscv_debug_stream_active() || tunnel_riscv_debug_stream_abort_pending())
        return;
    if (s_sample_prefetched) {
        if (g_trv_periodic_region_stream.active && g_trv_periodic_region_stream.next_due_cycle != 0U &&
            (int64_t)(stream_now() - g_trv_periodic_region_stream.next_due_cycle) >= 0) {
            g_trv_periodic_region_stream.active = false;
            s_sample_overflow = true;
        }
        return;
    }
    if (g_trv_periodic_region_stream.active && tunnel_riscv_debug_stream_ready()) {
        s_sample_prefetch_start = g_trv_periodic_region_stream.next_sample;
        (void)emit_periodic_memory_region_dump_chunk(storage);
    } else if (g_trv_periodic_block_stream.active) {
        s_sample_prefetch_start = g_trv_periodic_block_stream.next_sample;
        (void)emit_periodic_memory_block_dump_chunk(storage);
    } else if (g_trv_periodic_stream.active) {
        s_sample_prefetch_start = g_trv_periodic_stream.next_sample;
        (void)emit_periodic_memory_dump_chunk(storage);
    } else {
        return;
    }
    s_sample_prefetched = storage;
}

PROBER_DEBUG_RAMFUNC
probex_status_t tunnel_riscv_debug_stream_continue(tunnel_reply_t *reply)
{
    if (g_trv_stream_abort_opcode != 0U) {
        uint8_t opcode = g_trv_stream_abort_opcode;
        uint8_t status = g_trv_stream_abort_status;

        /* Delivered once, and only after the stream is already stopped: the
         * host learns why the samples ended instead of waiting for a frame
         * that will never come. */
        g_trv_stream_abort_opcode = 0U;
        g_trv_stream_abort_status = 0U;
        if (opcode == RISCV_DEBUG_OP_WRITE_MEMORY_STREAM) {
            return finish_memory_write_stream(reply);
        }
        return trv_reply_status(reply, opcode, (probex_status_t)status);
    }
    if (s_sample_prefetched) {
        reply->opcode = s_sample_prefetched->opcode;
        reply->status = s_sample_prefetched->status;
        reply->body_length = s_sample_prefetched->body_length;
        memcpy(reply->body, s_sample_prefetched->body, reply->body_length);
        s_sample_prefetched = NULL;
        return (probex_status_t)reply->status;
    }
    if (s_sample_overflow) {
        s_sample_overflow = false;
        return trv_reply_status(reply, RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, PROBER_STATUS_OVERFLOW);
    }
    if (g_trv_periodic_region_stream.paced_stream) {
        return emit_paced_region_frame(reply);
    }
    return g_trv_periodic_block_stream.active  ? emit_periodic_memory_block_dump_chunk(reply) :
           g_trv_periodic_region_stream.active ? emit_periodic_memory_region_dump_chunk(reply) :
           g_trv_periodic_stream.active        ? emit_periodic_memory_dump_chunk(reply) :
                                             emit_memory_read_stream_chunk(reply);
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
