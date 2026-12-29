// SPDX-License-Identifier: BSD-3-Clause
/* Exercise the 0x2D handler, stream registration and cancellation with
 * deterministic capture backends. No hardware or clock delays required. */
#include <assert.h>
#include <stdlib.h>
#include "tunnel_riscv_internal.h"
#include "probex_stream.h"

enum { ADDRESS = 0x204d14, FRAME = 16 };
static probex_board_info_t board;
static tunnel_reply_t reply;
static uint32_t hz, period, bytes, total, setup_cycles;
static unsigned word_calls, set_calls, region_calls, stops;
static probex_status_t word_status;
tunnel_workspace_t g_tunnel_workspace;
uint32_t g_trv_bound_generation;

const probex_board_info_t *probex_board_info(void) { return &board; }

debug_transport_status_t debug_transport_get_status(void)
{
    return (debug_transport_status_t){.configured = true, .type = DEBUG_TRANSPORT_JTAG_GPIO, .clock_hz = hz};
}

void probex_watchdog_progress(void) {}
uint32_t probex_pal_cycles_hz(void) { return 160000000U; }
uint64_t probex_esp_cycles64_now(void) { return UINT32_MAX - 1234U; }
bool probex_transport_protocol_reset_pending(void) { return false; }
size_t probex_transport_rx_peek(uint8_t **data) { (void)data; return 0; }

probex_status_t trv_reply_status(tunnel_reply_t *out, uint8_t opcode, probex_status_t status)
{
    out->opcode = opcode;
    out->status = status;
    out->body_length = 0;
    return status;
}

/* The shared stream dispatcher also links these operations. A uniform
 * 32-bit region must never issue a scalar read or a different dump. */
probex_status_t riscv_debug_read_memory(uint64_t addr, uint8_t width, uint8_t *data, size_t length)
{
    (void)addr; (void)width; (void)data; (void)length;
    abort();
}

probex_status_t riscv_debug_read_memory_sba(uint64_t addr, uint8_t width, uint8_t *data, size_t length)
{
    (void)addr; (void)width; (void)data; (void)length;
    abort();
}

probex_status_t riscv_debug_sample_memory_sba(uint64_t addr, uint8_t width, uint8_t *data, uint16_t count)
{
    (void)addr; (void)width; (void)data; (void)count;
    abort();
}

probex_status_t riscv_debug_sample_memory_block_sba(const riscv_debug_memory_block_plan_t *plan,
                                                   uint8_t *data, uint16_t count)
{
    (void)plan; (void)data; (void)count;
    abort();
}

probex_status_t riscv_debug_paced_word_start(uint64_t address, uint32_t us, uint32_t samples, uint16_t frame)
{
    assert(address == ADDRESS && bytes == 4 && us == period && samples == total && frame == FRAME);
    ++word_calls;
    return word_status;
}

probex_status_t riscv_debug_paced_sample_stop(void)
{
    ++stops;
    return PROBER_STATUS_OK;
}

static void check_region(const riscv_debug_sample_region_t *regions, uint8_t n, uint32_t size)
{
    assert(n == 1 && regions[0].address == ADDRESS && regions[0].length == bytes);
    assert(regions[0].access_size == 4 && size == 8 + bytes);
}

probex_status_t riscv_debug_paced_set_start(const riscv_debug_sample_region_t *regions, uint8_t n, uint32_t size,
                                           uint32_t us, uint32_t samples, uint16_t *frame)
{
    (void)regions; (void)n; (void)size; (void)us; (void)samples; (void)frame;
    ++set_calls;
    return PROBER_STATUS_OK;
}

#ifdef PROBEX_JTAG_FIXED_STREAM
/* Model a scanner with a 54-clock minimum. An unrepresentable period
 * returns zero for both short and long requests, as in the HAL contract. */
unsigned riscv_debug_fixed_clocks(uint32_t us)
{
    if (board.paced_stream == NULL)
        return 0;
    if (us == 0)
        return 54;
    const uint64_t ticks = (uint64_t)us * hz;
    if (us > 3000 || ticks % 1000000 || ticks / 1000000 < 54 || ticks / 1000000 > 8192)
        return 0;
    return (unsigned)(ticks / 1000000);
}

/* These capabilities are checked before the debug entry points above. */
static probex_status_t fixed(const struct debug_transport_dmi_stream *stream, uint32_t samples,
                             uint16_t frame, unsigned clocks, probex_word_drain_t drain)
{
    (void)stream; (void)samples; (void)frame; (void)clocks; (void)drain;
    abort();
}

static probex_status_t set(const struct debug_transport_dmi_stream *stream, probex_paced_sample_set_t capture,
                           probex_paced_sample_finish_t finish, uint32_t size, uint32_t us, uint32_t samples,
                           uint16_t *frame)
{
    (void)stream; (void)capture; (void)finish; (void)size; (void)us; (void)samples; (void)frame;
    abort();
}
#endif

probex_status_t riscv_debug_sample_regions_sba(const riscv_debug_sample_region_t *regions, uint8_t n, uint8_t width,
    uint8_t *records, uint32_t size, uint16_t *count, uint64_t cycles, uint64_t *deadline, bool *late,
    bool (*yield_requested)(void), bool buffered)
{
    (void)deadline; (void)late; (void)yield_requested;
    check_region(regions, n, size);
    assert(width == 4 && cycles == (uint64_t)period * probex_pal_cycles_hz() / 1000000U);
    assert(*count == (buffered ? total : (period == 0 ? FRAME : 1U)));
    for (unsigned i = 0; i < *count; ++i) {
        probex_store_le64(records + i * size, probex_pal_cycles_now() + setup_cycles + i * cycles);
        probex_store_le32(records + i * size + 8, 0x80ff1234U);
    }
    ++region_calls;
    return PROBER_STATUS_OK;
}

static probex_status_t start(unsigned us, unsigned words, unsigned samples)
{
    uint8_t body[31] = {1};
    period = us;
    bytes = words * 4;
    total = samples;
    word_calls = set_calls = region_calls = stops = 0;
    probex_store_le32(body + 3, period);
    probex_store_le32(body + 7, total);
    probex_store_le16(body + 11, FRAME);
    probex_store_le64(body + 15, ADDRESS);
    probex_store_le32(body + 23, bytes);
    body[27] = 4;
    const tunnel_frame_t req = {.opcode = RISCV_DEBUG_OP_PERIODIC_REGION_DUMP, .body = body, .body_length = sizeof(body)};
    reply = (tunnel_reply_t){0};
    return trv_handle_periodic_memory_region_dump(&req, &reply, PROBER_MAX_WIRE_PAYLOAD);
}

static void idle(void)
{
    assert(!tunnel_riscv_debug_stream_active() && !tunnel_riscv_debug_paced_sample_active());
    assert(probex_stream_tunnel() == 0);
}

static void cancel(bool paced)
{
    assert(reply.deferred == paced && tunnel_riscv_debug_paced_sample_active() == paced);
    assert(probex_stream_is_active() == paced);
    /* Timed SBA returns its first record immediately. Free-running SBA
     * must retain full frames, including after a timed stream is stopped. */
    const unsigned completed = paced ? 0U : (period == 0 ? FRAME : 1U);
    if (!paced) {
        assert(region_calls == 1 && probex_load_le16(reply.body + 12) == completed);
        assert(probex_load_le32(reply.body + 16) == bytes && probex_load_le32(reply.body + 28) == 0x80ff1234U);
    }
    const tunnel_frame_t stop = {.opcode = RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM};
    assert(trv_handle_cancel_memory_stream(&stop, &reply) == PROBER_STATUS_OK);
    assert(stops == paced && probex_load_le64(reply.body) == completed);
    idle();
}

static void region(unsigned us, unsigned words, unsigned samples)
{
    assert(start(us, words, samples) == PROBER_STATUS_OK);
    assert(!word_calls && !set_calls && !g_trv_periodic_region_stream.buffered_paced);
    cancel(false);
}

#ifdef PROBEX_JTAG_FIXED_STREAM
static void stream(unsigned us)
{
    assert(start(us, 1, 0) == PROBER_STATUS_OK);
    assert(word_calls == 1 && !region_calls && !set_calls);
    cancel(true);
}

static void reject(unsigned us)
{
    assert(start(us, 1, 0) == PROBER_STATUS_INVALID_ARGUMENT);
    assert(!word_calls && !region_calls && !set_calls);
    idle();
}
#endif

/* Simulate the time from dispatch to the first SBA timestamp. Check both
 * sides of the readiness boundary without depending on wall-clock timing. */
static void check_prepare(unsigned us, unsigned samples, unsigned setup_us, unsigned lead_us)
{
    const uint32_t ticks = probex_pal_cycles_hz() / 1000000U;
    setup_cycles = setup_us * ticks;
    assert(start(us, 2, samples) == PROBER_STATUS_OK);
    assert(probex_load_le64(reply.body + RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER) ==
           probex_pal_cycles_now() + setup_cycles);
    g_trv_periodic_region_stream.next_due_cycle = probex_pal_cycles_now() + lead_us * ticks + 1U;
    assert(!tunnel_riscv_debug_stream_ready());
    --g_trv_periodic_region_stream.next_due_cycle;
    assert(tunnel_riscv_debug_stream_ready());
    cancel(false);
    setup_cycles = 0U;
}

int main(void)
{
    hz = 1000000;
    check_prepare(5000, 0, 800, 1050);
    check_prepare(1000, 8, 900, 1000); /* cap at one period */
    hz = 10000000;
    check_prepare(5000, 8, 20, 270); /* remeasure after a slow stream */
#ifdef PROBEX_JTAG_FIXED_STREAM
    const probex_paced_stream_t paced = {.start_fixed = fixed, .start_set = set, .slot_bytes = 4092};
    board.paced_stream = &paced;
#endif
    region(10000, 1, 0);
    region(2000, 1, 0);
    region(1000, 1, 0);
    region(1000, 1, 8);
    region(1000, 2, 0);
    region(500, 2, 0);
#ifdef PROBEX_JTAG_FIXED_STREAM
    stream(0);
    stream(500);
    stream(8);
    reject(5);
    stream(819);
    region(820, 1, 0);

    /* A short finite dump must still be delivered as one fixed batch. */
    assert(start(8, 1, 8) == PROBER_STATUS_OK);
    assert(!word_calls && !set_calls && region_calls == 1 && !reply.deferred);
    assert(probex_load_le16(reply.body + 12) == 8);
    idle();

    /* The board advertises a set sampler too. Never replace a failed
     * fast stream with a set or foreground capture. */
    word_status = PROBER_STATUS_UNAVAILABLE;
    assert(start(8, 1, 0) == PROBER_STATUS_UNAVAILABLE);
    assert(word_calls == 1 && !set_calls && !region_calls);
    idle();
    assert(start(0, 1, 0) == PROBER_STATUS_UNAVAILABLE);
    assert(word_calls == 1 && !set_calls && !region_calls);
    idle();
    word_status = PROBER_STATUS_IO_FAULT;
    assert(start(8, 1, 0) == PROBER_STATUS_IO_FAULT);
    assert(word_calls == 1 && !set_calls && !region_calls);
    idle();
    word_status = PROBER_STATUS_OK;

    hz = 20000000;
    stream(5);
    hz = 5000000;
    stream(1000);
    hz = 4000000;
    stream(2048);
    region(2049, 1, 0);
    hz = 1000000;
    stream(3000);
    region(3001, 1, 0);
    hz = 2500000;
    reject(25);
    board.paced_stream = NULL;
#endif
    /* ESP32-C6 ships without a fixed-word engine. */
    hz = 10000000;
    region(1000, 1, 0);
    region(100, 1, 0);
    region(0, 1, 0);
    region(0, 2, 0);
}
