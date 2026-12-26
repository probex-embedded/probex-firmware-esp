// SPDX-License-Identifier: BSD-3-Clause
/* Drive the real paced planner, capture and drain against a pipelined SBA. */
#include <assert.h>
#include <stdio.h>
#include "riscv_debug_internal.h"
#include "board_hal.h"

static probex_paced_sample_set_t capture;
static probex_paced_sample_finish_t finish;
static uint64_t address, bus_data, reads[64];
static uint32_t config, pending, scans, nreads;
static const bool disabled;
static const uint32_t generation = 1;

uint32_t probex_pal_cycles_hz(void) { return 480000000; }
debug_transport_status_t debug_transport_get_status(void)
{
    return (debug_transport_status_t){.configured = true, .type = DEBUG_TRANSPORT_JTAG_GPIO,
                                      .clock_hz = 25000000, .generation = generation};
}

static void bus_read(void)
{
    const unsigned width = 1U << ((config >> SBCS_SBACCESS_SHIFT) & 7U);
    assert(nreads < sizeof reads / sizeof reads[0]);
    reads[nreads++] = address;
    bus_data = address ^ UINT64_C(0x13579bdf2468ace0);
    if (config & SBCS_SBAUTOINCREMENT) {
        address += width;
        if (g_rd_debug.info.sbasize == 32)
            address &= UINT32_MAX;
    }
}

/* Address and control writes are legal. No sample may write a data register. */
probex_status_t riscv_dtm_dmi_write(uint32_t reg, uint32_t value, uint8_t *ack)
{
    *ack = 0;
    switch (reg) {
    case DMI_DM_SBCS:
        config = value & ~(SBCS_SBERROR_MASK | SBCS_SBBUSYERROR);
        break;
    case DMI_DM_SBADDRESS1:
        address = ((uint64_t)value << 32) | (uint32_t)address;
        break;
    case DMI_DM_SBADDRESS0:
        address = (address & ~UINT64_C(0xffffffff)) | value;
        if (config & SBCS_SBREADONADDR)
            bus_read();
        break;
    default: assert(0 && "unexpected DMI write during sampling");
    }
    return PROBER_STATUS_OK;
}

probex_status_t riscv_dtm_dmi_read(uint32_t reg, uint32_t *data, uint8_t *ack)
{
    *ack = 0;
    switch (reg) {
    case DMI_DM_SBCS: *data = config; break;
    case DMI_DM_SBADDRESS0: *data = (uint32_t)address; break;
    case DMI_DM_SBDATA1: *data = bus_data >> 32; break;
    case DMI_DM_SBDATA0:
        *data = (uint32_t)bus_data;
        if (config & SBCS_SBREADONDATA)
            bus_read();
        break;
    default: assert(0 && "unexpected DMI read");
    }
    return PROBER_STATUS_OK;
}

static uint64_t scan(uint32_t low, uint32_t high, uint32_t idle)
{
    (void)idle;
    const uint32_t result = pending;
    const uint32_t reg = high >> 2;
    uint8_t ack;
    pending = 0;
    ++scans;
    switch (low & 3U) {
    case 0: assert(!low && !high); break;
    case 1: riscv_dtm_dmi_read(reg, &pending, &ack); break;
    case 2: riscv_dtm_dmi_write(reg, (low >> 2) | (high << 30), &ack); break;
    default: assert(0);
    }
    return JTAG_DMI_PACKED_VALID | ((uint64_t)result << 2);
}

probex_status_t riscv_dtm_dmi_pipeline_begin(riscv_dtm_dmi_pipeline_t *p)
{
    *p = (riscv_dtm_dmi_pipeline_t){0};
    p->stream.backend.scan_data_packed = scan;
    p->stream.drive_generation_source = &generation;
    p->stream.drive_generation = generation;
    p->stream.emergency_disabled = &disabled;
    return PROBER_STATUS_OK;
}

static probex_status_t start(const struct debug_transport_dmi_stream *stream, probex_paced_sample_set_t cb,
                             probex_paced_sample_finish_t drain, uint32_t size, uint32_t us, uint32_t count, uint16_t *frame)
{
    (void)stream; (void)size; (void)us; (void)count; (void)frame;
    capture = cb;
    finish = drain;
    return PROBER_STATUS_OK;
}

const probex_board_info_t *probex_board_info(void)
{
    static const probex_paced_stream_t paced = {.start_set = start};
    static const probex_board_info_t board = {.paced_stream = &paced};
    return &board;
}

uint64_t probex_esp_cycles64_now(void) { return 0; }
bool probex_transport_protocol_reset_pending(void) { return false; }
bool riscv_dtm_context_matches(uint32_t epoch) { return epoch == generation; }
void cjtag_gpio_bind_continuous_scanner(jtag_dmi_stream_backend_t *backend, bool periodic)
{
    (void)backend; (void)periodic;
}

/* The foreground backend uses the same DMI model, with a one-scan delay. */
void probex_watchdog_progress(void) {}
static bool keep_sampling(void) { return false; }

static void complete(riscv_dtm_dmi_pipeline_t *p, riscv_dtm_dmi_result_t *result)
{
    if (result)
        *result = (riscv_dtm_dmi_result_t){.valid = p->pending, .operation = p->pending_operation,
                                           .address = p->pending_address, .data = pending};
    p->pending = false;
}

void riscv_dtm_dmi_pipeline_abort(riscv_dtm_dmi_pipeline_t *p) { (void)p; }
probex_status_t riscv_dtm_dmi_pipeline_write(riscv_dtm_dmi_pipeline_t *p, uint32_t reg,
                                             uint32_t value, riscv_dtm_dmi_result_t *result)
{
    uint8_t ack;
    complete(p, result);
    p->pending = true;
    p->pending_address = reg;
    p->pending_operation = RISCV_DTM_DMI_OPERATION_WRITE;
    return riscv_dtm_dmi_write(reg, value, &ack);
}
probex_status_t riscv_dtm_dmi_pipeline_read(riscv_dtm_dmi_pipeline_t *p, uint32_t reg, riscv_dtm_dmi_result_t *result)
{
    uint8_t ack;
    complete(p, result);
    p->pending = true;
    p->pending_address = reg;
    p->pending_operation = RISCV_DTM_DMI_OPERATION_READ;
    return riscv_dtm_dmi_read(reg, &pending, &ack);
}
probex_status_t riscv_dtm_dmi_pipeline_finish(riscv_dtm_dmi_pipeline_t *p, riscv_dtm_dmi_result_t *result)
{
    complete(p, result);
    return PROBER_STATUS_OK;
}

probex_status_t riscv_dtm_dmi_pipeline_sample_batch(riscv_dtm_dmi_pipeline_t *p,
    const debug_dmi_sample_region_t *regions, uint8_t count, uint16_t words, uint8_t width,
    uint8_t *records, uint32_t stride, uint16_t samples, uint32_t period, bool *late)
{
    (void)p; (void)regions; (void)count; (void)words; (void)width;
    (void)records; (void)stride; (void)samples; (void)period; (void)late;
    return PROBER_STATUS_UNAVAILABLE;
}

static void exercise(unsigned bits, uint8_t width, uint32_t base, unsigned words, unsigned ranges,
                     unsigned expected_scans)
{
    const uint32_t bytes = words * width;
    const riscv_debug_sample_region_t plan[] = {
        {.address = base, .length = bytes, .access_size = width},
        {.address = 0x204d10, .length = bytes, .access_size = width},
    };
    /* Three sets exercise the delayed tail, the periodic check and stop. */
    uint16_t frame = 3;
    uint8_t samples[3][64] = {0};
    assert(bytes * ranges <= sizeof samples[0]);
    g_rd_debug.info.capabilities = RISCV_DEBUG_CAP_MEMORY_SBA;
    g_rd_debug.info.sbaccess_mask = 15;
    g_rd_debug.info.sbasize = bits;
    config = pending = scans = nreads = 0;
    address = bits > 32 ? UINT64_C(1) << 32 : 0;
    capture = NULL;
    finish = NULL;
    probex_status_t status = riscv_debug_paced_set_start(plan, ranges, 8 + ranges * bytes, 1000, 3, &frame);
    if (!expected_scans) {
        assert(status == PROBER_STATUS_UNAVAILABLE && !capture && !nreads);
        return;
    }
    assert(status == PROBER_STATUS_OK && capture && !nreads);
    for (unsigned i = 0; i < 3; ++i) {
        assert(capture(samples[i], 10000, i != 0) == PROBER_STATUS_OK);
        assert(nreads == (i + 1) * ranges * words);
    }
    const unsigned body_scans = scans;
    if (finish)
        assert(finish() == PROBER_STATUS_OK);
    assert(nreads == 3 * words * ranges);
    unsigned index = 0;
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned r = 0; r < ranges; ++r) {
            for (unsigned j = 0; j < words; ++j) {
                const uint64_t addr = plan[r].address + j * width;
                assert(reads[index++] == addr);
                const uint64_t value = addr ^ UINT64_C(0x13579bdf2468ace0);
                for (unsigned b = 0; b < width; ++b)
                    assert(samples[i][r * bytes + j * width + b] == (uint8_t)(value >> (8 * b)));
            }
        }
    }
    /* A streaming window skips the first optional SBCS check. */
    assert(body_scans == 3 * expected_scans - (finish != NULL));

    /* Boards without a paced engine use the foreground SBA reader. */
    if (width <= 4) {
        uint8_t records[3][72] = {0};
        uint16_t count = 3;
        nreads = 0;
        address = bits > 32 ? UINT64_C(1) << 32 : 0;
        assert(riscv_debug_sample_regions_sba(plan, ranges, width, &records[0][0], sizeof records[0],
                                              &count, 480000, NULL, NULL, keep_sampling, false) == PROBER_STATUS_OK);
        assert(count == 3 && nreads == index);
        for (unsigned i = 0; i < nreads; ++i)
            assert(reads[i] == plan[(i / words) % ranges].address + (i % words) * width);
        for (unsigned i = 0; i < count; ++i)
            for (unsigned b = 0; b < bytes * ranges; ++b)
                assert(records[i][8 + b] == samples[i][b]);
    }
}

int main(void)
{
    for (uint8_t width = 1; width <= 4; width *= 2) {
        const uint32_t end = UINT32_MAX - 5 * width + 1;
        exercise(32, width, end, 5, 1, 7);
        exercise(64, width, end - width, 5, 1, 7);
        exercise(64, width, end, 5, 1, 12);
        exercise(64, width, end, 5, 2, 20);
        exercise(64, width, end + width, 5, 1, 0);
    }
    exercise(33, 4, 0xfffffff8U, 2, 1, 6);
    exercise(64, 4, 0xfffffff8U, 2, 1, 6);
    exercise(64, 4, 0x204d10, 4, 1, 6);
    exercise(32, 4, 0x204d10, 16, 1, 18);
    exercise(64, 4, 0x204d10, 16, 1, 18);
    exercise(64, 8, 0xfffffff0U, 2, 1, 8);
    puts("Read-only paced SBA, address boundaries and scan counts passed");
}
