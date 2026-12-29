/* SPDX-License-Identifier: BSD-3-Clause */

#include <assert.h>
#include "riscv_debug_internal.h"

static bool bound, bad_tag, cancel;
static uint32_t data0, first_poll;
static unsigned commands, retries, clears, aborted, drains;
static uint32_t pending;
static uint32_t clock_hz = 1000000U;

debug_transport_status_t debug_transport_get_status(void)
{
    return (debug_transport_status_t){.configured = true, .type = DEBUG_TRANSPORT_JTAG_GPIO,
                                      .clock_hz = clock_hz, .generation = 7U};
}

/* The template PAL has no running cycle counter. */
uint32_t probex_pal_cycles_hz(void) { return 0U; }
bool probex_transport_protocol_reset_pending(void) { return false; }

bool riscv_dtm_packed_scope_active(void)
{
    return bound;
}

bool riscv_dtm_context_matches(uint32_t generation)
{
    return generation == 7U;
}

probex_status_t rd_pipeline_begin(riscv_dtm_dmi_pipeline_t *p)
{
    assert(bound && !p->active && !pending);
    p->active = true;
    return PROBER_STATUS_OK;
}

probex_status_t rd_pipeline_read(riscv_dtm_dmi_pipeline_t *p, uint32_t address, riscv_dtm_dmi_result_t *result)
{
    assert(p->active && !result);
    if (address == DMI_DM_DATA0) {
        assert(!pending);
    } else {
        assert(address == DMI_DM_ABSTRACTCS && pending == DMI_DM_COMMAND);
        if (cancel) {
            return PROBER_STATUS_CANCELLED;
        }
    }
    pending = address;
    return PROBER_STATUS_OK;
}

probex_status_t rd_pipeline_write(riscv_dtm_dmi_pipeline_t *p, uint32_t address, uint32_t value,
                                  riscv_dtm_dmi_result_t *result)
{
    assert(p->active);
    if (result) {
        assert(pending == DMI_DM_DATA0);
        *result = (riscv_dtm_dmi_result_t){.valid = true, .address = bad_tag ? 0U : DMI_DM_DATA0,
                                            .operation = RISCV_DTM_DMI_OPERATION_READ, .data = data0};
    }
    if (address == DMI_DM_COMMAND) {
        ++commands;
        data0 = value & 0xffffU;
    } else {
        assert(address == DMI_DM_DATA0 && value == 0x20001000U);
    }
    pending = address;
    return PROBER_STATUS_OK;
}

probex_status_t rd_pipeline_finish(riscv_dtm_dmi_pipeline_t *p, riscv_dtm_dmi_result_t *result)
{
    assert(p->active && pending == DMI_DM_ABSTRACTCS);
    *result = (riscv_dtm_dmi_result_t){.valid = true, .address = pending,
                                        .operation = RISCV_DTM_DMI_OPERATION_READ, .data = first_poll};
    p->active = false;
    pending = 0U;
    return PROBER_STATUS_OK;
}

void riscv_dtm_dmi_pipeline_abort(riscv_dtm_dmi_pipeline_t *p)
{
    ++aborted;
    p->active = false;
    pending = 0U;
}

probex_status_t riscv_dtm_dmi_read(uint32_t address, uint32_t *data, uint8_t *response)
{
    assert(!pending);
    *response = 0U;
    if (address == DMI_DM_ABSTRACTCS) {
        assert(first_poll == ABSTRACTCS_BUSY);
        ++retries;
        *data = 0U;
    } else {
        assert(address == DMI_DM_DATA0);
        ++drains;
        *data = data0;
    }
    return PROBER_STATUS_OK;
}

probex_status_t riscv_dtm_dmi_write(uint32_t address, uint32_t data, uint8_t *response)
{
    assert(address == DMI_DM_ABSTRACTCS && data == ABSTRACTCS_CMDERR_MASK);
    ++clears;
    *response = 0U;
    return PROBER_STATUS_OK;
}

int main(void)
{
    const uint16_t regs[] = {0x7b1, 0x1002, 0x1001};
    uint32_t out[3] = {0};
    riscv_debug_register_batch_t batch = {.generation = 7U, .read_snapshot = true};
    g_rd_debug.info.datacount = 1U;
    assert(!rd_capture_pipeline_available());
    bound = true;
    assert(rd_capture_pipeline_available());
    first_poll = ABSTRACTCS_BUSY;
    assert(rd_capture_registers(&batch, regs, out, 3U) == PROBER_STATUS_OK);
    assert(commands == 3U && retries == 3U && drains == 1U);
    assert(out[0] == regs[0] && out[1] == regs[1] && out[2] == regs[2]);

    const uint32_t address = 0x20001000U;
    first_poll = 0U;
    assert(rd_capture_command(0x1008U, &address, out) == PROBER_STATUS_OK && out[0] == regs[2]);
    bad_tag = true;
    assert(rd_capture_command(0x1009U, NULL, out) == PROBER_STATUS_IO_FAULT && out[0] == regs[2]);
    bad_tag = false;
    first_poll = 2U << 8;
    assert(rd_capture_registers(&batch, regs, out, 3U) == PROBER_STATUS_UNAVAILABLE);
    assert(commands == 6U && clears == 1U && drains == 1U);
    cancel = true;
    assert(rd_capture_registers(&batch, regs, out, 3U) == PROBER_STATUS_CANCELLED);
    assert(aborted == 1U && commands == 7U && drains == 1U);
    batch.generation++;
    assert(rd_capture_registers(&batch, regs, out, 3U) == PROBER_STATUS_INVALID_STATE);
    assert(commands == 7U);
    batch.generation = 7U;
    cancel = false;
    first_poll = 0U;
    const uint32_t clocks[] = {100000U, 500000U, 1000000U, 4000000U, 15000000U, 30000000U, 50000000U};
    for (unsigned i = 0U; i < sizeof(clocks) / sizeof(clocks[0]); ++i) {
        clock_hz = clocks[i];
        assert(rd_capture_registers(&batch, regs, out, 3U) == PROBER_STATUS_OK);
        assert(commands == 7U + 3U * (i + 1U) && drains == i + 2U);
        assert(out[0] == regs[0] && out[1] == regs[1] && out[2] == regs[2]);
    }
    return 0;
}
