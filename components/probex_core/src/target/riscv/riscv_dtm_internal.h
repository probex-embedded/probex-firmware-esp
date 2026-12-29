/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_RISCV_DTM_INTERNAL_H
#define PROBEX_RISCV_DTM_INTERNAL_H

#include "riscv_dtm.h"

#include <stddef.h>
#include <string.h>

#include "board_hal.h"
#include "cjtag_gpio.h"
#include "debug_transport.h"
#include "debug_transport_stream.h"
#include "jtag_gpio.h"
#include "probex_memory.h"
#include "probex_pal.h"
#include "probex_transport.h"
#include "probex_watchdog.h"
#include "wch_rvswd.h"
#include "wch_sdi.h"

#if defined(PROBEX_CJTAG_FRAME_SCAN)
#define DMI_FIXED_READ(reg) (((uint64_t)(reg) << 34U) | RISCV_DMI_OP_READ)
#define DMI_FIXED_WRITE(reg) (((uint64_t)(reg) << 34U) | RISCV_DMI_OP_WRITE)
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
/** Run an already-drained sequence of DMI control operations.
 * @param[in] tx Packed requests ending in a NOP.
 * @param[out] rx Packed responses including the trailing completion.
 * @param[in] count Frame count including NOP.
 * @return UNAVAILABLE before issue, or the checked DMI status.
 */
probex_status_t dtm_cjtag_control(const uint64_t *tx, uint64_t *rx, unsigned count);
/** Drain the last sample and its SBA status in a single bound scan.
 * @param[in,out] pipeline Active sample pipeline with a pending SBDATA0 read.
 * @param[out] last Final data response.
 * @param[out] sbcs Completion of the subsequent SBCS read.
 * @return Status of both DMI operations. No submitted operation is replayed.
 */
probex_status_t dtm_cjtag_finish_sample(riscv_dtm_dmi_pipeline_t *pipeline, riscv_dtm_dmi_result_t *last,
                                       riscv_dtm_dmi_result_t *sbcs);
#endif

#define RISCV_JTAG_MIN_IR_BITS 5U
#define RISCV_JTAG_IR_IDCODE 0x01U
#define RISCV_JTAG_IR_DTMCS  0x10U
#define RISCV_JTAG_IR_DMI    0x11U

#define RISCV_DTMCS_VERSION_MASK 0x0000000FUL
#define RISCV_DTMCS_ABITS_MASK   0x000003F0UL
#define RISCV_DTMCS_DMISTAT_MASK 0x00000C00UL
#define RISCV_DTMCS_IDLE_MASK    0x00007000UL
#define RISCV_DTMCS_DMIRESET     (1UL << 16)
#define RISCV_DTMCS_DMIHARDRESET (1UL << 17)

#define RISCV_DTM_VERSION_1                   1U
#define RISCV_DTM_MIN_ABITS                   7U
#define RISCV_DTM_MAX_ABITS                   32U
#define RISCV_DMI_OP_NOP                      0U
#define RISCV_DMI_OP_READ                     RISCV_DTM_DMI_OPERATION_READ
#define RISCV_DMI_OP_WRITE                    RISCV_DTM_DMI_OPERATION_WRITE
#define RISCV_DMI_DATA0                       0x04U
#define RISCV_DMI_ABSTRACTCS                  0x16U
#define RISCV_DMI_COMMAND                     0x17U
#define RISCV_DMI_ABSTRACTAUTO                0x18U
#define RISCV_DMI_SBCS                        0x38U
#define RISCV_DMI_SBDATA0                     0x3cU
#define RISCV_DMI_BASE_BITS                   34U
#define RISCV_DMI_FAST_ABITS                  7U
#define RISCV_DMI_MAX_SCAN_BITS               (RISCV_DMI_BASE_BITS + RISCV_DTM_MAX_ABITS)
#define RISCV_DMI_MAX_SCAN_BYTES              ((RISCV_DMI_MAX_SCAN_BITS + 7U) / 8U)
#define RISCV_DMI_FIRST_RESPONSE_FENCE_MIN_HZ 25000000U
#define RISCV_DMI_FINAL_RESPONSE_FENCE_HZ     36000000U


typedef struct riscv_dtm_context {
    riscv_dtm_info_t info;
    uint8_t tap_count;
    uint8_t idle_override;
    uint8_t current_ir; /* Zero means no cached DTM instruction. */
    uint8_t ir_bits;
    uint8_t active_tap; /* DR offset, in BYPASS bits from TDO. */
    uint8_t ir_offset;
    uint8_t dtm_ir_bits;
    uint8_t reserved;
} riscv_dtm_context_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_dtm_context_t, 32U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_dtm_context_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_context_t, tap_count, 24U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_dtm_context_t, reserved);

/* An IR admission also covers cached-IR DMI activity. Keep this outside the
 * reset context so invalidation cannot accidentally revive an old lease. */


extern riscv_dtm_context_t g_dtm;
extern uint8_t g_dtm_progbuf_setup_idle_floor;
extern uint8_t g_dtm_progbuf_finish_idle_floor;
extern bool g_dtm_progbuf_read_tail;
extern uint32_t g_dtm_activity_epoch;
extern bool g_dtm_rtt_sba_tail;
extern debug_transport_dmi_stream_t g_dtm_rtt_dmi_stream;
extern bool g_dtm_rtt_dmi_bound;
extern uint32_t g_dtm_rtt_dmi_idle;

bool dtm_address_is_valid(uint32_t address);
probex_status_t dtm_discover_dtm(void);
uint32_t dtm_dmi_additional_idle_cycles(void);
probex_status_t dtm_drain_busy_dmi(uint8_t *response, uint32_t *data);
bool dtm_fixed_dmi_scanner_eligible(void);
void dtm_record_busy_response(void);
probex_status_t dtm_reset_dmi_pipeline(uint32_t *dtmcs);
probex_status_t dtm_scan_dmi(uint8_t operation, uint32_t address, uint32_t data, uint8_t *response, uint32_t *response_data, uint32_t additional_idle_cycles);
probex_status_t dtm_scan_dmi_selected(uint8_t operation, uint32_t address, uint32_t data, uint8_t *response, uint32_t *response_data, uint32_t additional_idle_cycles);
probex_status_t dtm_scan_failure_status(void);
probex_status_t dtm_select_ir(uint8_t instruction);
probex_status_t dtm_stream_backend_bind(debug_transport_dmi_stream_t *stream, bool *stream_bound);
probex_status_t dtm_stream_complete_response(uint8_t response);
probex_status_t dtm_synchronize_transport(debug_transport_status_t *transport);

static __attribute__((always_inline)) inline probex_status_t stream_complete_response_fast(uint8_t response)
{
    if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS) {
        /* Keep the success bookkeeping equivalent to the slow/error path,
         * while avoiding a call/return on the overwhelmingly common case. */
        g_dtm.info.last_dmi_response = RISCV_DTM_DMI_RESPONSE_SUCCESS;
        g_dtm.info.dmistat = RISCV_DTM_DMI_RESPONSE_SUCCESS;
        return PROBER_STATUS_OK;
    }
    return dtm_stream_complete_response(response);
}
static __attribute__((always_inline)) inline probex_status_t stream_validate_response_fast(uint8_t response)
{
    if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS) {
        return PROBER_STATUS_OK;
    }
    return dtm_stream_complete_response(response);
}
PROBER_DEBUG_RAMFUNC
static __attribute__((always_inline)) inline bool stream_scan_41_packed_data(const debug_transport_dmi_stream_t *stream, jtag_dmi_scan_data_packed_fn_t scanner,
                                                                             uint32_t request_low, uint32_t request_high, uint32_t additional_idle_cycles,
                                                                             uint64_t *packed_response)
{
    uint64_t response;

    if (packed_response == NULL) {
        return false;
    }
    response = debug_transport_dmi_stream_scan_data_packed_bound_fast_inline(stream, scanner, request_low, request_high, additional_idle_cycles);
    if ((response & JTAG_DMI_PACKED_VALID) == 0U) {
        return false;
    }
    *packed_response = response;
    return true;
}

#endif
