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
#ifdef PROBEX_SWD_DIAGNOSTICS
#include "swd_diag.h"
#endif
#include "probex_pin_arbiter.h"
#include "probex_transport.h"
#include "tunnel_riscv_debug.h"
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
#include "tunnel_gpio.h"
#endif

#define ARM_DAP_MEMORY_BODY_SIZE 12U
#define ARM_MEM_FLAG_APV2 1U
#define ARM_MEM_FLAG_TAR_HIGH 2U
#define ARM_CORE_BATCH_MAX       16U
#define ARM_CORE_READ_MAX        32U
#define ARM_CORE_DHCSR           0xe000edf0U
#define ARM_CORE_DCRSR           0xe000edf4U
#define ARM_CORE_DCRDR           0xe000edf8U
#define ARM_CORE_MVFR1           0xe000ef44U
#define ARM_CORE_MVFR0           0xe000ef40U
#define ARM_CORE_CPUID           0xe000ed00U
#define ARM_CORE_PFR1            0xe000ed44U
#define ARM_CORE_S_SDE           (1U << 20U)
#define ARM_CORE_S_HALT          (1U << 17U)
#define ARM_CORE_S_REGRDY        (1U << 16U)

#define ARM_DFP_BATCH_VERSION        1U
#define ARM_DFP_BATCH_MAX_OPS       64U
#define ARM_DFP_BATCH_MAX_US     20000U
#define ARM_DFP_CAP_SWJ_OUT       0x01U
#define ARM_DFP_CAP_SWD_IN        0x02U
#define ARM_DFP_CAP_JTAG          0x04U
#define ARM_DFP_CAP_DAP           0x08U
#define ARM_DFP_CAP_MEM_AP        0x10U
#define ARM_DFP_CAP_SWD_DIAG      0x20U
#define ARM_DFP_REQUEST_DIAG      0x80U
#define ARM_DFP_REQUEST_RECOVERY  0xc0U
#define ARM_DFP_CAP_SWD_RECOVERY  0x0400U
#define ARM_DFP_BATCH_EXIT        14U
#define ARM_DFP_CAP_JTAG_IDLE     0x20U
#define ARM_DFP_CAP_REG_ACCESS    0x40U
#define ARM_DFP_CAP_IGNORE_FAULT  0x80U
#define ARM_DFP_CAP_TARGET_SELECT 0x100U
#define ARM_DFP_CAP_APV2          0x200U
#define ARM_DFP_CAP_JTAG_CHAIN   0x0400U
#define ARM_DFP_CAP_EXT_MEM      0x0800U
#define ARM_DFP_CAP_SWJ_PINS     0x1000U
#ifdef PROBEX_ENABLE_ARM_NATIVE_DEBUG
#define ARM_DFP_CAP_NATIVE      0x2000U
#else
#define ARM_DFP_CAP_NATIVE      0U
#endif
#define ARM_DFP_CAP_CORE_READ32 0x4000U
#define ARM_DFP_CAP_JTAG_CORE_WAIT 0x8000U
#define ARM_DFP_CAP_SWD_APV2_READ  0x8000U
#define ARM_DFP_OP_SWJ_OUT           1U
#define ARM_DFP_OP_SWD_IN            2U
#define ARM_DFP_OP_JTAG              3U
#define ARM_DFP_OP_DAP               4U
#define ARM_DFP_OP_MEM_AP            5U
#define ARM_DFP_OP_REG_ACCESS        6U
#define ARM_DFP_OP_TARGET_SELECT     7U
#define ARM_DFP_OP_APV2              8U
#define ARM_DFP_OP_EXT_MEM           9U
#define ARM_DFP_OP_IGNORE_FAULT   0x80U
#define ARM_DFP_BATCH_HEADER_SIZE    8U
#define ARM_DFP_BATCH_RESULT_SIZE   12U
#define ARM_DFP_DAP_READ          0x02U
#define ARM_DFP_DAP_FLAGS         0x1FU
#define ARM_DFP_TRANSPORT_SWD        3U
#define ARM_DFP_TRANSPORT_JTAG       4U
#define ARM_SWJ_PIN_CLOCK         0x01U
#define ARM_SWJ_PIN_TRST          0x40U
#define ARM_SWJ_PIN_RESET         0x80U

typedef struct arm_dfp_op {
    const uint8_t *data;
    uint16_t clocks;
    uint8_t kind;
    bool ignore_fault;
} arm_dfp_op_t;

static uint8_t s_swj_transport;
static bool s_swj_attached;
static bool s_swj_clock_high;

static probex_status_t reply_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status)
{
    reply->opcode = opcode;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

static probex_status_t handle_get_dfp_caps(const probex_session_t *session, const tunnel_frame_t *request,
                                          tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
    /* The empty query stays byte-for-byte v1 for existing hosts. */
    const bool extended = request->body_length == 1U && request->body[0] == 2U;
    if (!extended && request->body_length != 0U)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    if (tunnel_response_limit(session) < 12U)
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);

    reply_status(reply, opcode, PROBER_STATUS_OK);
    reply->body[0] = extended ? 2U : ARM_DFP_BATCH_VERSION;
    reply->body[1] = ARM_DFP_BATCH_MAX_OPS;
    const probex_board_info_t *board = probex_board_info();
    const uint16_t logical = ARM_DFP_CAP_MEM_AP | ARM_DFP_CAP_REG_ACCESS | ARM_DFP_CAP_IGNORE_FAULT |
        ARM_DFP_CAP_APV2 | ARM_DFP_CAP_EXT_MEM | ARM_DFP_CAP_NATIVE |
        (board->arm_core_banked_reads ? ARM_DFP_CAP_CORE_READ32 : 0U);
    const bool gpio = probex_board_debug_gpio_available();
    const uint16_t swd = board->swd_max_clock_hz
        ? ARM_DFP_CAP_SWJ_OUT | ARM_DFP_CAP_SWD_IN | ARM_DFP_CAP_DAP | ARM_DFP_CAP_TARGET_SELECT |
            ARM_DFP_CAP_SWD_APV2_READ | ARM_DFP_CAP_SWD_DIAG | ARM_DFP_CAP_SWD_RECOVERY |
            (gpio ? ARM_DFP_CAP_SWJ_PINS : 0U) | logical : 0U;
    const uint16_t jtag = board->arm_jtag_max_clock_hz && gpio
        ? ARM_DFP_CAP_SWJ_OUT | ARM_DFP_CAP_JTAG | ARM_DFP_CAP_JTAG_IDLE | ARM_DFP_CAP_JTAG_CHAIN |
            ARM_DFP_CAP_SWJ_PINS | logical |
            (board->arm_core_banked_reads ? ARM_DFP_CAP_JTAG_CORE_WAIT : 0U) : 0U;
    /* GET_DFP_CAPS v2 only. Bits 0/1 and 2/3 are MEM read/write on
     * SWD and JTAG. Bit 4 is TAR_HIGH. Bits 5/6 are RTT on SWD/JTAG.
     * An attached JTAG-DP must also speak protocol v1 before APv2 access. */
    const uint16_t block = (swd ? 0x23U : 0U) | (jtag ? 0x4cU : 0U) |
                           ((swd || jtag) ? 0x10U : 0U);
    probex_store_le16(reply->body + 2U, extended ? block : 0U);
    probex_store_le16(reply->body + 4U, swd);
    probex_store_le16(reply->body + 6U, jtag);
    probex_store_le32(reply->body + 8U, ARM_DFP_BATCH_MAX_US);
    reply->body_length = 12U;
    return PROBER_STATUS_OK;
}

static bool dfp_logical_dap(uint8_t kind)
{
    return kind == ARM_DFP_OP_MEM_AP || kind == ARM_DFP_OP_REG_ACCESS ||
        kind == ARM_DFP_OP_APV2 || kind == ARM_DFP_OP_EXT_MEM;
}

static probex_status_t parse_dfp_batch(const tunnel_frame_t *request, unsigned count, uint32_t hz, bool jtag,
                                      arm_dfp_op_t ops[ARM_DFP_BATCH_MAX_OPS])
{
    const uint8_t *at = request->body + ARM_DFP_BATCH_HEADER_SIZE;
    const uint8_t *const end = request->body + request->body_length;
    uint32_t clocks = 0U;
    const unsigned transfer_clocks = jtag ? arm_jtag_batch_clock_unit() : ARM_DAP_BATCH_TRANSFER_CLOCKS;

    for (unsigned i = 0U; i < count; ++i) {
        if (end - at < 2)
            return PROBER_STATUS_LENGTH_MISMATCH;
        const uint8_t encoded_kind = *at++;
        const uint8_t kind = encoded_kind & ~ARM_DFP_OP_IGNORE_FAULT;
        const uint8_t length = *at++;
        if (end - at < length)
            return PROBER_STATUS_LENGTH_MISMATCH;

        arm_dfp_op_t *const op = &ops[i];
        op->kind = kind;
        op->data = at;
        op->ignore_fault = (encoded_kind & ARM_DFP_OP_IGNORE_FAULT) != 0U;
        if (op->ignore_fault && kind != ARM_DFP_OP_MEM_AP && kind != ARM_DFP_OP_REG_ACCESS)
            return PROBER_STATUS_INVALID_ARGUMENT;
        if ((jtag && (kind == ARM_DFP_OP_SWD_IN || kind == ARM_DFP_OP_DAP || kind == ARM_DFP_OP_TARGET_SELECT)) ||
            (!jtag && kind == ARM_DFP_OP_JTAG))
            return PROBER_STATUS_UNAVAILABLE;
        switch (kind) {
        case ARM_DFP_OP_SWJ_OUT:
        case ARM_DFP_OP_SWD_IN:
        case ARM_DFP_OP_JTAG:
            if (length != (kind == ARM_DFP_OP_SWJ_OUT ? 9U : kind == ARM_DFP_OP_JTAG ? 10U : 1U))
                return PROBER_STATUS_LENGTH_MISMATCH;
            if (at[0] == 0U || at[0] > 64U || (kind == ARM_DFP_OP_JTAG && at[1] > 1U))
                return PROBER_STATUS_INVALID_ARGUMENT;
            op->clocks = at[0];
            break;
        case ARM_DFP_OP_DAP:
            if (length != 8U)
                return PROBER_STATUS_LENGTH_MISMATCH;
            if ((at[0] & ~ARM_DFP_DAP_FLAGS) != 0U || at[1] || at[2] || at[3])
                return PROBER_STATUS_INVALID_ARGUMENT;
            if ((at[0] & ARM_DFP_DAP_READ) != 0U && probex_load_le32(at + 4U) != 0U)
                return PROBER_STATUS_INVALID_ARGUMENT;
            op->clocks = ARM_DAP_BATCH_TRANSFER_CLOCKS;
            break;
        case ARM_DFP_OP_MEM_AP: {
            if (length != 12U)
                return PROBER_STATUS_LENGTH_MISMATCH;
            const unsigned width = at[1];
            if ((width != 8U && width != 16U && width != 32U) || at[2] > 1U || at[3])
                return PROBER_STATUS_INVALID_ARGUMENT;
            const uint32_t address = probex_load_le32(at + 4U);
            const uint32_t value = probex_load_le32(at + 8U);
            if ((address & (width / 8U - 1U)) || (at[2] && value) ||
                value > (UINT32_MAX >> (32U - width)))
                return PROBER_STATUS_INVALID_ARGUMENT;
            op->clocks = op->ignore_fault ? ARM_DAP_BATCH_MEM_RECOVERY_CLOCKS : ARM_DAP_BATCH_MEM_CLOCKS;
            op->clocks += 3U * ARM_DAP_BATCH_TRANSFER_CLOCKS;
            if (arm_dap_tar_high_needs_clear(at[0]))
                op->clocks += ARM_DAP_BATCH_CLEAR_TAR_CLOCKS;
            break;
        }
        case ARM_DFP_OP_REG_ACCESS: {
            if (length != 8U)
                return PROBER_STATUS_LENGTH_MISMATCH;
            const uint8_t flags = at[0];
            const bool ap = (flags & 1U) != 0U;
            if ((flags & ~3U) != 0U || at[3] || (at[2] & 3U) ||
                (!ap && (at[1] || at[2] > 12U)) ||
                ((flags & ARM_DFP_DAP_READ) != 0U && probex_load_le32(at + 4U) != 0U))
                return PROBER_STATUS_INVALID_ARGUMENT;
            const bool jtag_abort = jtag && flags == 0U && at[2] == 0U;
            op->clocks = ap || jtag_abort ? ARM_DAP_BATCH_REG_CLOCKS :
                (jtag ? 2U : 1U) * ARM_DAP_BATCH_TRANSFER_CLOCKS;
            if (op->ignore_fault)
                op->clocks += ARM_DAP_BATCH_REG_RECOVERY_CLOCKS - ARM_DAP_BATCH_REG_CLOCKS;
            break;
        }
        case ARM_DFP_OP_TARGET_SELECT: {
            if (length != 8U)
                return PROBER_STATUS_LENGTH_MISMATCH;
            const uint32_t targetsel = probex_load_le32(at);
            if (!(targetsel & 1U) || targetsel == UINT32_MAX || at[4] > 1U || at[5] || at[6] || at[7])
                return PROBER_STATUS_INVALID_ARGUMENT;
            op->clocks = at[4] ? ARM_DAP_BATCH_TARGET_WAKE_CLOCKS : ARM_DAP_BATCH_TARGET_CLOCKS;
            break;
        }
        case ARM_DFP_OP_APV2: {
            if (length != 16U)
                return PROBER_STATUS_LENGTH_MISMATCH;
            const uint64_t address = probex_load_le64(at + 4U);
            if (at[0] > 1U || at[1] || at[2] || at[3] || (address & 3U) ||
                (address >> 52U) || (at[0] && probex_load_le32(at + 12U)))
                return PROBER_STATUS_INVALID_ARGUMENT;
            op->clocks = ARM_DAP_BATCH_APV2_CLOCKS;
            break;
        }
        case ARM_DFP_OP_EXT_MEM: {
            if (length != 28U)
                return PROBER_STATUS_LENGTH_MISMATCH;
            const unsigned architecture = at[0];
            const unsigned width = at[1];
            if ((architecture != 5U && architecture != 6U) ||
                (width != 8U && width != 16U && width != 32U && width != 64U) || at[2] > 1U || at[3])
                return PROBER_STATUS_INVALID_ARGUMENT;
            const uint64_t ap = probex_load_le64(at + 4U);
            const uint64_t address = probex_load_le64(at + 12U);
            const uint64_t value = probex_load_le64(at + 20U);
            if ((architecture == 5U ? ap > 255U : (ap & 0xfffU) || (ap >> 52U)) ||
                (address & (width / 8U - 1U)) || (at[2] && value) ||
                value > (UINT64_MAX >> (64U - width)))
                return PROBER_STATUS_INVALID_ARGUMENT;
            op->clocks = ARM_DAP_BATCH_EXT_MEM_CLOCKS + 3U * ARM_DAP_BATCH_TRANSFER_CLOCKS;
            break;
        }
        default:
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        if (jtag && dfp_logical_dap(kind)) {
            op->clocks = (op->clocks / ARM_DAP_BATCH_TRANSFER_CLOCKS) * transfer_clocks;
        } else if (!jtag && dfp_logical_dap(kind) &&
                   (kind != ARM_DFP_OP_REG_ACCESS || (at[0] & 1U))) {
            op->clocks += ARM_DAP_BATCH_TRANSFER_CLOCKS;
        }
        clocks += op->clocks;
        at += length;
    }
    if (at != end)
        return PROBER_STATUS_LENGTH_MISMATCH;
    if ((uint64_t)clocks * 1000000U > (uint64_t)hz * ARM_DFP_BATCH_MAX_US)
        return PROBER_STATUS_TIMEOUT;
    return PROBER_STATUS_OK;
}

static probex_status_t dfp_wire_safety(void)
{
    if (probex_transport_protocol_reset_pending())
        return PROBER_STATUS_CANCELLED;
    if (!probex_board_voltage_matched_for_debug())
        return PROBER_STATUS_SAFETY_INTERLOCK;
    return PROBER_STATUS_OK;
}

static probex_status_t execute_dfp_dap_op(const arm_dfp_op_t *op, bool jtag, arm_dap_apv2_cache_t *cache,
                                         arm_dap_batch_result_t *result, uint64_t *value)
{
    const uint8_t *data = op->data;
    if (op->kind == ARM_DFP_OP_DAP) {
        uint32_t word = probex_load_le32(data + 4U);
        const probex_status_t status = arm_dap_batch_word(data[0], &word, &result->ack);
        if ((data[0] & ARM_DFP_DAP_READ) != 0U)
            *value = word;
        return status;
    }
    if (op->kind == ARM_DFP_OP_MEM_AP) {
        uint32_t word = probex_load_le32(data + 8U);
        const probex_status_t status = arm_dap_batch_memory(jtag, data[0], data[1], probex_load_le32(data + 4U),
                                                           data[2] != 0U, &word, op->ignore_fault, result);
        *value = word;
        return status;
    }
    if (op->kind == ARM_DFP_OP_REG_ACCESS) {
        uint32_t word = probex_load_le32(data + 4U);
        const probex_status_t status = arm_dap_batch_register(jtag, data[0], data[1], data[2], &word,
                                                             op->ignore_fault, result);
        *value = word;
        return status;
    }
    if (op->kind == ARM_DFP_OP_TARGET_SELECT)
        return arm_dap_batch_select_target(probex_load_le32(data), data[4] != 0U, value, &result->ack);
    if (op->kind == ARM_DFP_OP_APV2) {
        uint32_t word = probex_load_le32(data + 12U);
        const probex_status_t status = arm_dap_batch_apv2_cached(jtag, data[0] != 0U,
            probex_load_le64(data + 4U), &word, result, cache);
        *value = word;
        return status;
    }
    if (op->kind == ARM_DFP_OP_EXT_MEM) {
        const arm_dap_extended_mem_t request = {
            .ap = probex_load_le64(data + 4U),
            .address = probex_load_le64(data + 12U),
            .architecture = data[0],
            .width = data[1],
            .read = data[2] != 0U,
        };
        *value = probex_load_le64(data + 20U);
        return arm_dap_batch_extended_mem(jtag, &request, value, result);
    }
    const bool drive = op->kind == ARM_DFP_OP_SWJ_OUT;
    const uint64_t bits = drive ? probex_load_le64(data + 1U) : 0U;
    const bool ok = probex_swd_sequence(data[0], drive, bits, drive ? NULL : value);
    const probex_status_t safety = dfp_wire_safety();
    return safety != PROBER_STATUS_OK ? safety : ok ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
}

static uint64_t dfp_jtag_tms(const arm_dfp_op_t *op)
{
    return op->kind == ARM_DFP_OP_JTAG
        ? (op->data[1] ? UINT64_MAX : 0U) : probex_load_le64(op->data + 1U);
}

static probex_status_t check_dfp_jtag_batch(const arm_dfp_op_t *ops, unsigned count, bool attached)
{
    jtag_tap_state_t state = arm_jtag_raw_state();
    for (unsigned i = 0U; i < count; ++i) {
        const arm_dfp_op_t *op = &ops[i];
        if (dfp_logical_dap(op->kind)) {
            if (!attached)
                return PROBER_STATUS_NOT_CONFIGURED;
            if (state != JTAG_TAP_RUN_TEST_IDLE)
                return PROBER_STATUS_INVALID_STATE;
        } else if (attached) {
            state = jtag_tap_follow_tms(state, dfp_jtag_tms(op), op->data[0]);
        }
    }
    return PROBER_STATUS_OK;
}

static probex_status_t execute_dfp_jtag_op(const arm_dfp_op_t *op, uint32_t hz, bool attached, uint64_t *value)
{
    const uint8_t *data = op->data;
    const unsigned count = data[0];
    const bool capture = op->kind == ARM_DFP_OP_JTAG;
    const uint64_t tms = dfp_jtag_tms(op);
    uint64_t tms_left = tms;
    uint64_t tdi = capture ? probex_load_le64(data + 2U) : 0U;
    uint8_t cycles[16] = {0U};
    uint8_t tdo[8] = {0U};
    for (unsigned bit = 0U; bit < count; ++bit) {
        const unsigned pair = ((tms_left & 1U) << 1U) | (tdi & 1U);
        cycles[bit / 4U] |= (uint8_t)(pair << (2U * (bit % 4U)));
        tms_left >>= 1U;
        tdi >>= 1U;
    }
    const bool ok = attached ? debug_transport_jtag_execute(cycles, tdo, count) :
        probex_board_jtag_execute(cycles, tdo, count, probex_board_jtag_half_period_cycles(hz), hz);
    const probex_status_t safety = dfp_wire_safety();
    if (safety != PROBER_STATUS_OK)
        return safety;
    if (!ok)
        return PROBER_STATUS_IO_FAULT;
    if (attached)
        arm_jtag_note_raw(tms, count);
    if (capture)
        *value = probex_load_le64(tdo) & (UINT64_MAX >> (64U - count));
    return PROBER_STATUS_OK;
}

static bool start_dfp_wire(uint32_t hz, bool jtag, bool attached)
{
    if (jtag)
        return attached || probex_wire_arm_jtag_start(hz);
    return probex_swd_start_sequence(hz);
}

static void stop_dfp_wire(bool jtag)
{
    /* On ESP the engine task owns the wire; IDF teardown may wait on RTOS. */
#ifndef ESP_PLATFORM
    const uint32_t irq = probex_pal_irq_lock();
#endif
    if (jtag)
        probex_board_debug_pins_release();
    else
        probex_swd_stop();
#ifndef ESP_PLATFORM
    probex_pal_irq_unlock(irq);
#endif
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
void tunnel_arm_release_swj_pins(void)
{
    if (!s_swj_transport)
        return;
    const bool jtag = s_swj_transport == ARM_DFP_TRANSPORT_JTAG;
    const bool attached = s_swj_attached;
    const bool lower_clock = s_swj_clock_high;
    s_swj_transport = 0U;
    s_swj_attached = false;
    s_swj_clock_high = false;
    bool parked = true;
    if (lower_clock && (!attached || arm_jtag_active()) && dfp_wire_safety() == PROBER_STATUS_OK) {
        const uint32_t irq = probex_pal_irq_lock();
        uint8_t sample = 0U;
        parked = !probex_transport_protocol_reset_pending() &&
            probex_board_swj_pins(jtag, 0U, ARM_SWJ_PIN_CLOCK, &sample) &&
            (sample & ARM_SWJ_PIN_CLOCK) == 0U;
        probex_pal_irq_unlock(irq);
    }
    if (!attached)
        stop_dfp_wire(jtag);
    else if (arm_jtag_active()) {
        if (!parked || dfp_wire_safety() != PROBER_STATUS_OK
#ifdef PROBEX_PLUS_SCAN
            || !probex_wire_arm_jtag_start(debug_transport_get_status().clock_hz)
#endif
        )
            debug_transport_release();
    }
}

static uint8_t arm_swj_drive_mask(bool jtag)
{
    const probex_board_info_t *board = probex_board_info();
    const uint32_t hz = jtag ? board->arm_jtag_max_clock_hz : board->swd_max_clock_hz;
    if (!hz || !probex_board_debug_gpio_available())
        return 0U;
    return (jtag ? 7U : 3U) |
#ifndef ESP_PLATFORM
           (jtag && board->jtag_trst_supported ? ARM_SWJ_PIN_TRST : 0U) |
#endif
           (board->target_reset_supported ? ARM_SWJ_PIN_RESET : 0U);
}

static probex_status_t swj_pins_sample(bool jtag, uint8_t output, uint8_t select, bool reset_supported,
                                      uint8_t *sample, bool *reset_changed)
{
    bool before = false;
    bool asserted = false;
    const uint32_t irq = probex_pal_irq_lock();
    if (probex_transport_protocol_reset_pending()) {
        probex_pal_irq_unlock(irq);
        return PROBER_STATUS_CANCELLED;
    }
    bool success = !reset_supported || probex_board_target_reset(0U, &before);
    asserted = before;
    if (success && reset_supported && (select & ARM_SWJ_PIN_RESET)) {
        const uint8_t operation = (output & ARM_SWJ_PIN_RESET) != 0U ? 2U : 1U;
        success = probex_board_target_reset(operation, &asserted);
    }
    success = success && probex_board_swj_pins(jtag, output, select & ~ARM_SWJ_PIN_RESET, sample);
    if (success && reset_supported && !asserted)
        *sample |= ARM_SWJ_PIN_RESET;
    *reset_changed = before != asserted;
    probex_pal_irq_unlock(irq);
    const probex_status_t safety = dfp_wire_safety();
    return safety != PROBER_STATUS_OK ? safety : success ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
}

static probex_status_t handle_arm_swj_pins(const probex_session_t *session, const tunnel_frame_t *request,
                                          tunnel_reply_t *reply)
{
    const uint8_t opcode = ARM_OP_SWJ_PINS;
    const uint16_t limit = tunnel_response_limit(session);
    if (request->body_length == 0U) {
        if (limit < 8U)
            return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
        const uint8_t swd = arm_swj_drive_mask(false);
        const uint8_t jtag = arm_swj_drive_mask(true);
        reply_status(reply, opcode, PROBER_STATUS_OK);
        reply->body[0] = swd;
        reply->body[1] = swd;
        reply->body[2] = jtag;
        reply->body[3] = jtag ? jtag | 8U : 0U;
        probex_store_le32(reply->body + 4U, ARM_DFP_BATCH_MAX_US);
        reply->body_length = 8U;
        return PROBER_STATUS_OK;
    }
    if (request->body_length != 8U)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const uint8_t *data = request->body;
    const uint8_t transport = data[0];
    const bool jtag = transport == ARM_DFP_TRANSPORT_JTAG;
    const uint32_t wait = probex_load_le32(data + 4U);
    if ((!jtag && transport != ARM_DFP_TRANSPORT_SWD) || data[3] || wait > ARM_DFP_BATCH_MAX_US)
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (limit < 1U)
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    const uint8_t mask = arm_swj_drive_mask(jtag);
    const uint8_t select = data[2];
    if (!mask || (select & ~mask))
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);

    const bool attached = jtag && arm_jtag_active();
    if (probex_pin_require(jtag ? PROBEX_PIN_JTAG : PROBEX_PIN_SWD) != PROBER_STATUS_OK ||
        (debug_transport_get_status().configured && !attached))
        return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    probex_status_t status = dfp_wire_safety();
    if (status != PROBER_STATUS_OK) {
        tunnel_arm_release_swj_pins();
        return reply_status(reply, opcode, status);
    }
    if (s_swj_transport && s_swj_transport != transport)
        tunnel_arm_release_swj_pins();
    if (!s_swj_transport) {
#ifdef ESP_PLATFORM
        /* Even the slowest SWD sequence now uses SPI2. Static SWJ control
         * needs the GPIO mux and must not generate a clock. */
        const bool ready = jtag ? start_dfp_wire(PROBEX_SWD_MIN_HZ, true, attached)
                                : probex_board_swd_pins_acquire();
#else
        const bool ready = start_dfp_wire(1000000U, jtag, attached);
#endif
        if (!ready) {
            stop_dfp_wire(jtag);
            status = dfp_wire_safety();
            return reply_status(reply, opcode, status == PROBER_STATUS_OK ? PROBER_STATUS_UNAVAILABLE : status);
        }
    }
    s_swj_transport = transport;
    s_swj_attached = attached;

    const bool reset_supported = (mask & ARM_SWJ_PIN_RESET) != 0U;
    const bool was_high = s_swj_clock_high;
    uint8_t sample = 0U;
    bool reset_changed = false;
    status = swj_pins_sample(jtag, data[1], select, reset_supported, &sample, &reset_changed);
    if (reset_changed || (!jtag && (select & ARM_SWJ_PIN_CLOCK) != 0U))
        tunnel_arm_native_forget();
    s_swj_clock_high = (sample & ARM_SWJ_PIN_CLOCK) != 0U;
    const bool clock_mismatch = ((sample ^ data[1]) & select & ARM_SWJ_PIN_CLOCK) != 0U;
    if (status == PROBER_STATUS_OK && attached && !clock_mismatch &&
        !was_high && s_swj_clock_high && (select & ARM_SWJ_PIN_CLOCK))
        arm_jtag_note_raw((sample >> 1U) & 1U, 1U);
    if (status != PROBER_STATUS_OK) {
        tunnel_arm_release_swj_pins();
        if (attached && arm_jtag_active())
            debug_transport_release();
        return reply_status(reply, opcode, status);
    }

    uint32_t remaining = wait;
    while (((sample ^ data[1]) & select) != 0U && remaining != 0U) {
        const uint32_t delay = MIN(remaining, 50U);
        probex_pal_delay_us(delay);
        remaining -= delay;
        bool reset_unchanged;
        status = swj_pins_sample(jtag, 0U, 0U, reset_supported, &sample, &reset_unchanged);
        if (status != PROBER_STATUS_OK)
            break;
    }
    s_swj_clock_high = (sample & ARM_SWJ_PIN_CLOCK) != 0U;
    if (status != PROBER_STATUS_OK || (attached && (reset_changed || clock_mismatch))) {
        tunnel_arm_release_swj_pins();
        if (attached && arm_jtag_active())
            debug_transport_release();
    }
    reply_status(reply, opcode, status);
    if (status == PROBER_STATUS_OK) {
        reply->body[0] = sample;
        reply->body_length = 1U;
    }
    return status;
}

static probex_status_t handle_execute_dap_batch(const probex_session_t *session, const tunnel_frame_t *request,
                                               tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
    if (request->body_length < ARM_DFP_BATCH_HEADER_SIZE)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const uint32_t hz = probex_load_le32(request->body);
    const uint8_t transport = request->body[4];
    const unsigned count = probex_load_le16(request->body + 6U);
    const bool recovery = transport == ARM_DFP_TRANSPORT_SWD && request->body[5] == ARM_DFP_REQUEST_RECOVERY;
    const bool diagnose = recovery || (transport == ARM_DFP_TRANSPORT_SWD && request->body[5] == ARM_DFP_REQUEST_DIAG);
    if ((!diagnose && request->body[5] != 0U) || count == 0U || count > ARM_DFP_BATCH_MAX_OPS)
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    const bool jtag = transport == ARM_DFP_TRANSPORT_JTAG;
    if (transport != ARM_DFP_TRANSPORT_SWD && !jtag)
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (jtag && (!probex_board_info()->arm_jtag_max_clock_hz || !probex_board_debug_gpio_available()))
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    if (hz < PROBEX_SWD_MIN_HZ ||
        !(jtag ? probex_board_arm_jtag_rate_supported(hz) : probex_swd_rate_supported(hz)))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (tunnel_response_limit(session) < ARM_DFP_BATCH_HEADER_SIZE + ARM_DFP_BATCH_RESULT_SIZE * count)
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);

    arm_dfp_op_t ops[ARM_DFP_BATCH_MAX_OPS];
    probex_status_t status = parse_dfp_batch(request, count, hz, jtag, ops);
    if (status != PROBER_STATUS_OK)
        return reply_status(reply, opcode, status);
    const bool attached = jtag && arm_jtag_active();
    const debug_transport_status_t link = debug_transport_get_status();
    if (probex_pin_require(jtag ? PROBEX_PIN_JTAG : PROBEX_PIN_SWD) != PROBER_STATUS_OK ||
        (link.configured && !attached))
        return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    if (attached && link.clock_hz != hz)
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (jtag) {
        status = check_dfp_jtag_batch(ops, count, attached);
        if (status != PROBER_STATUS_OK)
            return reply_status(reply, opcode, status);
    }
    status = dfp_wire_safety();
    if (status != PROBER_STATUS_OK)
        return reply_status(reply, opcode, status);

    if (!jtag && !probex_board_swd_prepare_clock(hz))
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    const uint32_t cycle_hz = probex_pal_cycles_hz();
    const uint32_t cycle_limit = cycle_hz / (1000000U / ARM_DFP_BATCH_MAX_US);
    if (cycle_limit == 0U)
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    status = dfp_wire_safety();
    if (status != PROBER_STATUS_OK)
        return reply_status(reply, opcode, status);
    if (!start_dfp_wire(hz, jtag, attached)) {
        if (jtag)
            stop_dfp_wire(true);
        status = dfp_wire_safety();
        return reply_status(reply, opcode, status == PROBER_STATUS_OK ? PROBER_STATUS_UNAVAILABLE : status);
    }

    if (!jtag)
        arm_jtag_forget();
#if CONFIG_PROBEX_SWD_DEDIC_READ
    /* Amortize bundle allocation over several accesses. */
    if (!jtag && hz == 20000000U && count >= 4U)
        probex_swd_batch_enable();
#endif
    const uint64_t started = probex_pal_cycles_now();
    _Static_assert(sizeof(arm_dap_diag_t) == ARM_DFP_BATCH_RESULT_SIZE, "DFP failure slot");
    arm_dap_diag_t diag;
    unsigned completed = 0U;
    uint8_t ack = 0U;
#ifdef PROBEX_ARM_MEM_PIPELINE
    /* Keep mixed, subword, fault-tolerant and ADIv6 batches on the
     * general path. Never carry a configured AP across USB requests. */
    bool pipeline = count > 1U && (!jtag || (attached && !arm_jtag_uses_protocol_v1()));
    for (unsigned i = 0; pipeline && i < count; ++i)
        pipeline = ops[i].kind == ARM_DFP_OP_MEM_AP && !ops[i].ignore_fault &&
                   ops[i].data[1] == 32U && ops[i].data[0] == ops[0].data[0];
    arm_dap_mem_run_t run = {0};
#ifdef PROBEX_ARM_REGION_LIMIT
    bool overrun = false;
    bool same_bank = !diagnose && count > 1 && PROBEX_SWD_MONITOR_ACTIVE() &&
        (!jtag || (attached && !arm_jtag_uses_protocol_v1()));
    for (unsigned i = 0; same_bank && i < count; ++i)
        same_bank = ops[i].kind == ARM_DFP_OP_REG_ACCESS && !ops[i].ignore_fault &&
            ops[i].data[0] == 3U && ops[i].data[1] == ops[0].data[1] &&
            ((ops[i].data[2] ^ ops[0].data[2]) & 0xf0U) == 0;
#endif
#endif
#ifdef PROBEX_ARM_APV2_BLOCK
    arm_dap_apv2_cache_t selection = {0};
    arm_dap_apv2_cache_t *const cache = &selection;
#else
    arm_dap_apv2_cache_t *const cache = NULL;
#endif
    for (; completed < count; ++completed) {
        if (diagnose)
            diag = (arm_dap_diag_t){.version = recovery ? 2U : 1U, .abort_status = UINT8_MAX, .restore_status = UINT8_MAX};
        ack = 0U;
        status = dfp_wire_safety();
        if (status != PROBER_STATUS_OK)
            break;
        const arm_dfp_op_t *const op = &ops[completed];
        if (cache && op->kind != ARM_DFP_OP_APV2) cache->asize = 0;
        const uint64_t elapsed = probex_pal_cycles_now() - started;
        if (elapsed >= cycle_limit || (uint64_t)op->clocks * cycle_hz > (cycle_limit - elapsed) * hz) {
            status = PROBER_STATUS_TIMEOUT;
            break;
        }
        uint64_t value = 0U;
        arm_dap_batch_result_t receipt = {.diag = diagnose ? &diag : NULL};
        if (op->kind == ARM_DFP_OP_TARGET_SELECT || (!jtag && op->kind == ARM_DFP_OP_SWJ_OUT))
            tunnel_arm_native_forget();
#ifdef PROBEX_ARM_MEM_PIPELINE
#ifdef PROBEX_ARM_REGION_LIMIT
        if (same_bank) {
            uint32_t word = 0;
            status = arm_dap_read_selected(jtag, op->data[1], op->data[2], completed == 0,
                                             &overrun, &word, &receipt.ack);
            value = word;
        } else
#endif
        if (pipeline) {
            run.diag = receipt.diag;
            const uint8_t *data = op->data;
            uint32_t word = probex_load_le32(data + 8U);
            if (!run.active)
                status = arm_dap_mem_run_begin(&run, jtag, data[0]);
            if (status == PROBER_STATUS_OK)
                status = arm_dap_mem_run_word(&run, probex_load_le32(data + 4U), data[2] != 0U, &word);
            if (status == PROBER_STATUS_OK)
                status = dfp_wire_safety();
            if (status == PROBER_STATUS_OK && completed + 1U == count)
                status = arm_dap_mem_run_end(&run);
            receipt.ack = run.failed_ack;
            value = word;
        } else
#endif
        status = jtag && (op->kind == ARM_DFP_OP_JTAG || op->kind == ARM_DFP_OP_SWJ_OUT)
            ? execute_dfp_jtag_op(op, hz, attached, &value)
            : execute_dfp_dap_op(op, jtag, cache, &receipt, &value);
        ack = receipt.ack;
        if (status != PROBER_STATUS_OK && !receipt.continued)
            break;
        uint8_t *const result = reply->body + ARM_DFP_BATCH_HEADER_SIZE + ARM_DFP_BATCH_RESULT_SIZE * completed;
        probex_store_le32(result, ack | ((uint32_t)status << 8U));
        probex_store_le64(result + 4U, receipt.continued ? 0U : value);
        status = PROBER_STATUS_OK;
    }

#ifdef PROBEX_ARM_MEM_PIPELINE
    if (run.active) {
        /* Do not attribute timeout cleanup to an unissued operation. */
        if (status != PROBER_STATUS_OK) {
            run.diag = recovery ? &diag : NULL;
            if (run.diag) {
                diag.stage = ARM_DFP_BATCH_EXIT;
                diag.status = status;
                diag.retries = UINT8_MAX;
            }
        }
        const probex_status_t cleanup = arm_dap_mem_run_end(&run);
        if (status == PROBER_STATUS_OK)
            status = cleanup;
    }
#endif
    if (!attached)
        stop_dfp_wire(jtag);
    else if (status != PROBER_STATUS_OK && status != PROBER_STATUS_TIMEOUT && status != PROBER_STATUS_UNAVAILABLE)
        debug_transport_release();

    reply_status(reply, opcode, status);
    probex_store_le16(reply->body, (uint16_t)completed);
    probex_store_le16(reply->body + 2U, status == PROBER_STATUS_OK ? UINT16_MAX : (uint16_t)completed);
    probex_store_le32(reply->body + 4U, status == PROBER_STATUS_OK ? 0U : ack);
    reply->body_length = (uint16_t)(ARM_DFP_BATCH_HEADER_SIZE + ARM_DFP_BATCH_RESULT_SIZE * completed);
    if (diagnose && completed < count && diag.stage) {
        reply->body[5] = 1U;
        memcpy(reply->body + reply->body_length, &diag, sizeof(diag));
        reply->body_length += sizeof(diag);
    }
    return status;
}

static probex_status_t handle_probe_swd(tunnel_reply_t *reply)
{
    uint8_t ack = 0U;
    uint32_t dpidr = 0U;

    if (probex_pin_require(PROBEX_PIN_SWD) != PROBER_STATUS_OK) {
        return reply_status(reply, ARM_OP_PROBE_SWD, PROBER_STATUS_RESOURCE_CONFLICT);
    }
    if (!probex_board_voltage_matched_for_debug()) {
        return reply_status(reply, ARM_OP_PROBE_SWD, PROBER_STATUS_SAFETY_INTERLOCK);
    }

    /* Serialize this bounded probe (including optional wake) with USB reset's emergency pad
     * release so a turnaround cannot re-enable SWDIO after that release. */
    const uint32_t irq = probex_pal_irq_lock();
    if (probex_transport_protocol_reset_pending()) {
        probex_pal_irq_unlock(irq);
        return reply_status(reply, ARM_OP_PROBE_SWD, PROBER_STATUS_CANCELLED);
    }
    const bool valid = arm_dap_probe_swd(PROBEX_SWD_MIN_HZ, &dpidr, &ack) &&
                       (ack == 1U) && ((dpidr & 1U) != 0U) && (dpidr != UINT32_MAX);
    probex_pal_irq_unlock(irq);

    const probex_status_t status = valid ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    reply_status(reply, ARM_OP_PROBE_SWD, status);
    reply->body[0] = ack;
    reply->body_length = 1U;
    if (valid) {
        memset(reply->body + 1U, 0, 3U);
        probex_store_le32(reply->body + 4U, dpidr);
        reply->body_length = 8U;
    }
    return status;
}

static probex_status_t handle_arm_jtag(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    if (request->body_length != 8U) {
        return reply_status(reply, ARM_OP_JTAG, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if ((request->body[5] & ~1U) || request->body[6] || request->body[7]) {
        return reply_status(reply, ARM_OP_JTAG, PROBER_STATUS_INVALID_ARGUMENT);
    }
    uint32_t id = 0U;
    const probex_status_t status = arm_jtag_attach(probex_load_le32(request->body), request->body[4],
                                                  request->body[5] != 0U, &id);
    reply_status(reply, ARM_OP_JTAG, status);
    if (status == PROBER_STATUS_OK) {
        probex_store_le32(reply->body, id);
        reply->body_length = 4U;
    }
    return status;
}

static probex_status_t handle_arm_jtag_chain(const probex_session_t *session, const tunnel_frame_t *request,
                                            tunnel_reply_t *reply)
{
    const uint8_t opcode = ARM_OP_ATTACH_JTAG_CHAIN;
    const uint8_t *data = request->body;
    if (request->body_length < 8U)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const unsigned count = data[6];
    if (request->body_length != 8U + count)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    if ((data[5] & ~1U) || data[7])
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (tunnel_response_limit(session) < 4U)
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    uint32_t id = 0U;
    const probex_status_t status = arm_jtag_attach_chain(probex_load_le32(data), data + 8U, count, data[4],
                                                        data[5] != 0U, &id);
    reply_status(reply, opcode, status);
    if (status == PROBER_STATUS_OK) {
        probex_store_le32(reply->body, id);
        reply->body_length = 4U;
    }
    return status;
}

static probex_status_t handle_transfer_swd(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
    const bool probe = opcode == ARM_OP_PROBE_SWD;
    if ((probe && request->body_length != 4U) || (!probe && request->body_length < 8U)) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t flags = probe ? 0x22U : request->body[4];
    const bool read = (flags & 2U) != 0U;
    if (!probe && request->body_length != (read ? 8U : 12U)) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }

    const uint32_t hz = probex_load_le32(&request->body[0]);
    if (probe && hz == 0U) {
        return handle_probe_swd(reply);
    }
    if (!probe && (request->body[5] || request->body[6] || request->body[7])) {
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (!probe && arm_jtag_selected()) {
        if (!arm_jtag_active()) {
            return reply_status(reply, opcode, PROBER_STATUS_NOT_CONFIGURED);
        }
        if (!arm_jtag_dap_in_idle()) {
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_STATE);
        }
        if ((flags & 0xf0U) || hz != debug_transport_get_status().clock_hz) {
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        }
        uint32_t data = read ? 0U : probex_load_le32(request->body + 8U);
        const arm_jtag_reply_t ack = arm_jtag_exchange(flags, &data);
        const bool success = ack == ARM_JTAG_REPLY_OK;
        const probex_status_t result = success ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
        reply_status(reply, opcode, result);
        reply->body[0] = ack;
        memset(reply->body + 1U, 0, 3U);
        reply->body_length = 4U;
        if (success && read) {
            probex_store_le32(reply->body + 4U, data);
            reply->body_length = 8U;
        }
        return result;
    }
    if ((flags & 0xc0U) || !probex_swd_rate_supported(hz)) {
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (probex_pin_require(PROBEX_PIN_SWD) != PROBER_STATUS_OK) {
        return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    }
    if (!probex_board_voltage_matched_for_debug()) {
        return reply_status(reply, opcode, PROBER_STATUS_SAFETY_INTERLOCK);
    }

    uint32_t data = read ? 0U : probex_load_le32(request->body + 8U);
    uint8_t ack = 0U;
    if (!probex_board_swd_prepare_clock(hz)) {
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    }
    if (probex_transport_protocol_reset_pending()) {
        return reply_status(reply, opcode, PROBER_STATUS_CANCELLED);
    }
    const bool success = probe ? arm_dap_probe_swd(hz, &data, &ack)
                               : probex_swd_transfer(hz, (flags & 0x20U) != 0U, flags, &data, &ack);
    if (probex_transport_protocol_reset_pending()) {
        return reply_status(reply, opcode, PROBER_STATUS_CANCELLED);
    }

    probex_status_t status = PROBER_STATUS_IO_FAULT;
    if (success && ack == 1U && (!probe || ((data & 1U) && data != UINT32_MAX))) {
        status = PROBER_STATUS_OK;
    } else if (!probe && success && ack == 2U) {
        status = PROBER_STATUS_BUSY;
    }
    reply_status(reply, opcode, status);
    reply->body[0] = ack;
    reply->body_length = probe ? 1U : 4U;
    memset(reply->body + 1U, 0, 3U);
    if (read && status == PROBER_STATUS_OK) {
        probex_store_le32(reply->body + 4U, data);
        reply->body_length = 8U;
    }
    return status;
}

static probex_status_t handle_arm_nreset(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = ARM_OP_NRESET;
    if (request->body_length != 1U) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t operation = request->body[0];
    if (operation > 2U) {
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }
    const uint32_t irq = probex_pal_irq_lock();
    if (probex_transport_protocol_reset_pending()) {
        probex_pal_irq_unlock(irq);
        return reply_status(reply, opcode, PROBER_STATUS_CANCELLED);
    }
    bool asserted = false;
    if (!probex_board_target_reset(operation, &asserted)) {
        probex_pal_irq_unlock(irq);
        return reply_status(reply, opcode, PROBER_STATUS_SAFETY_INTERLOCK);
    }
    if (operation != 0U)
        tunnel_arm_native_forget();
    reply_status(reply, opcode, PROBER_STATUS_OK);
    reply->body[0] = asserted;
    reply->body_length = 1U;
    probex_pal_irq_unlock(irq);
    return PROBER_STATUS_OK;
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
tunnel_arm_memory_kind_t tunnel_arm_memory_kind(const tunnel_frame_t *request)
{
    const uint16_t length = request->body_length;
    if (request->tunnel_id != PROBER_TUNNEL_ARM || request->flags != PROBER_FRAME_REQUEST ||
        length < ARM_DAP_MEMORY_BODY_SIZE ||
        (request->opcode != ARM_OP_MEM_READ && request->opcode != ARM_OP_MEM_WRITE)) {
        return TUNNEL_ARM_MEMORY_NONE;
    }
    const uint32_t hz = probex_load_le32(request->body);
    if (hz < PROBEX_SWD_MIN_HZ || hz > PROBEX_SWD_BURST_MAX_HZ) {
        return TUNNEL_ARM_MEMORY_NONE;
    }
    return request->opcode == ARM_OP_MEM_READ ? TUNNEL_ARM_MEMORY_READ : TUNNEL_ARM_MEMORY_WRITE;
}

bool tunnel_arm_memory_queued(tunnel_arm_memory_kind_t kind)
{
    uint8_t *next = NULL;
    tunnel_wire_header_t header;
    const size_t available = probex_transport_rx_peek(&next);
    if (kind == TUNNEL_ARM_MEMORY_WRITE) {
        return available != 0U;
    }
    if (!tunnel_frame_peek_header(next, available, &header) ||
        header.tunnel_id != PROBER_TUNNEL_ARM || header.flags != PROBER_FRAME_REQUEST ||
        header.opcode != ARM_OP_MEM_READ || header.instance != 0U || header.tag == 0U ||
        header.body_length != ARM_DAP_MEMORY_BODY_SIZE) {
        return false;
    }
    const uint8_t *body = next + PROBER_FRAME_HEADER_SIZE;
    return body[11] == 0U && arm_dap_read_batch_matches(probex_load_le32(body), body[10]);
}

static probex_status_t handle_arm_dap_memory(const probex_session_t *session, const tunnel_frame_t *request,
                                             tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
    const uint16_t length = request->body_length;
    if (length < ARM_DAP_MEMORY_BODY_SIZE) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t *body = request->body;
    const uint32_t hz = probex_load_le32(body);
    const uint8_t ap = body[10];
    const uint32_t address = probex_load_le32(body + 4U);
    const unsigned words = probex_load_le16(body + 8U);
    const bool read = opcode == ARM_OP_MEM_READ;
    const debug_transport_status_t transport = debug_transport_get_status();
    if (arm_jtag_selected() && !arm_jtag_active()) {
        return reply_status(reply, opcode, PROBER_STATUS_NOT_CONFIGURED);
    }
    const bool apv2 = (body[11] & ARM_MEM_FLAG_APV2) != 0;
    const bool high = body[11] == (ARM_MEM_FLAG_APV2 | ARM_MEM_FLAG_TAR_HIGH);
    if (!(arm_jtag_active() ? hz == transport.clock_hz : probex_swd_rate_supported(hz)) ||
        !words || words > ARM_DAP_MEMORY_MAX_WORDS || (address & 3U) ||
        (!high && address > UINT32_MAX - (words * 4U - 1U)))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (body[11] && (ap || (!high && body[11] != ARM_MEM_FLAG_APV2)))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    const unsigned header = ARM_DAP_MEMORY_BODY_SIZE + (apv2 ? 8U : 0U) + (high ? 4U : 0U);
    if (length != header + (read ? 0U : words * 4U))
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const uint64_t base = apv2 ? probex_load_le64(body + ARM_DAP_MEMORY_BODY_SIZE) : 0U;
    if (apv2 && ((base & 0xfffU) || (base >> 52U)))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (read && words * 4U > tunnel_response_limit(session)) {
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }
    if (transport.configured && !arm_jtag_active()) {
        return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    }

    const uint8_t *write_data = read ? NULL : body + header;
    probex_status_t status;
    if (apv2) {
        uint64_t target = address;
        if (high) target |= (uint64_t)probex_load_le32(body + ARM_DAP_MEMORY_BODY_SIZE + 8U) << 32U;
        if (target > UINT64_MAX - (words * 4U - 1U))
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        arm_dap_apv2_window_t window;
        status = arm_dap_block_begin(&window, hz, base, false);
        if (status == PROBER_STATUS_OK) {
            status = arm_dap_block_transfer(&window, target, words, write_data, read ? reply->body : NULL);
            status = arm_dap_block_end(&window, status);
        }
    } else {
#ifdef PROBEX_SWD_DIAGNOSTICS
        swd_diag_frame((swd_diag_frame_t){request->tag, hz, ap, address, words});
#endif
        status = arm_dap_memory(hz, ap, address, words, write_data, reply->body, session->arm_memory_queued);
#ifdef PROBEX_SWD_DIAGNOSTICS
        swd_diag_frame((swd_diag_frame_t){0});
#endif
    }
    reply_status(reply, opcode, status);
    if (read && status == PROBER_STATUS_OK) {
        reply->body_length = words * 4U;
    }
    return status;
}

typedef struct {
    uint32_t hz;
    uint8_t ap;
    arm_dap_apv2_window_t *window;
} core_batch_t;

static probex_status_t arm_core_word(const core_batch_t *batch, uint32_t address, uint32_t *value, bool write)
{
    if (batch->window)
        return arm_dap_apv2_word(batch->window, address, value, write);
    uint8_t data[4];
    if (write) {
        probex_store_le32(data, *value);
    }
    const probex_status_t status = arm_dap_memory(batch->hz, batch->ap, address, 1U,
                                                  write ? data : NULL, write ? NULL : data, true);
    if (!write && status == PROBER_STATUS_OK) {
        *value = probex_load_le32(data);
    }
    return status;
}

static probex_status_t arm_core_window_read(unsigned offset, uint32_t *value, const uint8_t *selector)
{
    return arm_jtag_selected() ? arm_jtag_core_read(offset, value, selector)
                               : arm_dap_window_read(offset, value, selector);
}

static probex_status_t arm_core_wait_register(const core_batch_t *batch, const uint8_t *selector,
                                               uint32_t *halt_status, uint32_t *reg_data)
{
    const bool banked = selector != NULL;
    const uint32_t deadline = probex_pal_cycles32_now() + probex_pal_cycles_hz() / 500U;
    do {
        uint32_t dhcsr = 0U;
        uint32_t data = 0U;
        probex_status_t status;
        if (reg_data)
            status = arm_dap_core_read(batch->window, selector, &dhcsr, &data);
        else if (banked)
            status = arm_core_window_read(0U, &dhcsr, selector);
        else
            status = arm_core_word(batch, ARM_CORE_DHCSR, &dhcsr, false);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        selector = NULL; /* Never repeat a completed selector write. */
        if (!(dhcsr & ARM_CORE_S_HALT)) {
            return PROBER_STATUS_INVALID_STATE;
        }
        if (dhcsr & ARM_CORE_S_REGRDY) {
            if (halt_status != NULL)
                *halt_status = dhcsr;
            if (reg_data)
                *reg_data = data;
            return PROBER_STATUS_OK;
        }
    } while ((int32_t)(probex_pal_cycles32_now() - deadline) < 0);
    return PROBER_STATUS_TIMEOUT;
}

static bool arm_core_fp_mve_selector(uint8_t selector)
{
    return selector == 0x21U || selector == 0x24U || (selector >= 0x40U && selector <= 0x5fU);
}

static bool arm_core_valid_selector(uint8_t selector)
{
    return selector <= 0x12U || selector == 0x14U ||
           (selector >= 0x18U && selector <= 0x1fU) ||
           selector == 0x22U || selector == 0x23U || arm_core_fp_mve_selector(selector);
}

static bool arm_core_banked_selector(uint8_t sel)
{
    return (sel >= 0x18U && sel <= 0x1fU) || sel == 0x22U || sel == 0x23U;
}

typedef struct {
    bool mainline;
    bool security;
    bool secure_debug;
} arm_core_extensions_t;

static probex_status_t arm_core_extensions(const core_batch_t *batch, uint32_t dhcsr,
                                           arm_core_extensions_t *extensions)
{
    uint32_t cpuid = 0U;
    probex_status_t status = arm_core_word(batch, ARM_CORE_CPUID, &cpuid, false);
    if (status != PROBER_STATUS_OK)
        return status;

    /* Architecture 0xf alone also describes Armv7-M. Avoid optional ID reads
     * and reserved REGSEL writes unless this is a known Armv8-M core. */
    const unsigned part = (cpuid >> 4U) & 0xfffU;
    const unsigned vendor = cpuid >> 24U;
    const bool baseline = vendor == 0x41U && part == 0xd20U;
    extensions->mainline = (vendor == 0x41U && ((part >= 0xd21U && part <= 0xd24U) || part == 0xd31U)) ||
                           (vendor == 0x63U && part == 0x132U);
    if (!baseline && !extensions->mainline)
        return PROBER_STATUS_OK;

    extensions->secure_debug = (dhcsr & ARM_CORE_S_SDE) != 0U;
    /* Baseline ID_PFR1 is RES0. S_SDE is positive evidence of Security. */
    extensions->security = extensions->secure_debug;
    if (extensions->mainline && !extensions->security) {
        uint32_t pfr1 = 0U;
        status = arm_core_word(batch, ARM_CORE_PFR1, &pfr1, false);
        const unsigned security = (pfr1 >> 4U) & 15U;
        extensions->security = security == 1U || security == 3U;
    }
    return status;
}

static probex_status_t arm_core_selector_status(uint8_t selector, uint32_t mvfr0, uint32_t mvfr1,
                                                const arm_core_extensions_t *extensions)
{
    if (arm_core_banked_selector(selector)) {
        if (selector == 0x1eU || selector == 0x1fU)
            return extensions->mainline ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
        const bool secure = (selector >= 0x1aU && selector <= 0x1dU) || selector == 0x22U;
        if (!extensions->security || (secure && !extensions->secure_debug))
            return PROBER_STATUS_UNAVAILABLE;
    }
    if (arm_core_fp_mve_selector(selector) && !(mvfr1 & 0xf00U) &&
        (selector == 0x24U || !(mvfr0 & 0xf0U)))
        return PROBER_STATUS_UNAVAILABLE;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_arm_core_register_batch(const probex_session_t *session,
                                                      const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = ARM_OP_CORE_REGISTER_BATCH;
    if (request->body_length < 6U) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint32_t hz = probex_load_le32(&request->body[0]);
    const bool extended = (request->body[5] & 0x80U) != 0U;
    const unsigned count = request->body[5] & 0x7fU;
    const uint8_t ap = request->body[4];
#ifndef PROBEX_ENABLE_ARM_NATIVE_DEBUG
    if (extended)
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
#endif
    const debug_transport_status_t transport = debug_transport_get_status();
    if (arm_jtag_selected() && !arm_jtag_active()) {
        return reply_status(reply, opcode, PROBER_STATUS_NOT_CONFIGURED);
    }
    if (!(arm_jtag_active() ? hz == transport.clock_hz : probex_swd_rate_supported(hz)) ||
        count == 0U || count > ARM_CORE_READ_MAX) {
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (request->body_length != 6U + 6U * count + (extended ? 8U : 0U)) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if (1U + 5U * count > tunnel_response_limit(session)) {
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }
    if (transport.configured && !arm_jtag_active()) {
        return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    }

    bool check_extensions = false;
    bool check_fp_mve = false;
    bool read_only = true;
    for (unsigned i = 0; i < count; ++i) {
        const uint8_t *item = &request->body[6U + 6U * i];
        if (item[0] > 1U || (item[0] == 0U && probex_load_le32(item + 2U)) ||
            !arm_core_valid_selector(item[1])) {
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        }
        check_extensions |= arm_core_banked_selector(item[1]);
        check_fp_mve |= arm_core_fp_mve_selector(item[1]);
        read_only &= item[0] == 0U;
    }

    const bool banked_reads = probex_board_info()->arm_core_banked_reads;
    if (count > ARM_CORE_BATCH_MAX && (!read_only || !banked_reads))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);

    arm_dap_apv2_window_t window;
    const core_batch_t access = {.hz = hz, .ap = ap, .window = extended ? &window : NULL};
    const core_batch_t *batch = &access;
    uint64_t route = ap;
    const bool jtag = arm_jtag_selected();
    if (extended) {
        const uint64_t base = probex_load_le64(request->body + 6U + 6U * count);
        if (ap || !hz || (base & 0xfffU) || (base >> 52U))
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        if (jtag && !arm_jtag_dap_in_idle())
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_STATE);
        if (tunnel_riscv_debug_any_stream_active())
            return reply_status(reply, opcode, PROBER_STATUS_BUSY);
        const uint32_t clocks = ARM_DAP_BATCH_EXT_MEM_CLOCKS + (7U + 3U * count) * ARM_DAP_BATCH_REG_CLOCKS;
        if (clocks > hz / 2U)
            return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
        route = ARM_CORE_APV2_TAG | base;
        arm_dap_close_batch();
        if (!jtag && (!probex_board_swd_prepare_clock(hz) || !probex_swd_start_sequence(hz)))
            return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    }

    reply_status(reply, opcode, PROBER_STATUS_OK);
    uint32_t dhcsr = 0U;
    arm_core_extensions_t extensions = {0};
    probex_status_t status = extended ? arm_dap_apv2_open(&window, jtag, route & ~ARM_CORE_APV2_TAG)
                                      : PROBER_STATUS_OK;
    if (status == PROBER_STATUS_OK)
        status = arm_core_wait_register(batch, NULL, &dhcsr, NULL);
    if (status == PROBER_STATUS_OK && check_extensions)
        status = arm_core_extensions(batch, dhcsr, &extensions);
    uint32_t mvfr0 = 0U, mvfr1 = 0U;
    if (status == PROBER_STATUS_OK && check_fp_mve) {
        status = arm_core_word(batch, ARM_CORE_MVFR0, &mvfr0, false);
        if (status == PROBER_STATUS_OK)
            status = arm_core_word(batch, ARM_CORE_MVFR1, &mvfr1, false);
    }
    if (status != PROBER_STATUS_OK) {
        goto close_batch;
    }

    /* Amortize bank selection only across multi-register reads. */
    bool banked = false;
    const bool jtag_window = arm_jtag_selected() && banked_reads;
    if (read_only && count >= (banked_reads ? 2U : 4U)) {
        status = jtag_window && !extended ? arm_jtag_core_begin(ap, ARM_CORE_DHCSR)
            : arm_dap_core_begin(batch->window, hz, (uint32_t)route, ARM_CORE_DHCSR);
        if (status == PROBER_STATUS_UNAVAILABLE) {
            status = PROBER_STATUS_OK;
        } else if (status != PROBER_STATUS_OK) {
            goto close_batch;
        } else {
            banked = true;
        }
    }

    uint32_t saved_dcrdr = 0U;
    const bool paired = banked && !jtag;
    if (paired)
        status = arm_dap_core_read(batch->window, NULL, NULL, &saved_dcrdr);
    else
        status = banked ? arm_core_window_read(8U, &saved_dcrdr, NULL)
                        : arm_core_word(batch, ARM_CORE_DCRDR, &saved_dcrdr, false);
    if (status != PROBER_STATUS_OK) {
        if (banked && jtag_window)
            (void)arm_jtag_core_end(ap);
        goto close_batch;
    }

    reply->body[0] = (uint8_t)count;
    for (unsigned i = 0; i < count; ++i) {
        const uint8_t *item = &request->body[6U + 6U * i];
        uint8_t *result = &reply->body[1U + 5U * i];
        const bool write = item[0] == 1U;
        uint32_t selector = (uint32_t)item[1] | (write ? 1U << 16U : 0U);
        uint32_t value = 0U;
        probex_status_t item_status = PROBER_STATUS_CANCELLED;
        if (status == PROBER_STATUS_OK) {
            item_status = arm_core_selector_status(item[1], mvfr0, mvfr1, &extensions);
            if (item_status == PROBER_STATUS_OK) {
                if (write) {
                    value = probex_load_le32(item + 2U);
                    status = arm_core_word(batch, ARM_CORE_DCRDR, &value, true);
                }
                if (status == PROBER_STATUS_OK && !banked) {
                    if (write)
                        tunnel_arm_native_registers_changed(route);
                    status = arm_core_word(batch, ARM_CORE_DCRSR, &selector, true);
                }
                if (status == PROBER_STATUS_OK) {
                    status = arm_core_wait_register(batch, banked ? &item[1] : NULL, NULL,
                                                    paired ? &value : NULL);
                }
                if (status == PROBER_STATUS_OK && !write && !paired) {
                    status = banked ? arm_core_window_read(8U, &value, NULL)
                                    : arm_core_word(batch, ARM_CORE_DCRDR, &value, false);
                }
                item_status = status;
            }
        }
        result[0] = (uint8_t)item_status;
        probex_store_le32(result + 1U, item_status == PROBER_STATUS_OK && !write ? value : 0U);
    }

    if (paired) {
        const probex_status_t end = arm_dap_core_end(batch->window, (uint32_t)route);
        if (end != PROBER_STATUS_OK) {
            status = end;
            goto close_batch;
        }
    }

    probex_status_t bank_restore = PROBER_STATUS_OK;
    if (banked && jtag_window)
        bank_restore = arm_jtag_core_end(ap);
    probex_status_t cleanup = status == PROBER_STATUS_OK && bank_restore == PROBER_STATUS_OK
                                  ? PROBER_STATUS_OK : arm_core_wait_register(batch, NULL, NULL, NULL);
    if (cleanup == PROBER_STATUS_OK) {
        cleanup = arm_core_word(batch, ARM_CORE_DCRDR, &saved_dcrdr, true);
    }
    status = cleanup == PROBER_STATUS_OK ? bank_restore : cleanup;
    reply->body_length = (uint16_t)(1U + 5U * count);

close_batch:
    if (extended) {
        const probex_status_t restore = arm_dap_finish_apv2(&window);
        if (restore != PROBER_STATUS_OK)
            status = restore;
    } else {
        arm_dap_close_batch();
    }
    reply->status = (uint8_t)status;
    return status;
}

probex_status_t tunnel_arm_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
    /* C6 has push producers only. Never reinterpret a worker capture as RTT. */
    if (opcode == ARM_OP_SAMPLE_STREAM && request->body_length && request->flags == PROBER_FRAME_REQUEST)
        return reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
    if (opcode == ARM_OP_STRICT_DUMP && g_probex_gpio_leased != 0U)
        return reply_status(reply, opcode, PROBER_STATUS_BUSY);
#endif
    const probex_board_info_t *info = probex_board_info();
    unsigned owners = arm_jtag_selected() ? PROBEX_PIN_JTAG : PROBEX_PIN_SWD;
    if (opcode == ARM_OP_NRESET && info->target_reset_owns_all_debug_pins) {
        owners = PROBEX_PIN_JTAG | PROBEX_PIN_SWD;
    }
    if ((opcode == ARM_OP_MEM_READ || opcode == ARM_OP_MEM_WRITE || opcode == ARM_OP_PERIODIC_DUMP ||
         opcode == ARM_OP_STRICT_DUMP || (opcode == ARM_OP_SAMPLE_STREAM && request->body_length) ||
         opcode == ARM_OP_RTT || opcode == ARM_OP_CORE_REGISTER_BATCH || opcode == ARM_OP_NRESET) &&
        probex_pin_require(owners) != PROBER_STATUS_OK) {
        return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    }

    switch (opcode) {
#ifdef PROBEX_ENABLE_ARM_NATIVE_DEBUG
    case ARM_OP_NATIVE_DEBUG:
        return tunnel_arm_native_handle(session, request, reply);
#endif
    case ARM_OP_PROBE_SWD:
    case ARM_OP_TRANSFER_SWD:
        return handle_transfer_swd(request, reply);
    case ARM_OP_NRESET:
        return info->target_reset_supported
            ? handle_arm_nreset(request, reply)
            : reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    case ARM_OP_JTAG:
        return handle_arm_jtag(request, reply);
    case ARM_OP_MEM_READ:
    case ARM_OP_MEM_WRITE:
        return handle_arm_dap_memory(session, request, reply);
    case ARM_OP_SAMPLE_STREAM:
        return tunnel_arm_stream_handle(session, request, reply);
    case ARM_OP_PERIODIC_DUMP:
        return tunnel_arm_periodic_dump_handle(session, request, reply);
#ifdef PROBEX_ENABLE_ARM_STRICT_DUMP
    case ARM_OP_STRICT_DUMP:
        if (tunnel_riscv_debug_stream_active())
            return reply_status(reply, opcode, PROBER_STATUS_BUSY);
#ifdef PROBEX_ENABLE_ARM_PACED_RTT
        if (request->body_length == 0U)
            return reply_status(reply, opcode, arm_paced_stop_continuous());
#endif
        return arm_paced_start(session, request, reply);
#endif
    case ARM_OP_RTT:
        return tunnel_arm_rtt_handle(session, request, reply);
    case ARM_OP_CORE_REGISTER_BATCH:
        return handle_arm_core_register_batch(session, request, reply);
    case ARM_OP_GET_DFP_CAPS:
        return handle_get_dfp_caps(session, request, reply);
    case ARM_OP_EXECUTE_DAP_BATCH:
        return handle_execute_dap_batch(session, request, reply);
    case ARM_OP_ATTACH_JTAG_CHAIN:
        return handle_arm_jtag_chain(session, request, reply);
    case ARM_OP_SWJ_PINS:
        return handle_arm_swj_pins(session, request, reply);
    default:
        return reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    }
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_ARM */
