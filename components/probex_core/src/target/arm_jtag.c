/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "arm_jtag.h"

#if PROBEX_ENABLE_ARM

#include "arm_dap.h"
#include "debug_transport.h"
#include "board_hal.h"
#include "probex_layout.h"
#include "probex_transport.h"

#define ARM_JTAG_IR_ABORT 0x08U
#define ARM_JTAG_IR_DPACC 0x0aU
#define ARM_JTAG_IR_APACC 0x0bU
#define ARM_JTAG_IR_IDCODE 0x0eU
#define ARM_JTAG_ACK_WAIT 1U
#define ARM_JTAG_ACK_OK_FAULT 2U
#define ARM_JTAG_ACK_V1_OK 4U
#define ARM_JTAG_RDBUFF 7U
#define ARM_JTAG_CTRL_READ 3U
#define ARM_JTAG_CTRL_WRITE 2U
#define ARM_JTAG_CTRL_SETTINGS 0x54ffff0dU
#define ARM_JTAG_STICKY_OVERRUN 2U
#define ARM_JTAG_STICKY_ERROR 0x20U
#define ARM_JTAG_STICKY_ERRORS 0xb2U
#define ARM_JTAG_POWER_ACK 0xa0000000U
#define ARM_JTAG_POWER_REQUEST 0x50000000U
#define ARM_JTAG_ORUNDETECT 1U
#define ARM_JTAG_CS_W 0U
#define ARM_JTAG_CS_R 1U
#define ARM_JTAG_TAR_W 2U
#define ARM_JTAG_TAR_R 3U
#define ARM_JTAG_DRW_W 6U
#define ARM_JTAG_DRW_R 7U
#define ARM_JTAG_SELECT_W 4U
#define ARM_JTAG_WINDOW_WORDS 256U
#define ARM_JTAG_MAX_EXTRA_IDLE 128U
#define ARM_JTAG_DP_SCAN 0x40U

static uint32_t s_generation;
static unsigned s_ir_bits;
static unsigned s_ir_tdo_offset;
static unsigned s_dr_tdo_offset;
static unsigned s_bypass_taps;
static unsigned s_instruction;
static unsigned s_ap = UINT32_MAX;
static unsigned s_sample_owner; /* APSEL + 1, zero when inactive. */
static uint32_t s_sample_csw;
static unsigned s_mem_extra_idle;
static jtag_tap_state_t s_raw_tap = JTAG_TAP_RUN_TEST_IDLE;
static bool s_needs_prime;
static bool s_protocol_v1;

bool arm_jtag_active(void)
{
    return s_generation && debug_transport_drive_allowed(s_generation);
}

bool arm_jtag_selected(void)
{
    return s_generation != 0U;
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
void arm_jtag_forget(void)
{
    s_generation = 0U;
    s_sample_owner = 0U;
    s_ap = UINT32_MAX;
    s_mem_extra_idle = 0U;
    s_raw_tap = JTAG_TAP_RUN_TEST_IDLE;
    s_needs_prime = false;
    s_protocol_v1 = false;
}

bool arm_jtag_dap_in_idle(void)
{
    return s_raw_tap == JTAG_TAP_RUN_TEST_IDLE;
}

jtag_tap_state_t arm_jtag_raw_state(void)
{
    return s_raw_tap;
}

void arm_jtag_note_raw(uint64_t tms, unsigned bits)
{
    s_raw_tap = jtag_tap_follow_tms(s_raw_tap, tms, bits);
    s_instruction = UINT32_MAX;
    s_ap = UINT32_MAX;
    s_mem_extra_idle = 0U;
    s_needs_prime = true;
}

static void cycle(uint8_t *packed, unsigned index, unsigned tms, unsigned tdi)
{
    packed[index / 4U] |= (uint8_t)((2U * tms + tdi) << (2U * (index % 4U)));
}

/* Scan from Run-Test/Idle and return there. Capture starts at bit four
 * for DR and bit five for IR. The additional DR idle clock aligns TDI. */
static bool scan(bool ir, uint64_t data, unsigned bits, uint64_t *captured)
{
    uint8_t tx[(ARM_JTAG_MAX_CHAIN_IR_BITS + 7U + 3U) / 4U] = {0};
    uint8_t rx[(ARM_JTAG_MAX_CHAIN_IR_BITS + 7U + 7U) / 8U];
    const unsigned first = ir ? 5U : 4U;
    cycle(tx, 1U, 1U, 0U);
    if (ir)
        cycle(tx, 2U, 1U, 0U);
    for (unsigned bit = 0; bit < bits; ++bit)
        cycle(tx, first + bit, bit + 1U == bits, (data >> bit) & 1U);
    cycle(tx, first + bits, 1U, 0U);
    if (!debug_transport_jtag_execute(tx, rx, first + bits + 2U))
        return false;
    if (captured) {
        uint64_t value = 0U;
        for (unsigned bit = 0U; bit < bits; ++bit) {
            const unsigned at = first + bit;
            value |= (uint64_t)((rx[at / 8U] >> (at % 8U)) & 1U) << bit;
        }
        *captured = value;
    }
    return true;
}

static bool instruction(unsigned ir)
{
    if (s_instruction == ir)
        return true;
    /* All the other TAPs receive the all-ones BYPASS instruction. */
    const uint64_t bits = ~(UINT64_C(0xf) << s_ir_tdo_offset) | ((uint64_t)ir << s_ir_tdo_offset);
#ifdef PROBEX_JTAG_IR4
    if (s_ir_bits == 4U && !s_bypass_taps && PROBEX_SWD_MONITOR_ACTIVE()) {
        if (!PROBEX_JTAG_IR4(ir))
            return false;
        s_instruction = ir;
        return true;
    }
#endif
#ifdef PROBEX_ARM_FAST_IR
    if (s_ir_bits == 9U && !s_ir_tdo_offset && (ir == ARM_JTAG_IR_APACC || ir == ARM_JTAG_IR_DPACC) &&
        probex_arm_jtag_fast_ir_available()) {
        if (probex_transport_protocol_reset_pending() || !probex_arm_jtag_fast_ir(ir))
            return false;
    } else
#endif
    if (!scan(true, bits, s_ir_bits, NULL))
        return false;
    s_instruction = ir;
    return true;
}

static bool fast_geometry(void)
{
    return s_dr_tdo_offset == 0U && s_bypass_taps <= 1U;
}

unsigned arm_jtag_batch_clock_unit(void)
{
    if (!arm_jtag_active())
        return 512U;
    /* A word can use two IR scans, its DR request and 8 completion polls. */
    unsigned dr = 35U + s_bypass_taps + (fast_geometry() ? 9U : 6U);
#ifdef ESP_PLATFORM
    /* C6 fast JTAG-DP may round its conservative scan cost to a TDO byte. */
    if (fast_geometry() && debug_transport_get_status().clock_hz >= 8000000U) dr = (dr + 7U) & ~7U;
#endif
    return MAX(512U, 2U * (s_ir_bits + 7U) + 9U * dr);
}

bool arm_jtag_uses_protocol_v1(void)
{
    return s_protocol_v1;
}

static bool read_idcode(uint64_t *value)
{
    if (!instruction(ARM_JTAG_IR_IDCODE)) return false;
#ifdef PROBEX_ARM_REGION_LIMIT
    if (!s_bypass_taps && PROBEX_SWD_MONITOR_ACTIVE()) return PROBEX_JTAG_IDCODE(value);
#endif
    if (!scan(false, 0U, 32U + s_bypass_taps, value))
        return false;
    *value = (uint32_t)(*value >> s_dr_tdo_offset);
    return true;
}

static bool dr_frame(unsigned request, uint32_t value, bool capture_data, uint64_t *response)
{
    if (probex_transport_protocol_reset_pending())
        return false;
#ifdef PROBEX_ARM_REGION_LIMIT
    if (!s_bypass_taps && PROBEX_SWD_MONITOR_ACTIVE()) {
        if (!PROBEX_JTAG_SCAN35(request, value, response)) return false;
        if (!capture_data) *response &= 7U;
        return true;
    }
#endif
    const uint64_t payload = ((uint64_t)value << 3U) | request;
    if (fast_geometry())
        return probex_arm_jtag_scan(payload, s_bypass_taps != 0U, capture_data, response);

    uint64_t samples;
    if (!scan(false, payload << s_dr_tdo_offset, 35U + s_bypass_taps, &samples))
        return false;
    samples >>= s_dr_tdo_offset;
    *response = samples & (capture_data ? (UINT64_C(1) << 35U) - 1U : 7U);
    return true;
}

static unsigned response_ack(uint64_t response)
{
    return response & 7U;
}

static bool response_ok(unsigned ack)
{
    return ack == (s_protocol_v1 ? ARM_JTAG_ACK_V1_OK : ARM_JTAG_ACK_OK_FAULT);
}

static uint32_t response_word(uint64_t response)
{
    return (uint32_t)(response >> 3U);
}

static bool read_completion(uint32_t *value, bool *target_fault)
{
    uint64_t rx;
    /* Capture completion without issuing a second AP operation. WAIT
     * discards the outgoing RDBUFF scan, so it can be polled safely. */
    for (unsigned i = 0U; i < 8U; ++i) {
        if (!dr_frame(ARM_JTAG_RDBUFF, 0U, true, &rx))
            return false;
        const unsigned ack = response_ack(rx);
        if (response_ok(ack)) {
            *value = response_word(rx);
            return true;
        }
        if (ack != ARM_JTAG_ACK_WAIT) {
            if (target_fault && s_protocol_v1 && ack == ARM_JTAG_ACK_OK_FAULT)
                *target_fault = true;
            return false;
        }
    }
    return false;
}

static bool word_checked(unsigned ir, unsigned request, uint32_t *value, bool *target_fault)
{
    uint64_t rx;
    return instruction(ir) && dr_frame(request, *value, false, &rx) &&
           response_ok(response_ack(rx)) && instruction(ARM_JTAG_IR_DPACC) &&
           read_completion(value, target_fault);
}

static bool word(unsigned ir, unsigned request, uint32_t *value)
{
    return word_checked(ir, request, value, NULL);
}

static bool prime_dap(bool detect_protocol)
{
    if (!instruction(ARM_JTAG_IR_DPACC))
        return false;
    /* A WAIT would discard the submitted RDBUFF. First establish that a
     * RDBUFF was accepted, then interpret the reply to that benign DP read. */
    bool accepted = false;
    for (unsigned i = 0U; i < 8U; ++i) {
        uint64_t previous;
        if (!dr_frame(ARM_JTAG_RDBUFF, 0U, false, &previous))
            return false;
        const unsigned ack = response_ack(previous);
        /* WAIT discards only the incoming scan. Keep the preceding
         * RDBUFF pending and spend the same bounded polling budget. */
        if (ack == ARM_JTAG_ACK_WAIT) {
            continue;
        }
        if (accepted) {
            if (detect_protocol) {
                if (ack != ARM_JTAG_ACK_OK_FAULT && ack != ARM_JTAG_ACK_V1_OK)
                    return false;
                s_protocol_v1 = ack == ARM_JTAG_ACK_V1_OK;
            }
            return response_ok(ack);
        }
        /* IR changes invalidate the preceding result; only WAIT blocks update. */
        accepted = true;
    }
    return false;
}

static probex_status_t prepare_dap(void)
{
    if (!arm_jtag_active())
        return PROBER_STATUS_NOT_CONFIGURED;
    if (!arm_jtag_dap_in_idle())
        return PROBER_STATUS_INVALID_STATE;
    if (!s_needs_prime)
        return PROBER_STATUS_OK;
    if (!prime_dap(false)) {
        debug_transport_release();
        return probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED : PROBER_STATUS_IO_FAULT;
    }
    s_needs_prime = false;
    return PROBER_STATUS_OK;
}

static arm_jtag_reply_t check_sticky_errors(uint32_t status)
{
    if (!(status & ARM_JTAG_STICKY_ERRORS))
        return ARM_JTAG_REPLY_OK;
    /* Clear sticky errors for the next command. Do not replay the burst. */
    status = ARM_JTAG_POWER_REQUEST | ARM_JTAG_ORUNDETECT | ARM_JTAG_STICKY_ERRORS;
    (void)word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_WRITE, &status);
    return ARM_JTAG_REPLY_FAULT;
}

static arm_jtag_reply_t check_status(void)
{
    uint32_t status = 0U;
    return word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_READ, &status)
        ? check_sticky_errors(status) : ARM_JTAG_REPLY_PROTOCOL_ERROR;
}

probex_status_t arm_jtag_attach_chain(uint32_t hz, const uint8_t *ir_lengths, unsigned count,
                                     unsigned active, bool from_idle, uint32_t *id)
{
    if (probex_transport_protocol_reset_pending())
        return PROBER_STATUS_CANCELLED;
    if (count == 0U || count > ARM_JTAG_MAX_CHAIN_TAPS || active >= count ||
        ir_lengths[active] != 4U || !probex_board_arm_jtag_rate_supported(hz))
        return PROBER_STATUS_INVALID_ARGUMENT;
    unsigned ir_bits = 0U;
    unsigned ir_offset = 0U;
    for (unsigned tap = 0U; tap < count; ++tap) {
        if (ir_lengths[tap] == 0U)
            return PROBER_STATUS_INVALID_ARGUMENT;
        if (tap == active)
            ir_offset = ir_bits;
        ir_bits += ir_lengths[tap];
    }
    if (ir_bits > ARM_JTAG_MAX_CHAIN_IR_BITS)
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (debug_transport_get_status().configured && !arm_jtag_active())
        return PROBER_STATUS_BUSY;
    if (from_idle && arm_jtag_active() && !arm_jtag_dap_in_idle())
        return PROBER_STATUS_INVALID_STATE;
    arm_jtag_forget();
    debug_transport_release();
    /* Select JTAG at a conservative rate before applying the requested clock. */
    const uint32_t select_hz = (from_idle || hz < 1000000U) ? hz : 1000000U;
    probex_status_t status = debug_transport_configure_arm_jtag(select_hz, !from_idle);
    if (status != PROBER_STATUS_OK)
        return status;
    s_ir_bits = ir_bits;
    s_ir_tdo_offset = ir_offset;
    s_dr_tdo_offset = active;
    s_bypass_taps = count - 1U;
    s_instruction = UINT32_MAX;
    if (!from_idle) {
        uint8_t tx[21] = {0}, rx[11];
        for (unsigned i = 0; i < 80U; ++i) {
            const unsigned high = i < 56U || i >= 72U ? 1U : (0xe73cU >> (i - 56U)) & 1U;
            cycle(tx, i, high, 0U);
        }
        if (!debug_transport_jtag_execute(tx, rx, 81U)) {
            debug_transport_release();
            return PROBER_STATUS_IO_FAULT;
        }
    }
    uint64_t captured;
    uint32_t ctrl = ARM_JTAG_POWER_REQUEST | ARM_JTAG_STICKY_ERRORS;
    if (select_hz != hz) {
        status = debug_transport_configure_arm_jtag(hz, true);
        if (status != PROBER_STATUS_OK)
            return status;
    }
    if (read_idcode(&captured) &&
        ((captured & 0xfffU) == 0x477U) &&
        prime_dap(true)) {
        if (from_idle) {
            *id = (uint32_t)captured;
            s_generation = debug_transport_get_status().generation;
            return PROBER_STATUS_OK;
        }
        if (!s_protocol_v1)
            ctrl |= ARM_JTAG_ORUNDETECT;
        if (word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_WRITE, &ctrl)) {
            for (unsigned poll = 0; poll < 32U; ++poll) {
                if (!word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_READ, &ctrl))
                    break;
                if ((ctrl & ARM_JTAG_POWER_ACK) == ARM_JTAG_POWER_ACK) {
                    *id = (uint32_t)captured;
                    s_generation = debug_transport_get_status().generation;
                    return PROBER_STATUS_OK;
                }
            }
        }
    }
    debug_transport_release();
    return PROBER_STATUS_IO_FAULT;
}

probex_status_t arm_jtag_attach(uint32_t hz, uint8_t bypass_ir, bool from_idle, uint32_t *id)
{
    if (bypass_ir > 28U)
        return PROBER_STATUS_INVALID_ARGUMENT;
    const uint8_t lengths[] = {4U, bypass_ir};
    return arm_jtag_attach_chain(hz, lengths, bypass_ir ? 2U : 1U, 0U, from_idle, id);
}

static bool exchange_register(uint8_t flags, uint32_t *value, bool *target_fault)
{
    s_ap = UINT32_MAX;
    if (flags == 2U && !s_protocol_v1) {
        uint64_t id, rx;
        if (!read_idcode(&id) ||
            !instruction(ARM_JTAG_IR_DPACC) || !dr_frame(ARM_JTAG_RDBUFF, 0U, true, &rx))
            return false;
        *value = (uint32_t)id;
        return true;
    }
    if (flags == 0U) {
        uint64_t rx;
        if (!instruction(ARM_JTAG_IR_ABORT) || !dr_frame(0U, *value & 1U, false, &rx) ||
            !instruction(ARM_JTAG_IR_DPACC) || !dr_frame(ARM_JTAG_RDBUFF, 0U, true, &rx))
            return false;
        /* SWD ABORT bits 4:1 map to W1C CTRL/STAT bits on JTAG. */
        const uint32_t clear = ((*value & 0x06U) << 3U) | ((*value & 0x08U) << 4U) |
            ((*value & 0x10U) >> 3U);
        if (clear) {
            uint32_t ctrl = 0U;
            if (!word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_READ, &ctrl))
                return false;
            ctrl = (ctrl & ARM_JTAG_CTRL_SETTINGS) | clear;
            if (!word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_WRITE, &ctrl))
                return false;
        }
        return true;
    }
    return word_checked((flags & 1U) != 0U ? ARM_JTAG_IR_APACC : ARM_JTAG_IR_DPACC,
                        flags >> 1U, value, target_fault);
}

probex_status_t arm_jtag_batch_word(uint8_t flags, uint32_t *value, bool *target_fault)
{
    const probex_status_t status = prepare_dap();
    if (status != PROBER_STATUS_OK)
        return status;
    return exchange_register(flags, value, target_fault) ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
}

arm_jtag_reply_t arm_jtag_exchange(uint8_t flags, uint32_t *value)
{
    if ((flags & 0xf0U) || probex_transport_protocol_reset_pending() || prepare_dap() != PROBER_STATUS_OK)
        return ARM_JTAG_REPLY_PROTOCOL_ERROR;
    bool target_fault = false;
    if (!exchange_register(flags, value, &target_fault))
        return target_fault ? ARM_JTAG_REPLY_FAULT : ARM_JTAG_REPLY_PROTOCOL_ERROR;
    return (flags & 1U) != 0U ? check_status() : ARM_JTAG_REPLY_OK;
}

static bool configure_ap(unsigned ap, bool increment)
{
    if (arm_dap_prepare_legacy_tar_high(true, (uint8_t)ap) != PROBER_STATUS_OK)
        return false;
    uint32_t value = ap << 24U;
    if (!word(ARM_JTAG_IR_DPACC, ARM_JTAG_SELECT_W, &value) ||
        !word(ARM_JTAG_IR_APACC, ARM_JTAG_CS_R, &value))
        return false;
#ifdef PROBEX_AP_READY_WAIT_US
    /* DP power ACK can precede MEM-AP DeviceEn after SWJ switching.
     * Poll only a completed, clean CSW read. Never retry the data access. */
    if (!(value & 0x40U)) {
        uint32_t start = probex_pal_cycles32_now();
        uint32_t limit = (probex_pal_cycles_hz() / 1000000U) * PROBEX_AP_READY_WAIT_US;
        do {
            if (probex_transport_protocol_reset_pending() || check_status() != ARM_JTAG_REPLY_OK ||
                probex_pal_cycles32_now() - start >= limit)
                return false;
            probex_pal_delay_us(250U);
            if (!word(ARM_JTAG_IR_APACC, ARM_JTAG_CS_R, &value))
                return false;
        } while (!(value & 0x40U));
    }
#else
    if (!(value & 0x40U)) return false;
#endif
    if (!increment)
        s_sample_csw = value;
    value = (value & ~0x37U) | (increment ? 0x12U : 0x02U);
    if (!word(ARM_JTAG_IR_APACC, ARM_JTAG_CS_W, &value) || check_status() != ARM_JTAG_REPLY_OK)
        return false;
    s_ap = increment ? ap : UINT32_MAX;
    s_sample_owner = increment ? 0U : ap + 1U;
    return true;
}

static bool recover_mem_wait(uint8_t *read, uint32_t *fault_status)
{
    uint32_t value, status = 0U;
    /* WAIT discards the incoming request. Capture the preceding access's
     * result before touching CTRL/STAT or retrying the discarded scan. */
    if (!instruction(ARM_JTAG_IR_DPACC) || !read_completion(&value, NULL) ||
        !word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_READ, &status))
        return false;
    if (status & (ARM_JTAG_STICKY_ERRORS & ~ARM_JTAG_STICKY_OVERRUN)) {
        if (fault_status)
            *fault_status = status;
        return false;
    }

    if (status & ARM_JTAG_STICKY_OVERRUN) {
        /* Preserve CTRL/STAT settings and clear only the observed overrun. */
        status = (status & ARM_JTAG_CTRL_SETTINGS) | ARM_JTAG_STICKY_OVERRUN;
        if (!word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_WRITE, &status))
            return false;
    } else if (status & ARM_JTAG_ORUNDETECT) {
        /* A sampled WAIT without a corresponding overrun is ambiguous. */
        return false;
    }

    if (read)
        probex_store_le32(read, value);
    /* Only tune DRW bursts while the incrementing memory AP is selected.
     * A slow DCRSR transfer in the banked core window is unrelated. */
    if (s_ap != UINT32_MAX)
        s_mem_extra_idle = MIN(ARM_JTAG_MAX_EXTRA_IDLE, MAX(4U, s_mem_extra_idle * 2U));
    return true;
}

static bool drain(uint8_t *read, uint32_t *fault_status)
{
    uint64_t tail;
    uint32_t status = 0U;
    if (!instruction(ARM_JTAG_IR_DPACC) || !dr_frame(ARM_JTAG_RDBUFF, 0U, read != NULL, &tail))
        return false;
    if (response_ack(tail) == ARM_JTAG_ACK_WAIT)
        return recover_mem_wait(read, fault_status);
    if (!response_ok(response_ack(tail)) ||
        !word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_READ, &status))
        return false;
    if (status & ARM_JTAG_STICKY_ERRORS) {
        *fault_status = status;
        return false;
    }
    if (read)
        probex_store_le32(read, response_word(tail));
    return true;
}

static probex_status_t memory_fault(void)
{
    s_sample_owner = 0U;
    s_ap = UINT32_MAX;
    debug_transport_release();
    return probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED : PROBER_STATUS_IO_FAULT;
}

static probex_status_t recover_memory_fault(uint32_t status)
{
    if ((status & ARM_JTAG_STICKY_ERROR) && arm_jtag_active() && !probex_transport_protocol_reset_pending()) {
        /* The AP completion has been retired. Clear the observed W1C bits
         * and verify the DP before allowing another AP request. */
        uint32_t clear = status & (ARM_JTAG_CTRL_SETTINGS | ARM_JTAG_STICKY_ERRORS);
        uint32_t verified = 0U;
        if (word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_WRITE, &clear) &&
            word(ARM_JTAG_IR_DPACC, ARM_JTAG_CTRL_READ, &verified) &&
            (verified & (ARM_JTAG_POWER_ACK | ARM_JTAG_STICKY_ERRORS)) == ARM_JTAG_POWER_ACK &&
            arm_jtag_active() && !probex_transport_protocol_reset_pending()) {
            /* The failed burst can leave TAR and SELECT unsuitable for reuse. */
            s_ap = UINT32_MAX;
            return PROBER_STATUS_IO_FAULT;
        }
    }
    return memory_fault();
}

static bool drain_read_with_status(uint8_t data[4])
{
    uint64_t tail;
    uint32_t status;
    /* The DPACC status request captures the final APACC response. Poll
     * completion of that read-only request with RDBUFF as in word(). */
    if (!instruction(ARM_JTAG_IR_DPACC) || !dr_frame(ARM_JTAG_CTRL_READ, 0U, true, &tail) ||
        !response_ok(response_ack(tail)) || !read_completion(&status, NULL) ||
        check_sticky_errors(status) != ARM_JTAG_REPLY_OK)
        return false;
    probex_store_le32(data, response_word(tail));
    return true;
}

probex_status_t arm_jtag_sample_begin(uint8_t ap, uint32_t address)
{
    const probex_status_t status = prepare_dap();
    if (status != PROBER_STATUS_OK)
        return status;
    if (s_protocol_v1)
        return PROBER_STATUS_UNAVAILABLE;
    /* Select APACC before the first timestamp, just as for later reads. */
    if (!configure_ap(ap, false) || !word(ARM_JTAG_IR_APACC, ARM_JTAG_TAR_W, &address) ||
        !instruction(ARM_JTAG_IR_APACC))
        return memory_fault();
    return PROBER_STATUS_OK;
}

bool arm_jtag_sample_bypass(void) { return s_bypass_taps != 0U; }

probex_status_t arm_jtag_timer_begin(uint8_t ap, uint32_t address, bool banked)
{
    if (!fast_geometry())
        return PROBER_STATUS_UNAVAILABLE;
    const probex_status_t status = arm_jtag_sample_begin(ap, banked ? address & ~15U : address);
    if (status != PROBER_STATUS_OK)
        return status;
    uint32_t select = ((uint32_t)ap << 24U) | 0x10U;
    if ((banked && !word(ARM_JTAG_IR_DPACC, ARM_JTAG_SELECT_W, &select)) ||
        check_status() != ARM_JTAG_REPLY_OK || !instruction(ARM_JTAG_IR_APACC))
        return memory_fault();
    return PROBER_STATUS_OK;
}

/* The preceding halted-core check configured a word-increment AP.
 * BD accesses never advance TAR, so only SELECT needs restoring. */
probex_status_t arm_jtag_core_begin(uint8_t ap, uint32_t address)
{
    if (!fast_geometry() || !arm_jtag_active() || s_ap != ap || s_protocol_v1)
        return PROBER_STATUS_UNAVAILABLE;
    s_ap = UINT32_MAX;
    uint32_t select = ((uint32_t)ap << 24U) | 0x10U;
    if (!word(ARM_JTAG_IR_APACC, ARM_JTAG_TAR_W, &address) ||
        !word(ARM_JTAG_IR_DPACC, ARM_JTAG_SELECT_W, &select) ||
        check_status() != ARM_JTAG_REPLY_OK)
        return memory_fault();
    return PROBER_STATUS_OK;
}

probex_status_t arm_jtag_core_end(uint8_t ap)
{
    uint32_t select = (uint32_t)ap << 24U;
    if (!arm_jtag_active() || !word(ARM_JTAG_IR_DPACC, ARM_JTAG_SELECT_W, &select) ||
        check_status() != ARM_JTAG_REPLY_OK)
        return memory_fault();
    s_ap = ap;
    return PROBER_STATUS_OK;
}

/* Each APACC scan returns the result of its predecessor. WAIT discards
 * only the incoming request. Never repeat an accepted write. */
static bool ap_scan(unsigned opcode, uint32_t payload, uint8_t *previous, uint32_t *fault_status)
{
    uint64_t rx;
    if (!dr_frame(opcode, payload, previous != NULL, &rx))
        return false;
    if (response_ack(rx) == ARM_JTAG_ACK_WAIT) {
        if (!recover_mem_wait(previous, fault_status) || !instruction(ARM_JTAG_IR_APACC) ||
            !dr_frame(opcode, payload, false, &rx))
            return false;
        previous = NULL;
    }
    if (!response_ok(response_ack(rx)))
        return false;
    if (previous)
        probex_store_le32(previous, response_word(rx));
    return true;
}

#ifdef PROBEX_ARM_REGION_LIMIT
/* Keep SELECT and incrementing CSW across all groups. A TAR write
 * captures the preceding DRW value. ap_scan already knows how to
 * recover a discarded WAIT without replaying its accepted predecessor. */
probex_status_t arm_jtag_read_regions(uint8_t ap, const probex_arm_region_t *runs, unsigned count,
                                     uint8_t *data)
{
    const probex_status_t status = prepare_dap();
    if (status != PROBER_STATUS_OK) return status;
    uint32_t fault = 0;
    if ((s_ap != ap && !configure_ap(ap, true)) || !instruction(ARM_JTAG_IR_APACC))
        return memory_fault();
    uint8_t *previous = NULL;
    for (unsigned i = 0; i < count; ++i) {
        if (!ap_scan(ARM_JTAG_TAR_W, runs[i].address, previous, &fault))
            return recover_memory_fault(fault);
        previous = NULL;
        for (unsigned j = 0; j < runs[i].words; ++j) {
            if (!ap_scan(ARM_JTAG_DRW_R, 0, previous, &fault))
                return recover_memory_fault(fault);
            previous = data;
            data += 4;
        }
    }
    if (!drain(previous, &fault)) return recover_memory_fault(fault);
    return PROBER_STATUS_OK;
}
#endif

/* The caller holds the DHCSR window in AP bank 1. A selector write is
 * issued once, even if the core needs more than one DHCSR poll. */
probex_status_t arm_jtag_core_read(unsigned offset, uint32_t *value, const uint8_t *selector)
{
    if (!value || (offset != 0U && offset != 8U) || (offset && selector))
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (!arm_jtag_active() || probex_transport_protocol_reset_pending())
        return memory_fault();
    uint64_t response;
    uint8_t data[4];
    /* BD1 write = 010, BD0/BD2 read = 001/101 in JTAG-DP request order. */
    if (!instruction(ARM_JTAG_IR_APACC) ||
        (selector && (!dr_frame(2U, *selector, false, &response) || !response_ok(response_ack(response)))) ||
        !ap_scan(1U | (offset >> 1U), 0U, NULL, NULL) ||
        !drain_read_with_status(data))
        return memory_fault();
    *value = probex_load_le32(data);
    return PROBER_STATUS_OK;
}

/* One posted APACC per timer tick. The foreground owns fault cleanup. */
PROBER_DEBUG_RAMFUNC
bool arm_jtag_timer_read(unsigned lane, uint32_t *previous)
{
    uint64_t response;
    if (!probex_arm_jtag_scan(1U | (lane << 1U), s_bypass_taps != 0U, true, &response) ||
        (response & 7U) != ARM_JTAG_ACK_OK_FAULT)
        return false;
    *previous = (uint32_t)(response >> 3U);
    return true;
}

probex_status_t arm_jtag_sample_flush(uint8_t data[4])
{
    return drain_read_with_status(data) ? PROBER_STATUS_OK : memory_fault();
}

PROBER_DEBUG_RAMFUNC
probex_status_t arm_jtag_sample_post(uint8_t *data)
{
    uint64_t previous;
    if (!instruction(ARM_JTAG_IR_APACC) || !dr_frame(ARM_JTAG_DRW_R, 0U, data != NULL, &previous) ||
        !response_ok(response_ack(previous)))
        return memory_fault();
    if (data)
        probex_store_le32(data, response_word(previous));
    return PROBER_STATUS_OK;
}

probex_status_t arm_jtag_sample_end(uint8_t ap)
{
    if (!arm_jtag_active())
        return PROBER_STATUS_NOT_CONFIGURED;
    if (s_sample_owner != ap + 1U)
        return PROBER_STATUS_INVALID_STATE;
    s_sample_owner = 0U;
    /* The timer may have selected BD0. Restore the exact borrowed mode,
     * and only cache an AP suitable for subsequent incrementing reads. */
    uint32_t select = (uint32_t)ap << 24U;
    uint32_t csw = s_sample_csw;
    if (!word(ARM_JTAG_IR_DPACC, ARM_JTAG_SELECT_W, &select) ||
        !word(ARM_JTAG_IR_APACC, ARM_JTAG_CS_W, &csw) || check_status() != ARM_JTAG_REPLY_OK)
        return memory_fault();
    s_ap = (s_sample_csw & 0x37U) == 0x12U ? ap : UINT32_MAX;
    return PROBER_STATUS_OK;
}

static bool mem_burst(unsigned words, const uint8_t *write, uint8_t *read, uint32_t *fault_status)
{
    unsigned offset = 0U;
    unsigned stalled = 0U;
    while (offset < words) {
        uint8_t ack;
        const unsigned accepted = probex_wire_arm_jtag_mem_batch(s_bypass_taps != 0U, words - offset,
            write ? write + 4U * offset : NULL, read ? read + 4U * offset : NULL,
            s_mem_extra_idle, &ack);
        offset += accepted;
        if (offset == words)
            return true;

        stalled = accepted ? 0U : stalled + 1U;
        if (ack != ARM_JTAG_ACK_WAIT || stalled >= 8U ||
            !recover_mem_wait(read && accepted ? read + 4U * (offset - 1U) : NULL, fault_status) ||
            !instruction(ARM_JTAG_IR_APACC))
            return false;
    }
    return true;
}

/* One incrementing ADIv6 window. The first DRW retires TAR. Drain and
 * check sticky status before another TAR or any change to the AP bank. */
probex_status_t arm_jtag_apv2_window(uint32_t address, unsigned words, const uint8_t *write, uint8_t *read)
{
    if (!words || !!write == !!read || (address & 3U) ||
        words > ARM_JTAG_WINDOW_WORDS - ((address >> 2U) % ARM_JTAG_WINDOW_WORDS))
        return PROBER_STATUS_INVALID_ARGUMENT;
    const probex_status_t status = prepare_dap();
    if (status != PROBER_STATUS_OK) return status;
    if (!s_protocol_v1) return PROBER_STATUS_UNAVAILABLE;
    s_ap = UINT32_MAX;
    uint32_t fault = 0;
    if (!instruction(ARM_JTAG_IR_APACC) || !ap_scan(ARM_JTAG_TAR_W, address, NULL, &fault))
        goto failed;
    if (fast_geometry()) {
        if (!mem_burst(words, write, read, &fault)) goto failed;
    } else {
        for (unsigned i = 0; i < words; ++i) {
            if (!ap_scan(write ? ARM_JTAG_DRW_W : ARM_JTAG_DRW_R,
                         write ? probex_load_le32(write + 4U * i) : 0U,
                         read && i ? read + 4U * (i - 1U) : NULL, &fault))
                goto failed;
        }
    }
    if (drain(read ? read + 4U * (words - 1U) : NULL, &fault))
        return PROBER_STATUS_OK;
failed:
    /* The AP owner must still be able to perform bounded cleanup. */
    return probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED : PROBER_STATUS_IO_FAULT;
}

#ifdef PROBEX_ARM_MEM_PIPELINE
/* SELECT and non-incrementing CSW are owned by the current DFP run.
 * Pipeline TAR -> DRW -> CTRL/STAT, but retire each item before issuing
 * the next TAR so a target fault has an unambiguous index. */
probex_status_t arm_jtag_mem_scan(uint32_t address, bool read, uint32_t *value)
{
    uint8_t data[4];
    if (!arm_jtag_active() || probex_transport_protocol_reset_pending())
        return PROBER_STATUS_CANCELLED;
    if (!instruction(ARM_JTAG_IR_APACC) ||
        !ap_scan(ARM_JTAG_TAR_W, address, NULL, NULL) ||
        !ap_scan(read ? ARM_JTAG_DRW_R : ARM_JTAG_DRW_W, read ? 0U : *value, NULL, NULL) ||
        !drain_read_with_status(data))
        return PROBER_STATUS_IO_FAULT;
    *value = read ? probex_load_le32(data) : 0U;
    return PROBER_STATUS_OK;
}
#endif

/* TAR was set to zero without accessing memory. Reading it clears the
 * stale AP read payload on TDO before driving the address and write data
 * on TDI. The first DRW checks the new TAR write's ACK. */
static bool select_split_window(uint32_t address, uint32_t *fault_status)
{
    uint8_t echo[4];
    if (!ap_scan(ARM_JTAG_TAR_R, 0U, NULL, fault_status) ||
        !ap_scan(ARM_JTAG_TAR_W, address, echo, fault_status))
        return false;
    if (probex_load_le32(echo) == 0U)
        return true;
    /* STICKYERR can suppress the AP scans and leave a stale echo. */
    (void)drain(NULL, fault_status);
    return false;
}

probex_status_t arm_jtag_memory(uint8_t ap, uint32_t address, unsigned words,
                               const uint8_t *write, uint8_t *read)
{
    const probex_status_t status = prepare_dap();
    if (status != PROBER_STATUS_OK)
        return status;
    if (s_protocol_v1)
        return PROBER_STATUS_UNAVAILABLE;
    uint32_t fault_status = 0U;
    if (write)
        read = NULL;
    if (s_ap != ap && !configure_ap(ap, true))
        goto fault;
    const probex_board_info_t *board = probex_board_info();
    const uint32_t hz = debug_transport_get_status().clock_hz;
    const bool batch = fast_geometry() && (board->arm_mem_burst_all_rates || hz >= 1000000U);
    const bool split = batch && board->arm_jtag_split_io_min_hz && hz >= board->arm_jtag_split_io_min_hz;
    uint32_t tar = split ? 0U : address;
#ifdef PROBEX_ARM_MEM_PIPELINE
    /* The first DRW consumes the pending TAR acknowledgement. */
    if (batch && !split) {
        if (!instruction(ARM_JTAG_IR_APACC) || !ap_scan(ARM_JTAG_TAR_W, tar, NULL, &fault_status))
            goto fault;
    } else
#endif
    if (!word(ARM_JTAG_IR_APACC, ARM_JTAG_TAR_W, &tar) || !instruction(ARM_JTAG_IR_APACC) ||
        (split && !select_split_window(address, &fault_status)))
        goto fault;
    for (unsigned offset = 0; offset < words;) {
        unsigned count = MIN(words - offset, ARM_JTAG_WINDOW_WORDS - ((address >> 2U) & 255U));
        uint64_t rx;
        if (batch) {
            if (!mem_burst(count, write ? write + 4U * offset : NULL,
                                  read ? read + 4U * offset : NULL, &fault_status))
                goto fault;
        } else {
            for (unsigned i = 0; i < count; ++i) {
                const unsigned at = offset + i;
                if (!dr_frame(write ? ARM_JTAG_DRW_W : ARM_JTAG_DRW_R,
                              write ? probex_load_le32(write + 4U * at) : 0U, read && i, &rx))
                    goto fault;
                if (!response_ok(response_ack(rx))) {
                    if (response_ack(rx) == ARM_JTAG_ACK_WAIT)
                        (void)recover_mem_wait(NULL, &fault_status);
                    goto fault;
                }
                if (read && i)
                    probex_store_le32(read + 4U * (at - 1U), response_word(rx));
            }
        }
        offset += count;
        address += count * 4U;
        uint8_t cursor[4];
        uint8_t *last = read ? read + 4U * (offset - 1U) : NULL;
        if (split && write) {
            if (!ap_scan(ARM_JTAG_TAR_R, 0U, NULL, &fault_status))
                goto fault;
            last = cursor;
        }
        /* Capture the final DRW or TAR with TDI data held low on links
         * that cannot reliably shift two changing payloads together. */
        if (offset < words) {
            if (!ap_scan(ARM_JTAG_TAR_W, split ? 0U : address, last, &fault_status))
                goto fault;
        } else if (!drain(last, &fault_status)) {
            goto fault;
        }
        /* MEM-AP increment can wrap at 1 KiB or a larger boundary.
         * Check all bits inside a window and the offset at a boundary. */
        if (split && write) {
            const uint32_t mask = ARM_JTAG_WINDOW_WORDS * 4U - 1U;
            const uint32_t actual = probex_load_le32(cursor);
            if ((address & mask) ? actual != address : (actual & mask) != 0U) {
                if (offset < words)
                    (void)drain(NULL, &fault_status);
                goto fault;
            }
        }
        if (offset < words && split && !select_split_window(address, &fault_status))
            goto fault;
    }
    return PROBER_STATUS_OK;

fault:
    return recover_memory_fault(fault_status);
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_ARM */
