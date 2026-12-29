/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_reset.h"
#include <string.h>
#include "debug_transport.h"
#include "probex_pal.h"
#include "reset_transaction.h"
#include "riscv_debug.h"
#include "riscv_dtm.h"
#include "tunnel_control.h"
#include "tunnel_riscv_debug.h"

static reset_transaction_t s_reset;
static riscv_ndm_reset_t s_ndm;
static riscv_hart_status_t s_hart;
static uint32_t s_token;
static uint32_t s_generation;
static uint8_t s_mechanism;
static uint8_t s_halt_after_reset;
static riscv_soc_write_t s_soc_writes[RISCV_SOC_WRITE_MAX];
static uint8_t s_soc_write_count;
static riscv_gpcr_reset_t s_gpcr;

/* HPM targets need a short recovery interval after DMCONTROL.ndmreset is
 * released before the first DMSTATUS/discovery access. HPS may request a
 * longer millisecond settle interval; this is only the unconditional floor. */
#define NDM_RESET_SETTLE_FLOOR_US 100U

static uint64_t now_us(void)
{
    uint64_t cycles = probex_pal_cycles_now();
    uint32_t hz = probex_pal_cycles_hz();
    uint64_t seconds;
    uint32_t remainder;

    if (hz == 0U) {
        return 0U;
    }
    /* The quotient/remainder form is the same instant as
     * `(cycles / hz) * 1000000 + ((cycles % hz) * 1000000) / hz` without
     * pulling the 64-bit `__umoddi3` helper into the RAM image. */
    seconds = cycles / hz;
    remainder = (uint32_t)(cycles - seconds * hz);
    return seconds * 1000000U + ((uint64_t)remainder * 1000000U) / hz;
}

/* This check also runs on every non-reset request. */
#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
bool tunnel_reset_owned(void)
{
    return reset_transaction_owned(&s_reset);
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
static bool is_recovery_takeover(const tunnel_frame_t *request)
{
    if (s_reset.phase != RESET_PHASE_RECOVERY || request->tunnel_id != PROBER_TUNNEL_CONTROL) {
        return false;
    }
    const uint8_t opcode = request->opcode;
    return opcode == CONTROL_OP_HELLO || opcode == CONTROL_OP_RESET_SESSION ||
        opcode == CONTROL_OP_ENTER_BOOTLOADER;
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
bool tunnel_reset_request_allowed(const tunnel_frame_t *request)
{
    if (!tunnel_reset_owned() || is_recovery_takeover(request)) {
        return true;
    }
    /* A reset in progress retains exclusive target access. */
    return request->tunnel_id == PROBER_TUNNEL_RISCV_DEBUG && request->opcode == RISCV_DEBUG_OP_RESET_TRANSACTION;
}

void tunnel_reset_takeover(const tunnel_frame_t *request)
{
    if (is_recovery_takeover(request)) {
        tunnel_reset_abandon();
    }
}

static __attribute__((noinline)) void tunnel_reset_advance(void)
{
    reset_action_t action = reset_transaction_next(&s_reset, now_us(), false, debug_transport_drive_allowed(s_generation));
    probex_status_t status = PROBER_STATUS_OK;
    switch (action) {
    case RESET_ACTION_ASSERT:
        if (s_mechanism == 0U) {
            status = riscv_debug_ndm_assert(&s_ndm, s_halt_after_reset != 0U);
        } else if (s_mechanism == 2U) {
            status = riscv_debug_hart_reset_assert(&s_ndm, s_halt_after_reset != 0U);
        } else if (s_mechanism == 3U) {
            status = riscv_debug_soc_write_assert(s_soc_writes, s_soc_write_count, &s_ndm);
        } else if (s_mechanism == 4U) {
            status = riscv_debug_gpcr_assert(&s_gpcr, &s_ndm);
        } else {
            status = debug_transport_tap_reset() ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
        }
        break;
    case RESET_ACTION_DEASSERT:
        /* Mechanism 3 has no pin or control bit to release: the register write
         * itself triggered the reset and the observe phase follows. Mechanism 4
         * releases the GPCR control bit it just asserted, re-synchronises the
         * TAP/DMI and marks the shared reset state released. */
        if (s_mechanism == 0U || s_mechanism == 2U) {
            status = riscv_debug_ndm_deassert(&s_ndm);
        } else if (s_mechanism == 4U) {
            status = riscv_debug_gpcr_deassert(&s_gpcr, &s_ndm);
        }
        break;
    case RESET_ACTION_DISCOVER:
        if (s_mechanism == 4U) {
            status = riscv_debug_gpcr_observe(&s_ndm, &s_hart);
        } else if (s_mechanism != 1U) {
            status = riscv_debug_ndm_observe(&s_ndm, &s_hart);
        } else {
            /* TAP reset does not promise a DM/hart state. */
            riscv_debug_invalidate();
            riscv_dtm_invalidate();
        }
        break;
    case RESET_ACTION_CLEANUP:
        /* Cancel or timeout may reach cleanup while GPCR still owns the TAP. */
        if (s_mechanism == 4U && s_ndm.attempted != 0U && s_ndm.deasserted == 0U) {
            status = riscv_debug_gpcr_deassert(&s_gpcr, &s_ndm);
            if (status != PROBER_STATUS_OK) {
                break;
            }
        }
        if (s_mechanism != 1U) {
            status = riscv_debug_ndm_cleanup(&s_ndm);
        } else {
            riscv_debug_invalidate();
            riscv_dtm_invalidate();
        }
        break;
    case RESET_ACTION_RELEASE_ONLY:
        debug_transport_release();
        break;
    case RESET_ACTION_NONE:
    default:
        return;
    }
    reset_transaction_ack(&s_reset, action, status, now_us());
}

/* Recovery keeps exclusive ownership but progresses only after a host takeover. */
bool tunnel_reset_needs_poll(void)
{
    return tunnel_reset_owned() && s_reset.phase != RESET_PHASE_RECOVERY;
}

PROBER_DEBUG_RAMFUNC
void tunnel_reset_poll(void)
{
    if (tunnel_reset_needs_poll())
        tunnel_reset_advance();
}

void tunnel_reset_abandon(void)
{
    /* Called after transport emergency release. Do not perform DMI cleanup. */
    if (tunnel_reset_owned()) {
        s_reset.release_only = 1U;
        s_reset.status = PROBER_STATUS_SAFETY_INTERLOCK;
        s_reset.in_flight = RESET_ACTION_NONE;
        s_reset.phase = RESET_PHASE_CLEANUP;
        tunnel_reset_poll();
    }
}

static probex_status_t answer(tunnel_reply_t *reply, probex_status_t status)
{
    reply->opcode = RISCV_DEBUG_OP_RESET_TRANSACTION;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    probex_store_le32(&reply->body[0], s_token);
    reply->body[4] = s_reset.phase;
    reply->body[5] = s_reset.status;
    reply->body[6] = s_reset.cleanup_status;
    reply->body[7] = s_mechanism;
    reply->body[8] = s_hart.flags;
    reply->body[9] = s_mechanism == 2U ? s_ndm.method : 0U;
    probex_store_le16(&reply->body[10], (uint16_t)(s_reset.settle_us / 1000U));
    probex_store_le16(&reply->body[12], (uint16_t)(s_reset.assert_us / 1000U));
    probex_store_le32(&reply->body[14], s_hart.hart_index);
    reply->body_length = 18U;
    return status;
}

probex_status_t tunnel_reset_handle(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint32_t token;
    uint8_t command;
    probex_status_t status;
    debug_transport_status_t transport;
    if (request->body_length < 5U) {
        return answer(reply, PROBER_STATUS_LENGTH_MISMATCH);
    }
    command = request->body[0];
    token = probex_load_le32(&request->body[1]);
    if (command == 0U) {
        if (request->body_length < 17U) {
            return answer(reply, PROBER_STATUS_LENGTH_MISMATCH);
        }
        if (tunnel_reset_owned() || tunnel_riscv_debug_any_stream_active()) {
            return answer(reply, PROBER_STATUS_BUSY);
        }
        /* body[6] carries request flags: bit0 asks the mechanism to land a
         * halted hart (NDM and Hart combine the reset bit and HALTREQ in one
         * DMCONTROL write). Unknown flag bits are refused. */
        uint8_t mechanism = request->body[5];
        uint8_t flags = request->body[6];
        if (token == 0U || token <= s_token || mechanism > 4U || (flags & ~(uint8_t)1U) != 0U ||
            (mechanism == 1U && (flags != 0U || probex_load_le16(&request->body[7]) != 0U))) {
            return answer(reply, PROBER_STATUS_INVALID_ARGUMENT);
        }
        if (mechanism == 4U) {
            /* Private GPCR soft reset: a fixed 12-byte parameter block. */
            if (flags != 0U || request->body_length != 29U || probex_load_le16(request->body + 23U) != 0U) {
                return answer(reply, PROBER_STATUS_INVALID_ARGUMENT);
            }
            s_gpcr.ir_addr = request->body[17];
            s_gpcr.ir_data = request->body[18];
            s_gpcr.ir_bits = request->body[19];
            s_gpcr.address_bits = request->body[20];
            s_gpcr.address = probex_load_le16(&request->body[21]);
            s_gpcr.reserved = 0U;
            /* The block is {ir_addr, ir_data, ir_bits, address_bits,
             * address:u16, reserved:u16, mask:u32}: the mask is the 32-bit field
             * at byte 8 of the block, i.e. body[25]. */
            s_gpcr.mask = probex_load_le32(&request->body[25]);
            if (s_gpcr.ir_bits == 0U || s_gpcr.ir_bits > 16U || s_gpcr.address_bits == 0U || s_gpcr.address_bits > 32U || s_gpcr.mask == 0U) {
                return answer(reply, PROBER_STATUS_INVALID_ARGUMENT);
            }
            s_soc_write_count = 0U;
        } else if (mechanism == 3U) {
            /* Register-write reset: the write list follows the fixed 17-byte
             * header, one 12-byte {addr,value,mask} entry each. The halt flag is
             * not accepted here because the trigger and the halt are separate
             * writes; the host writes DMCONTROL.HALTREQ after the reset. */
            size_t writes = (request->body_length - 17U) / 12U;
            if (flags != 0U || writes == 0U || writes > RISCV_SOC_WRITE_MAX || request->body_length != 17U + writes * 12U) {
                return answer(reply, PROBER_STATUS_INVALID_ARGUMENT);
            }
            for (size_t index = 0U; index < writes; index++) {
                const uint8_t *entry = &request->body[17U + index * 12U];
                s_soc_writes[index].addr = probex_load_le32(&entry[0]);
                s_soc_writes[index].value = probex_load_le32(&entry[4]);
                s_soc_writes[index].mask = probex_load_le32(&entry[8]);
                if ((s_soc_writes[index].addr & 0x3U) != 0U || (s_soc_writes[index].value & ~s_soc_writes[index].mask) != 0U) {
                    return answer(reply, PROBER_STATUS_INVALID_ARGUMENT);
                }
            }
            s_soc_write_count = (uint8_t)writes;
        } else {
            if (request->body_length != 17U) {
                return answer(reply, PROBER_STATUS_LENGTH_MISMATCH);
            }
            s_soc_write_count = 0U;
        }
        transport = debug_transport_get_status();
        if (!debug_transport_drive_allowed(transport.generation)) {
            return answer(reply, PROBER_STATUS_SAFETY_INTERLOCK);
        }
#if PROBEX_ENABLE_RISCV
        if (mechanism == 4U && riscv_dtm_context_matches(transport.generation) && !riscv_dtm_single_tap())
            return answer(reply, PROBER_STATUS_UNAVAILABLE);
#endif
        status = reset_transaction_start(&s_reset, now_us(), probex_load_le16(&request->body[7]), probex_load_le16(&request->body[9]),
                                         probex_load_le16(&request->body[11]), probex_load_le16(&request->body[13]),
                                         probex_load_le16(&request->body[15]), mechanism == 1U ? 0U : NDM_RESET_SETTLE_FLOOR_US);
        if (status != PROBER_STATUS_OK) {
            return answer(reply, status);
        }
        s_token = token;
        s_generation = transport.generation;
        s_mechanism = mechanism;
        s_halt_after_reset = (uint8_t)(flags & 1U);
        memset(&s_ndm, 0, sizeof(s_ndm));
        memset(&s_hart, 0, sizeof(s_hart));
    } else {
        if (request->body_length != 5U) {
            return answer(reply, PROBER_STATUS_LENGTH_MISMATCH);
        }
        if (command > 3U || (token != s_token && !(command == 1U && token == 0U))) {
            return answer(reply, PROBER_STATUS_INVALID_ARGUMENT);
        }
        if (command == 2U && tunnel_reset_owned()) {
            s_reset.cancel_requested = 1U;
        } else if (command == 3U && !reset_transaction_retry_cleanup(&s_reset)) {
            return answer(reply, PROBER_STATUS_INVALID_STATE);
        }
    }
    return answer(reply, PROBER_STATUS_OK);
}
