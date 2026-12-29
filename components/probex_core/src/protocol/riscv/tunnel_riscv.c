/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_riscv_internal.h"

#if PROBEX_ENABLE_RISCV

uint32_t g_trv_bound_generation;

PROBER_DEBUG_RAMFUNC
probex_status_t trv_reply_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status)
{
    reply->opcode = opcode;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

PROBER_DEBUG_RAMFUNC
void trv_store_width(uint8_t *destination, uint8_t width, uint64_t value)
{
    if (width == 8U) {
        probex_store_le64(destination, value);
    } else {
        probex_store_le32(destination, (uint32_t)value);
    }
}

PROBER_DEBUG_RAMFUNC
uint64_t trv_load_width(const uint8_t *source, uint8_t width)
{
    return (width == 8U) ? probex_load_le64(source) : probex_load_le32(source);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t encode_hart_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status, const riscv_hart_status_t *hart)
{
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, opcode, status);
    }
    reply->opcode = opcode;
    reply->status = PROBER_STATUS_OK;
    probex_store_le32(&reply->body[0], hart->hart_index);
    probex_store_le32(&reply->body[4], hart->dmstatus);
    reply->body[8] = hart->flags;
    reply->body_length = 9U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t encode_trigger(tunnel_reply_t *reply, uint8_t opcode, const riscv_trigger_info_t *trigger)
{
    uint8_t width = trigger->xlen_bytes;

    reply->opcode = opcode;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], trigger->index);
    reply->body[2] = width;
    reply->body[3] = trigger->type;
    reply->body[4] = trigger->kind;
    reply->body[5] = trigger->mode_mask;
    reply->body[6] = trigger->access_size;
    trv_store_width(&reply->body[7], width, trigger->tdata1);
    trv_store_width(&reply->body[7U + width], width, trigger->tdata2);
    trv_store_width(&reply->body[7U + (2U * width)], width, trigger->tdata3);
    reply->body_length = (uint16_t)(7U + (3U * width));
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_get_interface_info(const tunnel_frame_t *request, tunnel_reply_t *reply, debug_transport_status_t transport)
{
    riscv_dtm_info_t info;
    probex_status_t status;

    if (request->body_length != 0U) {
        /* Optional JTAG selection for ambiguous IR captures or multiple DTMs. */
        if (request->body_length < 2U || request->body_length != 2U + request->body[1])
            return trv_reply_status(reply, RISCV_DEBUG_OP_GET_INTERFACE_INFO, PROBER_STATUS_LENGTH_MISMATCH);
        if (tunnel_riscv_debug_stream_active())
            return trv_reply_status(reply, RISCV_DEBUG_OP_GET_INTERFACE_INFO, PROBER_STATUS_BUSY);
        status = riscv_dtm_set_jtag_chain(request->body[0], request->body + 2U, request->body[1]);
        if (status != PROBER_STATUS_OK)
            return trv_reply_status(reply, RISCV_DEBUG_OP_GET_INTERFACE_INFO, status);
        riscv_debug_invalidate();
    }
    status = riscv_dtm_get_info(&info);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_GET_INTERFACE_INFO, status);
    }

    reply->opcode = RISCV_DEBUG_OP_GET_INTERFACE_INFO;
    reply->status = PROBER_STATUS_OK;
    reply->body[0] = RISCV_DEBUG_TUNNEL_MAJOR;
    reply->body[1] = RISCV_DEBUG_TUNNEL_MINOR;
    reply->body[2] = (uint8_t)transport.type;
    probex_store_le32(&reply->body[3], transport.generation);
    const bool direct_dmi = debug_transport_is_direct_dmi(transport.type);
    const bool direct_dm = direct_dm_supported(transport.type);
    probex_store_le32(&reply->body[7], direct_dmi ?
        TUNNEL_RISCV_CAPS_DIRECT_DMI | (direct_dm ? TUNNEL_RISCV_CAPS_DIRECT_DM : 0U) : TUNNEL_RISCV_CAPABILITIES);
    probex_store_le32(&reply->body[11], info.idcode);
    probex_store_le32(&reply->body[15], info.dtmcs);
    reply->body[19] = info.version;
    reply->body[20] = info.abits;
    reply->body[21] = info.idle;
    reply->body[22] = info.dmistat;
    reply->body[23] = info.adaptive_extra_idle;
    reply->body[24] = info.busy_retry_limit;
    /* 128-bit capability mask: word 0 at [9], words 1..3 follow. Reply
     * length grew from 27 to 39 in tunnel 1.25; hosts tolerate the longer
     * reply and read absent words as zero. The trailing u32 (reply length
     * 43) adds the cumulative DMI BUSY counter for host-side diagnosis. */
    uint32_t capabilities_word1 = TUNNEL_RISCV_CAPABILITIES_WORD1;
    if (!riscv_dtm_single_tap())
        capabilities_word1 &= ~TUNNEL_RISCV_CAP1_GPCR_SOFT_RESET;
    if (transport.type == DEBUG_TRANSPORT_JTAG_GPIO && riscv_dtm_gd32vf103_chain()) {
        capabilities_word1 |= TUNNEL_RISCV_CAP1_GD32VF103_CHAIN;
    }
#if (defined(PROBEX_JTAG_FRAME_DMA) && defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION))
    /* Both backends retain the borrowed OUT slot through the checked
     * transfer and can confirm a multi-packet window with one receipt. */
    if (transport.type == DEBUG_TRANSPORT_JTAG_GPIO) {
        capabilities_word1 |= TUNNEL_RISCV_CAP1_WIDE_WRITE_WINDOW;
    }
#endif
    if (direct_dmi) {
        capabilities_word1 = direct_dm ? TUNNEL_RISCV_CAPS_DIRECT_DM_WORD1 : 0U;
        if (transport.type == DEBUG_TRANSPORT_WCH_SDI)
            capabilities_word1 |= TUNNEL_RISCV_CAP1_WCH_SDI_REGISTERS;
    }
#ifdef PROBEX_ENABLE_RV32_NATIVE_DEBUG
    if (!direct_dmi || direct_dm)
        capabilities_word1 |= (1UL << 23) | (1UL << 24) | (1UL << 25); /* RV32 native, candidate evidence, step-past */
#endif
    if (trv_dm_supported(transport.type)) {
        capabilities_word1 |= TUNNEL_RISCV_CAP1_DM_READV | TUNNEL_RISCV_CAP1_STOP_SNAPSHOT |
                              TUNNEL_RISCV_CAP1_DM_WALK | TUNNEL_RISCV_CAP1_WAIT_STOP_SNAPSHOT;
    }
    probex_store_le32(&reply->body[25], capabilities_word1);
    probex_store_le32(&reply->body[29], direct_dmi ? 0U : TUNNEL_RISCV_CAPABILITIES_WORD2);
    probex_store_le32(&reply->body[33], direct_dmi ? 0U : TUNNEL_RISCV_CAPABILITIES_WORD3);
    probex_store_le32(&reply->body[37], info.busy_response_count);
    reply->body_length = 41U;
    return PROBER_STATUS_OK;
}

/* Available before GET_INTERFACE_INFO succeeds. Keep identical IDCODEs
 * separate and report reset BYPASS TAPs in their physical positions. */
static probex_status_t handle_get_jtag_chain(const tunnel_frame_t *request, tunnel_reply_t *reply,
                                            uint32_t generation, uint16_t limit)
{
    enum { HEADER = 16U, ENTRY = 6U };
    _Static_assert(HEADER + ENTRY * RISCV_JTAG_MAX_CHAIN_TAPS <= PROBER_MIN_HOST_PAYLOAD,
                   "JTAG chain must fit the minimum host window");
    const uint8_t op = RISCV_DEBUG_OP_GET_JTAG_CHAIN;
    const uint8_t count = request->body_length ? request->body[0] : 0U;
    if (request->body_length && request->body_length != 1U + count)
        return trv_reply_status(reply, op, PROBER_STATUS_LENGTH_MISMATCH);
    if (request->body_length && !count)
        return trv_reply_status(reply, op, PROBER_STATUS_INVALID_ARGUMENT);
    if (tunnel_riscv_debug_stream_active())
        return trv_reply_status(reply, op, PROBER_STATUS_BUSY);

    riscv_jtag_chain_t chain;
    probex_status_t status = riscv_dtm_query_jtag_chain(&chain, count ? request->body + 1U : NULL, count);
    if (status != PROBER_STATUS_INVALID_ARGUMENT && status != PROBER_STATUS_UNAVAILABLE)
        riscv_debug_invalidate();
    if (status != PROBER_STATUS_OK)
        return trv_reply_status(reply, op, status);
    const unsigned size = HEADER + ENTRY * chain.tap_count;
    if (size > limit)
        return trv_reply_status(reply, op, PROBER_STATUS_OVERFLOW);

    uint8_t *body = reply->body;
    body[0] = chain.tap_count;
    body[1] = chain.ir_bits;
    body[2] = !chain.taps.ir[0] ? 0U : (count ? 2U : 1U);
    body[3] = 0U;
    probex_store_le32(body + 4U, generation);
    probex_store_le64(body + 8U, chain.capture);
    for (unsigned i = 0; i < chain.tap_count; ++i) {
        uint8_t *entry = body + HEADER + i * ENTRY;
        const bool dtm = (chain.dtm_mask & (1U << i)) != 0U;
        probex_store_le32(entry, chain.taps.id[i]);
        entry[4] = chain.taps.ir[i];
        entry[5] = dtm ? 1U : (!entry[4] && chain.taps.id[i] ? 2U : 0U);
        body[3] += dtm;
    }
    reply->opcode = op;
    reply->status = PROBER_STATUS_OK;
    reply->body_length = size;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_dmi_reset(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    probex_status_t status;
    uint32_t dtmcs;

    if (request->body_length != 0U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_DMI_RESET, PROBER_STATUS_LENGTH_MISMATCH);
    }
    status = riscv_dtm_dmi_reset(&dtmcs);
    riscv_debug_invalidate();
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_DMI_RESET, status);
    }
    reply->opcode = RISCV_DEBUG_OP_DMI_RESET;
    reply->status = PROBER_STATUS_OK;
    probex_store_le32(&reply->body[0], dtmcs);
    reply->body_length = 4U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_dtm_hard_reset(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    riscv_dtm_info_t info;
    probex_status_t status;

    if (request->body_length != 0U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_DTM_HARD_RESET, PROBER_STATUS_LENGTH_MISMATCH);
    }
    status = riscv_dtm_hard_reset();
    riscv_debug_invalidate();
    if (status == PROBER_STATUS_OK) {
        status = riscv_dtm_get_info(&info);
    }
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_DTM_HARD_RESET, status);
    }
    reply->opcode = RISCV_DEBUG_OP_DTM_HARD_RESET;
    reply->status = PROBER_STATUS_OK;
    probex_store_le32(&reply->body[0], info.dtmcs);
    reply->body_length = 4U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_verify_target_presence(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint32_t scanned_idcode = 0U;
    probex_status_t status;

    if (request->body_length != 0U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_VERIFY_TARGET_PRESENCE, PROBER_STATUS_LENGTH_MISMATCH);
    }
    status = riscv_dtm_verify_target_presence(&scanned_idcode);
    if (status != PROBER_STATUS_OK)
        riscv_debug_invalidate();
    /* Always carry the raw scanned value so the host can tell a dead line
     * (zero or all-ones) from a different, live target (valid idcode). */
    reply->opcode = RISCV_DEBUG_OP_VERIFY_TARGET_PRESENCE;
    reply->status = (uint8_t)status;
    probex_store_le32(&reply->body[0], scanned_idcode);
    reply->body_length = 4U;
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_dmi_read(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    probex_status_t status;
    uint8_t response = RISCV_DTM_DMI_RESPONSE_INVALID;
    uint32_t data;
    uint32_t address;

    if (request->body_length != 4U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_DMI_READ, PROBER_STATUS_LENGTH_MISMATCH);
    }
    address = probex_load_le32(&request->body[0]);
    status = riscv_dtm_dmi_read(address, &data, &response);
    if (status != PROBER_STATUS_OK) {
        (void)trv_reply_status(reply, RISCV_DEBUG_OP_DMI_READ, status);
        if (response != RISCV_DTM_DMI_RESPONSE_INVALID) {
            reply->body[0] = response;
            reply->body_length = 1U;
        }
        return status;
    }
    reply->opcode = RISCV_DEBUG_OP_DMI_READ;
    reply->status = PROBER_STATUS_OK;
    probex_store_le32(&reply->body[0], data);
    reply->body_length = 4U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_dmi_write(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    probex_status_t status;
    uint8_t response = RISCV_DTM_DMI_RESPONSE_INVALID;
    uint32_t address;
    uint32_t data;

    if (request->body_length != 8U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_DMI_WRITE, PROBER_STATUS_LENGTH_MISMATCH);
    }
    address = probex_load_le32(&request->body[0]);
    data = probex_load_le32(&request->body[4]);
    status = riscv_dtm_dmi_write(address, data, &response);
    riscv_debug_invalidate();
    if (status != PROBER_STATUS_OK) {
        (void)trv_reply_status(reply, RISCV_DEBUG_OP_DMI_WRITE, status);
        if (response != RISCV_DTM_DMI_RESPONSE_INVALID) {
            reply->body[0] = response;
            reply->body_length = 1U;
        }
        return status;
    }
    return trv_reply_status(reply, RISCV_DEBUG_OP_DMI_WRITE, PROBER_STATUS_OK);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_get_dm_info(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    riscv_debug_info_t info;
    probex_status_t status;

    if (request->body_length != 0U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_GET_DM_INFO, PROBER_STATUS_LENGTH_MISMATCH);
    }
    status = riscv_debug_get_info(&info);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_GET_DM_INFO, status);
    }
    reply->opcode = RISCV_DEBUG_OP_GET_DM_INFO;
    reply->status = PROBER_STATUS_OK;
    reply->body[0] = info.dm_version;
    reply->body[1] = info.hartsel_bits;
    probex_store_le32(&reply->body[2], info.selected_hart);
    probex_store_le32(&reply->body[6], info.dmstatus);
    probex_store_le32(&reply->body[10], info.abstractcs);
    probex_store_le32(&reply->body[14], info.sbcs);
    probex_store_le32(&reply->body[18], info.capabilities);
    reply->body[22] = info.datacount;
    reply->body[23] = info.progbufsize;
    reply->body[24] = info.sbasize;
    reply->body[25] = info.sbaccess_mask;
    reply->body[26] = info.last_cmderr;
    reply->body[27] = info.last_sberror;
    reply->body_length = 28U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_hart_command(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    riscv_hart_status_t hart;
    probex_status_t status;
    uint8_t opcode = request->opcode;

    if (opcode == RISCV_DEBUG_OP_SELECT_HART) {
        if (request->body_length != 4U) {
            return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
        }
        status = riscv_debug_select_hart(probex_load_le32(&request->body[0]), &hart);
    } else if ((opcode == RISCV_DEBUG_OP_STEP) || (opcode == RISCV_DEBUG_OP_RESET_HART)) {
        if (request->body_length != 1U) {
            return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
        }
        if ((request->body[0] & ~1U) != 0U) {
            return trv_reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        }
        if (opcode == RISCV_DEBUG_OP_STEP) {
            status = riscv_debug_step((request->body[0] & 1U) != 0U, &hart);
        } else {
            status = riscv_debug_reset_hart((request->body[0] & 1U) != 0U, &hart);
        }
    } else {
        if (request->body_length != 0U) {
            return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
        }
        switch (opcode) {
        case RISCV_DEBUG_OP_GET_HART_STATUS:
            status = riscv_debug_get_hart_status(&hart);
            break;
        case RISCV_DEBUG_OP_HALT:
            status = riscv_debug_halt(&hart);
            break;
        case RISCV_DEBUG_OP_RESUME:
            status = riscv_debug_resume(&hart);
            break;
        default:
            status = PROBER_STATUS_UNSUPPORTED_OPCODE;
            break;
        }
    }
    return encode_hart_status(reply, opcode, status, &hart);
}

static bool trigger_hit(const riscv_trigger_info_t *trigger)
{
    if (trigger->type == 2U) { /* legacy mcontrol */
        return (trigger->tdata1 & (1ULL << 20)) != 0U;
    }
    if (trigger->type == 6U) { /* mcontrol6 */
        return (trigger->tdata1 & ((1ULL << 22) | (1ULL << 25))) != 0U;
    }
    return false;
}

static bool trigger_matches_address(const riscv_trigger_info_t *trigger)
{
    uint8_t select_bit;

    if ((trigger->type != 2U) && (trigger->type != 6U)) {
        return false;
    }
    select_bit = trigger->type == 2U ? 19U : 21U;
    return (trigger->kind != 0U) && ((trigger->tdata1 & (1ULL << select_bit)) == 0U) && ((trigger->tdata1 & 0x0F80U) == 0U) && /* exact, unchained */
           ((trigger->tdata1 & 0xF000U) == 0x1000U);                                                                           /* debug action */
}

/* Keep optional trigger scanning in XIP. The common no-scan wait stays in ILM. */
static __attribute__((noinline)) probex_status_t
wait_trigger_evidence(const riscv_hart_status_t *hart, uint8_t width, uint16_t trigger_count,
                      uint64_t dpc, riscv_trigger_info_t *selected, uint8_t *detail_flags)
{
    if ((hart->flags & RISCV_HART_STATUS_HAVE_RESET) != 0U) {
        *detail_flags |= RISCV_DEBUG_WAIT_FLAG_TRIGGER_SCAN_INCOMPLETE | RISCV_DEBUG_WAIT_FLAG_TRIGGER_ATTRIBUTION_UNAVAILABLE;
        return PROBER_STATUS_OK;
    }
    riscv_trigger_info_t inferred_trigger = { 0 };
    riscv_trigger_info_t hit_trigger = { 0 };
    uint16_t inferred_index = UINT16_MAX;
    uint16_t hit_count = 0U;
    bool inferred_ambiguous = false;
    bool unreliable = false;

    uint64_t saved_select;
    probex_status_t status = riscv_debug_read_register(0x07A0U, width, &saved_select);
    if (status != PROBER_STATUS_OK) {
        *detail_flags |= RISCV_DEBUG_WAIT_FLAG_TRIGGER_SCAN_INCOMPLETE | RISCV_DEBUG_WAIT_FLAG_TRIGGER_ATTRIBUTION_UNAVAILABLE;
        return PROBER_STATUS_OK;
    }
    for (uint16_t index = 0U; index < trigger_count; ++index) {
        riscv_trigger_info_t trigger;
        status = riscv_debug_get_trigger(index, width, &trigger);
        if (status != PROBER_STATUS_OK) {
            *detail_flags |= RISCV_DEBUG_WAIT_FLAG_TRIGGER_SCAN_INCOMPLETE;
            unreliable = true;
            continue;
        }
        if ((trigger.type == 6U) && ((trigger.tdata1 & (1ULL << 26)) != 0U)) {
            unreliable = true;
            continue;
        }
        if (trigger_hit(&trigger)) {
            ++hit_count;
            hit_trigger = trigger;
            unreliable |= !trigger_matches_address(&trigger);
            continue;
        }
        /* Some HPM5151 type-2 triggers implement no readable hit bit.
         * An execute trigger is still uniquely attributable when its
         * programmed address is the halted DPC.  Data triggers cannot
         * be inferred this way and remain explicitly unattributed. */
        if (trigger_matches_address(&trigger) && (trigger.kind == RISCV_TRIGGER_KIND_EXECUTE) && (trigger.tdata2 == dpc)) {
            if (inferred_index == UINT16_MAX) {
                inferred_index = index;
                inferred_trigger = trigger;
            } else {
                inferred_ambiguous = true;
            }
        }
    }
    status = riscv_debug_restore_trigger_select(hart, width, saved_select);
    if (status != PROBER_STATUS_OK)
        return PROBER_STATUS_IO_FAULT; /* A selector write was attempted; not a pre-dispatch refusal. */
    /* A first hit is not a complete answer: later slots may also hit
     * or fail to read. Publish only after the full requested scan. */
    if (!unreliable && (hit_count == 1U)) {
        *selected = hit_trigger;
        *detail_flags |= RISCV_DEBUG_WAIT_FLAG_TRIGGER_VALID;
    } else if (!unreliable && (hit_count == 0U) && (inferred_index != UINT16_MAX) && !inferred_ambiguous) {
        *selected = inferred_trigger;
        *detail_flags |= RISCV_DEBUG_WAIT_FLAG_TRIGGER_VALID | RISCV_DEBUG_WAIT_FLAG_TRIGGER_INFERRED_DPC;
    } else {
        *detail_flags |= RISCV_DEBUG_WAIT_FLAG_TRIGGER_ATTRIBUTION_UNAVAILABLE;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t
handle_wait_hart_stop(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    riscv_hart_status_t hart;
    riscv_trigger_info_t trigger = { .index = UINT16_MAX };
    uint64_t dpc = 0U;
    uint64_t dcsr = 0U;
    uint16_t poll_limit;
    uint16_t polls_used = 0U;
    uint16_t trigger_count;
    uint8_t state;
    uint8_t detail_flags = 0U;
    uint8_t width;
    probex_status_t status = PROBER_STATUS_OK;

    if (request->body_length != 5U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WAIT_HART_STOP, PROBER_STATUS_LENGTH_MISMATCH);
    }
    width = request->body[0];
    poll_limit = probex_load_le16(&request->body[1]);
    trigger_count = probex_load_le16(&request->body[3]);
    if (((width != 4U) && (width != 8U)) || (poll_limit == 0U) || (poll_limit > RISCV_DEBUG_WAIT_MAX_POLLS) || (trigger_count > RISCV_DEBUG_MAX_TRIGGERS)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WAIT_HART_STOP, PROBER_STATUS_INVALID_ARGUMENT);
    }

    do {
        /* **The peeking reader, not the host-facing one.** `WAIT_HART_STOP`
         * polls in a loop, and a loop that consumed the reset edge on its first
         * iteration would swallow a reset the host has not been told about
         * yet. Loader::call now consumes this bounded response when the
         * capability is advertised; leave the reset edge for the explicit
         * host-facing status reader. */
        status = riscv_debug_peek_hart_status(&hart);
        ++polls_used;
        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WAIT_HART_STOP, status);
        }
    } while (((hart.flags & (RISCV_HART_STATUS_HALTED | RISCV_HART_STATUS_UNAVAILABLE | RISCV_HART_STATUS_NONEXISTENT)) == 0U) && (polls_used < poll_limit));

    if ((hart.flags & RISCV_HART_STATUS_HALTED) != 0U) {
        uint8_t cause;

        state = RISCV_DEBUG_WAIT_STATE_HALTED;
        status = riscv_debug_read_register(0x07B1U, width, &dpc);
        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WAIT_HART_STOP, status);
        }
        status = riscv_debug_read_register(0x07B0U, width, &dcsr);
        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WAIT_HART_STOP, status);
        }
        detail_flags |= RISCV_DEBUG_WAIT_FLAG_REGISTERS_VALID;
        cause = (uint8_t)((dcsr >> 6) & 7U);
        if ((cause == 2U) && (trigger_count != 0U)) {
            status = wait_trigger_evidence(&hart, width, trigger_count, dpc, &trigger, &detail_flags);
            if (status != PROBER_STATUS_OK)
                return trv_reply_status(reply, RISCV_DEBUG_OP_WAIT_HART_STOP, status);
        }
    } else if ((hart.flags & (RISCV_HART_STATUS_UNAVAILABLE | RISCV_HART_STATUS_NONEXISTENT)) != 0U) {
        state = RISCV_DEBUG_WAIT_STATE_UNAVAILABLE;
    } else {
        state = RISCV_DEBUG_WAIT_STATE_RUNNING;
        detail_flags |= RISCV_DEBUG_WAIT_FLAG_EXPIRED;
    }

    reply->opcode = RISCV_DEBUG_OP_WAIT_HART_STOP;
    reply->status = PROBER_STATUS_OK;
    reply->body[0] = state;
    reply->body[1] = detail_flags;
    probex_store_le16(&reply->body[2], polls_used);
    probex_store_le32(&reply->body[4], hart.hart_index);
    probex_store_le32(&reply->body[8], hart.dmstatus);
    reply->body[12] = hart.flags;
    reply->body[13] = (uint8_t)((dcsr >> 6) & 7U);
    reply->body[14] = trigger.type;
    reply->body[15] = trigger.kind;
    reply->body[16] = trigger.access_size;
    reply->body[17] = 0U;
    probex_store_le16(&reply->body[18], trigger.index);
    probex_store_le16(&reply->body[20], 0U);
    trv_store_width(&reply->body[22], width, dpc);
    trv_store_width(&reply->body[22U + width], width, trigger.tdata2);
    reply->body_length = (uint16_t)(22U + (2U * width));
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_read_register(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint64_t value;
    uint16_t regno;
    uint8_t width;
    probex_status_t status;

    if (request->body_length != 3U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_REGISTER, PROBER_STATUS_LENGTH_MISMATCH);
    }
    width = request->body[0];
    regno = probex_load_le16(&request->body[1]);
    status = riscv_debug_read_register(regno, width, &value);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_REGISTER, status);
    }
    reply->opcode = RISCV_DEBUG_OP_READ_REGISTER;
    reply->status = PROBER_STATUS_OK;
    trv_store_width(&reply->body[0], width, value);
    reply->body_length = width;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_write_register(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint16_t regno;
    uint8_t width;
    probex_status_t status;

    if (request->body_length < 3U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTER, PROBER_STATUS_LENGTH_MISMATCH);
    }
    width = request->body[0];
    if (((width != 4U) && (width != 8U)) || (request->body_length != (uint16_t)(3U + width))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTER,
                            (width == 4U || width == 8U) ? PROBER_STATUS_LENGTH_MISMATCH : PROBER_STATUS_INVALID_ARGUMENT);
    }
    regno = probex_load_le16(&request->body[1]);
    status = riscv_debug_write_register(regno, width, trv_load_width(&request->body[3], width));
    return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTER, status);
}

/* Batch register operations deliberately carry one status per item.  A bad or
 * unavailable CSR therefore does not discard valid GPRs from the same GDB `g`
 * packet.  The entire request is structurally validated before any target
 * access, so malformed traffic cannot cause a partial write. */
PROBER_DEBUG_RAMFUNC
static probex_status_t begin_register_snapshot(bool *resume)
{
    riscv_hart_status_t hart;
    probex_status_t status = riscv_debug_peek_hart_status(&hart);
    *resume = false;
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((hart.flags & RISCV_HART_STATUS_RUNNING) != 0U) {
        status = riscv_debug_halt(NULL);
        *resume = status == PROBER_STATUS_OK;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t finish_register_snapshot(bool resume, tunnel_reply_t *reply)
{
    if (resume) {
        probex_status_t status = riscv_debug_resume(NULL);
        if (status != PROBER_STATUS_OK) {
            return trv_reply_status(reply, reply->opcode, status);
        }
    }
    return (probex_status_t)reply->status;
}

PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os")))
static probex_status_t handle_read_registers_batch(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    size_t request_offset;
    size_t reply_offset;
    uint16_t count;
    uint16_t index;
    riscv_debug_register_batch_t batch = { 0 };

    if (request->body_length < RISCV_DEBUG_BATCH_HEADER_SIZE) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_REGISTERS_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
    }
    count = probex_load_le16(&request->body[0]);
    if ((count == 0U) || (count > RISCV_DEBUG_MAX_BATCH_READ_COUNT)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_REGISTERS_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (request->body_length != (uint16_t)(RISCV_DEBUG_BATCH_HEADER_SIZE + ((size_t)count * 3U))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_READ_REGISTERS_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
    }
    size_t required = RISCV_DEBUG_BATCH_REPLY_HEADER_SIZE;
    for (index = 0U, request_offset = RISCV_DEBUG_BATCH_HEADER_SIZE; index < count; ++index, request_offset += 3U) {
        uint8_t width = request->body[request_offset];
        if ((width != 4U) && (width != 8U)) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_READ_REGISTERS_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
        }
        required += 2U + width;
    }
    if (required > response_limit) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }

#ifdef PROBEX_RV32_REGISTER_PIPELINE
    if (count >= 2U && count <= RISCV_DEBUG_SNAPSHOT_REGS) {
        uint16_t regs[RISCV_DEBUG_SNAPSHOT_REGS];
        const uint8_t *item = request->body + RISCV_DEBUG_BATCH_HEADER_SIZE;
        for (index = 0U; index < count; ++index, item += 3U) {
            if (item[0] != 4U) break;
            regs[index] = probex_load_le16(item + 1U);
        }
        if (index == count) {
            uint32_t values[RISCV_DEBUG_SNAPSHOT_REGS];
            probex_status_t errors[RISCV_DEBUG_SNAPSHOT_REGS];
            bool handled;
            const probex_status_t rc = riscv_debug_try_gpr_reads(regs, count, values, errors, &handled);
            if (rc != PROBER_STATUS_OK) {
                return trv_reply_status(reply, request->opcode, rc);
            }
            if (handled) {
                reply->opcode = request->opcode;
                reply->status = PROBER_STATUS_OK;
                probex_store_le16(reply->body, count);
                uint8_t *dst = reply->body + RISCV_DEBUG_BATCH_REPLY_HEADER_SIZE;
                for (index = 0U; index < count; ++index, dst += 6U) {
                    dst[0] = (uint8_t)errors[index];
                    dst[1] = 4U;
                    probex_store_le32(dst + 2U, errors[index] == PROBER_STATUS_OK ? values[index] : 0U);
                    if (reply->status == PROBER_STATUS_OK) {
                        reply->status = dst[0];
                    }
                }
                reply->body_length = (uint16_t)required;
                return (probex_status_t)reply->status;
            }
        }
    }
#endif

    bool resume;
    probex_status_t status = begin_register_snapshot(&resume);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, request->opcode, status);
    }
    reply->opcode = RISCV_DEBUG_OP_READ_REGISTERS_BATCH;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], count);
    request_offset = RISCV_DEBUG_BATCH_HEADER_SIZE;
    reply_offset = RISCV_DEBUG_BATCH_REPLY_HEADER_SIZE;
    riscv_dtm_packed_scope_begin(true);
    status = riscv_debug_begin_register_reads(&batch);
    if (status != PROBER_STATUS_OK) {
        riscv_dtm_packed_scope_end();
        trv_reply_status(reply, request->opcode, status);
        return finish_register_snapshot(resume, reply);
    }
    for (index = 0U; index < count; ++index) {
        uint64_t value = 0U;
        uint8_t width = request->body[request_offset];
        uint16_t regno = probex_load_le16(&request->body[request_offset + 1U]);
        const uint32_t next_regno = index + 1U < count && request->body[request_offset + 3U] == 4U
            ? probex_load_le16(&request->body[request_offset + 4U]) : UINT32_MAX;
        status = riscv_debug_read_register_batch_item(&batch, regno, width, &value, next_regno);

        if (status != PROBER_STATUS_OK) {
            value = 0U;
            if (reply->status == PROBER_STATUS_OK)
                reply->status = (uint8_t)status;
        }
        reply->body[reply_offset] = (uint8_t)status;
        reply->body[reply_offset + 1U] = width;
        trv_store_width(&reply->body[reply_offset + 2U], width, value);
        request_offset += 3U;
        reply_offset += 2U + width;
    }
    status = riscv_debug_end_register_reads(&batch);
    riscv_dtm_packed_scope_end();
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, request->opcode, status);
    }
    reply->body_length = (uint16_t)reply_offset;
    return finish_register_snapshot(resume, reply);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_write_registers_batch(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    size_t offset;
    uint16_t count;
    uint16_t index;
    riscv_debug_register_batch_t batch = { 0 };

    if (request->body_length < RISCV_DEBUG_BATCH_HEADER_SIZE) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
    }
    count = probex_load_le16(&request->body[0]);
    if ((count == 0U) || (count > RISCV_DEBUG_MAX_BATCH_WRITE_COUNT)) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
    }

    offset = RISCV_DEBUG_BATCH_HEADER_SIZE;
    for (index = 0U; index < count; ++index) {
        uint8_t width;
        if (offset + 3U > request->body_length) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
        }
        width = request->body[offset];
        if ((width != 4U) && (width != 8U)) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH, PROBER_STATUS_INVALID_ARGUMENT);
        }
        if (offset + 3U + width > request->body_length) {
            return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
        }
        offset += 3U + width;
    }
    if (offset != request->body_length) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH, PROBER_STATUS_LENGTH_MISMATCH);
    }

    if (RISCV_DEBUG_BATCH_REPLY_HEADER_SIZE + count > response_limit) {
        return trv_reply_status(reply, request->opcode, PROBER_STATUS_OVERFLOW);
    }
    reply->opcode = RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], count);
    offset = RISCV_DEBUG_BATCH_HEADER_SIZE;
    for (index = 0U; index < count; ++index) {
        uint8_t width = request->body[offset];
        uint16_t regno = probex_load_le16(&request->body[offset + 1U]);
        uint64_t value = trv_load_width(&request->body[offset + 3U], width);
        probex_status_t status = riscv_debug_write_register_batch_item(&batch, regno, width, value);

        if (status != PROBER_STATUS_OK && reply->status == PROBER_STATUS_OK)
            reply->status = (uint8_t)status;
        reply->body[RISCV_DEBUG_BATCH_REPLY_HEADER_SIZE + index] = (uint8_t)status;
        offset += 3U + width;
    }
    reply->body_length = (uint16_t)(RISCV_DEBUG_BATCH_REPLY_HEADER_SIZE + count);
    return (probex_status_t)reply->status;
}

/* Values use a fixed 64-bit wire field, independent of the selected hart.
 * Validate the whole batch before issuing any CSR operation. A MISA write
 * must come last because it can change the width of later CSR operations. */
#ifndef PROBEX_LIMIT_DEBUG_ILM
PROBER_DEBUG_RAMFUNC
#endif
__attribute__((optimize("Os")))
static probex_status_t handle_csr_batch(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    const uint8_t opcode = RISCV_DEBUG_OP_CSR_BATCH;
    if (request->body_length < 1U)
        return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const unsigned count = request->body[0];
    if (count == 0U || count > RISCV_DEBUG_CSR_BATCH_MAX)
        return trv_reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (request->body_length != 1U + 11U * count)
        return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    if (2U + 9U * count > response_limit)
        return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);

    const uint8_t *items = &request->body[1];
    bool all_reads = true;
    for (unsigned i = 0U; i < count; ++i) {
        const uint8_t *item = items + 11U * i;
        const uint16_t csr = probex_load_le16(item + 1U);
        if (item[0] > 1U || csr > 0x0fffU ||
            (item[0] == 0U && probex_load_le64(item + 3U) != 0U) ||
            (item[0] == 1U && csr == 0x0301U && i + 1U != count))
            return trv_reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        all_reads = all_reads && item[0] == 0U;
    }

    bool resume = false;
    probex_status_t status = all_reads ? begin_register_snapshot(&resume) : PROBER_STATUS_OK;
    uint8_t width;
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_get_hart_xlen(&width);
    }
    if (status == PROBER_STATUS_OK && width == 4U) {
        for (unsigned i = 0U; i < count; ++i) {
            if (probex_load_le32(items + 11U * i + 7U) != 0U) {
                status = PROBER_STATUS_INVALID_ARGUMENT;
                break;
            }
        }
    }
    if (status != PROBER_STATUS_OK) {
        trv_reply_status(reply, opcode, status);
        return finish_register_snapshot(resume, reply);
    }

    riscv_debug_register_batch_t batch = { 0 };
    reply->opcode = opcode;
    reply->status = PROBER_STATUS_OK;
    reply->body[0] = width;
    reply->body[1] = (uint8_t)count;
    riscv_dtm_packed_scope_begin(all_reads);
    if (all_reads) {
        status = riscv_debug_begin_register_reads(&batch);
        if (status != PROBER_STATUS_OK) {
            riscv_dtm_packed_scope_end();
            trv_reply_status(reply, opcode, status);
            return finish_register_snapshot(resume, reply);
        }
    }
    for (unsigned i = 0U; i < count; ++i) {
        const uint8_t *item = items + 11U * i;
        uint8_t *result = &reply->body[2U + 9U * i];
        const uint16_t csr = probex_load_le16(item + 1U);
        uint64_t value = 0U;
        if (item[0] == 1U) {
            status = riscv_debug_write_register_batch_item(&batch, csr, width, probex_load_le64(item + 3U));
        } else {
            const uint32_t next_csr = all_reads && i + 1U < count
                ? probex_load_le16(item + 12U) : UINT32_MAX;
            status = riscv_debug_read_register_batch_item(&batch, csr, width, &value, next_csr);
        }
        if (status != PROBER_STATUS_OK && reply->status == PROBER_STATUS_OK)
            reply->status = (uint8_t)status;
        result[0] = (uint8_t)status;
        probex_store_le64(result + 1U, status == PROBER_STATUS_OK ? value : 0U);
    }
    status = riscv_debug_end_register_reads(&batch);
    riscv_dtm_packed_scope_end();
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, opcode, status);
    }
    reply->body_length = (uint16_t)(2U + 9U * count);
    return finish_register_snapshot(resume, reply);
}


void tunnel_riscv_debug_invalidate(void)
{
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    (void)tunnel_riscv_debug_pause_memory_write();
#endif
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
    (void)tunnel_riscv_debug_pause_memory_read();
#endif
    if (g_trv_periodic_region_stream.paced_stream)
        (void)riscv_debug_paced_sample_stop();
    trv_discard_sample_prefetch();
    memset(&g_trv_read_stream, 0, sizeof(g_trv_read_stream));
    memset(&g_trv_write_stream, 0, sizeof(g_trv_write_stream));
    memset(&g_trv_periodic_stream, 0, sizeof(g_trv_periodic_stream));
    memset(&g_trv_periodic_block_stream, 0, sizeof(g_trv_periodic_block_stream));
    memset(&g_trv_periodic_region_stream, 0, sizeof(g_trv_periodic_region_stream));
    g_trv_stream_abort_opcode = 0U;
    g_trv_stream_abort_status = 0U;
    g_trv_last_stream_opcode = 0U;
    g_trv_bound_generation = 0U;
    riscv_debug_invalidate();
    riscv_dtm_invalidate();
}


typedef struct {
    riscv_hart_status_t hart;
    uint64_t select;
} trigger_selection_t;

static probex_status_t save_trigger_selection(uint8_t width, trigger_selection_t *selection)
{
    if (width != 4U && width != 8U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    const uint8_t state_mask = RISCV_HART_STATUS_HALTED | RISCV_HART_STATUS_RUNNING |
        RISCV_HART_STATUS_UNAVAILABLE | RISCV_HART_STATUS_NONEXISTENT | RISCV_HART_STATUS_HAVE_RESET;
    probex_status_t status = riscv_debug_peek_hart_status(&selection->hart);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((selection->hart.flags & state_mask) != RISCV_HART_STATUS_HALTED) {
        return PROBER_STATUS_INVALID_STATE;
    }
    return riscv_debug_read_register(0x07A0U, width, &selection->select);
}

static probex_status_t finish_trigger_selection(uint8_t width, const trigger_selection_t *selection,
                                                 probex_status_t status)
{
    const probex_status_t restored = riscv_debug_restore_trigger_select(&selection->hart, width, selection->select);
    return restored == PROBER_STATUS_OK ? status : restored;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_enum_triggers(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    uint16_t count;
    uint16_t mask;
    probex_status_t status;

    if (request->body_length != 1U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_ENUM_TRIGGERS, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t width = request->body[0];
    trigger_selection_t selection;
    status = save_trigger_selection(width, &selection);
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_enumerate_triggers(width, &count, &mask);
        status = finish_trigger_selection(width, &selection, status);
    }
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_ENUM_TRIGGERS, status);
    }
    reply->opcode = RISCV_DEBUG_OP_ENUM_TRIGGERS;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], count);
    probex_store_le16(&reply->body[2], mask);
    reply->body_length = 4U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_get_trigger(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    riscv_trigger_info_t trigger;
    probex_status_t status;

    if (request->body_length != 3U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_GET_TRIGGER, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t width = request->body[0];
    trigger_selection_t selection;
    status = save_trigger_selection(width, &selection);
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_get_trigger(probex_load_le16(&request->body[1]), width, &trigger);
        status = finish_trigger_selection(width, &selection, status);
    }
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_GET_TRIGGER, status);
    }
    return encode_trigger(reply, RISCV_DEBUG_OP_GET_TRIGGER, &trigger);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_configure_trigger(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    riscv_trigger_info_t trigger;
    uint8_t width;
    probex_status_t status;

    if (request->body_length < 6U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_CONFIGURE_TRIGGER, PROBER_STATUS_LENGTH_MISMATCH);
    }
    width = request->body[0];
    if (((width != 4U) && (width != 8U)) || ((request->body_length != (uint16_t)(6U + width)) && (request->body_length != (uint16_t)(10U + width)))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_CONFIGURE_TRIGGER,
                            (width == 4U || width == 8U) ? PROBER_STATUS_LENGTH_MISMATCH : PROBER_STATUS_INVALID_ARGUMENT);
    }
    const bool extended = request->body_length == (uint16_t)(10U + width);
    const uint8_t *ext = &request->body[6U + width];
    if (extended && ((ext[1] > 1U) || (ext[2] > 1U) || (ext[3] > 1U))) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_CONFIGURE_TRIGGER, PROBER_STATUS_INVALID_ARGUMENT);
    }
    trigger_selection_t selection;
    status = save_trigger_selection(width, &selection);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_CONFIGURE_TRIGGER, status);
    }
    if (extended) {
        status =
            riscv_debug_configure_trigger_match(probex_load_le16(&request->body[1]), width, request->body[3], request->body[4], request->body[5],
                                                trv_load_width(&request->body[6], width), ext[0], ext[1] != 0U, ext[2] != 0U, ext[3] != 0U, &trigger);
    } else {
        status = riscv_debug_configure_trigger(probex_load_le16(&request->body[1]), width, request->body[3], request->body[4], request->body[5],
                                               trv_load_width(&request->body[6], width), &trigger);
    }
    status = finish_trigger_selection(width, &selection, status);
    if (status != PROBER_STATUS_OK) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_CONFIGURE_TRIGGER, status);
    }
    return encode_trigger(reply, RISCV_DEBUG_OP_CONFIGURE_TRIGGER, &trigger);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_clear_trigger(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    probex_status_t status;

    if (request->body_length != 3U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_CLEAR_TRIGGER, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t width = request->body[0];
    trigger_selection_t selection;
    status = save_trigger_selection(width, &selection);
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_clear_trigger(probex_load_le16(&request->body[1]), width);
        status = finish_trigger_selection(width, &selection, status);
    }
    return trv_reply_status(reply, RISCV_DEBUG_OP_CLEAR_TRIGGER, status);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_fence_i(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    riscv_debug_fence_result_t result;
    if (request->body_length != 1U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_FENCE_I, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if (request->body[0] != 4U && request->body[0] != 8U) {
        return trv_reply_status(reply, RISCV_DEBUG_OP_FENCE_I, PROBER_STATUS_INVALID_ARGUMENT);
    }
    (void)riscv_debug_fence_i(request->body[0], &result);
    reply->opcode = RISCV_DEBUG_OP_FENCE_I;
    const probex_status_t status = result.primary_status != PROBER_STATUS_OK ?
        (probex_status_t)result.primary_status : (probex_status_t)result.cleanup_status;
    reply->status = status;
    reply->body[0] = result.primary_status;
    reply->body[1] = result.cleanup_status;
    reply->body[2] = result.flags;
    reply->body[3] = result.observed_cmderr;
    reply->body_length = RISCV_DEBUG_FENCE_RESPONSE_SIZE;
    return status;
}


static bool direct_dmi_opcode_supported(debug_transport_type_t type, uint8_t opcode)
{
    switch (opcode) {
    case RISCV_DEBUG_OP_GET_INTERFACE_INFO:
    case RISCV_DEBUG_OP_DMI_READ:
    case RISCV_DEBUG_OP_DMI_WRITE:
        return true;
    case RISCV_DEBUG_OP_GET_DM_INFO:
    case RISCV_DEBUG_OP_SELECT_HART:
    case RISCV_DEBUG_OP_GET_HART_STATUS:
    case RISCV_DEBUG_OP_HALT:
    case RISCV_DEBUG_OP_RESUME:
    case RISCV_DEBUG_OP_STEP:
    case RISCV_DEBUG_OP_RESET_HART:
    case RISCV_DEBUG_OP_WAIT_HART_STOP:
    case RISCV_DEBUG_OP_FENCE_I:
    case RISCV_DEBUG_OP_READ_REGISTER:
    case RISCV_DEBUG_OP_WRITE_REGISTER:
    case RISCV_DEBUG_OP_READ_REGISTERS_BATCH:
    case RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH:
    case RISCV_DEBUG_OP_CSR_BATCH:
    case RISCV_DEBUG_OP_READ_MEMORY:
    case RISCV_DEBUG_OP_WRITE_MEMORY:
    case RISCV_DEBUG_OP_READ_MEMORY_PROGBUF:
    case RISCV_DEBUG_OP_WRITE_MEMORY_PROGBUF:
    case RISCV_DEBUG_OP_READ_MEMORY_SBA:
    case RISCV_DEBUG_OP_WRITE_MEMORY_SBA:
    case RISCV_DEBUG_OP_READ_MEMORY_ABSTRACT:
    case RISCV_DEBUG_OP_WRITE_MEMORY_ABSTRACT:
    case RISCV_DEBUG_OP_FILL_MEMORY:
    case RISCV_DEBUG_OP_WRITE_MEMORY_BATCH:
    case RISCV_DEBUG_OP_READ_MEMORY_BATCH:
    case RISCV_DEBUG_OP_ENUM_TRIGGERS:
    case RISCV_DEBUG_OP_GET_TRIGGER:
    case RISCV_DEBUG_OP_CONFIGURE_TRIGGER:
    case RISCV_DEBUG_OP_CLEAR_TRIGGER:
    case RISCV_DEBUG_OP_WAIT_STOP_SNAPSHOT:
    case RISCV_DEBUG_OP_STOP_SNAPSHOT:
    case RISCV_DEBUG_OP_DM_WALK:
    case RISCV_DEBUG_OP_DM_READV:
#ifdef PROBEX_ENABLE_RV32_NATIVE_DEBUG
    case RISCV_DEBUG_OP_RV32_NATIVE:
#endif
        return direct_dm_supported(type);
    default:
        return false;
    }
}

/* Keep the dispatcher outside the slot used by the wire engines. */
PROBEX_SCAN_SHARED_RAMFUNC
probex_status_t tunnel_riscv_debug_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    debug_transport_status_t transport;
    const uint8_t opcode = request->opcode;
    const uint16_t response_limit = tunnel_response_limit(session);
    transport = debug_transport_get_status();
    if (!transport.configured) {
        tunnel_riscv_debug_invalidate();
        return trv_reply_status(reply, opcode, PROBER_STATUS_NOT_CONFIGURED);
    }
    if (debug_transport_is_direct_dmi(transport.type) && !direct_dmi_opcode_supported(transport.type, opcode))
        return trv_reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    if (g_trv_bound_generation != transport.generation) {
        tunnel_riscv_debug_invalidate();
        g_trv_bound_generation = transport.generation;
    }
    trv_expire_inactive_read_stream();
#ifdef PROBEX_ENABLE_RV32_NATIVE_DEBUG
    if (opcode == RISCV_DEBUG_OP_RV32_NATIVE) {
        return trv_rv32_native(session, request, reply, transport.generation);
    }
#endif
    if (g_trv_read_stream.active && (opcode != RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM)) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_BUSY);
    }
    if (tunnel_riscv_debug_stream_active() &&
        ((opcode == RISCV_DEBUG_OP_READ_MEMORY_STREAM) || (opcode == RISCV_DEBUG_OP_WRITE_MEMORY_STREAM) || (opcode == RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP) ||
         (opcode == RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP) || (opcode == RISCV_DEBUG_OP_PERIODIC_REGION_DUMP))) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_BUSY);
    }
    if (g_trv_write_stream.active && (opcode != RISCV_DEBUG_OP_WRITE_MEMORY_STREAM) && (opcode != RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM)) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_BUSY);
    }

    uint16_t required = 0U;
    switch (opcode) {
    case RISCV_DEBUG_OP_GET_INTERFACE_INFO:
        required = 41U;
        break;
    case RISCV_DEBUG_OP_GET_DM_INFO:
        required = 28U;
        break;
    case RISCV_DEBUG_OP_FENCE_I:
        required = RISCV_DEBUG_FENCE_RESPONSE_SIZE;
        break;
    case RISCV_DEBUG_OP_WAIT_HART_STOP:
        if (request->body_length == 5U && (request->body[0] == 4U || request->body[0] == 8U)) {
            required = (uint16_t)(22U + 2U * request->body[0]);
        }
        break;
    case RISCV_DEBUG_OP_GET_TRIGGER:
    case RISCV_DEBUG_OP_CONFIGURE_TRIGGER:
        if (request->body_length >= 1U && (request->body[0] == 4U || request->body[0] == 8U)) {
            required = (uint16_t)(7U + 3U * request->body[0]);
        }
        break;
    default:
        break; /* Other fixed replies fit the minimum negotiated body. */
    }
    if (required > response_limit) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }

    switch (opcode) {
    case RISCV_DEBUG_OP_GET_INTERFACE_INFO:
        return handle_get_interface_info(request, reply, transport);
    case RISCV_DEBUG_OP_GET_JTAG_CHAIN:
        return handle_get_jtag_chain(request, reply, transport.generation, response_limit);
    case RISCV_DEBUG_OP_DMI_RESET:
        return handle_dmi_reset(request, reply);
    case RISCV_DEBUG_OP_DTM_HARD_RESET:
        return handle_dtm_hard_reset(request, reply);
    case RISCV_DEBUG_OP_VERIFY_TARGET_PRESENCE:
        return handle_verify_target_presence(request, reply);
    case RISCV_DEBUG_OP_DMI_READ:
        return handle_dmi_read(request, reply);
    case RISCV_DEBUG_OP_DMI_WRITE:
        return handle_dmi_write(request, reply);
    case RISCV_DEBUG_OP_GET_DM_INFO:
        return handle_get_dm_info(request, reply);
    case RISCV_DEBUG_OP_SELECT_HART:
    case RISCV_DEBUG_OP_GET_HART_STATUS:
    case RISCV_DEBUG_OP_HALT:
    case RISCV_DEBUG_OP_RESUME:
    case RISCV_DEBUG_OP_STEP:
    case RISCV_DEBUG_OP_RESET_HART:
        return handle_hart_command(request, reply);
    case RISCV_DEBUG_OP_WAIT_HART_STOP:
        return handle_wait_hart_stop(request, reply);
    case RISCV_DEBUG_OP_FENCE_I:
        return handle_fence_i(request, reply);
    case RISCV_DEBUG_OP_READ_REGISTER:
        return handle_read_register(request, reply);
    case RISCV_DEBUG_OP_WRITE_REGISTER:
        return handle_write_register(request, reply);
    case RISCV_DEBUG_OP_READ_REGISTERS_BATCH:
        return handle_read_registers_batch(request, reply, response_limit);
    case RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH:
        return handle_write_registers_batch(request, reply, response_limit);
    case RISCV_DEBUG_OP_WAIT_STOP_SNAPSHOT:
    case RISCV_DEBUG_OP_STOP_SNAPSHOT:
    case RISCV_DEBUG_OP_DM_WALK:
    case RISCV_DEBUG_OP_DM_READV:
        if (!trv_dm_supported(transport.type)) {
            return trv_reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
        }
        if (opcode == RISCV_DEBUG_OP_STOP_SNAPSHOT || opcode == RISCV_DEBUG_OP_WAIT_STOP_SNAPSHOT) {
            return trv_handle_stop_snapshot(request, reply, response_limit);
        }
        return trv_handle_readv(request, reply, response_limit);
    case RISCV_DEBUG_OP_CSR_BATCH:
        return handle_csr_batch(request, reply, response_limit);
    case RISCV_DEBUG_OP_READ_MEMORY:
    case RISCV_DEBUG_OP_WRITE_MEMORY:
    case RISCV_DEBUG_OP_READ_MEMORY_PROGBUF:
    case RISCV_DEBUG_OP_WRITE_MEMORY_PROGBUF:
    case RISCV_DEBUG_OP_READ_MEMORY_SBA:
    case RISCV_DEBUG_OP_WRITE_MEMORY_SBA:
    case RISCV_DEBUG_OP_READ_MEMORY_ABSTRACT:
    case RISCV_DEBUG_OP_WRITE_MEMORY_ABSTRACT:
        return trv_handle_memory(request, reply, response_limit);
    case RISCV_DEBUG_OP_RTT_READ_UP_SBA:
    case RISCV_DEBUG_OP_RTT_WRITE_DOWN_SBA: {
        riscv_dtm_rtt_sba_tail(true);
        probex_status_t status = trv_handle_rtt_transfer(request, reply, response_limit);
        riscv_dtm_rtt_sba_tail(false);
        riscv_dtm_packed_scope_end();
        return status;
    }
    case RISCV_DEBUG_OP_MEMORY_RING_READ_SBA:
    case RISCV_DEBUG_OP_MEMORY_RING_WRITE_SBA:
        return trv_handle_memory_ring(request, reply, response_limit);
    case RISCV_DEBUG_OP_FILL_MEMORY:
        return trv_handle_fill_memory(request, reply);
    case RISCV_DEBUG_OP_WRITE_MEMORY_BATCH:
        return trv_handle_write_memory_batch(request, reply);
    case RISCV_DEBUG_OP_READ_MEMORY_BATCH:
        return trv_handle_read_memory_batch(request, reply, response_limit);
    case RISCV_DEBUG_OP_READ_MEMORY_STREAM:
        return trv_handle_memory_read_stream(request, reply, response_limit);
    case RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM:
        return trv_handle_cancel_memory_stream(request, reply);
    case RISCV_DEBUG_OP_WRITE_MEMORY_STREAM:
        return trv_handle_memory_write_stream(request, reply);
    case RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP:
        return trv_handle_periodic_memory_dump(request, reply, response_limit);
    case RISCV_DEBUG_OP_PERIODIC_REGION_DUMP:
        return trv_handle_periodic_memory_region_dump(request, reply, response_limit);
    case RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP:
        return trv_handle_periodic_memory_block_dump(request, reply, response_limit);
    case RISCV_DEBUG_OP_ENUM_TRIGGERS:
        return handle_enum_triggers(request, reply);
    case RISCV_DEBUG_OP_GET_TRIGGER:
        return handle_get_trigger(request, reply);
    case RISCV_DEBUG_OP_CONFIGURE_TRIGGER:
        return handle_configure_trigger(request, reply);
    case RISCV_DEBUG_OP_CLEAR_TRIGGER:
        return handle_clear_trigger(request, reply);
    default:
        return trv_reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    }
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
