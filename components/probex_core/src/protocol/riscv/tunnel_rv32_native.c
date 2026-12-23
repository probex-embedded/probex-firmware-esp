/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file tunnel_rv32_native.c @brief Bounded, verified RV32 debug transactions. */
#include "tunnel_riscv_internal.h"

enum {
    NATIVE_INVENTORY, NATIVE_INSTALL, NATIVE_REMOVE, NATIVE_RESULT,
    NATIVE_PATCH, NATIVE_EVIDENCE, NATIVE_STEP_PAST,
    NATIVE_HEADER = 9U, NATIVE_REPLY = 12U, NATIVE_COMPARISON = 6U,
    NATIVE_POINT = 24U, NATIVE_MAX_CHAIN = 4U,
    NATIVE_MAX_REPLY = NATIVE_REPLY + NATIVE_MAX_CHAIN * NATIVE_POINT,
    NATIVE_CSR_TSELECT = 0x7A0U, NATIVE_CSR_TDATA1 = 0x7A1U,
    NATIVE_CSR_DCSR = 0x7B0U, NATIVE_CSR_DPC = 0x7B1U,
    STEP_REPLY = 20U,
    EVIDENCE_HEADER = 20U, EVIDENCE_ITEM = 16U, EVIDENCE_MAX_SLOTS = 4U,
};

enum { STEP_NOT_ISSUED, STEP_MAYBE_ISSUED, STEP_NEW_STOP };

typedef struct {
    uint32_t word[3];
} trigger_words_t;

typedef struct {
    trigger_words_t before;
    trigger_words_t after;
} trigger_change_t;

typedef struct {
    uint32_t nonce;
    uint32_t generation;
    uint32_t id;
    uint32_t hart;
    uint16_t length;
    uint8_t body[NATIVE_MAX_REPLY];
} native_result_t;

static native_result_t last_mutation;

static trigger_words_t trigger_words(const riscv_trigger_info_t *info)
{
    return (trigger_words_t){{(uint32_t)info->tdata1, (uint32_t)info->tdata2, (uint32_t)info->tdata3}};
}

static void encode_words(uint8_t *body, const trigger_words_t *words)
{
    for (uint8_t i = 0; i < 3; ++i) {
        probex_store_le32(&body[4U * i], words->word[i]);
    }
}

static trigger_words_t decode_words(const uint8_t *body)
{
    return (trigger_words_t){{probex_load_le32(body), probex_load_le32(body + 4), probex_load_le32(body + 8)}};
}

static bool inert_control(uint32_t control)
{
    uint32_t mask = 0xF8000000UL; /* type and dmode */

    switch (control >> 28) {
    case 0U:
        break;
    case 2U:
        mask |= (0x3FUL << 21) | 0x58U; /* maskmax, M/S/U */
        break;
    case 6U:
        mask |= (3UL << 23) | 0x58U; /* VS/VU/M/S/U */
        break;
    default:
        return false;
    }
    return (control & ~mask) == 0U;
}

static bool chain_head(uint32_t control)
{
    uint32_t type = control >> 28;

    return (type == 2U || type == 6U) && (control & (1U << 11)) != 0U;
}

/* These two revisions hardwire dmode low. Require a halted core's full
 * identity, and never infer data-trigger support from a writable CSR. */
static bool wch_fixed_dmode(uint8_t kind)
{
    uint32_t chip;
    uint8_t response;
    uint64_t arch, impl;
    if (!debug_transport_is_direct_dmi(debug_transport_get_status().type) ||
        riscv_dtm_dmi_read(0x7FU, &chip, &response) != PROBER_STATUS_OK || response != 0U ||
        riscv_debug_read_register(0xF12U, 4U, &arch) != PROBER_STATUS_OK ||
        riscv_debug_read_register(0xF13U, 4U, &impl) != PROBER_STATUS_OK || impl != 0xDC688003U)
        return false;
    return (chip == 0x46700010U && arch == 0xDC68D876U) ||
           (chip == 0x31500010U && arch == 0xDC68D866U && kind == RISCV_TRIGGER_KIND_EXECUTE);
}

static bool trigger_exact(const riscv_trigger_info_t *info, uint8_t kind, uint8_t mode, uint8_t match)
{
    if (info->kind != kind || info->mode_mask != mode || info->tdata3 != 0U ||
        ((info->tdata1 & (1UL << 27)) == 0U && !(info->type == 2U && wch_fixed_dmode(kind)))) {
        return false;
    }
    if (match == 1U && info->type == 2U) {
        uint32_t encoded = (uint32_t)info->tdata2;
        uint8_t log_size = 1U;
        for (; (encoded & 1U) != 0U; encoded >>= 1U) {
            ++log_size;
        }
        return log_size <= ((info->tdata1 >> 21U) & 0x3FU);
    }
    return true;
}

static bool same_trigger(const trigger_words_t *actual, const trigger_words_t *expected, bool ignore_hit)
{
    uint32_t hit = 0U;

    if (ignore_hit) {
        switch (expected->word[0] >> 28) {
        case 2U: hit = 1UL << 20; break;
        case 6U: hit = (1UL << 22) | (1UL << 25); break;
        default: break;
        }
    }
    return ((actual->word[0] ^ expected->word[0]) & ~hit) == 0U &&
           actual->word[1] == expected->word[1] && actual->word[2] == expected->word[2];
}

static probex_status_t write_trigger(uint16_t index, const trigger_words_t *words)
{
    uint64_t value;
    probex_status_t status = riscv_debug_write_register(NATIVE_CSR_TSELECT, 4U, index);

    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_read_register(NATIVE_CSR_TSELECT, 4U, &value);
    }
    if (status == PROBER_STATUS_OK && value != index) {
        status = PROBER_STATUS_INVALID_STATE;
    }
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_write_register(NATIVE_CSR_TDATA1, 4U, 0U);
    }
    for (uint8_t i = 1U; i < 3U && status == PROBER_STATUS_OK; ++i) {
        status = riscv_debug_write_register(NATIVE_CSR_TDATA1 + i, 4U, words->word[i]);
    }
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_write_register(NATIVE_CSR_TDATA1, 4U, words->word[0]);
    }
    for (uint8_t i = 0U; i < 3U && status == PROBER_STATUS_OK; ++i) {
        status = riscv_debug_read_register(NATIVE_CSR_TDATA1 + i, 4U, &value);
        if (status == PROBER_STATUS_OK && value != words->word[i]) {
            status = PROBER_STATUS_IO_FAULT;
        }
    }
    return status;
}

static bool restore_triggers(uint16_t start, const trigger_change_t *changes, uint8_t count)
{
    bool verified = true;

    /* Remove the chain head before disconnecting any member. */
    for (uint8_t i = 0; i < count; ++i) {
        if (write_trigger(start + i, &changes[i].before) != PROBER_STATUS_OK) {
            verified = false;
        }
    }
    return verified;
}

static probex_status_t install(const uint8_t *body, uint8_t *result, probex_status_t *cleanup)
{
    trigger_change_t changes[NATIVE_MAX_CHAIN];
    const uint8_t count = body[3];
    const uint32_t reserved = probex_load_le32(body + 4);
    uint8_t free = 0U;
    bool previous_chain = false;
    bool unsupported = false;
    probex_status_t status = PROBER_STATUS_RESOURCE_CONFLICT;

    for (uint16_t index = 0; index < RISCV_DEBUG_MAX_TRIGGERS; ++index) {
        riscv_trigger_info_t info;
        status = riscv_debug_get_trigger(index, 4U, &info);
        if (status == PROBER_STATUS_INVALID_ARGUMENT) {
            break; /* tselect saturated. */
        }
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (previous_chain || !inert_control((uint32_t)info.tdata1) || (reserved & (1UL << index)) != 0U) {
            free = 0U;
        } else {
            changes[free++].before = trigger_words(&info);
        }
        previous_chain = chain_head((uint32_t)info.tdata1);
        if (free != count) {
            continue;
        }

        const uint16_t start = index + 1U - count;
        /* A halted target cannot run with a partially programmed chain. Arm
         * the head last so the following slot already has Debug ownership. */
        for (uint8_t next = count; next > 0U; --next) {
            const uint8_t i = next - 1U;
            const uint8_t *cmp = body + 8U + i * NATIVE_COMPARISON;
            status = riscv_debug_configure_trigger_match(start + i, 4U, body[0], body[1], body[2],
                probex_load_le32(cmp + 2), cmp[0], (cmp[1] & 1U) != 0U, next != count, (cmp[1] & 2U) != 0U, &info);
            if (status == PROBER_STATUS_OK && !trigger_exact(&info, body[0], body[1], cmp[0])) {
                status = PROBER_STATUS_UNAVAILABLE;
            }
            if (status != PROBER_STATUS_OK) {
                /* The failing write may have reached the target. */
                if (!restore_triggers(start + i, &changes[i], count - i)) {
                    *cleanup = PROBER_STATUS_IO_FAULT;
                }
                break;
            }
            changes[i].after = trigger_words(&info);
        }
        if (status == PROBER_STATUS_OK && count > 1U) {
            for (uint8_t i = 0U; i < count && status == PROBER_STATUS_OK; ++i) {
                status = riscv_debug_get_trigger(start + i, 4U, &info);
                if (status == PROBER_STATUS_OK) {
                    const trigger_words_t actual = trigger_words(&info);
                    if (!same_trigger(&actual, &changes[i].after, false)) {
                        status = PROBER_STATUS_UNAVAILABLE;
                    }
                }
            }
            if (status != PROBER_STATUS_OK && !restore_triggers(start, changes, count)) {
                *cleanup = PROBER_STATUS_IO_FAULT;
            }
        }
        if (status == PROBER_STATUS_OK) {
            result[3] = count;
            probex_store_le16(result + 4, start);
            for (uint8_t i = 0U; i < count; ++i) {
                uint8_t *member = result + NATIVE_REPLY + i * NATIVE_POINT;
                encode_words(member, &changes[i].before);
                encode_words(member + 12U, &changes[i].after);
            }
            return PROBER_STATUS_OK;
        }
        if (*cleanup != PROBER_STATUS_OK || status != PROBER_STATUS_UNAVAILABLE) {
            return status;
        }
        unsupported = true;
        /* A different contiguous run may support the requested comparison. */
        for (uint8_t i = 1U; i < count; ++i) {
            changes[i - 1U].before = changes[i].before;
        }
        --free;
    }
    return unsupported ? PROBER_STATUS_UNAVAILABLE : PROBER_STATUS_RESOURCE_CONFLICT;
}

static probex_status_t remove_point(const uint8_t *body, probex_status_t *cleanup)
{
    trigger_change_t changes[NATIVE_MAX_CHAIN];
    const uint8_t start = body[0];
    const uint8_t count = body[1];

    if (start != 0U) {
        riscv_trigger_info_t previous;
        probex_status_t status = riscv_debug_get_trigger(start - 1U, 4U, &previous);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (chain_head((uint32_t)previous.tdata1)) {
            return PROBER_STATUS_RESOURCE_CONFLICT;
        }
    }
    for (uint8_t i = 0U; i < count; ++i) {
        const uint8_t *member = body + 2U + i * NATIVE_POINT;
        riscv_trigger_info_t current;
        probex_status_t status = riscv_debug_get_trigger(start + i, 4U, &current);

        if (status != PROBER_STATUS_OK) {
            return status;
        }
        changes[i].before = decode_words(member);
        changes[i].after = decode_words(member + 12U);
        const trigger_words_t actual = trigger_words(&current);
        if (!inert_control(changes[i].before.word[0]) ||
            chain_head(changes[i].after.word[0]) != (i + 1U < count) ||
            (!same_trigger(&actual, &changes[i].after, true) && !same_trigger(&actual, &changes[i].before, false))) {
            return PROBER_STATUS_RESOURCE_CONFLICT;
        }
    }
    if (!restore_triggers(start, changes, count)) {
        *cleanup = PROBER_STATUS_IO_FAULT;
        return PROBER_STATUS_IO_FAULT;
    }
    return PROBER_STATUS_OK;
}

static probex_status_t write_instruction(uint32_t address, uint8_t width, const uint8_t *bytes, bool *context_uncertain)
{
    uint8_t verified[4];
    riscv_debug_fence_result_t fence;
    probex_status_t status = riscv_debug_write_memory_progbuf(address, 1U, bytes, width);

    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_read_memory_progbuf(address, 1U, verified, width);
    }
    if (status == PROBER_STATUS_OK && memcmp(bytes, verified, width) != 0) {
        status = PROBER_STATUS_IO_FAULT;
    }
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_fence_i(4U, &fence);
        *context_uncertain = (fence.flags & RISCV_DEBUG_FENCE_CONTEXT_UNCERTAIN) != 0U;
    }
    return status;
}

static probex_status_t patch(const uint8_t *body, probex_status_t *cleanup)
{
    const uint8_t width = body[0];
    const uint32_t address = probex_load_le32(body + 1);
    const uint8_t *before = body + 5, *after = body + 9;
    uint8_t original[4];
    bool context_uncertain = false;
    bool dcsr_written = false;
    uint64_t dcsr = 0U;
    probex_status_t status = riscv_debug_read_memory_progbuf(address, 1U, original, width);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (memcmp(original, before, width) != 0) {
        return PROBER_STATUS_RESOURCE_CONFLICT;
    }
    const uint32_t ebreak = width == 2U ? 0x9002U : 0x00100073U;
    if (probex_load_le32(after) == ebreak) {
        const uint64_t wanted = (1ULL << 15) | (1ULL << 13) | (1ULL << 12);
        status = riscv_debug_read_register(NATIVE_CSR_DCSR, 4U, &dcsr);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((dcsr & wanted) != wanted) {
            const uint64_t required = (dcsr & 3U) == 3U ? 1ULL << 15 : (dcsr & 3U) == 1U ? 1ULL << 13 : 1ULL << 12;
            uint64_t actual;
            dcsr_written = true;
            status = riscv_debug_write_register(NATIVE_CSR_DCSR, 4U, dcsr | wanted);
            if (status == PROBER_STATUS_OK) {
                status = riscv_debug_read_register(NATIVE_CSR_DCSR, 4U, &actual);
                if (status == PROBER_STATUS_OK && (actual & required) == 0U) {
                    status = PROBER_STATUS_UNAVAILABLE;
                }
            }
            if (status != PROBER_STATUS_OK) {
                goto rollback_dcsr;
            }
        }
    }
    status = write_instruction(address, width, after, &context_uncertain);
    if (status != PROBER_STATUS_OK &&
        (context_uncertain || write_instruction(address, width, before, &context_uncertain) != PROBER_STATUS_OK)) {
        *cleanup = PROBER_STATUS_IO_FAULT;
    }
rollback_dcsr:
    if (status != PROBER_STATUS_OK && dcsr_written && !context_uncertain) {
        uint64_t actual;
        if (riscv_debug_write_register(NATIVE_CSR_DCSR, 4U, dcsr) != PROBER_STATUS_OK ||
            riscv_debug_read_register(NATIVE_CSR_DCSR, 4U, &actual) != PROBER_STATUS_OK || actual != dcsr) {
            *cleanup = PROBER_STATUS_IO_FAULT;
        }
    }
    return status;
}

static bool patch_request_valid(const uint8_t *body, uint16_t length)
{
    if (length != 13U || (body[0] != 2U && body[0] != 4U)) {
        return false;
    }
    const uint8_t width = body[0];
    const uint32_t address = probex_load_le32(body + 1);
    const uint32_t before = probex_load_le32(body + 5);
    const uint32_t after = probex_load_le32(body + 9);
    const uint32_t ebreak = width == 2U ? 0x9002U : 0x00100073U;
    const uint32_t instruction = before == ebreak ? after : before;

    if ((address & 1U) != 0U || address > UINT32_MAX - (width - 1U) ||
        before == after || (before != ebreak && after != ebreak)) {
        return false;
    }
    return width == 2U ? (instruction <= UINT16_MAX && (instruction & 3U) != 3U) :
        ((instruction & 3U) == 3U && (instruction & 31U) != 31U);
}

static bool native_request_valid(uint8_t action, const uint8_t *body, uint16_t length)
{
    if (action == NATIVE_INVENTORY || action == NATIVE_RESULT) {
        return length == 0U;
    }
    if (action == NATIVE_STEP_PAST)
        return length == 17U && body[0] < RISCV_DEBUG_MAX_TRIGGERS;
    if (action == NATIVE_EVIDENCE) {
        if (length != 4U)
            return false;
        uint32_t mask = probex_load_le32(body);
        return mask != 0U && __builtin_popcount(mask) <= EVIDENCE_MAX_SLOTS;
    }
    if (action == NATIVE_PATCH) {
        return patch_request_valid(body, length);
    }
    if (action == NATIVE_INSTALL) {
        if (length < 8U || body[3] == 0U || body[3] > NATIVE_MAX_CHAIN ||
            length != 8U + body[3] * NATIVE_COMPARISON ||
            (body[0] != 1U && body[0] != 2U && body[0] != 3U && body[0] != 4U) ||
            body[1] == 0U || body[1] > 31U ||
            (body[2] != 0U && body[2] != 1U && body[2] != 2U && body[2] != 4U && body[2] != 8U)) {
            return false;
        }
        for (uint8_t i = 0; i < body[3]; ++i) {
            const uint8_t *cmp = body + 8U + i * NATIVE_COMPARISON;
            if (cmp[0] > 5U || cmp[1] > 3U) {
                return false;
            }
        }
        return true;
    }
    return action == NATIVE_REMOVE && length >= 2U && body[1] > 0U &&
        body[1] <= NATIVE_MAX_CHAIN && body[0] + body[1] <= RISCV_DEBUG_MAX_TRIGGERS &&
        length == 2U + body[1] * NATIVE_POINT;
}

static probex_status_t acquire_hart(uint32_t hart, riscv_hart_status_t *observed, bool *resume, uint8_t *width)
{
    uint64_t dcsr;
    const uint8_t state_mask = RISCV_HART_STATUS_HALTED | RISCV_HART_STATUS_RUNNING |
        RISCV_HART_STATUS_UNAVAILABLE | RISCV_HART_STATUS_NONEXISTENT;
    probex_status_t status = riscv_debug_peek_hart_status(observed);

    if (status == PROBER_STATUS_OK && observed->hart_index != hart) {
        status = riscv_debug_select_hart(hart, observed);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    const uint8_t before = observed->flags & state_mask;
    if (before == RISCV_HART_STATUS_RUNNING) {
        status = riscv_debug_halt(observed);
    } else if (before != RISCV_HART_STATUS_HALTED) {
        return PROBER_STATUS_INVALID_STATE;
    }
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_get_hart_xlen(width);
    }
    if (status == PROBER_STATUS_OK && before == RISCV_HART_STATUS_RUNNING) {
        status = riscv_debug_read_register(NATIVE_CSR_DCSR, *width, &dcsr);
        if (status == PROBER_STATUS_OK) {
            /* A breakpoint may have won the race against haltreq. */
            *resume = ((dcsr >> 6) & 7U) == 3U;
        }
    }
    return status;
}

static uint16_t execute(uint8_t action, uint32_t hart, const uint8_t *body, uint8_t *result)
{
    riscv_hart_status_t observed = {0};
    uint64_t saved_select = 0U;
    bool resume = false;
    uint8_t width = 0U;
    probex_status_t cleanup = PROBER_STATUS_OK;
    probex_status_t status = acquire_hart(hart, &observed, &resume, &width);

    memset(result, 0, NATIVE_REPLY);
    if (status == PROBER_STATUS_OK && width != 4U) {
        status = PROBER_STATUS_UNSUPPORTED_OPCODE;
    }
    if (status == PROBER_STATUS_OK && action == NATIVE_PATCH) {
        status = patch(body, &cleanup);
    } else if (status == PROBER_STATUS_OK) {
        status = riscv_debug_read_register(NATIVE_CSR_TSELECT, 4U, &saved_select);
        if (status == PROBER_STATUS_OK) {
            if (action == NATIVE_INVENTORY) {
                uint16_t count = 0U, types = 0U;
                status = riscv_debug_enumerate_triggers(4U, &count, &types);
                result[3] = (uint8_t)count;
                probex_store_le16(result + 6, types);
            } else if (action == NATIVE_INSTALL) {
                status = install(body, result, &cleanup);
            } else {
                status = remove_point(body, &cleanup);
            }

            uint64_t readback;
            if (riscv_debug_write_register(NATIVE_CSR_TSELECT, 4U, saved_select) != PROBER_STATUS_OK ||
                riscv_debug_read_register(NATIVE_CSR_TSELECT, 4U, &readback) != PROBER_STATUS_OK || readback != saved_select) {
                cleanup = PROBER_STATUS_IO_FAULT;
            }
        }
    }
    if (resume && cleanup == PROBER_STATUS_OK) {
        cleanup = riscv_debug_resume(&observed);
    }
    if (observed.hart_index == hart && riscv_debug_peek_hart_status(&observed) != PROBER_STATUS_OK) {
        observed.flags = 0U;
    }
    result[0] = (uint8_t)status;
    result[1] = (uint8_t)cleanup;
    result[2] = observed.hart_index == hart ? observed.flags : 0U;
    probex_store_le32(result + 8, observed.dmstatus);
    return NATIVE_REPLY + (action == NATIVE_INSTALL ? result[3] * NATIVE_POINT : 0U);
}

/* A candidate mask is only a scope of observation. The raw control words
 * let the host check ownership and distinguish hardware hit bits from guesses. */
static uint16_t read_evidence(uint32_t hart, uint32_t requested, uint8_t *result)
{
    const uint8_t state_mask = RISCV_HART_STATUS_HALTED | RISCV_HART_STATUS_RUNNING |
        RISCV_HART_STATUS_UNAVAILABLE | RISCV_HART_STATUS_NONEXISTENT | RISCV_HART_STATUS_HAVE_RESET;
    uint32_t read_mask = 0U;
    uint8_t count = 0U;
    uint64_t saved_select;
    riscv_hart_status_t observed = {0};
    probex_status_t cleanup = PROBER_STATUS_OK;
    probex_status_t status = riscv_debug_peek_hart_status(&observed);
    if (status == PROBER_STATUS_OK && (observed.hart_index != hart ||
                                       (observed.flags & state_mask) != RISCV_HART_STATUS_HALTED)) {
        status = PROBER_STATUS_INVALID_STATE;
    }
    if (status == PROBER_STATUS_OK)
        status = riscv_debug_confirm_rv32_for_trigger_read();
    if (status == PROBER_STATUS_OK)
        status = riscv_debug_read_register(NATIVE_CSR_TSELECT, 4U, &saved_select);
    if (status == PROBER_STATUS_OK) {
        for (uint8_t index = 0U; index < RISCV_DEBUG_MAX_TRIGGERS; ++index) {
            const uint32_t bit = UINT32_C(1) << index;
            if ((requested & bit) == 0U)
                continue;
            uint8_t *item = result + EVIDENCE_HEADER + count * EVIDENCE_ITEM;
            riscv_trigger_info_t info;
            const probex_status_t item_status = riscv_debug_get_trigger(index, 4U, &info);
            memset(item, 0, EVIDENCE_ITEM);
            item[0] = index;
            item[1] = (uint8_t)item_status;
            if (item_status == PROBER_STATUS_OK) {
                const trigger_words_t words = trigger_words(&info);
                encode_words(item + 4U, &words);
                read_mask |= bit;
            } else if (status == PROBER_STATUS_OK) {
                status = item_status;
            }
            ++count;
        }
        cleanup = riscv_debug_restore_trigger_select(&observed, 4U, saved_select);
        const probex_status_t final = riscv_debug_peek_hart_status(&observed);
        if (final != PROBER_STATUS_OK || observed.hart_index != hart ||
            (observed.flags & state_mask) != RISCV_HART_STATUS_HALTED) {
            if (status == PROBER_STATUS_OK)
                status = final == PROBER_STATUS_OK ? PROBER_STATUS_INVALID_STATE : final;
            if (final != PROBER_STATUS_OK)
                memset(&observed, 0, sizeof(observed));
        }
    }
    memset(result, 0, EVIDENCE_HEADER);
    result[0] = (uint8_t)status;
    result[1] = (uint8_t)cleanup;
    if (observed.hart_index == hart) {
        result[2] = observed.flags;
        probex_store_le32(result + 8U, observed.dmstatus);
    }
    result[3] = count;
    probex_store_le32(result + 12U, requested);
    probex_store_le32(result + 16U, read_mask);
    return EVIDENCE_HEADER + count * EVIDENCE_ITEM;
}

/** Read a group of RV32 CSRs in one checked halt interval.
 * @param[in] registers Abstract register numbers in read order.
 * @param[out] values Register values, valid only if the entire group succeeds.
 * @param[in] count Number of registers and value destinations.
 * @return ProbeX status for the register reads and the closing halt check.
 */
static probex_status_t step_read_csrs(const uint16_t *registers, uint64_t *values, uint8_t count)
{
    riscv_debug_register_batch_t batch = {0};
    riscv_dtm_packed_scope_begin(true);
    probex_status_t status = riscv_debug_begin_register_reads(&batch);
    if (status == PROBER_STATUS_OK && !batch.read_snapshot)
        status = PROBER_STATUS_INVALID_STATE;
    for (uint8_t i = 0U; i < count && status == PROBER_STATUS_OK; ++i) {
        const uint32_t next = i + 1U < count ? registers[i + 1U] : UINT32_MAX;
        status = riscv_debug_read_register_batch_item(&batch, registers[i], 4U, &values[i], next);
    }
    const probex_status_t end = riscv_debug_end_register_reads(&batch);
    riscv_dtm_packed_scope_end();
    return status == PROBER_STATUS_OK ? end : status;
}

/** Read the requested slot and verify any change to TSELECT.
 * @param[in,out] owner Identity of the halted hart and transport.
 * @param[in] slot Trigger slot to inspect.
 * @param[in] selected Verified selector from this halt interval, or UINT64_MAX.
 * @param[in] control_only Read TDATA1 only, for the predecessor chain check.
 * @param[out] words Raw trigger words. Only word 0 is written in control-only mode.
 * @return ProbeX status after verifying the selection and reading the data.
 */
static probex_status_t step_trigger_image(riscv_debug_trigger_owner_t *owner, uint8_t slot,
                                          uint64_t selected, bool control_only, trigger_words_t *words)
{
    static const uint16_t registers[] = {
        NATIVE_CSR_TSELECT, NATIVE_CSR_TDATA1, NATIVE_CSR_TDATA1 + 1U, NATIVE_CSR_TDATA1 + 2U,
    };
    const uint8_t first = selected == slot ? 1U : 0U;
    const uint8_t end = control_only ? 2U : 4U;
    uint64_t values[4];
    probex_status_t status = first != 0U ? PROBER_STATUS_OK :
        riscv_debug_write_trigger_csr(owner, NATIVE_CSR_TSELECT, slot);
    if (status == PROBER_STATUS_OK)
        status = step_read_csrs(registers + first, values + first, end - first);
    if (status == PROBER_STATUS_OK && first == 0U && values[0] != slot)
        status = PROBER_STATUS_INVALID_STATE;
    if (status == PROBER_STATUS_OK) {
        for (uint8_t i = 1U; i < end; ++i)
            words->word[i - 1U] = (uint32_t)values[i];
    }
    return status;
}

static bool precise_exec(const trigger_words_t *words, uint32_t pc, uint32_t dcsr)
{
    const uint32_t ctl = words->word[0];
    const uint32_t type = ctl >> 28U;
    const uint32_t privilege = dcsr & 3U;
    const uint32_t mode = privilege == 3U ? (1U << 6) : privilege == 1U ? (1U << 4) : (1U << 3);
    /* Type 2 explicitly reports before timing. For type 6 only an actual
     * ratified before-retirement hit is accepted by this prototype. */
    const uint32_t allowed = type == 2U ? 0xFFF0105CU : 0xFBC0105CU;
    return (type == 2U || (type == 6U && (ctl & ((1U << 25) | (1U << 22))) == (1U << 22))) &&
           !(ctl & ~allowed) && (ctl & 0x1004U) == 0x1004U &&
           ((ctl & (1U << 27)) || (type == 2U && wch_fixed_dmode(RISCV_TRIGGER_KIND_EXECUTE))) &&
           (ctl & mode) && privilege != 2U && !(dcsr & (1U << 5)) &&
           words->word[1] == pc && words->word[2] == 0U;
}

static probex_status_t step_restore_selector(riscv_debug_trigger_owner_t *owner, uint64_t saved)
{
    uint64_t observed;
    probex_status_t status = riscv_debug_write_trigger_csr(owner, NATIVE_CSR_TSELECT, (uint32_t)saved);
    if (status == PROBER_STATUS_OK)
        status = riscv_debug_read_register(NATIVE_CSR_TSELECT, 4U, &observed);
    if (status == PROBER_STATUS_OK && observed != saved)
        status = PROBER_STATUS_IO_FAULT;
    return status;
}

static probex_status_t restore_exec(riscv_debug_trigger_owner_t *owner, uint8_t slot, uint64_t selected,
                                    const trigger_words_t *original, const trigger_words_t *disabled)
{
    trigger_words_t actual;
    probex_status_t status = step_trigger_image(owner, slot, selected, false, &actual);
    if (status != PROBER_STATUS_OK || same_trigger(&actual, original, false))
        return status;
    if (!same_trigger(&actual, disabled, false))
        return PROBER_STATUS_RESOURCE_CONFLICT;
    status = riscv_debug_write_trigger_csr(owner, NATIVE_CSR_TDATA1, original->word[0]);
    if (status == PROBER_STATUS_OK)
        status = step_trigger_image(owner, slot, slot, false, &actual);
    if (status == PROBER_STATUS_OK && !same_trigger(&actual, original, false))
        status = PROBER_STATUS_IO_FAULT;
    return status;
}

static uint16_t step_past(uint32_t generation, uint32_t hart, const uint8_t *body, uint8_t *result)
{
    const uint8_t slot = body[0];
    const uint32_t pc = probex_load_le32(body + 1U);
    const trigger_words_t expected = decode_words(body + 5U);
    static const uint16_t stop_csrs[] = { NATIVE_CSR_TSELECT, NATIVE_CSR_DCSR, NATIVE_CSR_DPC };
    uint8_t progress = STEP_NOT_ISSUED;
    riscv_debug_trigger_owner_t owner = { .generation = generation, .hart = hart };
    riscv_hart_status_t observed;
    uint64_t stop_values[3];
    probex_status_t cleanup = PROBER_STATUS_OK;
    probex_status_t status = riscv_debug_check_trigger_owner(&owner, &observed);
    memset(result, 0, STEP_REPLY);
    if (status != PROBER_STATUS_OK)
        goto done;
    status = riscv_debug_confirm_rv32_for_trigger_read();
    if (status == PROBER_STATUS_OK)
        status = step_read_csrs(stop_csrs, stop_values, 3U);
    if (status != PROBER_STATUS_OK)
        goto final_state;

    uint64_t saved_select = stop_values[0];
    const uint32_t dcsr = (uint32_t)stop_values[1];
    const uint32_t dpc = (uint32_t)stop_values[2];
    if (dpc != pc || ((dcsr >> 6) & 7U) != 2U || (dcsr & (1U << 2)))
        status = PROBER_STATUS_INVALID_STATE;
    if (status != PROBER_STATUS_OK)
        goto done;

    trigger_words_t actual, armed, disabled;
    uint64_t selected = saved_select;
    if (slot != 0U) {
        status = step_trigger_image(&owner, slot - 1U, selected, true, &actual);
        selected = slot - 1U;
        if (status == PROBER_STATUS_OK && chain_head(actual.word[0]))
            status = PROBER_STATUS_RESOURCE_CONFLICT;
    }
    if (status == PROBER_STATUS_OK)
        status = step_trigger_image(&owner, slot, selected, false, &armed);
    if (status == PROBER_STATUS_OK &&
        (!same_trigger(&armed, &expected, true) || !precise_exec(&armed, pc, (uint32_t)dcsr)))
        status = PROBER_STATUS_RESOURCE_CONFLICT;
    if (status != PROBER_STATUS_OK)
        goto restore_select;

    disabled = armed;
    disabled.word[0] &= ~4U;
    status = riscv_debug_write_trigger_csr(&owner, NATIVE_CSR_TDATA1, disabled.word[0]);
    if (status == PROBER_STATUS_OK)
        status = step_trigger_image(&owner, slot, slot, false, &actual);
    if (status == PROBER_STATUS_OK && !same_trigger(&actual, &disabled, false))
        status = PROBER_STATUS_IO_FAULT;
    /* The instruction itself may read or write TSELECT. Run it with the
     * target's selector, then preserve the post-instruction value on rearm. */
    if (status == PROBER_STATUS_OK && saved_select != slot)
        status = step_restore_selector(&owner, saved_select);
    if (status == PROBER_STATUS_OK) {
        bool resume_requested;
        status = riscv_debug_step_trigger_owner(&owner, dcsr, &resume_requested, &observed);
        if (resume_requested)
            progress = STEP_MAYBE_ISSUED;
    }
    cleanup = riscv_debug_check_trigger_owner(&owner, &observed);
    if (cleanup != PROBER_STATUS_OK)
        goto final_state;
    selected = UINT64_MAX; /* Failed pre-step operations may have changed TSELECT. */
    if (progress == STEP_MAYBE_ISSUED) {
        const bool new_stop = status == PROBER_STATUS_OK;
        cleanup = step_read_csrs(stop_csrs, stop_values, new_stop ? 3U : 2U);
        if (cleanup != PROBER_STATUS_OK) {
            /* A register read may fail after the instruction stopped. Recover
             * the selector separately so a known halt can still be rearmed. */
            if (riscv_debug_check_trigger_owner(&owner, &observed) != PROBER_STATUS_OK ||
                riscv_debug_read_register(NATIVE_CSR_TSELECT, 4U, &saved_select) != PROBER_STATUS_OK)
                goto final_state;
        } else {
            saved_select = stop_values[0];
            const uint32_t final_dcsr = (uint32_t)stop_values[1];
            if ((final_dcsr ^ dcsr) & ((1U << 2) | (1U << 11)))
                cleanup = PROBER_STATUS_IO_FAULT;
            if (new_stop && cleanup == PROBER_STATUS_OK) {
                probex_store_le32(result + 12U, (uint32_t)stop_values[2]);
                probex_store_le32(result + 16U, final_dcsr);
                result[5] = 1U;
            }
        }
        selected = saved_select;
        if (new_stop)
            progress = STEP_NEW_STOP; /* resumeack followed by halted */
    }
    if (progress != STEP_NOT_ISSUED)
        armed.word[0] &= ~((armed.word[0] >> 28U) == 2U ? (1U << 20) : (1U << 22) | (1U << 25));
    {
        const probex_status_t rearm = restore_exec(&owner, slot, selected, &armed, &disabled);
        if (cleanup == PROBER_STATUS_OK)
            cleanup = rearm;
        if (rearm == PROBER_STATUS_OK && saved_select == slot)
            goto final_state;
    }
restore_select:
    {
        const probex_status_t selector = step_restore_selector(&owner, saved_select);
        if (cleanup == PROBER_STATUS_OK)
            cleanup = selector;
    }
final_state:
    {
        const probex_status_t final = riscv_debug_check_trigger_owner(&owner, &observed);
        if (final != PROBER_STATUS_OK) {
            if (status == PROBER_STATUS_OK)
                status = final;
            if (progress != STEP_NOT_ISSUED) {
                if (cleanup == PROBER_STATUS_OK)
                    cleanup = final;
                progress = STEP_MAYBE_ISSUED;
                result[5] = 0U;
                memset(result + 12U, 0, 8U);
            }
        }
    }
done:
    if (status == PROBER_STATUS_OK && !result[5])
        status = cleanup == PROBER_STATUS_OK ? PROBER_STATUS_IO_FAULT : cleanup;
    result[0] = (uint8_t)status;
    result[1] = (uint8_t)cleanup;
    result[2] = observed.flags;
    result[3] = progress;
    result[4] = slot;
    probex_store_le32(result + 8U, observed.dmstatus);
    return STEP_REPLY;
}

uint32_t tunnel_rv32_native_actions(void)
{
    return (1UL << (NATIVE_STEP_PAST + 1U)) - 1U;
}

probex_status_t trv_rv32_native(const probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply, uint32_t generation)
{
    const uint8_t opcode = RISCV_DEBUG_OP_RV32_NATIVE;
    const uint8_t *body = request->body;

    if (request->body_length < NATIVE_HEADER) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t action = body[0];
    const uint32_t id = probex_load_le32(body + 1);
    const uint32_t hart = probex_load_le32(body + 5);
    const uint16_t limit = tunnel_response_limit(session);
    const bool same_session = last_mutation.length != 0U && last_mutation.nonce == session->nonce &&
                              last_mutation.generation == generation;

    if (!native_request_valid(action, body + NATIVE_HEADER, request->body_length - NATIVE_HEADER) ||
        hart >= (1UL << 20) || id == 0U) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }
    trv_reply_status(reply, opcode, PROBER_STATUS_OK);
    if (action == NATIVE_RESULT) {
        if (!same_session || last_mutation.id != id || last_mutation.hart != hart) {
            return trv_reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
        }
        if (last_mutation.length > limit) {
            return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
        }
        memcpy(reply->body, last_mutation.body, last_mutation.length);
        reply->body_length = last_mutation.length;
        return PROBER_STATUS_OK;
    }
    if (tunnel_riscv_debug_any_stream_active()) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_BUSY);
    }
    if (action == NATIVE_EVIDENCE) {
        const uint32_t mask = probex_load_le32(body + NATIVE_HEADER);
        if (limit < EVIDENCE_HEADER + __builtin_popcount(mask) * EVIDENCE_ITEM)
            return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
        reply->body_length = read_evidence(hart, mask, reply->body);
        return PROBER_STATUS_OK;
    }
    if (action != NATIVE_INVENTORY && same_session && id <= last_mutation.id) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    }
    const uint16_t required = action == NATIVE_STEP_PAST ? STEP_REPLY : NATIVE_REPLY + (action == NATIVE_INSTALL ? body[NATIVE_HEADER + 3U] * NATIVE_POINT : 0U);
    if (limit < required) {
        return trv_reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }
    reply->body_length = action == NATIVE_STEP_PAST ? step_past(generation, hart, body + NATIVE_HEADER, reply->body) :
        execute(action, hart, body + NATIVE_HEADER, reply->body);
    if (action != NATIVE_INVENTORY) {
        last_mutation.nonce = session->nonce;
        last_mutation.generation = generation;
        last_mutation.id = id;
        last_mutation.hart = hart;
        last_mutation.length = reply->body_length;
        memcpy(last_mutation.body, reply->body, reply->body_length);
    }
    return PROBER_STATUS_OK;
}
