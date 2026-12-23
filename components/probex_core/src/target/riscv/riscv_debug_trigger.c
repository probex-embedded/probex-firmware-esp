/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "riscv_debug_internal.h"

#if PROBEX_ENABLE_RISCV

static probex_status_t validate_xlen(uint8_t xlen_bytes)
{
    if ((xlen_bytes != 4U) && (xlen_bytes != 8U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    return rd_validate_register_width(xlen_bytes);
}

static uint8_t trigger_type(uint64_t tdata1, uint8_t xlen_bytes)
{
    return (uint8_t)((tdata1 >> ((xlen_bytes * 8U) - 4U)) & 0xFU);
}

static uint8_t decode_trigger_size(uint64_t tdata1, uint8_t type, uint8_t xlen_bytes)
{
    uint8_t code;

    if (type == TRIGGER_TYPE_MCONTROL6) {
        code = (uint8_t)((tdata1 >> 16) & 7U);
    } else {
        code = (uint8_t)((tdata1 >> 16) & 3U);
        if (xlen_bytes == 8U) {
            code |= (uint8_t)(((tdata1 >> 21) & 3U) << 2);
        }
    }
    switch (code) {
    case 0U:
        return 0U;
    case 1U:
        return 1U;
    case 2U:
        return 2U;
    case 3U:
        return 4U;
    case 5U:
        return 8U;
    default:
        return 0xFFU;
    }
}

static uint8_t decode_trigger_kind(uint64_t tdata1)
{
    return (uint8_t)(tdata1 & 7U);
}

static uint8_t decode_trigger_modes(uint64_t tdata1, uint8_t type)
{
    uint8_t modes = 0U;

    if ((tdata1 & (1ULL << 6)) != 0U)
        modes |= RISCV_TRIGGER_MODE_M;
    if ((tdata1 & (1ULL << 4)) != 0U)
        modes |= RISCV_TRIGGER_MODE_S;
    if ((tdata1 & (1ULL << 3)) != 0U)
        modes |= RISCV_TRIGGER_MODE_U;
    if (type == TRIGGER_TYPE_MCONTROL6) {
        if ((tdata1 & (1ULL << 24)) != 0U)
            modes |= RISCV_TRIGGER_MODE_VS;
        if ((tdata1 & (1ULL << 23)) != 0U)
            modes |= RISCV_TRIGGER_MODE_VU;
    }
    return modes;
}

static probex_status_t select_trigger(uint16_t index, uint8_t xlen_bytes)
{
    uint64_t readback;
    probex_status_t status;

    if (index >= RISCV_DEBUG_MAX_TRIGGERS) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = validate_xlen(xlen_bytes);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = riscv_debug_write_register(CSR_TSELECT, xlen_bytes, index);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = riscv_debug_read_register(CSR_TSELECT, xlen_bytes, &readback);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    return ((uint16_t)readback == index) ? PROBER_STATUS_OK : PROBER_STATUS_INVALID_ARGUMENT;
}

/* The scan and its cleanup share a foreground transaction. A reset or a
 * change of hart invalidates the saved selector; never apply it across one. */
probex_status_t riscv_debug_restore_trigger_select(const riscv_hart_status_t *before, uint8_t width, uint64_t saved)
{
    riscv_hart_status_t now;
    uint64_t readback;
    const uint8_t mask = RISCV_HART_STATUS_HALTED | RISCV_HART_STATUS_RUNNING |
        RISCV_HART_STATUS_UNAVAILABLE | RISCV_HART_STATUS_NONEXISTENT | RISCV_HART_STATUS_HAVE_RESET;
    probex_status_t status = riscv_debug_peek_hart_status(&now);
    if (status != PROBER_STATUS_OK)
        return status;
    if (before->hart_index != now.hart_index || (now.flags & mask) != RISCV_HART_STATUS_HALTED)
        return PROBER_STATUS_INVALID_STATE;
    status = riscv_debug_write_register(CSR_TSELECT, width, saved);
    if (status != PROBER_STATUS_OK)
        return status;
    status = riscv_debug_read_register(CSR_TSELECT, width, &readback);
    if (status == PROBER_STATUS_OK && readback != saved)
        return PROBER_STATUS_IO_FAULT;
    return status;
}

/* An observation must not execute an XLEN discovery program. If MISA is
 * inaccessible, a previous full discovery or a one-data-word DM suffices. */
probex_status_t riscv_debug_confirm_rv32_for_trigger_read(void)
{
    if (g_rd_debug.selected_hart_xlen != 0U)
        return g_rd_debug.selected_hart_xlen == 4U ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
    if (g_rd_debug.info.datacount == 1U)
        return PROBER_STATUS_OK;
    uint64_t misa;
    probex_status_t status = riscv_debug_read_register(CSR_MISA, 4U, &misa);
    if (status == PROBER_STATUS_OK && (misa >> 30U) != 1U)
        return PROBER_STATUS_UNAVAILABLE;
    return status;
}

static probex_status_t read_trigger_type_mask(uint8_t xlen_bytes, uint16_t *mask)
{
    uint64_t tinfo;
    uint64_t tdata1;
    probex_status_t status = riscv_debug_read_register(CSR_TINFO, xlen_bytes, &tinfo);

    if (status == PROBER_STATUS_OK) {
        *mask = (uint16_t)tinfo;
        return PROBER_STATUS_OK;
    }

    status = riscv_debug_read_register(CSR_TDATA1, xlen_bytes, &tdata1);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    *mask = (uint16_t)(1U << trigger_type(tdata1, xlen_bytes));
    return PROBER_STATUS_OK;
}

probex_status_t riscv_debug_enumerate_triggers(uint8_t xlen_bytes, uint16_t *trigger_count, uint16_t *type_mask)
{
    uint16_t count = 0U;
    uint16_t aggregate = 0U;
    uint16_t mask;
    probex_status_t status;

    if ((trigger_count == NULL) || (type_mask == NULL)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = validate_xlen(xlen_bytes);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    for (count = 0U; count < RISCV_DEBUG_MAX_TRIGGERS; ++count) {
        status = select_trigger(count, xlen_bytes);
        if (status != PROBER_STATUS_OK) {
            if (count == 0U) {
                return status;
            }
            break;
        }
        status = read_trigger_type_mask(xlen_bytes, &mask);
        if (status != PROBER_STATUS_OK) {
            if (count == 0U) {
                return status;
            }
            break;
        }
        if (mask == 1U) {
            break;
        }
        aggregate |= mask;
    }
    *trigger_count = count;
    *type_mask = aggregate;
    if (count != 0U) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_TRIGGER_CONTROL;
    } else {
        g_rd_debug.info.capabilities &= ~RISCV_DEBUG_CAP_TRIGGER_CONTROL;
    }
    return PROBER_STATUS_OK;
}

probex_status_t riscv_debug_get_trigger(uint16_t index, uint8_t xlen_bytes, riscv_trigger_info_t *info)
{
    probex_status_t status;

    if (info == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = select_trigger(index, xlen_bytes);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    memset(info, 0, sizeof(*info));
    info->index = index;
    info->xlen_bytes = xlen_bytes;
    status = riscv_debug_read_register(CSR_TDATA1, xlen_bytes, &info->tdata1);
    if (status != PROBER_STATUS_OK)
        return status;
    status = riscv_debug_read_register(CSR_TDATA2, xlen_bytes, &info->tdata2);
    if (status != PROBER_STATUS_OK)
        return status;
    status = riscv_debug_read_register(CSR_TDATA3, xlen_bytes, &info->tdata3);
    if (status != PROBER_STATUS_OK)
        return status;

    info->type = trigger_type(info->tdata1, xlen_bytes);
    info->kind = decode_trigger_kind(info->tdata1);
    info->mode_mask = decode_trigger_modes(info->tdata1, info->type);
    info->access_size = decode_trigger_size(info->tdata1, info->type, xlen_bytes);
    return PROBER_STATUS_OK;
}

static uint8_t encode_trigger_size(uint8_t access_size)
{
    switch (access_size) {
    case 0U:
        return 0U;
    case 1U:
        return 1U;
    case 2U:
        return 2U;
    case 4U:
        return 3U;
    case 8U:
        return 5U;
    default:
        return 0xFFU;
    }
}

static uint64_t build_trigger_control(uint8_t type, uint8_t xlen_bytes, uint8_t kind, uint8_t mode_mask, uint8_t size_code)
{
    uint64_t control = (uint64_t)type << ((xlen_bytes * 8U) - 4U);

    control |= 1ULL << ((xlen_bytes * 8U) - 5U); /* dmode */
    control |= (uint64_t)TRIGGER_ACTION_DEBUG << 12;
    control |= kind;
    if ((mode_mask & RISCV_TRIGGER_MODE_M) != 0U)
        control |= 1ULL << 6;
    if ((mode_mask & RISCV_TRIGGER_MODE_S) != 0U)
        control |= 1ULL << 4;
    if ((mode_mask & RISCV_TRIGGER_MODE_U) != 0U)
        control |= 1ULL << 3;

    if (type == TRIGGER_TYPE_MCONTROL6) {
        control |= (uint64_t)size_code << 16;
        if ((mode_mask & RISCV_TRIGGER_MODE_VS) != 0U)
            control |= 1ULL << 24;
        if ((mode_mask & RISCV_TRIGGER_MODE_VU) != 0U)
            control |= 1ULL << 23;
    } else {
        control |= (uint64_t)(size_code & 3U) << 16;
        if (xlen_bytes == 8U) {
            control |= (uint64_t)((size_code >> 2) & 3U) << 21;
        }
    }
    return control;
}

probex_status_t riscv_debug_configure_trigger(uint16_t index, uint8_t xlen_bytes, uint8_t kind, uint8_t mode_mask, uint8_t access_size, uint64_t address,
                                              riscv_trigger_info_t *actual)
{
    return riscv_debug_configure_trigger_match(index, xlen_bytes, kind, mode_mask, access_size, address, 0U, false, false, false, actual);
}

probex_status_t riscv_debug_configure_trigger_match(uint16_t index, uint8_t xlen_bytes, uint8_t kind, uint8_t mode_mask, uint8_t access_size, uint64_t address,
                                                    uint8_t match, bool select_data, bool chain, bool after, riscv_trigger_info_t *actual)
{
    riscv_trigger_info_t verified;
    uint16_t type_mask;
    uint8_t type;
    uint8_t size_code = encode_trigger_size(access_size);
    uint64_t control;
    probex_status_t cleanup_status;
    probex_status_t status;

    if ((match > 5U) || (kind == 0U) || ((kind & ~7U) != 0U) ||
        ((mode_mask & ~(RISCV_TRIGGER_MODE_M | RISCV_TRIGGER_MODE_S | RISCV_TRIGGER_MODE_U | RISCV_TRIGGER_MODE_VS | RISCV_TRIGGER_MODE_VU)) != 0U) ||
        (size_code == 0xFFU) || ((xlen_bytes == 4U) && (address > UINT32_MAX))) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (mode_mask == 0U) {
        mode_mask = RISCV_TRIGGER_MODE_M | RISCV_TRIGGER_MODE_S | RISCV_TRIGGER_MODE_U;
    }
    status = select_trigger(index, xlen_bytes);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = read_trigger_type_mask(xlen_bytes, &type_mask);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((type_mask & (1U << TRIGGER_TYPE_MCONTROL6)) != 0U) {
        type = TRIGGER_TYPE_MCONTROL6;
    } else if ((type_mask & (1U << TRIGGER_TYPE_MCONTROL)) != 0U) {
        type = TRIGGER_TYPE_MCONTROL;
        if ((mode_mask & (RISCV_TRIGGER_MODE_VS | RISCV_TRIGGER_MODE_VU)) != 0U) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        if ((xlen_bytes == 4U) && (size_code > 3U)) {
            return PROBER_STATUS_UNAVAILABLE;
        }
    } else {
        return PROBER_STATUS_UNAVAILABLE;
    }

    control = build_trigger_control(type, xlen_bytes, kind, mode_mask, size_code);
    control |= (uint64_t)match << 7;
    if (select_data) {
        control |= (uint64_t)1U << (type == TRIGGER_TYPE_MCONTROL ? 19U : 21U);
    }
    if (chain) {
        control |= (uint64_t)1U << 11;
    }
    if (after && type == TRIGGER_TYPE_MCONTROL) {
        control |= (uint64_t)1U << 18;
    }
    status = riscv_debug_write_register(CSR_TDATA1, xlen_bytes, 0U);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = riscv_debug_write_register(CSR_TDATA2, xlen_bytes, address);
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    status = riscv_debug_write_register(CSR_TDATA3, xlen_bytes, 0U);
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    status = riscv_debug_write_register(CSR_TDATA1, xlen_bytes, control);
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }

    status = riscv_debug_get_trigger(index, xlen_bytes, &verified);
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    if ((verified.type != type) || ((verified.kind & kind) != kind) ||
        ((verified.tdata1 & ((uint64_t)0xFUL << 12)) != ((uint64_t)TRIGGER_ACTION_DEBUG << 12)) || ((verified.mode_mask & mode_mask) != mode_mask) ||
        (verified.tdata2 != address) || (verified.access_size != access_size) || (((verified.tdata1 >> 7) & 15U) != match) ||
        (((verified.tdata1 >> 11) & 1U) != (uint64_t)chain) ||
        (((verified.tdata1 >> (type == TRIGGER_TYPE_MCONTROL ? 19U : 21U)) & 1U) != (uint64_t)select_data) ||
        ((type == TRIGGER_TYPE_MCONTROL) && (((verified.tdata1 >> 18) & 1U) != (uint64_t)after))) {
        status = PROBER_STATUS_UNAVAILABLE;
        goto cleanup;
    }
    if (actual != NULL) {
        *actual = verified;
    }
    g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_TRIGGER_CONTROL;
    return PROBER_STATUS_OK;

cleanup:
    cleanup_status = riscv_debug_write_register(CSR_TDATA1, xlen_bytes, 0U);
    if (cleanup_status != PROBER_STATUS_OK) {
        return cleanup_status;
    }
    return status;
}

probex_status_t riscv_debug_clear_trigger(uint16_t index, uint8_t xlen_bytes)
{
    probex_status_t status = select_trigger(index, xlen_bytes);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = riscv_debug_write_register(CSR_TDATA1, xlen_bytes, 0U);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = riscv_debug_write_register(CSR_TDATA2, xlen_bytes, 0U);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    return riscv_debug_write_register(CSR_TDATA3, xlen_bytes, 0U);
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
