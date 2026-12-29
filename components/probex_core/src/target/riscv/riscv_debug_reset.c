/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "riscv_debug_internal.h"

#if PROBEX_ENABLE_RISCV

static bool ndm_transport_current(const riscv_ndm_reset_t *reset)
{
    return debug_transport_drive_allowed(reset->transport_generation);
}

static probex_status_t segmented_reset_assert(riscv_ndm_reset_t *reset, bool hart_reset, bool halt_after_reset)
{
    uint32_t dmstatus;
    uint32_t control;
    probex_status_t status;
    if (reset == NULL || reset->attempted != 0U) {
        return PROBER_STATUS_INVALID_STATE;
    }
    status = rd_refresh_dm_info();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((dmstatus & DMSTATUS_AUTHENTICATED) == 0U || (dmstatus & (DMSTATUS_AUTHBUSY | DMSTATUS_ANYNDMRESETPENDING)) != 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 &&
        (dmstatus & (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) == (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, g_rd_debug.dmcontrol_base | DMCONTROL_ACKUNAVAIL);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
        }
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    status = rd_validate_selected_hart(dmstatus, false);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    memset(reset, 0, sizeof(*reset));
    reset->dmcontrol_base = g_rd_debug.dmcontrol_base;
    reset->hart_index = g_rd_debug.info.selected_hart;
    reset->transport_generation = g_rd_debug.info.transport_generation;
    reset->halt_after_reset = halt_after_reset ? 1U : 0U;
    reset->method = hart_reset ? 1U : 0U;
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    /* Retain cleanup before the first possibly ambiguous control write. */
    reset->attempted = 1U;
    if ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base | DMCONTROL_ACKHAVERESET);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    /* Only a successful read showing WARL hartreset=0 permits fallback.
     * DMI faults, pending reset, timeout and auth failure never do. */
    uint32_t bit = hart_reset ? DMCONTROL_HARTRESET : DMCONTROL_NDMRESET;
    uint32_t halt_bit = halt_after_reset ? DMCONTROL_HALTREQ : 0U;
    status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base | bit | halt_bit);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_DMCONTROL, &control);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((control & bit) == 0U && hart_reset) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        reset->method = 2U;
        bit = DMCONTROL_NDMRESET;
        status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base | bit | halt_bit);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        status = rd_dmi_read(DMI_DM_DMCONTROL, &control);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return (control & bit) != 0U ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_ndm_assert(riscv_ndm_reset_t *reset, bool halt_after_reset)
{
    return segmented_reset_assert(reset, false, halt_after_reset);
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_soc_write_assert(const riscv_soc_write_t *writes, uint8_t count, riscv_ndm_reset_t *reset)
{
    uint32_t dmstatus;
    uint8_t current[4];
    uint8_t next[4];
    probex_status_t status;

    if (reset == NULL || writes == NULL || count == 0U || count > RISCV_SOC_WRITE_MAX || reset->attempted != 0U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = rd_refresh_dm_info();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_validate_selected_hart(dmstatus, false);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((dmstatus & DMSTATUS_AUTHENTICATED) == 0U || (dmstatus & (DMSTATUS_AUTHBUSY | DMSTATUS_ANYNDMRESETPENDING)) != 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    memset(reset, 0, sizeof(*reset));
    reset->dmcontrol_base = g_rd_debug.dmcontrol_base;
    reset->hart_index = g_rd_debug.info.selected_hart;
    reset->transport_generation = g_rd_debug.info.transport_generation;
    /* A register write is the trigger; there is no pin to release, and the halt
     * (when requested) is written by the host after the reset is acknowledged. */
    reset->halt_after_reset = 0U;
    reset->method = 3U;
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    /* Retain cleanup before the first possibly ambiguous register write. */
    reset->attempted = 1U;
    for (uint8_t index = 0U; index < count; index++) {
        const riscv_soc_write_t *write = &writes[index];
        uint32_t merged;
        if ((write->addr & 0x3U) != 0U) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        status = riscv_debug_read_memory(write->addr, 4U, current, sizeof(current));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        merged = ((uint32_t)current[0] | ((uint32_t)current[1] << 8) | ((uint32_t)current[2] << 16) | ((uint32_t)current[3] << 24));
        merged = (merged & ~write->mask) | (write->value & write->mask);
        next[0] = (uint8_t)(merged & 0xFFU);
        next[1] = (uint8_t)((merged >> 8) & 0xFFU);
        next[2] = (uint8_t)((merged >> 16) & 0xFFU);
        next[3] = (uint8_t)((merged >> 24) & 0xFFU);
        status = riscv_debug_write_memory(write->addr, 4U, next, sizeof(next));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    reset->deasserted = 1U;
    return PROBER_STATUS_OK;
}

/* The private scans move the TAP IR/DR outside the DMI path, leaving the DTM
 * scan pipeline misaligned. Measured on the HPM6800EVK fixture: without a TAP
 * logic reset afterwards, DTMCS reads back as zero (so DMI address checks fail)
 * and DMSTATUS returns a stale word, while the Debug Module itself
 * (authentication, halted state) is untouched once the TAP is re-synchronised. */
static probex_status_t gpcr_resync_dmi(void)
{
    /* Test-Logic-Reset, then drop both caches: the next DMI access re-discovers
     * the DTM from the IDCODE/DTMCS scans exactly like a fresh attach. */
    if (!debug_transport_tap_reset()) {
        riscv_dtm_invalidate();
        riscv_debug_invalidate();
        return PROBER_STATUS_IO_FAULT;
    }
    riscv_dtm_invalidate();
    riscv_debug_invalidate();
    return PROBER_STATUS_OK;
}

static bool gpcr_shift(const riscv_gpcr_reset_t *params, uint32_t written, uint32_t *captured)
{
    uint8_t address[4];
    uint8_t ir[2] = { params->ir_addr, 0U };
    uint8_t data[4];
    uint8_t result[4];

    if (!riscv_dtm_single_tap() || params->ir_bits == 0U || params->ir_bits > 16U ||
        params->address_bits == 0U || params->address_bits > 32U) {
        return false;
    }
    /* The GPCR address DR is right-aligned and the 32-bit data DR is scanned
     * least-significant byte first, matching the host private-TAP adapter. */
    probex_store_le32(address, params->address);
    probex_store_le32(data, written);
    if (!jtag_tap_scan_ir(ir, NULL, params->ir_bits) || !jtag_tap_scan_dr(address, NULL, params->address_bits)) {
        return false;
    }
    ir[0] = params->ir_data;
    if (!jtag_tap_scan_ir(ir, NULL, params->ir_bits) || !jtag_tap_scan_dr(data, result, 32U)) {
        return false;
    }
    if (captured != NULL) {
        *captured = probex_load_le32(result);
    }
    return true;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_gpcr_assert(const riscv_gpcr_reset_t *params, riscv_ndm_reset_t *reset)
{
    uint32_t current;
    probex_status_t status;

    if (params == NULL || reset == NULL || params->mask == 0U || reset->attempted != 0U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = rd_refresh_dm_info();
    /* START can precede discovery. Refuse raw private scans before arming
     * cleanup, which would otherwise try the same scans on release. */
    if (status == PROBER_STATUS_OK && !riscv_dtm_single_tap())
        return PROBER_STATUS_UNAVAILABLE;
    if (status == PROBER_STATUS_OK) {
        status = rd_wait_abstract_idle(NULL);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    memset(reset, 0, sizeof(*reset));
    reset->dmcontrol_base = g_rd_debug.dmcontrol_base;
    reset->hart_index = g_rd_debug.info.selected_hart;
    reset->transport_generation = g_rd_debug.info.transport_generation;
    /* A private control bit is the trigger; the halt (when requested) is
     * written by the host after the reset is acknowledged. */
    reset->method = 4U;
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    /* Retain cleanup before the first possibly ambiguous private scan. */
    reset->attempted = 1U;
    if (!gpcr_shift(params, 0U, &current) || !gpcr_shift(params, current | params->mask, NULL)) {
        return PROBER_STATUS_IO_FAULT;
    }
    /* Test-Logic-Reset clears the GPCR reset bit. Keep the private TAP
     * selected through the hold phase and release the bit before resync. */
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_gpcr_deassert(const riscv_gpcr_reset_t *params, riscv_ndm_reset_t *reset)
{
    uint32_t current;
    probex_status_t status;

    if (params == NULL || reset == NULL || params->mask == 0U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    if (!gpcr_shift(params, 0U, &current) || !gpcr_shift(params, current & ~params->mask, NULL)) {
        return PROBER_STATUS_IO_FAULT;
    }
    /* The private control bit is released here and there is no Debug-Module
     * control bit to clear; the discover/cleanup phases that follow are the
     * shared ones, and they need a re-synchronised DMI (see gpcr_resync_dmi). */
    status = gpcr_resync_dmi();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    reset->deasserted = 1U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_gpcr_observe(const riscv_ndm_reset_t *reset, riscv_hart_status_t *hart)
{
    uint32_t dmstatus;
    probex_status_t status;

    if (reset == NULL || reset->attempted == 0U || reset->deasserted == 0U) {
        return PROBER_STATUS_INVALID_STATE;
    }
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* A private GPCR soft reset does not promise DMSTATUS.have_reset on this
     * fixture: the Debug Module stays authenticated while the core is reset, so
     * presence is authenticated-or-have_reset instead of the NDM rule. Anything
     * still settling reports BUSY, which the bounded transaction keeps observing
     * inside the settle interval without replaying the reset. */
    if ((dmstatus & (DMSTATUS_AUTHENTICATED | DMSTATUS_ANYHAVERESET)) == 0U ||
        (dmstatus & (DMSTATUS_AUTHBUSY | DMSTATUS_ANYUNAVAIL | DMSTATUS_ANYNDMRESETPENDING)) != 0U) {
        return PROBER_STATUS_BUSY;
    }
    rd_fill_hart_status(dmstatus, hart);
    if (hart != NULL) {
        hart->hart_index = reset->hart_index;
    }
    if ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U) {
        status = rd_wait_abstract_idle(NULL);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base | DMCONTROL_ACKHAVERESET);
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_hart_reset_assert(riscv_ndm_reset_t *reset, bool halt_after_reset)
{
    return segmented_reset_assert(reset, true, halt_after_reset);
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_ndm_deassert(riscv_ndm_reset_t *reset)
{
    probex_status_t status;
    if (reset == NULL || reset->attempted == 0U) {
        return PROBER_STATUS_INVALID_STATE;
    }
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base | (reset->halt_after_reset != 0U ? DMCONTROL_HALTREQ : 0U));
    if (status == PROBER_STATUS_OK) {
        reset->deasserted = 1U;
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_ndm_observe(riscv_ndm_reset_t *reset, riscv_hart_status_t *hart)
{
    uint32_t dmstatus;
    probex_status_t status;
    if (reset == NULL || reset->attempted == 0U || reset->deasserted == 0U) {
        return PROBER_STATUS_INVALID_STATE;
    }
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((dmstatus & DMSTATUS_AUTHENTICATED) == 0U || (dmstatus & (DMSTATUS_AUTHBUSY | DMSTATUS_ANYNONEXISTENT)) != 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 &&
        (dmstatus & (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) == (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base | DMCONTROL_ACKUNAVAIL | (reset->halt_after_reset ? DMCONTROL_HALTREQ : 0U));
        return status == PROBER_STATUS_OK ? PROBER_STATUS_BUSY : status;
    }
    /* Reset may start after deassertion. Availability alone is not evidence
     * that the requested reset occurred: wait for a fresh sticky reset event. */
    if ((dmstatus & (DMSTATUS_ANYNDMRESETPENDING | DMSTATUS_ANYUNAVAIL)) != 0U || (dmstatus & DMSTATUS_ANYHAVERESET) == 0U) {
        return PROBER_STATUS_BUSY;
    }
    /* A halt was asked for, so the hart must be halted before the reset is
     * called done: a reset that reports success while the hart runs is a claim
     * the caller's next command contradicts. */
    if (reset->halt_after_reset != 0U && (dmstatus & DMSTATUS_ANYHALTED) == 0U) {
        return PROBER_STATUS_BUSY;
    }
    rd_fill_hart_status(dmstatus, hart);
    if (hart != NULL) {
        hart->hart_index = reset->hart_index;
    }
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base | DMCONTROL_ACKHAVERESET | (reset->halt_after_reset ? DMCONTROL_HALTREQ : 0U));
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_ndm_cleanup(reset);
    }
    if (status == PROBER_STATUS_OK && (reset->method == 0U || reset->method == 2U)) {
        /* Only confirmed system reset releases an unknown register context.
         * HELLO, transport reconnect, and cache invalidation do not. */
        g_rd_context_restore_failed = false;
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_ndm_cleanup(riscv_ndm_reset_t *reset)
{
    probex_status_t status;
    if (reset == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (reset->attempted == 0U) {
        return PROBER_STATUS_OK;
    }
    /* Never reacquire or reinitialize a lost transport to attempt cleanup. */
    if (!ndm_transport_current(reset)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    /* An acknowledged release without HALTREQ needs no extra settle-time write.
     * Clear any requested HALTREQ, including cancellation. */
    if (reset->halt_after_reset != 0U) {
        uint32_t control;
        status = rd_dmi_write(DMI_DM_DMCONTROL, reset->dmcontrol_base);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_DMCONTROL, &control);
            if (status == PROBER_STATUS_OK && (control & (DMCONTROL_HALTREQ | DMCONTROL_HARTRESET | DMCONTROL_NDMRESET | DMCONTROL_RESUMEREQ)) != 0U) {
                status = PROBER_STATUS_IO_FAULT;
            }
        }
    } else {
        status = reset->deasserted != 0U ? PROBER_STATUS_OK : riscv_debug_ndm_deassert(reset);
    }
    if (status == PROBER_STATUS_OK) {
        reset->attempted = 0U;
        rd_invalidate_context();
    }
    return status;
}

probex_status_t riscv_debug_reset_hart(bool halt_after_reset, riscv_hart_status_t *hart_status)
{
    uint32_t dmcontrol_base;
    uint32_t dmcontrol;
    uint32_t dmstatus = 0U;
    uint64_t started;
    uint64_t budget = debug_transport_get_cpu_clock_hz();
    bool completed = false;
    bool reset_observed = false;
    bool reset_attempted = false;
    probex_status_t cleanup_status = PROBER_STATUS_OK;
    probex_status_t cleanup_step;
    probex_status_t status = rd_refresh_dm_info();

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    dmcontrol_base = g_rd_debug.dmcontrol_base;
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 &&
        (dmstatus & (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) == (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_ACKUNAVAIL);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
        }
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    status = rd_validate_selected_hart(dmstatus, false);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_ACKHAVERESET);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U) {
            return PROBER_STATUS_BUSY;
        }
    }
    dmstatus = 0U;
    reset_attempted = true;
    status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_HARTRESET);
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    status = rd_dmi_read(DMI_DM_DMCONTROL, &dmcontrol);
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    if ((dmcontrol & DMCONTROL_HARTRESET) == 0U) {
        status = PROBER_STATUS_UNAVAILABLE;
        goto cleanup;
    }

    status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | (halt_after_reset ? DMCONTROL_HALTREQ : 0U));
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    started = rd_run_control_now();
    for (;;) {
        if (rd_run_control_now() - started >= budget) {
            status = PROBER_STATUS_TIMEOUT;
            break;
        }
        status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
        if (status != PROBER_STATUS_OK) {
            break;
        }
        if ((dmstatus & DMSTATUS_ANYNONEXISTENT) != 0U) {
            status = PROBER_STATUS_INVALID_ARGUMENT;
            break;
        }
        if ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U) {
            reset_observed = true;
        }
        if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 &&
            (dmstatus & (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) == (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) {
            status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_ACKUNAVAIL | (halt_after_reset ? DMCONTROL_HALTREQ : 0U));
            if (status != PROBER_STATUS_OK) {
                break;
            }
            continue;
        }
        if ((dmstatus & (DMSTATUS_ANYUNAVAIL | DMSTATUS_ANYNDMRESETPENDING)) != 0U) {
            continue;
        }
        if (halt_after_reset) {
            if (reset_observed && ((dmstatus & DMSTATUS_ANYHALTED) != 0U)) {
                completed = true;
                break;
            }
        } else if (reset_observed) {
            completed = true;
            break;
        }
    }
    if ((status == PROBER_STATUS_OK) && !completed) {
        status = PROBER_STATUS_TIMEOUT;
    }

cleanup:
    if (reset_attempted && (reset_observed || ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U))) {
        cleanup_step = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_ACKHAVERESET);
        if (cleanup_step != PROBER_STATUS_OK) {
            cleanup_status = cleanup_step;
        }
    }
    if (reset_attempted) {
        cleanup_step = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base);
        if (cleanup_step != PROBER_STATUS_OK) {
            cleanup_status = cleanup_step;
        } else {
            cleanup_step = rd_dmi_read(DMI_DM_DMCONTROL, &dmcontrol);
            if (cleanup_step != PROBER_STATUS_OK) {
                cleanup_status = cleanup_step;
            } else if ((dmcontrol & (DMCONTROL_HARTRESET | DMCONTROL_HALTREQ | DMCONTROL_RESUMEREQ)) != 0U) {
                cleanup_status = PROBER_STATUS_IO_FAULT;
            }
        }
    }
    if (cleanup_status != PROBER_STATUS_OK) {
        rd_invalidate_context();
        status = cleanup_status;
        rd_fill_hart_status(dmstatus, hart_status);
        return status;
    }
    g_rd_debug.info.dmstatus = dmstatus;
    rd_fill_hart_status(dmstatus, hart_status);
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_HART_RESET;
    }
    return status;
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
