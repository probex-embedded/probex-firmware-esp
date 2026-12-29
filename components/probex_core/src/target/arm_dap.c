/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "arm_dap.h"

#if PROBEX_ENABLE_ARM
#include "arm_jtag.h"
#include "debug_transport.h"
#include "swd_wire.h"

#include "board_hal.h"
#include "probex_layout.h"
#include "probex_memory.h"
#include "probex_pal.h"
#ifdef PROBEX_SWD_DIAGNOSTICS
#include "swd_diag.h"
#endif
#include "probex_transport.h"

/* SWD request fields APnDP, RnW and A[3:2]. */
#define DP_ABORT_W 0x00U
#define DP_DPIDR_R 0x02U
#define DP_SELECT_W 0x08U
#define DP_CTRL_STAT_W 0x04U
#define DP_CTRL_STAT_R 0x06U
#define DP_RDBUFF_R 0x0eU
#define DP_STICKY_ERRORS 0xb2U
#define DP_KNOWN_TARGET_ERRORS 0x30U
#define DP_CTRL_SETTINGS 0x55ffff0dU
#define DP_ABORT_DAPABORT 0x01U
#define DP_ABORT_CLEAR_STICKY 0x1eU
#define DAP_ACK_OK 1U
#define DAP_ACK_WAIT 2U
#define DAP_ACK_FAULT 4U
#define SWD_CTRL_ORUNDETECT 0x01U
#define SWD_REQ_ORUNDETECT 0x10U
#define AP_CSW_R 0x03U
#define AP_CSW_W 0x01U
#define AP_TAR_W 0x05U
#define AP_BD0_R 0x03U /* APBANKSEL = 1 */
#define AP_BD1_W 0x05U
#define AP_BD2_R 0x0bU
#define AP_TAR_HIGH_W 0x09U
#define AP_TAR_HIGH_R 0x0bU
#define AP_DRW_R 0x0fU
#define AP_DRW_W 0x0dU
#define AP_CFG_R 0x07U
#define AP_IDR_R 0x0fU
#define AP_CFG_LONG_ADDRESS 0x02U
#define AP_CFG_LARGE_DATA 0x04U
#define MEM_AP_TAR_WINDOW_BYTES 1024U
#define MEM_AP_BURST_WORDS 64U
#define MEM_AP_FAST_SWD_MIN_HZ 8000000U

/* A failed extended access can leave an AP's high TAR word active. Track
 * conservatively by index across targets until the debugger is restarted. */
static uint32_t s_tar_high_dirty[8];

bool arm_dap_tar_high_needs_clear(uint8_t ap)
{
    return (s_tar_high_dirty[ap / 32U] & (1U << (ap % 32U))) != 0U;
}

static void mark_tar_high_dirty(uint8_t ap)
{
    s_tar_high_dirty[ap / 32U] |= 1U << (ap % 32U);
}

static probex_status_t batch_safety(void)
{
    if (probex_transport_protocol_reset_pending())
        return PROBER_STATUS_CANCELLED;
    if (!probex_board_voltage_matched_for_debug())
        return PROBER_STATUS_SAFETY_INTERLOCK;
    return PROBER_STATUS_OK;
}

static probex_status_t batch_swd_word(uint8_t request, uint32_t *value, uint8_t *ack, bool *confirmed_fault,
                                      uint8_t *retries, bool managed)
{
    *ack = 0U;
    probex_status_t status = batch_safety();
    if (status != PROBER_STATUS_OK)
        return status;
    (void)managed;
    /* Board engines own their retry loops and do not expose a count. */
    if (retries)
        *retries = UINT8_MAX;
    const bool valid = probex_swd_exchange(request, value, ack);
    status = batch_safety();
    if (status != PROBER_STATUS_OK) {
        *ack = 0U;
        return status;
    }
    if (!valid)
        return PROBER_STATUS_IO_FAULT;
    if (confirmed_fault)
        *confirmed_fault = *ack == DAP_ACK_FAULT;
    if (*ack == DAP_ACK_OK)
        return PROBER_STATUS_OK;
    return *ack == DAP_ACK_WAIT ? PROBER_STATUS_BUSY : PROBER_STATUS_IO_FAULT;
}

probex_status_t arm_dap_batch_word(uint8_t request, uint32_t *value, uint8_t *ack)
{
    return batch_swd_word(request, value, ack, NULL, NULL, false);
}

typedef struct batch_access {
    bool jtag;
    bool confirmed_fault;
    bool wait_aborted;
    bool swd_timing_known;
    bool swd_overrun;
    uint8_t ack;
    probex_status_t status;
    uint32_t ctrl_stat;
    arm_dap_diag_t *diag;
    uint8_t bank, retries, posted;
    bool restoring, generic_ap, managed;
} batch_access_t;

enum {
    STAGE_DP = 1, STAGE_SELECT, STAGE_CTRL, STAGE_AP, STAGE_IDR, STAGE_CFG,
    STAGE_CSW, STAGE_TAR, STAGE_TAR_HIGH, STAGE_DRW, STAGE_RDBUFF, STAGE_STICKY, STAGE_ABORT
};

static uint8_t wire_stage(const batch_access_t *access, uint8_t request)
{
    if (!(request & 1U)) {
        switch (request) {
        case DP_SELECT_W: return STAGE_SELECT;
        case DP_CTRL_STAT_R: return STAGE_CTRL;
        case DP_RDBUFF_R: return STAGE_RDBUFF;
        case DP_ABORT_W: return STAGE_ABORT;
        default: return STAGE_DP;
        }
    }
    if (access->generic_ap)
        return STAGE_AP;
    switch (access->bank | (request & 12U)) {
    case 0xfcU: return STAGE_IDR;
    case 0xf4U: return STAGE_CFG;
    case 0U: return STAGE_CSW;
    case 4U: return STAGE_TAR;
    case 8U: return STAGE_TAR_HIGH;
    case 12U: return STAGE_DRW;
    default: return STAGE_AP;
    }
}

static void record_failure(batch_access_t *access, uint8_t request, uint8_t stage)
{
    arm_dap_diag_t *d = access->diag;
    if (!d)
        return;
    if (access->restoring)
        d->restore_status = access->status;
    if (!d->stage) {
        d->stage = stage == STAGE_RDBUFF ? stage | (access->posted << 4U) : stage;
        d->request = request;
        d->ack = access->ack;
        d->retries = access->retries;
        d->status = access->status;
    } else if (!d->cleanup_stage) {
        d->cleanup_stage = stage;
        d->cleanup_status = access->status;
        d->cleanup_ack = access->ack;
    }
}

static bool pending_ap_request(uint8_t request)
{
    return (request & 1U) || (request & 0x0fU) == DP_RDBUFF_R;
}

/* Keep the terminal WAIT cleanup out of the per-transfer path. */
static probex_status_t abort_pending_ap(uint8_t flags, arm_dap_diag_t *diag)
{
    uint32_t abort = DP_ABORT_DAPABORT | DP_ABORT_CLEAR_STICKY;
    uint8_t ack;
    const uint8_t dp = DP_ABORT_W | (flags & SWD_REQ_ORUNDETECT);
    const probex_status_t status = batch_swd_word(dp, &abort, &ack, NULL, NULL, false);
    if (diag && diag->abort_status == UINT8_MAX) {
        diag->abort_status = status;
        diag->abort_ack = ack;
    } else if (diag && diag->version == 2U) {
        /* The first abort released the AP for CSW restoration. A WAIT
         * during restoration has a separate, terminal abort outcome. */
        diag->abort_ack |= status == PROBER_STATUS_OK ? 0xc0U : 0x80U;
    }
    return status;
}

/* JTAG has its own completion and fault rules. Keep it in XIP on
 * compact probes, as before, without charging the SWD path for both. */
static bool batch_jtag_word(batch_access_t *access, uint8_t request, uint32_t *value)
{
    access->status = batch_safety();
    if (access->status != PROBER_STATUS_OK)
        return false;
    const probex_status_t wire = arm_jtag_batch_word(request, value, &access->confirmed_fault);
    access->status = batch_safety();
    if (access->status == PROBER_STATUS_OK) {
        access->status = wire;
        if (wire == PROBER_STATUS_OK)
            access->ack = DAP_ACK_OK;
        else if (access->confirmed_fault && (request & 1U))
            access->ack = DAP_ACK_FAULT;
        else
            access->confirmed_fault = false;
    } else {
        access->confirmed_fault = false;
    }
    return access->status == PROBER_STATUS_OK;
}

static bool batch_word(batch_access_t *access, uint8_t request, uint32_t *value)
{
    access->confirmed_fault = false;
    access->ack = 0U;
    if (access->jtag)
        return batch_jtag_word(access, request, value);

    const uint8_t flags = request | (access->swd_overrun ? SWD_REQ_ORUNDETECT : 0U);
    access->retries = UINT8_MAX;
    access->status = batch_swd_word(flags, value, &access->ack, &access->confirmed_fault,
                                    access->diag ? &access->retries : NULL, access->managed && !access->diag);
    if (access->diag) {
        if (access->status != PROBER_STATUS_OK)
            record_failure(access, flags, wire_stage(access, request));
        else if (request & 1U)
            access->posted = wire_stage(access, request);
        else if (request == DP_SELECT_W)
            access->bank = *value & 0xf0U;
    }
    /* A terminal WAIT may leave an AP operation pending across SELECT.
     * Only terminate managed AP traffic, never raw scripts or JTAG.
     * Keep the failed receipt and never replay the original request. */
    if (access->status == PROBER_STATUS_BUSY && access->ack == DAP_ACK_WAIT &&
        pending_ap_request(request)) {
        const probex_status_t status = abort_pending_ap(flags, access->diag);
        access->wait_aborted = status == PROBER_STATUS_OK;
        if (!access->wait_aborted)
            access->status = status;
    }
    return access->status == PROBER_STATUS_OK;
}

static bool batch_write(batch_access_t *access, uint8_t request, uint32_t value)
{
    return batch_word(access, request, &value);
}

static bool batch_complete_ap(batch_access_t *access, uint32_t *value)
{
    /* JTAG word() polls completion for the operation that it just submitted. */
    return access->jtag || batch_word(access, DP_RDBUFF_R, value);
}

static bool batch_read_swd_timing(batch_access_t *access)
{
    if (access->jtag)
        return true;
    uint32_t status = 0U;
    if (!batch_word(access, DP_CTRL_STAT_R, &status))
        return false;
    access->swd_timing_known = true;
    access->swd_overrun = (status & SWD_CTRL_ORUNDETECT) != 0U;
    return true;
}

static bool batch_check_status(batch_access_t *access)
{
    uint32_t ctrl_stat = 0U;
    if (!batch_word(access, DP_CTRL_STAT_R, &ctrl_stat))
        return false;
    const uint32_t sticky = ctrl_stat & DP_STICKY_ERRORS;
    if (sticky == 0U)
        return true;
    access->status = PROBER_STATUS_IO_FAULT;
    /* Capture the sampled ACK before synthesizing a logical FAULT. */
    record_failure(access, DP_CTRL_STAT_R | (access->swd_overrun ? SWD_REQ_ORUNDETECT : 0U), STAGE_STICKY);
    access->confirmed_fault = (sticky & ~DP_KNOWN_TARGET_ERRORS) == 0U;
    access->ack = access->confirmed_fault ? DAP_ACK_FAULT : 0U;
    access->ctrl_stat = ctrl_stat;
    return false;
}

static bool batch_restore_csw(batch_access_t *access, uint32_t csw)
{
    uint32_t unused = 0U;
    access->restoring = true;
    if (access->diag)
        access->diag->restore_status = PROBER_STATUS_OK;
    return batch_write(access, AP_CSW_W, csw) && batch_complete_ap(access, &unused);
}

/* Only a confirmed abort allows another AP access. Use a separate receipt
 * so a failed cleanup cannot turn the original operation into a success. */
static probex_status_t batch_wait_restore(const batch_access_t *access, uint32_t csw)
{
    batch_access_t cleanup = *access;
    if (!batch_restore_csw(&cleanup, csw) || !batch_check_status(&cleanup))
        return cleanup.status;
    return access->status;
}

static probex_status_t batch_fault(batch_access_t *access, bool ignore_fault, bool restore_csw,
                                  uint32_t csw, arm_dap_batch_result_t *result)
{
    /* Preserve the failing wire response before any cleanup exchange. */
    if (!access->jtag)
        result->ack = access->ack;
    if (restore_csw && access->wait_aborted)
        return batch_wait_restore(access, csw);
    if (!ignore_fault || !access->confirmed_fault || (!access->jtag && !access->swd_timing_known))
        return access->status;

    /* Clear the observed target fault without replaying the failed access. A
     * CSW restore is safe once SELECT and the initial CSW read both completed. */
    result->ack = 0U;
    bool cleared;
    if (access->jtag) {
        uint32_t ctrl = access->ctrl_stat;
        if (ctrl == 0U && !batch_word(access, DP_CTRL_STAT_R, &ctrl))
            return access->status;
        const uint32_t sticky = ctrl & DP_STICKY_ERRORS;
        if (sticky & ~DP_KNOWN_TARGET_ERRORS)
            return PROBER_STATUS_IO_FAULT;
        cleared = sticky == 0U ||
            batch_write(access, DP_CTRL_STAT_W, ctrl & (DP_CTRL_SETTINGS | DP_STICKY_ERRORS));
    } else {
        cleared = batch_write(access, DP_ABORT_W, DP_ABORT_CLEAR_STICKY);
    }
    if (!cleared || (restore_csw && !batch_restore_csw(access, csw)) ||
        ((access->jtag || restore_csw) && !batch_check_status(access)))
        return access->status;
    result->ack = DAP_ACK_FAULT;
    result->continued = true;
    return PROBER_STATUS_IO_FAULT;
}

static probex_status_t prepare_tar_high(bool jtag, uint8_t ap, arm_dap_diag_t *diag);

#ifdef PROBEX_ARM_REGION_LIMIT
probex_status_t arm_dap_read_selected(bool jtag, uint8_t ap, uint8_t address, bool first,
                                       bool *overrun, uint32_t *value, uint8_t *ack)
{
    batch_access_t access = {.managed = true, .jtag = jtag, .swd_overrun = *overrun};
    /* A new USB command never inherits SELECT or CTRL/STAT from its
     * predecessor. Each AP access still has its own completion and fault. */
    if (first && (!batch_write(&access, DP_SELECT_W, ((uint32_t)ap << 24U) | (address & 0xf0U)) ||
                  !batch_read_swd_timing(&access))) {
        *ack = access.ack;
        return access.status;
    }
    *overrun = access.swd_overrun;
    if (batch_word(&access, 3U | (address & 12U), value) && batch_complete_ap(&access, value))
        batch_check_status(&access);
    *ack = access.ack;
    return access.status;
}
#endif

probex_status_t arm_dap_batch_register(bool jtag, uint8_t flags, uint8_t ap, uint8_t address,
                                      uint32_t *value, bool ignore_fault, arm_dap_batch_result_t *result)
{
    batch_access_t access = {.managed = true, .diag = result->diag, .jtag = jtag};
    const bool access_port = (flags & 1U) != 0U;
    if (jtag && access_port && arm_jtag_uses_protocol_v1())
        return PROBER_STATUS_UNAVAILABLE;
    const uint8_t request = flags | (address & 0x0cU);
    const bool accepted = (!access_port ||
        (batch_write(&access, DP_SELECT_W, ((uint32_t)ap << 24U) | (address & 0xf0U)) &&
         batch_read_swd_timing(&access))) &&
        batch_word(&access, request, value) &&
        (!access_port || (batch_complete_ap(&access, value) && batch_check_status(&access)));
    result->ack = access.ack;
    if (!accepted)
        return batch_fault(&access, ignore_fault, false, 0U, result);
    if ((flags & 2U) == 0U)
        *value = 0U;
    return PROBER_STATUS_OK;
}

#ifdef PROBEX_ARM_MEM_PIPELINE
static probex_status_t run_failure(arm_dap_mem_run_t *run, const batch_access_t *access)
{
    const bool restore = run->active && run->restore && access->wait_aborted;
    run->active = false;
    run->failed_ack = access->jtag ? 0U : access->ack;
    return restore ? batch_wait_restore(access, run->csw) : access->status;
}

probex_status_t arm_dap_mem_run_begin(arm_dap_mem_run_t *run, bool jtag, uint8_t ap)
{
    const probex_status_t status = prepare_tar_high(jtag, ap, run->diag);
    if (status != PROBER_STATUS_OK)
        return status;
    batch_access_t access = {.managed = true, .diag = run->diag, .jtag = jtag};
    if (!batch_write(&access, DP_SELECT_W, (uint32_t)ap << 24U) || !batch_read_swd_timing(&access) ||
        !batch_word(&access, AP_CSW_R, &run->csw) || !batch_complete_ap(&access, &run->csw) ||
        !batch_check_status(&access))
        return run_failure(run, &access);
    if (!(run->csw & 0x40U))
        return PROBER_STATUS_UNAVAILABLE;
    run->jtag = jtag;
    run->swd_overrun = access.swd_overrun;
    run->tar_valid = false;
    run->active = true;
    run->restore = (run->csw & 0x37U) != 2U;
    if (!run->restore)
        return PROBER_STATUS_OK;
    uint32_t selected = 0U;
    if (!batch_write(&access, AP_CSW_W, (run->csw & ~0x37U) | 2U) ||
        !batch_word(&access, AP_CSW_R, &selected) || !batch_complete_ap(&access, &selected) ||
        !batch_check_status(&access)) {
        return run_failure(run, &access);
    }
    return (selected & 0x77U) == 0x42U ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
}

probex_status_t arm_dap_mem_run_word(arm_dap_mem_run_t *run, uint32_t address, bool read, uint32_t *value)
{
    if (run->jtag) {
        const probex_status_t status = arm_jtag_mem_scan(address, read, value);
        if (status != PROBER_STATUS_OK)
            run->active = false;
        return status;
    }

    /* CSW.AddrInc is disabled. Reuse TAR, never DRW data. Drain every
     * posted access and check sticky errors before advancing the index. */
    batch_access_t access = {.managed = true, .diag = run->diag, .swd_overrun = run->swd_overrun};
    const bool set_tar = !run->tar_valid || run->tar != address;
#ifdef PROBEX_SWD_MEM_WORD
    /* A boolean accelerator cannot supply per-transfer diagnostics. */
    if (!run->diag && !run->swd_overrun && PROBEX_SWD_MONITOR_ACTIVE()) {
        bool pending = false;
        const bool ok = PROBEX_SWD_MEM_WORD(address, set_tar, read, value, &pending);
        access.status = batch_safety();
        if (access.status == PROBER_STATUS_OK && !ok) {
            access.status = PROBEX_SWD_WINDOW_WAIT() ? PROBER_STATUS_BUSY : PROBER_STATUS_IO_FAULT;
            if (pending) {
                const probex_status_t abort = abort_pending_ap(0U, NULL);
                access.wait_aborted = abort == PROBER_STATUS_OK;
                if (!access.wait_aborted) access.status = abort;
            }
        }
        if (access.status != PROBER_STATUS_OK)
            return run_failure(run, &access);
    } else
#endif
    if ((set_tar && !batch_write(&access, AP_TAR_W, address)) ||
        !batch_word(&access, read ? AP_DRW_R : AP_DRW_W, value) ||
        !batch_complete_ap(&access, value) || !batch_check_status(&access)) {
        return run_failure(run, &access);
    }
    run->tar = address;
    run->tar_valid = true;
    if (!read)
        *value = 0U;
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_mem_run_end(arm_dap_mem_run_t *run)
{
    batch_access_t access = {.managed = true, .diag = run->diag, .jtag = run->jtag, .swd_overrun = run->swd_overrun};
    if (!run->active)
        return PROBER_STATUS_INVALID_STATE;
    run->active = false;
    if (!run->restore)
        return PROBER_STATUS_OK;
    if (!batch_restore_csw(&access, run->csw) || !batch_check_status(&access))
        return run_failure(run, &access);
    return PROBER_STATUS_OK;
}
#endif

probex_status_t arm_dap_batch_memory(bool jtag, uint8_t ap, unsigned width, uint32_t address,
                                    bool read, uint32_t *value, bool ignore_fault, arm_dap_batch_result_t *result)
{
    if (jtag && arm_jtag_uses_protocol_v1())
        return PROBER_STATUS_UNAVAILABLE;
    const probex_status_t preparation = prepare_tar_high(jtag, ap, result->diag);
    if (preparation != PROBER_STATUS_OK)
        return preparation;
    batch_access_t access = {.managed = true, .diag = result->diag, .jtag = jtag};
    uint32_t csw = 0U;
    if (!batch_write(&access, DP_SELECT_W, (uint32_t)ap << 24U) || !batch_read_swd_timing(&access) ||
        !batch_word(&access, AP_CSW_R, &csw) ||
        !batch_complete_ap(&access, &csw) || !batch_check_status(&access))
        return batch_fault(&access, ignore_fault, false, 0U, result);
    if (!(csw & 0x40U))
        return PROBER_STATUS_UNAVAILABLE;

    const uint32_t csw_mask = 0x37U;
    const unsigned size = width == 32U ? 2U : width == 16U ? 1U : 0U;
    const bool changed = (csw & csw_mask) != size;
    uint32_t selected_csw = csw;
    if (changed && (!batch_write(&access, AP_CSW_W, (csw & ~csw_mask) | size) ||
        !batch_word(&access, AP_CSW_R, &selected_csw) ||
        !batch_complete_ap(&access, &selected_csw) || !batch_check_status(&access)))
        return batch_fault(&access, ignore_fault, true, csw, result);
    const bool width_supported = (selected_csw & 0x40U) && (selected_csw & csw_mask) == size;

    const unsigned shift = (address & 3U) * 8U;
    uint32_t lane = *value << shift;
    if (width_supported &&
        (!batch_write(&access, AP_TAR_W, address) ||
         !batch_word(&access, read ? AP_DRW_R : AP_DRW_W, &lane) ||
         !batch_complete_ap(&access, &lane) || !batch_check_status(&access)))
        return batch_fault(&access, ignore_fault, changed, csw, result);

    /* Restore CSW and drain the posted write before reading CTRL/STAT. */
    if (changed && (!batch_restore_csw(&access, csw) || !batch_check_status(&access))) {
        if (!jtag)
            result->ack = access.ack;
        return access.status; /* A teardown failure is never an ignorable data fault. */
    }
    if (!width_supported)
        return PROBER_STATUS_UNAVAILABLE;
    *value = read ? (lane >> shift) & (UINT32_MAX >> (32U - width)) : 0U;
    return PROBER_STATUS_OK;
}

static bool batch_dp_version(batch_access_t *access, bool adiv6)
{
    if (access->jtag && arm_jtag_uses_protocol_v1() != adiv6) {
        access->status = PROBER_STATUS_UNAVAILABLE;
        return false;
    }
    if (access->jtag && !adiv6)
        return true; /* Some legacy JTAG DPs have only an IDCODE. */

    uint32_t dpidr = 0U;
    if (!batch_write(access, DP_SELECT_W, 0U) || !batch_word(access, DP_DPIDR_R, &dpidr))
        return false;
    const unsigned version = (dpidr >> 12U) & 15U;
    if (!(dpidr & 1U) || (adiv6 ? version != 3U : version == 0U || version >= 3U)) {
        access->status = PROBER_STATUS_UNAVAILABLE;
        access->ack = 0U;
        return false;
    }
    return true;
}

probex_status_t arm_dap_prepare_legacy_tar_high(bool jtag, uint8_t ap)
{
    return prepare_tar_high(jtag, ap, NULL);
}

static probex_status_t prepare_tar_high(bool jtag, uint8_t ap, arm_dap_diag_t *diag)
{
    if (!arm_dap_tar_high_needs_clear(ap))
        return PROBER_STATUS_OK;
    batch_access_t access = {.diag = diag, .jtag = jtag};
    const uint32_t select = (uint32_t)ap << 24U;
    uint32_t cfg = 0U;
    uint32_t unused = 0U;
    /* A CSW access terminates an incomplete large-data sequence before
     * touching CFG or TAR. The AP remains selected throughout verification. */
    if (!batch_dp_version(&access, false) || !batch_write(&access, DP_SELECT_W, select) ||
        !batch_read_swd_timing(&access) || !batch_word(&access, AP_CSW_R, &unused) ||
        !batch_complete_ap(&access, &unused) || !batch_check_status(&access) ||
        !batch_write(&access, DP_SELECT_W, select | 0xf0U) ||
        !batch_word(&access, AP_CFG_R, &cfg) || !batch_complete_ap(&access, &cfg) ||
        !batch_write(&access, DP_SELECT_W, select))
        return access.status;
    if (cfg & AP_CFG_LONG_ADDRESS) {
        if (!batch_write(&access, AP_TAR_HIGH_W, 0U) || !batch_complete_ap(&access, &unused) ||
            !batch_word(&access, AP_TAR_HIGH_R, &unused) || !batch_complete_ap(&access, &unused))
            return access.status;
        if (unused != 0U)
            return PROBER_STATUS_IO_FAULT;
    }
    return batch_check_status(&access) ? PROBER_STATUS_OK : access.status;
}

static bool batch_apv2_select(batch_access_t *access, uint64_t address, arm_dap_apv2_cache_t *cache)
{
    const uint64_t bank = address & ~UINT64_C(15);
    const bool valid = cache && cache->asize;
    unsigned asize;
    if (valid) {
        asize = cache->asize;
        if (cache->bank == bank) {
            /* A fresh receipt still needs the bank for wire-stage decoding. */
            access->bank = (uint8_t)bank;
            return true;
        }
    } else {
        uint32_t dpidr1 = 0U;
        if (!batch_dp_version(access, true) ||
            !batch_write(access, DP_SELECT_W, 1U) || !batch_word(access, DP_DPIDR_R, &dpidr1))
            return false;
        asize = dpidr1 & 0x7fU;
    }
    const bool valid_size = asize == 12U || asize == 20U || asize == 32U ||
        asize == 40U || asize == 48U || asize == 52U;
    if (!valid_size || (address >> asize) != 0U) {
        if (!batch_write(access, DP_SELECT_W, 0U))
            return false;
        access->status = PROBER_STATUS_UNAVAILABLE;
        access->ack = 0U;
        return false;
    }
    if (asize > 32U && (!valid || (cache->bank >> 32U) != (bank >> 32U)) &&
        (!batch_write(access, DP_SELECT_W, 5U) ||
         !batch_write(access, DP_CTRL_STAT_W, (uint32_t)(address >> 32U))))
        return false;
    if (!batch_write(access, DP_SELECT_W, (uint32_t)bank)) return false;
    if (cache) {
        cache->asize = asize;
        cache->bank = bank;
    }
    return true;
}

probex_status_t arm_dap_batch_apv2(bool jtag, bool read, uint64_t address, uint32_t *value, arm_dap_batch_result_t *result)
{
    return arm_dap_batch_apv2_cached(jtag, read, address, value, result, NULL);
}

probex_status_t arm_dap_batch_apv2_cached(bool jtag, bool read, uint64_t address, uint32_t *value, arm_dap_batch_result_t *result,
                                         arm_dap_apv2_cache_t *cache)
{
    batch_access_t access = {.diag = result->diag, .jtag = jtag};
    access.generic_ap = (address & 0xf00U) != 0xd00U;
    const uint8_t request = (read ? 3U : 1U) | (address & 0x0cU);
    const bool success = batch_apv2_select(&access, address, cache) && batch_read_swd_timing(&access) &&
        batch_word(&access, request, value) &&
        batch_complete_ap(&access, value) && batch_check_status(&access);
    result->ack = access.ack;
    if (cache && (!success || !read)) cache->asize = 0;
    if (!success)
        return access.status;
    if (!read)
        *value = 0U;
    return PROBER_STATUS_OK;
}

static bool batch_extended_mem_select(batch_access_t *access, const arm_dap_extended_mem_t *request,
                                      uint32_t *control_select)
{
    if (request->architecture == 6U) {
        *control_select = (uint32_t)request->ap | 0xd00U;
        return batch_apv2_select(access, request->ap | 0xdf0U, NULL);
    }
    *control_select = (uint32_t)request->ap << 24U;
    return batch_dp_version(access, false) && batch_write(access, DP_SELECT_W, *control_select | 0xf0U);
}

static bool batch_mem_data(batch_access_t *access, uint32_t words[2], bool wide, bool read)
{
    const uint8_t request = read ? AP_DRW_R : AP_DRW_W;
    if (!batch_word(access, request, &words[0]))
        return false;
    if (!wide)
        return batch_complete_ap(access, &words[0]);

    /* Keep the two DRW accesses adjacent in AP space. The second posted SWD
     * read captures the first word. RDBUFF then completes the second word. */
    if (read && !access->jtag)
        return batch_word(access, request, &words[0]) && batch_complete_ap(access, &words[1]);
    return batch_word(access, request, &words[1]) && batch_complete_ap(access, &words[1]);
}

static probex_status_t apv2_open(arm_dap_apv2_window_t *window, bool jtag, uint64_t base, bool increment)
{
    *window = (arm_dap_apv2_window_t){.jtag = jtag};
    if ((base & 0xfffU) || (base >> 52U))
        return PROBER_STATUS_INVALID_ARGUMENT;
    batch_access_t access = {.jtag = jtag};
    uint32_t id = 0U, cfg = 0U;
    if (!batch_apv2_select(&access, base | 0xdf0U, NULL) || !batch_read_swd_timing(&access) ||
        !batch_word(&access, AP_IDR_R, &id) || !batch_complete_ap(&access, &id) ||
        !batch_word(&access, AP_CFG_R, &cfg) || !batch_complete_ap(&access, &cfg) ||
        !batch_check_status(&access))
        return access.status;
    if (((id >> 13U) & 15U) != 8U || (id & 0x1f00U) || (cfg & 1U))
        return PROBER_STATUS_UNAVAILABLE;

    window->overrun = access.swd_overrun;
    uint32_t csw = 0U;
    if (!batch_write(&access, DP_SELECT_W, (uint32_t)base | 0xd00U) ||
        !batch_word(&access, AP_CSW_R, &csw) || !batch_complete_ap(&access, &csw) ||
        !batch_check_status(&access))
        return access.status;
    if (!(csw & 0x40U))
        return PROBER_STATUS_UNAVAILABLE;
    window->long_address = (cfg & AP_CFG_LONG_ADDRESS) != 0U;
    window->saved_csw = csw;
    const uint32_t mode = increment ? 0x12U : 2U;
    const uint32_t mask = 0xf37U;
    if ((csw & mask) != mode) {
        window->restore = true;
        if (!batch_write(&access, AP_CSW_W, (csw & ~mask) | mode) ||
            !batch_word(&access, AP_CSW_R, &csw) || !batch_complete_ap(&access, &csw) ||
            !batch_check_status(&access))
            return access.status;
        if ((csw & mask) != mode)
            return PROBER_STATUS_UNAVAILABLE;
    }
    if (!increment && window->long_address && !batch_write(&access, AP_TAR_HIGH_W, 0U))
        return access.status;
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_apv2_open(arm_dap_apv2_window_t *window, bool jtag, uint64_t base)
{
    const probex_status_t status = apv2_open(window, jtag, base, false);
    window->failed = status != PROBER_STATUS_OK && status != PROBER_STATUS_UNAVAILABLE;
    return status;
}

probex_status_t arm_dap_apv2_word(arm_dap_apv2_window_t *window, uint32_t address,
                                  uint32_t *value, bool write)
{
    if (window->failed)
        return PROBER_STATUS_IO_FAULT;
    batch_access_t access = {.jtag = window->jtag, .swd_overrun = window->overrun};
    uint32_t data = write ? *value : 0U;
    if (!batch_write(&access, AP_TAR_W, address) ||
        !batch_word(&access, write ? AP_DRW_W : AP_DRW_R, &data) ||
        !batch_complete_ap(&access, &data) || !batch_check_status(&access)) {
        window->failed = true;
        return access.status;
    }
    if (!write)
        *value = data;
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_apv2_close(arm_dap_apv2_window_t *window)
{
    if (!window->restore)
        return PROBER_STATUS_OK;
    batch_access_t access = {.jtag = window->jtag, .swd_overrun = window->overrun};
    window->restore = false;
    if (!batch_restore_csw(&access, window->saved_csw) || !batch_check_status(&access))
        return access.status;
    return PROBER_STATUS_OK;
}

/* ADIv6 IHI 0074D, MEM-AP CSW, TAR and DRW. The AP base and target
 * address are independent. Only trust a high address after readback. */
static probex_status_t apv2_set_high(batch_access_t *access, uint32_t high)
{
    uint32_t actual;
    if (!batch_write(access, AP_TAR_HIGH_W, high) || !batch_complete_ap(access, &actual) ||
        !batch_word(access, AP_TAR_HIGH_R, &actual) || !batch_complete_ap(access, &actual) ||
        !batch_check_status(access))
        return access->status;
    return actual == high ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
}

probex_status_t arm_dap_block_end(arm_dap_apv2_window_t *window, probex_status_t status)
{
    /* A rejected descriptor is a logical error after a completed read.
     * Do not issue speculative CSW writes after a failed wire transaction. */
    bool completed = status == PROBER_STATUS_OK || status == PROBER_STATUS_INVALID_STATE ||
                     status == PROBER_STATUS_UNAVAILABLE;
    if (completed) {
        const probex_status_t restore = arm_dap_apv2_close(window);
        if (restore != PROBER_STATUS_OK) {
            status = restore;
            completed = false;
        }
    }
    if (!window->jtag) {
        /* ADIv6 B4.1.1, minimum idle clocks before stopping SWCLK. */
        if (completed && batch_safety() == PROBER_STATUS_OK)
            (void)probex_swd_sequence(8U, true, 0U, NULL);
        probex_swd_stop();
    }
    return status;
}

probex_status_t arm_dap_finish_apv2(arm_dap_apv2_window_t *window)
{
    if (window->failed) {
        window->restore = false;
        if (!window->jtag)
            probex_swd_stop();
        return PROBER_STATUS_OK; /* Caller retains the original transfer error. */
    }
    return arm_dap_block_end(window, PROBER_STATUS_OK);
}

probex_status_t arm_dap_block_begin(arm_dap_apv2_window_t *window, uint32_t hz,
                                    uint64_t base, bool rtt)
{
    arm_dap_close_batch();
    const bool jtag = arm_jtag_selected();
    if (jtag) {
        if (!arm_jtag_dap_in_idle() || !arm_jtag_uses_protocol_v1())
            return PROBER_STATUS_UNAVAILABLE;
    } else if (!probex_board_swd_prepare_clock(hz) || !probex_swd_start(hz)) {
        return PROBER_STATUS_UNAVAILABLE;
    }

    probex_status_t status = apv2_open(window, jtag, base, true);
    if (status == PROBER_STATUS_OK && rtt && window->overrun)
        status = PROBER_STATUS_UNAVAILABLE; /* Byte edges require normal data phases. */
    if (status == PROBER_STATUS_OK && window->long_address) {
        batch_access_t access = {.jtag = jtag, .swd_overrun = window->overrun};
        status = apv2_set_high(&access, 0U);
    }
    return status == PROBER_STATUS_OK ? status : arm_dap_block_end(window, status);
}

probex_status_t arm_dap_block_transfer(const arm_dap_apv2_window_t *window, uint64_t address,
                                       unsigned words, const uint8_t *write, uint8_t *read)
{
    batch_access_t access = {.jtag = window->jtag, .swd_overrun = window->overrun};
    const uint64_t span = (uint64_t)words * 4U;
    if (!words || (address & 3U) || address > UINT64_MAX - (span - 1U))
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (!window->long_address && address + (span - 1U) > UINT32_MAX)
        return PROBER_STATUS_UNAVAILABLE;

    uint32_t high = 0U;
    while (words) {
        const uint32_t low = (uint32_t)address;
        if ((address >> 32U) != high) {
            high = (uint32_t)(address >> 32U);
            const probex_status_t status = apv2_set_high(&access, high);
            if (status != PROBER_STATUS_OK)
                return status;
        }
        /* Auto-increment is guaranteed only within this 1 KiB window.
         * SWD AP reads are posted. JTAG already drains each request. */
        const unsigned room = (MEM_AP_TAR_WINDOW_BYTES - low % MEM_AP_TAR_WINDOW_BYTES) / 4U;
        const unsigned count = words < room ? words : room;
        uint32_t value = 0U;
        if (!batch_write(&access, AP_TAR_W, low))
            return access.status;
        for (unsigned i = 0; i < count; ++i) {
            if (write) {
                if (!batch_write(&access, AP_DRW_W, probex_load_le32(write)))
                    return access.status;
                write += 4U;
            } else {
                if (!batch_word(&access, AP_DRW_R, &value))
                    return access.status;
                if (window->jtag || i) {
                    probex_store_le32(read, value);
                    read += 4U;
                }
            }
        }
        if (!batch_complete_ap(&access, &value) || !batch_check_status(&access))
            return access.status;
        if (!write && !window->jtag) {
            probex_store_le32(read, value);
            read += 4U;
        }
        words -= count;
        address += count * 4U;
    }
    if (window->long_address && (high || !(uint32_t)address))
        return apv2_set_high(&access, 0U);
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_batch_extended_mem(bool jtag, const arm_dap_extended_mem_t *request,
                                           uint64_t *value, arm_dap_batch_result_t *result)
{
    batch_access_t access = {.diag = result->diag, .jtag = jtag};
    result->ack = 0U;
    bool restore_on_wait = false;
    uint32_t saved_csw = 0U;
    uint32_t control_select;
    uint32_t ap_id = 0U;
    uint32_t cfg = 0U;
    if (!batch_extended_mem_select(&access, request, &control_select) || !batch_read_swd_timing(&access) ||
        !batch_word(&access, AP_IDR_R, &ap_id) || !batch_complete_ap(&access, &ap_id) ||
        !batch_word(&access, AP_CFG_R, &cfg) || !batch_complete_ap(&access, &cfg) ||
        !batch_check_status(&access))
        goto failed;
    const bool wide = request->width == 64U;
    const bool long_address = (cfg & AP_CFG_LONG_ADDRESS) != 0U;
    const uint32_t upper = (uint32_t)(request->address >> 32U);
    if (((ap_id >> 13U) & 15U) != 8U || (ap_id & 0x1f00U) || (cfg & 1U) ||
        (wide && !(cfg & AP_CFG_LARGE_DATA)) || (upper && !long_address))
        return PROBER_STATUS_UNAVAILABLE;

    uint32_t selected_csw = 0U;
    const unsigned size = wide ? 3U : request->width == 32U ? 2U : request->width == 16U ? 1U : 0U;
    const uint32_t csw_mask = 0xf37U;
    if (!batch_write(&access, DP_SELECT_W, control_select) ||
        !batch_word(&access, AP_CSW_R, &saved_csw) || !batch_complete_ap(&access, &saved_csw) ||
        !batch_check_status(&access))
        goto failed;
    if (!(saved_csw & 0x40U))
        return PROBER_STATUS_UNAVAILABLE;
    const bool changed = (saved_csw & csw_mask) != size;
    selected_csw = saved_csw;
    restore_on_wait = changed;
    if (changed && (!batch_write(&access, AP_CSW_W, (saved_csw & ~csw_mask) | size) ||
        !batch_word(&access, AP_CSW_R, &selected_csw) || !batch_complete_ap(&access, &selected_csw) ||
        !batch_check_status(&access)))
        goto failed;

    const bool width_supported = (selected_csw & 0x40U) && (selected_csw & csw_mask) == size;
    const bool may_leave_high_tar = width_supported && long_address && request->architecture == 5U;
    const bool read = request->read;
    const unsigned shift = (request->address & 3U) * 8U;
    uint32_t words[2] = {(uint32_t)*value << shift, (uint32_t)(*value >> 32U)};
    if (width_supported) {
        /* Clear TAR high to keep established 32-bit ADIv5 APIs usable. */
        if ((long_address && !batch_write(&access, AP_TAR_HIGH_W, upper)) ||
            !batch_write(&access, AP_TAR_W, (uint32_t)request->address) ||
            !batch_mem_data(&access, words, wide, read) || !batch_check_status(&access) ||
            (upper && !batch_write(&access, AP_TAR_HIGH_W, 0U))) {
            if (may_leave_high_tar)
                mark_tar_high_dirty((uint8_t)request->ap);
            goto failed;
        }
    }
    restore_on_wait = false; /* Do not repeat a failed teardown write. */
    /* A trailing TAR high write also needs a drain when CSW was unchanged. */
    uint32_t unused = 0U;
    if ((changed && !batch_restore_csw(&access, saved_csw)) ||
        (!changed && upper && !batch_complete_ap(&access, &unused)) ||
        ((changed || upper) && !batch_check_status(&access))) {
        if (may_leave_high_tar)
            mark_tar_high_dirty((uint8_t)request->ap);
        goto failed;
    }
    if (!width_supported)
        return PROBER_STATUS_UNAVAILABLE;
    *value = read ? (((uint64_t)words[1] << 32U) | (words[0] >> shift)) &
        (UINT64_MAX >> (64U - request->width)) : 0U;
    return PROBER_STATUS_OK;

failed:
    /* Preserve the failing transfer's ACK, never a previous successful
     * word or a synthetic OK on an unsupported configuration. */
    result->ack = access.ack;
    if (restore_on_wait && access.wait_aborted)
        return batch_wait_restore(&access, saved_csw);
    return access.status;
}

static bool target_select_phase(batch_access_t *access, unsigned bits, bool drive, uint64_t data)
{
    access->status = batch_safety();
    if (access->status != PROBER_STATUS_OK)
        return false;
    const bool sent = probex_swd_sequence(bits, drive, data, NULL);
    access->status = batch_safety();
    if (access->status != PROBER_STATUS_OK)
        return false;
    access->status = sent ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    return sent;
}

static bool dormant_to_swd(batch_access_t *access)
{
    return target_select_phase(access, 8U, true, 0xffU) &&
        target_select_phase(access, 64U, true, UINT64_C(0x86852d956209f392)) &&
        target_select_phase(access, 64U, true, UINT64_C(0x19bc0ea2e3ddafe9)) &&
        target_select_phase(access, 12U, true, 0x1a0U);
}

static bool wake_multidrop_swd(batch_access_t *access)
{
    /* Put either active protocol into Dormant, then send the SWD alert. */
    return target_select_phase(access, 56U, true, UINT64_MAX) &&
        target_select_phase(access, 16U, true, 0xe3bcU) &&
        target_select_phase(access, 56U, true, UINT64_MAX) &&
        target_select_phase(access, 31U, true, 0x33bbbbbaU) &&
        dormant_to_swd(access);
}

bool arm_dap_probe_swd(uint32_t hz, uint32_t *dpidr, uint8_t *ack)
{
    /* A dormant single-drop DP can leave SWDIO pulled high. Never retry
     * a transport error, WAIT, FAULT or a caller-supplied transfer. */
    if (!probex_swd_transfer(hz, true, DP_DPIDR_R, dpidr, ack))
        return false;
    if (*ack != SWD_NO_ACK)
        return true;
    if (batch_safety() != PROBER_STATUS_OK || !probex_swd_start(hz))
        return false;
    batch_access_t access = {0};
    const bool ok = dormant_to_swd(&access) &&
        target_select_phase(&access, 56U, true, UINT64_MAX) &&
        target_select_phase(&access, 8U, true, 0U) &&
        probex_swd_exchange(DP_DPIDR_R, dpidr, ack);
    probex_swd_stop();
    return ok;
}

probex_status_t arm_dap_batch_select_target(uint32_t targetsel, bool wake, uint64_t *identity, uint8_t *ack)
{
    batch_access_t access = {0};
    *ack = 0U;
    const uint64_t data = targetsel | ((uint64_t)__builtin_parity(targetsel) << 32U);
    if ((wake && !wake_multidrop_swd(&access)) ||
        !target_select_phase(&access, 56U, true, UINT64_MAX) ||
        !target_select_phase(&access, 2U, true, 0U) ||
        !target_select_phase(&access, 8U, true, 0x99U) ||
        !target_select_phase(&access, 5U, false, 0U) ||
        !target_select_phase(&access, 35U, true, data))
        return access.status;

    uint32_t dpidr = 0U;
    if (!batch_word(&access, DP_DPIDR_R, &dpidr)) {
        *ack = access.ack;
        return access.status;
    }
    const unsigned version = (dpidr >> 12U) & 15U;
    if (!(dpidr & 1U) || (version != 2U && version != 3U))
        return PROBER_STATUS_IO_FAULT;

    uint32_t targetid = 0U;
    uint32_t dlpidr = 0U;
    /* Bank 2 and 3 offset 0x4 contain TARGETID and DLPIDR respectively. */
    if (!batch_write(&access, DP_SELECT_W, 2U) ||
        !batch_word(&access, DP_CTRL_STAT_R, &targetid) ||
        !batch_write(&access, DP_SELECT_W, 3U) ||
        !batch_word(&access, DP_CTRL_STAT_R, &dlpidr) ||
        !batch_write(&access, DP_SELECT_W, 0U)) {
        *ack = access.ack;
        return access.status;
    }
    const uint32_t selected = (targetid & 0x0fffffffU) | (dlpidr & 0xf0000000U);
    if (selected != targetsel || (dlpidr & 15U) != 1U)
        return PROBER_STATUS_IO_FAULT;
    *ack = DAP_ACK_OK;
    *identity = ((uint64_t)selected << 32U) | dpidr;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static bool dap_word(uint8_t request, uint32_t *value)
{
    uint8_t ack = 0U;
    bool success = !probex_transport_protocol_reset_pending() && probex_swd_exchange(request, value, &ack);
    return success && ack == 1U;
}

static bool dap_write(uint8_t request, uint32_t value)
{
    return dap_word(request, &value);
}

static bool dap_sequences_ready(void)
{
    return probex_swd_mem_sequence && probex_swd_mem_sequence_ready && probex_swd_mem_sequence_ready();
}

static bool dap_read_pair(uint8_t first, uint8_t last, uint32_t *result)
{
    if (!dap_sequences_ready())
        return dap_word(first, result) && dap_word(last, result);
    uint32_t discarded;
    return !probex_transport_protocol_reset_pending() && probex_swd_mem_sequence(first, last, &discarded, result);
}

/* Native memory commands name an AP by index. Keep the actual SELECT value
 * for banked accesses, and never cache a target identity across opens. */
static uint32_t s_mem_ap_select;
static uint32_t s_saved_rp2350_csw;

static bool select_scalar_mem_ap(uint8_t ap, uint32_t *select, bool *rp2350)
{
    uint32_t dpidr;
    if (!dap_write(DP_SELECT_W, *select) || !dap_word(DP_DPIDR_R, &dpidr) || !(dpidr & 1U))
        return false;
    if (((dpidr >> 12U) & 15U) < 3U)
        return true; /* ADIv5 APSEL */

    /* DPv3 uses APv2 component addresses. Only translate known RP2350
     * cores. Other layouts require explicit addresses via the DAP batch. */
    if (dpidr != 0x4c013477U || ap > 1U || !dap_write(DP_SELECT_W, 2U))
        return false;
    uint32_t targetid;
    const bool identified = dap_word(DP_CTRL_STAT_R, &targetid);
    if (!dap_write(DP_SELECT_W, 0U) || !identified || targetid != 0x00040927U)
        return false;
    const uint32_t base = ap == 0U ? 0x2000U : 0x4000U;
    uint32_t idr;
    if (!dap_write(DP_SELECT_W, base | 0xdf0U) || !dap_read_pair(AP_IDR_R, DP_RDBUFF_R, &idr) ||
        idr != 0x34770008U)
        return false;
    *select = base | 0xd00U;
    *rp2350 = true;
    return dap_write(DP_SELECT_W, *select);
}

static bool mem_ap_configure(uint8_t ap, bool increment)
{
    uint32_t csw;
    bool rp2350 = false;
    uint32_t select = (uint32_t)ap << 24U;
    if (probex_swd_transaction && dap_sequences_ready()) {
        probex_swd_result_t result;
        if (probex_transport_protocol_reset_pending() ||
            !probex_swd_transaction(PROBEX_SWD_SELECT_CSW, select, 1U, NULL, &result))
            return false;
        csw = result.data[0];
    } else if (!select_scalar_mem_ap(ap, &select, &rp2350) || !dap_read_pair(AP_CSW_R, DP_RDBUFF_R, &csw)) {
        return false;
    }
    if (!(csw & 0x40U) || probex_transport_protocol_reset_pending())
        return false;
    s_mem_ap_select = select;
    uint32_t desired = (csw & ~0x37U) | (increment ? 0x12U : 0x02U);
    if (rp2350) {
        /* The RP2350 AHB5-AP defaults to non-secure transfers. Use secure
         * transfers only when SDeviceEn grants them. Restore CSW on close. */
        if (csw & (1U << 23U))
            desired &= ~(1U << 30U); /* HNONSEC */
        if (!s_saved_rp2350_csw && desired != csw)
            s_saved_rp2350_csw = csw;
    }
    /* Compare the freshly drained CSW, never a value cached across sessions. */
    return desired == csw || dap_write(AP_CSW_W, desired);
}

/* Both posted reads and writes pass through here within a TAR window. */
PROBER_DEBUG_RAMFUNC
static bool dap_burst(unsigned words, const uint8_t *write_data, uint8_t *read_data)
{
    if (probex_board_info()->swd_burst_irq_safe) {
        return !probex_transport_protocol_reset_pending() && probex_swd_mem_ap_burst(words, write_data, read_data);
    }
    const uint32_t irq = probex_pal_irq_lock();
    const bool success = !probex_transport_protocol_reset_pending() && probex_swd_mem_ap_burst(words, write_data, read_data);
    probex_pal_irq_unlock(irq);
    return success;
}

static inline unsigned mem_ap_burst_words(uint32_t hz)
{
    if (probex_board_info()->arm_mem_burst_all_rates) {
        return MEM_AP_TAR_WINDOW_BYTES / 4U;
    }
    /* Keep slow transfers on sliced wire phases. At faster clocks this
     * limit bounds the time between IRQ and link-health service points. */
    return hz < 1000000U ? 0U : MIN(MEM_AP_BURST_WORDS, hz / 625000U);
}

PROBER_DEBUG_RAMFUNC
static bool mem_ap_read_words(uint32_t address, unsigned words, uint8_t *data, unsigned burst_words, bool rtt)
{
    if ((rtt || probex_board_info()->arm_mem_burst_all_rates) && probex_swd_rtt_read_burst != NULL && words != 0U) {
        return probex_swd_rtt_read_burst(address, words, data);
    }
    if (!dap_write(AP_TAR_W, address))
        return false;
    uint32_t value;
    /* Prime the posted AP read using the same path as the following DRWs. */
    const bool primed = burst_words ? dap_burst(1U, NULL, (uint8_t *)&value) : dap_word(AP_DRW_R, &value);
    if (!primed)
        return false;
    unsigned i = 0U;
    if (burst_words) {
        uint32_t staged[MEM_AP_BURST_WORDS];
        const bool aligned = ((uintptr_t)data & 1U) == 0U;
        for (; i + 1U < words;) {
            unsigned count = MIN(words - i - 1U, aligned ? burst_words : MIN(burst_words, MEM_AP_BURST_WORDS));
            uint8_t *destination = data + i * 4U;
            if (!dap_burst(count, NULL, aligned ? destination : (uint8_t *)staged))
                return false;
            if (!aligned)
                probex_memcpy(destination, staged, count * sizeof(uint32_t));
            i += count;
        }
    }
    for (; i < words; ++i) {
        const bool last = i + 1U == words;
        if (!dap_word(last ? DP_RDBUFF_R : AP_DRW_R, &value))
            return false;
        probex_store_le32(data + i * 4U, value);
    }
    return true;
}

PROBER_DEBUG_RAMFUNC
static bool mem_ap_write_words(unsigned words, const uint8_t *data, unsigned burst_words)
{
    /* The all-rate backend stages even unaligned USB data in its own DMA
     * records before starting the wire. Keep a whole TAR window together. */
    if (burst_words && probex_board_info()->arm_mem_burst_all_rates && words <= burst_words) {
        return dap_burst(words, data, NULL);
    }
    unsigned i = 0U;
    if (burst_words) {
        uint32_t staged[MEM_AP_BURST_WORDS];
        const bool aligned = ((uintptr_t)data & 3U) == 0U;
        for (; i < words;) {
            unsigned count = MIN(words - i, aligned ? burst_words : MIN(burst_words, MEM_AP_BURST_WORDS));
            const uint8_t *source = data + i * 4U;
            /* Stage unaligned USB payloads before the clock's IRQ guard. */
            if (!aligned) {
                probex_memcpy(staged, source, count * sizeof(uint32_t));
                source = (const uint8_t *)staged;
            }
            if (!dap_burst(count, source, NULL))
                return false;
            i += count;
        }
    }
    for (; i < words; ++i) {
        if (!dap_write(AP_DRW_W, probex_load_le32(data + i * 4U)))
            return false;
    }
    return true;
}

static bool s_mem_ap_open;
static bool s_window_active;
static bool s_mem_ap_write;
static uint32_t s_mem_ap_hz;
static uint8_t s_mem_ap;

bool arm_dap_read_batch_matches(uint32_t hz, uint8_t ap)
{
    return s_mem_ap_open && !s_window_active && !s_mem_ap_write && s_mem_ap_hz == hz && s_mem_ap == ap;
}

#if CONFIG_PROBEX_SWD_DEDIC_READ
/* Only the engine task owns this posted-read pipeline. */
static bool s_sample_dedic;
static void sample_release(void)
{
    if (s_sample_dedic) {
        probex_swd_sample_release();
        s_sample_dedic = false;
    }
}
#else
static inline void sample_release(void) {}
#endif

static bool close_swd_batch(void (*release)(void))
{
    sample_release();
    if (!s_mem_ap_open)
        return true;
    bool restored = true;
    if (s_saved_rp2350_csw) {
        uint32_t status;
        restored = dap_write(DP_SELECT_W, s_mem_ap_select) && dap_write(AP_CSW_W, s_saved_rp2350_csw) &&
                   dap_read_pair(DP_RDBUFF_R, DP_CTRL_STAT_R, &status) && !(status & DP_STICKY_ERRORS);
#if defined(ESP_PLATFORM)
        /* TCP disconnect can cancel dap_word even during cleanup. Keep the
         * AP and saved CSW until engine reset consumes the cancellation
         * and calls arm_dap_close_batch again, before admitting a client. */
        if (!restored && probex_transport_protocol_reset_pending())
            return false;
#endif
        s_saved_rp2350_csw = 0U;
    }
#if !defined(ESP_PLATFORM)
    const uint32_t irq = probex_pal_irq_lock();
#endif
    /* ESP owns the bus in the engine task; SDK release can block. */
    release();
    s_window_active = false;
    s_mem_ap_open = false;
#if !defined(ESP_PLATFORM)
    probex_pal_irq_unlock(irq);
#endif
    return restored;
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
void arm_dap_close_batch(void)
{
    close_swd_batch(probex_swd_stop);
}

void arm_dap_finish_batch(void)
{
    void (*finish)(void) = probex_board_info()->finish_swd_memory;
    close_swd_batch(finish ? finish : probex_swd_stop);
}

static probex_status_t swd_fault(void)
{
    return probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED : PROBER_STATUS_IO_FAULT;
}

static probex_status_t open_swd_ap(uint32_t hz, uint8_t ap, bool write, bool increment)
{
    if (!probex_board_swd_prepare_clock(hz))
        return PROBER_STATUS_UNAVAILABLE;
    s_mem_ap_open = !probex_transport_protocol_reset_pending() && probex_swd_start(hz);
    if (!s_mem_ap_open)
        return probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED : PROBER_STATUS_UNAVAILABLE;
    s_mem_ap = ap;
    s_mem_ap_hz = hz;
    s_mem_ap_write = write;
    const probex_status_t preparation = arm_dap_prepare_legacy_tar_high(false, ap);
    if (preparation != PROBER_STATUS_OK) {
        arm_dap_close_batch();
        return preparation;
    }
    if (!mem_ap_configure(ap, increment)) {
        arm_dap_close_batch();
        return swd_fault();
    }
    return PROBER_STATUS_OK;
}

static bool finish_swd_write(void)
{
    uint32_t status;
    return dap_word(DP_RDBUFF_R, &status) && dap_word(DP_CTRL_STAT_R, &status) &&
           !(status & DP_STICKY_ERRORS);
}

static bool select_window(uint32_t address, uint32_t select)
{
    return dap_write(AP_TAR_W, address) && finish_swd_write() &&
           dap_write(DP_SELECT_W, select | 0x10U);
}

static probex_status_t apv2_bank_failure(arm_dap_apv2_window_t *window)
{
    /* A CSW write with bank 1 still selected would write BD0. */
    window->restore = false;
    window->failed = true;
    return swd_fault();
}

probex_status_t arm_dap_core_begin(arm_dap_apv2_window_t *window, uint32_t hz, uint32_t base, uint32_t address)
{
    if (!window)
        return arm_dap_window_begin(hz, (uint8_t)base, address);
    if (window->jtag || window->overrun || !probex_board_info()->arm_core_banked_reads)
        return PROBER_STATUS_UNAVAILABLE;
    if (!select_window(address, base | 0xd00U))
        return apv2_bank_failure(window);
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_core_end(arm_dap_apv2_window_t *window, uint32_t base)
{
    if (!window)
        return arm_dap_window_end();
    if (window->failed || !dap_write(DP_SELECT_W, base | 0xd00U))
        return apv2_bank_failure(window);
    return PROBER_STATUS_OK;
}

/* BD0 and BD2 are consecutive posted reads. BD2 returns DHCSR, and
 * RDBUFF drains DCRDR. Only the caller can accept the data after checking
 * S_HALT and S_REGRDY. Polls omit the already completed BD1 write. */
probex_status_t arm_dap_core_read(arm_dap_apv2_window_t *window, const uint8_t *selector,
                                  uint32_t *dhcsr, uint32_t *data)
{
    if (!window && (!s_mem_ap_open || !s_window_active))
        return PROBER_STATUS_INVALID_STATE;
    if (!window && dap_sequences_ready()) {
        /* Preserve a port's fused transaction when it provides one. */
        if (dhcsr) {
            const probex_status_t status = arm_dap_window_read(0U, dhcsr, selector);
            if (status != PROBER_STATUS_OK)
                return status;
        }
        return arm_dap_window_read(8U, data, NULL);
    }
    uint32_t scratch = selector ? *selector : 0U;
    uint32_t status = 0U;
    if (probex_transport_protocol_reset_pending() ||
        (selector && !dap_word(AP_BD1_W, &scratch)) ||
        (dhcsr && !dap_word(AP_BD0_R, &scratch)) ||
        !dap_word(AP_BD2_R, dhcsr ? dhcsr : &scratch) ||
        !dap_word(DP_RDBUFF_R, data) || !dap_word(DP_CTRL_STAT_R, &status) ||
        (status & DP_STICKY_ERRORS) || probex_transport_protocol_reset_pending())
        return window ? apv2_bank_failure(window) : swd_fault();
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_window_begin(uint32_t hz, uint8_t ap, uint32_t base)
{
    if (arm_jtag_selected() || !arm_dap_read_batch_matches(hz, ap) ||
        (!probex_board_info()->arm_core_banked_reads && !dap_sequences_ready()))
        return PROBER_STATUS_UNAVAILABLE;
    if (base & 15U)
        return PROBER_STATUS_INVALID_ARGUMENT;
    /* BD0..3 address TAR[31:4] directly and never advance TAR. */
    if (!select_window(base, s_mem_ap_select)) {
        arm_dap_close_batch();
        return swd_fault();
    }
    s_window_active = true;
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_window_read(unsigned offset, uint32_t *value, const uint8_t *selector)
{
    if (!s_window_active)
        return PROBER_STATUS_INVALID_STATE;
    if (!value || offset > 12U || (offset & 3U) || (selector && offset != 0U))
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (!s_mem_ap_open || probex_transport_protocol_reset_pending())
        return swd_fault();

    /* BD1 writes DCRSR (REGWnR clear). The following ordered BD0
     * read drains the write before its own RDBUFF and CTRL/STAT.
     * A WAIT on BD0 must never repeat the selector write. */
    uint32_t status = 0U, result = 0U;
#ifdef PROBEX_SWD_WINDOW_30
    if (s_mem_ap_hz == 30000000U) {
        uint32_t scratch = selector ? *selector : 0U;
        if ((selector && !probex_swd_window_word(AP_BD1_W, &scratch)) ||
            !probex_swd_window_word((uint8_t)(offset | 3U), &scratch) ||
            !probex_swd_window_word(DP_RDBUFF_R, &result) ||
            !probex_swd_window_word(DP_CTRL_STAT_R, &status))
            return swd_fault();
    } else
#endif
    if (!dap_sequences_ready()) {
        if (!probex_board_info()->arm_core_banked_reads)
            return swd_fault();
        /* Scalar SWD has the same posted-read ordering as the fused sequence. */
        uint32_t discarded = 0U;
        if ((selector && !dap_write(AP_BD1_W, *selector)) ||
            !dap_word((uint8_t)(offset | 3U), &discarded) ||
            !dap_word(DP_RDBUFF_R, &result) || !dap_word(DP_CTRL_STAT_R, &status))
            return swd_fault();
    } else if (selector && probex_swd_transaction) {
        probex_swd_result_t poll;
        if (!probex_swd_transaction(PROBEX_SWD_REG_POLL, *selector, 1U, NULL, &poll))
            return swd_fault();
        result = poll.data[0];
        status = poll.status;
    } else if ((selector && !dap_write(AP_BD1_W, *selector)) || probex_transport_protocol_reset_pending() ||
               !probex_swd_mem_sequence((uint8_t)(offset | 3U), DP_CTRL_STAT_R, &result, &status)) {
        return swd_fault();
    }
    if ((status & DP_STICKY_ERRORS) || probex_transport_protocol_reset_pending())
        return swd_fault();
    *value = result;
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_window_end(void)
{
    if (!s_window_active)
        return PROBER_STATUS_INVALID_STATE;
    s_window_active = false;
    if (!s_mem_ap_open || (!probex_board_info()->arm_core_banked_reads && !dap_sequences_ready()) ||
        !dap_write(DP_SELECT_W, s_mem_ap_select)) {
        arm_dap_close_batch();
        return swd_fault();
    }
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_prepare_read_batch(uint32_t hz, uint8_t ap)
{
    if (arm_jtag_selected() || arm_dap_read_batch_matches(hz, ap))
        return PROBER_STATUS_OK;
    arm_dap_close_batch();
    return open_swd_ap(hz, ap, false, true);
}

#ifdef PROBEX_ENABLE_ARM_STRICT_DUMP
probex_status_t arm_dap_sample_regions_begin(uint32_t hz, uint8_t ap)
{
    arm_dap_close_batch();
    return open_swd_ap(hz, ap, false, true);
}

PROBER_DEBUG_RAMFUNC
probex_status_t arm_dap_sample_regions(const arm_dap_sample_window_t *windows, unsigned count,
                                      uint8_t *data)
{
    const unsigned burst = mem_ap_burst_words(s_mem_ap_hz);
    for (unsigned i = 0U; i < count; ++i) {
        const unsigned words = windows[i].words;
        if (!mem_ap_read_words(windows[i].address, words, data, burst, false))
            return swd_fault();
        data += words * 4U;
    }
    /* Each TAR change follows a drained AP read. Check sticky status for the
     * completed set before letting the USB side consume it. */
    uint32_t ctrl_stat;
    return dap_word(DP_CTRL_STAT_R, &ctrl_stat) && !(ctrl_stat & DP_STICKY_ERRORS)
        ? PROBER_STATUS_OK : swd_fault();
}
#endif

probex_status_t arm_dap_sample_begin(uint32_t hz, uint8_t ap, uint32_t address)
{
    arm_dap_close_batch();
    if (arm_jtag_selected())
        return arm_jtag_sample_begin(ap, address);
    const probex_status_t status = open_swd_ap(hz, ap, false, false);
    if (status != PROBER_STATUS_OK)
        return status;
    if (!dap_write(AP_TAR_W, address)) {
        arm_dap_close_batch();
        return swd_fault();
    }
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_sample_banked_begin(uint32_t hz, uint8_t ap, uint32_t address)
{
    const probex_status_t status = arm_dap_sample_begin(hz, ap, address & ~15U);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (!dap_write(DP_SELECT_W, s_mem_ap_select | 0x10U)) {
        arm_dap_close_batch();
        return swd_fault();
    }
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_sample_flush(uint8_t data[4])
{
    if (arm_jtag_selected())
        return arm_jtag_sample_flush(data);
    sample_release();
    uint32_t value, ctrl_stat;
    if (!dap_word(DP_RDBUFF_R, &value) ||
        !dap_word(DP_CTRL_STAT_R, &ctrl_stat) || (ctrl_stat & 0xb2U))
        return swd_fault();
    probex_store_le32(data, value);
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t arm_dap_sample_post(uint8_t *previous)
{
    if (arm_jtag_selected())
        return arm_jtag_sample_post(previous);
#if CONFIG_PROBEX_SWD_DEDIC_READ
    /* Switch only at the first DRW. A declined handoff keeps the whole
     * group on SPI2. Never replay a failed posted read. */
    if (!previous && s_mem_ap_hz == 20000000U && !s_sample_dedic)
        s_sample_dedic = probex_swd_sample_acquire();
    if (s_sample_dedic) {
        if (probex_swd_sample_post(previous))
            return PROBER_STATUS_OK;
        sample_release();
        return swd_fault();
    }
#endif
    uint32_t value;
    const bool ok = s_mem_ap_hz >= MEM_AP_FAST_SWD_MIN_HZ
        ? dap_burst(1U, NULL, (uint8_t *)&value)
        : dap_word(AP_DRW_R, &value);
    if (!ok)
        return swd_fault();
    if (previous)
        probex_store_le32(previous, value);
    return PROBER_STATUS_OK;
}

probex_status_t arm_dap_sample_end(uint8_t ap, bool park)
{
    if (arm_jtag_selected())
        return arm_jtag_sample_end(ap);
    sample_release();
    uint32_t value;
    /* Finish the posted CSW restore before releasing the SWD pins. */
    const bool restored = mem_ap_configure(ap, true) && dap_word(DP_RDBUFF_R, &value) &&
        dap_word(DP_CTRL_STAT_R, &value) && !(value & 0xb2U);
    if (restored && park)
        arm_dap_finish_batch();
    else
        arm_dap_close_batch();
    return restored ? PROBER_STATUS_OK : swd_fault();
}

PROBER_DEBUG_RAMFUNC
static __attribute__((optimize("Os")))
probex_status_t dap_memory(uint32_t hz, uint8_t ap, uint32_t address, unsigned words,
                                  const uint8_t *write_data, uint8_t *read_data, bool keep_open,
                                  bool rtt)
{
    if (arm_jtag_selected()) {
        if (!arm_jtag_active())
            return PROBER_STATUS_NOT_CONFIGURED;
        if (debug_transport_get_status().clock_hz != hz)
            return PROBER_STATUS_INVALID_ARGUMENT;
        return arm_jtag_memory(ap, address, words, write_data, read_data);
    }
    const bool write = write_data != NULL;
    /* RTT, banked core reads and ordered sequences drain posted accesses and check
     * CTRL/STAT before returning. Keep the same word-increment CSW
     * across direction changes inside an explicitly retained batch. */
    if (s_mem_ap_open && (s_window_active || s_mem_ap_hz != hz || s_mem_ap != ap ||
                         (!rtt && s_mem_ap_write != write && !(keep_open &&
                          (dap_sequences_ready() || probex_board_info()->arm_core_banked_reads)))))
        arm_dap_close_batch();
    if (!s_mem_ap_open) {
        const probex_status_t status = open_swd_ap(hz, ap, write, true);
        if (status != PROBER_STATUS_OK)
            return status;
    }

    s_mem_ap_write = write;
    const unsigned burst_words = mem_ap_burst_words(hz);
    const unsigned min_write = probex_board_info()->arm_mem_burst_all_rates ? 1U : 16U;
    bool success = true;
    unsigned offset = 0U;
    uint32_t ctrl_stat = 0U;
    /* The final status covers this whole request. Never fuse only the
     * first window of a crossing access or drain a completed write twice. */
    const bool checked = probex_swd_transaction && words && words <= PROBEX_SWD_TRANSACTION_WORDS &&
                         words <= (MEM_AP_TAR_WINDOW_BYTES - address % MEM_AP_TAR_WINDOW_BYTES) / 4U &&
                         dap_sequences_ready();
    const bool single_read = !write && words == 1U && dap_sequences_ready();
    if (checked) {
        probex_swd_result_t result;
        success = !probex_transport_protocol_reset_pending() &&
                  probex_swd_transaction(PROBEX_SWD_MEMORY, address, words, write_data, &result);
        if (success) {
            ctrl_stat = result.status;
            if (!write && !(ctrl_stat & DP_STICKY_ERRORS) && !probex_transport_protocol_reset_pending())
                probex_memcpy(read_data, result.data, words * 4U);
        }
    }
    for (; !checked && success && offset < words;) {
        unsigned window_words = (MEM_AP_TAR_WINDOW_BYTES - (address % MEM_AP_TAR_WINDOW_BYTES)) / 4U;
        unsigned count = words - offset < window_words ? words - offset : window_words;
        if (single_read) {
            uint32_t value;
            success = dap_write(AP_TAR_W, address) && !probex_transport_protocol_reset_pending() &&
                      probex_swd_mem_sequence(AP_DRW_R, DP_CTRL_STAT_R, &value, &ctrl_stat);
            if (success && !(ctrl_stat & DP_STICKY_ERRORS))
                probex_store_le32(read_data, value);
        } else if (write_data && count == 1U && dap_sequences_ready()) {
            uint32_t tar = address;
            uint32_t value = probex_load_le32(write_data + offset * 4U);
            success = !probex_transport_protocol_reset_pending() && probex_swd_mem_sequence(AP_TAR_W, AP_DRW_W, &tar, &value);
        } else if (write_data && count >= 2U && probex_swd_write_window && dap_sequences_ready()) {
            success = !probex_transport_protocol_reset_pending() &&
                      probex_swd_write_window(address, count, write_data + offset * 4U);
        } else if (write_data) {
            success = dap_write(AP_TAR_W, address) &&
                      mem_ap_write_words(count, write_data + offset * 4U, count >= min_write ? burst_words : 0U);
        } else {
#ifdef PROBEX_SWD_DIAGNOSTICS
            swd_diag_span(address);
#endif
            success = mem_ap_read_words(address, count, read_data + offset * 4U, burst_words, rtt);
        }
        offset += count;
        address += count * 4U;
    }
    /* TAR writes stay in order with DRW writes. Drain before the status
     * read, which can discard outstanding posted writes. */
    if (success && !checked && !single_read)
        success = write_data ? dap_read_pair(DP_RDBUFF_R, DP_CTRL_STAT_R, &ctrl_stat)
                             : dap_word(DP_CTRL_STAT_R, &ctrl_stat);
#ifdef PROBEX_SWD_DIAGNOSTICS
    if (success && (ctrl_stat & DP_STICKY_ERRORS))
        swd_diag_sticky(ctrl_stat);
#endif
    success = success && !(ctrl_stat & DP_STICKY_ERRORS);
    const bool cancelled = probex_transport_protocol_reset_pending();
    if (!keep_open || !success || cancelled)
        success = close_swd_batch(probex_swd_stop) && success;
    if (cancelled)
        return PROBER_STATUS_CANCELLED;
    return success ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
}

probex_status_t arm_dap_memory(uint32_t hz, uint8_t ap, uint32_t address, unsigned words,
                              const uint8_t *write_data, uint8_t *read_data, bool keep_open)
{
    return dap_memory(hz, ap, address, words, write_data, read_data, keep_open, false);
}

probex_status_t arm_dap_rtt_memory(uint32_t hz, uint8_t ap, uint32_t address, unsigned words,
                                  const uint8_t *write_data, uint8_t *read_data)
{
    return dap_memory(hz, ap, address, words, write_data, read_data, true, true);
}

static bool rtt_register(bool jtag, uint8_t request, uint32_t *value)
{
    return jtag ? arm_jtag_exchange(request, value) == ARM_JTAG_REPLY_OK : dap_word(request, value);
}

static bool rtt_read_csw(bool jtag, uint32_t *csw)
{
    *csw = 0U;
    return rtt_register(jtag, AP_CSW_R, csw) && (jtag || dap_word(DP_RDBUFF_R, csw));
}

static bool rtt_complete_write(bool jtag)
{
    uint32_t status;
    /* JTAG register accesses already drain and check AP status. */
    return jtag || (dap_word(DP_RDBUFF_R, &status) && dap_word(DP_CTRL_STAT_R, &status) &&
                    !(status & 0xb2U));
}

__attribute__((optimize("Os")))
probex_status_t arm_dap_rtt_write_edge(uint32_t address, const uint8_t *data, unsigned bytes)
{
    const bool jtag = arm_jtag_selected();
    uint32_t saved_csw;
    if (!rtt_read_csw(jtag, &saved_csw))
        return swd_fault();

    const uint32_t size_and_increment = 0x37U;
    const uint32_t byte_increment = 0x10U;
    uint32_t value = (saved_csw & ~size_and_increment) | byte_increment;
    probex_status_t status = PROBER_STATUS_IO_FAULT;
    if (rtt_register(jtag, AP_CSW_W, &value) && rtt_read_csw(jtag, &value)) {
        /* Word-only MEM-APs can read back a supported width instead. */
        if ((value & size_and_increment) != byte_increment) {
            status = PROBER_STATUS_UNAVAILABLE;
        } else {
            bool written = rtt_register(jtag, AP_TAR_W, &address);
            for (unsigned i = 0U; written && i < bytes; ++i) {
                /* Any selected DRW byte lane carries the same value. */
                value = (uint32_t)data[i] * 0x01010101U;
                written = rtt_register(jtag, AP_DRW_W, &value);
            }
            if (rtt_complete_write(jtag) && written)
                status = PROBER_STATUS_OK;
        }
    }
    const bool restored = rtt_register(jtag, AP_CSW_W, &saved_csw) && rtt_complete_write(jtag);
    if (jtag && !restored)
        arm_jtag_forget();
    if (!restored || probex_transport_protocol_reset_pending())
        return swd_fault();
    return status;
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_ARM */
