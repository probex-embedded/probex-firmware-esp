/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_arm.h"

#include <string.h>

#include "arm_dap.h"
#include "arm_jtag.h"
#include "board_hal.h"
#include "debug_transport.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"
#include "tunnel_riscv_debug.h"

enum {
    ARM_NATIVE_CAPS, ARM_NATIVE_SNAPSHOT, ARM_NATIVE_HALT, ARM_NATIVE_RESUME,
    ARM_NATIVE_STEP, ARM_NATIVE_WAIT, ARM_NATIVE_INVENTORY, ARM_NATIVE_INSTALL,
    ARM_NATIVE_REMOVE, ARM_NATIVE_RESULT, ARM_NATIVE_STEP_REGS,
    ARM_NATIVE_APV2, ARM_NATIVE_READ_REGS,
    ARM_NATIVE_FPB_FULL = 14, ARM_NATIVE_WAIT_EVENT,
    ARM_NATIVE_GROUP, ARM_NATIVE_DWT_RECEIPT, ARM_DWT_BYTES = 28U, ARM_FPB_FULL_DETAIL = 0xff00U,
    ARM_NATIVE_APV2_SIZE = 24U,
    ARM_NATIVE_REG_COUNT = 17U, ARM_NATIVE_REG_BYTES = ARM_NATIVE_REG_COUNT * 4U,
    ARM_NATIVE_HEADER_SIZE = 16U, ARM_NATIVE_RECEIPT_SIZE = 32U,
    ARM_NATIVE_MAX_WAIT_MS = 20U, ARM_NATIVE_CORE_LIMIT = 8U,
    ARM_NATIVE_SWD_INSPECT_CLOCKS = 8000U, ARM_NATIVE_JTAG_INSPECT_CLOCKS = 16000U,
    ARM_NATIVE_POINT_LIMIT = 16U,
    ARM_POINT_EXECUTE = 1U, ARM_POINT_READ = 2U, ARM_POINT_WRITE = 3U, ARM_POINT_ACCESS = 4U,
    ARM_FLAG_COMMAND_ATTEMPTED = 1U, ARM_FLAG_COMMAND_ACCEPTED = 2U,
    ARM_FLAG_CORE_VALID = 4U, ARM_FLAG_PC_VALID = 8U,
};

#define DHCSR               0xe000edf0U
#define DCRSR               0xe000edf4U
#define DCRDR               0xe000edf8U
#define DEMCR               0xe000edfcU
#define DFSR                0xe000ed30U
#define CPUID               0xe000ed00U
#define FP_CTRL             0xe0002000U
#define FP_COMP0            0xe0002008U
#define DWT_CTRL            0xe0001000U
#define DWT_COMP0           0xe0001020U
#define DBGKEY              0xa05f0000U
#define C_DEBUGEN           (1U << 0U)
#define C_HALT              (1U << 1U)
#define C_STEP              (1U << 2U)
#define C_MASKINTS          (1U << 3U)
#define S_REGRDY            (1U << 16U)
#define S_HALT              (1U << 17U)
#define S_LOCKUP            (1U << 19U)
#define S_RETIRE_ST         (1U << 24U)
#define S_RESET_ST          (1U << 25U)
#define TRCENA              (1U << 24U)
#define DFSR_CAUSES         0x1fU
#define FP_ENABLE           1U
#define FP_KEY              2U
/* ARMv6-M/ARMv7-M configuration, excluding read-only LNK1ENA and MATCHED. */
#define DWT_FUNCTION_WRITE  0x000ffdafU

typedef struct {
    uint64_t route;
    uint32_t cpuid;
    uint32_t stop_id;
    uint32_t dhcsr;
    uint32_t dfsr;
    uint32_t pc;
    bool pc_valid;
    bool scratch_dirty;
    bool point_dirty;
} arm_native_core_t;

typedef struct {
    uint32_t id;
    /* COMP, MASK, FUNCTION. Armv8-M has no MASK, so a linked pair
     * stores the limit COMP there. Its installed FUNCTION is always 7. */
    uint32_t before[3];
    uint32_t after[3];
    uint16_t limit_function;
    uint8_t core_index;
    bool borrowed_enable;
    bool linked;
    uint8_t kind;
    uint8_t slot;
    bool dirty;
} arm_native_point_t;

typedef struct {
    arm_dap_apv2_window_t window;
    uint64_t route;
    uint32_t hz;
    uint32_t deadline;
    arm_native_core_t *core;
    uint8_t ap;
    bool fpb_full;
    uint16_t observed_matches;
    uint8_t flags;
    uint8_t next_fpb;
    probex_status_t cleanup;
} arm_native_access_t;

static arm_native_core_t s_cores[ARM_NATIVE_CORE_LIMIT];
static arm_native_point_t s_points[ARM_NATIVE_POINT_LIMIT];
static uint32_t s_generation;
static uint32_t s_nonce;
static uint32_t s_stop_sequence;
static uint32_t s_token_watermark;
static struct {
    uint32_t token;
    uint64_t route;
    uint8_t length;
    uint8_t body[ARM_NATIVE_RECEIPT_SIZE + ARM_DWT_BYTES];
} s_last;

void tunnel_arm_native_forget(void)
{
    memset(s_cores, 0, sizeof(s_cores));
    memset(s_points, 0, sizeof(s_points));
    s_last.token = 0U;
}

void tunnel_arm_native_registers_changed(uint64_t route)
{
    for (unsigned i = 0U; i < ARM_NATIVE_CORE_LIMIT; ++i) {
        arm_native_core_t *const core = &s_cores[i];
        if (core->cpuid != 0U && core->route == route) {
            core->stop_id = 0U;
            core->pc_valid = false;
            return;
        }
    }
}

static probex_status_t finish(tunnel_reply_t *reply, probex_status_t status)
{
    reply->opcode = ARM_OP_NATIVE_DEBUG;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

static bool in_budget(const arm_native_access_t *access)
{
    return (int32_t)(probex_pal_cycles32_now() - access->deadline) < 0;
}

static probex_status_t word(arm_native_access_t *access, uint32_t address, uint32_t *value, bool write)
{
    if (probex_transport_protocol_reset_pending())
        return PROBER_STATUS_CANCELLED;
    if (!probex_board_voltage_matched_for_debug())
        return PROBER_STATUS_SAFETY_INTERLOCK;
    if (access->route & ARM_CORE_APV2_TAG)
        return arm_dap_apv2_word(&access->window, address, value, write);
    uint8_t data[4];
    if (write)
        probex_store_le32(data, *value);
    const probex_status_t status = arm_dap_memory(access->hz, access->ap, address, 1U,
                                                 write ? data : NULL, write ? NULL : data, true);
    if (!write && status == PROBER_STATUS_OK)
        *value = probex_load_le32(data);
    return status;
}

static probex_status_t read_word(arm_native_access_t *access, uint32_t address, uint32_t *value)
{
    return word(access, address, value, false);
}

static probex_status_t write_word(arm_native_access_t *access, uint32_t address, uint32_t value)
{
    return word(access, address, &value, true);
}

static probex_status_t checked_write(arm_native_access_t *access, uint32_t address, uint32_t value,
                                     uint32_t mask)
{
    probex_status_t status = write_word(access, address, value);
    uint32_t actual = 0U;
    if (status == PROBER_STATUS_OK)
        status = read_word(access, address, &actual);
    return status == PROBER_STATUS_OK && ((actual ^ value) & mask) != 0U ? PROBER_STATUS_UNAVAILABLE : status;
}

static void set_cleanup(arm_native_access_t *access, probex_status_t status)
{
    if (access->cleanup == PROBER_STATUS_OK)
        access->cleanup = status;
}

static uint32_t core_part(uint32_t cpuid)
{
    return (cpuid >> 4U) & 0xfffU;
}

typedef enum {
    DWT_ARCH_UNKNOWN, DWT_ARCH_V6M, DWT_ARCH_V7M, DWT_ARCH_V8M
} dwt_arch_t;

static bool star_mc1(uint32_t cpuid)
{
    return (cpuid >> 24U) == 0x63U && core_part(cpuid) == 0x132U;
}

static dwt_arch_t dwt_architecture(uint32_t cpuid)
{
    if (star_mc1(cpuid))
        return DWT_ARCH_V8M;
    switch (core_part(cpuid)) {
    case 0xc20U: case 0xc60U:
        return DWT_ARCH_V6M;
    case 0xc23U: case 0xc24U: case 0xc27U:
        return DWT_ARCH_V7M;
    case 0xd20U: case 0xd21U: case 0xd22U: case 0xd23U: case 0xd24U: case 0xd31U:
        return DWT_ARCH_V8M;
    default:
        return DWT_ARCH_UNKNOWN;
    }
}

static uint32_t dwt_function_mask(uint32_t cpuid)
{
    switch (dwt_architecture(cpuid)) {
    case DWT_ARCH_V6M: return 0xfU;
    case DWT_ARCH_V8M: return 0xc3fU; /* DATAVSIZE, ACTION, MATCH */
    default: return DWT_FUNCTION_WRITE;
    }
}

static probex_status_t select_core(arm_native_access_t *access)
{
    uint32_t cpuid = 0U;
    probex_status_t status = read_word(access, CPUID, &cpuid);
    if (status != PROBER_STATUS_OK)
        return status;
    const uint32_t part = core_part(cpuid);
    if (!star_mc1(cpuid) && ((cpuid >> 24U) != 0x41U || part < 0xc00U || part >= 0xe00U))
        return PROBER_STATUS_UNAVAILABLE;

    arm_native_core_t *unused = NULL;
    for (unsigned i = 0; i < ARM_NATIVE_CORE_LIMIT; ++i) {
        arm_native_core_t *const core = &s_cores[i];
        if (core->cpuid == 0U) {
            if (unused == NULL)
                unused = core;
        } else if (core->route == access->route) {
            if (core->cpuid != cpuid)
                return PROBER_STATUS_RESOURCE_CONFLICT;
            access->core = core;
            return PROBER_STATUS_OK;
        }
    }
    if (unused == NULL)
        return PROBER_STATUS_OVERFLOW;
    unused->cpuid = cpuid;
    unused->route = access->route;
    access->core = unused;
    return PROBER_STATUS_OK;
}

/* Only consume the register transfer scratch after DCRDR was saved.
 * The core is halted throughout this PC read. */
static probex_status_t capture_pc(arm_native_access_t *access)
{
    uint32_t saved = 0U;
    probex_status_t status = read_word(access, DCRDR, &saved);
    if (status != PROBER_STATUS_OK)
        return status;
    status = write_word(access, DCRSR, 15U);
    uint32_t dhcsr = 0U;
    if (status == PROBER_STATUS_OK) {
        do {
            status = read_word(access, DHCSR, &dhcsr);
        } while (status == PROBER_STATUS_OK && (dhcsr & (S_REGRDY | S_HALT)) == S_HALT &&
                 in_budget(access));
        if (status == PROBER_STATUS_OK && (dhcsr & (S_REGRDY | S_HALT)) != (S_REGRDY | S_HALT))
            status = PROBER_STATUS_TIMEOUT;
    }
    if (status == PROBER_STATUS_OK) {
        status = read_word(access, DCRDR, &access->core->pc);
        access->core->pc_valid = status == PROBER_STATUS_OK;
    }
    if ((dhcsr & (S_HALT | S_REGRDY)) != (S_HALT | S_REGRDY))
        set_cleanup(access, PROBER_STATUS_INVALID_STATE);
    else
        set_cleanup(access, write_word(access, DCRDR, saved));
    if (access->cleanup != PROBER_STATUS_OK)
        access->core->scratch_dirty = true;
    return status;
}

static probex_status_t observe(arm_native_access_t *access, uint32_t dhcsr, bool capture)
{
    arm_native_core_t *const core = access->core;
    if ((dhcsr & S_RESET_ST) != 0U) {
        core->stop_id = 0U;
        core->pc_valid = false;
        core->scratch_dirty = false;
        core->point_dirty = false;
        for (unsigned i = 0; i < ARM_NATIVE_POINT_LIMIT; ++i) {
            if (s_points[i].id != 0U && &s_cores[s_points[i].core_index] == core)
                s_points[i].id = 0U;
        }
    }
    core->dhcsr = dhcsr;
    if ((dhcsr & S_HALT) == 0U) {
        core->stop_id = 0U;
        core->pc_valid = false;
        core->dfsr = 0U;
    } else if (core->stop_id == 0U) {
        probex_status_t status = read_word(access, DFSR, &core->dfsr);
        if (status != PROBER_STATUS_OK)
            return status;
        if (++s_stop_sequence == 0U)
            ++s_stop_sequence;
        core->stop_id = s_stop_sequence;
    }
    access->flags |= ARM_FLAG_CORE_VALID;
    return capture && (dhcsr & (S_HALT | S_REGRDY)) == (S_HALT | S_REGRDY) && !core->pc_valid
        ? capture_pc(access) : PROBER_STATUS_OK;
}

static probex_status_t poll_core(arm_native_access_t *access, bool capture)
{
    uint32_t dhcsr = 0U;
    access->flags &= (uint8_t)~ARM_FLAG_CORE_VALID;
    const probex_status_t status = read_word(access, DHCSR, &dhcsr);
    return status == PROBER_STATUS_OK ? observe(access, dhcsr, capture) : status;
}

static probex_status_t arm_capture_stop(arm_native_access_t *access)
{
    const arm_native_core_t *const core = access->core;
    return (core->dhcsr & (S_HALT | S_REGRDY)) == (S_HALT | S_REGRDY) &&
        !core->pc_valid && !core->scratch_dirty
        ? capture_pc(access) : PROBER_STATUS_OK;
}

static probex_status_t control(arm_native_access_t *access, uint8_t action, uint32_t expected_stop, bool capture)
{
    arm_native_core_t *const core = access->core;
    const bool halted = (core->dhcsr & S_HALT) != 0U;
    if (core->scratch_dirty || core->point_dirty || (expected_stop != 0U && expected_stop != core->stop_id))
        return PROBER_STATUS_RESOURCE_CONFLICT;
    if (action == ARM_NATIVE_HALT && halted)
        return capture ? arm_capture_stop(access) : PROBER_STATUS_OK;
    if (action == ARM_NATIVE_RESUME && !halted && expected_stop == 0U)
        return PROBER_STATUS_OK;
    if (action != ARM_NATIVE_HALT && !halted)
        return PROBER_STATUS_INVALID_STATE;

    /* Archive and acknowledge the old stop before letting the target run.
     * A subsequent DFSR cause then belongs to a new debug entry. */
    if (halted && (core->dfsr & DFSR_CAUSES) != 0U) {
        const probex_status_t status = write_word(access, DFSR, core->dfsr & DFSR_CAUSES);
        if (status != PROBER_STATUS_OK)
            return status;
    }
    uint32_t command = DBGKEY | C_DEBUGEN | (core->dhcsr & C_MASKINTS);
    if (action == ARM_NATIVE_HALT)
        command |= C_HALT;
    if (action == ARM_NATIVE_STEP)
        command |= C_STEP;

    core->stop_id = 0U;
    core->pc_valid = false;
    access->flags &= (uint8_t)~ARM_FLAG_CORE_VALID;
    access->flags |= ARM_FLAG_COMMAND_ATTEMPTED;
    probex_status_t status = write_word(access, DHCSR, command);
    if (status != PROBER_STATUS_OK)
        return status;
    access->flags |= ARM_FLAG_COMMAND_ACCEPTED;

    bool saw_running = false;
    do {
        uint32_t raw = 0U;
        status = read_word(access, DHCSR, &raw);
        if (status != PROBER_STATUS_OK)
            return status;
        if ((raw & S_RESET_ST) != 0U) {
            status = observe(access, raw, capture);
            return status == PROBER_STATUS_OK ? PROBER_STATUS_INVALID_STATE : status;
        }
        if ((raw & C_DEBUGEN) == 0U)
            return PROBER_STATUS_UNAVAILABLE;
        if ((raw & S_HALT) == 0U) {
            saw_running = true;
            if (action == ARM_NATIVE_RESUME)
                return observe(access, raw, false);
        } else if (action == ARM_NATIVE_HALT || saw_running || (raw & S_RETIRE_ST) != 0U) {
            return observe(access, raw, capture);
        } else {
            uint32_t causes = 0U;
            status = read_word(access, DFSR, &causes);
            if (status != PROBER_STATUS_OK)
                return status;
            if ((causes & DFSR_CAUSES) != 0U)
                return observe(access, raw, capture);
        }
    } while (in_budget(access));
    return PROBER_STATUS_TIMEOUT;
}

/* DCRDR is shared scratch. Restore it only if the target is still
 * halted and the last register transfer completed. */
static probex_status_t capture_snapshot(arm_native_access_t *access, uint8_t *out)
{
    arm_native_core_t *const core = access->core;
    const uint32_t ready = S_HALT | S_REGRDY;
    uint32_t saved = 0U;
    probex_status_t status = read_word(access, DCRDR, &saved);
    if (status != PROBER_STATUS_OK)
        return status;
    if (!in_budget(access))
        return PROBER_STATUS_TIMEOUT;
    arm_dap_apv2_window_t *window = (access->route & ARM_CORE_APV2_TAG) ? &access->window : NULL;
    status = arm_dap_core_begin(window, access->hz, (uint32_t)access->route, DHCSR);
    if (status != PROBER_STATUS_OK && status != PROBER_STATUS_UNAVAILABLE)
        return status;
    const bool paired = status == PROBER_STATUS_OK;
    bool restore_safe = true;
    for (uint32_t reg = 0U; reg < ARM_NATIVE_REG_COUNT; ++reg) {
        if (!in_budget(access)) {
            status = PROBER_STATUS_TIMEOUT;
            break;
        }
        restore_safe = false;
        if (!paired) {
            status = write_word(access, DCRSR, reg);
            if (status != PROBER_STATUS_OK)
                break;
        }
        uint32_t dhcsr = 0U, value = 0U;
        const uint8_t index = (uint8_t)reg;
        const uint8_t *selector = &index;
        do {
            status = paired ? arm_dap_core_read(window, selector, &dhcsr, &value)
                            : read_word(access, DHCSR, &dhcsr);
            selector = NULL;
        } while (status == PROBER_STATUS_OK && (dhcsr & (ready | S_RESET_ST)) == S_HALT &&
                 in_budget(access));
        if (status != PROBER_STATUS_OK)
            break;
        if ((dhcsr & (S_RESET_ST | S_HALT)) != S_HALT) {
            access->flags &= (uint8_t)~ARM_FLAG_CORE_VALID;
            core->stop_id = 0U;
            status = PROBER_STATUS_INVALID_STATE;
            break;
        }
        if (!(dhcsr & S_REGRDY)) {
            status = PROBER_STATUS_TIMEOUT;
            break;
        }
        restore_safe = true;
        if (!paired) {
            status = read_word(access, DCRDR, &value);
            if (status != PROBER_STATUS_OK)
                break;
        }
        probex_store_le32(out + 4U * reg, value);
    }
    if (paired)
        set_cleanup(access, arm_dap_core_end(window, (uint32_t)access->route));
    if (access->cleanup == PROBER_STATUS_OK)
        set_cleanup(access, restore_safe ? write_word(access, DCRDR, saved) : PROBER_STATUS_INVALID_STATE);
    if (access->cleanup != PROBER_STATUS_OK)
        core->scratch_dirty = true;
    if (status == PROBER_STATUS_OK && access->cleanup == PROBER_STATUS_OK) {
        core->pc = probex_load_le32(out + 15U * 4U);
        core->pc_valid = true;
    }
    return status;
}

/* Armv8-M DHCSR.S_SDE (bit 20) reports Secure invasive debug enable.
 * It is independent of S_HALT and C_STEP. Normalize the completed step
 * in either security state, retaining the original reset, sleep, lockup
 * and restart checks. Match Insight completed_step_control(). */
static bool completed_step_needs_halt(uint32_t dhcsr)
{
    const uint32_t secure_debug = 1U << 20U;
    const uint32_t checked = (0x027f0000U & ~secure_debug) | C_DEBUGEN | C_STEP;
    const uint32_t completed = S_HALT | S_REGRDY | C_DEBUGEN | C_STEP;
    return (dhcsr & checked) == completed;
}

/* Action 10 owns all extra work. Legacy STEP and PC-only receipts do
 * not depend on the snapshot budget or register cleanup policy. */
static probex_status_t step_registers(arm_native_access_t *access, uint32_t expected_stop, uint8_t *out)
{
    probex_status_t status = control(access, ARM_NATIVE_STEP, expected_stop, false);
    if (status != PROBER_STATUS_OK)
        return status;

    arm_native_core_t *const core = access->core;
    const uint32_t ready = S_HALT | S_REGRDY;
    const uint32_t stop = core->stop_id;
    if ((core->dhcsr & (ready | S_RESET_ST)) != ready || stop == 0U)
        return PROBER_STATUS_INVALID_STATE;
    /* Match the host's completed-step normalization, preserving C_MASKINTS. */
    if (completed_step_needs_halt(core->dhcsr)) {
        const uint32_t bits = C_DEBUGEN | C_HALT | (core->dhcsr & C_MASKINTS);
        status = write_word(access, DHCSR, DBGKEY | bits);
        if (status == PROBER_STATUS_OK)
            status = poll_core(access, false);
        if (status != PROBER_STATUS_OK)
            return status;
        if (core->stop_id != stop || (core->dhcsr & 0x0203000fU) != (ready | bits))
            return PROBER_STATUS_INVALID_STATE;
    }

    return out ? capture_snapshot(access, out) : PROBER_STATUS_OK;
}

static unsigned fp_code_count(uint32_t fp_ctrl)
{
    return ((fp_ctrl >> 4U) & 0xfU) | ((fp_ctrl >> 8U) & 0x70U);
}

static unsigned fp_literal_count(uint32_t fp_ctrl)
{
    return (fp_ctrl >> 8U) & 0xfU;
}

static uint32_t point_reg(const arm_native_point_t *point, unsigned reg)
{
    return point->kind == ARM_POINT_EXECUTE ? FP_COMP0 + 4U * point->slot :
        DWT_COMP0 + 16U * point->slot + 4U * reg;
}

enum { DWT_NONE, DWT_ADDRESS, DWT_LIMIT };

static probex_status_t read_function(arm_native_access_t *access, const arm_native_point_t *point,
                                     uint32_t *function)
{
    probex_status_t status = read_word(access, point_reg(point, 2U), function);
    if (status != PROBER_STATUS_OK)
        return status;
    /* MATCHED clears on read and is UNKNOWN on limit comparators. */
    const unsigned match = *function & 15U;
    const bool v8 = dwt_architecture(access->core->cpuid) == DWT_ARCH_V8M;
    if ((*function & (1U << 24U)) && match != 0U &&
        (!v8 || (match != 3U && match != 7U)))
        access->observed_matches |= 1U << point->slot;
    return PROBER_STATUS_OK;
}

static probex_status_t read_point(arm_native_access_t *access, const arm_native_point_t *point,
                                  uint32_t values[3])
{
    probex_status_t status = read_word(access, point_reg(point, 0U), &values[0]);
    if (point->kind != ARM_POINT_EXECUTE && status == PROBER_STATUS_OK) {
        if (dwt_architecture(access->core->cpuid) != DWT_ARCH_V8M)
            status = read_word(access, point_reg(point, 1U), &values[1]);
        if (status == PROBER_STATUS_OK)
            status = read_function(access, point, &values[2]);
        values[2] &= dwt_function_mask(access->core->cpuid);
    }
    return status;
}

static probex_status_t write_point(arm_native_access_t *access, const arm_native_point_t *point,
                                   const uint32_t values[3])
{
    if (point->kind == ARM_POINT_EXECUTE)
        return checked_write(access, point_reg(point, 0U), values[0], UINT32_MAX);
    const uint32_t function_mask = dwt_function_mask(access->core->cpuid);
    probex_status_t status = checked_write(access, point_reg(point, 2U), 0U, function_mask);
    if (status == PROBER_STATUS_OK)
        status = checked_write(access, point_reg(point, 0U), values[0], UINT32_MAX);
    if (status == PROBER_STATUS_OK && dwt_architecture(access->core->cpuid) != DWT_ARCH_V8M)
        status = checked_write(access, point_reg(point, 1U), values[1], 0x1fU);
    if (status == PROBER_STATUS_OK && values[2] != 0U)
        status = checked_write(access, point_reg(point, 2U), values[2], function_mask);
    return status;
}

static arm_native_point_t limit_slot(const arm_native_point_t *point)
{
    return (arm_native_point_t){.kind = point->kind, .slot = point->slot + 1U};
}

static probex_status_t restore_slots(arm_native_access_t *access, const arm_native_point_t *point)
{
    /* Unlink first. Attempt both restorations even after a bus error. */
    probex_status_t status = PROBER_STATUS_OK;
    if (point->linked) {
        const arm_native_point_t limit = limit_slot(point);
        status = write_point(access, &limit, (uint32_t[]){point->before[1], 0U, point->limit_function});
    }
    const probex_status_t lower = write_point(access, point, point->before);
    return status == PROBER_STATUS_OK ? lower : status;
}

static bool point_slot_owned(const arm_native_point_t *candidate)
{
    for (unsigned i = 0U; i < ARM_NATIVE_POINT_LIMIT; ++i) {
        const arm_native_point_t *const point = &s_points[i];
        if (point != candidate && point->id != 0U && point->core_index == candidate->core_index &&
            (point->slot == candidate->slot || (point->linked && point->slot + 1U == candidate->slot)) &&
            (point->kind == ARM_POINT_EXECUTE) == (candidate->kind == ARM_POINT_EXECUTE))
            return true;
    }
    return false;
}

static probex_status_t install_point(arm_native_access_t *access, arm_native_point_t *point,
                                     uint32_t address, uint16_t size)
{
    const bool fpb = point->kind == ARM_POINT_EXECUTE;
    const uint32_t shared_address = fpb ? FP_CTRL : DEMCR;
    const uint32_t shared_bit = fpb ? FP_ENABLE : TRCENA;
    uint32_t shared = 0U;
    probex_status_t status = read_word(access, shared_address, &shared);
    if (status != PROBER_STATUS_OK)
        return status;

    /* ARMv6-M calls the same bit DWTENA. DWT reads with it clear are not
     * reliable, even on cores where the comparator writes are visible. */
    const bool borrow = (shared & shared_bit) == 0U;
    if (borrow && !fpb) {
        point->borrowed_enable = true;
        status = checked_write(access, DEMCR, shared | shared_bit, shared_bit);
    }
    uint32_t config = shared;
    if (!fpb && status == PROBER_STATUS_OK)
        status = read_word(access, DWT_CTRL, &config);
    const unsigned revision = config >> 28U;
    const unsigned count = fpb ? fp_code_count(config) : revision;
    if (count == 0U || (fpb && revision > 1U))
        status = status == PROBER_STATUS_OK ? PROBER_STATUS_UNAVAILABLE : status;

    if (fpb) {
        if (revision == 0U && address >= 0x20000000U)
            return PROBER_STATUS_UNAVAILABLE;
        point->after[0] = revision != 0U ? address | 1U :
            (address & ~3U) | ((address & 2U) != 0U ? 2UL << 30U : 1UL << 30U) | 1U;
    } else {
        point->after[0] = address;
        if (size > 4U && dwt_architecture(access->core->cpuid) == DWT_ARCH_V8M) {
            point->linked = true;
            point->after[1] = address + (size - 1U);
            size = 1U;
        }
        for (; size > 1U; size >>= 1U)
            ++point->after[1];
        if (dwt_architecture(access->core->cpuid) == DWT_ARCH_V8M) {
            const unsigned match = point->kind == ARM_POINT_READ ? 6U :
                                   point->kind == ARM_POINT_WRITE ? 5U : 4U;
            const unsigned width = point->linked ? 0U : point->after[1];
            point->after[2] = (width << 10U) | 0x10U | match;
            if (!point->linked)
                point->after[1] = 0U;
        } else {
            point->after[2] = point->kind + 3U;
        }
    }

    int free_slot = -1;
    bool previous_free = false;
    const bool v8 = !fpb && dwt_architecture(access->core->cpuid) == DWT_ARCH_V8M;
    const unsigned inspect = count + (fpb && borrow ? fp_literal_count(config) : 0U);
    for (unsigned i = fpb && !borrow ? access->next_fpb : 0U; i < inspect && status == PROBER_STATUS_OK; ++i) {
        if (!in_budget(access)) {
            status = PROBER_STATUS_TIMEOUT;
            break;
        }
        point->slot = (uint8_t)i;
        uint32_t current[3] = {0U};
        unsigned capability = DWT_ADDRESS;
        /* Owned slots are known without reading clear-on-read MATCHED.
         * Owned chains never link back into a free preceding comparator. */
        if (!fpb && point_slot_owned(point)) {
            if (free_slot >= 0 && !borrow)
                break;
            previous_free = false;
            continue;
        }
        if (v8) {
            /* Only FUNCTION is needed to find candidates. Delay committing to
             * a slot until the following comparator cannot link back to it. */
            status = read_function(access, point, &current[2]);
            if (status != PROBER_STATUS_OK)
                break;
            const unsigned id = current[2] >> 27U;
            capability = id >= 24U && (id & 1U) == 0U ? DWT_LIMIT :
                         id >= 8U && id <= 11U ? DWT_ADDRESS : DWT_NONE;
            current[2] &= dwt_function_mask(access->core->cpuid);
            const unsigned match = current[2] & 15U;
            if (free_slot >= 0 && i == (unsigned)free_slot + (point->linked ? 2U : 1U) &&
                (match == 3U || match == 7U || match == 11U))
                free_slot = -1;
        } else {
            status = read_point(access, point, current);
        }
        if (status != PROBER_STATUS_OK)
            break;
        const bool active = fpb ? (current[0] & 1U) != 0U : (current[2] & 0xfU) != 0U;
        if (active && borrow) {
            status = PROBER_STATUS_RESOURCE_CONFLICT;
            break;
        }
        if (free_slot >= 0) {
            if (!borrow)
                break;
            continue; /* Still check for external users when borrowing TRCENA. */
        }
        const bool available = capability != DWT_NONE && i < count && !active && !point_slot_owned(point);
        if (available && point->linked && previous_free && capability == DWT_LIMIT) {
            free_slot = (int)i - 1;
            point->limit_function = (uint16_t)current[2];
        } else if (available) {
            memcpy(point->before, current, sizeof(current));
            if (!point->linked)
                free_slot = (int)i;
        }
        previous_free = available;
        if (free_slot >= 0 && !borrow && !v8)
            break;
    }
    if (v8 && free_slot >= 0 && status == PROBER_STATUS_OK) {
        point->slot = (uint8_t)free_slot;
        status = read_word(access, point_reg(point, 0U), &point->before[0]);
        if (status == PROBER_STATUS_OK && point->linked) {
            const arm_native_point_t limit = limit_slot(point);
            status = read_word(access, point_reg(&limit, 0U), &point->before[1]);
        }
    }
    if (status != PROBER_STATUS_OK || free_slot < 0) {
        /* Only a completed scan with no write permits automatic fallback. */
        access->fpb_full = fpb && status == PROBER_STATUS_OK && free_slot < 0;
        if (borrow && !fpb) {
            set_cleanup(access, checked_write(access, DEMCR, shared, TRCENA));
            if (access->cleanup != PROBER_STATUS_OK)
                access->core->scratch_dirty = true;
        }
        return status == PROBER_STATUS_OK ? PROBER_STATUS_RESOURCE_CONFLICT : status;
    }
    point->slot = (uint8_t)free_slot;
    if (borrow && fpb)
        status = checked_write(access, FP_CTRL, FP_KEY | FP_ENABLE, FP_ENABLE);
    if (status == PROBER_STATUS_OK)
        status = write_point(access, point, point->after);
    if (status == PROBER_STATUS_OK && point->linked) {
        const arm_native_point_t limit = limit_slot(point);
        status = write_point(access, &limit, (uint32_t[]){point->after[1], 0U, 7U});
    }
    if (status != PROBER_STATUS_OK) {
        set_cleanup(access, restore_slots(access, point));
        if (borrow && access->cleanup == PROBER_STATUS_OK)
            set_cleanup(access, checked_write(access, shared_address, fpb ? FP_KEY : shared, shared_bit));
        point->dirty = access->cleanup != PROBER_STATUS_OK;
    }
    /* Zero denotes no borrowed bit. Ownership transfers on removal. */
    point->borrowed_enable = borrow;
    return status;
}

static probex_status_t release_point_enable(arm_native_access_t *access, arm_native_point_t *point)
{
    if (!point->borrowed_enable)
        return PROBER_STATUS_OK;
    const bool fpb = point->kind == ARM_POINT_EXECUTE;
    for (unsigned i = 0U; i < ARM_NATIVE_POINT_LIMIT; ++i) {
        arm_native_point_t *const other = &s_points[i];
        if (other != point && other->id != 0U && other->core_index == point->core_index &&
            (other->kind == ARM_POINT_EXECUTE) == fpb) {
            other->borrowed_enable = true;
            return PROBER_STATUS_OK;
        }
    }

    uint32_t config = 0U;
    probex_status_t status = read_word(access, fpb ? FP_CTRL : DWT_CTRL, &config);
    if (status != PROBER_STATUS_OK)
        return status;
    const unsigned count = fpb ? fp_code_count(config) + fp_literal_count(config) : config >> 28U;
    arm_native_point_t probe = *point;
    for (unsigned slot = 0U; slot < count; ++slot) {
        if (!in_budget(access))
            return PROBER_STATUS_TIMEOUT;
        probe.slot = (uint8_t)slot;
        if (!fpb && (slot == point->slot || (point->linked && slot == point->slot + 1U)))
            continue; /* Already verified disabled by restore_slots. */
        uint32_t current = 0U;
        status = fpb ? read_word(access, point_reg(&probe, 0U), &current)
                     : read_function(access, &probe, &current);
        if (status != PROBER_STATUS_OK)
            return status;
        if ((current & (fpb ? 1U : 0xfU)) != 0U)
            return PROBER_STATUS_OK; /* Another user now needs the block. */
    }
    uint32_t demcr = 0U;
    if (fpb)
        return checked_write(access, FP_CTRL, FP_KEY, FP_ENABLE);
    status = read_word(access, DEMCR, &demcr);
    return status == PROBER_STATUS_OK ? checked_write(access, DEMCR, demcr & ~TRCENA, TRCENA) : status;
}

static probex_status_t verify_slot(arm_native_access_t *access, const arm_native_point_t *slot,
                                   const uint32_t before[3], const uint32_t after[3], bool dirty)
{
    uint32_t current[3] = {0U};
    probex_status_t status = read_point(access, slot, current);
    if (status != PROBER_STATUS_OK)
        return status;
    for (unsigned i = 0U; i < 3U; ++i) {
        if (slot->linked && i == 1U)
            continue; /* The limit comparator is verified separately. */
        const bool matches = current[i] == after[i] ||
            (dirty && (current[i] == before[i] || (i == 2U && current[i] == 0U)));
        if (!matches)
            return PROBER_STATUS_RESOURCE_CONFLICT;
    }
    return PROBER_STATUS_OK;
}

static probex_status_t remove_point(arm_native_access_t *access, arm_native_point_t *point)
{
    probex_status_t status = verify_slot(access, point, point->before, point->after, point->dirty);
    if (status == PROBER_STATUS_OK && point->linked) {
        const arm_native_point_t limit = limit_slot(point);
        status = verify_slot(access, &limit,
                             (uint32_t[]){point->before[1], 0U, point->limit_function},
                             (uint32_t[]){point->after[1], 0U, 7U}, point->dirty);
    }
    if (status != PROBER_STATUS_OK)
        return status;
    status = restore_slots(access, point);
    if (status == PROBER_STATUS_OK)
        status = release_point_enable(access, point);
    point->dirty = status != PROBER_STATUS_OK;
    return status;
}

static probex_status_t handle_point(arm_native_access_t *access, uint8_t action, uint32_t id,
                                    uint32_t argument, uint8_t kind, uint16_t size, uint32_t *detail)
{
    arm_native_core_t *const core = access->core;
    access->observed_matches = 0U;
    access->fpb_full = false;
    const dwt_arch_t arch = dwt_architecture(core->cpuid);
    if (action == ARM_NATIVE_INSTALL && kind != ARM_POINT_EXECUTE &&
        arch == DWT_ARCH_UNKNOWN)
        return PROBER_STATUS_UNAVAILABLE;
    arm_native_point_t *point = NULL;
    for (unsigned i = 0U; i < ARM_NATIVE_POINT_LIMIT; ++i) {
        arm_native_point_t *const entry = &s_points[i];
        if (action == ARM_NATIVE_REMOVE && entry->id == argument && &s_cores[entry->core_index] == core) {
            point = entry;
            break;
        }
        if (action == ARM_NATIVE_INSTALL && point == NULL && entry->id == 0U)
            point = entry;
    }
    if (point == NULL)
        return action == ARM_NATIVE_INSTALL ? PROBER_STATUS_OVERFLOW : PROBER_STATUS_UNAVAILABLE;
    if ((core->scratch_dirty || core->point_dirty) &&
        (action == ARM_NATIVE_INSTALL || (core->dhcsr & S_HALT) == 0U))
        return PROBER_STATUS_RESOURCE_CONFLICT;

    const bool was_running = (core->dhcsr & S_HALT) == 0U;
    if (was_running) {
        const probex_status_t halt = control(access, ARM_NATIVE_HALT, 0U, false);
        if (halt != PROBER_STATUS_OK || access->cleanup != PROBER_STATUS_OK)
            return halt;
        /* A simultaneous breakpoint or watchpoint belongs to the caller.
         * Leave that new stop alone. */
        if ((core->dfsr & DFSR_CAUSES) != 1U)
            return PROBER_STATUS_RESOURCE_CONFLICT;
    }

    probex_status_t status;
    if (action == ARM_NATIVE_INSTALL) {
        *point = (arm_native_point_t){.id = id, .core_index = (uint8_t)(core - s_cores), .kind = kind};
        status = install_point(access, point, argument, size);
        if (status != PROBER_STATUS_OK && !point->dirty)
            point->id = 0U;
    } else {
        status = remove_point(access, point);
        if (status == PROBER_STATUS_OK)
            point->id = 0U;
        else if (point->dirty)
            set_cleanup(access, status);
    }
    if (status == PROBER_STATUS_OK || point->dirty)
        *detail = (uint32_t)point->kind | ((uint32_t)point->slot << 8U);
    if (access->fpb_full && !point->dirty)
        *detail = ARM_FPB_FULL_DETAIL; /* no kind, no handle, no slot */
    *detail |= (uint32_t)access->observed_matches << 16U;
    if (point->dirty)
        core->point_dirty = true;
    if (action == ARM_NATIVE_REMOVE && status == PROBER_STATUS_OK && core->point_dirty) {
        core->point_dirty = false;
        for (unsigned i = 0U; i < ARM_NATIVE_POINT_LIMIT; ++i)
            core->point_dirty |= s_points[i].id != 0U && &s_cores[s_points[i].core_index] == core && s_points[i].dirty;
    }
    if (was_running && access->cleanup == PROBER_STATUS_OK && !core->point_dirty)
        set_cleanup(access, control(access, ARM_NATIVE_RESUME, core->stop_id, false));
    return status;
}

static probex_status_t inventory(arm_native_access_t *access, uint32_t *detail)
{
    uint32_t fp_ctrl = 0U;
    uint32_t dwt = 0U;
    uint32_t demcr = 0U;
    probex_status_t status = read_word(access, FP_CTRL, &fp_ctrl);
    const bool dwt_supported = dwt_architecture(access->core->cpuid) != DWT_ARCH_UNKNOWN;
    if (status == PROBER_STATUS_OK && dwt_supported) {
        status = read_word(access, DEMCR, &demcr);
        if (status == PROBER_STATUS_OK && (demcr & TRCENA) != 0U)
            status = read_word(access, DWT_CTRL, &dwt);
    }
    *detail = fp_code_count(fp_ctrl) | ((fp_ctrl >> 28U) << 8U) | ((dwt >> 28U) << 16U) |
        ((dwt_supported && (demcr & TRCENA) == 0U) ? 1UL << 24U : 0U);
    return status;
}

static probex_status_t install_group(arm_native_access_t *a, uint32_t token,
                                     const uint8_t *pcs, unsigned count, uint32_t *installed)
{
    if ((a->core->dhcsr & (S_HALT | S_RESET_ST | S_LOCKUP)) != S_HALT)
        return PROBER_STATUS_INVALID_STATE;
    for (unsigned i = 0; i < count; ++i) {
        uint32_t detail = 0;
        const uint32_t pc = probex_load_le32(pcs + 4U * i);
        const probex_status_t status = handle_point(a, ARM_NATIVE_INSTALL, token + i, pc,
                                                     ARM_POINT_EXECUTE, 2U, &detail);
        if (status == PROBER_STATUS_RESOURCE_CONFLICT && detail == ARM_FPB_FULL_DETAIL &&
            a->cleanup == PROBER_STATUS_OK)
            break;
        if (status != PROBER_STATUS_OK || a->cleanup != PROBER_STATUS_OK) {
            /* Include an incompletely installed slot in rollback. */
            if ((detail & 255U) == ARM_POINT_EXECUTE)
                ++*installed;
            while (*installed) {
                const uint32_t id = token + *installed - 1U;
                const probex_status_t undo = handle_point(a, ARM_NATIVE_REMOVE, 0, id, 0, 0, &detail);
                if (undo != PROBER_STATUS_OK) {
                    set_cleanup(a, undo);
                    break;
                }
                --*installed;
            }
            return status;
        }
        /* Only within this halted group: lower slots were already occupied. */
        a->next_fpb = (uint8_t)((detail >> 8U) + 1U);
        ++*installed;
    }
    return PROBER_STATUS_OK;
}

static bool valid_request(uint8_t action, uint16_t option, uint32_t token, uint32_t argument,
                          const tunnel_frame_t *request)
{
    const uint16_t length = request->body_length;
    const bool apv2 = request->body[0] == ARM_NATIVE_APV2;
    const unsigned header = apv2 ? ARM_NATIVE_APV2_SIZE : ARM_NATIVE_HEADER_SIZE;
    if (length < header)
        return false;
    if (apv2) {
        const uint64_t base = probex_load_le64(request->body + ARM_NATIVE_HEADER_SIZE);
        if ((base & 0xfffU) || (base >> 52U))
            return false;
    }
    if (action == ARM_NATIVE_GROUP) {
        if (option || !token)
            return false;
        if (!argument || argument > ARM_NATIVE_POINT_LIMIT || token > UINT32_MAX - (argument - 1U)
            || length != header + 4U * argument)
            return false;
        for (unsigned i = 0; i < argument; ++i)
            if (probex_load_le32(request->body + header + 4U * i) & 1U)
                return false;
        return true;
    }
    if (length != header + (action == ARM_NATIVE_INSTALL ? 4U : 0U))
        return false;
    if (apv2 && action == ARM_NATIVE_READ_REGS)
        return !option && !token && !argument;
    if (action == ARM_NATIVE_INSTALL) {
        const uint8_t *point = request->body + header;
        const uint8_t kind = point[0];
        const uint16_t size = probex_load_le16(point + 2U);
        return token != 0U && option == 0U &&
            (point[1] == 0U || (point[1] == 1U && kind != ARM_POINT_EXECUTE)) &&
            kind >= ARM_POINT_EXECUTE && kind <= ARM_POINT_ACCESS &&
            (kind == ARM_POINT_EXECUTE ? size == 2U && (argument & 1U) == 0U :
             size != 0U && (size & (size - 1U)) == 0U && (argument & (size - 1U)) == 0U);
    }
    switch (action) {
    case ARM_NATIVE_SNAPSHOT:
    case ARM_NATIVE_INVENTORY:
        return token == 0U && option == 0U && argument == 0U;
    case ARM_NATIVE_HALT:
        return token != 0U && option <= ARM_NATIVE_MAX_WAIT_MS && argument == 0U;
    case ARM_NATIVE_STEP_REGS:
    case ARM_NATIVE_STEP:
    case ARM_NATIVE_RESUME:
        return token != 0U && option <= ARM_NATIVE_MAX_WAIT_MS;
    case ARM_NATIVE_WAIT:
        return token == 0U && option != 0U && option <= ARM_NATIVE_MAX_WAIT_MS;
    case ARM_NATIVE_REMOVE:
        return token != 0U && option == 0U && argument != 0U;
    case ARM_NATIVE_RESULT:
        return token != 0U && option == 0U && argument == 0U;
    default:
        return false;
    }
}

static uint32_t native_budget_ms(uint8_t action, uint16_t option, uint32_t hz, bool jtag)
{
    if (action != ARM_NATIVE_INSTALL && action != ARM_NATIVE_REMOVE)
        return option != 0U ? option : ARM_NATIVE_MAX_WAIT_MS;

    /* Borrowing or releasing a shared enable can scan the entire bank.
     * JTAG-DP also needs TAP transitions and posted transfer scans. */
    const uint32_t clocks = jtag ? ARM_NATIVE_JTAG_INSPECT_CLOCKS : ARM_NATIVE_SWD_INSPECT_CLOCKS;
    const uint32_t inspect_ms = (clocks * 1000U + hz - 1U) / hz;
    return inspect_ms > ARM_NATIVE_MAX_WAIT_MS ? inspect_ms : ARM_NATIVE_MAX_WAIT_MS;
}

#ifdef PROBEX_ENGINE_OVERLAY
PROBER_DEBUG_RAMFUNC
#endif
uint32_t tunnel_arm_native_actions(void)
{
    /* Memory transfers are negotiated through DFP block_flags. */
    return ((1UL << (ARM_NATIVE_READ_REGS + 1U)) - 2U) |
        (1UL << ARM_NATIVE_FPB_FULL) | (1UL << ARM_NATIVE_WAIT_EVENT) | (1UL << ARM_NATIVE_GROUP) |
        (1UL << ARM_NATIVE_DWT_RECEIPT);
}

probex_status_t tunnel_arm_native_handle(const probex_session_t *session,
                                         const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    finish(reply, PROBER_STATUS_OK);
    if (request->body_length == 1U && request->body[0] == ARM_NATIVE_CAPS) {
        if (tunnel_response_limit(session) < 8U)
            return finish(reply, PROBER_STATUS_OVERFLOW);
        reply->body[0] = 1U;
        reply->body[1] = ARM_NATIVE_CORE_LIMIT;
        reply->body[2] = ARM_NATIVE_POINT_LIMIT;
        reply->body[3] = ARM_NATIVE_MAX_WAIT_MS;
        probex_store_le32(reply->body + 4U, tunnel_arm_native_actions());
        reply->body_length = 8U;
        return PROBER_STATUS_OK;
    }
    if (request->body_length < ARM_NATIVE_HEADER_SIZE)
        return finish(reply, PROBER_STATUS_LENGTH_MISMATCH);
    const uint8_t *const body = request->body;
    const bool apv2 = body[0] == ARM_NATIVE_APV2;
    const uint8_t action = apv2 ? body[1] : body[0];
    const uint8_t ap = apv2 ? 0U : body[1];
    const uint16_t option = probex_load_le16(body + 2U);
    const uint32_t hz = probex_load_le32(body + 4U);
    const uint32_t token = probex_load_le32(body + 8U);
    const uint32_t argument = probex_load_le32(body + 12U);
    if (!valid_request(action, option, token, argument, request))
        return finish(reply, PROBER_STATUS_INVALID_ARGUMENT);
    const uint64_t route = apv2 ? ARM_CORE_APV2_TAG | probex_load_le64(body + ARM_NATIVE_HEADER_SIZE) : ap;
    const bool snapshot = action == ARM_NATIVE_STEP_REGS || action == ARM_NATIVE_READ_REGS;
    const bool extended = action == ARM_NATIVE_INSTALL &&
        body[(apv2 ? ARM_NATIVE_APV2_SIZE : ARM_NATIVE_HEADER_SIZE) + 1U] == 1U;
    if (tunnel_response_limit(session) < ARM_NATIVE_RECEIPT_SIZE +
        (snapshot ? ARM_NATIVE_REG_BYTES : extended ? ARM_DWT_BYTES : 0U))
        return finish(reply, PROBER_STATUS_OVERFLOW);

    const debug_transport_status_t transport = debug_transport_get_status();
    if (s_nonce != session->nonce)
        s_token_watermark = 0U;
    if (s_generation != transport.generation || s_nonce != session->nonce) {
        tunnel_arm_native_forget();
        s_generation = transport.generation;
        s_nonce = session->nonce;
    }
    if (action == ARM_NATIVE_RESULT) {
        if (s_last.token != token || s_last.route != route)
            return finish(reply, PROBER_STATUS_UNAVAILABLE);
        if (tunnel_response_limit(session) < s_last.length)
            return finish(reply, PROBER_STATUS_OVERFLOW);
        memcpy(reply->body, s_last.body, s_last.length);
        reply->body_length = s_last.length;
        return PROBER_STATUS_OK;
    }
    if (token != 0U && token <= s_token_watermark)
        return finish(reply, PROBER_STATUS_RESOURCE_CONFLICT);
    const bool jtag = arm_jtag_selected();
    if (jtag && !arm_jtag_active())
        return finish(reply, PROBER_STATUS_NOT_CONFIGURED);
    if (tunnel_riscv_debug_any_stream_active())
        return finish(reply, PROBER_STATUS_BUSY);
    if (probex_pin_require(jtag ? PROBEX_PIN_JTAG : PROBEX_PIN_SWD) != PROBER_STATUS_OK ||
        (transport.configured && !jtag))
        return finish(reply, PROBER_STATUS_RESOURCE_CONFLICT);
    if (!(jtag ? hz == transport.clock_hz : probex_swd_rate_supported(hz)))
        return finish(reply, PROBER_STATUS_INVALID_ARGUMENT);
    if (jtag && !arm_jtag_dap_in_idle())
        return finish(reply, PROBER_STATUS_INVALID_STATE);

    if (!hz)
        return finish(reply, PROBER_STATUS_INVALID_ARGUMENT);
    uint32_t budget_ms = native_budget_ms(action, option, hz, jtag);
    if (apv2 || snapshot || action == ARM_NATIVE_GROUP) {
        /* Reserve wire time separately from the control wait window. */
        /* Allow a full FPB bank scan, verification and rollback. */
        const bool point = action == ARM_NATIVE_INSTALL || action == ARM_NATIVE_REMOVE;
        const uint32_t words = action == ARM_NATIVE_GROUP ? 192U + (argument - 1U) * 24U :
                               point ? 192U : snapshot ? 68U : 16U;
        const uint32_t clocks = apv2 ? ARM_DAP_BATCH_EXT_MEM_CLOCKS +
            words * ARM_DAP_BATCH_REG_CLOCKS : words * ARM_DAP_BATCH_MEM_CLOCKS;
        const uint32_t wire_ms = (uint32_t)(((uint64_t)clocks * 1000U + hz - 1U) / hz);
        if (wire_ms > 500U)
            return finish(reply, PROBER_STATUS_UNAVAILABLE);
        budget_ms += wire_ms;
    }
    if (apv2) {
        arm_dap_close_batch();
        if (!jtag && (!probex_board_swd_prepare_clock(hz) || !probex_swd_start_sequence(hz)))
            return finish(reply, PROBER_STATUS_UNAVAILABLE);
    }
    arm_native_access_t access = {
        .route = route,
        .hz = hz,
        .deadline = probex_pal_cycles32_now() + (probex_pal_cycles_hz() / 1000U) * budget_ms,
        .ap = ap,
    };
    uint32_t detail = 0U;
    probex_status_t status = apv2 ? arm_dap_apv2_open(&access.window, jtag, route & ~ARM_CORE_APV2_TAG)
                                 : PROBER_STATUS_OK;
    if (status == PROBER_STATUS_OK)
        status = select_core(&access);
    if (status == PROBER_STATUS_OK)
        status = poll_core(&access, false);
    if (status == PROBER_STATUS_OK) {
        switch (action) {
        case ARM_NATIVE_GROUP:
            status = install_group(&access, token, body + (apv2 ? ARM_NATIVE_APV2_SIZE : ARM_NATIVE_HEADER_SIZE),
                                   argument, &detail);
            break;
        case ARM_NATIVE_SNAPSHOT:
            status = arm_capture_stop(&access);
            break;
        case ARM_NATIVE_HALT:
        case ARM_NATIVE_RESUME:
        case ARM_NATIVE_STEP:
            status = apv2 && action == ARM_NATIVE_STEP
                ? step_registers(&access, argument, NULL) : control(&access, action, argument, true);
            break;
        case ARM_NATIVE_READ_REGS:
            status = (access.core->dhcsr & (S_HALT | S_REGRDY)) == (S_HALT | S_REGRDY) &&
                     !access.core->scratch_dirty
                ? capture_snapshot(&access, reply->body + ARM_NATIVE_RECEIPT_SIZE)
                : PROBER_STATUS_INVALID_STATE;
            break;
        case ARM_NATIVE_STEP_REGS:
            status = step_registers(&access, argument, reply->body + ARM_NATIVE_RECEIPT_SIZE);
            break;
        case ARM_NATIVE_WAIT:
            /* DHCSR.S_RESET_ST is read-to-clear. Preserve the first reset
             * or lockup observation for the caller instead of polling past it. */
            while ((access.core->stop_id == 0U || access.core->stop_id == argument) &&
                   !(access.core->dhcsr & (S_RESET_ST | S_LOCKUP)) && in_budget(&access)) {
                status = poll_core(&access, false);
                if (status != PROBER_STATUS_OK)
                    break;
            }
            if (status == PROBER_STATUS_OK && (access.core->dhcsr & (S_RESET_ST | S_LOCKUP))) {
                status = PROBER_STATUS_TIMEOUT;
            } else if (status == PROBER_STATUS_OK) {
                status = access.core->stop_id != 0U && access.core->stop_id != argument
                    ? arm_capture_stop(&access) : PROBER_STATUS_TIMEOUT;
            }
            break;
        case ARM_NATIVE_INVENTORY:
            status = inventory(&access, &detail);
            break;
        case ARM_NATIVE_INSTALL:
        case ARM_NATIVE_REMOVE: {
            const uint8_t *point = body + (apv2 ? ARM_NATIVE_APV2_SIZE : ARM_NATIVE_HEADER_SIZE);
            status = handle_point(&access, action, token, argument,
                                  action == ARM_NATIVE_INSTALL ? point[0] : 0U,
                                  action == ARM_NATIVE_INSTALL ? probex_load_le16(point + 2U) : 0U, &detail);
            break;
        }
        default:
            break;
        }
    }
    /* Native validation can reject a command after successful word reads.
     * Failed legacy exchanges already abort the batch in dap_memory(). */
    if (apv2)
        set_cleanup(&access, arm_dap_finish_apv2(&access.window));
    else if (!jtag)
        arm_dap_close_batch();

    uint8_t *const response = reply->body;
    memset(response, 0, ARM_NATIVE_RECEIPT_SIZE);
    response[0] = action;
    response[1] = (uint8_t)status;
    response[2] = (uint8_t)access.cleanup;
    response[3] = access.flags;
    probex_store_le32(response + 4U, token);
    if (access.core != NULL && (access.flags & ARM_FLAG_CORE_VALID) != 0U) {
        const arm_native_core_t *const core = access.core;
        probex_store_le32(response + 8U, core->cpuid);
        probex_store_le32(response + 12U, core->stop_id);
        probex_store_le32(response + 16U, core->dhcsr);
        probex_store_le32(response + 20U, core->dfsr);
        if (core->pc_valid) {
            response[3] |= ARM_FLAG_PC_VALID;
            probex_store_le32(response + 24U, core->pc);
        }
    }
    probex_store_le32(response + 28U, detail);
    reply->body_length = ARM_NATIVE_RECEIPT_SIZE;
    if (snapshot && status == PROBER_STATUS_OK && access.cleanup == PROBER_STATUS_OK)
        reply->body_length += ARM_NATIVE_REG_BYTES;
    if (token != 0U) {
        s_token_watermark = action == ARM_NATIVE_GROUP ? token + argument - 1U : token;
        s_last.token = token;
        s_last.route = route;
        /* Only opted-in DWT requests extend the base receipt. RESULT must
         * replay the same ownership data, without touching the target. */
        s_last.length = ARM_NATIVE_RECEIPT_SIZE;
        if (extended && (detail & 0xffU) >= ARM_POINT_READ) {
            for (unsigned i = 0; i < ARM_NATIVE_POINT_LIMIT; ++i) {
                const arm_native_point_t *p = &s_points[i];
                if (p->id != token || &s_cores[p->core_index] != access.core)
                    continue;
                uint8_t *out = response + ARM_NATIVE_RECEIPT_SIZE;
                for (unsigned j = 0; j < 3; ++j) {
                    probex_store_le32(out + 4U * j, p->before[j]);
                    probex_store_le32(out + 12U + 4U * j, p->after[j]);
                }
                probex_store_le32(out + 24U, ((uint32_t)p->limit_function << 16U) |
                    (p->linked ? 2U : 0U) | (p->borrowed_enable ? 1U : 0U));
                s_last.length += ARM_DWT_BYTES;
                reply->body_length = s_last.length;
                break;
            }
        }
        memcpy(s_last.body, response, s_last.length);
    }
    return PROBER_STATUS_OK;
}
