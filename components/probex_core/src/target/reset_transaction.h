/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef RESET_TRANSACTION_H
#define RESET_TRANSACTION_H

#include <stdbool.h>
#include <stdint.h>
#include "probex_layout.h"
#include "probex_protocol.h"

/* Cooperative numeric sequencing only. The protocol owner executes and
 * acknowledges actions; no target names, policy text, heap or nested dispatch. */
typedef enum reset_action {
    RESET_ACTION_NONE = 0,
    RESET_ACTION_ASSERT,
    RESET_ACTION_DEASSERT,
    RESET_ACTION_DISCOVER,
    RESET_ACTION_CLEANUP,
    RESET_ACTION_RELEASE_ONLY,
} reset_action_t;

typedef enum reset_phase {
    RESET_PHASE_IDLE = 0,
    RESET_PHASE_ASSERT,
    RESET_PHASE_HOLD,
    RESET_PHASE_SETTLE,
    RESET_PHASE_DISCOVER,
    RESET_PHASE_CLEANUP,
    RESET_PHASE_DONE,
    RESET_PHASE_RECOVERY,
} reset_phase_t;

typedef struct reset_transaction {
    uint64_t phase_started_us;
    uint64_t started_us;
    uint32_t assert_us;
    uint32_t settle_us;
    uint32_t timeout_us;
    uint8_t phase;
    uint8_t in_flight;
    uint8_t status;
    uint8_t cleanup_status;
    uint8_t release_only;
    uint8_t cancel_requested;
    uint8_t reserved[6];
} reset_transaction_t;
PROBER_LAYOUT_ASSERT_SIZE(reset_transaction_t, 40U);
PROBER_LAYOUT_ASSERT_ALIGN(reset_transaction_t, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(reset_transaction_t, phase, 28U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(reset_transaction_t, reserved);

void reset_transaction_init(reset_transaction_t *transaction);
probex_status_t reset_transaction_start(reset_transaction_t *transaction, uint64_t now_us, uint32_t assert_ms, uint32_t minimum_ms, uint32_t settle_ms,
                                        uint32_t maximum_ms, uint32_t timeout_ms, uint32_t settle_floor_us);
reset_action_t reset_transaction_next(reset_transaction_t *transaction, uint64_t now_us, bool cancel, bool drive_safe);
void reset_transaction_ack(reset_transaction_t *transaction, reset_action_t action, probex_status_t status, uint64_t now_us);
bool reset_transaction_owned(const reset_transaction_t *transaction);
/* Only explicit owner recovery permits another cleanup attempt. */
bool reset_transaction_retry_cleanup(reset_transaction_t *transaction);
#endif
