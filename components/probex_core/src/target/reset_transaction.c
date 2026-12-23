/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "reset_transaction.h"
#include <string.h>

void reset_transaction_init(reset_transaction_t *transaction)
{
    memset(transaction, 0, sizeof(*transaction));
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
bool reset_transaction_owned(const reset_transaction_t *transaction)
{
    return transaction->phase != RESET_PHASE_IDLE && transaction->phase != RESET_PHASE_DONE;
}

probex_status_t reset_transaction_start(reset_transaction_t *transaction, uint64_t now_us, uint32_t assert_ms, uint32_t minimum_ms, uint32_t settle_ms,
                                        uint32_t maximum_ms, uint32_t timeout_ms, uint32_t settle_floor_us)
{
    uint32_t settle_us;

    if (reset_transaction_owned(transaction)) {
        return PROBER_STATUS_BUSY;
    }
    if (assert_ms > 5000U || minimum_ms > settle_ms || settle_ms > maximum_ms || maximum_ms > 5000U || timeout_ms == 0U || timeout_ms > 15000U ||
        settle_floor_us > 5000000U || settle_floor_us > maximum_ms * 1000U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    settle_us = settle_ms * 1000U;
    if (settle_us < settle_floor_us) {
        settle_us = settle_floor_us;
    }
    if ((uint64_t)timeout_ms * 1000U <= (uint64_t)assert_ms * 1000U + settle_us) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    reset_transaction_init(transaction);
    transaction->started_us = now_us;
    transaction->phase_started_us = now_us;
    transaction->assert_us = assert_ms * 1000U;
    transaction->settle_us = settle_us;
    transaction->timeout_us = timeout_ms * 1000U;
    transaction->phase = RESET_PHASE_ASSERT;
    return PROBER_STATUS_OK;
}

reset_action_t reset_transaction_next(reset_transaction_t *transaction, uint64_t now_us, bool cancel, bool drive_safe)
{
    reset_action_t action = RESET_ACTION_NONE;
    if (!reset_transaction_owned(transaction)) {
        return action;
    }
    /* Electrical loss is sticky: cleanup may never re-enable target drive. */
    if (!drive_safe) {
        transaction->release_only = 1U;
    }
    if (cancel) {
        transaction->cancel_requested = 1U;
    }
    if (transaction->in_flight != RESET_ACTION_NONE || transaction->phase == RESET_PHASE_RECOVERY) {
        return action;
    }
    if (transaction->phase != RESET_PHASE_CLEANUP) {
        if (transaction->release_only != 0U) {
            transaction->status = PROBER_STATUS_SAFETY_INTERLOCK;
            transaction->phase = RESET_PHASE_CLEANUP;
        } else if (transaction->cancel_requested != 0U) {
            transaction->status = PROBER_STATUS_CANCELLED;
            transaction->phase = RESET_PHASE_CLEANUP;
        } else if (now_us - transaction->started_us >= transaction->timeout_us) {
            transaction->status = PROBER_STATUS_TIMEOUT;
            transaction->phase = RESET_PHASE_CLEANUP;
        }
    }
    switch (transaction->phase) {
    case RESET_PHASE_ASSERT:
        action = RESET_ACTION_ASSERT;
        break;
    case RESET_PHASE_HOLD:
        if (now_us - transaction->phase_started_us >= transaction->assert_us) {
            action = RESET_ACTION_DEASSERT;
        }
        break;
    case RESET_PHASE_SETTLE:
        if (now_us - transaction->phase_started_us >= transaction->settle_us) {
            transaction->phase = RESET_PHASE_DISCOVER;
            action = RESET_ACTION_DISCOVER;
        }
        break;
    case RESET_PHASE_DISCOVER:
        action = RESET_ACTION_DISCOVER;
        break;
    case RESET_PHASE_CLEANUP:
        action = transaction->release_only != 0U ? RESET_ACTION_RELEASE_ONLY : RESET_ACTION_CLEANUP;
        break;
    default:
        break;
    }
    transaction->in_flight = (uint8_t)action;
    return action;
}

void reset_transaction_ack(reset_transaction_t *transaction, reset_action_t action, probex_status_t status, uint64_t now_us)
{
    if (action == RESET_ACTION_NONE || transaction->in_flight != action) {
        return;
    }
    transaction->in_flight = RESET_ACTION_NONE;
    if (action == RESET_ACTION_CLEANUP || action == RESET_ACTION_RELEASE_ONLY) {
        transaction->cleanup_status = (uint8_t)status;
        transaction->phase = status == PROBER_STATUS_OK ? RESET_PHASE_DONE : RESET_PHASE_RECOVERY;
        return;
    }
    /* Observation may be pending; revisit cooperatively, without replaying
     * assert/deassert. next() retains timeout/cancel/electrical priority. */
    if (action == RESET_ACTION_DISCOVER && status == PROBER_STATUS_BUSY) {
        return;
    }
    if (status != PROBER_STATUS_OK) {
        transaction->status = (uint8_t)status;
        transaction->phase = RESET_PHASE_CLEANUP;
        return;
    }
    /* A bounded backend action can still return after the operation deadline.
     * Never turn a late discovery or a latched cancellation into success. */
    if (transaction->release_only != 0U || transaction->cancel_requested != 0U || now_us - transaction->started_us >= transaction->timeout_us) {
        transaction->status = transaction->release_only != 0U ? PROBER_STATUS_SAFETY_INTERLOCK :
                                                                (transaction->cancel_requested != 0U ? PROBER_STATUS_CANCELLED : PROBER_STATUS_TIMEOUT);
        transaction->phase = RESET_PHASE_CLEANUP;
        return;
    }
    transaction->phase_started_us = now_us;
    switch (action) {
    case RESET_ACTION_ASSERT:
        transaction->phase = RESET_PHASE_HOLD;
        break;
    case RESET_ACTION_DEASSERT:
        transaction->phase = RESET_PHASE_SETTLE;
        break;
    case RESET_ACTION_DISCOVER:
        transaction->phase = RESET_PHASE_DONE;
        break;
    default:
        break;
    }
}

bool reset_transaction_retry_cleanup(reset_transaction_t *transaction)
{
    if (transaction->phase != RESET_PHASE_RECOVERY) {
        return false;
    }
    transaction->phase = RESET_PHASE_CLEANUP;
    return true;
}
