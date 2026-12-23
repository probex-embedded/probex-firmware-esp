/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "swd_wire.h"
#include "probex_layout.h"

#include <stddef.h>

PROBER_DEBUG_RAMFUNC
bool swd_wire_packet(unsigned period, uint8_t request, uint32_t *data, uint8_t *ack,
                     unsigned idle, bool lead_idle)
{
    const uint8_t header = 0x81U | ((request & 15U) << 1U) | (__builtin_parity(request & 15U) << 5U);
    const bool read = (request & SWD_REQ_READ) != 0U;
    uint32_t response;
    if (!swd_wire_phase(period, 8U + lead_idle, true, (uint32_t)header << lead_idle, NULL, NULL) ||
        !swd_wire_phase(period, read ? 4U : 5U, false, 0, &response, NULL)) {
        return false;
    }
    *ack = (response >> 1U) & 7U;
    if (*ack != SWD_ACK_OK && *ack != SWD_ACK_WAIT && *ack != SWD_ACK_FAULT) {
        /* Recover without driving an unrecognized response. */
        return swd_wire_phase(period, read ? 34U : 33U, false, 0, NULL, NULL);
    }

    const bool data_phase = *ack == SWD_ACK_OK || (request & SWD_REQ_ORUN);
    if (read) {
        if (data_phase) {
            uint32_t prefix;
            if (!swd_wire_phase(period, 34U, false, 0, &response, &prefix)) {
                return false;
            }
            if (*ack == SWD_ACK_OK) {
                const uint32_t word = (response << 2U) | prefix;
                if (((response >> 30U) & 1U) != (uint32_t)__builtin_parity(word)) {
                    (void)swd_wire_phase(period, 8U, true, 0, NULL, NULL);
                    return false;
                }
                *data = word;
            }
        } else if (!swd_wire_phase(period, 1U, false, 0, NULL, NULL)) {
            return false;
        }
    } else if (data_phase) {
        return swd_wire_phase(period, 33U + idle, true, *data, NULL, NULL);
    }
    const unsigned trailing = *ack == SWD_ACK_OK ? idle : 8U;
    return trailing == 0U || swd_wire_phase(period, trailing, true, 0, NULL, NULL);
}

PROBER_DEBUG_RAMFUNC
bool swd_wire_packet_retry(unsigned period, uint8_t request, uint32_t *data, uint8_t *ack,
                           unsigned idle, bool lead_idle)
{
    for (unsigned attempt = 0U; attempt < SWD_MAX_ATTEMPTS; ++attempt) {
        *ack = SWD_NO_ACK;
        if (!swd_wire_packet(period, request, data, ack, idle, lead_idle && attempt == 0U)) {
            return false;
        }
        if (*ack != SWD_ACK_WAIT || (request & SWD_REQ_ORUN) != 0U) {
            break;
        }
    }
    return true;
}

bool swd_wire_select_sequence(unsigned period)
{
    return swd_wire_phase(period, 32U, true, UINT32_MAX, NULL, NULL) &&
           swd_wire_phase(period, 24U, true, UINT32_MAX, NULL, NULL) &&
           swd_wire_phase(period, 16U, true, 0xe79eU, NULL, NULL) &&
           swd_wire_phase(period, 32U, true, UINT32_MAX, NULL, NULL) &&
           swd_wire_phase(period, 26U, true, 0x00ffffffU, NULL, NULL);
}

bool swd_wire_sequence(unsigned period, unsigned bits, bool drive, uint64_t tx, uint64_t *rx)
{
    if (!period || !bits || bits > 64U)
        return false;

    const bool capture = !drive && rx != NULL;
    uint32_t low = 0U;
    uint32_t high = 0U;
    /* Longer packet phases add protocol parity or skip recovery clocks. */
    if (!swd_wire_phase(period, bits > 32U ? 32U : bits, drive, (uint32_t)tx,
                        capture ? &low : NULL, NULL) ||
        (bits > 32U && !swd_wire_phase(period, bits - 32U, drive, (uint32_t)(tx >> 32U),
                                      capture ? &high : NULL, NULL)))
        return false;

    if (capture)
        *rx = ((uint64_t)high << 32U) | low;
    return true;
}
