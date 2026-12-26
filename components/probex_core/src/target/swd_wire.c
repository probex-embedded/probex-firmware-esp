/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "swd_wire.h"
#include "probex_layout.h"

#include <stddef.h>

#ifdef PROBEX_SWD_DIAGNOSTICS
#include "swd_diag.h"

static swd_diag_report_t s_report;
static swd_diag_frame_t s_frame;
static bool s_in_span;
static uint32_t s_span, s_drw, s_started, s_previous, s_request, s_ack;

void swd_diag_read(swd_diag_report_t *out, bool clear)
{
    *out = s_report;
    if (clear) {
        s_report = (swd_diag_report_t){0};
        s_started = 0U;
    }
}

void swd_diag_frame(swd_diag_frame_t frame)
{
    s_frame = frame;
    s_in_span = false;
    s_span = 0U;
    s_drw = 0U;
}

void swd_diag_span(uint32_t address)
{
    s_in_span = true;
    s_span = address;
    s_drw = 0U;
}

PROBER_DEBUG_RAMFUNC
static void record_first(unsigned kind, uint32_t ctrl)
{
    if (s_report.first_kind)
        return;
    s_report.first_kind = kind;
    s_report.first_packet = s_report.packets;
    s_report.first_request = s_request;
    s_report.first_ack = s_ack;
    s_report.first_frame = s_frame;
    s_report.first_span = s_span;
    s_report.first_drw = s_drw;
    s_report.first_ctrl = ctrl;
    s_report.previous_cycles = s_previous;
    s_report.elapsed_cycles = probex_pal_cycles32_now() - s_started;
}

void swd_diag_sticky(uint32_t ctrl)
{
    ++s_report.sticky;
    record_first(SWD_DIAG_STICKY, ctrl);
}

static inline __attribute__((always_inline))
bool packet_transfer(unsigned period, uint8_t request, uint32_t *data, uint8_t *ack,
                     unsigned idle, unsigned lead_idle)
#else
PROBER_DEBUG_RAMFUNC
bool swd_wire_packet(unsigned period, uint8_t request, uint32_t *data, uint8_t *ack,
                     unsigned idle, unsigned lead_idle)
#endif
{
    if (lead_idle > 2U) return false;
    const uint8_t header = 0x81U | ((request & 15U) << 1U) | (__builtin_parity(request & 15U) << 5U);
    const bool read = (request & SWD_REQ_READ) != 0U;
    uint32_t response;
    if (!swd_wire_request(period, 8U + lead_idle, (uint16_t)header << lead_idle,
                          read ? 4U : 5U, &response)) {
        return false;
    }
    *ack = (response >> 1U) & 7U;
#ifdef PROBEX_SWD_DIAGNOSTICS
    s_ack = *ack;
    ++s_report.ack[*ack];
    if (*ack != SWD_ACK_OK)
        record_first(SWD_DIAG_ACK, 0U);
#endif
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
#ifdef PROBEX_SWD_DIAGNOSTICS
                    ++s_report.parity;
                    record_first(SWD_DIAG_PARITY, 0U);
#endif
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

#ifdef PROBEX_SWD_DIAGNOSTICS
PROBER_DEBUG_RAMFUNC
bool swd_wire_packet(unsigned period, uint8_t request, uint32_t *data, uint8_t *ack,
                     unsigned idle, unsigned lead_idle)
{
    const uint32_t now = probex_pal_cycles32_now();
    s_previous = s_started ? now - s_started : 0U;
    s_started = now;
    ++s_report.packets;
    s_request = request;
    s_ack = 8U; /* No ACK sampled. A sampled 0b111 is a separate case. */
    if ((request & 15U) == 15U && s_frame.tag && s_in_span)
        ++s_drw;
    const uint32_t parity = s_report.parity;
    const bool ok = packet_transfer(period, request, data, ack, idle, lead_idle);
    if (!ok && s_report.parity == parity) {
        if (s_ack == 8U) {
            ++s_report.request_errors;
            record_first(SWD_DIAG_REQUEST, 0U);
        } else {
            ++s_report.phase_errors;
            record_first(SWD_DIAG_PHASE, 0U);
        }
    }
    return ok;
}
#endif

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
