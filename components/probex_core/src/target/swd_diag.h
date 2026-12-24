/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_SWD_DIAG_H
#define PROBEX_SWD_DIAG_H

#include <stdbool.h>
#include <stdint.h>

/* Optional C6 bench diagnostics. Only the protocol engine touches this state.
 * The first event survives disconnects and further failures until explicit clear.
 * Never record a transferred data word. */
enum {
    SWD_DIAG_ACK = 1,
    SWD_DIAG_PARITY,
    SWD_DIAG_REQUEST,
    SWD_DIAG_PHASE,
    SWD_DIAG_STICKY,
};

typedef struct {
    uint32_t tag, hz, ap, address, words;
} swd_diag_frame_t;

typedef struct {
    uint32_t packets, ack[8], parity, request_errors, phase_errors, sticky;
    uint32_t first_kind, first_packet, first_request, first_ack;
    swd_diag_frame_t first_frame;
    uint32_t first_span, first_drw, first_ctrl, previous_cycles, elapsed_cycles;
} swd_diag_report_t;

void swd_diag_read(swd_diag_report_t *out, bool clear);
void swd_diag_frame(swd_diag_frame_t frame);
void swd_diag_span(uint32_t address);
void swd_diag_sticky(uint32_t ctrl);

#endif
