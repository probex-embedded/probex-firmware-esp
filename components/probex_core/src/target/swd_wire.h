/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_SWD_WIRE_H
#define PROBEX_SWD_WIRE_H

#include <stdbool.h>
#include <stdint.h>

#define SWD_ACK_OK       1U
#define SWD_ACK_WAIT     2U
#define SWD_ACK_FAULT    4U
#define SWD_NO_ACK       7U
#define SWD_REQ_READ     2U
#define SWD_REQ_ORUN     16U
#define SWD_MAX_ATTEMPTS 8U

/* Implemented by each board's SWD timing engine. */
bool swd_wire_phase(unsigned period, unsigned clocks, bool drive, uint32_t tx,
                    uint32_t *capture, uint32_t *prefix);
/* Drive the 8-bit header (optionally prefixed by up to two idle bits), then release
 * SWDIO for 4 or 5 clocks. Capture includes the turnaround before ACK. */
bool swd_wire_request(unsigned period, unsigned tx_bits, uint16_t tx,
                      unsigned rx_bits, uint32_t *capture);

bool swd_wire_packet(unsigned period, uint8_t request, uint32_t *data, uint8_t *ack,
                     unsigned idle, unsigned lead_idle);
bool swd_wire_packet_retry(unsigned period, uint8_t request, uint32_t *data, uint8_t *ack,
                           unsigned idle, bool lead_idle);
bool swd_wire_select_sequence(unsigned period);
bool swd_wire_sequence(unsigned period, unsigned bits, bool drive, uint64_t tx, uint64_t *rx);

#endif
