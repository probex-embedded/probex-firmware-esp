/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_PIN_ARBITER_H
#define PROBEX_PIN_ARBITER_H

#include "probex_protocol.h"

/* These owners all use the same debug connector clock and data pads. */
typedef enum probex_pin_owner {
    PROBEX_PIN_SWD = 1U << 0U,
    PROBEX_PIN_JTAG = 1U << 1U,
    PROBEX_PIN_CJTAG = 1U << 2U,
    PROBEX_PIN_WCH = 1U << 3U,
    PROBEX_PIN_SPI = 1U << 4U,
} probex_pin_owner_t;

/* Match a command's allowed owners to the currently configured transport.
 * A free connector is admitted. The serialized transport acquisition still
 * owns all pad configuration and release, including emergency release. */
probex_status_t probex_pin_require(unsigned allowed_owners);
unsigned probex_pin_current_owner(void);

#endif
