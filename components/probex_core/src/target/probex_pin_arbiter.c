/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "probex_pin_arbiter.h"

#include "debug_transport.h"
#ifdef PROBEX_ENABLE_SPI0_DMA
#include "spi0_dma.h"
#endif

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
unsigned probex_pin_current_owner(void)
{
#ifdef PROBEX_ENABLE_SPI0_DMA
    if (probex_spi_clock_hz(0U) != 0U)
        return PROBEX_PIN_SPI;
#endif
    const debug_transport_status_t transport = debug_transport_get_status();
    if (!transport.configured)
        return 0U;

    switch (transport.type) {
    case DEBUG_TRANSPORT_JTAG_GPIO: return PROBEX_PIN_JTAG;
    case DEBUG_TRANSPORT_CJTAG_GPIO: return PROBEX_PIN_CJTAG;
    case DEBUG_TRANSPORT_WCH_SDI:
    case DEBUG_TRANSPORT_WCH_RVSWD: return PROBEX_PIN_WCH;
    default: return PROBEX_PIN_SWD;
    }
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
probex_status_t probex_pin_require(unsigned allowed_owners)
{
    const unsigned owner = probex_pin_current_owner();
    return owner == 0U || (allowed_owners & owner) != 0U
        ? PROBER_STATUS_OK : PROBER_STATUS_RESOURCE_CONFLICT;
}
