/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_WORKSPACE_H
#define TUNNEL_WORKSPACE_H

#include "riscv_debug.h"
#include "tunnel_spi.h"
#include "tunnel_dispatch.h"

#define JTAG_SEQUENCE_MAX_CYCLES (255U * 64U)

/* The foreground dispatcher owns this space until it publishes the reply.
 * Peripherals and interrupts only use their own buffers. */
typedef union {
#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
    /* Raw EXECUTE has no sequence or memory workspace. Reuse it only
     * after the first dispatch has finished and before publishing IN. */
    tunnel_reply_t scan_reply;
#endif
    /* A fragmented request owns parser storage until dispatch. */
    tunnel_reply_t sample;
    _Alignas(16) uint8_t memory[RISCV_DEBUG_MAX_MEMORY_TRANSFER];
    uint8_t spi_tx[PROBER_MAX_WIRE_PAYLOAD - PROBEX_SPI_TRANSFER_HEADER_SIZE];
    struct {
        union {
            uint8_t bytes[JTAG_SEQUENCE_MAX_CYCLES / 4U];
            uint32_t words[JTAG_SEQUENCE_MAX_CYCLES / 16U];
        } cycles;
        uint8_t tdo[(JTAG_SEQUENCE_MAX_CYCLES + 7U) / 8U];
    } jtag;
} tunnel_workspace_t;

extern tunnel_workspace_t g_tunnel_workspace;

#endif
