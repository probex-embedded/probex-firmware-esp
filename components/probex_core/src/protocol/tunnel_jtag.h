/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_JTAG_H
#define TUNNEL_JTAG_H

#include "tunnel_dispatch.h"


#define JTAG_OP_GET_INTERFACE_INFO 0x01U
#define JTAG_OP_EXECUTE            0x02U
#define JTAG_OP_DR41_BATCH         0x08U
#define JTAG_CAP_DR41_BATCH        (1U << 5)
#ifdef PROBEX_JTAG25_DIAGNOSTICS
#define PROBEX_JTAG25_SNAPSHOT_BYTES 288U
#endif
#define JTAG_OP_SEQUENCE           0x07U
/* DAP_JTAG_Sequence-compatible records inside the HPM JTAG tunnel. */
#define JTAG_SEQUENCE_TCK             0x3FU
#define JTAG_SEQUENCE_TMS             0x40U
#define JTAG_SEQUENCE_TDO             0x80U
#define JTAG_CAP_SEQUENCE             (1U << 2)
#define JTAG_CAP_CJTAG_RAW            (1U << 3)
#define JTAG_CAP_SEQUENCE_FREQUENCIES (1U << 4)
/* Four cycles per request byte, one captured TDO bit per response bit. */
#define JTAG_CYCLES_PER_COMMAND_BYTE 4U
#define JTAG_MAX_CYCLES              (((PROBER_MAX_WIRE_PAYLOAD - 3U) * JTAG_CYCLES_PER_COMMAND_BYTE))

probex_status_t tunnel_jtag_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply);


#endif
