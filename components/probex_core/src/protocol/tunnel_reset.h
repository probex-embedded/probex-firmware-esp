/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_RESET_H
#define TUNNEL_RESET_H
#include "tunnel_dispatch.h"
#define RISCV_DEBUG_OP_RESET_TRANSACTION 0x2CU
bool tunnel_reset_owned(void);
bool tunnel_reset_needs_poll(void);
bool tunnel_reset_request_allowed(const tunnel_frame_t *request);
void tunnel_reset_takeover(const tunnel_frame_t *request);
void tunnel_reset_poll(void);
void tunnel_reset_abandon(void);
probex_status_t tunnel_reset_handle(const tunnel_frame_t *request, tunnel_reply_t *reply);
#endif
