/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_CONTROL_H
#define TUNNEL_CONTROL_H

#include "tunnel_dispatch.h"

#define CONTROL_OP_HELLO            0x01U
#define CONTROL_OP_RESET_SESSION    0x09U
#define CONTROL_OP_ENTER_BOOTLOADER 0x0AU
#define CONTROL_OP_CONFIGURE_DEBUG_TRANSPORT 0x21U

probex_status_t tunnel_control_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply);


#endif
