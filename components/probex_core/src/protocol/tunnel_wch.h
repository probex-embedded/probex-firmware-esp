/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_WCH_H
#define TUNNEL_WCH_H

#include "tunnel_dispatch.h"

probex_status_t tunnel_wch_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply);

#endif
