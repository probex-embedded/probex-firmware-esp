/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_wch.h"

#include "debug_transport.h"
#include "probex_pin_arbiter.h"
#include "wch_sdi.h"

#define WCH_OP_REG_READ  0x01U
#define WCH_OP_REG_WRITE 0x02U

static probex_status_t reply_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status)
{
    reply->opcode = opcode;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

probex_status_t tunnel_wch_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
#if PROBEX_ENABLE_WCH
    const uint8_t opcode = request->opcode;
    if (opcode != WCH_OP_REG_READ && opcode != WCH_OP_REG_WRITE)
        return reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    const debug_transport_status_t transport = debug_transport_get_status();
    if (!transport.configured)
        return reply_status(reply, opcode, PROBER_STATUS_NOT_CONFIGURED);
    if (probex_pin_require(PROBEX_PIN_WCH) != PROBER_STATUS_OK)
        return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
    if (transport.type != DEBUG_TRANSPORT_WCH_SDI)
        return reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    const bool write = opcode == WCH_OP_REG_WRITE;
    if (!write && tunnel_response_limit(session) < 4U)
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    if (request->body_length != (write ? 3U : 1U))
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);

    const uint8_t address = request->body[0];
    if (write)
        return reply_status(reply, opcode, wch_sdi_interface_write(address, probex_load_le16(request->body + 1U)));

    uint32_t value;
    const probex_status_t status = wch_sdi_interface_read(address, &value);
    reply_status(reply, opcode, status);
    if (status == PROBER_STATUS_OK) {
        probex_store_le32(reply->body, value);
        reply->body_length = 4U;
    }
    return status;
#else
    (void)session;
    return reply_status(reply, request->opcode, PROBER_STATUS_UNAVAILABLE);
#endif
}
