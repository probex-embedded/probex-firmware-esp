/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file tunnel_dispatch.h @brief Firmware protocol engine and request dispatch. */
/** @addtogroup probex_usb_api
 * @{ */
#ifndef TUNNEL_DISPATCH_H
#define TUNNEL_DISPATCH_H

#include <stdbool.h>
#include <stdint.h>

#include "probex_layout.h"
#include "tunnel_frame.h"

/** Protocol state for the active USB vendor session. */
typedef struct probex_session {
    uint32_t nonce;
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t session_faults;
    uint16_t host_max_rx_body;
    bool hello_complete;
    bool reset_after_response;
    probex_bootloader_t reboot_after_response;
    uint8_t protocol_major;
    uint8_t selected_options;
    bool arm_memory_queued;
} probex_session_t;

PROBER_LAYOUT_ASSERT_SIZE(probex_session_t, 24U);
PROBER_LAYOUT_ASSERT_ALIGN(probex_session_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(probex_session_t, nonce, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(probex_session_t, host_max_rx_body, 16U);
PROBER_LAYOUT_ASSERT_OFFSET(probex_session_t, hello_complete, 18U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(probex_session_t, arm_memory_queued);

/** Return the negotiated V2 response body limit in bytes.
 * @param[in] session Current negotiated session state.
 * @return Maximum supported response body size in bytes for the session.
 */
static inline uint16_t tunnel_response_limit(const probex_session_t *session)
{
    return session->hello_complete && session->host_max_rx_body < PROBER_MAX_WIRE_PAYLOAD ?
           session->host_max_rx_body : PROBER_MAX_WIRE_PAYLOAD;
}

uint16_t tunnel_enum_body(uint8_t *body);
/** Initialize the engine before endpoints begin accepting host requests. */
void probex_protocol_engine_init(void);
/** Process pending requests and responses from the foreground loop.
 * @param[in] sample_poll Optional sampler callback, called with false between
 * independent steps to service a due sample without waiting for the next tick.
 */
void probex_protocol_engine_poll(void (*sample_poll)(bool wait));
/** Reset the protocol session and tear down session-owned operations. */
void probex_protocol_engine_reset(void);
#ifdef PROBEX_DUAL_TRANSPORT
bool probex_protocol_partial_frame(void);
#endif
/** Dispatch one parsed request. @p request remains owned by the caller for the duration of this call.
 * @param[in,out] session Active protocol session. Dispatch can mutate its state.
 * @param[in] request Parsed frame and its borrowed body, both valid for the duration of dispatch.
 * @param[out] reply Caller-owned result storage. Check whether a response was deferred before sending it.
 * @return ProbeX status for the dispatched command.
 */
probex_status_t tunnel_dispatch_request(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply);

#endif
/** @} */
