/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_ARM_PROTOCOL_H
#define TUNNEL_ARM_PROTOCOL_H

#include "tunnel_dispatch.h"

/* APSEL 0 and APv2 component 0 must never share a stop token. */
#define ARM_CORE_APV2_TAG (UINT64_C(1) << 63U)
#define ARM_OP_PROBE_SWD           0x01U
#define ARM_OP_TRANSFER_SWD        0x02U
#define ARM_OP_MEM_READ            0x03U
#define ARM_OP_MEM_WRITE           0x04U
#define ARM_OP_NRESET              0x05U
#define ARM_OP_JTAG                0x06U
#define ARM_OP_PERIODIC_DUMP       0x07U
#define ARM_OP_RTT                 0x08U
#define ARM_OP_CORE_REGISTER_BATCH 0x09U
#define ARM_OP_GET_DFP_CAPS        0x0AU
#define ARM_OP_EXECUTE_DAP_BATCH   0x0BU
#define ARM_OP_ATTACH_JTAG_CHAIN   0x0CU
#define ARM_OP_SWJ_PINS            0x0DU
#define ARM_OP_NATIVE_DEBUG        0x0EU
#define ARM_OP_STRICT_DUMP          0x0FU
#define ARM_OP_SAMPLE_STREAM       0x10U
#define ARM_OP_SWO                 0x11U
/* Arm v1.4 request flags for 0x10 only. Responses keep standard frame flags. */
#define ARM_STREAM_FLAG_CONTINUOUS 0x10U
#define ARM_STREAM_FLAG_RTT        0x20U

static inline bool arm_stream_push_start(const tunnel_frame_t *request)
{
    return request->tunnel_id == PROBER_TUNNEL_ARM && request->opcode == ARM_OP_SAMPLE_STREAM &&
           request->body_length &&
           (request->flags == ARM_STREAM_FLAG_CONTINUOUS || request->flags == ARM_STREAM_FLAG_RTT);
}

#ifdef PROBEX_ENABLE_ARM_NATIVE_DEBUG
uint32_t tunnel_arm_native_actions(void);
probex_status_t tunnel_arm_native_handle(const probex_session_t *session,
                                         const tunnel_frame_t *request, tunnel_reply_t *reply);
void tunnel_arm_native_forget(void);
void tunnel_arm_native_registers_changed(uint64_t route);
#else
static inline void tunnel_arm_native_forget(void) {}
static inline void tunnel_arm_native_registers_changed(uint64_t route) { (void)route; }
#endif

#if defined(PROBEX_ENABLE_ARM_PACED_RTT) && PROBEX_ENABLE_ARM
bool arm_paced_rtt_available(uint32_t hz, uint8_t ap);
probex_status_t arm_paced_rtt_memory(uint32_t address, unsigned words,
                                      const uint8_t *write, uint8_t *read);
#endif

typedef enum tunnel_arm_memory_kind {
    TUNNEL_ARM_MEMORY_NONE = 0,
    TUNNEL_ARM_MEMORY_READ,
    TUNNEL_ARM_MEMORY_WRITE,
} tunnel_arm_memory_kind_t;

#if PROBEX_ENABLE_ARM
tunnel_arm_memory_kind_t tunnel_arm_memory_kind(const tunnel_frame_t *request);
bool tunnel_arm_memory_queued(tunnel_arm_memory_kind_t kind);
void tunnel_arm_release_swj_pins(void);

probex_status_t tunnel_arm_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply);
bool tunnel_arm_sample_poll(void);
probex_status_t tunnel_arm_stream_handle(const probex_session_t *session, const tunnel_frame_t *request,
                                         tunnel_reply_t *reply);
probex_status_t tunnel_arm_periodic_dump_handle(const probex_session_t *session, const tunnel_frame_t *request,
                                                tunnel_reply_t *reply);
probex_status_t tunnel_arm_rtt_handle(const probex_session_t *session, const tunnel_frame_t *request,
                                      tunnel_reply_t *reply);
#else
static inline tunnel_arm_memory_kind_t tunnel_arm_memory_kind(const tunnel_frame_t *request)
{
    (void)request;
    return TUNNEL_ARM_MEMORY_NONE;
}
static inline bool tunnel_arm_memory_queued(tunnel_arm_memory_kind_t kind)
{
    (void)kind;
    return false;
}
static inline void tunnel_arm_release_swj_pins(void) {}
static inline probex_status_t tunnel_arm_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    (void)session;
    reply->opcode = request->opcode;
    reply->status = PROBER_STATUS_UNAVAILABLE;
    reply->body_length = 0U;
    return PROBER_STATUS_UNAVAILABLE;
}
#endif

#endif
