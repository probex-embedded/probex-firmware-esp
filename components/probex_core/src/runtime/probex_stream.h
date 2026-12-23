/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_STREAM_H
#define PROBEX_STREAM_H

#include "probex_sched.h"
#include "probex_protocol.h"

struct probex_vendor_tx_slot;
struct tunnel_reply;
struct tunnel_frame;

typedef enum {
    PROBEX_STREAM_PROFILE_NONE = 0,
    PROBEX_STREAM_PROFILE_COOPERATIVE,
    PROBEX_STREAM_PROFILE_TIMER_PREEMPT,
} probex_stream_profile_t;

typedef struct {
    const char *name;
    probex_rt_source_t rt_source;
    uint8_t tunnel;
    bool owns_debug_batch;
    bool (*allows_request)(const struct tunnel_frame *request);
    bool (*is_active)(void *ctx);
    bool (*has_ready_frame)(void *ctx);
    probex_status_t (*take_ready_frame)(void *ctx, struct probex_vendor_tx_slot *slot,
                                       struct tunnel_reply *reply);
    bool (*take_pending_reply)(void *ctx, struct tunnel_reply *reply);
    void (*abort)(void *ctx, probex_status_t status);
    void (*reset)(void *ctx);
    probex_stream_profile_t (*profile)(void *ctx);
    bool (*cdc_out_hold)(void *ctx);
#ifdef PROBEX_SCHED_AUDIT
    void (*audit_usb_irq)(void);
    void (*audit_usb_submit)(const uint8_t *frame, uint16_t length);
    void (*audit_usb_release)(void);
    void (*audit_read)(uint32_t *stats, bool clear);
    void (*audit_uart_read)(uint32_t *stats, bool clear);
#endif
} probex_stream_ops_t;

/** Register the sole foreground sampling stream.
 * @param[in] ops Static operations table.
 * @param[in] ctx Backend state.
 * @return True if there was no registered stream.
 */
bool probex_stream_register(const probex_stream_ops_t *ops, void *ctx);
/** Release a registration owned by the given operations and context.
 * @param[in] ops Registered operations.
 * @param[in] ctx Registered backend state.
 */
void probex_stream_unregister(const probex_stream_ops_t *ops, void *ctx);
bool probex_stream_is_active(void);
/** Report whether the active stream holds its debug batch across requests.
 * @return True while the stream owns the debug batch.
 */
bool probex_stream_owns_debug_batch(void);
/** Check whether the active stream permits the current tunnel request.
 * @param[in] request Decoded tunnel request.
 * @return True if the request may proceed to normal dispatch.
 */
bool probex_stream_allows_request(const struct tunnel_frame *request);
uint8_t probex_stream_tunnel(void);
probex_stream_profile_t probex_stream_profile(void);
bool probex_stream_cdc_out_hold(void);
const probex_rt_source_t *probex_stream_rt_source(void);
bool probex_stream_has_ready_frame(void);
probex_status_t probex_stream_take_ready_frame(struct probex_vendor_tx_slot *slot, struct tunnel_reply *reply);
bool probex_stream_take_pending_reply(struct tunnel_reply *reply);
void probex_stream_abort(probex_status_t status);
void probex_stream_reset(void);

#define PROBEX_STREAM_USB_AUDIT_COUNT 11U
#define PROBEX_STREAM_UART_AUDIT_COUNT 3U

#ifdef PROBEX_SCHED_AUDIT
void probex_stream_audit_usb_irq(void);
void probex_stream_audit_usb_submit(const uint8_t *frame, uint16_t length);
void probex_stream_audit_usb_release(void);
void probex_stream_audit_read(uint32_t stats[PROBEX_STREAM_USB_AUDIT_COUNT], bool clear);
void probex_stream_audit_uart_read(uint32_t stats[PROBEX_STREAM_UART_AUDIT_COUNT], bool clear);
#else
static inline void probex_stream_audit_usb_irq(void) {}
static inline void probex_stream_audit_usb_submit(const uint8_t *frame, uint16_t length)
{
    (void)frame;
    (void)length;
}
static inline void probex_stream_audit_usb_release(void) {}
static inline void probex_stream_audit_read(uint32_t stats[PROBEX_STREAM_USB_AUDIT_COUNT], bool clear)
{
    (void)stats;
    (void)clear;
}
static inline void probex_stream_audit_uart_read(uint32_t stats[PROBEX_STREAM_UART_AUDIT_COUNT], bool clear)
{
    (void)stats;
    (void)clear;
}
#endif

#endif
