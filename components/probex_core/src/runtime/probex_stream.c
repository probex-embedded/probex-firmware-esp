/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "probex_stream.h"

#include "probex_layout.h"

static const probex_stream_ops_t *volatile s_ops;
static void *s_ctx;
#ifdef PROBEX_SCHED_AUDIT
static const probex_stream_ops_t *s_audit_ops;
#endif

bool probex_stream_register(const probex_stream_ops_t *ops, void *ctx)
{
    if (ops == NULL || s_ops != NULL)
        return false;
    s_ctx = ctx;
    __atomic_signal_fence(__ATOMIC_RELEASE);
    s_ops = ops;
#ifdef PROBEX_SCHED_AUDIT
    if (ops->audit_read != NULL || ops->audit_uart_read != NULL)
        s_audit_ops = ops;
#endif
    return true;
}

void probex_stream_unregister(const probex_stream_ops_t *ops, void *ctx)
{
    if (ops != NULL && s_ops == ops && s_ctx == ctx)
        s_ops = NULL;
}

PROBER_DEBUG_RAMFUNC
bool probex_stream_is_active(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops != NULL && ops->is_active(s_ctx);
}

PROBER_DEBUG_RAMFUNC
bool probex_stream_owns_debug_batch(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops != NULL && ops->owns_debug_batch && ops->is_active(s_ctx);
}

PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os")))
bool probex_stream_allows_request(const struct tunnel_frame *request)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops == NULL || ops->allows_request == NULL || !ops->is_active(s_ctx) || ops->allows_request(request);
}

uint8_t probex_stream_tunnel(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops == NULL ? 0U : ops->tunnel;
}

PROBER_DEBUG_RAMFUNC
probex_stream_profile_t probex_stream_profile(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops == NULL ? PROBEX_STREAM_PROFILE_NONE : ops->profile(s_ctx);
}

PROBER_DEBUG_RAMFUNC
bool probex_stream_cdc_out_hold(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops != NULL && ops->cdc_out_hold != NULL && ops->cdc_out_hold(s_ctx);
}

PROBER_DEBUG_RAMFUNC
const probex_rt_source_t *probex_stream_rt_source(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops == NULL ? NULL : &ops->rt_source;
}

bool probex_stream_has_ready_frame(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops != NULL && ops->has_ready_frame != NULL && ops->has_ready_frame(s_ctx);
}

probex_status_t probex_stream_take_ready_frame(struct probex_vendor_tx_slot *slot, struct tunnel_reply *reply)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops != NULL && ops->take_ready_frame != NULL ?
        ops->take_ready_frame(s_ctx, slot, reply) : PROBER_STATUS_UNAVAILABLE;
}

bool probex_stream_take_pending_reply(struct tunnel_reply *reply)
{
    const probex_stream_ops_t *const ops = s_ops;
    return ops != NULL && ops->take_pending_reply != NULL && ops->take_pending_reply(s_ctx, reply);
}

void probex_stream_abort(probex_status_t status)
{
    const probex_stream_ops_t *const ops = s_ops;
    if (ops != NULL && ops->abort != NULL)
        ops->abort(s_ctx, status);
}

void probex_stream_reset(void)
{
    const probex_stream_ops_t *const ops = s_ops;
    if (ops == NULL)
        return;
    void *const ctx = s_ctx;
    if (ops->reset != NULL)
        ops->reset(ctx);
    probex_stream_unregister(ops, ctx);
}

#ifdef PROBEX_SCHED_AUDIT
PROBER_DEBUG_RAMFUNC
void probex_stream_audit_usb_irq(void)
{
    const probex_stream_ops_t *const ops = s_audit_ops;
    if (ops != NULL && ops->audit_usb_irq != NULL)
        ops->audit_usb_irq();
}

void probex_stream_audit_usb_submit(const uint8_t *frame, uint16_t length)
{
    const probex_stream_ops_t *const ops = s_audit_ops;
    if (ops != NULL && ops->audit_usb_submit != NULL)
        ops->audit_usb_submit(frame, length);
}

void probex_stream_audit_usb_release(void)
{
    const probex_stream_ops_t *const ops = s_audit_ops;
    if (ops != NULL && ops->audit_usb_release != NULL)
        ops->audit_usb_release();
}

void probex_stream_audit_read(uint32_t stats[PROBEX_STREAM_USB_AUDIT_COUNT], bool clear)
{
    if (s_audit_ops != NULL && s_audit_ops->audit_read != NULL) {
        s_audit_ops->audit_read(stats, clear);
    } else {
        for (unsigned i = 0; i < PROBEX_STREAM_USB_AUDIT_COUNT; ++i)
            stats[i] = 0U;
    }
}

void probex_stream_audit_uart_read(uint32_t stats[PROBEX_STREAM_UART_AUDIT_COUNT], bool clear)
{
    if (s_audit_ops != NULL && s_audit_ops->audit_uart_read != NULL) {
        s_audit_ops->audit_uart_read(stats, clear);
    } else {
        for (unsigned i = 0; i < PROBEX_STREAM_UART_AUDIT_COUNT; ++i)
            stats[i] = 0U;
    }
}
#endif
