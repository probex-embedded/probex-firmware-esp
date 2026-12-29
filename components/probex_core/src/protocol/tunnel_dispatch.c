/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_dispatch.h"
#ifdef PROBEX_ETH_P5
#include "p5_protocol.h"
#endif
#include "paced_trace.h"
#include "scan_overlay.h"
#include "tunnel_workspace.h"

#include <string.h>

#include "board_hal.h"
#include "debug_transport.h"
#include "probex_transport.h"
#include "probex_usb_latency.h"
#include "probex_vendor_tx_slots.h"
#include "tunnel_arm_protocol.h"
#include "probex_stream.h"
#include "tunnel_control.h"
#include "tunnel_jtag.h"
#include "tunnel_riscv_debug.h"
#include "tunnel_wch.h"
#include "tunnel_reset.h"
#include "arm_dap.h"
#include "arm_jtag.h"
#ifdef PROBEX_ENABLE_SPI0_DMA
#include "spi0_dma.h"
#include "tunnel_spi.h"
#endif
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
#include "tunnel_gpio.h"
#endif

tunnel_workspace_t g_tunnel_workspace;
static _Alignas(16) tunnel_parser_t s_parser;
static probex_session_t s_session;
static probex_vendor_tx_slot_t *s_pending_tx_slot;
static probex_bootloader_t s_pending_reboot;
typedef enum {
    KEEP_SESSION,
    RESET_AFTER_REPLY,
    FAULT_AFTER_REPLY,
} session_action_t;
static session_action_t s_pending_reset_session;
static bool s_pending_stream_reply;
static uint16_t s_stream_tag;
static uint16_t s_write_tag;
static uint8_t s_submitted_stream_opcode;
static uint8_t s_submitted_stream_tunnel;
static uint8_t s_submitted_opcode;
static bool s_submitted_stream_terminal;
static uint32_t s_submitted_nonce;
static bool s_paced_stream_just_serviced;
static bool s_fragment_waiting;
#ifdef PROBEX_ENABLE_SPI0_DMA
static probex_vendor_tx_slot_t *s_deferred_spi_slot;
static tunnel_reply_t *s_deferred_spi_reply;
static uint16_t s_deferred_spi_tag;
#endif

static void cancel_deferred_spi(void)
{
#ifdef PROBEX_ENABLE_SPI0_DMA
    if (s_deferred_spi_slot != NULL) {
        tunnel_spi_cancel();
        probex_vendor_tx_slot_release_build(s_deferred_spi_slot);
        s_deferred_spi_slot = NULL;
        s_deferred_spi_reply = NULL;
        s_deferred_spi_tag = 0U;
    }
#endif
}

/* Recovery runs after the active stream stops. Keep its code out of ILM. */
__attribute__((noinline))
static void reset_session_state(bool count_fault)
{
    uint32_t faults = s_session.session_faults;
#if PROBEX_ENABLE_RISCV && defined(PROBEX_JTAG_SBA_READ_CONTINUATION)
    (void)tunnel_riscv_debug_pause_memory_read();
#endif
#if PROBEX_ENABLE_RISCV && defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION)
    (void)tunnel_riscv_debug_pause_memory_write();
#endif
    cancel_deferred_spi();
#ifdef PROBEX_ETH_P5
    probex_p5_session_reset();
#endif
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
    tunnel_gpio_reset();
#endif
    probex_stream_reset();
    arm_dap_close_batch();
    tunnel_arm_release_swj_pins();
    tunnel_arm_native_forget();
    arm_jtag_forget();
    probex_board_target_reset_release();

    if (count_fault) {
        ++faults;
    }
    if (tunnel_riscv_debug_paced_sample_active())
        tunnel_riscv_debug_abort_stream(PROBER_STATUS_CANCELLED, 0U);
#ifdef PROBEX_ENABLE_SPI0_DMA
    probex_spi_close_all();
#endif
    debug_transport_release();
    tunnel_reset_abandon();
    tunnel_riscv_debug_invalidate();
    tunnel_parser_init(&s_parser);
    s_fragment_waiting = false;
    memset(&s_session, 0, sizeof(s_session));
    s_session.session_faults = faults;
    probex_vendor_tx_slots_cancel_pending();
    s_pending_tx_slot = NULL;
    s_pending_reboot = PROBEX_BOOTLOADER_NONE;
    s_pending_reset_session = KEEP_SESSION;
    s_pending_stream_reply = false;
    s_stream_tag = 0U;
    s_write_tag = 0U;
    s_submitted_stream_opcode = 0U;
    s_submitted_stream_terminal = false;
    s_submitted_nonce = 0U;
    s_paced_stream_just_serviced = false;
}

void probex_protocol_engine_init(void)
{
    debug_transport_init();
    tunnel_riscv_debug_invalidate();
    memset(&s_session, 0, sizeof(s_session));
    tunnel_parser_init(&s_parser);
    s_fragment_waiting = false;
    probex_vendor_tx_slots_init();
    s_pending_tx_slot = NULL;
    s_pending_reboot = PROBEX_BOOTLOADER_NONE;
    s_pending_reset_session = KEEP_SESSION;
    s_pending_stream_reply = false;
    s_stream_tag = 0U;
    s_write_tag = 0U;
    s_submitted_stream_opcode = 0U;
    s_submitted_stream_terminal = false;
    s_submitted_nonce = 0U;
    s_paced_stream_just_serviced = false;
}

#ifdef PROBEX_DUAL_TRANSPORT
bool probex_protocol_partial_frame(void)
{
    return s_parser.header_used != 0U;
}
#endif

void probex_protocol_engine_reset(void)
{
    reset_session_state(false);
    probex_transport_rx_flush();
}

PROBER_DEBUG_RAMFUNC
static probex_status_t make_status_reply(const tunnel_frame_t *request, tunnel_reply_t *reply, probex_status_t status)
{
    reply->opcode = request->opcode;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

static probex_status_t dispatch_control(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const probex_status_t status = tunnel_control_handle(session, request, reply);
    if (status == PROBER_STATUS_OK) {
        tunnel_reset_takeover(request);
        if (request->opcode == CONTROL_OP_HELLO) {
#ifdef PROBEX_ETH_P5
            probex_p5_session_reset();
#endif
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
            tunnel_gpio_reset();
#endif
            tunnel_arm_native_forget();
            tunnel_riscv_debug_invalidate();
            s_stream_tag = 0U;
            s_write_tag = 0U;
        }
    }
    return status;
}

#if PROBEX_ENABLE_RISCV
static probex_status_t dispatch_riscv_backend(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    return tunnel_riscv_debug_handle(session, request, reply);
}

static probex_status_t dispatch_riscv(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    if (arm_jtag_active())
        return make_status_reply(request, reply, PROBER_STATUS_RESOURCE_CONFLICT);
    if (request->opcode == RISCV_DEBUG_OP_RESET_TRANSACTION) {
        const debug_transport_type_t type = debug_transport_get_status().type;
        if (type == DEBUG_TRANSPORT_WCH_SDI || type == DEBUG_TRANSPORT_WCH_RVSWD)
            return make_status_reply(request, reply, PROBER_STATUS_UNSUPPORTED_OPCODE);
        if (tunnel_response_limit(session) < 18U)
            return make_status_reply(request, reply, PROBER_STATUS_OVERFLOW);
        return tunnel_reset_handle(request, reply);
    }
    return dispatch_riscv_backend(session, request, reply);
}
#endif

enum {
    TUNNEL_BEFORE_HELLO = 1U << 0,
    TUNNEL_RISCV_STREAMS = 1U << 1,
};

typedef struct tunnel_descriptor {
    probex_status_t (*handle)(probex_session_t *, const tunnel_frame_t *, tunnel_reply_t *);
    uint8_t major;
    uint8_t minor;
    uint8_t flags;
} tunnel_descriptor_t;

/* The array index is the wire tunnel ID, shared by enumeration and dispatch. */
static const tunnel_descriptor_t s_tunnels[] = {
    [PROBER_TUNNEL_CONTROL] = {
        dispatch_control, PROBER_PROTOCOL_MAJOR, PROBER_PROTOCOL_MINOR, TUNNEL_BEFORE_HELLO,
    },
    [PROBER_TUNNEL_RISCV_DEBUG] = {
#if PROBEX_ENABLE_RISCV
        dispatch_riscv, RISCV_DEBUG_TUNNEL_MAJOR, RISCV_DEBUG_TUNNEL_MINOR,
        TUNNEL_RISCV_STREAMS,
#else
        NULL, 0U, 0U, 0U,
#endif
    },
    [PROBER_TUNNEL_JTAG] = {tunnel_jtag_handle, JTAG_TUNNEL_MAJOR, JTAG_TUNNEL_MINOR, 0U},
    [PROBER_TUNNEL_ARM] = {
#if PROBEX_ENABLE_ARM
        tunnel_arm_handle, 1U, 3U, 0U,
#else
        NULL, 0U, 0U, 0U,
#endif
    },
    [PROBER_TUNNEL_WCH] = {
#if PROBEX_ENABLE_WCH
        tunnel_wch_handle, 1U, 0U, 0U,
#else
        NULL, 0U, 0U, 0U,
#endif
    },
    [PROBER_TUNNEL_CJTAG] = {
#if PROBEX_ENABLE_CJTAG
        tunnel_jtag_handle, JTAG_TUNNEL_MAJOR, JTAG_TUNNEL_MINOR, 0U,
#else
        NULL, 0U, 0U, 0U,
#endif
    },
#ifdef PROBEX_ENABLE_SPI0_DMA
    [PROBER_TUNNEL_SPI] = {tunnel_spi_handle, PROBEX_SPI_TUNNEL_MAJOR, PROBEX_SPI_TUNNEL_MINOR, 0U},
#endif
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
    [PROBER_TUNNEL_GPIO] = {tunnel_gpio_handle, 1U, 1U, 0U},
#endif
};

#if PROBEX_ENABLE_CUSTOM_TUNNELS
/* Board/port extension hooks for peripheral tunnels 0x06+ (UART/SPI/I2C/CAN/PWM/ADC/DAC). */
typedef probex_status_t (*probex_custom_tunnel_handler_t)(probex_session_t *, const tunnel_frame_t *, tunnel_reply_t *);
probex_custom_tunnel_handler_t probex_custom_tunnel_find(uint8_t id, uint8_t *major, uint8_t *minor, uint8_t *flags);
uint16_t probex_custom_tunnel_enum(uint8_t *record, uint8_t *count);
#endif

static inline const tunnel_descriptor_t *find_tunnel(uint8_t id)
{
    return id < sizeof(s_tunnels) / sizeof(s_tunnels[0]) ? &s_tunnels[id] : NULL;
}

uint16_t tunnel_enum_body(uint8_t *body)
{
    uint8_t count = 0U;
    uint8_t *record = body + 1U;
    for (uint8_t id = 0U; id < sizeof(s_tunnels) / sizeof(s_tunnels[0]); ++id) {
        const tunnel_descriptor_t *tunnel = &s_tunnels[id];
        if (tunnel->handle != NULL) {
            *record++ = id;
            *record++ = tunnel->major;
            *record++ = tunnel->minor;
            ++count;
        }
    }
#if PROBEX_ENABLE_CUSTOM_TUNNELS
    record += probex_custom_tunnel_enum(record, &count);
#endif
    body[0] = count;
    return (uint16_t)(record - body);
}

/* The trace build keeps the ISR and vendor IN hot paths in ILM. Request
 * dispatch can run from XIP since it is outside the measured frame loop. */
#if !PROBEX_PACED_TRACE
PROBER_DEBUG_RAMFUNC
#endif
probex_status_t tunnel_dispatch_request(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const tunnel_descriptor_t *tunnel = find_tunnel(request->tunnel_id);
#if PROBEX_ENABLE_CUSTOM_TUNNELS
    tunnel_descriptor_t custom;
    if (request->tunnel_id > PROBER_TUNNEL_CJTAG &&
        (tunnel == NULL || tunnel->handle == NULL)) {
        custom.handle = probex_custom_tunnel_find(request->tunnel_id, &custom.major, &custom.minor, &custom.flags);
        if (custom.handle != NULL) {
            tunnel = &custom;
        }
    }
#endif
    const uint8_t flags = tunnel != NULL ? tunnel->flags : 0U;
    const bool is_write_fragment = request->flags == PROBER_FRAME_STREAM &&
        (flags & TUNNEL_RISCV_STREAMS) != 0U && request->opcode == RISCV_DEBUG_OP_WRITE_MEMORY_STREAM &&
        request->tag == s_write_tag;

    reply->body_length = 0U;
    reply->deferred = false;
    if (request->tag == 0U || (request->instance != 0U && request->tunnel_id != PROBER_TUNNEL_SPI &&
        request->tunnel_id != PROBER_TUNNEL_GPIO) ||
        (request->flags != PROBER_FRAME_REQUEST && !is_write_fragment))
        return make_status_reply(request, reply, PROBER_STATUS_INVALID_ARGUMENT);

    if ((flags & TUNNEL_BEFORE_HELLO) == 0U && !session->hello_complete)
        return make_status_reply(request, reply, PROBER_STATUS_INVALID_STATE);
    if (!probex_stream_allows_request(request) || !tunnel_reset_request_allowed(request))
        return make_status_reply(request, reply, PROBER_STATUS_BUSY);

#ifdef PROBEX_ETH_P5
    /* Reset operations must first close any temporary SWJ or MEM-AP lease. */
    if (request->tunnel_id == P5_GPIO_TUNNEL && request->opcode != P5_GPIO_RESET && tunnel && tunnel->handle)
        return tunnel->handle(session, request, reply);
#endif
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
    /* GPIO requests don't change SWJ pins or DAP batch state. */
    if (request->tunnel_id == PROBER_TUNNEL_GPIO)
        return tunnel_gpio_handle(session, request, reply);
    if (g_probex_gpio_leased != 0U) {
        if (tunnel_gpio_running() && request->tunnel_id != PROBER_TUNNEL_CONTROL)
            return make_status_reply(request, reply, PROBER_STATUS_BUSY);
        if (request->tunnel_id == PROBER_TUNNEL_RISCV_DEBUG &&
             (request->opcode == RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP ||
              request->opcode == RISCV_DEBUG_OP_PERIODIC_REGION_DUMP ||
              request->opcode == RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP))
            return make_status_reply(request, reply, PROBER_STATUS_BUSY);
    }
#endif

#if PROBEX_ENABLE_RISCV && defined(PROBEX_JTAG_SBA_READ_CONTINUATION)
    /* A different host request may select a new TAP or touch SBDATA0. End
     * the saved SBA prefetch first. A later chunk can restart by address. */
    const probex_status_t cleanup = tunnel_riscv_debug_pause_memory_read();
    if (cleanup != PROBER_STATUS_OK) {
        tunnel_riscv_debug_abort_stream(cleanup, 0U);
        return make_status_reply(request, reply, cleanup);
    }
#endif
#if PROBEX_ENABLE_RISCV && defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION)
    if (request->tunnel_id != PROBER_TUNNEL_RISCV_DEBUG || request->opcode != RISCV_DEBUG_OP_WRITE_MEMORY_STREAM) {
        const probex_status_t write_cleanup = tunnel_riscv_debug_pause_memory_write();
        if (write_cleanup != PROBER_STATUS_OK) {
            return make_status_reply(request, reply, write_cleanup);
        }
    }
#endif
    const bool owns_debug_batch = probex_stream_owns_debug_batch();
    if (!owns_debug_batch) {
        if (tunnel_arm_memory_kind(request) == TUNNEL_ARM_MEMORY_NONE)
            arm_dap_close_batch();
        if (request->tunnel_id != PROBER_TUNNEL_ARM || request->opcode != ARM_OP_SWJ_PINS)
            tunnel_arm_release_swj_pins();
    }
    if (tunnel == NULL || tunnel->handle == NULL)
        return make_status_reply(request, reply, PROBER_STATUS_UNAVAILABLE);
#ifdef PROBEX_ENABLE_SPI0_DMA
    if (!owns_debug_batch && request->tunnel_id >= PROBER_TUNNEL_RISCV_DEBUG && request->tunnel_id <= PROBER_TUNNEL_CJTAG &&
        probex_spi_clock_hz(0U) != 0U) {
        make_status_reply(request, reply, PROBER_STATUS_RESOURCE_CONFLICT);
        reply->body[0] = PROBER_TUNNEL_SPI;
        reply->body[1] = 0U;
        reply->body_length = 2U;
        return PROBER_STATUS_RESOURCE_CONFLICT;
    }
#endif
#ifdef PROBEX_ENGINE_OVERLAY
    /* Complete the preceding batch before changing engines. The handler
     * can independently change wire images without replacing its caller. */
    if (request->tunnel_id == PROBER_TUNNEL_ARM || request->tunnel_id == PROBER_TUNNEL_RISCV_DEBUG) {
        const debug_engine_t engine = request->tunnel_id == PROBER_TUNNEL_ARM ? DEBUG_ENGINE_ARM : DEBUG_ENGINE_RISCV;
        if (!debug_engine_enter(engine))
            return make_status_reply(request, reply, PROBER_STATUS_BUSY);
        const probex_status_t status = probex_transport_protocol_reset_pending()
            ? make_status_reply(request, reply, PROBER_STATUS_CANCELLED)
            : tunnel->handle(session, request, reply);
        debug_engine_leave();
        return status;
    }
#endif
    return tunnel->handle(session, request, reply);
}

PROBER_DEBUG_RAMFUNC
static bool autonomous_stream_opcode(uint8_t opcode)
{
    return opcode == RISCV_DEBUG_OP_READ_MEMORY_STREAM || opcode == RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP || opcode == RISCV_DEBUG_OP_PERIODIC_REGION_DUMP ||
           opcode == RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP;
}

PROBER_DEBUG_RAMFUNC
static bool submit_pending_frame(void)
{
    session_action_t reset_session;

    if ((s_pending_tx_slot == NULL) || !probex_transport_tx_ready()) {
        return true;
    }
    /* Read while PENDING is still ours; submit may complete synchronously and
     * free/reuse the slot. USB readiness blocks an unconsumed abandonment event,
     * so this scalar always identifies the transfer that generated that event. */
    const uint8_t *frame = probex_vendor_tx_slot_frame(s_pending_tx_slot);
    if (frame == NULL) {
        /* A reset/disconnect IRQ may invalidate the slot after readiness. */
        return false;
    }
#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
    const unsigned frames = probex_vendor_tx_slot_frame_count(s_pending_tx_slot);
#else
    const unsigned frames = 1U;
#endif
    const bool stream_more = s_pending_stream_reply && (frame[1] & PROBER_FRAME_MORE) != 0U;
    const uint8_t opcode = frame[6];
    const uint8_t stream_opcode = stream_more ? opcode : 0U;
    const uint8_t stream_tunnel = frame[0];
    if (!probex_transport_submit_slot(s_pending_tx_slot, s_pending_reboot)) {
        return false;
    }
    s_submitted_stream_opcode = stream_opcode;
    s_submitted_stream_tunnel = stream_tunnel;
    s_submitted_opcode = opcode;
    s_submitted_stream_terminal = s_pending_stream_reply && !stream_more;
    s_submitted_nonce = s_session.nonce;
    s_pending_tx_slot = NULL;
    reset_session = s_pending_reset_session;
    s_pending_reboot = PROBEX_BOOTLOADER_NONE;
    s_pending_reset_session = KEEP_SESSION;
    s_session.tx_frames += frames;
    if (reset_session != KEEP_SESSION) {
        reset_session_state(reset_session == FAULT_AFTER_REPLY);
    }
    return true;
}

/* Only pipeline operations that stay on the previous wire. A tunnel ID
 * alone is insufficient: Arm can select SWD or JTAG and control can
 * configure, release, reset or attach a new session. Unknown or split
 * headers wait before the parser consumes any part of the next command. */
static bool same_wire_request(const uint8_t *data, size_t available)
{
    /* A wrapped MEM_WRITE can leave a complete header in the parser.
     * The next span starts with payload, so classify it by the saved header.
     * Keep the TX drain barrier for partial headers and changes of operation. */
    if (s_parser.header_used == PROBER_FRAME_HEADER_SIZE &&
        s_submitted_stream_tunnel == PROBER_TUNNEL_ARM &&
        s_submitted_opcode == ARM_OP_MEM_WRITE &&
        s_parser.frame_bytes[0] == PROBER_TUNNEL_ARM &&
        s_parser.frame_bytes[1] == PROBER_FRAME_REQUEST &&
        probex_load_le16(s_parser.frame_bytes + 2U) != 0U &&
        s_parser.frame_bytes[6] == ARM_OP_MEM_WRITE &&
        s_parser.frame_bytes[7] == 0U)
        return true;
    if (s_parser.header_used || available < PROBER_FRAME_HEADER_SIZE ||
        data[0] != s_submitted_stream_tunnel)
        return false;
    const uint8_t op = data[6];
    switch (data[0]) {
    case PROBER_TUNNEL_RISCV_DEBUG:
        return op != RISCV_DEBUG_OP_RESET_TRANSACTION;
    case PROBER_TUNNEL_JTAG:
    case PROBER_TUNNEL_CJTAG:
        return op == JTAG_OP_EXECUTE && s_submitted_opcode == JTAG_OP_EXECUTE;
    case PROBER_TUNNEL_WCH:
        return true; /* SDI register operations require a configured SDI owner. */
    case PROBER_TUNNEL_ARM:
        if ((op == ARM_OP_RTT_STREAM || op == ARM_OP_SAMPLE_STREAM) && s_submitted_opcode == op)
            return true;
        if (op == ARM_OP_MEM_READ || op == ARM_OP_MEM_WRITE)
            return s_submitted_opcode == ARM_OP_MEM_READ || s_submitted_opcode == ARM_OP_MEM_WRITE;
        return op == ARM_OP_RTT && (s_submitted_opcode == ARM_OP_RTT || s_submitted_opcode == ARM_OP_STRICT_DUMP);
    default:
        return false;
    }
}

static __attribute__((noinline)) void abandon_undelivered_frame(void)
{
    /* USB retains the submitted slot until the hardware completion. A late
     * host still receives that reply. A terminal reply needs no second one. */
    if (s_submitted_stream_terminal) {
        return;
    }
    if (s_submitted_stream_opcode == 0U) {
        probex_protocol_engine_reset();
        return;
    }

    if (s_submitted_nonce == s_session.nonce) {
        if (s_submitted_stream_tunnel == probex_stream_tunnel() && probex_stream_is_active()) {
            probex_stream_abort(PROBER_STATUS_TIMEOUT);
        } else if (tunnel_riscv_debug_stream_active() && !tunnel_riscv_debug_stream_abort_pending()) {
            tunnel_riscv_debug_abort_stream(PROBER_STATUS_TIMEOUT, s_submitted_stream_opcode);
        }
    }
    s_submitted_stream_opcode = 0U;
}

PROBER_DEBUG_RAMFUNC
static bool queue_response_frame(probex_vendor_tx_slot_t *slot, tunnel_reply_t *reply, uint8_t tunnel_id, uint8_t response_flags, uint16_t tag, probex_bootloader_t reboot,
                                 session_action_t reset_session, bool stream_reply)
{
    const uint16_t response_limit = tunnel_response_limit(&s_session);

    if (s_pending_tx_slot != NULL) {
        probex_vendor_tx_slot_release_build(slot);
        return false;
    }
    if (reply->body_length > response_limit) {
        reply->status = PROBER_STATUS_OVERFLOW;
        reply->body_length = 0U;
        response_flags = (uint8_t)((response_flags | PROBER_FRAME_ERROR) & ~PROBER_FRAME_MORE);
        if ((response_flags & PROBER_FRAME_CLASS_MASK) == PROBER_FRAME_STREAM && tunnel_riscv_debug_stream_active()) {
            uint8_t opcode = reply->opcode;
            tunnel_riscv_debug_abort_stream(PROBER_STATUS_OVERFLOW, 0U);
            (void)tunnel_riscv_debug_stream_continue(reply);
            reply->opcode = opcode;
            reply->status = PROBER_STATUS_OVERFLOW;
            reply->body_length = 0U;
        }
    }
    if (!probex_vendor_tx_slot_queue(slot, tunnel_id, response_flags, tag)) {
        probex_vendor_tx_slot_release_build(slot);
        return false;
    }
    s_pending_tx_slot = slot;
    if (tunnel_id == PROBER_TUNNEL_RISCV_DEBUG && reply->opcode == RISCV_DEBUG_OP_PERIODIC_REGION_DUMP)
        paced_trace_event(PACED_TRACE_QUEUED, reply->body_length);
    s_pending_stream_reply = stream_reply;
    s_pending_reboot = reboot;
    s_pending_reset_session = reset_session;
    return true;
}

#ifdef PROBEX_ENABLE_SPI0_DMA
static bool service_deferred_spi(void (*sample_poll)(bool wait))
{
    if (s_deferred_spi_slot == NULL)
        return false;
    if (sample_poll != NULL)
        sample_poll(false);
    tunnel_reply_t *const reply = s_deferred_spi_reply;
    const probex_status_t status = tunnel_spi_poll(reply);
    if (status == PROBER_STATUS_BUSY)
        return true;

    probex_vendor_tx_slot_t *const slot = s_deferred_spi_slot;
    const uint16_t tag = s_deferred_spi_tag;
    s_deferred_spi_slot = NULL;
    s_deferred_spi_reply = NULL;
    s_deferred_spi_tag = 0U;
    reply->deferred = false;
    if (status != PROBER_STATUS_OK)
        reply->body_length = 0U;
    const uint8_t flags = (uint8_t)(PROBER_FRAME_RESPONSE |
        (status == PROBER_STATUS_OK ? 0U : PROBER_FRAME_ERROR));
    if (queue_response_frame(slot, reply, PROBER_TUNNEL_SPI, flags, tag,
                             PROBEX_BOOTLOADER_NONE, KEEP_SESSION, false) &&
        submit_pending_frame())
        return true;
    reset_session_state(true);
    probex_transport_rx_flush();
    return true;
}
#endif

/* Only the foreground calls this, with no request in dispatch. A partial
 * RX frame needs its assembly bytes, so lend the idle command workspace
 * instead. A deferred SPI transaction retains that workspace through reap. */
static void prefetch_samples(void)
{
    if (s_fragment_waiting)
        return;
#ifdef PROBEX_ENABLE_SPI0_DMA
    if (s_deferred_spi_slot != NULL)
        return;
#endif
    tunnel_riscv_debug_prefetch_samples(s_parser.header_used ? &g_tunnel_workspace.sample : &s_parser.sample);
}

static PROBER_DEBUG_RAMFUNC __attribute__((noinline)) bool service_stream_frame(void (*sample_poll)(bool wait))
{
    const bool registered = probex_stream_is_active();
    const uint8_t tunnel = registered ? probex_stream_tunnel() : PROBER_TUNNEL_RISCV_DEBUG;
    if (registered ? !probex_stream_has_ready_frame() :
        (!tunnel_riscv_debug_stream_abort_pending() && !tunnel_riscv_debug_stream_ready()))
        return false;

    if (sample_poll != NULL)
        sample_poll(true);

    probex_vendor_tx_slot_t *slot;
    tunnel_reply_t *reply = probex_vendor_tx_slot_acquire(&slot);
    if (reply == NULL) {
        if (!registered)
            prefetch_samples();
        return false;
    }
    const probex_status_t status = registered ? probex_stream_take_ready_frame(slot, reply) : tunnel_riscv_debug_stream_continue(reply);
    const bool write_completion = tunnel == PROBER_TUNNEL_RISCV_DEBUG && reply->opcode == RISCV_DEBUG_OP_WRITE_MEMORY_STREAM;
    uint8_t flags = write_completion ? PROBER_FRAME_RESPONSE : PROBER_FRAME_STREAM;
    const uint16_t tag = write_completion ? s_write_tag : s_stream_tag;
    if (status != PROBER_STATUS_OK)
        flags |= PROBER_FRAME_ERROR;
    else if (registered ? probex_stream_is_active() : tunnel_riscv_debug_stream_active())
        flags |= PROBER_FRAME_MORE;
    if (sample_poll != NULL)
        sample_poll(true);

    if (queue_response_frame(slot, reply, tunnel,
                             flags, tag, PROBEX_BOOTLOADER_NONE, KEEP_SESSION, true)) {
        /* The queued slot owns its bytes across the sampling slice. */
        if (sample_poll != NULL)
            sample_poll(true);
        if (submit_pending_frame())
            return true;
    }
    reset_session_state(true);
    probex_transport_rx_flush();
    return true;
}


#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
/* A successful USB handoff leaves the other TX slot available. Only
 * continue with complete, independent raw requests. Each still crosses
 * the normal parser, dispatch gates and reply queue with its own tag. */
static inline bool cjtag_raw_ready(const uint8_t *data, size_t available)
{
    tunnel_wire_header_t next;
    if (!tunnel_frame_peek_header(data, available, &next) || next.tunnel_id != PROBER_TUNNEL_CJTAG ||
        next.opcode != JTAG_OP_EXECUTE || next.flags != PROBER_FRAME_REQUEST || next.instance || !next.tag ||
        next.body_length < 4U) {
        return false;
    }
    const uint8_t *body = data + PROBER_FRAME_HEADER_SIZE;
    const unsigned bits = probex_load_le16(body + 1U);
    /* At most 250 us of planned wire time per additional dispatch.
     * Four TCKC periods per symbol cover extended turnaround slots. */
    return !body[0] && bits && bits <= 256U && next.body_length == 3U + (bits + 3U) / 4U &&
           bits * 16000U <= debug_transport_get_status().clock_hz;
}

static inline bool cjtag_raw_queued(void)
{
    uint8_t *data;
    const size_t available = probex_transport_rx_peek(&data);
    return cjtag_raw_ready(data, available);
}

/* Only use a complete second request in the same borrowed RX span.
 * Send after two replies so a sliding four-tag host can refill immediately. */
PROBER_DEBUG_RAMFUNC
static bool cjtag_pair_replies(probex_vendor_tx_slot_t *slot, const uint8_t *data, size_t available, size_t *consumed)
{
    tunnel_reply_t *tail = &g_tunnel_workspace.scan_reply;
    tunnel_frame_t second;
    size_t used;
    if (tunnel_parser_push_bytes(&s_parser, data, available, &used, &second) != TUNNEL_PARSER_FRAME_READY ||
        second.body != data + PROBER_FRAME_HEADER_SIZE) {
        return false;
    }
    ++s_session.rx_frames;
    (void)tunnel_dispatch_request(&s_session, &second, tail);
    *consumed += used;
    return probex_vendor_tx_slot_append(slot, PROBER_TUNNEL_CJTAG, second.tag, tail);
}
#endif

PROBER_DEBUG_RAMFUNC
void probex_protocol_engine_poll(void (*sample_poll)(bool wait))
{
    tunnel_frame_t request;
#ifdef PROBEX_TCP_READ_SLOT
    bool advanced_read = false;
#endif
    tunnel_parser_result_t parser_result;
    probex_status_t status;
    probex_vendor_tx_slot_t *slot;
    tunnel_reply_t *reply;
    uint8_t *rx_data;
    size_t rx_available;
    size_t rx_consumed;
    bool rx_frame_borrowed;
    uint8_t response_flags;
    uint8_t request_opcode;
#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
    unsigned raw_handoffs = 0U;
#endif

    if (probex_transport_protocol_reset_pending() && probex_transport_take_protocol_reset_request()) {
        probex_protocol_engine_reset();
    }
#ifdef PROBEX_ENABLE_GPIO_TUNNEL
    if (g_probex_gpio_leased != 0U)
        tunnel_gpio_poll();
#endif
    if (probex_transport_take_tx_abandoned()) {
        abandon_undelivered_frame();
    }
    const bool paced = probex_stream_is_active();
    if (!paced)
        sample_poll = NULL;
    if (sample_poll != NULL)
        sample_poll(false);

    tunnel_reset_poll();
    if (sample_poll != NULL)
        sample_poll(s_pending_tx_slot != NULL);

    if (!submit_pending_frame()) {
        reset_session_state(true);
        probex_transport_rx_flush();
        return;
    }
    if (s_pending_tx_slot != NULL) {
        if (!paced)
            prefetch_samples();
        return;
    }
#ifdef PROBEX_ENABLE_SPI0_DMA
    if (service_deferred_spi(sample_poll))
        return;
#endif
    if (sample_poll != NULL)
        sample_poll(false);

    /* Timed samples have a finite slot deadline. Give them the first turn,
     * then let USB OUT dispatch a command, including cancellation. */
    const bool stream_checked = paced && !s_paced_stream_just_serviced;
    if (stream_checked && service_stream_frame(sample_poll)) {
        s_paced_stream_just_serviced = true;
        return;
    }
    s_paced_stream_just_serviced = false;
    if (sample_poll != NULL)
        sample_poll(false);

    while ((rx_available = probex_transport_rx_peek(&rx_data)) != 0U) {
#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
        /* The last strict frame unregisters the producer before TX releases
         * its DLM. Leave RX untouched until completion. While active, the
         * stream gate still admits RTT, stop and reset requests. */
        if (!paced && probex_vendor_tx_has_bound_frame())
            return;
#endif
        if (!same_wire_request(rx_data, rx_available) && !probex_transport_tx_drained()) {
            /* Keep polling acquisition and TX, but do not let the producer
             * continually put another frame ahead of a waiting command. */
            s_paced_stream_just_serviced = paced;
            return;
        }
        if (tunnel_riscv_debug_stream_abort_pending()) {
            /* The report the host is owed goes out before any new request is
             * dispatched, so a host that starts a new stream instead of
             * draining learns what happened to the previous one rather than
             * reading the report as the answer to the new request. */
            break;
        }
        if (tunnel_riscv_debug_sample_buffered()) {
            /* Direct frames borrow RX and leave the sample in the parser.
             * Before assembling a fragment or dispatching a reassembled
             * request, publish the sample and reserve the next RX turn. */
            tunnel_wire_header_t wire;
            if (s_parser.header_used || !tunnel_frame_peek_header(rx_data, rx_available, &wire)) {
                s_fragment_waiting = true;
                break;
            }
        }
        s_fragment_waiting = false;
        parser_result = tunnel_parser_push_bytes(&s_parser, rx_data, rx_available, &rx_consumed, &request);
        rx_frame_borrowed = (parser_result == TUNNEL_PARSER_FRAME_READY) && (request.body == rx_data + PROBER_FRAME_HEADER_SIZE);
        if (!rx_frame_borrowed) {
            probex_transport_rx_consume(rx_consumed);
        }
        if (parser_result == TUNNEL_PARSER_SESSION_FAULT) {
            /* A malformed frame tears the session down, but the host still
             * owes a response for whatever it submitted: answer with one
             * control-tunnel error frame (opcode 0x00 is not a valid control
             * opcode, marking this as session-level framing feedback) before
             * the reset, instead of leaving the host to time out and then
             * trip over the post-reset INVALID_STATE. */
            reply = probex_vendor_tx_slot_acquire(&slot);
            if (reply != NULL) {
                reply->opcode = 0U;
                reply->status = PROBER_STATUS_LENGTH_MISMATCH;
                reply->body_length = 0U;
                if (queue_response_frame(slot, reply, PROBER_TUNNEL_CONTROL, PROBER_FRAME_RESPONSE | PROBER_FRAME_ERROR, 0U, PROBEX_BOOTLOADER_NONE, FAULT_AFTER_REPLY, false) &&
                    submit_pending_frame()) {
                    probex_transport_rx_flush();
                    return;
                }
            }
            reset_session_state(true);
            probex_transport_rx_flush();
            return;
        }
        if (parser_result != TUNNEL_PARSER_FRAME_READY) {
            if (sample_poll != NULL)
                sample_poll(false);
            continue;
        }

#ifdef PROBEX_TCP_READ_SLOT
        const bool tcp_read = request.tunnel_id == PROBER_TUNNEL_RISCV_DEBUG &&
                              request.opcode == RISCV_DEBUG_OP_READ_MEMORY_SBA &&
                              !probex_transport_usb_owned();
        reply = tcp_read ? probex_vendor_tx_slot_acquire_tcp_read(&slot) : probex_vendor_tx_slot_acquire(&slot);
#else
        reply = probex_vendor_tx_slot_acquire(&slot);
#endif
        if (reply == NULL) {
            reset_session_state(true);
            probex_transport_rx_flush();
            return;
        }
        ++s_session.rx_frames;
        probex_usb_latency_mark(PROBEX_USB_PARSED, NULL);
        request_opcode = request.opcode;
        const tunnel_arm_memory_kind_t arm_memory = tunnel_arm_memory_kind(&request);
        s_session.arm_memory_queued = arm_memory != TUNNEL_ARM_MEMORY_NONE;
        /* A short error closes the write window even if a dispatch gate
         * rejected it before the write handler ran. Its queued tails owe no reply. */
        const tunnel_descriptor_t *tunnel = find_tunnel(request.tunnel_id);
        const bool supports_streams = tunnel != NULL && (tunnel->flags & TUNNEL_RISCV_STREAMS) != 0U;
        const bool write_stream = supports_streams && request_opcode == RISCV_DEBUG_OP_WRITE_MEMORY_STREAM;
        const bool write_continuation = write_stream && request.flags == PROBER_FRAME_STREAM;
        if (write_stream && request.flags == PROBER_FRAME_REQUEST && tunnel_riscv_debug_write_stream_active()) {
            status = make_status_reply(&request, reply, PROBER_STATUS_BUSY);
        } else if (write_continuation && request.tag == s_write_tag &&
            tunnel_riscv_debug_discard_write_fragment(&request)) {
            reply->deferred = true;
            status = PROBER_STATUS_OK;
        } else {
            probex_usb_latency_mark(PROBEX_USB_DISPATCH, NULL);
            status = tunnel_dispatch_request(&s_session, &request, reply);
#ifdef PROBEX_USB_STOP_TRACE
            probex_usb_stop_reply(request.tunnel_id, request.opcode, request.tag);
#else
            probex_usb_latency_mark(PROBEX_USB_REPLY, NULL);
#endif
            if (write_stream && (request.flags == PROBER_FRAME_REQUEST ||
                                (write_continuation && request.tag == s_write_tag))) {
                if (request.flags == PROBER_FRAME_REQUEST && status != PROBER_STATUS_BUSY) {
                    s_write_tag = request.tag;
                }
                if (status != PROBER_STATUS_OK && status != PROBER_STATUS_BUSY && reply->body_length == 0U) {
                    tunnel_riscv_debug_reject_write_window();
                }
            }
        }
        s_session.arm_memory_queued = false;
#if PROBEX_ENABLE_RISCV && defined(PROBEX_JTAG_FRAME_DMA) && defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION)
        while (rx_frame_borrowed && write_stream && !paced && status == PROBER_STATUS_OK && reply->deferred &&
               request.tunnel_id == PROBER_TUNNEL_RISCV_DEBUG && tunnel_riscv_debug_write_stream_active()) {
            /* One receipt per checked window. Keep its build slot while
             * adjacent, complete fragments are already in the RX queue.
             * A direct borrow guarantees that the parser is empty. Leave
             * unrelated, split or malformed frames for the normal parser. */
            request.body = NULL;
            rx_available = probex_transport_rx_advance(rx_consumed, &rx_data);
            if (rx_available == 0U || probex_transport_protocol_reset_pending()) {
                probex_vendor_tx_slot_release_build(slot);
                return;
            }
            tunnel_wire_header_t next;
            if (tunnel_riscv_debug_stream_abort_pending() ||
                !tunnel_frame_peek_header(rx_data, rx_available, &next) || next.tunnel_id != request.tunnel_id ||
                next.instance != 0U || next.flags != PROBER_FRAME_STREAM || next.opcode != request_opcode ||
                next.tag != s_write_tag) {
                rx_frame_borrowed = false;
                break;
            }
            request.flags = next.flags;
            request.body = rx_data + PROBER_FRAME_HEADER_SIZE;
            request.body_length = next.body_length;
            rx_consumed = PROBER_FRAME_HEADER_SIZE + next.body_length;
            ++s_session.rx_frames;
            status = tunnel_dispatch_request(&s_session, &request, reply);
            if (status != PROBER_STATUS_OK && status != PROBER_STATUS_BUSY && reply->body_length == 0U) {
                tunnel_riscv_debug_reject_write_window();
            }
        }
#endif
#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
        if ((s_session.selected_options & PROBER_OPTION_CJTAG_IN_PAIR) && !paced && rx_frame_borrowed &&
            request.tunnel_id == PROBER_TUNNEL_CJTAG && request_opcode == JTAG_OP_EXECUTE &&
            status == PROBER_STATUS_OK && !reply->deferred && request.body_length >= 3U &&
            raw_handoffs < 3U && rx_available > rx_consumed && !probex_transport_protocol_reset_pending() &&
            probex_load_le16(request.body + 1U) <= 256U &&
            cjtag_raw_ready(rx_data + rx_consumed, rx_available - rx_consumed)) {
            if (!cjtag_pair_replies(slot, rx_data + rx_consumed, rx_available - rx_consumed, &rx_consumed)) {
                probex_vendor_tx_slot_release_build(slot);
                reset_session_state(true);
                probex_transport_rx_flush();
                return;
            }
            ++raw_handoffs;
        }
#endif
        if (rx_frame_borrowed) {
            /* The borrowed payload was valid through dispatch only. Release
             * the ring span before any response can yield to USB hardware. */
            request.body = NULL;
            probex_transport_rx_consume(rx_consumed);
        }
        /* The USB controller can fill the next receive slot during SWD.
         * Check the FIFO only after releasing the current frame. */
        if (request.tunnel_id != PROBER_TUNNEL_GPIO && !probex_stream_owns_debug_batch()) {
            if (status != PROBER_STATUS_OK) {
                arm_dap_close_batch();
                if (arm_memory != TUNNEL_ARM_MEMORY_NONE)
                    probex_board_debug_pins_clear_park();
            } else if (arm_memory != TUNNEL_ARM_MEMORY_NONE && !tunnel_arm_memory_queued(arm_memory)) {
                arm_dap_finish_batch();
            }
        }
        if ((status == PROBER_STATUS_OK) && reply->deferred) {
#ifdef PROBEX_ENABLE_SPI0_DMA
            if (request.tunnel_id == PROBER_TUNNEL_SPI && tunnel_spi_deferred()) {
                /* Keep the response slot and its body stable through DMA. */
                s_deferred_spi_slot = slot;
                s_deferred_spi_reply = reply;
                s_deferred_spi_tag = request.tag;
                return;
            }
#endif
            /* USB OUT DMA can receive the next write fragment while the
             * foreground services the other peripherals between fragments. */
            probex_vendor_tx_slot_release_build(slot);
            if ((supports_streams && autonomous_stream_opcode(request_opcode)) ||
                probex_stream_tunnel() == request.tunnel_id)
                s_stream_tag = request.tag;
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
            /* A received continuation can already be staged in the other
             * bank. Give it the next turn without returning to the main loop. */
            if (write_stream && !paced && probex_transport_rx_peek(&rx_data) != 0U) {
                continue;
            }
#endif
            return;
        }
        const bool stream_data = supports_streams &&
                                 status == PROBER_STATUS_OK && autonomous_stream_opcode(request_opcode);
        const bool write_receipt = write_stream && reply->body_length == 8U;
        if (stream_data || (status == PROBER_STATUS_OK && request.tunnel_id == PROBER_TUNNEL_ARM &&
                            (request_opcode == ARM_OP_RTT_STREAM || request_opcode == ARM_OP_SAMPLE_STREAM) &&
                            request.body_length != 0U)) {
            s_stream_tag = request.tag;
        }
        response_flags = stream_data ? PROBER_FRAME_STREAM : PROBER_FRAME_RESPONSE;
        if (status != PROBER_STATUS_OK) {
            response_flags |= PROBER_FRAME_ERROR;
        } else if (stream_data && tunnel_riscv_debug_stream_active()) {
            response_flags |= PROBER_FRAME_MORE;
        }
        if (!queue_response_frame(slot, reply, request.tunnel_id, response_flags, request.tag, s_session.reboot_after_response,
                                  s_session.reset_after_response ? RESET_AFTER_REPLY : KEEP_SESSION, stream_data || write_receipt) ||
            !submit_pending_frame()) {
            reset_session_state(true);
            probex_transport_rx_flush();
            return;
        }
        s_session.reboot_after_response = PROBEX_BOOTLOADER_NONE;
        s_session.reset_after_response = false;
#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
        if (request.tunnel_id == PROBER_TUNNEL_CJTAG && request_opcode == JTAG_OP_EXECUTE && rx_frame_borrowed &&
            !paced && status == PROBER_STATUS_OK && !s_pending_tx_slot && raw_handoffs < 3U &&
            (rx_available > rx_consumed || (s_session.selected_options & PROBER_OPTION_CJTAG_IN_PAIR)) &&
            !probex_transport_protocol_reset_pending() && cjtag_raw_queued()) {
            ++raw_handoffs;
            continue;
        }
#endif
#ifdef PROBEX_TCP_READ_SLOT
        /* The host queues at most two SBA reads. Start the next scan
         * while ENET transmits the first reply. Do not cross an opcode,
         * session, stream or partial frame boundary. */
        if (tcp_read && !advanced_read && !paced && status == PROBER_STATUS_OK &&
            !s_pending_tx_slot && rx_frame_borrowed && rx_available > rx_consumed &&
            !probex_transport_protocol_reset_pending() && probex_transport_tx_ready()) {
            tunnel_wire_header_t next;
            uint8_t *data;
            const size_t length = probex_transport_rx_peek(&data);
            if (length && tunnel_frame_peek_header(data, length, &next) &&
                next.tunnel_id == PROBER_TUNNEL_RISCV_DEBUG && next.instance == 0U &&
                next.flags == PROBER_FRAME_REQUEST && next.opcode == RISCV_DEBUG_OP_READ_MEMORY_SBA) {
                advanced_read = true;
                continue;
            }
        }
#endif
        return; /* Keep at most one response frame pending behind USB DMA. */
    }

    if (!probex_stream_owns_debug_batch())
        arm_dap_close_batch();

    /* Check readiness once per turn. Newly ready slots get the next turn. */
    if (!stream_checked && service_stream_frame(sample_poll) && paced)
        s_paced_stream_just_serviced = true;
}
