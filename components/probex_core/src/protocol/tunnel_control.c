/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifdef PROBEX_ENABLE_SPI0_DMA
#include "spi0_dma.h"
#endif

#include "tunnel_control.h"

#include <string.h>

#include "arm_jtag.h"
#include "board_hal.h"
#ifndef PROBEX_DUAL_TRANSPORT
#include "cdc_uart_bridge.h"
#endif
#include "debug_transport.h"
#include "probex_build_info.h"
#include "probex_pal.h"
#ifdef PROBEX_SWD_DIAGNOSTICS
#include "swd_diag.h"
#endif
#include "probex_sched.h"
#include "paced_trace.h"
#include "probex_usb.h"
#include "probex_watchdog.h"
#include "tunnel_arm_protocol.h"
#include "probex_stream.h"
#include "tunnel_riscv_debug.h"
#include "wch_rvswd.h"
#include "wch_sdi.h"

#define CONTROL_OP_ENUM_TUNNELS                0x02U
#define CONTROL_OP_GET_LIMITS                  0x05U
#define CONTROL_OP_GET_STATS                   0x06U
#define CONTROL_OP_GET_SESSION_NONCE           0x07U
#define CONTROL_OP_GET_USB_DIAGNOSTICS         0x08U
#define CONTROL_OP_GET_FIRMWARE_INFO           0x0bU
#define CONTROL_OP_GET_CDC_STATS               0x0cU
#define CONTROL_OP_FAULT_RECORD                0x0dU
#if PROBEX_PACED_TRACE || defined(PROBEX_SCHED_AUDIT) || defined(PROBEX_MIE_LATENCY_AUDIT)
#define CONTROL_OP_PACED_TRACE                 0x1eU
#endif
#define CONTROL_OP_ENUM_DEBUG_TRANSPORTS       0x20U
#define CONTROL_OP_GET_DEBUG_TRANSPORT_STATUS  0x22U
#define CONTROL_OP_RELEASE_DEBUG_TRANSPORT     0x23U
#define CONTROL_OP_ELECTRICAL                  0x27U
#define CONTROL_OP_STATUS_LED_BRIGHTNESS       0x28U
#define CONTROL_OP_GET_STATUS_LED_STATE        0x29U
#define CONTROL_OP_GET_NATIVE_DEBUG_CAPS       0x2aU
#ifdef PROBEX_SWD_DIAGNOSTICS
#define CONTROL_OP_SWD_DIAGNOSTICS             0x72U
#endif

#if PROBEX_ENABLE_CJTAG && defined(PROBEX_CJTAG_FRAME_SCAN)
#define CONTROL_OPTION_SUPPORTED_MASK PROBER_OPTION_CJTAG_IN_PAIR
#else
#define CONTROL_OPTION_SUPPORTED_MASK 0x00U
#endif
#define DEBUG_TRANSPORT_ARM_SWD       0x03U
#define DEBUG_TRANSPORT_ARM_JTAG      0x04U

static uint32_t s_nonce_seed = 0x48504D50UL; /* "HPMP" */

static probex_status_t reply_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status)
{
    reply->opcode = opcode;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

static probex_status_t handle_hello(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    if (request->body_length != 5U) {
        return reply_status(reply, CONTROL_OP_HELLO, PROBER_STATUS_LENGTH_MISMATCH);
    }

    const uint8_t min_major = request->body[0];
    const uint8_t max_major = request->body[1];
    if ((min_major > PROBER_PROTOCOL_MAJOR) || (max_major < PROBER_PROTOCOL_MAJOR)) {
        return reply_status(reply, CONTROL_OP_HELLO, PROBER_STATUS_VERSION_MISMATCH);
    }
    if (probex_load_le16(&request->body[3]) < PROBER_MIN_HOST_PAYLOAD) {
        return reply_status(reply, CONTROL_OP_HELLO, PROBER_STATUS_INVALID_ARGUMENT);
    }

    arm_jtag_forget();
    if (tunnel_riscv_debug_paced_sample_active())
        tunnel_riscv_debug_abort_stream(PROBER_STATUS_CANCELLED, 0U);
#ifdef PROBEX_ENABLE_SPI0_DMA
    probex_spi_close_all();
#endif
    debug_transport_release();
    session->hello_complete = true;
    session->protocol_major = PROBER_PROTOCOL_MAJOR;
    session->selected_options = request->body[2] & CONTROL_OPTION_SUPPORTED_MASK;
    const uint16_t host_limit = probex_load_le16(&request->body[3]);
    session->host_max_rx_body = host_limit < PROBER_MAX_WIRE_PAYLOAD ? host_limit : PROBER_MAX_WIRE_PAYLOAD;
    session->nonce = ++s_nonce_seed;

    reply->opcode = CONTROL_OP_HELLO;
    reply->status = PROBER_STATUS_OK;
    reply->body[0] = PROBER_PROTOCOL_MAJOR;
    reply->body[1] = PROBER_PROTOCOL_MINOR;
    reply->body[2] = session->selected_options;
    probex_store_le16(&reply->body[3], PROBER_MAX_WIRE_PAYLOAD);
    probex_store_le32(&reply->body[5], session->nonce);
    probex_store_le32(&reply->body[9], probex_pal_timer_hz());
    reply->body_length = 13U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_enum_tunnels(tunnel_reply_t *reply)
{
    reply->opcode = CONTROL_OP_ENUM_TUNNELS;
    reply->status = PROBER_STATUS_OK;
    reply->body_length = tunnel_enum_body(reply->body);
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_limits(tunnel_reply_t *reply)
{
    reply->opcode = CONTROL_OP_GET_LIMITS;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], PROBER_MAX_WIRE_PAYLOAD);
    probex_store_le16(&reply->body[2], PROBER_MAX_WIRE_PAYLOAD);
    reply->body[4] = 1U; /* one vendor response in flight */
    reply->body[5] = 2U; /* recommended outstanding host requests */
    reply->body_length = 6U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_stats(const probex_session_t *session, tunnel_reply_t *reply)
{
    reply->opcode = CONTROL_OP_GET_STATS;
    reply->status = PROBER_STATUS_OK;
    probex_store_le32(&reply->body[0], session->rx_frames);
    probex_store_le32(&reply->body[4], session->tx_frames);
    probex_store_le32(&reply->body[8], session->session_faults);
    reply->body_length = 12U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_session_nonce(const probex_session_t *session, tunnel_reply_t *reply)
{
    reply->opcode = CONTROL_OP_GET_SESSION_NONCE;
    reply->status = PROBER_STATUS_OK;
    probex_store_le32(&reply->body[0], session->nonce);
    reply->body_length = 4U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_usb_diagnostics(tunnel_reply_t *reply)
{
    probex_usb_diagnostics_t diagnostics;

    probex_usb_get_diagnostics(&diagnostics);
    reply->opcode = CONTROL_OP_GET_USB_DIAGNOSTICS;
    reply->status = PROBER_STATUS_OK;
    probex_store_le32(&reply->body[0], diagnostics.vendor_out_retries);
    probex_store_le32(&reply->body[4], diagnostics.cdc_out_retries);
    probex_store_le32(&reply->body[8], diagnostics.vendor_zlp_retries);
    probex_store_le32(&reply->body[12], diagnostics.cdc_zlp_retries);
    probex_store_le32(&reply->body[16], diagnostics.vendor_tx_watchdogs);
    probex_store_le32(&reply->body[20], diagnostics.cdc_tx_watchdogs);
    probex_store_le32(&reply->body[24], diagnostics.uptime_ms);
    probex_store_le32(&reply->body[28], diagnostics.usb_resets);
    probex_store_le32(&reply->body[32], diagnostics.usb_disconnects);
    probex_store_le32(&reply->body[36], diagnostics.reset_flags);
    probex_store_le32(&reply->body[40], tunnel_parser_rx_copy_fallbacks());
    reply->body_length = 44U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_firmware_info(tunnel_reply_t *reply)
{
    static const char version[] = PROBER_FIRMWARE_VERSION;
    static const char revision[] = PROBER_FIRMWARE_GIT_SHA;
    static const char build_utc[] = PROBER_FIRMWARE_BUILD_UTC;
    const uint8_t header[] = {
        1U, PROBER_FIRMWARE_PROFILE_ID,
        sizeof(version) - 1U, sizeof(revision) - 1U, sizeof(build_utc) - 1U,
    };
    reply_status(reply, CONTROL_OP_GET_FIRMWARE_INFO, PROBER_STATUS_OK);
    uint8_t *const data = reply->body + sizeof(header);
    memcpy(reply->body, header, sizeof(header));
    memcpy(data, version, sizeof(version) - 1U);
    memcpy(data + sizeof(version) - 1U, revision, sizeof(revision) - 1U);
    memcpy(data + sizeof(version) + sizeof(revision) - 2U, build_utc, sizeof(build_utc) - 1U);
    reply->body_length = sizeof(header) + sizeof(version) + sizeof(revision) + sizeof(build_utc) - 3U;
    const probex_board_info_t *board = probex_board_info();
    const uint32_t hardware = board->hardware_version != NULL ? board->hardware_version() : 0U;
    if (hardware != 0U) {
        reply->body[reply->body_length++] = (uint8_t)(hardware >> 16U);
        reply->body[reply->body_length++] = (uint8_t)(hardware >> 8U);
        reply->body[reply->body_length++] = (uint8_t)hardware;
    }
    return PROBER_STATUS_OK;
}

#ifndef PROBEX_DUAL_TRANSPORT
static probex_status_t handle_get_cdc_stats(tunnel_reply_t *reply)
{
    cdc_uart_bridge_stats_t stats;
    cdc_uart_bridge_get_stats(&stats);
    const uint32_t counters[] = {
        stats.usb_to_uart_bytes, stats.uart_to_usb_bytes, stats.uart_rx_dropped_bytes,
        stats.usb_out_backpressure_events, stats.uart_rx_overrun_errors,
        stats.uart_rx_framing_errors, stats.uart_rx_parity_errors, stats.uart_rx_break_events,
        stats.dma_rx_errors, stats.dma_tx_errors, stats.line_coding_errors,
    };
    reply_status(reply, CONTROL_OP_GET_CDC_STATS, PROBER_STATUS_OK);
    for (unsigned i = 0U; i < ARRAY_SIZE(counters); ++i) {
        probex_store_le32(&reply->body[4U * i], counters[i]);
    }
    reply->body_length = sizeof(counters);
    return PROBER_STATUS_OK;
}

#endif
static probex_status_t handle_fault_record(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    const uint8_t opcode = CONTROL_OP_FAULT_RECORD;
    if (request->body_length != 1U) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t clear = request->body[0];
    if (clear > 1U) {
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }

    uint32_t cause = 0U;
    uint32_t pc = 0U;
    uint32_t value = 0U;
    const bool present = probex_pal_fault_read(&cause, &pc, &value, clear != 0U);
    if (present && response_limit < 13U) {
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }
    reply_status(reply, opcode, PROBER_STATUS_OK);
    reply->body[0] = present;
    reply->body_length = 1U;
    if (present) {
        probex_store_le32(reply->body + 1U, cause);
        probex_store_le32(reply->body + 5U, pc);
        probex_store_le32(reply->body + 9U, value);
        reply->body_length = 13U;
    }
    return PROBER_STATUS_OK;
}

static void store_transport_features(uint8_t *entry, uint8_t kind)
{
    const probex_board_info_t *info = probex_board_info();
    uint32_t words[4];
    uint8_t features = 0U;

    debug_transport_get_supported_frequency_bitmap((debug_transport_type_t)kind, words);
    if (kind == DEBUG_TRANSPORT_ARM_SWD || kind == DEBUG_TRANSPORT_ARM_JTAG) {
        /* Register transfers, MEM-AP, periodic dump, RTT and core batches. */
        features = (1U << 0U) | (1U << 1U) | (1U << 4U) | (1U << 5U) | (1U << 7U);
        if (info->target_reset_supported) {
            features |= 1U << 3U;
        }
        words[0] = kind == DEBUG_TRANSPORT_ARM_SWD ? info->swd_clock_bitmap_word0 : info->arm_jtag_clock_bitmap_word0;
        words[1] = kind == DEBUG_TRANSPORT_ARM_SWD ? info->swd_clock_bitmap_word1 : info->arm_jtag_clock_bitmap_word1;
        words[2] = kind == DEBUG_TRANSPORT_ARM_SWD ? info->swd_clock_bitmap_word2 : info->arm_jtag_clock_bitmap_word2;
        words[3] = kind == DEBUG_TRANSPORT_ARM_SWD ? info->swd_clock_bitmap_word3 : info->arm_jtag_clock_bitmap_word3;
    } else if (kind == DEBUG_TRANSPORT_WCH_SDI || kind == DEBUG_TRANSPORT_WCH_RVSWD) {
        features = 1U;
    }
    entry[2] = features;
    entry[3] = 0U;
    for (unsigned i = 0U; i < (sizeof(words) / sizeof(words[0])); ++i) {
        probex_store_le32(entry + 8U + 4U * i, words[i]);
    }
}

static probex_status_t handle_status_led_brightness(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = CONTROL_OP_STATUS_LED_BRIGHTNESS;
    const probex_board_info_t *board = probex_board_info();
    if (request->body_length > 1U)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    if (board->get_status_led_brightness == NULL || board->set_status_led_brightness == NULL)
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    if (request->body_length == 1U) {
        const uint8_t percent = request->body[0];
        if (percent > 100U)
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        board->set_status_led_brightness(percent);
    }
    reply_status(reply, opcode, PROBER_STATUS_OK);
    reply->body[0] = board->get_status_led_brightness();
    reply->body_length = 1U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_status_led_state(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = CONTROL_OP_GET_STATUS_LED_STATE;
    const probex_board_info_t *board = probex_board_info();
    if (request->body_length != 0U)
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    if (board->get_status_led_state == NULL)
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    reply_status(reply, opcode, PROBER_STATUS_OK);
    reply->body[0] = (uint8_t)board->get_status_led_state();
    reply->body_length = 1U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_electrical_capabilities(tunnel_reply_t *reply)
{
    const probex_board_info_t *info = probex_board_info();
    const uint8_t flags = (info->vtref_measurement_supported ? 0x01U : 0U) |
        (info->vtref_loss_detection_supported ? 0x02U : 0U) |
        (info->vtref_status_supported ? 0x04U : 0U) |
        (info->vtref_config_supported ? 0x08U : 0U);

    reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_OK);
    reply->body[0] = 2U; /* Descriptor version for presets. */
    reply->body[1] = flags;
    reply->body[2] = info->vtref_default_preset;
    reply->body[3] = 0U;
    probex_store_le16(&reply->body[4], info->vtref_preset_mask);
    probex_store_le16(&reply->body[6], info->vtref_min_mv);
    probex_store_le16(&reply->body[8], info->vtref_max_mv);
    reply->body_length = 10U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_get_electrical_status(tunnel_reply_t *reply)
{
    const probex_board_info_t *info = probex_board_info();
    probex_board_voltage_status_t voltage;
    if (!info->vtref_status_supported || !probex_board_get_voltage_status(&voltage)) {
        return reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_UNAVAILABLE);
    }
    reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_OK);
    reply->body[0] = info->vtref_config_supported ? probex_board_get_voltage_preset() : info->vtref_default_preset;
    reply->body[1] = (voltage.valid ? 1U : 0U) | (voltage.matched ? 2U : 0U) | (voltage.port_enabled ? 4U : 0U);
    probex_store_le16(reply->body + 2U, voltage.vref_mv);
    probex_store_le16(reply->body + 4U, voltage.io_mv);
    reply->body_length = 6U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_set_electrical_preset(probex_session_t *session, probex_voltage_preset_t preset,
                                                    tunnel_reply_t *reply)
{
    const uint8_t opcode = CONTROL_OP_ELECTRICAL;
    const probex_board_info_t *info = probex_board_info();
    if (!info->vtref_config_supported) {
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    }
    if (preset != probex_board_get_voltage_preset() && tunnel_riscv_debug_any_stream_active()) {
        return reply_status(reply, opcode, PROBER_STATUS_BUSY);
    }

    bool reconnect = false;
    const probex_status_t status = probex_board_set_voltage_preset(preset, &reconnect);
    if (status != PROBER_STATUS_OK) {
        return reply_status(reply, opcode, status);
    }
    if (reconnect) {
#ifndef PROBEX_DUAL_TRANSPORT
        cdc_uart_bridge_reset();
#endif
        session->reset_after_response = true;
    }
    reply_status(reply, opcode, PROBER_STATUS_OK);
    reply->body[0] = preset;
    reply->body[1] = reconnect ? 1U : 0U;
    reply->body_length = 2U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_electrical(probex_session_t *session, const tunnel_frame_t *request,
                                         tunnel_reply_t *reply)
{
    if (request->body_length == 0U) {
        return reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_LENGTH_MISMATCH);
    }
    switch (request->body[0]) {
    case 0U: /* Capabilities */
        if (request->body_length == 1U) {
            return handle_get_electrical_capabilities(reply);
        }
        return reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_LENGTH_MISMATCH);
    case 1U: /* Status */
        if (request->body_length == 1U) {
            return handle_get_electrical_status(reply);
        }
        return reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_LENGTH_MISMATCH);
    case 2U: /* Set preset */
        if (request->body_length == 2U) {
            return handle_set_electrical_preset(session, request->body[1], reply);
        }
        return reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_LENGTH_MISMATCH);
    default:
        return reply_status(reply, CONTROL_OP_ELECTRICAL, PROBER_STATUS_INVALID_ARGUMENT);
    }
}

static probex_status_t handle_native_debug_caps(const probex_session_t *session, tunnel_reply_t *reply)
{
    const uint8_t opcode = CONTROL_OP_GET_NATIVE_DEBUG_CAPS;
    const uint16_t length = 12U;
    if (tunnel_response_limit(session) < length)
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);

    reply_status(reply, opcode, PROBER_STATUS_OK);
    memset(reply->body, 0, length);
    reply->body[0] = 1U;
#if PROBEX_ENABLE_ARM && defined(PROBEX_ENABLE_ARM_NATIVE_DEBUG)
    const probex_board_info_t *info = probex_board_info();
    if (info->swd_max_clock_hz != 0U)
        reply->body[1] |= 1U << (DEBUG_TRANSPORT_ARM_SWD - 1U);
    if (info->arm_jtag_max_clock_hz != 0U)
        reply->body[1] |= 1U << (DEBUG_TRANSPORT_ARM_JTAG - 1U);
    if (reply->body[1] != 0U)
        probex_store_le32(reply->body + 4U, tunnel_arm_native_actions());
#endif
#ifdef PROBEX_ENABLE_RV32_NATIVE_DEBUG
    for (uint8_t kind = DEBUG_TRANSPORT_JTAG_GPIO; kind <= DEBUG_TRANSPORT_WCH_RVSWD; ++kind) {
        const debug_transport_type_t type = (debug_transport_type_t)kind;
        if (trv_dm_supported(type) && debug_transport_type_available(type))
            reply->body[2] |= 1U << (kind - 1U);
    }
    if (reply->body[2] != 0U) {
        const uint32_t run_control = RV32_DEBUG_CAP_CORE_STATUS | RV32_DEBUG_CAP_HALT |
            RV32_DEBUG_CAP_RESUME | RV32_DEBUG_CAP_STEP | RV32_DEBUG_CAP_WAIT_STOP |
            RV32_DEBUG_CAP_STOP_SNAPSHOT | RV32_DEBUG_CAP_WAIT_STOP_SNAPSHOT |
            RV32_DEBUG_CAP_DM_READV | RV32_DEBUG_CAP_DM_WALK;
        probex_store_le32(reply->body + 8U, tunnel_rv32_native_actions() | run_control);
    }
#endif
    reply->body_length = length;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_enum_debug_transports(const probex_session_t *session, tunnel_reply_t *reply)
{
    const probex_board_info_t *info = probex_board_info();
    const uint8_t count = DEBUG_TRANSPORT_WCH_RVSWD;
    const uint16_t length = 4U + 24U * count;
    if (tunnel_response_limit(session) < length) {
        return reply_status(reply, CONTROL_OP_ENUM_DEBUG_TRANSPORTS, PROBER_STATUS_OVERFLOW);
    }
    reply_status(reply, CONTROL_OP_ENUM_DEBUG_TRANSPORTS, PROBER_STATUS_OK);
    reply->body[0] = count;
    memset(reply->body + 1U, 0, 3U);
    uint8_t *entry = reply->body + 4U;
    for (uint8_t kind = 1U; kind <= count; ++kind, entry += 24U) {
        const bool arm = kind == DEBUG_TRANSPORT_ARM_SWD || kind == DEBUG_TRANSPORT_ARM_JTAG;
        uint32_t maximum = info->swd_max_clock_hz;
        switch (kind) {
        case DEBUG_TRANSPORT_JTAG_GPIO:
            maximum = info->jtag_max_clock_hz;
            break;
        case DEBUG_TRANSPORT_ARM_JTAG:
            maximum = info->arm_jtag_max_clock_hz;
            break;
        case DEBUG_TRANSPORT_CJTAG_GPIO:
            maximum = info->cjtag_max_clock_hz;
            break;
        case DEBUG_TRANSPORT_WCH_SDI:
            maximum = WCH_SDI_MAX_CLOCK_HZ;
            break;
        case DEBUG_TRANSPORT_WCH_RVSWD:
            maximum = WCH_RVSWD_MAX_CLOCK_HZ;
            break;
        default:
            break;
        }
        const bool available = arm ? (PROBEX_ENABLE_ARM != 0 && maximum != 0U)
                                   : debug_transport_type_available((debug_transport_type_t)kind);
        entry[0] = kind;
        entry[1] = available;
        probex_store_le32(entry + 4U, available ? maximum : 0U);
        if (available) {
            store_transport_features(entry, kind);
        } else {
            entry[2] = 0U;
            entry[3] = 0U;
            memset(entry + 8U, 0, 16U);
        }
    }
    reply->body_length = length;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_configure_debug_transport(const probex_session_t *session,
                                                        const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = CONTROL_OP_CONFIGURE_DEBUG_TRANSPORT;
    if (request->body_length != 8U) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    const uint8_t *body = request->body;
    if (body[1] || body[2] || body[3]) {
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (tunnel_response_limit(session) < 12U) {
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }

    const debug_transport_type_t type = (debug_transport_type_t)body[0];
    const uint32_t clock_hz = probex_load_le32(body + 4U);
    if (tunnel_riscv_debug_stream_active())
        return reply_status(reply, opcode, PROBER_STATUS_BUSY);
    const probex_status_t status = type == DEBUG_TRANSPORT_WCH_RVSWD
        ? debug_transport_configure_rvswd(clock_hz, false)
        : debug_transport_configure(type, clock_hz);
    /* RVSWD validation can reject a rate before releasing the previous TAP. */
    if (!arm_jtag_active())
        arm_jtag_forget();
    const debug_transport_status_t current = debug_transport_get_status();

    reply_status(reply, opcode, status);
    reply->body[0] = (uint8_t)current.type;
    memset(reply->body + 1U, 0, 3U);
    probex_store_le32(reply->body + 4U, current.generation);
    probex_store_le32(reply->body + 8U, current.clock_hz);
    reply->body_length = 12U;
    return status;
}

static probex_status_t handle_debug_transport_status(const probex_session_t *session, tunnel_reply_t *reply)
{
    const uint8_t opcode = CONTROL_OP_GET_DEBUG_TRANSPORT_STATUS;
    if (tunnel_response_limit(session) < 12U) {
        return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
    }
    const debug_transport_status_t current = debug_transport_get_status();
    const uint8_t flags = current.configured && current.type == DEBUG_TRANSPORT_WCH_SDI
        ? (wch_sdi_can_bypass_read() ? 1U : 0U) |
          (wch_sdi_can_bypass_write() ? 2U : 0U) |
          (wch_sdi_can_batch_data0() ? 4U : 0U)
        : 0U;

    reply_status(reply, opcode, PROBER_STATUS_OK);
    reply->body[0] = current.configured;
    reply->body[1] = (uint8_t)current.type;
    reply->body[2] = flags;
    reply->body[3] = 0U;
    probex_store_le32(reply->body + 4U, current.generation);
    probex_store_le32(reply->body + 8U, current.clock_hz);
    reply->body_length = 12U;
    return PROBER_STATUS_OK;
}

static probex_status_t handle_enter_bootloader(probex_session_t *session,
                                               const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
    if (request->body_length > 1U) {
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }

    const probex_bootloader_t destination =
        request->body_length == 0U ? PROBEX_BOOTLOADER_ROM_ISP : request->body[0];
    const probex_status_t status = probex_board_bootloader_status(destination);
    if (status != PROBER_STATUS_OK) {
        return reply_status(reply, opcode, status);
    }
    if (destination == PROBEX_BOOTLOADER_UF2 && tunnel_riscv_debug_any_stream_active()) {
        return reply_status(reply, opcode, PROBER_STATUS_BUSY);
    }

#ifdef PROBEX_ENABLE_SPI0_DMA
    probex_spi_close_all();
#endif
    debug_transport_release();
    session->reboot_after_response = destination;
    return reply_status(reply, opcode, PROBER_STATUS_OK);
}

probex_status_t tunnel_control_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;

    if (opcode == CONTROL_OP_HELLO) {
        return handle_hello(session, request, reply);
    }
    if (opcode == CONTROL_OP_RESET_SESSION) {
        if (request->body_length != 0U) {
            return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
        }
        if (probex_stream_owns_debug_batch())
            probex_stream_reset();
        session->reset_after_response = true;
        return reply_status(reply, opcode, PROBER_STATUS_OK);
    }
    if (opcode == CONTROL_OP_GET_SESSION_NONCE) {
        return request->body_length == 0U
            ? handle_get_session_nonce(session, reply)
            : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if (!session->hello_complete) {
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_STATE);
    }

    switch (opcode) {
#ifdef PROBEX_SWD_DIAGNOSTICS
    case CONTROL_OP_SWD_DIAGNOSTICS: {
        /* Private C6 diagnostic build only. SWD1, then 0=read or 1=read and clear. */
        if (request->body_length != 5U || memcmp(request->body, "SWD1", 4U) || request->body[4] > 1U)
            return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
        swd_diag_report_t report;
        _Static_assert(sizeof(report) == 27U * 4U, "SWD1 layout");
        if (tunnel_response_limit(session) < sizeof(report))
            return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
        swd_diag_read(&report, request->body[4]);
        reply_status(reply, opcode, PROBER_STATUS_OK);
        /* ESP32-C6 is little endian. All fields are uint32_t. */
        memcpy(reply->body, &report, sizeof(report));
        reply->body_length = sizeof(report);
        return PROBER_STATUS_OK;
    }
#endif
    case CONTROL_OP_ENUM_TUNNELS:
        return request->body_length == 0U ? handle_enum_tunnels(reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    case CONTROL_OP_GET_LIMITS:
        return request->body_length == 0U ? handle_get_limits(reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    case CONTROL_OP_GET_STATS:
        return request->body_length == 0U ? handle_get_stats(session, reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    case CONTROL_OP_GET_USB_DIAGNOSTICS:
        return request->body_length == 0U ? handle_get_usb_diagnostics(reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    case CONTROL_OP_GET_FIRMWARE_INFO:
        return request->body_length == 0U ? handle_get_firmware_info(reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
#ifndef PROBEX_DUAL_TRANSPORT
    case CONTROL_OP_GET_CDC_STATS:
        return request->body_length == 0U ? handle_get_cdc_stats(reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
#endif
    case CONTROL_OP_FAULT_RECORD:
        return handle_fault_record(request, reply, tunnel_response_limit(session));
#if PROBEX_PACED_TRACE || defined(PROBEX_SCHED_AUDIT) || defined(PROBEX_MIE_LATENCY_AUDIT)
    case CONTROL_OP_PACED_TRACE:
#ifdef PROBEX_MIE_LATENCY_AUDIT
        if (request->body_length == 1U && request->body[0] == 'M') {
            if (tunnel_response_limit(session) < 20U)
                return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
            uint32_t active_peak;
            uint32_t active_samples;
            uint32_t idle_peak;
            uint32_t idle_samples;
            probex_pal_irq_lock_audit_read(&active_peak, &active_samples, &idle_peak, &idle_samples);
            reply_status(reply, opcode, PROBER_STATUS_OK);
            probex_store_le32(reply->body, active_peak);
            probex_store_le32(reply->body + 4U, active_samples);
            probex_store_le32(reply->body + 8U, idle_peak);
            probex_store_le32(reply->body + 12U, idle_samples);
            probex_store_le32(reply->body + 16U, probex_pal_cycles_hz());
            reply->body_length = 20U;
            return PROBER_STATUS_OK;
        }
#endif
#ifdef PROBEX_SCHED_AUDIT
        if (request->body_length == 1U && (request->body[0] == 'B' || request->body[0] == 'E')) {
            uint32_t stats[PROBEX_STREAM_USB_AUDIT_COUNT];
            if (tunnel_response_limit(session) < sizeof(stats)) {
                return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
            }
            probex_stream_audit_read(stats, request->body[0] == 'E');
            reply_status(reply, opcode, PROBER_STATUS_OK);
            for (size_t i = 0U; i < PROBEX_STREAM_USB_AUDIT_COUNT; ++i) {
                probex_store_le32(reply->body + i * 4U, stats[i]);
            }
            reply->body_length = sizeof(stats);
            return PROBER_STATUS_OK;
        }
        if (request->body_length == 1U && (request->body[0] == 'U' || request->body[0] == 'V')) {
            if (tunnel_response_limit(session) < 12U) {
                return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
            }
            uint32_t stats[3];
            probex_stream_audit_uart_read(stats, request->body[0] == 'V');
            reply_status(reply, opcode, PROBER_STATUS_OK);
            for (size_t i = 0U; i < 3U; ++i) {
                probex_store_le32(reply->body + i * 4U, stats[i]);
            }
            reply->body_length = 12U;
            return PROBER_STATUS_OK;
        }
#endif

#if defined(PROBEX_SCHED_AUDIT) && defined(PROBEX_CDC_SERVICE_IRQ)
        if (request->body_length == 1U && (request->body[0] == 'P' || request->body[0] == 'Z')) {
            if (tunnel_response_limit(session) < 4U) {
                return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
            }
            reply_status(reply, opcode, PROBER_STATUS_OK);
            probex_store_le32(reply->body, request->body[0] == 'P' ? cdc_uart_tx_chain_count() : cdc_uart_tx_direct_bytes());
            reply->body_length = 4U;
            return PROBER_STATUS_OK;
        }
#endif

#ifdef PROBEX_CDC_COPY_AUDIT
        if (request->body_length == 1U && (request->body[0] == 'C' || request->body[0] == 'D')) {
            uint32_t rows[PROBEX_CDC_COPY_AUDIT_BUCKETS][PROBEX_CDC_COPY_AUDIT_FIELDS];
            const uint16_t size = (uint16_t)(4U + sizeof(rows));
            if (tunnel_response_limit(session) < size) {
                return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
            }
            cdc_uart_copy_audit_peaks(rows, request->body[0] == 'D');
            reply_status(reply, opcode, PROBER_STATUS_OK);
            probex_store_le32(reply->body, probex_pal_cycles_hz());
            uint8_t *out = reply->body + 4U;
            for (size_t i = 0U; i < PROBEX_CDC_COPY_AUDIT_BUCKETS; ++i) {
                for (size_t j = 0U; j < PROBEX_CDC_COPY_AUDIT_FIELDS; ++j, out += 4U) {
                    probex_store_le32(out, rows[i][j]);
                }
            }
            reply->body_length = size;
            return PROBER_STATUS_OK;
        }
#endif
#ifdef PROBEX_SCHED_AUDIT
        /* Experimental audit request. The boot build keeps the standard wire contract. */
        if (request->body_length == 1U &&
            (request->body[0] == 'S' || request->body[0] == 'R')) {
            const size_t count = PROBEX_SCHED_AUDIT_TASKS + PROBEX_SCHED_AUDIT_SPANS;
            const uint16_t size = (uint16_t)(4U + count * 4U);
            if (tunnel_response_limit(session) < size) {
                return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
            }
            uint32_t cycles[PROBEX_SCHED_AUDIT_TASKS + PROBEX_SCHED_AUDIT_SPANS];
            const bool clear = request->body[0] == 'R';
            probex_sched_task_peaks(cycles, clear);
            probex_sched_span_peaks(cycles + PROBEX_SCHED_AUDIT_TASKS, clear);
            reply_status(reply, opcode, PROBER_STATUS_OK);
            probex_store_le32(reply->body, probex_pal_cycles_hz());
            for (size_t i = 0U; i < count; ++i) {
                probex_store_le32(reply->body + 4U + i * 4U, cycles[i]);
            }
            reply->body_length = size;
            return PROBER_STATUS_OK;
        }
#endif
#if PROBEX_PACED_TRACE
        if (tunnel_riscv_debug_paced_sample_active())
            return reply_status(reply, opcode, PROBER_STATUS_BUSY);
        if (request->body_length == 2U) {
            const uint16_t lead = probex_load_le16(request->body);
            if (lead > 630U && lead != UINT16_MAX)
                return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
            paced_trace_set_lead(lead);
            return reply_status(reply, opcode, PROBER_STATUS_OK);
        }
        if (request->body_length != 0U)
            return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
        reply_status(reply, opcode, PROBER_STATUS_OK);
        reply->body_length = paced_trace_read(reply->body, tunnel_response_limit(session));
        return PROBER_STATUS_OK;
#else
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
#endif
#endif
    case CONTROL_OP_ENTER_BOOTLOADER:
        return handle_enter_bootloader(session, request, reply);
    case CONTROL_OP_ENUM_DEBUG_TRANSPORTS:
        return request->body_length == 0U ? handle_enum_debug_transports(session, reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    case CONTROL_OP_ELECTRICAL:
        return handle_electrical(session, request, reply);
    case CONTROL_OP_STATUS_LED_BRIGHTNESS:
        return handle_status_led_brightness(request, reply);
    case CONTROL_OP_GET_STATUS_LED_STATE:
        return handle_get_status_led_state(request, reply);
    case CONTROL_OP_GET_NATIVE_DEBUG_CAPS:
        return request->body_length == 0U ? handle_native_debug_caps(session, reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    case CONTROL_OP_CONFIGURE_DEBUG_TRANSPORT:
        return handle_configure_debug_transport(session, request, reply);
    case CONTROL_OP_GET_DEBUG_TRANSPORT_STATUS:
        return request->body_length == 0U ? handle_debug_transport_status(session, reply) : reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    case CONTROL_OP_RELEASE_DEBUG_TRANSPORT:
        if (request->body_length != 0U) {
            return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
        }
        arm_jtag_forget();
        if (tunnel_riscv_debug_paced_sample_active())
            tunnel_riscv_debug_abort_stream(PROBER_STATUS_CANCELLED, 0U);
        debug_transport_release();
        return reply_status(reply, opcode, PROBER_STATUS_OK);
    default:
        return reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    }
}
