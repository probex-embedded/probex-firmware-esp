/* SPDX-License-Identifier: BSD-3-Clause */
#include "tunnel_spi.h"

#include <string.h>

#include "spi0_dma.h"
#include "tunnel_workspace.h"
#include "probex_layout.h"
#include "probex_pin_arbiter.h"
#include "tunnel_riscv_debug.h"

static struct {
    bool active;
    bool close_after;
    uint8_t id;
    uint8_t opcode;
    uint16_t response_length;
} s_pending;

static uint16_t spi_rx_limit(const probex_session_t *session)
{
    const uint16_t capacity = probex_spi_rx_limit();
    return MIN(capacity, tunnel_response_limit(session));
}

static void defer_transfer(tunnel_reply_t *reply, uint8_t id, uint16_t rx_length, bool close_after)
{
    s_pending.active = true;
    s_pending.close_after = close_after;
    s_pending.id = id;
    s_pending.opcode = reply->opcode;
    s_pending.response_length = rx_length;
    reply->body_length = 0U;
    reply->deferred = true;
}

static probex_status_t begin_transfer(tunnel_reply_t *reply, uint8_t id, bool begin, bool end, bool duplex,
                                      const uint8_t *tx, uint16_t tx_length, uint8_t *rx, uint16_t rx_length,
                                      bool close_after)
{
    const probex_status_t status = probex_spi_transfer_start(id, begin, end, duplex, tx, tx_length, rx, rx_length);
    if (status == PROBER_STATUS_OK)
        defer_transfer(reply, id, rx_length, close_after);
    return status;
}

enum {
    SPI_OP_GET_CAPS = 0x01U,
    SPI_OP_OPEN_CONFIG = 0x02U,
    SPI_OP_CLOSE = 0x03U,
    SPI_OP_GET_STATUS = 0x04U,
    SPI_OP_GET_PHASE_CAPS = 0x05U,
    SPI_OP_TRANSFER = 0x10U,
    SPI_OP_CONFIG_IO = 0x11U,
    SPI_OP_READ_PHASED = 0x12U,
    SPI_OP_WRITE_PHASED = 0x13U,
};

enum {
    SPI_XFER_BEGIN = 1U << 0,
    SPI_XFER_END = 1U << 1,
    SPI_XFER_UNSELECTED = 1U << 2,
    SPI_XFER_DUPLEX = 1U << 3,
    SPI_XFER_FLAGS = 0x0fU,
    SPI_PHASE_HEADER = 7U,
};

static probex_status_t spi_open(const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t id = request->instance;
    if (request->body_length != 5U)
        return PROBER_STATUS_LENGTH_MISMATCH;

    if (probex_spi_clock_hz(id) != 0U) {
        reply->body[0] = PROBER_TUNNEL_SPI;
        reply->body[1] = id;
        reply->body_length = 2U;
        return PROBER_STATUS_RESOURCE_CONFLICT;
    }
    const unsigned owner = id == 0U ? probex_pin_current_owner() : 0U;
    if (owner != 0U) {
        switch (owner) {
        case PROBEX_PIN_SPI: reply->body[0] = PROBER_TUNNEL_SPI; break;
        case PROBEX_PIN_JTAG: reply->body[0] = PROBER_TUNNEL_JTAG; break;
        case PROBEX_PIN_CJTAG: reply->body[0] = PROBER_TUNNEL_CJTAG; break;
        case PROBEX_PIN_WCH: reply->body[0] = PROBER_TUNNEL_WCH; break;
        default: reply->body[0] = PROBER_TUNNEL_ARM; break;
        }
        reply->body[1] = 0U;
        reply->body_length = 2U;
        return PROBER_STATUS_RESOURCE_CONFLICT;
    }
    if (id == 0U && tunnel_riscv_debug_any_stream_active())
        return PROBER_STATUS_BUSY;

    const probex_status_t status = probex_spi_open(id, probex_load_le32(request->body), request->body[4]);
    if (status == PROBER_STATUS_OK) {
        probex_store_le32(reply->body, probex_spi_clock_hz(id));
        reply->body_length = 4U;
    }
    return status;
}

static probex_status_t spi_transfer(const probex_session_t *session, const tunnel_frame_t *request,
                                   tunnel_reply_t *reply)
{
    const uint8_t id = request->instance;
    if (request->body_length < PROBEX_SPI_TRANSFER_HEADER_SIZE)
        return PROBER_STATUS_LENGTH_MISMATCH;
    const uint8_t flags = request->body[0];
    if ((flags & ~SPI_XFER_FLAGS) || request->body[1] != 0U)
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (probex_spi_clock_hz(id) == 0U)
        return PROBER_STATUS_NOT_CONFIGURED;

    const uint16_t tx_length = request->body_length - PROBEX_SPI_TRANSFER_HEADER_SIZE;
    const uint16_t rx_length = probex_load_le16(request->body + 2U);
    if (tx_length > sizeof(g_tunnel_workspace.spi_tx) || rx_length > spi_rx_limit(session))
        return PROBER_STATUS_OVERFLOW;
    const bool begin = (flags & SPI_XFER_BEGIN) != 0U;
    const bool end = (flags & SPI_XFER_END) != 0U;
    const bool duplex = (flags & SPI_XFER_DUPLEX) != 0U;
    const bool selected = probex_spi_selected(id);
    const bool empty = tx_length == 0U && rx_length == 0U;
    if (duplex && (empty || tx_length != rx_length))
        return PROBER_STATUS_INVALID_ARGUMENT;

    if (flags & SPI_XFER_UNSELECTED) {
        if (begin || end || empty)
            return PROBER_STATUS_INVALID_ARGUMENT;
        if (selected)
            return PROBER_STATUS_INVALID_STATE;
    } else {
        if (begin == selected)
            return PROBER_STATUS_INVALID_STATE;
        if (empty && !(begin ^ end))
            return PROBER_STATUS_INVALID_ARGUMENT;
    }
    const uint8_t *tx = NULL;
    if (tx_length != 0U) {
        memcpy(g_tunnel_workspace.spi_tx, request->body + PROBEX_SPI_TRANSFER_HEADER_SIZE, tx_length);
        tx = g_tunnel_workspace.spi_tx;
    }
    return begin_transfer(reply, id, begin, end, duplex, tx, tx_length, reply->body, rx_length, false);
}

static PROBER_DEBUG_RAMFUNC probex_status_t spi_phased(const probex_session_t *session, const tunnel_frame_t *request,
                                 tunnel_reply_t *reply, bool write)
{
    const uint8_t id = request->instance;
    if (request->body_length < SPI_PHASE_HEADER)
        return PROBER_STATUS_LENGTH_MISMATCH;
    const uint8_t *body = request->body;
    probex_spi_phases_t phases = {
        .command = body[0], .address_lanes = body[1], .data_lanes = body[2],
        .address_len = body[3], .dummy_clocks = body[4],
    };
    if ((!write && phases.address_len == 0U) || phases.address_len > PROBEX_SPI_MAX_ADDRESS_BYTES)
        return PROBER_STATUS_INVALID_ARGUMENT;
    const uint16_t length = probex_load_le16(body + 5U);
    const uint16_t data_offset = SPI_PHASE_HEADER + phases.address_len;
    if (request->body_length != data_offset + (write ? length : 0U))
        return PROBER_STATUS_LENGTH_MISMATCH;
    if (write ? length > sizeof(g_tunnel_workspace.spi_tx) : length > spi_rx_limit(session))
        return PROBER_STATUS_OVERFLOW;
    if (probex_spi_clock_hz(id) == 0U)
        return PROBER_STATUS_NOT_CONFIGURED;
    for (uint8_t i = 0U; i < phases.address_len; ++i)
        phases.address = (phases.address << 8U) | body[SPI_PHASE_HEADER + i];
    probex_status_t status;
    if (write) {
        memcpy(g_tunnel_workspace.spi_tx, body + data_offset, length);
        status = probex_spi_write_phased_start(id, &phases, g_tunnel_workspace.spi_tx, length);
    } else {
        status = probex_spi_read_phased_start(id, &phases, reply->body, length);
    }
    if (status == PROBER_STATUS_OK)
        defer_transfer(reply, id, write ? 0U : length, false);
    return status;
}

static probex_status_t spi_command(const probex_session_t *session, const tunnel_frame_t *request,
                                  tunnel_reply_t *reply)
{
    const uint8_t id = request->instance;
    switch (request->opcode) {
    case SPI_OP_GET_CAPS:
        if (request->body_length != 0U)
            return PROBER_STATUS_LENGTH_MISMATCH;
        reply->body[0] = (uint8_t)((1U << probex_spi_count()) - 1U); /* Logical instance bitmap. */
        reply->body[1] = 0x0fU; /* SPI modes 0–3. */
        reply->body[2] = 0x37U;
#ifndef PROBEX_SPI_NO_CONFIG_IO
        if (id == 0U)
            reply->body[2] |= 0x08U;
#endif
        reply->body[3] = 0U;
        probex_store_le32(reply->body + 4U, PROBEX_SPI_MIN_HZ);
        probex_store_le32(reply->body + 8U, PROBEX_SPI_MAX_HZ);
        probex_store_le16(reply->body + 12U, sizeof(g_tunnel_workspace.spi_tx));
        probex_store_le16(reply->body + 14U, spi_rx_limit(session));
        reply->body_length = 16U;
        return PROBER_STATUS_OK;
    case SPI_OP_OPEN_CONFIG:
        return spi_open(request, reply);
    case SPI_OP_CLOSE: {
        if (request->body_length != 0U)
            return PROBER_STATUS_LENGTH_MISMATCH;
        if (probex_spi_selected(id))
            return begin_transfer(reply, id, false, true, false, NULL, 0U, NULL, 0U, true);
        probex_spi_close(id);
        return PROBER_STATUS_OK;
    }
    case SPI_OP_GET_STATUS:
        if (request->body_length != 0U)
            return PROBER_STATUS_LENGTH_MISMATCH;
        probex_store_le32(reply->body, probex_spi_clock_hz(id));
        reply->body[4] = probex_spi_mode(id);
        reply->body[5] = probex_spi_selected(id);
        reply->body_length = 6U;
        return PROBER_STATUS_OK;
    case SPI_OP_GET_PHASE_CAPS:
        if (request->body_length != 0U)
            return PROBER_STATUS_LENGTH_MISMATCH;
        reply->body[0] = probex_spi_lane_mask(id);
        reply->body[1] = probex_spi_lane_mask(id);
        reply->body[2] = PROBEX_SPI_MAX_ADDRESS_BYTES;
        reply->body[3] = PROBEX_SPI_MAX_DUMMY_UNITS;
        reply->body_length = 4U;
        return PROBER_STATUS_OK;
    case SPI_OP_TRANSFER:
        return spi_transfer(session, request, reply);
    case SPI_OP_READ_PHASED:
        return spi_phased(session, request, reply, false);
    case SPI_OP_WRITE_PHASED:
        return spi_phased(session, request, reply, true);
    case SPI_OP_CONFIG_IO: {
        if (request->body_length > 1U)
            return PROBER_STATUS_LENGTH_MISMATCH;
        const bool change = request->body_length == 1U;
        if (change && request->body[0] > 1U)
            return PROBER_STATUS_INVALID_ARGUMENT;
        if (probex_spi_clock_hz(id) == 0U)
            return PROBER_STATUS_NOT_CONFIGURED;
        const probex_status_t status = probex_spi_aux(id, change, change ? request->body[0] : 0U, reply->body);
        if (status == PROBER_STATUS_OK)
            reply->body_length = 1U;
        return status;
    }
    default:
        return PROBER_STATUS_UNSUPPORTED_OPCODE;
    }
}

PROBER_DEBUG_RAMFUNC
probex_status_t tunnel_spi_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t id = request->instance;
    reply->opcode = request->opcode;
    reply->body_length = 0U;
    reply->deferred = false;
    if (id >= probex_spi_count()) {
        reply->status = PROBER_STATUS_UNAVAILABLE;
        return PROBER_STATUS_UNAVAILABLE;
    }
    /* Both instances share the DMA engine and TX workspace. Reject reentry
     * before the failed-continuation cleanup can release the active CS. */
    if (s_pending.active) {
        reply->status = PROBER_STATUS_BUSY;
        return PROBER_STATUS_BUSY;
    }
    const probex_status_t status = spi_command(session, request, reply);
    if (status != PROBER_STATUS_OK && request->opcode == SPI_OP_TRANSFER && probex_spi_selected(id))
        probex_spi_close(id); /* A queued continuation must not extend a failed transaction. */
    reply->status = (uint8_t)status;
    return status;
}

bool tunnel_spi_deferred(void)
{
    return s_pending.active;
}

probex_status_t tunnel_spi_poll(tunnel_reply_t *reply)
{
    if (!s_pending.active)
        return PROBER_STATUS_UNAVAILABLE;
    probex_status_t status;
    if (!probex_spi_transfer_done(&status))
        return PROBER_STATUS_BUSY;
    probex_spi_transfer_reap();
    if (s_pending.close_after)
        probex_spi_close(s_pending.id);
    reply->opcode = s_pending.opcode;
    reply->status = (uint8_t)status;
    reply->body_length = status == PROBER_STATUS_OK ? s_pending.response_length : 0U;
    reply->deferred = false;
    s_pending.active = false;
    return status;
}

void tunnel_spi_cancel(void)
{
    if (!s_pending.active)
        return;
    probex_spi_transfer_cancel();
    s_pending.active = false;
}
