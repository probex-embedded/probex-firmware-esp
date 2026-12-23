// SPDX-License-Identifier: BSD-3-Clause
#include "p5_protocol.h"
#include "board_hal.h"
#include "probex_pal.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"
#include "tunnel_dispatch.h"
#include "tunnel_riscv_debug.h"

enum { GPIO_MASK = (1U << P5_GPIO_COUNT) - 1U };
static uint8_t outputs, resets;

bool probex_p5_trst_asserted(void)
{
    return (resets & (1U << P5_NTRST)) != 0;
}

bool probex_p5_reset_line(unsigned line, unsigned operation)
{
    if (line > P5_NTRST || operation > 2)
        return false;
    if (operation == 1) {
        if (probex_transport_protocol_reset_pending() ||
            (line == P5_NTRST && probex_pin_current_owner() != 0))
            return false;
        p5_reset_drive(line, true);
        resets |= 1U << line;
    } else if (operation == 2) {
        p5_reset_drive(line, false);
        resets &= ~(1U << line);
    }
    return true;
}

bool probex_board_target_reset(uint8_t op, bool *asserted)
{
    if (!probex_p5_reset_line(P5_NRST, op))
        return false;
    *asserted = (resets & (1U << P5_NRST)) != 0;
    return true;
}

void probex_board_target_reset_release(void)
{
    (void)probex_p5_reset_line(P5_NRST, 2);
}

void probex_p5_session_reset(void)
{
    for (unsigned i = 0; i < P5_GPIO_COUNT; ++i)
        p5_gpio_config(i, false, false);
    outputs = 0;
    probex_board_target_reset_release();
    (void)probex_p5_reset_line(P5_NTRST, 2);
}

static probex_status_t gpio_command(const tunnel_frame_t *req, tunnel_reply_t *reply)
{
    if (req->instance != 0)
        return PROBER_STATUS_INVALID_ARGUMENT;
    const uint8_t *b = req->body;
    unsigned length;
    switch (req->opcode) {
    case 1: /* GET_CAPS: logical GPIO mask and reset-line mask. */
        if (req->body_length != 0)
            return PROBER_STATUS_LENGTH_MISMATCH;
        reply->body[0] = GPIO_MASK;
        reply->body[1] = 3;
        reply->body_length = 2;
        return PROBER_STATUS_OK;
    case 2:
        length = 3;
        break; /* CONFIG: mask, output mask, initial-high mask. */
    case 3:
        length = 1;
        break; /* READ: mask. */
    case 4:
        length = 2;
        break;          /* WRITE: mask, high mask. */
    case P5_GPIO_RESET: /* RESET: line, operation (0=query, 1=assert, 2=release). */
        if (req->body_length != 2)
            return PROBER_STATUS_LENGTH_MISMATCH;
        if (b[0] > P5_NTRST || b[1] > 2)
            return PROBER_STATUS_INVALID_ARGUMENT;
        if (!probex_p5_reset_line(b[0], b[1]))
            return probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED
                                                             : PROBER_STATUS_RESOURCE_CONFLICT;
        reply->body[0] = (resets >> b[0]) & 1U;
        reply->body_length = 1;
        return PROBER_STATUS_OK;
    default:
        return PROBER_STATUS_UNSUPPORTED_OPCODE;
    }
    if (req->body_length != length)
        return PROBER_STATUS_LENGTH_MISMATCH;
    const unsigned mask = b[0];
    if (!mask || (mask & ~GPIO_MASK))
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (req->opcode == 3) {
        unsigned sampled = 0;
        for (unsigned i = 0; i < P5_GPIO_COUNT; ++i)
            if ((mask & (1U << i)) && p5_gpio_read(i))
                sampled |= 1U << i;
        reply->body[0] = sampled;
        reply->body_length = 1;
    } else if (req->opcode == 2) {
        if ((b[1] & ~mask) || (b[2] & ~b[1]))
            return PROBER_STATUS_INVALID_ARGUMENT;
        for (unsigned i = 0; i < P5_GPIO_COUNT; ++i) {
            const unsigned bit = 1U << i;
            if (mask & bit) {
                if ((b[1] & outputs) & bit)
                    p5_gpio_write(i, (b[2] & bit) != 0);
                else
                    p5_gpio_config(i, (b[1] & bit) != 0, (b[2] & bit) != 0);
            }
        }
        outputs = (outputs & ~mask) | b[1];
    } else {
        if (b[1] & ~mask)
            return PROBER_STATUS_INVALID_ARGUMENT;
        if (mask & ~outputs)
            return PROBER_STATUS_NOT_CONFIGURED;
        for (unsigned i = 0; i < P5_GPIO_COUNT; ++i)
            if (mask & (1U << i))
                p5_gpio_write(i, (b[1] & (1U << i)) != 0);
    }
    return PROBER_STATUS_OK;
}

#ifndef PROBEX_DISABLE_QSPI
static bool qspi_byte(uint8_t tx, uint8_t *rx, unsigned lanes, uint32_t half)
{
    const unsigned mask = (1U << lanes) - 1U;
    uint8_t byte = 0;
    for (unsigned left = 8; left != 0;) {
        if (probex_transport_protocol_reset_pending())
            return false;
        left -= lanes;
        const uint8_t pins = p5_qspi_cycle(rx ? 0 : mask, (tx >> left) & mask, half);
        if (rx)
            byte = (byte << lanes) | (lanes == 1 ? (pins >> 1) & 1U : pins & P5_QSPI_MASK);
    }
    if (rx)
        *rx = byte;
    return !probex_transport_protocol_reset_pending();
}

static probex_status_t qspi_command(const probex_session_t *session, const tunnel_frame_t *req,
                                    tunnel_reply_t *reply)
{
    if (req->instance != 0)
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (req->opcode == 1) { /* GET_CAPS */
        if (req->body_length != 0)
            return PROBER_STATUS_LENGTH_MISMATCH;
        probex_store_le32(reply->body, P5_QSPI_HZ);
        probex_store_le16(reply->body + 4, P5_QSPI_MAX);
        reply->body_length = 6;
        return PROBER_STATUS_OK;
    }
    if (req->opcode != 2 && req->opcode != 3)
        return PROBER_STATUS_UNSUPPORTED_OPCODE;
    if (req->body_length < 7)
        return PROBER_STATUS_LENGTH_MISMATCH;
    const bool read = req->opcode == 2;
    const uint8_t *b = req->body;
    const unsigned address_lanes = b[1], data_lanes = b[2], alen = b[3], dummy = b[4];
    const unsigned bytes = probex_load_le16(b + 5);
    if ((address_lanes != 1 && address_lanes != 4) || (data_lanes != 1 && data_lanes != 4) ||
        alen > 4 || dummy > 32 || (!read && dummy != 0) || (read && bytes == 0))
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (bytes > P5_QSPI_MAX || (read && bytes > tunnel_response_limit(session)))
        return PROBER_STATUS_OVERFLOW;
    if (req->body_length != 7 + alen + (read ? 0 : bytes))
        return PROBER_STATUS_LENGTH_MISMATCH;
    if (probex_pin_current_owner() != 0)
        return PROBER_STATUS_RESOURCE_CONFLICT;
    if (tunnel_riscv_debug_any_stream_active())
        return PROBER_STATUS_BUSY;
    if (probex_transport_protocol_reset_pending())
        return PROBER_STATUS_CANCELLED;

    const uint32_t hz = probex_pal_cycles_hz();
    if (hz == 0)
        return PROBER_STATUS_UNAVAILABLE;
    const uint32_t half = hz / (2U * P5_QSPI_HZ) + (hz % (2U * P5_QSPI_HZ) != 0);
    probex_status_t status = PROBER_STATUS_CANCELLED;
    p5_qspi_open();
    p5_qspi_direction(1);
    p5_qspi_select();
    if (!qspi_byte(b[0], NULL, 1, half))
        goto close;
    if (alen != 0)
        p5_qspi_direction((1U << address_lanes) - 1U);
    for (unsigned i = 0; i < alen; ++i)
        if (!qspi_byte(b[7 + i], NULL, address_lanes, half))
            goto close;
    if (bytes != 0 || dummy != 0)
        p5_qspi_direction(read ? 0 : (1U << data_lanes) - 1U);
    for (unsigned i = 0; i < dummy; ++i) {
        if (probex_transport_protocol_reset_pending())
            goto close;
        (void)p5_qspi_cycle(0, 0, half);
    }
    for (unsigned i = 0; i < bytes; ++i) {
        if ((i & 15U) == 0)
            probex_transport_poll_during_transfer();
        if (!qspi_byte(read ? 0 : b[7 + alen + i], read ? &reply->body[i] : NULL, data_lanes, half))
            goto close;
    }
    status = PROBER_STATUS_OK;
close:
    p5_qspi_close(half);
    if (probex_transport_protocol_reset_pending())
        status = PROBER_STATUS_CANCELLED;
    if (read && status == PROBER_STATUS_OK)
        reply->body_length = bytes;
    return status;
}
#endif

static probex_status_t p5_handle(probex_session_t *session, const tunnel_frame_t *req,
                                 tunnel_reply_t *reply)
{
    reply->opcode = req->opcode;
    reply->deferred = false;
    reply->body_length = 0;
    const probex_status_t status =
        probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED
        : req->tunnel_id == P5_GPIO_TUNNEL        ? gpio_command(req, reply)
#ifndef PROBEX_DISABLE_QSPI
                                                  : qspi_command(session, req, reply);
#else
                                                  : PROBER_STATUS_UNAVAILABLE;
    (void)session;
#endif
    reply->status = status;
    return status;
}

typedef probex_status_t (*handler_t)(probex_session_t *, const tunnel_frame_t *, tunnel_reply_t *);

handler_t probex_custom_tunnel_find(uint8_t id, uint8_t *major, uint8_t *minor, uint8_t *flags)
{
#ifndef PROBEX_DISABLE_QSPI
    if (id != P5_GPIO_TUNNEL && id != P5_QSPI_TUNNEL)
        return NULL;
    *major = id == P5_GPIO_TUNNEL ? 2 : 1;
#else
    if (id != P5_GPIO_TUNNEL)
        return NULL;
    *major = 2;
#endif
    *minor = 0;
    *flags = 0;
    return p5_handle;
}

uint16_t probex_custom_tunnel_enum(uint8_t *record, uint8_t *count)
{
    record[0] = P5_GPIO_TUNNEL;
    record[1] = 2;
    record[2] = 0;
#ifndef PROBEX_DISABLE_QSPI
    record[3] = P5_QSPI_TUNNEL;
    record[4] = 1;
    record[5] = 0;
    *count += 2;
    return 6;
#else
    *count += 1;
    return 3;
#endif
}
