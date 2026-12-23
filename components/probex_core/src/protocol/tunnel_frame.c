/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_frame.h"

#include "probex_memory.h"

static uint32_t s_rx_copy_fallbacks;

static inline uint16_t wire_body_length(const uint8_t *header)
{
    return probex_load_le16(header + 4U);
}

static inline tunnel_wire_header_t decode_header(const uint8_t *header, uint16_t body_length)
{
    return (tunnel_wire_header_t){
        .body_length = body_length,
        .tag = probex_load_le16(header + 2U),
        .tunnel_id = header[0],
        .flags = header[1],
        .opcode = header[6],
        .instance = header[7],
    };
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
#endif
bool tunnel_frame_peek_header(const uint8_t *data, size_t available, tunnel_wire_header_t *header)
{
    if (available < PROBER_FRAME_HEADER_SIZE)
        return false;
#ifdef PROBEX_JTAG_FRAME_DMA
    _Alignas(4) uint8_t local[PROBER_FRAME_HEADER_SIZE];
    if (((uintptr_t)data & 3U) == 0U) {
        __builtin_memcpy(local, __builtin_assume_aligned(data, 4U), sizeof(local));
        data = local;
    }
#endif
    const uint16_t length = wire_body_length(data);
    if (length > PROBER_MAX_WIRE_PAYLOAD || length > available - PROBER_FRAME_HEADER_SIZE)
        return false;
    *header = decode_header(data, length);
    return true;
}

uint32_t tunnel_parser_rx_copy_fallbacks(void)
{
    return s_rx_copy_fallbacks;
}

void tunnel_parser_init(tunnel_parser_t *parser)
{
    probex_memset(parser, 0, sizeof(*parser));
}

static __attribute__((always_inline)) inline void decode_frame(const uint8_t *header, uint16_t body_length, tunnel_frame_t *frame)
{
    const tunnel_wire_header_t wire = decode_header(header, body_length);
    frame->tunnel_id = wire.tunnel_id;
    frame->flags = wire.flags;
    frame->tag = wire.tag;
    frame->instance = wire.instance;
    frame->opcode = wire.opcode;
    frame->body = header + PROBER_FRAME_HEADER_SIZE;
    frame->body_length = body_length;
}

PROBER_DEBUG_RAMFUNC
static void parser_finish_frame(tunnel_parser_t *parser, tunnel_frame_t *frame)
{
    decode_frame(parser->frame_bytes, parser->expected_body, frame);
    ++s_rx_copy_fallbacks;
    parser->header_used = 0U;
    parser->body_used = 0U;
    parser->expected_body = 0U;
}

PROBER_DEBUG_RAMFUNC
tunnel_parser_result_t tunnel_parser_push_bytes(tunnel_parser_t *parser, const uint8_t *data, size_t length, size_t *consumed, tunnel_frame_t *frame)
{
    size_t used = 0U;

    if ((parser == NULL) || (data == NULL) || (consumed == NULL) || (frame == NULL)) {
        if (consumed != NULL) {
            *consumed = 0U;
        }
        return TUNNEL_PARSER_SESSION_FAULT;
    }

    /* The USB RX ring exposes a contiguous span at its tail. For the common
     * case where that span already contains one complete frame, borrow the
     * payload directly instead of copying it into parser->frame_bytes. The caller
     * must keep the ring bytes owned until dispatch has returned. Fragmented or
     * wrapped frames continue through the bounded copy path below. */
    if ((parser->header_used == 0U) && (parser->body_used == 0U) && (length >= PROBER_FRAME_HEADER_SIZE)) {
        uint16_t direct_body_length = wire_body_length(data);
        size_t direct_frame_size = PROBER_FRAME_HEADER_SIZE + direct_body_length;

        if (direct_body_length > PROBER_MAX_WIRE_PAYLOAD) {
            *consumed = PROBER_FRAME_HEADER_SIZE;
            return TUNNEL_PARSER_SESSION_FAULT;
        }
        if (length >= direct_frame_size) {
            decode_frame(data, direct_body_length, frame);
            *consumed = direct_frame_size;
            return TUNNEL_PARSER_FRAME_READY;
        }
    }

    while (used < length) {
        if (parser->header_used < PROBER_FRAME_HEADER_SIZE) {
            size_t needed = PROBER_FRAME_HEADER_SIZE - parser->header_used;
            size_t take = (length - used < needed) ? length - used : needed;

            probex_memcpy(&parser->frame_bytes[parser->header_used], &data[used], take);
            parser->header_used = (uint16_t)(parser->header_used + take);
            used += take;
            if (parser->header_used != PROBER_FRAME_HEADER_SIZE) {
                break;
            }

            parser->expected_body = wire_body_length(parser->frame_bytes);
            if (parser->expected_body > PROBER_MAX_WIRE_PAYLOAD) {
                tunnel_parser_init(parser);
                *consumed = used;
                return TUNNEL_PARSER_SESSION_FAULT;
            }
            if (parser->expected_body == 0U) {
                parser_finish_frame(parser, frame);
                *consumed = used;
                return TUNNEL_PARSER_FRAME_READY;
            }
        }

        {
            size_t needed = parser->expected_body - parser->body_used;
            size_t take = (length - used < needed) ? length - used : needed;

            probex_memcpy(&parser->frame_bytes[PROBER_FRAME_HEADER_SIZE + parser->body_used], &data[used], take);
            parser->body_used = (uint16_t)(parser->body_used + take);
            used += take;
            if (parser->body_used == parser->expected_body) {
                parser_finish_frame(parser, frame);
                *consumed = used;
                return TUNNEL_PARSER_FRAME_READY;
            }
        }
    }

    *consumed = used;
    return TUNNEL_PARSER_NEED_MORE;
}
