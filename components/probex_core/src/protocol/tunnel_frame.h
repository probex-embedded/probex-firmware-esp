/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_FRAME_H
#define TUNNEL_FRAME_H

#include "probex_layout.h"
#include "probex_protocol.h"

typedef struct tunnel_wire_header {
    uint16_t body_length;
    uint16_t tag;
    uint8_t tunnel_id;
    uint8_t flags;
    uint8_t opcode;
    uint8_t instance;
} tunnel_wire_header_t;

typedef struct tunnel_frame {
    const uint8_t *body;
    uint16_t body_length;
    uint8_t tunnel_id;
    uint8_t flags;
    uint16_t tag;
    uint8_t instance;
    uint8_t opcode;
} tunnel_frame_t;

#if UINTPTR_MAX == UINT32_MAX
PROBER_LAYOUT_ASSERT_SIZE(tunnel_frame_t, 12U);
PROBER_LAYOUT_ASSERT_ALIGN(tunnel_frame_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(tunnel_frame_t, body, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(tunnel_frame_t, body_length, 4U);
#endif

typedef enum tunnel_parser_result {
    TUNNEL_PARSER_NEED_MORE = 0,
    TUNNEL_PARSER_FRAME_READY,
    TUNNEL_PARSER_SESSION_FAULT,
} tunnel_parser_result_t;

/** Result of dispatching one request, including a possible deferred reply. */
typedef struct tunnel_reply {
    uint8_t opcode;
    uint8_t status;
    uint8_t body[PROBER_MAX_WIRE_PAYLOAD];
    uint16_t body_length;
    bool deferred;
} tunnel_reply_t;

PROBER_LAYOUT_ASSERT_OFFSET(tunnel_reply_t, opcode, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(tunnel_reply_t, status, 1U);
PROBER_LAYOUT_ASSERT_OFFSET(tunnel_reply_t, body, 2U);
PROBER_LAYOUT_ASSERT_ADJACENT(tunnel_reply_t, body, body_length);

typedef struct tunnel_parser {
    /* A complete borrowed RX span leaves the assembly bytes idle. */
    union {
        uint8_t frame_bytes[PROBER_MAX_FRAME_SIZE];
        tunnel_reply_t sample;
    };
    uint16_t header_used;
    uint16_t body_used;
    uint16_t expected_body;
} tunnel_parser_t;

PROBER_LAYOUT_ASSERT_SIZE(tunnel_parser_t, PROBER_MAX_FRAME_SIZE + 6U);
PROBER_LAYOUT_ASSERT_ALIGN(tunnel_parser_t, 2U);
PROBER_LAYOUT_ASSERT_ADJACENT(tunnel_parser_t, frame_bytes, header_used);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(tunnel_parser_t, expected_body);

void tunnel_parser_init(tunnel_parser_t *parser);
tunnel_parser_result_t tunnel_parser_push_bytes(tunnel_parser_t *parser, const uint8_t *data, size_t length, size_t *consumed, tunnel_frame_t *frame);
/* Inspect a complete frame without borrowing or overwriting any RX bytes. */
bool tunnel_frame_peek_header(const uint8_t *data, size_t available, tunnel_wire_header_t *header);
uint32_t tunnel_parser_rx_copy_fallbacks(void);

#endif
