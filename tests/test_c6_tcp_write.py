# SPDX-License-Identifier: BSD-3-Clause
"""Exercise the parser and dispatch gate at every split of a full C6 write."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_runtime import ROOT, function

CORE = ROOT / "components/probex_core/src"
gate = function("components/probex_core/src/protocol/tunnel_dispatch.c", "same_wire_request")
source = r"""
#include <assert.h>
#include <string.h>
#include "tunnel_arm_protocol.h"
#define JTAG_OP_EXECUTE 2
#define RISCV_DEBUG_OP_RESET_TRANSACTION 0x2c
#define probex_memcpy memcpy
#define probex_memset memset
#include "tunnel_frame.c"

static tunnel_parser_t s_parser;
static uint8_t s_submitted_stream_tunnel = PROBER_TUNNEL_ARM;
static uint8_t s_submitted_opcode = ARM_OP_MEM_WRITE;
""" + gate + r"""
int main(void) {
    for (unsigned flags = 0; flags < 256; ++flags) {
        uint8_t wire[8] = {3, flags, 1, 0, 0, 0, 0x10, 0};
        tunnel_frame_t req;
        size_t used;
        tunnel_parser_init(&s_parser);
        assert(tunnel_parser_push_bytes(&s_parser, wire, sizeof wire, &used, &req)
               == TUNNEL_PARSER_FRAME_READY && used == sizeof wire);
        assert(!arm_stream_push_start(&req));
        req.body_length = 16;
        assert(arm_stream_push_start(&req) == (flags == 0x10 || flags == 0x20));
        req.opcode = ARM_OP_SWO;
        assert(!arm_stream_push_start(&req));
        req.opcode = ARM_OP_SAMPLE_STREAM;
        req.tunnel_id = PROBER_TUNNEL_RISCV_DEBUG;
        assert(!arm_stream_push_start(&req));
    }
    uint8_t bytes[4100] = {PROBER_TUNNEL_ARM, PROBER_FRAME_REQUEST, 1, 0,
                           0xfc, 0x0f, ARM_OP_MEM_WRITE, 0};
    for (size_t i = 8; i < sizeof bytes; ++i) bytes[i] = (uint8_t)i;
    for (size_t split = 1; split < sizeof bytes; ++split) {
        size_t used;
        tunnel_frame_t frame;
        tunnel_parser_init(&s_parser);
        assert(tunnel_parser_push_bytes(&s_parser, bytes, split, &used, &frame)
               == TUNNEL_PARSER_NEED_MORE && used == split);
        size_t left = sizeof bytes - split;
        assert(same_wire_request(bytes + split, left) == (split >= 8));
        if (split >= 8) {
            /* A forged payload header must never bypass a different saved opcode. */
            const unsigned fields[] = {0, 1, 2, 6, 7};
            for (size_t j = 0; j < sizeof fields / sizeof fields[0]; ++j) {
                uint8_t *field = &s_parser.frame_bytes[fields[j]];
                *field ^= 1;
                assert(!same_wire_request(bytes, sizeof bytes));
                *field ^= 1;
            }
            s_submitted_opcode = ARM_OP_NRESET;
            assert(!same_wire_request(bytes, sizeof bytes));
            s_submitted_opcode = ARM_OP_MEM_WRITE;
            s_submitted_stream_tunnel = PROBER_TUNNEL_CONTROL;
            assert(!same_wire_request(bytes, sizeof bytes));
            s_submitted_stream_tunnel = PROBER_TUNNEL_ARM;
        }
        assert(tunnel_parser_push_bytes(&s_parser, bytes + split, left, &used, &frame)
               == TUNNEL_PARSER_FRAME_READY && used == left);
        assert(frame.body_length == 4092 && !memcmp(frame.body, bytes + 8, 4092));
        assert(!s_parser.header_used && same_wire_request(bytes, sizeof bytes));
    }
}
"""
if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)
        (path / "probex_pal.h").write_text("#define PROBER_DEBUG_RAMFUNC\n")
        (path / "gate.c").write_text(source)
        subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Werror", "-DPROBER_MAX_WIRE_PAYLOAD=4092",
                        "-I", tmp, "-I", CORE / "runtime", "-I", CORE / "protocol",
                        "gate.c", "-o", "gate"], cwd=tmp, check=True)
        subprocess.run(["./gate"], cwd=tmp, check=True)
