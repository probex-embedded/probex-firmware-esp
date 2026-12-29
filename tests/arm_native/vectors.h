// SPDX-License-Identifier: BSD-3-Clause
static uint32_t demcr, dwt[3];
static unsigned function_reads;
static uint32_t core_word(uint32_t address, bool write, uint32_t value)
{
    switch (address) {
    case DWT_CTRL: assert(!write); return 1U << 28;
    case DEMCR:
        if (write) demcr = value;
        return demcr;
    case DWT_COMP0: case DWT_COMP0 + 4: case DWT_COMP0 + 8: {
        unsigned index = (address - DWT_COMP0) / 4;
        if (write) dwt[index] = value;
        else if (index == 2) ++function_reads;
        return dwt[index];
    }
    case CPUID: assert(!write); return 0x410fc240;
    case DHCSR:
        if (write) {
            assert((value & 0xffff0000U) == DBGKEY);
            dhcsr = (value & 15U) | S_REGRDY;
            if (value & (C_STEP | C_HALT)) {
                dhcsr |= S_HALT;
                dfsr = 1;
            }
            if (value & C_STEP) {
                ++steps;
                pc += 2;
                dhcsr |= S_RETIRE_ST;
            }
        }
        return dhcsr;
    case DFSR: if (write) dfsr &= ~value; return dfsr;
    case DCRSR:
        assert(write && value <= 16);
        scratch = value == 15 ? pc : 0x10000000U + value;
        return 0;
    case DCRDR: if (write) scratch = value; return scratch;
    default: assert(false); return 0;
    }
}

static probex_session_t session = {1, 100, false};
static tunnel_reply_t reply;
static void check_op(uint8_t op, uint64_t route, uint32_t token, unsigned expected, unsigned primary)
{
    const bool legacy = route == 3;
    tunnel_frame_t req = {.body_length = op == 0 ? 1 : legacy ? 16 : 24};
    req.body[0] = op == 0 || legacy ? op : 11;
    req.body[1] = legacy ? 3 : op;
    req.body[2] = op == 5 ? 10 : 0;
    probex_store_le32(req.body + 4, op == 9 ? 0 : 4000000);
    probex_store_le32(req.body + 8, token);
    probex_store_le64(req.body + 16, route);
    unsigned status = tunnel_arm_native_handle(&session, &req, &reply);
    if (status != expected) fprintf(stderr, "op %u token %u got %u expected %u\n", op, token, status, expected);
    assert(status == expected);
    assert(!opened && (fail_cleanup || csw == initial_csw));
    assert(reply.opcode == 14 && reply.status == expected);
    assert(!expected || !reply.body_length);
    if (!expected && op && op != 9) {
        assert(reply.body[0] == op && reply.body[1] == primary);
        assert(probex_load_le32(reply.body + 4) == token);
        assert(reply.body_length == ((op == 10 || op == 12) && !primary && !fail_cleanup ? 100 : 32));
        if (!fail_cleanup) assert(!reply.body[2]);
    }
    printf("%02x%02x%04x", reply.opcode, reply.status, reply.body_length);
    for (unsigned i = 0; i < reply.body_length; ++i) printf("%02x", reply.body[i]);
    puts("");
}

static void send_op(uint8_t op, uint64_t route, uint32_t token, unsigned expected)
{
    check_op(op, route, token, expected, PROBER_STATUS_OK);
}

static void memory_and_rtt(void)
{
    tunnel_frame_t request = {.body_length = 36, .opcode = ARM_OP_MEM_WRITE};
    uint8_t *p = request.body;
    probex_store_le32(p, 4000000);
    probex_store_le32(p + 4, 0x200003fc);
    p[8] = 4;
    p[11] = 1;
    probex_store_le64(p + 12, base);
    memcpy(p + 20, "abcdefghijklmnop", 16);
    csw = 0x43800042U;
    assert(handle_arm_dap_memory(&session, &request, &reply) == PROBER_STATUS_OK);
    assert(csw == 0x43800042U && !memcmp(ram + 1020, p + 20, 16));
    request.opcode = ARM_OP_MEM_READ;
    request.body_length = 20;
    assert(handle_arm_dap_memory(&session, &request, &reply) == PROBER_STATUS_OK);
    assert(reply.body_length == 16 && !memcmp(reply.body, p + 20, 16));
    request.opcode = ARM_OP_RTT;
    probex_store_le32(p, 0x20000000);
    probex_store_le32(p + 4, 4000000);
    p[8] = 8;
    p[11] = mock_jtag ? 0x40 : 0x20;
    assert(tunnel_arm_rtt_handle(&session, &request, &reply) == PROBER_STATUS_INVALID_ARGUMENT);
    memcpy(ram, "SEGGER RTT", 11);
    probex_store_le32(ram + 16, 1);
    probex_store_le32(ram + 20, 1);
    for (unsigned down = 0; down < 2; ++down) {
        uint8_t *desc = ram + 24 + down * 24;
        probex_store_le32(desc + 4, 0x20000100);
        probex_store_le32(desc + 8, 32);
        probex_store_le32(desc + 12, down ? 28 : 4);
        probex_store_le32(desc + 16, down ? 8 : 28);
        memcpy(ram + 256 + 28, "abcd", 4);
        memcpy(ram + 256, "efgh", 4);
        p[11] = (mock_jtag ? 0x20 : 0x40) | (down ? 0x80 : 0);
        request.body_length = down ? 28 : 20;
        memcpy(p + 20, "ABCDEFGH", 8);
        assert(tunnel_arm_rtt_handle(&session, &request, &reply) == PROBER_STATUS_OK);
        assert(probex_load_le16(reply.body) == 8 && csw == 0x43800042U && !opened);
        assert(probex_load_le32(desc + (down ? 12 : 16)) == 4);
        if (down) assert(!memcmp(ram + 284, "ABCD", 4) && !memcmp(ram + 256, "EFGH", 4));
        else assert(!memcmp(reply.body + 12, "abcdefgh", 8));
    }
    csw = initial_csw;
}

static void watchpoint_receipt(void)
{
    tunnel_frame_t req = {.body_length = 28};
    req.body[0] = ARM_NATIVE_APV2;
    req.body[1] = ARM_NATIVE_INSTALL;
    probex_store_le32(req.body + 4, 4000000);
    probex_store_le32(req.body + 8, 9);
    probex_store_le32(req.body + 12, 0x20001000);
    probex_store_le64(req.body + 16, base);
    req.body[24] = ARM_POINT_WRITE;
    req.body[25] = 1;
    req.body[26] = 4;
    session.limit = 59;
    assert(tunnel_arm_native_handle(&session, &req, &reply) == PROBER_STATUS_OVERFLOW);
    assert(!dwt[2] && !demcr);
    session.limit = 60;
    assert(tunnel_arm_native_handle(&session, &req, &reply) == PROBER_STATUS_OK);
    assert(reply.body_length == 60 && !reply.body[1] && !reply.body[2]);
    assert(probex_load_le32(reply.body + 44) == 0x20001000 && dwt[0] == 0x20001000);
    assert(probex_load_le32(reply.body + 48) == 2 && probex_load_le32(reply.body + 52) == 6);
    uint8_t saved[60];
    memcpy(saved, reply.body, sizeof(saved));
    const unsigned before = function_reads;
    req.body_length = 24;
    req.body[1] = ARM_NATIVE_RESULT;
    probex_store_le32(req.body + 4, 0);
    probex_store_le32(req.body + 12, 0);
    session.limit = 59;
    assert(tunnel_arm_native_handle(&session, &req, &reply) == PROBER_STATUS_OVERFLOW);
    session.limit = 100;
    assert(tunnel_arm_native_handle(&session, &req, &reply) == PROBER_STATUS_OK);
    assert(reply.body_length == 60 && !memcmp(saved, reply.body, 60) && function_reads == before);
    for (unsigned i = 0; i < 60; ++i) printf("%02x", reply.body[i]);
    puts("");
    req.body[1] = ARM_NATIVE_REMOVE;
    probex_store_le32(req.body + 4, 4000000);
    probex_store_le32(req.body + 8, 10);
    probex_store_le32(req.body + 12, 9);
    assert(tunnel_arm_native_handle(&session, &req, &reply) == PROBER_STATUS_OK);
    assert(reply.body_length == 32 && !reply.body[1] && !reply.body[2]);
    assert(!dwt[0] && !dwt[1] && !dwt[2] && !demcr);
}

int main(void)
{
    for (int mode = 0; mode < 2; ++mode) {
        mock_jtag = mode;
        ++session.nonce;
        pc = 0x20008000;
        dhcsr = C_DEBUGEN | C_HALT | S_HALT | S_REGRDY;
        dfsr = 1;
        csw = initial_csw;
        scratch = 0x12345678;
        steps = 0;
        memory_and_rtt();
        send_op(0, 0, 0, 0);
        assert(reply.body_length == 8 && probex_load_le32(reply.body + 4) == 0x3dffe);
        send_op(1, base, 0, 0);
        send_op(3, base, 1, 0);
        assert(!(dhcsr & S_HALT));
        send_op(2, base, 2, 0);
        send_op(5, base, 0, 0);
        send_op(4, base, 3, 0);
        assert(steps == 1 && !(dhcsr & C_STEP));
        send_op(12, base, 0, 0);
        assert(probex_load_le32(reply.body + 92) == pc);
        session.limit = 99;
        send_op(10, base, 4, PROBER_STATUS_OVERFLOW);
        session.limit = 100;
        send_op(10, base + 1, 4, PROBER_STATUS_INVALID_ARGUMENT);
        send_op(10, UINT64_C(1) << 52, 4, PROBER_STATUS_INVALID_ARGUMENT);
        send_op(7, base, 4, PROBER_STATUS_INVALID_ARGUMENT);
        assert(steps == 1);
        send_op(10, base, 4, 0);
        assert(steps == 2 && scratch == 0x12345678);
        for (unsigned i = 0; i < 17; ++i)
            assert(probex_load_le32(reply.body + 32 + i * 4) == (i == 15 ? pc : 0x10000000U + i));
        uint8_t receipt[32];
        memcpy(receipt, reply.body, 32);
        send_op(10, base, 4, PROBER_STATUS_RESOURCE_CONFLICT);
        send_op(9, 0x9000, 4, PROBER_STATUS_UNAVAILABLE);
        send_op(9, 3, 4, PROBER_STATUS_UNAVAILABLE);
        send_op(9, base, 4, 0);
        assert(reply.body_length == 32 && !memcmp(receipt, reply.body, 32) && steps == 2);
        send_op(1, 3, 0, 0);
        send_op(10, 3, 5, 0);
        assert(steps == 3);
        stream_active = true;
        send_op(10, base, 6, PROBER_STATUS_BUSY);
        stream_active = false;
        voltage_ok = false;
        check_op(10, base, 6, 0, PROBER_STATUS_SAFETY_INTERLOCK);
        voltage_ok = true;
        cancelled = true;
        check_op(10, base, 7, 0, PROBER_STATUS_CANCELLED);
        cancelled = false;
        assert(steps == 3);
        fail_cleanup = true;
        send_op(10, base, 8, 0);
        assert(reply.body[2] == PROBER_STATUS_IO_FAULT && steps == 4);
        fail_cleanup = false;
        csw = initial_csw;
        watchpoint_receipt();
    }
}
