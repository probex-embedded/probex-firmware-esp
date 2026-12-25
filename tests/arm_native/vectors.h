// SPDX-License-Identifier: BSD-3-Clause
static uint32_t core_word(uint32_t address, bool write, uint32_t value)
{
    switch (address) {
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

static probex_session_t session = {1, 100};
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
        send_op(0, 0, 0, 0);
        assert(reply.body_length == 8 && probex_load_le32(reply.body + 4) == 0xffe);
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
    }
}
