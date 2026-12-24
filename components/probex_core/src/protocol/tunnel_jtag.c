/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "tunnel_jtag.h"
#include "arm_jtag.h"
#include "board_hal.h"
#include "cjtag_gpio.h"
#include "probex_pin_arbiter.h"
#include "probex_transport.h"
#include "riscv_debug.h"
#include "riscv_dtm.h"
#include "tunnel_workspace.h"

#include <string.h>

#include "debug_transport.h"
#include "probex_memory.h"


#define JTAG_CAP_PACKED_TMS_TDI  (1U << 0)

#ifdef PROBEX_JTAG25_DIAGNOSTICS
#define JTAG_OP_LAB_SCAN_SNAPSHOT 0x7EU
extern uint16_t probex_board_jtag_lab_snapshot(uint8_t *body, uint16_t limit);
extern void probex_board_jtag_lab_arm_trace(uint8_t mode);
#endif
PROBER_DEBUG_RAMFUNC
static probex_status_t reply_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status)
{
    reply->opcode = opcode;
    reply->status = (uint8_t)status;
    reply->body_length = 0U;
    return status;
}

static void store_sequence_frequencies(uint8_t *payload, debug_transport_type_t type)
{
    uint32_t bitmap[4] = { 0U };

    if (debug_transport_type_available(type)) {
        debug_transport_get_supported_frequency_bitmap(type, bitmap);
    }
    for (size_t word = 0U; word < 4U; ++word) {
        probex_store_le32(payload + word * 4U, bitmap[word]);
    }
}

static probex_status_t handle_get_interface_info(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    const uint16_t reply_size = 40U;
    if (request->body_length != 0U)
        return reply_status(reply, JTAG_OP_GET_INTERFACE_INFO, PROBER_STATUS_LENGTH_MISMATCH);
    if (reply_size > response_limit) {
        return reply_status(reply, JTAG_OP_GET_INTERFACE_INFO, PROBER_STATUS_OVERFLOW);
    }

    reply->opcode = JTAG_OP_GET_INTERFACE_INFO;
    reply->status = PROBER_STATUS_OK;
    reply->body[0] = JTAG_TUNNEL_MAJOR;
    reply->body[1] = JTAG_TUNNEL_MINOR;
    probex_store_le16(&reply->body[2], (uint16_t)JTAG_MAX_CYCLES);
    probex_store_le32(&reply->body[4], JTAG_CAP_PACKED_TMS_TDI | JTAG_CAP_SEQUENCE | JTAG_CAP_SEQUENCE_FREQUENCIES | JTAG_CAP_CJTAG_RAW);
    store_sequence_frequencies(&reply->body[8], DEBUG_TRANSPORT_JTAG_GPIO);
    store_sequence_frequencies(&reply->body[24], DEBUG_TRANSPORT_CJTAG_GPIO);
    reply->body_length = reply_size;
    return PROBER_STATUS_OK;
}


PROBER_DEBUG_RAMFUNC
static probex_status_t handle_execute(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    uint16_t bit_count;
    size_t command_bytes;
    size_t response_bytes;
    bool profile = false;

    if (request->body_length < 3U) {
        return reply_status(reply, JTAG_OP_EXECUTE, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if (request->body[0] != 0U) {
        return reply_status(reply, JTAG_OP_EXECUTE, PROBER_STATUS_INVALID_ARGUMENT);
    }

    bit_count = probex_load_le16(&request->body[1]);
    command_bytes = ((size_t)bit_count + 3U) / 4U;
    response_bytes = profile && request->body[0] <= 2U ? 0U : ((size_t)bit_count + 7U) / 8U;
    if (profile)
        response_bytes += 16U;
    if ((bit_count == 0U) || (bit_count > JTAG_MAX_CYCLES)) {
        return reply_status(reply, JTAG_OP_EXECUTE, PROBER_STATUS_INVALID_ARGUMENT);
    }
    if (request->body_length != (3U + command_bytes)) {
        return reply_status(reply, JTAG_OP_EXECUTE, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if ((2U + response_bytes) > response_limit) {
        return reply_status(reply, JTAG_OP_EXECUTE, PROBER_STATUS_OVERFLOW);
    }

    arm_jtag_forget();
    {
        const bool ok = debug_transport_jtag_execute(&request->body[3], &reply->body[2], bit_count);
        if (!ok)
            return reply_status(reply, JTAG_OP_EXECUTE, PROBER_STATUS_NOT_CONFIGURED);
    }

    reply->opcode = JTAG_OP_EXECUTE;
    reply->status = PROBER_STATUS_OK;
    probex_store_le16(&reply->body[0], bit_count);
    reply->body_length = (uint16_t)(2U + response_bytes);
    return PROBER_STATUS_OK;
}

/* Inspect only active bits; padding in the final TDI byte is not clocked. */
PROBER_DEBUG_RAMFUNC
static bool sequence_constant_tdi(const uint8_t *record, bool *level)
{
    if ((record[0] & JTAG_SEQUENCE_TDO) != 0U) {
        return false;
    }
    size_t bits = record[0] & JTAG_SEQUENCE_TCK;
    if (bits == 0U) {
        bits = 64U;
    }
    *level = (record[1] & 1U) != 0U;
    for (size_t byte = 0U; bits != 0U; ++byte) {
        size_t count = bits > 8U ? 8U : bits;
        uint8_t mask = (uint8_t)((1U << count) - 1U);
        if ((record[1U + byte] & mask) != (*level ? mask : 0U)) {
            return false;
        }
        bits -= count;
    }
    return true;
}

/* Squaring a bit polynomial over GF(2) places each input bit in an
 * even position, leaving the odd positions available for TMS. */
static inline uint32_t spread_tdi(uint32_t bits)
{
#if defined(__riscv_zbc)
    uint32_t result;
    __asm__("clmul %0, %1, %1" : "=r"(result) : "r"(bits));
    return result;
#else
    bits = (bits | (bits << 8U)) & 0x00ff00ffU;
    bits = (bits | (bits << 4U)) & 0x0f0f0f0fU;
    bits = (bits | (bits << 2U)) & 0x33333333U;
    return (bits | (bits << 1U)) & 0x55555555U;
#endif
}

static inline __attribute__((always_inline)) void pack_full_record(uint32_t *output, const uint8_t *tdi,
                                                                  uint32_t tms_bits)
{
    if (((uintptr_t)tdi & 1U) == 0U) {
#pragma GCC unroll 4
        for (unsigned word = 0U; word < 4U; ++word) {
            uint16_t input;
            __builtin_memcpy(&input, __builtin_assume_aligned(tdi + 2U * word, 2U), sizeof(input));
            output[word] = spread_tdi(input) | tms_bits;
        }
        return;
    }
#pragma GCC unroll 4
    for (unsigned word = 0U; word < 4U; ++word) {
        output[word] = spread_tdi(probex_load_le16(tdi + 2U * word)) | tms_bits;
    }
}

/* The fixed 64-clock format has eight TDI bytes and eight TDO bytes
 * per record. Check every header before letting the executor drive TCK. */
static inline __attribute__((always_inline)) bool pack_full_records(const uint8_t *records, unsigned count)
{
    uint32_t *output = g_tunnel_workspace.jtag.cycles.words;
    for (unsigned i = 0U; i < count; ++i, records += 9U, output += 4U) {
        const uint8_t info = records[0];
        if ((info & (JTAG_SEQUENCE_TCK | JTAG_SEQUENCE_TDO)) != JTAG_SEQUENCE_TDO)
            return false;
        pack_full_record(output, records + 1U, (info & JTAG_SEQUENCE_TMS) != 0U ? 0xaaaaaaaaU : 0U);
    }
    return true;
}

static inline __attribute__((always_inline)) void pack_sequence_cycles(size_t cycle, const uint8_t *tdi,
                                                                      size_t bits, bool tms)
{
    const unsigned shift = (cycle % 4U) * 2U;
    const uint32_t tms_bits = tms ? 0xaaaaaaaaU : 0U;
    if (bits == 64U && cycle % 16U == 0U) {
        pack_full_record(&g_tunnel_workspace.jtag.cycles.words[cycle / 16U], tdi, tms_bits);
        return;
    }

    uint8_t *output = &g_tunnel_workspace.jtag.cycles.bytes[cycle / 4U];
    if (shift == 0U) {
        for (; bits >= 8U; bits -= 8U, output += 2U) {
            probex_store_le16(output, (uint16_t)(spread_tdi(*tdi++) | tms_bits));
        }
    }

    /* Each write clears its trailing padding. For a shared first byte,
     * preserve the symbols already written by the preceding record. */
    while (bits != 0U) {
        const unsigned active = bits >= 8U ? 8U : (unsigned)bits;
        const unsigned width = 2U * active;
        const uint32_t symbols = ((spread_tdi(*tdi++) | tms_bits) & ((1U << width) - 1U)) << shift;
        const uint8_t prefix = shift == 0U ? 0U : output[0] & ((1U << shift) - 1U);
        output[0] = prefix | (uint8_t)symbols;
        if (width + shift > 8U) {
            output[1] = (uint8_t)(symbols >> 8U);
        }
        if (width + shift > 16U) {
            output[2] = (uint8_t)(symbols >> 16U);
        }
        bits -= active;
        if (bits != 0U) {
            output += 2U;
        }
    }
}

PROBER_DEBUG_RAMFUNC
static void unpack_sequence_tdo(size_t cycle, size_t bits, uint8_t *output)
{
    const uint8_t *input = &g_tunnel_workspace.jtag.tdo[cycle / 8U];
    const unsigned shift = cycle % 8U;
    const size_t bytes = (bits + 7U) / 8U;
    if (shift == 0U) {
        probex_memcpy(output, input, bytes);
    } else {
        for (size_t byte = 0U; byte < bytes; ++byte) {
            unsigned value = input[byte] >> shift;
            if (bits - 8U * byte + shift > 8U) {
                value |= (unsigned)input[byte + 1U] << (8U - shift);
            }
            output[byte] = (uint8_t)value;
        }
    }
    output[bytes - 1U] &= (uint8_t)(0xffU >> ((8U - bits % 8U) % 8U));
}

PROBER_DEBUG_RAMFUNC
static probex_status_t handle_sequence(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit)
{
    size_t offset = 1U;
    size_t reply_size = 0U;
    size_t total_bits = 0U;
    bool capture_directly = true;
    uint8_t sequence_count;
    uint8_t sequence;

    if (request->body_length < 1U) {
        return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_LENGTH_MISMATCH);
    }
    sequence_count = request->body[0];
    const debug_transport_status_t transport = debug_transport_get_status();
    const bool packed = transport.type != DEBUG_TRANSPORT_JTAG_GPIO || transport.clock_hz >= 1000000U;
    if (packed && sequence_count != 0U && request->body_length == 1U + 9U * sequence_count &&
        8U * sequence_count <= response_limit &&
        pack_full_records(request->body + 1U, sequence_count)) {
        arm_jtag_forget();
        if (!debug_transport_jtag_execute(g_tunnel_workspace.jtag.cycles.bytes, &reply->body[0], 64U * sequence_count)) {
            return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_NOT_CONFIGURED);
        }
        reply->opcode = JTAG_OP_SEQUENCE;
        reply->status = PROBER_STATUS_OK;
        reply->body_length = (uint16_t)(8U * sequence_count);
        return PROBER_STATUS_OK;
    }
    /* Validate and prepare each record in one pass. The executor starts
     * only after the complete packet and reply length have been checked. */
    for (sequence = 0U; sequence < sequence_count; ++sequence) {
        uint8_t info;
        size_t bits;
        size_t bytes;

        if (offset >= request->body_length) {
            return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_LENGTH_MISMATCH);
        }
        info = request->body[offset++];
        bits = info & JTAG_SEQUENCE_TCK;
        if (bits == 0U) {
            bits = 64U;
        }
        bytes = (bits + 7U) / 8U;
        if (bytes > request->body_length - offset) {
            return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_LENGTH_MISMATCH);
        }
        if ((info & JTAG_SEQUENCE_TDO) != 0U) {
            reply_size += bytes;
            if (reply_size > response_limit) {
                return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_OVERFLOW);
            }
        }
        if (packed) {
            pack_sequence_cycles(total_bits, &request->body[offset], bits, (info & JTAG_SEQUENCE_TMS) != 0U);
            capture_directly &= (info & JTAG_SEQUENCE_TDO) != 0U && bits % 8U == 0U;
        }
        offset += bytes;
        total_bits += bits;
    }
    if (offset != request->body_length) {
        return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_LENGTH_MISMATCH);
    }
    if (total_bits != 0U)
        arm_jtag_forget();

    /* A sequence record already describes a constant-TMS run. Execute it
     * directly instead of expanding and re-reading every TMS:TDI symbol.
     * Records can form any IR/DR width, including scans split across USB
     * requests; every fragment is clocked before its reply is sent. */
    /* From 1 MHz, clock the entire packet through the packed executor. */
    if (!packed) {
        offset = 1U;
        reply_size = 0U;
        for (sequence = 0U; sequence < sequence_count;) {
            bool level;
            const uint8_t *record = &request->body[offset];
            if (sequence_constant_tdi(record, &level)) {
                bool tms = (request->body[offset] & JTAG_SEQUENCE_TMS) != 0U;
                size_t pos = offset;
                size_t records = 0U;
                size_t clocks = 0U;
                size_t records_left = (size_t)sequence_count - sequence;
                do {
                    size_t bits = request->body[pos] & JTAG_SEQUENCE_TCK;
                    if (bits == 0U) {
                        bits = 64U;
                    }
                    clocks += bits;
                    pos += 1U + (bits + 7U) / 8U;
                    ++records;
                    if (records == records_left || ((request->body[pos] & JTAG_SEQUENCE_TMS) != 0U) != tms) {
                        break;
                    }
                    bool next_level;
                    if (!sequence_constant_tdi(&request->body[pos], &next_level) || next_level != level) {
                        break;
                    }
                } while (true);
                if (!debug_transport_jtag_repeat(tms, level, clocks)) {
                    return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_NOT_CONFIGURED);
                }
                offset = pos;
                sequence += records;
                continue;
            }
            uint8_t info = request->body[offset++];
            size_t bits = info & JTAG_SEQUENCE_TCK;
            if (bits == 0U) {
                bits = 64U;
            }
            size_t bytes = (bits + 7U) / 8U;
            uint8_t *tdo = (info & JTAG_SEQUENCE_TDO) != 0U ? &reply->body[reply_size] : NULL;
            if (!debug_transport_jtag_execute_sequence(&request->body[offset], tdo, bits, (info & JTAG_SEQUENCE_TMS) != 0U)) {
                return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_NOT_CONFIGURED);
            }
            if (tdo != NULL) {
                tdo[bytes - 1U] &= (uint8_t)(0xffU >> ((8U - bits % 8U) % 8U));
                reply_size += bytes;
            }
            offset += bytes;
            ++sequence;
        }
        reply->opcode = JTAG_OP_SEQUENCE;
        reply->status = PROBER_STATUS_OK;
        reply->body_length = (uint16_t)reply_size;
        return PROBER_STATUS_OK;
    }

    /* Fully captured, byte-aligned records already match the reply layout. */
    if (total_bits != 0U) {
        uint8_t *tdo = capture_directly ? &reply->body[0] : g_tunnel_workspace.jtag.tdo;
        /* Only pure four-wire writes may skip RX. Mixed records still need
         * a complete capture because the reply uses absolute bit offsets. */
        if (reply_size == 0U && transport.type == DEBUG_TRANSPORT_JTAG_GPIO)
            tdo = NULL;
        const bool ok = debug_transport_jtag_execute(g_tunnel_workspace.jtag.cycles.bytes, tdo, total_bits);
        if (!ok) {
            return reply_status(reply, JTAG_OP_SEQUENCE, PROBER_STATUS_NOT_CONFIGURED);
        }
    }

    if (!capture_directly && reply_size != 0U) {
        offset = 1U;
        size_t cycle_index = 0U;
        reply_size = 0U;
        for (sequence = 0U; sequence < sequence_count; ++sequence) {
            uint8_t info = request->body[offset++];
            size_t bits = info & JTAG_SEQUENCE_TCK;
            size_t bytes;

            if (bits == 0U) {
                bits = 64U;
            }
            bytes = (bits + 7U) / 8U;
            if ((info & JTAG_SEQUENCE_TDO) != 0U) {
                unpack_sequence_tdo(cycle_index, bits, &reply->body[reply_size]);
                reply_size += bytes;
            }
            cycle_index += bits;
            offset += bytes;
        }
    }
    reply->opcode = JTAG_OP_SEQUENCE;
    reply->status = PROBER_STATUS_OK;
    reply->body_length = (uint16_t)reply_size;
    return PROBER_STATUS_OK;
}

#define CJTAG_OP_ESCAPE_SEQUENCE 0x04U
#define CJTAG_OP_SET_FORMAT      0x05U
#define CJTAG_OP_ZERO_BIT_SCAN   0x06U
#define CJTAG_FORMAT_OSCAN1      9U

static probex_status_t handle_cjtag_primitive(const tunnel_frame_t *request, tunnel_reply_t *reply,
                                              uint32_t generation)
{
    const uint8_t opcode = request->opcode;
    if (!probex_board_info()->cjtag_supported) {
        return reply_status(reply, opcode, PROBER_STATUS_UNAVAILABLE);
    }
    if (request->body_length != (opcode == CJTAG_OP_ESCAPE_SEQUENCE ? 1U : 2U))
        return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
    const unsigned value = opcode == CJTAG_OP_ESCAPE_SEQUENCE ?
        request->body[0] : probex_load_le16(request->body);
    if (value == 0U || (opcode == CJTAG_OP_SET_FORMAT && value != CJTAG_FORMAT_OSCAN1))
        return reply_status(reply, opcode, PROBER_STATUS_INVALID_ARGUMENT);
    if (!debug_transport_drive_allowed(generation))
        return reply_status(reply, opcode, PROBER_STATUS_CANCELLED);

    riscv_dtm_invalidate();
    riscv_debug_invalidate();
    jtag_tap_invalidate();
    bool ok;
    if (opcode == CJTAG_OP_ESCAPE_SEQUENCE)
        ok = cjtag_gpio_escape_sequence((uint8_t)value);
    else if (opcode == CJTAG_OP_SET_FORMAT)
        ok = debug_transport_tap_reset();
    else
        ok = cjtag_gpio_zero_bit_scans((uint16_t)value);
    const probex_status_t status = !debug_transport_drive_allowed(generation) ? PROBER_STATUS_CANCELLED :
        ok ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    return reply_status(reply, opcode, status);
}

PROBER_DEBUG_RAMFUNC
probex_status_t tunnel_jtag_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply)
{
    const uint8_t opcode = request->opcode;
#ifdef PROBEX_JTAG25_DIAGNOSTICS
    /* Read the last snapshot even when a failed scan has released the pins. */
    if (request->tunnel_id == PROBER_TUNNEL_JTAG && opcode == JTAG_OP_LAB_SCAN_SNAPSHOT) {
        if (request->body_length == 1U && request->body[0] >= 2U && request->body[0] <= 5U) {
            probex_board_jtag_lab_arm_trace(request->body[0]);
            return reply_status(reply, opcode, PROBER_STATUS_OK);
        }
        if (request->body_length != 0U) {
            return reply_status(reply, opcode, PROBER_STATUS_LENGTH_MISMATCH);
        }
        if (tunnel_response_limit(session) < PROBEX_JTAG25_SNAPSHOT_BYTES) {
            return reply_status(reply, opcode, PROBER_STATUS_OVERFLOW);
        }
        reply_status(reply, opcode, PROBER_STATUS_OK);
        reply->body_length = probex_board_jtag_lab_snapshot(reply->body, tunnel_response_limit(session));
        return reply->body_length ? PROBER_STATUS_OK : reply_status(reply, opcode, PROBER_STATUS_INVALID_STATE);
    }
#endif
    if (opcode != JTAG_OP_GET_INTERFACE_INFO) {
        const debug_transport_status_t transport = debug_transport_get_status();
        if (!transport.configured) {
            return reply_status(reply, opcode, PROBER_STATUS_NOT_CONFIGURED);
        }
        const bool cjtag = request->tunnel_id == PROBER_TUNNEL_CJTAG;
        if (probex_pin_require(cjtag ? PROBEX_PIN_CJTAG : PROBEX_PIN_JTAG) != PROBER_STATUS_OK)
            return reply_status(reply, opcode, PROBER_STATUS_RESOURCE_CONFLICT);
        if (cjtag && opcode >= CJTAG_OP_ESCAPE_SEQUENCE && opcode <= CJTAG_OP_ZERO_BIT_SCAN) {
            return handle_cjtag_primitive(request, reply, transport.generation);
        }
    }

    switch (opcode) {
    case JTAG_OP_GET_INTERFACE_INFO:
        return handle_get_interface_info(request, reply, tunnel_response_limit(session));
    case JTAG_OP_EXECUTE:
        return handle_execute(request, reply, tunnel_response_limit(session));
    case JTAG_OP_SEQUENCE:
        return handle_sequence(request, reply, tunnel_response_limit(session));
    default:
        return reply_status(reply, opcode, PROBER_STATUS_UNSUPPORTED_OPCODE);
    }
}
