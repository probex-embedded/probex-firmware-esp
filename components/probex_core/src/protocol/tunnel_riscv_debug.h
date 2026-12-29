/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_RISCV_DEBUG_H
#define TUNNEL_RISCV_DEBUG_H

#include "tunnel_dispatch.h"
#include "riscv_debug.h"
#include "debug_transport.h"

#define RISCV_DEBUG_OP_GET_INTERFACE_INFO 0x01U
#define RISCV_DEBUG_OP_DMI_RESET          0x02U
#define RISCV_DEBUG_OP_DMI_READ           0x03U
#define RISCV_DEBUG_OP_DMI_WRITE          0x04U
#define RISCV_DEBUG_OP_GET_DM_INFO        0x05U
#define RISCV_DEBUG_OP_SELECT_HART        0x06U
#define RISCV_DEBUG_OP_GET_HART_STATUS    0x07U
#define RISCV_DEBUG_OP_HALT               0x08U
#define RISCV_DEBUG_OP_RESUME             0x09U
#define RISCV_DEBUG_OP_STEP               0x0AU
#define RISCV_DEBUG_OP_RESET_HART         0x0BU
#define RISCV_DEBUG_OP_WAIT_HART_STOP     0x0CU

#define RISCV_DEBUG_OP_READ_REGISTER        0x10U
#define RISCV_DEBUG_OP_WRITE_REGISTER       0x11U
#define RISCV_DEBUG_OP_READ_MEMORY          0x12U
#define RISCV_DEBUG_OP_WRITE_MEMORY         0x13U
#define RISCV_DEBUG_OP_READ_MEMORY_STREAM   0x15U
#define RISCV_DEBUG_OP_CANCEL_MEMORY_STREAM 0x16U
#define RISCV_DEBUG_OP_WRITE_MEMORY_STREAM  0x17U

#define RISCV_DEBUG_OP_ENUM_TRIGGERS         0x18U
#define RISCV_DEBUG_OP_GET_TRIGGER           0x19U
#define RISCV_DEBUG_OP_CONFIGURE_TRIGGER     0x1AU
#define RISCV_DEBUG_OP_CLEAR_TRIGGER         0x1BU
#define RISCV_DEBUG_OP_READ_REGISTERS_BATCH  0x1CU
#define RISCV_DEBUG_OP_WRITE_REGISTERS_BATCH 0x1DU
#define RISCV_DEBUG_OP_READ_MEMORY_PROGBUF   0x1EU
#define RISCV_DEBUG_OP_WRITE_MEMORY_PROGBUF  0x1FU

#define RISCV_DEBUG_OP_DTM_HARD_RESET             0x21U
#define RISCV_DEBUG_OP_PERIODIC_MEMORY_DUMP       0x22U
#define RISCV_DEBUG_OP_PERIODIC_MEMORY_BLOCK_DUMP 0x23U
#define RISCV_DEBUG_OP_PERIODIC_REGION_DUMP       0x2DU

/* Multi-region periodic sampler (0x2D) wire shape. The request is a 15-byte
 * header followed by one 16-byte entry per watched range; each response frame is
 * a 20-byte header followed by records of one timestamp and all ranges. */
#define RISCV_DEBUG_PERIODIC_REGION_MAX             RISCV_DEBUG_SAMPLE_REGION_MAX
#define RISCV_DEBUG_PERIODIC_REGION_REQUEST_HEADER  15U
#define RISCV_DEBUG_PERIODIC_REGION_REQUEST_ENTRY   16U
#define RISCV_DEBUG_PERIODIC_REGION_RESPONSE_HEADER 20U
#define RISCV_DEBUG_PERIODIC_REGION_TIMESTAMP_SIZE  8U
#define RISCV_DEBUG_PERIODIC_REGION_FLAG_LATE       (1U << 0)
#define RISCV_DEBUG_PERIODIC_REGION_PERIOD_MAX_US   10000000U
#define RISCV_DEBUG_OP_FILL_MEMORY                  0x24U
#define RISCV_DEBUG_OP_WRITE_MEMORY_BATCH           0x25U
#define RISCV_DEBUG_OP_READ_MEMORY_BATCH            0x26U
#define RISCV_DEBUG_OP_READ_MEMORY_SBA              0x27U
#define RISCV_DEBUG_OP_WRITE_MEMORY_SBA             0x28U
#define RISCV_DEBUG_OP_MEMORY_RING_READ_SBA         0x29U
#define RISCV_DEBUG_OP_MEMORY_RING_WRITE_SBA        0x2AU
#define RISCV_DEBUG_OP_VERIFY_TARGET_PRESENCE       0x2BU
#define RISCV_DEBUG_OP_READ_MEMORY_ABSTRACT         0x2EU
#define RISCV_DEBUG_OP_WRITE_MEMORY_ABSTRACT        0x2FU
/* 1.31, capability bit 44. Request: [opcode, XLEN bytes (4|8)].
 * Structured reply: [opcode, OK, primary status, cleanup status, flags,
 * first primary/preflight cmderr]. */
#define RISCV_DEBUG_OP_FENCE_I          0x30U
#define RISCV_DEBUG_OP_RTT_READ_UP_SBA  0x31U
/* Same 28-byte header as RTT read-up, followed by limit data bytes. */
#define RISCV_DEBUG_OP_RTT_WRITE_DOWN_SBA 0x38U
#define RISCV_DEBUG_FENCE_RESPONSE_SIZE 4U

/* Capability bit 54. Ordered mixed CSR operations on the halted hart.
 * Request: [opcode, count] + count * [kind (0 read, 1 write), csr LE16, value LE64].
 * Reads set value to zero. RV32 writes must have zero high bits. MISA writes
 * must be last. Reply: [opcode, OK, XLEN bytes, count] + count *
 * [item status, value LE64]. Value is zero for writes and failed reads. */
#define RISCV_DEBUG_OP_CSR_BATCH 0x39U
#define RISCV_DEBUG_CSR_BATCH_MAX 16U
#define RISCV_DEBUG_OP_GET_JTAG_CHAIN 0x41U
#define RISCV_DEBUG_OP_WAIT_STOP_SNAPSHOT 0x3EU /* Capability bit 63. */
#define RISCV_DEBUG_OP_DM_WALK 0x3DU /* Capability bit 62. */
#define RISCV_DEBUG_OP_STOP_SNAPSHOT 0x3CU /* Capability bit 61. */
#define RISCV_DEBUG_OP_DM_READV 0x3BU /* Capability bit 60. */
#define RISCV_DEBUG_OP_RV32_NATIVE 0x3AU /* Capability bit 55. */

/* GET_NATIVE_DEBUG_CAPS RV32 action bits for the base RISC-V tunnel.
 * Bits 0..6 describe RV32_NATIVE subcommands. */
#define RV32_DEBUG_CAP_CORE_STATUS (1UL << 7)
#define RV32_DEBUG_CAP_HALT        (1UL << 8)
#define RV32_DEBUG_CAP_RESUME      (1UL << 9)
#define RV32_DEBUG_CAP_STEP        (1UL << 10)
#define RV32_DEBUG_CAP_WAIT_STOP   (1UL << 11)
#define RV32_DEBUG_CAP_STOP_SNAPSHOT      (1UL << 12)
#define RV32_DEBUG_CAP_WAIT_STOP_SNAPSHOT (1UL << 13)
#define RV32_DEBUG_CAP_DM_READV           (1UL << 14)
#define RV32_DEBUG_CAP_DM_WALK            (1UL << 15)

static inline bool direct_dm_supported(debug_transport_type_t type)
{
    return debug_transport_is_direct_dmi(type);
}

static inline bool trv_dm_supported(debug_transport_type_t type)
{
    return direct_dm_supported(type) || type == DEBUG_TRANSPORT_JTAG_GPIO || type == DEBUG_TRANSPORT_CJTAG_GPIO;
}

#ifdef PROBEX_ENABLE_RV32_NATIVE_DEBUG
uint32_t tunnel_rv32_native_actions(void);
#endif

/* 1.30, capability bit 43. Scalar memory width bit7 requests exact no-replay
 * access. Only generic and SBA opcodes implement it; progbuf/abstract reject.
 * Reply: [opcode, OK, primary_status, flags, completed_items LE16, stage,
 * cleanup_status] followed by completed_items*width read bytes. Outer OK means
 * result delivered, not memory-operation success. Other memory commands do not
 * accept this flag. Old unflagged memory requests retain legacy RAM semantics. */
#define RISCV_DEBUG_MEMORY_EXACT_FLAG       0x80U
#define RISCV_DEBUG_MEMORY_EXACT_REPLY_SIZE 6U

#if PROBEX_ENABLE_RISCV
probex_status_t tunnel_riscv_debug_handle(probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply);
bool tunnel_riscv_debug_stream_active(void);
bool tunnel_riscv_debug_paced_sample_active(void);
bool tunnel_riscv_debug_sample_buffered(void);
void tunnel_riscv_debug_prefetch_samples(tunnel_reply_t *storage);
bool tunnel_riscv_debug_write_stream_active(void);
bool tunnel_riscv_debug_stream_ready(void);
bool tunnel_riscv_debug_any_stream_active(void);
probex_status_t tunnel_riscv_debug_stream_continue(tunnel_reply_t *reply);
/* Stop autonomous read/sampling streams and owe one fault frame naming `status`,
 * for a frame the host never collected. The session, its hello and the target
 * transport survive: only the stream is given up. */
/* opcode=0 selects the active stream; an explicit autonomous opcode also
 * reports a dropped pending final frame after the producer became inactive. */
void tunnel_riscv_debug_abort_stream(uint8_t status, uint8_t opcode);
/* Whether a stopped stream still owes the host that fault frame. */
bool tunnel_riscv_debug_stream_abort_pending(void);
void tunnel_riscv_debug_invalidate(void);
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
/** Close an open SBA prefetch while retaining the logical stream offset.
 * @return Status of the SBA cleanup.
 */
probex_status_t tunnel_riscv_debug_pause_memory_read(void);
#endif
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
/** Close a retained SBA write while keeping protocol-level stream offsets.
 * @return Status of stopping SBA autoincrement on the current transport.
 */
probex_status_t tunnel_riscv_debug_pause_memory_write(void);
#endif

void tunnel_riscv_debug_reject_write_window(void);
bool tunnel_riscv_debug_discard_write_fragment(const tunnel_frame_t *request);
#else
static inline bool tunnel_riscv_debug_stream_active(void) { return false; }
static inline bool tunnel_riscv_debug_paced_sample_active(void) { return false; }
static inline bool tunnel_riscv_debug_sample_buffered(void) { return false; }
static inline void tunnel_riscv_debug_prefetch_samples(tunnel_reply_t *storage) { (void)storage; }
static inline bool tunnel_riscv_debug_write_stream_active(void) { return false; }
static inline bool tunnel_riscv_debug_stream_ready(void) { return false; }
static inline bool tunnel_riscv_debug_any_stream_active(void) { return false; }
static inline probex_status_t tunnel_riscv_debug_stream_continue(tunnel_reply_t *reply)
{
    (void)reply;
    return PROBER_STATUS_UNAVAILABLE;
}
static inline void tunnel_riscv_debug_abort_stream(uint8_t status, uint8_t opcode)
{
    (void)status;
    (void)opcode;
}
static inline bool tunnel_riscv_debug_stream_abort_pending(void) { return false; }
static inline void tunnel_riscv_debug_invalidate(void) {}
static inline void tunnel_riscv_debug_reject_write_window(void) {}
static inline bool tunnel_riscv_debug_discard_write_fragment(const tunnel_frame_t *request)
{
    (void)request;
    return false;
}
#endif
#endif
