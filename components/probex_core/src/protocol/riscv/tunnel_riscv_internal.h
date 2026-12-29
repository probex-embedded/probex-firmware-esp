/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_TUNNEL_RISCV_INTERNAL_H
#define PROBEX_TUNNEL_RISCV_INTERNAL_H

#include "tunnel_riscv_debug.h"
#include "tunnel_workspace.h"

#include <stddef.h>
#include <string.h>

#include "board_hal.h"
#ifndef PROBEX_DUAL_TRANSPORT
#include "cdc_uart_bridge.h"
#endif
#include "cjtag_gpio.h"
#include "debug_transport.h"
#include "probex_layout.h"
#include "probex_memory.h"
#include "probex_pal.h"
#include "probex_transport.h"
#include "probex_watchdog.h"
#include "riscv_debug.h"
#include "riscv_dtm.h"
#include "scan_overlay.h"
#include "wch_sdi.h"

#define TUNNEL_RISCV_CAP_DTM_DISCOVERY              (1UL << 0)
#define TUNNEL_RISCV_CAP_DMI_READ                   (1UL << 1)
#define TUNNEL_RISCV_CAP_DMI_WRITE                  (1UL << 2)
#define TUNNEL_RISCV_CAP_DMI_RESET                  (1UL << 3)
#define TUNNEL_RISCV_CAP_DTM_HARD_RECOVERY          (1UL << 4)
#define TUNNEL_RISCV_CAP_DM_INFO                    (1UL << 5)
#define TUNNEL_RISCV_CAP_HART_RUN_CONTROL           (1UL << 6)
#define TUNNEL_RISCV_CAP_ABSTRACT_REGISTER          (1UL << 7)
#define TUNNEL_RISCV_CAP_SBA_MEMORY                 (1UL << 8)
#define TUNNEL_RISCV_CAP_TRIGGER_CONTROL            (1UL << 9)
#define TUNNEL_RISCV_CAP_ABSTRACT_MEMORY            (1UL << 10)
#define TUNNEL_RISCV_CAP_PROGBUF_MEMORY             (1UL << 11)
#define TUNNEL_RISCV_CAP_SBA_STREAMING              (1UL << 12)
#define TUNNEL_RISCV_CAP_MEMORY_READ_STREAM         (1UL << 15)
#define TUNNEL_RISCV_CAP_MEMORY_WRITE_STREAM        (1UL << 16)
#define TUNNEL_RISCV_CAP_REGISTER_BATCH             (1UL << 17)
#define TUNNEL_RISCV_CAP_WAIT_HART_STOP             (1UL << 18)
#define TUNNEL_RISCV_CAP_MEMORY_METHOD              (1UL << 19)
#define TUNNEL_RISCV_CAP_PERIODIC_MEMORY_DUMP       (1UL << 27)
#define TUNNEL_RISCV_CAP_PERIODIC_MEMORY_BLOCK_DUMP (1UL << 28)
/* Capability words 1..3 extend the original 32-bit mask to 128 bits; word 0
 * is full, so every capability added from tunnel 1.25 on lives in a word
 * above bit 31. Hosts must accept GET_INTERFACE_INFO replies longer than
 * the layout they know and treat absent words as zero. */
#define TUNNEL_RISCV_CAP1_VERIFY_TARGET_PRESENCE (1UL << 0)
#define TUNNEL_RISCV_CAP1_RESET_TRANSACTION      (1UL << 1)
#define TUNNEL_RISCV_CAP1_HART_RESET_TRANSACTION (1UL << 2)
#define TUNNEL_RISCV_CAP1_PERIODIC_REGION_DUMP   (1UL << 3)
/* START accepts flags bit0 (halt after reset): the NDM mechanism writes
 * DMCONTROL.NDMRESET and DMCONTROL.HALTREQ in one write, other mechanisms
 * leave the halt request to the host. */
#define TUNNEL_RISCV_CAP1_RESET_HALT_FLAG (1UL << 4)
/* START mechanism 3 (register-write reset, SoC PPOR and similar). */
#define TUNNEL_RISCV_CAP1_SOC_REGISTER_RESET (1UL << 5)
/* START mechanism 4 (private-TAP GPCR soft reset). */
#define TUNNEL_RISCV_CAP1_GPCR_SOFT_RESET (1UL << 6)
/* `dmstatus.anyhavereset` is reported once and cleared, so a host sees a target
 * self-reset as an edge rather than as a bit that is set for ever. Without this
 * advertised, a host must not act on the bit at all - it only says the hart has
 * been reset at some point, and acting on it means halting a running target ten
 * times a second. */
#define TUNNEL_RISCV_CAP1_RESET_FLAG_IS_ONESHOT (1UL << 7)
/* Explicit abstract-only memory commands; target support is discovered
 * independently when the command is attempted. */
#define TUNNEL_RISCV_CAP1_MEMORY_ABSTRACT_ONLY (1UL << 8)
#define TUNNEL_RISCV_CAP1_TRIGGER_MATCH        (1UL << 9)
#define TUNNEL_RISCV_CAP1_TRIGGER_NAPOT        (1UL << 10)
#define TUNNEL_RISCV_CAP1_MEMORY_EXACT         (1UL << 11)
#define TUNNEL_RISCV_CAP1_FENCE_I              (1UL << 12)
#define TUNNEL_RISCV_CAP1_RTT_READ_UP_SBA      (1UL << 15)
#define TUNNEL_RISCV_CAP1_WCH_SDI_REGISTERS    (1UL << 20)
#define TUNNEL_RISCV_CAP1_RTT_WRITE_DOWN_SBA   (1UL << 21)
#define TUNNEL_RISCV_CAP1_SBA_DMA              (1UL << 17)
#define TUNNEL_RISCV_CAP1_SBA_DMA_READ         (1UL << 18)
#define TUNNEL_RISCV_CAP1_SBA_DMA_WRITE        (1UL << 19)
#define TUNNEL_RISCV_CAP1_PROGBUF_WORD_ACCESS  (1UL << 13)
#define TUNNEL_RISCV_CAP_MEMORY_BATCH          (1UL << 29)
/* Advertise the explicit SBA-only read/write opcodes (0x27/0x28), so hosts
 * can use them without assuming support from the tunnel version. */
#define TUNNEL_RISCV_CAP_MEMORY_SBA_ONLY (1UL << 30)
#define TUNNEL_RISCV_CAP_MEMORY_RING_SBA (1UL << 31)

#define TUNNEL_RISCV_CAPABILITIES                                                                                                                             \
    (TUNNEL_RISCV_CAP_DTM_DISCOVERY | TUNNEL_RISCV_CAP_DMI_READ | TUNNEL_RISCV_CAP_DMI_WRITE | TUNNEL_RISCV_CAP_DMI_RESET |                                   \
     TUNNEL_RISCV_CAP_DTM_HARD_RECOVERY | TUNNEL_RISCV_CAP_DM_INFO | TUNNEL_RISCV_CAP_HART_RUN_CONTROL | TUNNEL_RISCV_CAP_ABSTRACT_REGISTER |                 \
     TUNNEL_RISCV_CAP_SBA_MEMORY | TUNNEL_RISCV_CAP_TRIGGER_CONTROL | TUNNEL_RISCV_CAP_ABSTRACT_MEMORY | TUNNEL_RISCV_CAP_PROGBUF_MEMORY |                    \
     TUNNEL_RISCV_CAP_SBA_STREAMING | TUNNEL_RISCV_CAP_MEMORY_READ_STREAM | TUNNEL_RISCV_CAP_MEMORY_WRITE_STREAM | TUNNEL_RISCV_CAP_REGISTER_BATCH |          \
     TUNNEL_RISCV_CAP_WAIT_HART_STOP | TUNNEL_RISCV_CAP_MEMORY_METHOD | TUNNEL_RISCV_CAP_PERIODIC_MEMORY_DUMP | TUNNEL_RISCV_CAP_PERIODIC_MEMORY_BLOCK_DUMP | \
     TUNNEL_RISCV_CAP_MEMORY_BATCH | TUNNEL_RISCV_CAP_MEMORY_SBA_ONLY | TUNNEL_RISCV_CAP_MEMORY_RING_SBA)

/* Capability words 1..3 of the 128-bit GET_INTERFACE_INFO mask. Word 0 is
 * TUNNEL_RISCV_CAPABILITIES above. */
#define TUNNEL_RISCV_CAP1_WAIT_STOP_SNAPSHOT (1UL << 31)
#define TUNNEL_RISCV_CAP1_DM_WALK (1UL << 30)
#define TUNNEL_RISCV_CAP1_STOP_SNAPSHOT (1UL << 29)
#define TUNNEL_RISCV_CAP1_DM_READV (1UL << 28)
#define TUNNEL_RISCV_CAP1_CSR_BATCH (1UL << 22)
#define TUNNEL_RISCV_CAP1_GD32VF103_CHAIN (1UL << 26)
#define TUNNEL_RISCV_CAP1_WIDE_WRITE_WINDOW (1UL << 27)
#define TUNNEL_RISCV_CAPABILITIES_WORD1                                                                                                                      \
    (TUNNEL_RISCV_CAP1_VERIFY_TARGET_PRESENCE | TUNNEL_RISCV_CAP1_RESET_TRANSACTION | TUNNEL_RISCV_CAP1_HART_RESET_TRANSACTION |                             \
     TUNNEL_RISCV_CAP1_PERIODIC_REGION_DUMP | TUNNEL_RISCV_CAP1_RESET_HALT_FLAG | TUNNEL_RISCV_CAP1_SOC_REGISTER_RESET | TUNNEL_RISCV_CAP1_GPCR_SOFT_RESET | \
     TUNNEL_RISCV_CAP1_RESET_FLAG_IS_ONESHOT | TUNNEL_RISCV_CAP1_MEMORY_ABSTRACT_ONLY | TUNNEL_RISCV_CAP1_TRIGGER_MATCH | TUNNEL_RISCV_CAP1_TRIGGER_NAPOT |  \
     TUNNEL_RISCV_CAP1_FENCE_I | TUNNEL_RISCV_CAP1_MEMORY_EXACT | TUNNEL_RISCV_CAP1_RTT_READ_UP_SBA | TUNNEL_RISCV_CAP1_RTT_WRITE_DOWN_SBA | \
     TUNNEL_RISCV_CAP1_PROGBUF_WORD_ACCESS | TUNNEL_RISCV_CAP1_CSR_BATCH)
#define TUNNEL_RISCV_CAPS_DIRECT_DMI \
    (TUNNEL_RISCV_CAP_DTM_DISCOVERY | TUNNEL_RISCV_CAP_DMI_READ | TUNNEL_RISCV_CAP_DMI_WRITE)
#define TUNNEL_RISCV_CAPS_DIRECT_DM \
    (TUNNEL_RISCV_CAP_DM_INFO | TUNNEL_RISCV_CAP_HART_RUN_CONTROL | TUNNEL_RISCV_CAP_ABSTRACT_REGISTER | \
     TUNNEL_RISCV_CAP_SBA_MEMORY | TUNNEL_RISCV_CAP_TRIGGER_CONTROL | TUNNEL_RISCV_CAP_ABSTRACT_MEMORY | \
     TUNNEL_RISCV_CAP_PROGBUF_MEMORY | TUNNEL_RISCV_CAP_REGISTER_BATCH | TUNNEL_RISCV_CAP_WAIT_HART_STOP | \
     TUNNEL_RISCV_CAP_MEMORY_METHOD | TUNNEL_RISCV_CAP_MEMORY_BATCH | TUNNEL_RISCV_CAP_MEMORY_SBA_ONLY)
#define TUNNEL_RISCV_CAPS_DIRECT_DM_WORD1 \
    (TUNNEL_RISCV_CAP1_MEMORY_ABSTRACT_ONLY | TUNNEL_RISCV_CAP1_TRIGGER_MATCH | TUNNEL_RISCV_CAP1_TRIGGER_NAPOT | \
     TUNNEL_RISCV_CAP1_FENCE_I | TUNNEL_RISCV_CAP1_MEMORY_EXACT | TUNNEL_RISCV_CAP1_PROGBUF_WORD_ACCESS | TUNNEL_RISCV_CAP1_CSR_BATCH)

#define TUNNEL_RISCV_CAPABILITIES_WORD2 0UL
#define TUNNEL_RISCV_CAPABILITIES_WORD3 0UL

#ifdef PROBEX_ENABLE_RV32_NATIVE_DEBUG
/** Dispatch one bounded RV32 native debug transaction.
 * @param[in] session Negotiated USB session and connection nonce.
 * @param[in] request Decoded native-debug tunnel request.
 * @param[out] reply Destination for the operation result and cleanup status.
 * @param[in] generation Generation of the currently bound target transport.
 * @return Tunnel response status.
 */
probex_status_t trv_rv32_native(const probex_session_t *session, const tunnel_frame_t *request, tunnel_reply_t *reply, uint32_t generation);
#endif

#define RISCV_DEBUG_WAIT_MAX_POLLS                            64U
#define RISCV_DEBUG_WAIT_FLAG_REGISTERS_VALID                 (1U << 0)
#define RISCV_DEBUG_WAIT_FLAG_TRIGGER_VALID                   (1U << 1)
#define RISCV_DEBUG_WAIT_FLAG_EXPIRED                         (1U << 2)
#define RISCV_DEBUG_WAIT_FLAG_TRIGGER_SCAN_INCOMPLETE         (1U << 3)
#define RISCV_DEBUG_WAIT_FLAG_TRIGGER_INFERRED_DPC            (1U << 4)
#define RISCV_DEBUG_WAIT_FLAG_TRIGGER_ATTRIBUTION_UNAVAILABLE (1U << 5)
#define RISCV_DEBUG_WAIT_STATE_RUNNING                        0U
#define RISCV_DEBUG_WAIT_STATE_HALTED                         1U
#define RISCV_DEBUG_WAIT_STATE_UNAVAILABLE                    2U

#define RISCV_DEBUG_BATCH_HEADER_SIZE         2U
#define RISCV_DEBUG_BATCH_REPLY_HEADER_SIZE   2U
#define RISCV_DEBUG_BATCH_WRITE_MIN_ITEM_SIZE 7U
/* Preserve the accepted count for mixed widths. Every reply is also checked
 * against the negotiated body limit before any target operation. */
#define RISCV_DEBUG_MAX_BATCH_READ_COUNT      818U
#define RISCV_DEBUG_MAX_BATCH_WRITE_COUNT     ((PROBER_MAX_WIRE_PAYLOAD - RISCV_DEBUG_BATCH_HEADER_SIZE) / RISCV_DEBUG_BATCH_WRITE_MIN_ITEM_SIZE)

#define RISCV_DEBUG_MEMORY_FLAG_PHYSICAL        (1U << 0)
#define RISCV_DEBUG_MEMORY_FLAGS_MASK           RISCV_DEBUG_MEMORY_FLAG_PHYSICAL
#define RISCV_DEBUG_FILL_HEADER_SIZE            15U
#define RISCV_DEBUG_MEMORY_BATCH_HEADER_SIZE    3U
#define RISCV_DEBUG_MEMORY_BATCH_REPLY_SIZE     2U
#define RISCV_DEBUG_MEMORY_BATCH_ADDRESS_SIZE   8U
#define RISCV_DEBUG_MEMORY_BATCH_READ_ITEM_SIZE 9U
#define RISCV_DEBUG_MEMORY_BATCH_MIN_WRITE_ITEM 10U
#define RISCV_DEBUG_MEMORY_FILL_MAX_COUNT       65536U
#define RISCV_DEBUG_MEMORY_RING_HEADER_SIZE     31U
#define RISCV_DEBUG_MEMORY_RING_REPLY_SIZE      10U
/* Keep the fused frame below the qualified near-maximum USB boundary. The
 * 8,152-byte streamed-write envelope has an 8,188-byte total frame and avoids
 * the controller/DMA edge cases seen with 8,176+ byte payload corners. */
#define RISCV_DEBUG_MEMORY_RING_MAX_READ  8152U
#define RISCV_DEBUG_MEMORY_RING_MAX_WRITE 8152U

#define RISCV_DEBUG_STREAM_RESPONSE_HEADER 10U
#define RISCV_DEBUG_WRITE_STREAM_HEADER    32U
#define RISCV_DEBUG_WRITE_STREAM_START     (1U << 0)
#define RISCV_DEBUG_PACED_BATCH_PERIOD_US  250U
/* Allow for dispatch jitter in addition to the measured SBA setup time. */
#define RISCV_DEBUG_PACED_MARGIN_US        250U
/* Both autonomous streams abandon themselves after this much time without
 * progress, so a host that vanishes mid-stream cannot wedge the tunnel in
 * BUSY until it explicitly cancels. Write-stream progress is an accepted
 * host frame; read-stream progress is an emitted response chunk. */
#define RISCV_DEBUG_STREAM_TIMEOUT_SECONDS          2U
#define RISCV_DEBUG_PERIODIC_RESPONSE_HEADER        14U
#define RISCV_DEBUG_PERIODIC_BLOCK_RESPONSE_HEADER  26U
#define RISCV_DEBUG_PERIODIC_BLOCK_TIMESTAMP_SIZE   16U
#define RISCV_DEBUG_PERIODIC_BLOCK_ALIGNED_ENVELOPE (1U << 0)
#define RISCV_DEBUG_STREAM_MAX_CHUNK                ((RISCV_DEBUG_MAX_MEMORY_TRANSFER / 8U) * 8U)

typedef struct memory_write_stream {
    uint64_t address;
    uint64_t logical_offset;
    uint64_t committed_offset;
    uint64_t total_length;
    uint64_t inactivity_deadline;
    uint16_t sequence;
    uint8_t access_size;
    bool active;
    probex_status_t status;
    bool reject_continuations;
    bool sba_continuing;
} memory_write_stream_t;

typedef struct memory_read_stream {
    uint64_t address;
    uint64_t logical_offset;
    uint64_t total_length;
    uint64_t inactivity_deadline;
    uint32_t span_length;
    uint32_t chunk_length;
    uint16_t sequence;
    uint8_t access_size;
    bool active;
    /* Make the 64-bit-alignment tail explicit and stable. */
    uint8_t sba_state;
    uint8_t reserved[3];
} memory_read_stream_t;

PROBER_LAYOUT_ASSERT_SIZE(memory_read_stream_t, 48U);
PROBER_LAYOUT_ASSERT_ALIGN(memory_read_stream_t, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(memory_read_stream_t, address, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(memory_read_stream_t, span_length, 32U);
PROBER_LAYOUT_ASSERT_OFFSET(memory_read_stream_t, sequence, 40U);
PROBER_LAYOUT_ASSERT_OFFSET(memory_read_stream_t, access_size, 42U);
PROBER_LAYOUT_ASSERT_OFFSET(memory_read_stream_t, active, 43U);
PROBER_LAYOUT_ASSERT_OFFSET(memory_read_stream_t, sba_state, 44U);
PROBER_LAYOUT_ASSERT_ADJACENT(memory_read_stream_t, sba_state, reserved);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(memory_read_stream_t, reserved);

typedef struct periodic_memory_dump_stream {
    uint64_t address;
    uint32_t total_samples;
    uint32_t next_sample;
    uint32_t probe_cpu_hz;
    uint16_t samples_per_frame;
    uint16_t sequence;
    uint8_t access_size;
    bool active;
    uint16_t reserved[3];
} periodic_memory_dump_stream_t;

typedef struct periodic_memory_block_dump_stream {
    riscv_debug_memory_block_plan_t plan;
    uint32_t requested_length;
    uint32_t total_samples;
    uint32_t next_sample;
    uint32_t probe_cpu_hz;
    uint16_t samples_per_frame;
    uint16_t sequence;
    uint8_t options;
    bool active;
    uint8_t reserved[2];
} periodic_memory_block_dump_stream_t;

/* One watched range. The 16-byte stride is the wire entry shape, so the layout
 * asserts below are about the request parser, not about internal packing. */
/* Several ranges sampled at one instant, with one timestamp per sample set.
 * `next_due_cycle` is zero while the stream is free-running, which keeps the
 * 0x22 cadence contract: no wait at all, samples taken back to back. */
typedef struct periodic_memory_region_dump_stream {
    uint64_t next_due_cycle;
    uint64_t period_cycles;
    uint32_t total_samples;
    uint32_t next_sample;
    uint32_t probe_cpu_hz;
    uint32_t sample_bytes;
    uint16_t samples_per_frame;
    uint16_t sequence;
    uint8_t region_count;
    bool active;
    uint8_t failed_region;
    /* 0xFF selects per-region widths. */
    uint8_t access_size;
    bool buffered_paced;
    bool paced_stream;
    uint8_t reserved[2];
    uint32_t prepare_cycles;
    riscv_debug_sample_region_t regions[RISCV_DEBUG_PERIODIC_REGION_MAX];
} periodic_memory_region_dump_stream_t;

void trv_discard_sample_prefetch(void);
/** Invalidate cached SEGGER RTT layout metadata after a target/session change. */

PROBER_LAYOUT_ASSERT_SIZE(periodic_memory_region_dump_stream_t, 48U + 16U * RISCV_DEBUG_PERIODIC_REGION_MAX);
PROBER_LAYOUT_ASSERT_ALIGN(periodic_memory_region_dump_stream_t, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(periodic_memory_region_dump_stream_t, period_cycles, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(periodic_memory_region_dump_stream_t, region_count, 36U);
PROBER_LAYOUT_ASSERT_OFFSET(periodic_memory_region_dump_stream_t, regions, 48U);


static inline bool valid_memory_width(uint8_t width)
{
    return (width == 1U) || (width == 2U) || (width == 4U) || (width == 8U);
}

static inline bool memory_range_overflows(uint64_t address, uint8_t width, uint32_t count)
{
    uint64_t length = (uint64_t)width * count;
    return (length == 0U) || (address > UINT64_MAX - (length - 1U));
}


extern uint32_t g_trv_bound_generation;
extern memory_read_stream_t g_trv_read_stream;
extern memory_write_stream_t g_trv_write_stream;
extern periodic_memory_dump_stream_t g_trv_periodic_stream;
extern periodic_memory_block_dump_stream_t g_trv_periodic_block_stream;
extern periodic_memory_region_dump_stream_t g_trv_periodic_region_stream;
extern uint8_t g_trv_stream_abort_opcode;
extern uint8_t g_trv_stream_abort_status;
extern uint8_t g_trv_last_stream_opcode;

probex_status_t trv_reply_status(tunnel_reply_t *reply, uint8_t opcode, probex_status_t status);
void trv_expire_inactive_read_stream(void);
void trv_store_width(uint8_t *destination, uint8_t width, uint64_t value);
uint64_t trv_load_width(const uint8_t *source, uint8_t width);
probex_status_t trv_handle_fill_memory(const tunnel_frame_t *request, tunnel_reply_t *reply);
probex_status_t trv_handle_write_memory_batch(const tunnel_frame_t *request, tunnel_reply_t *reply);
probex_status_t trv_handle_stop_snapshot(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_readv(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_read_memory_batch(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_rtt_transfer(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_memory_ring(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_memory(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_memory_read_stream(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_periodic_memory_dump(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_periodic_memory_block_dump(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_periodic_memory_region_dump(const tunnel_frame_t *request, tunnel_reply_t *reply, uint16_t response_limit);
probex_status_t trv_handle_memory_write_stream(const tunnel_frame_t *request, tunnel_reply_t *reply);
probex_status_t trv_handle_cancel_memory_stream(const tunnel_frame_t *request, tunnel_reply_t *reply);

#endif
