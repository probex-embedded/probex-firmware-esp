/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file riscv_debug.h @brief Selected-hart control, register access, and target memory. */
/** @defgroup probex_target Target debug
 * @brief Register, memory, and timed capture interfaces above the wire transport.
 */
/** @addtogroup probex_target
 * @{ */
#ifndef RISCV_DEBUG_H
#define RISCV_DEBUG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "probex_layout.h"
#include "probex_protocol.h"

#define RISCV_DEBUG_MAX_MEMORY_TRANSFER (PROBER_MAX_WIRE_PAYLOAD - 12U)
#define RISCV_DEBUG_MAX_TRIGGERS        32U
#define RISCV_DEBUG_SAMPLE_REGION_MAX  16U

/* Every caller validates the access size to 1/2/4/8 through
 * `sbaccess_encoding()`/the memory-block planner before this check, so the mask
 * form is exactly `value % access_size == 0`. Keeping the check as a mask avoids
 * linking the 64-bit `__umoddi3` runtime helper (~850 bytes of ILM) into the
 * 128 KiB RAM image. */
static inline bool riscv_debug_aligned64(uint64_t value, uint8_t access_size)
{
    return (value & (uint64_t)(access_size - 1U)) == 0U;
}

typedef enum riscv_debug_memory_path {
    RISCV_DEBUG_MEMORY_PATH_FALLBACK = 0,
    RISCV_DEBUG_MEMORY_PATH_SBA_STREAM = 1,
    RISCV_DEBUG_MEMORY_PATH_SBA_PIPELINE = 2,
    RISCV_DEBUG_MEMORY_PATH_SBA_BASIC = 3,
} riscv_debug_memory_path_t;

/* Guarded, single-hart FENCE.I. Requires an acquired selected-hart context.
 * Poll limits bound DMI work, not elapsed wall time. No automatic resume. */
#define RISCV_DEBUG_FENCE_SUBMISSION_ATTEMPTED (1U << 0)
#define RISCV_DEBUG_FENCE_COMPLETED            (1U << 1)
#define RISCV_DEBUG_FENCE_CONTEXT_RESTORED     (1U << 2)
#define RISCV_DEBUG_FENCE_CONTEXT_UNCERTAIN    (1U << 3)
typedef struct riscv_debug_fence_result {
    uint8_t primary_status;
    uint8_t cleanup_status;
    uint8_t flags;
    uint8_t observed_cmderr; /* First nonzero primary/preflight error, not cleanup. */
} riscv_debug_fence_result_t;
probex_status_t riscv_debug_fence_i(uint8_t xlen_bytes, riscv_debug_fence_result_t *result);

#define RISCV_DEBUG_CAP_RUN_CONTROL          (1UL << 0)
#define RISCV_DEBUG_CAP_ABSTRACT_REG32       (1UL << 1)
#define RISCV_DEBUG_CAP_ABSTRACT_REG64       (1UL << 2)
#define RISCV_DEBUG_CAP_MEMORY_SBA           (1UL << 3)
#define RISCV_DEBUG_CAP_TRIGGER_CONTROL      (1UL << 4)
#define RISCV_DEBUG_CAP_HART_RESET           (1UL << 5)
#define RISCV_DEBUG_CAP_MEMORY_ABSTRACT      (1UL << 6)
#define RISCV_DEBUG_CAP_MEMORY_PROGBUF       (1UL << 7)
#define RISCV_DEBUG_CAP_SBA_AUTOINCREMENT    (1UL << 8)
#define RISCV_DEBUG_CAP_SBA_PIPELINED_READ   (1UL << 9)
#define RISCV_DEBUG_CAP_MEMORY_PROGBUF_BURST (1UL << 10)

#define RISCV_HART_STATUS_HALTED        (1U << 0)
#define RISCV_HART_STATUS_RUNNING       (1U << 1)
#define RISCV_HART_STATUS_UNAVAILABLE   (1U << 2)
#define RISCV_HART_STATUS_NONEXISTENT   (1U << 3)
#define RISCV_HART_STATUS_RESUME_ACK    (1U << 4)
#define RISCV_HART_STATUS_HAVE_RESET    (1U << 5)
#define RISCV_HART_STATUS_AUTHENTICATED (1U << 6)

#define RISCV_TRIGGER_KIND_LOAD    (1U << 0)
#define RISCV_TRIGGER_KIND_STORE   (1U << 1)
#define RISCV_TRIGGER_KIND_EXECUTE (1U << 2)

#define RISCV_TRIGGER_MODE_M  (1U << 0)
#define RISCV_TRIGGER_MODE_S  (1U << 1)
#define RISCV_TRIGGER_MODE_U  (1U << 2)
#define RISCV_TRIGGER_MODE_VS (1U << 3)
#define RISCV_TRIGGER_MODE_VU (1U << 4)

typedef struct riscv_debug_info {
    uint32_t transport_generation;
    uint32_t selected_hart;
    uint32_t dmstatus;
    uint32_t abstractcs;
    uint32_t sbcs;
    uint32_t capabilities;
    bool initialized;
    uint8_t dm_version;
    uint8_t hartsel_bits;
    uint8_t datacount;
    uint8_t progbufsize;
    uint8_t sbasize;
    uint8_t sbaccess_mask;
    uint8_t last_cmderr;
    uint8_t last_sberror;
    uint8_t reserved[3];
} riscv_debug_info_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_debug_info_t, 36U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_debug_info_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_debug_info_t, transport_generation, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_debug_info_t, initialized, 24U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_debug_info_t, reserved);

typedef struct riscv_hart_status {
    uint32_t hart_index;
    uint32_t dmstatus;
    uint8_t flags;
    uint8_t reserved[3];
} riscv_hart_status_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_hart_status_t, 12U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_hart_status_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_hart_status_t, flags, 8U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_hart_status_t, reserved);

/* Segmented NDM reset backend, owned by the cooperative reset transaction.
 * Zero initialize before first use; never discard an attempted reset on error. */
typedef struct riscv_ndm_reset {
    uint32_t dmcontrol_base;
    uint32_t hart_index;
    uint32_t transport_generation;
    uint8_t attempted;
    uint8_t deasserted;
    uint8_t halt_after_reset;
    uint8_t method; /* 0 NDM-only, 1 hartreset, 2 explicit NDM fallback */
} riscv_ndm_reset_t;
PROBER_LAYOUT_ASSERT_SIZE(riscv_ndm_reset_t, 16U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_ndm_reset_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_ndm_reset_t, attempted, 12U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_ndm_reset_t, method);

#if PROBEX_ENABLE_RISCV
#if defined(PROBEX_JTAG_FRAME_DMA) && defined(PROBEX_JTAG_FIXED_WORD_CAPTURE)
/** Check if a fixed word can use a hardware frame counter.
 * @param[in] period_us Interval in microseconds, zero for maximum speed.
 * @return Number of TCKs per frame, zero for the software sampler.
 */
unsigned riscv_debug_fixed_clocks(uint32_t period_us);
#endif
probex_status_t riscv_debug_paced_word_start(uint64_t address, uint32_t period_us,
                                           uint32_t total, uint16_t frame);
probex_status_t riscv_debug_paced_sample_stop(void);
probex_status_t riscv_debug_ndm_assert(riscv_ndm_reset_t *reset, bool halt_after_reset);
#else
static inline probex_status_t riscv_debug_ndm_assert(riscv_ndm_reset_t *reset, bool halt_after_reset)
{
    (void)reset; (void)halt_after_reset; return PROBER_STATUS_UNAVAILABLE;
}
#endif

/* Register-write reset (SoC PPOR and similar): each entry sets the masked bits
 * of one aligned 32-bit target register. The bounded reset transaction owns the
 * access; this function only performs the read-modify-write sequence. */
#define RISCV_SOC_WRITE_MAX 4U
typedef struct riscv_soc_write {
    uint32_t addr;
    uint32_t value;
    uint32_t mask;
} riscv_soc_write_t;
PROBER_LAYOUT_ASSERT_SIZE(riscv_soc_write_t, 12U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_soc_write_t, 4U);

#if PROBEX_ENABLE_RISCV
probex_status_t riscv_debug_soc_write_assert(const riscv_soc_write_t *writes, uint8_t count, riscv_ndm_reset_t *reset);
#else
static inline probex_status_t riscv_debug_soc_write_assert(const riscv_soc_write_t *writes, uint8_t count, riscv_ndm_reset_t *reset)
{
    (void)writes; (void)count; (void)reset; return PROBER_STATUS_UNAVAILABLE;
}
#endif

/* Private-TAP GPCR soft reset (HPM "hpm reset"): the host supplies the numeric
 * IR instructions, GPCR address geometry and control mask; the firmware performs
 * the IR/DR read-modify-write inside the bounded transaction. */
typedef struct riscv_gpcr_reset {
    uint8_t ir_addr;
    uint8_t ir_data;
    uint8_t ir_bits;
    uint8_t address_bits;
    uint16_t address;
    uint16_t reserved;
    uint32_t mask;
} riscv_gpcr_reset_t;
PROBER_LAYOUT_ASSERT_SIZE(riscv_gpcr_reset_t, 12U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_gpcr_reset_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_gpcr_reset_t, address, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_gpcr_reset_t, mask, 8U);

#if PROBEX_ENABLE_RISCV
probex_status_t riscv_debug_gpcr_assert(const riscv_gpcr_reset_t *params, riscv_ndm_reset_t *reset);
/* Releases the control bit, re-synchronises the TAP/DMI and marks the shared
 * state released, so the bounded transaction's discover/cleanup phases run. */
probex_status_t riscv_debug_gpcr_deassert(const riscv_gpcr_reset_t *params, riscv_ndm_reset_t *reset);
/* DM presence after a private reset: authenticated-or-have_reset, because the
 * private reset does not promise DMSTATUS.have_reset (measured on the fixture). */
probex_status_t riscv_debug_gpcr_observe(const riscv_ndm_reset_t *reset, riscv_hart_status_t *hart);
/** Assert hart reset, falling back to NDM when hart reset is unsupported.
 * @param[in,out] reset Transaction state retained until cleanup.
 * @param[in] halt_after_reset Request HALTREQ during reset and release.
 * @return Status of the reset assertion.
 */
probex_status_t riscv_debug_hart_reset_assert(riscv_ndm_reset_t *reset, bool halt_after_reset);
probex_status_t riscv_debug_ndm_deassert(riscv_ndm_reset_t *reset);
/* Call only after the transaction's settle interval; never polls/replays reset. */
probex_status_t riscv_debug_ndm_observe(riscv_ndm_reset_t *reset, riscv_hart_status_t *hart);
probex_status_t riscv_debug_ndm_cleanup(riscv_ndm_reset_t *reset);
#else
static inline probex_status_t riscv_debug_gpcr_assert(const riscv_gpcr_reset_t *params, riscv_ndm_reset_t *reset)
{
    (void)params; (void)reset; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t riscv_debug_gpcr_deassert(const riscv_gpcr_reset_t *params, riscv_ndm_reset_t *reset)
{
    (void)params; (void)reset; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t riscv_debug_gpcr_observe(const riscv_ndm_reset_t *reset, riscv_hart_status_t *hart)
{
    (void)reset; (void)hart; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t riscv_debug_hart_reset_assert(riscv_ndm_reset_t *reset, bool halt_after_reset)
{
    (void)reset; (void)halt_after_reset; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t riscv_debug_ndm_deassert(riscv_ndm_reset_t *reset)
{
    (void)reset; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t riscv_debug_ndm_observe(riscv_ndm_reset_t *reset, riscv_hart_status_t *hart)
{
    (void)reset; (void)hart; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t riscv_debug_ndm_cleanup(riscv_ndm_reset_t *reset)
{
    (void)reset; return PROBER_STATUS_UNAVAILABLE;
}
#endif

typedef struct riscv_trigger_info {
    uint64_t tdata1;
    uint64_t tdata2;
    uint64_t tdata3;
    uint16_t index;
    uint8_t xlen_bytes;
    uint8_t type;
    uint8_t kind;
    uint8_t mode_mask;
    uint8_t access_size;
    uint8_t reserved;
} riscv_trigger_info_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_trigger_info_t, 32U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_trigger_info_t, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_trigger_info_t, index, 24U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_trigger_info_t, reserved);

#if PROBEX_ENABLE_RISCV
void riscv_debug_invalidate(void);
#else
static inline void riscv_debug_invalidate(void) {}
#endif
/** Discover the active debug module and return its capabilities.
 * @param[out] info Destination for the debug module capabilities. Use NULL to refresh discovery without copying the snapshot.
 * @return ProbeX discovery status.
 */
probex_status_t riscv_debug_get_info(riscv_debug_info_t *info);
/** Select @p hart_index for subsequent debug operations and return its state.
 * @param[in] hart_index Debug-module hart selector, not the architectural mhartid value.
 * @param[out] hart_status Optional snapshot of the selected hart after successful selection.
 * @return PROBER_STATUS_OK when selection is confirmed, or a ProbeX selection or recovery error.
 */
probex_status_t riscv_debug_select_hart(uint32_t hart_index, riscv_hart_status_t *hart_status);
/** Reports the hart's status and consumes the DM's reset edge. The sticky
 * `anyhavereset` bit is cleared as it is reported, so a host sees a reset once.
 * Use `peek` where the answer is not being handed to a host.
 * @param[out] hart_status Optional destination for the sampled status, including the reset indication before acknowledgement.
 * @return ProbeX status for both reading the status and acknowledging any reported reset.
 */
probex_status_t riscv_debug_get_hart_status(riscv_hart_status_t *hart_status);
/** Read the hart's status without acknowledging its sticky reset indication.
 * @param[out] hart_status Optional destination for the sampled state.
 * @return ProbeX status for reading DMSTATUS.
 */
probex_status_t riscv_debug_peek_hart_status(riscv_hart_status_t *hart_status);
/** Halt the selected hart and report its resulting state.
 * @param[out] hart_status Optional destination for the hart state observed after the halt.
 * @return PROBER_STATUS_OK once the halt is confirmed, or a ProbeX error status.
 */
probex_status_t riscv_debug_halt(riscv_hart_status_t *hart_status);
/** Resume the selected hart and report its resulting state.
 * @param[out] hart_status Optional destination for the hart state observed after resume.
 * @return ProbeX status for resuming the hart and observing its acknowledgement.
 */
probex_status_t riscv_debug_resume(riscv_hart_status_t *hart_status);
/** Single-step the selected hart, with interrupt handling controlled by @p interrupts_enabled.
 * @param[in] interrupts_enabled Whether the hart can take interrupts while stepping.
 * @param[out] hart_status Optional destination for the hart state when the step returns to debug.
 * @return PROBER_STATUS_OK when the step completes, or a ProbeX execution or recovery error.
 */
probex_status_t riscv_debug_step(bool interrupts_enabled, riscv_hart_status_t *hart_status);
/** Reset the selected hart, optionally requesting a halt on reset.
 * @param[in] halt_after_reset Whether debug should halt the selected hart following reset.
 * @param[out] hart_status Optional destination for the resulting hart state.
 * @return ProbeX status for reset and any requested halt.
 */
probex_status_t riscv_debug_reset_hart(bool halt_after_reset, riscv_hart_status_t *hart_status);

/** Read abstract register @p regno at the requested width in bytes.
 * @param[in] regno Register number in the RISC-V abstract-command namespace.
 * @param[in] width_bytes Transfer width in bytes, typically 4 for RV32 or 8 for RV64.
 * @param[out] value Writable destination for the register contents.
 * @return ProbeX status for the read.
 */
probex_status_t riscv_debug_read_register(uint16_t regno, uint8_t width_bytes, uint64_t *value);
/** Write abstract register @p regno at the requested width in bytes.
 * @param[in] regno Register number in the RISC-V abstract-command namespace.
 * @param[in] width_bytes Transfer width in bytes, typically 4 for RV32 or 8 for RV64.
 * @param[in] value Register payload in the low width_bytes bytes.
 * @return ProbeX status for the write.
 */
probex_status_t riscv_debug_write_register(uint16_t regno, uint8_t width_bytes, uint64_t value);

/** Discover architectural XLEN in bytes for the selected halted hart.
 * @param[out] width_bytes Writable destination for the selected halted hart's architectural register width in bytes.
 * @return PROBER_STATUS_OK if XLEN is known, or a ProbeX discovery error.
 */
probex_status_t riscv_debug_get_hart_xlen(uint8_t *width_bytes);

/** Zero-initialize once per synchronous register batch. Do not reuse across
 * requests or interleave other debug operations. */
typedef struct riscv_debug_register_batch {
    uint32_t generation;
    uint32_t discovery_epoch;
    bool prepared;
    bool read_snapshot;
    bool next_ready;
    uint32_t next_abstractcs;
    probex_status_t pipeline_error;
} riscv_debug_register_batch_t;
#if defined(PROBEX_JTAG_FRAME_DMA) || defined(PROBEX_DM_CAPTURE_PIPELINE)
#define PROBEX_RV32_REGISTER_PIPELINE 1
#define RISCV_DEBUG_SNAPSHOT_REGS 34U /* RV32 GPRs plus DPC and mstatus */
/** Try an ordered RV32 register snapshot on a qualified halted target.
 * @param[in] regs Abstract register numbers in request order.
 * @param[in] count Number of entries.
 * @param[out] values Storage for count values, valid for successful items only.
 * @param[out] errors Storage for count individual statuses.
 * @param[out] handled False on a clean decline before any register command.
 * @return Snapshot status. Only fall back on success with handled false.
 */
probex_status_t riscv_debug_try_gpr_reads(const uint16_t *regs, unsigned count, uint32_t *values,
                                         probex_status_t *errors, bool *handled);
#endif
/** Prepare a read snapshot for the current transport and selected halted hart.
 * @param[in,out] batch Caller-owned batch state. Zero-initialize before starting a new snapshot.
 * @return PROBER_STATUS_OK when the current transport and halted hart are captured for the batch.
 */
probex_status_t riscv_debug_begin_register_reads(riscv_debug_register_batch_t *batch);
/** Verify ownership and halted state after the last read, before returning the snapshot.
 * @param[in] batch Snapshot context from the matching begin. Keep the context until this check completes.
 * @return PROBER_STATUS_OK if the snapshot remains valid. An error means its results should not be published as a coherent snapshot.
 */
probex_status_t riscv_debug_end_register_reads(const riscv_debug_register_batch_t *batch);
/** Read one item from a synchronous register batch.
 * @param[in,out] batch State for the current halted-hart snapshot or synchronous register batch.
 * @param[in] regno Abstract-command register number to read.
 * @param[in] width_bytes Register transfer width in bytes.
 * @param[out] value Destination for the requested register value on success.
 * @param[in] next_regno Eligible abstract register number to prefetch, or a value above UINT16_MAX to suppress prefetch.
 * @return ProbeX status for the current read and any associated pipeline work.
 */
probex_status_t riscv_debug_read_register_batch_item(riscv_debug_register_batch_t *batch, uint16_t regno, uint8_t width_bytes, uint64_t *value, uint32_t next_regno);
/** Write a batch item using the existing batch context.
 * @param[in,out] batch State for this synchronous register batch. Do not interleave unrelated debug operations.
 * @param[in] regno Abstract-command register number to write.
 * @param[in] width_bytes Register transfer width in bytes.
 * @param[in] value Register payload in the low width_bytes bytes.
 * @return ProbeX status for the write.
 */
probex_status_t riscv_debug_write_register_batch_item(riscv_debug_register_batch_t *batch, uint16_t regno, uint8_t width_bytes, uint64_t value);

/** The item after the completed prefix may have performed a bus access. Never replay it. */
#define RISCV_DEBUG_MEMORY_CURRENT_ITEM_MAY_HAVE_TAKEN_EFFECT (1U << 0)
/** The result could not confirm cleanup of the debug state. */
#define RISCV_DEBUG_MEMORY_CLEANUP_UNCERTAIN                  (1U << 1)
#define RISCV_DEBUG_MEMORY_STAGE_NONE                         0U
#define RISCV_DEBUG_MEMORY_STAGE_VALIDATE                     1U
#define RISCV_DEBUG_MEMORY_STAGE_SETUP                        2U
#define RISCV_DEBUG_MEMORY_STAGE_SUBMIT                       3U
#define RISCV_DEBUG_MEMORY_STAGE_COMPLETION                   4U
#define RISCV_DEBUG_MEMORY_STAGE_DATA                         5U
#define RISCV_DEBUG_MEMORY_STAGE_CLEANUP                      6U
/** Proven progress plus the failure stage in an exact SBA operation. */
typedef struct riscv_debug_memory_result {
    uint16_t completed_items; /**< Prefix of completed writes or available read values. */
    uint8_t primary_status;
    uint8_t flags;
    uint8_t stage;
    uint8_t cleanup_status;
} riscv_debug_memory_result_t;
/** Access side-effectful memory through SBA with exact widths and order.
 * No widening, prefetch, replay, or fallback is allowed. A failure at the DATA
 * stage means the bus access completed but the read value was lost.
 * @param[in] address Target byte address.
 * @param[in] access_size Width of each access, in bytes.
 * @param[out] read_data Read destination, or NULL for a write.
 * @param[in] write_data Write source, or NULL for a read.
 * @param[in] length Total number of bytes to transfer.
 * @param[out] result Completed prefix, operation status, and cleanup status.
 * @return PROBER_STATUS_OK if all accesses and cleanup completed. Inspect result on failure before taking any recovery action.
 */
probex_status_t riscv_debug_memory_exact_sba(uint64_t address, uint8_t access_size, uint8_t *read_data, const uint8_t *write_data, size_t length,
                                             riscv_debug_memory_result_t *result);

/** Read repeatable RAM with the debug module's preferred available method.
 * May prefetch, burst and retry. Use riscv_debug_memory_exact_sba for MMIO.
 * @param[in] address Starting target byte address aligned to access_size.
 * @param[in] access_size Requested access width in bytes. Availability depends on the selected debug module.
 * @param[out] data Writable buffer of at least length bytes. Consume a complete result only on success.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status for the selected read method.
 */
probex_status_t riscv_debug_read_memory(uint64_t address, uint8_t access_size, uint8_t *data, size_t length);
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
typedef uint8_t riscv_debug_sba_read_state_t;
enum {
    RISCV_DEBUG_SBA_READ_CLOSED = 0U,
    RISCV_DEBUG_SBA_READ_PREFETCHED,
    RISCV_DEBUG_SBA_READ_PREFETCHED_WITHOUT_ADDRESS_TRIGGER,
};

/** Read one chunk of a sequential memory stream, with optional SBA prefetch.
 * @param[in] address Starting target byte address.
 * @param[in] access_size Width of each access, in bytes.
 * @param[out] data Writable buffer of at least length bytes.
 * @param[in] length Chunk size in bytes.
 * @param[in] more A further chunk starts immediately after this one.
 * @param[in] wrap_address Address of the following chunk when the span
 * repeats, or NULL if this chunk does not wrap.
 * @param[in,out] state Initially RISCV_DEBUG_SBA_READ_CLOSED. A prefetched
 * state owns the next word and must be continued at its address or closed.
 * @return Status of the complete chunk, including its SBA state check.
 */
probex_status_t riscv_debug_read_memory_chunk(uint64_t address, uint8_t access_size, uint8_t *data, size_t length,
                                             bool more, const uint64_t *wrap_address, riscv_debug_sba_read_state_t *state);
/** Close an open read stream before using the debug link for another purpose.
 * @param[in] generation Transport generation that owns the stream.
 * @return Status of the SBA cleanup, or cancellation if the link changed.
 */
probex_status_t riscv_debug_close_sba_stream(uint32_t generation);
#endif
/** Write target memory with the debug module's preferred available method.
 * @param[in] address Starting target byte address aligned to access_size.
 * @param[in] access_size Requested access width in bytes. Availability depends on the selected debug module.
 * @param[in] data Little-endian source buffer containing length bytes.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status for the configured write method. An error may leave a partial write.
 */
probex_status_t riscv_debug_write_memory(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length);
/** Read memory with abstract commands only.
 * @param[in] address Starting target byte address aligned to access_size.
 * @param[in] access_size Width of one abstract memory access in bytes.
 * @param[out] data Writable buffer of at least length bytes. The result is valid on success.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status for the abstract-command read.
 */
probex_status_t riscv_debug_read_memory_abstract(uint64_t address, uint8_t access_size, uint8_t *data, size_t length);
/** Write memory with abstract commands only.
 * @param[in] address Starting target byte address aligned to access_size.
 * @param[in] access_size Width of one abstract memory access in bytes.
 * @param[in] data Little-endian source buffer containing length bytes.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status for the abstract-command write. A failure can leave a partial write.
 */
probex_status_t riscv_debug_write_memory_abstract(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length);
/** Read a contiguous 32-bit RAM span via SBA, allowing prefetch and DMA bursts.
 * The caller must exclude MMIO, fixed-address sampling and side-effectful reads.
 */
probex_status_t riscv_debug_read_ram_sba32(uint64_t address, uint8_t *data, size_t length);
/** Read memory through system bus access.
 * @param[in] address Starting target bus byte address aligned to access_size.
 * @param[in] access_size Width of each SBA access in bytes.
 * @param[out] data Writable buffer of at least length bytes.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status for the SBA read and cleanup.
 */
probex_status_t riscv_debug_read_memory_sba(uint64_t address, uint8_t access_size, uint8_t *data, size_t length);
#ifdef PROBEX_JTAG_FRAME_DMA
/** Transfer one explicit non-exact SBA request using 32-bit words.
 * @param[in] address Target address.
 * @param[out] out Read destination or NULL for writes.
 * @param[in] in Write source or NULL for reads.
 * @param[in] length Byte count.
 * @return Transfer or cleanup status.
 */
probex_status_t riscv_debug_packet_sba32(uint64_t address, uint8_t *out, const uint8_t *in, size_t length);
#endif

/** Write memory through system bus access.
 * @param[in] address Starting target bus byte address aligned to access_size.
 * @param[in] access_size Width of each SBA access in bytes.
 * @param[in] data Little-endian source buffer containing length bytes.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status for the SBA write and cleanup.
 */
probex_status_t riscv_debug_write_memory_sba(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length);
/** Write through SBA with one status check per item. UNAVAILABLE permits fallback only before any store.
 * @param[in] address Starting target bus byte address aligned to access_size.
 * @param[in] access_size Width of each SBA access in bytes.
 * @param[in] data Little-endian source buffer containing length bytes.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @param[out] committed Number of bytes confirmed written, including on failure.
 * @return Status of the first failed access or the final SBA cleanup.
 */
probex_status_t riscv_debug_write_memory_sba_checked(uint64_t address, uint8_t access_size, const uint8_t *data,
                                                    size_t length, size_t *committed);
/** Read SEGGER RTT control data through the RTT memory path.
 * @param[in] address Target byte address of the RTT metadata.
 * @param[out] data Writable buffer of at least length bytes.
 * @param[in] length Number of metadata bytes to read.
 * @return ProbeX status for the metadata read.
 */
probex_status_t riscv_debug_read_rtt_metadata(uint64_t address, uint8_t *data, size_t length);
/** Reserve the RTT chain for consecutive operations. Finish every successful begin.
 * @return true if the chain was reserved and requires a matching finish.
 */
bool riscv_debug_rtt_chain_begin(void);
/** Finish the RTT chain using the operation status and release its retained state.
 * @param[in] status Result of the operation that used the chain, passed through to cleanup.
 * @return Final chain status including cleanup.
 */
probex_status_t riscv_debug_rtt_chain_finish(probex_status_t status);
/** Write RTT data through the open chain.
 * @param[in] address Starting byte address of the RTT write in target memory.
 * @param[in] data Source buffer containing length bytes.
 * @param[in] length Number of bytes to write.
 * @return ProbeX status for the write within the retained scope.
 */
probex_status_t riscv_debug_rtt_chain_write(uint64_t address, const uint8_t *data, size_t length);
/** Publish a four-byte RTT ring offset.
 * @param[in] address Target byte address of the 32-bit RTT ring offset.
 * @param[in] data Four-byte little-endian offset to publish.
 * @return ProbeX status for storing the offset and checking completion.
 */
probex_status_t riscv_debug_write_rtt_offset(uint64_t address, const uint8_t data[4]);
/** Validate the SBA window and write a fragment, retaining autoincrement when supported.
 * @param[in] address Starting target address for this fragment.
 * @param[in] access_size Access width in bytes.
 * @param[in] data Source bytes for this fragment.
 * @param[in] length Length of the fragment in bytes.
 * @param[out] committed Confirmed prefix in bytes.
 * @param[in] remaining Byte count from this fragment through the end of the write window.
 * @param[in,out] continuing Whether the same SBA write is armed. Initialize to false for the first fragment.
 * @return Status of the fragment and required cleanup.
 */
probex_status_t riscv_debug_write_memory_stream_chunk(uint64_t address, uint8_t access_size, const uint8_t *data,
                                                      size_t length, size_t *committed, uint64_t remaining,
                                                      bool *continuing);
/** Maximum number of disjoint PC ranges with a verified frame layout. */
#define RISCV_STOP_MAX_RANGES 64U
/** Maximum saved s0/ra pairs fetched in a single stop transaction. */
#define RISCV_STOP_MAX_PAIRS 8U
/** Half-open executable address interval with CFA=s0, s0 at -8 and ra at -4. */
typedef struct {
    uint32_t start; /**< Inclusive instruction address. */
    uint32_t end;   /**< Exclusive instruction address. */
} riscv_stop_range_t;

/** Original RV32 registers and a bounded prefix of the verified frame chain. */
typedef struct {
    uint32_t regs[8]; /**< DPC, sp, ra, s0, a0, a1, DCSR and mstatus. */
    uint8_t count;   /**< Number of complete pairs. */
    uint8_t pairs[8U * RISCV_STOP_MAX_PAIRS]; /**< Little-endian saved s0 and ra. */
} riscv_stop_snapshot_t;

/** Bounded observation. A missing snapshot never implies a halt request. */
typedef struct {
    uint8_t limit;             /**< Maximum status reads, 1..64. */
    uint8_t polls;             /**< Completed observations. */
    riscv_hart_status_t hart;  /**< Final observation, without acknowledging reset. */
    bool captured;            /**< True only for a complete, verified result. */
    probex_status_t capture;   /**< Capture status, valid only on a stable halt. */
} riscv_stop_wait_t;

/** Maximum number of disjoint RAM regions in one DM transaction. */
#define RISCV_DEBUG_READV_MAX_SPANS 32U
/** One bounded RV32 CPU-addressed RAM region. */
typedef struct {
    uint32_t address; /**< Word-aligned CPU byte address. */
    uint8_t words; /**< Number of words, 1..64. */
} riscv_debug_read_span_t;

/** One explicit RV32 dereference path. Only the final scalar can differ from a pointer. */
typedef struct {
    uint16_t source;     /**< Offset into the root result, or UINT16_MAX for a literal. */
    uint8_t depth;       /**< One to three loads. */
    uint8_t width;       /**< Final scalar width in bytes. */
    uint32_t literal;    /**< Initial pointer when source is UINT16_MAX. */
    uint32_t offsets[3]; /**< Byte offsets from each pointer, in order. */
} riscv_walk_path_t;

/** Bounded indirect CPU RAM reads in one halted-hart transaction. */
typedef struct {
    uint16_t budget;              /**< Total aligned indirect bytes allowed, at most 1024. */
    uint8_t range_count;          /**< Number of allowed intervals. */
    uint8_t path_count;           /**< Number of paths. */
    uint32_t start[4];            /**< First allowed CPU address per interval. */
    uint32_t length[4];           /**< Byte count, 1..65536 per interval. */
    riscv_walk_path_t paths[64];  /**< Explicit paths in request order. */
} riscv_debug_walk_t;

/** A host-resolved walk guarded by the complete RV32 register and CFI prefix. */
typedef struct {
    riscv_stop_snapshot_t expected; /**< Only the shape is reused. Read all values again. */
    riscv_debug_walk_t walk; /**< Bounded indirect paths. */
    uint32_t gprs; /**< Additional live input registers. */
    uint8_t count; /**< Number of direct spans. */
    riscv_debug_read_span_t spans[RISCV_DEBUG_READV_MAX_SPANS]; /**< Direct RAM reads. */
    uint8_t *out; /**< Caller-provided result buffer. */
    size_t capacity; /**< Available result bytes. */
    size_t written; /**< Zero if the fresh snapshot differs. */
} riscv_stop_walk_t;

/** Capture a halted RV32 hart without resuming or guessing an unknown frame layout.
 * @param[in] ranges Sorted, nonoverlapping CFI intervals supplied by the host.
 * @param[in] count Number of intervals.
 * @param[in] depth Maximum pairs to fetch, zero for registers only.
 * @param[in,out] wait Optional poll budget and receipt. NULL requires a previously halted hart.
 * @param[out] result Valid only after a verified halt and successful capture.
 * @param[in,out] follow Optional guarded walk, executed before scratch restoration.
 * @return Capture, cleanup or final halt verification status.
 */
probex_status_t riscv_debug_stop_snapshot(const riscv_stop_range_t *ranges, unsigned count, unsigned depth,
                                         riscv_stop_snapshot_t *result, riscv_stop_wait_t *wait,
                                         riscv_stop_walk_t *follow);

/** Read selected GPRs followed by ordered RAM spans on the halted RV32 hart.
 * @param[in] gprs Bit mask of GPRs to capture before executing the load program.
 * @param[in] spans Validated RAM regions, total at most 1024 bytes.
 * @param[in] count Number of root regions, 0..32 (zero requires a walk).
 * @param[in] walk Optional bounded paths to execute after capturing the roots.
 * @param[out] out Little-endian GPRs, RAM, and optional indirect read records.
 * @param[in] capacity Available output bytes.
 * @param[out] written Bytes published after successful cleanup.
 * @return Operation or cleanup status. Ignore all output on failure.
 */
probex_status_t riscv_debug_readv(uint32_t gprs, const riscv_debug_read_span_t *spans, uint8_t count,
                                  const riscv_debug_walk_t *walk, uint8_t *out, size_t capacity, size_t *written);
/** Read through Program Buffer using the selected halted hart.
 * @param[in] address Starting target byte address aligned to access_size.
 * @param[in] access_size Width of one requested access in bytes.
 * @param[out] data Writable buffer of at least length bytes.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status for executing Program Buffer and restoring the hart's scratch state.
 */
probex_status_t riscv_debug_read_memory_progbuf(uint64_t address, uint8_t access_size, uint8_t *data, size_t length);
/** Write through Program Buffer using the selected halted hart.
 * @param[in] address Starting target byte address aligned to access_size.
 * @param[in] access_size Width of one requested access in bytes.
 * @param[in] data Little-endian source buffer containing length bytes.
 * @param[in] length Nonzero byte count, a multiple of access_size.
 * @return ProbeX status including scratch cleanup. A failed operation can have written part of the range.
 */
probex_status_t riscv_debug_write_memory_progbuf(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length);

/** Get the configured Program Buffer stream idle baseline.
 * @return Idle clocks before applying transport-specific requirements.
 */
uint8_t riscv_debug_progbuf_stream_idle_cycles(void);
/** Get the effective Program Buffer trigger delay.
 * @return Delay in microseconds for the current transport and clock.
 */
uint8_t riscv_debug_progbuf_trigger_delay_us(void);
/** Capture one fixed SBA address as fast as the DMI path allows.
 * Each packed record is timestamp_mcycle:u64 followed by access_size value
 * bytes. Timestamps are taken when the corresponding SBDATA0 response is
 * completed by the probe. The operation is not replayed after BUSY because
 * doing so would fabricate a different sampling timeline.
 * @param[in] address Fixed target byte address aligned to access_size.
 * @param[in] access_size Width of the sampled value in bytes.
 * @param[out] records Buffer of sample_count times (8 + access_size) bytes. Each record begins with a little-endian 64-bit probe cycle timestamp.
 * @param[in] sample_count Number of samples requested.
 * @return ProbeX status. A BUSY result is not replayed because the original sampling times would be lost.
 */
probex_status_t riscv_debug_sample_memory_sba(uint64_t address, uint8_t access_size, uint8_t *records, uint16_t sample_count);

/** One byte range of a multi-range sample set. */
typedef struct riscv_debug_sample_region {
    uint64_t address;
    uint32_t length;
    uint8_t access_size; /* Used when the capture width is 0xFF (mixed). */
    uint8_t reserved[3];
} riscv_debug_sample_region_t;

#if PROBEX_ENABLE_RISCV
/** Start timer-paced SBA sampling of @p regions in the given order.
 * @param[in] regions Region descriptors. The sampler builds its own plan before returning.
 * @param[in] region_count Number of ranges per sample.
 * @param[in] record_size Total bytes per record, including the eight-byte timestamp.
 * @param[in] period_us Sample period in microseconds.
 * @param[in] total Number of samples requested.
 * @param[in,out] frame Requested frame length in records, adjusted to fit the board buffers.
 * @see probex_paced_stream_t
 * @return PROBER_STATUS_OK if the board started capture, or a ProbeX setup error.
 */
probex_status_t riscv_debug_paced_set_start(const riscv_debug_sample_region_t *regions, uint8_t region_count,
                                            uint32_t record_size, uint32_t period_us, uint32_t total,
                                            uint16_t *frame);
#endif

PROBER_LAYOUT_ASSERT_SIZE(riscv_debug_sample_region_t, 16U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_debug_sample_region_t, 8U);

/** Capture several ranges repeatedly through one DMI pipeline.
 *
 * Each record starts with a little-endian 64-bit cycle timestamp taken when
 * issuing the set. Values follow in the input region order. The pipeline reads
 * only the requested bytes and requires 32-bit target addresses.
 * @param[in] regions Array of region_count target ranges, in record order.
 * @param[in] region_count Number of ranges, from one through RISCV_DEBUG_SAMPLE_REGION_MAX.
 * @param[in] access_size Common width of 1, 2 or 4 bytes. Use 0xFF to select each region's width explicitly.
 * @param[out] records Buffer of at least the input sample_count times record_bytes bytes.
 * @param[in] record_bytes Record stride in bytes, at least eight plus the sum of region lengths.
 * @param[in,out] sample_count Requested number of records. On an early yield it is reduced to the produced count.
 * @param[in] period_cycles Period between sets in probe CPU cycles, or zero for back-to-back capture.
 * @param[in,out] next_due_cycle Optional retained deadline for the foreground path. Initialize to zero for the first frame.
 * @param[in,out] late Optional sticky lateness flag. Initialize to false for a new frame.
 * @param[in] yield_requested Foreground yield callback. Required when a nonzero period may use the foreground path.
 * @param[in] buffered_paced Request the board's buffered paced path when eligible.
 * @return ProbeX capture status. Use the record count only for a successful capture.
 */
probex_status_t riscv_debug_sample_regions_sba(const riscv_debug_sample_region_t *regions, uint8_t region_count, uint8_t access_size, uint8_t *records,
                                               uint32_t record_bytes, uint16_t *sample_count, uint64_t period_cycles, uint64_t *next_due_cycle, bool *late,
                                               bool (*yield_requested)(void), bool buffered_paced);

typedef struct riscv_debug_memory_block_plan {
    uint64_t transfer_address;
    uint32_t transfer_length;
    uint16_t data_offset;
    uint8_t access_size;
    uint8_t reserved;
} riscv_debug_memory_block_plan_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_debug_memory_block_plan_t, 16U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_debug_memory_block_plan_t, 8U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_debug_memory_block_plan_t, transfer_address, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_debug_memory_block_plan_t, data_offset, 12U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_debug_memory_block_plan_t, reserved);

probex_status_t riscv_debug_plan_memory_block(uint64_t address, uint32_t length, bool aligned_envelope, riscv_debug_memory_block_plan_t *plan);

/* Capture a planned byte range repeatedly. Exact plans use narrow edges;
 * aligned-envelope plans use one fixed naturally aligned SBA width. */
probex_status_t riscv_debug_sample_memory_block_sba(const riscv_debug_memory_block_plan_t *plan, uint8_t *records, uint16_t sample_count);

probex_status_t riscv_debug_enumerate_triggers(uint8_t xlen_bytes, uint16_t *trigger_count, uint16_t *type_mask);
probex_status_t riscv_debug_get_trigger(uint16_t index, uint8_t xlen_bytes, riscv_trigger_info_t *info);
/** Verify the selected, halted hart is RV32 without executing target code.
 * @return ProbeX status for the register-width check.
 */
probex_status_t riscv_debug_confirm_rv32_for_trigger_read(void);
/** Owner of a short synchronous trigger transaction.
 * Initialize `generation` and `hart` from the request and zero the other fields.
 */
typedef struct riscv_debug_trigger_owner {
    uint32_t generation;
    uint32_t hart;
    uint32_t discovery_epoch;
    bool confirmed;
} riscv_debug_trigger_owner_t;
/** Verify the actual DM hart selection and a halt without a latched reset.
 * @param[in,out] owner Transaction identity. The first successful check also binds the DM discovery epoch.
 * @param[out] observed Hardware status for that hart, or NULL when the caller only needs validation.
 * @return ProbeX status for the halt and ownership check.
 */
probex_status_t riscv_debug_check_trigger_owner(riscv_debug_trigger_owner_t *owner, riscv_hart_status_t *observed);
/** Write a trigger control CSR while the transaction still owns the halted hart.
 * @param[in,out] owner Previously confirmed transaction identity.
 * @param[in] regno TSELECT or TDATA1.
 * @param[in] value New 32-bit register value. The caller verifies its WARL readback.
 * @return ProbeX status for the owner check and the register write.
 */
probex_status_t riscv_debug_write_trigger_csr(riscv_debug_trigger_owner_t *owner, uint16_t regno, uint32_t value);
/** Single-step the confirmed trigger owner with the DCSR captured at the stop.
 * @param[in,out] owner Previously confirmed RV32 trigger transaction identity.
 * @param[in] dcsr DCSR from the current halt, before modifying the trigger.
 * @param[out] resume_requested True once the resume request may have reached the target.
 * @param[out] observed Status after the step when available.
 * @return ProbeX status for the step and DCSR restoration.
 */
probex_status_t riscv_debug_step_trigger_owner(riscv_debug_trigger_owner_t *owner, uint32_t dcsr,
                                              bool *resume_requested, riscv_hart_status_t *observed);
/** Restore and verify a saved selector while its original hart is still stopped.
 * @param[in] before Hart identity and state at the original halt.
 * @param[in] width Register width in bytes.
 * @param[in] saved Original selector value.
 * @return ProbeX status for restoration and readback.
 */
probex_status_t riscv_debug_restore_trigger_select(const riscv_hart_status_t *before, uint8_t width, uint64_t saved);
probex_status_t riscv_debug_configure_trigger(uint16_t index, uint8_t xlen_bytes, uint8_t kind, uint8_t mode_mask, uint8_t access_size, uint64_t address,
                                              riscv_trigger_info_t *actual);
probex_status_t riscv_debug_configure_trigger_match(uint16_t index, uint8_t xlen_bytes, uint8_t kind, uint8_t mode_mask, uint8_t access_size, uint64_t compare,
                                                    uint8_t match, bool select_data, bool chain, bool after, riscv_trigger_info_t *actual);
probex_status_t riscv_debug_clear_trigger(uint16_t index, uint8_t xlen_bytes);

probex_status_t riscv_debug_validate_memory_sba(uint64_t address, uint8_t access_size, size_t length);
/* Fixed-address reads without restarting via another SBA path; the issue
 * cycle is taken after SBA setup. */
probex_status_t riscv_debug_read_memory_sba_timed(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, uint64_t *issue_cycle);
typedef struct {
    uint8_t access_size;
    bool active;
} riscv_debug_sampling_session_t;
probex_status_t riscv_debug_sampling_session_begin(riscv_debug_sampling_session_t *session, uint8_t access_size);
probex_status_t riscv_debug_sampling_session_read(riscv_debug_sampling_session_t *session, const riscv_debug_sample_region_t *regions, uint8_t region_count,
                                                  uint8_t *record, uint32_t record_bytes);
probex_status_t riscv_debug_sampling_session_end(riscv_debug_sampling_session_t *session);


#endif
/** @} */
