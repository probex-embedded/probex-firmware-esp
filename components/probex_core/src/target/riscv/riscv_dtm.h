/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file riscv_dtm.h @brief RISC-V DTM discovery, DMI transactions, and packed streams. */
/** @addtogroup probex_transport
 * @{ */
#ifndef RISCV_DTM_H
#define RISCV_DTM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "probex_layout.h"
#include "probex_protocol.h"
#include "debug_transport_stream.h"

#define RISCV_DTM_DMI_RESPONSE_SUCCESS  0U
#define RISCV_DTM_DMI_RESPONSE_RESERVED 1U
#define RISCV_DTM_DMI_RESPONSE_FAILED   2U
#define RISCV_DTM_DMI_RESPONSE_BUSY     3U
#define RISCV_DTM_DMI_RESPONSE_INVALID  0xFFU

#define RISCV_DTM_BUSY_RETRY_LIMIT 32U

#define RISCV_DTM_DMI_OPERATION_READ  1U
#define RISCV_DTM_DMI_OPERATION_WRITE 2U

typedef struct riscv_dtm_dmi_pipeline {
    uint32_t pending_address;
    bool active;
    bool pending;
    uint8_t pending_operation;
    uint8_t additional_idle_cycles;
    debug_transport_dmi_stream_t stream;
} riscv_dtm_dmi_pipeline_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_dtm_dmi_pipeline_t, 8U + sizeof(debug_transport_dmi_stream_t));
PROBER_LAYOUT_ASSERT_ALIGN(riscv_dtm_dmi_pipeline_t, _Alignof(debug_transport_dmi_stream_t));
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_dmi_pipeline_t, pending_address, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_dmi_pipeline_t, active, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_dmi_pipeline_t, additional_idle_cycles, 7U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_dmi_pipeline_t, stream, 8U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_dtm_dmi_pipeline_t, stream);

typedef struct riscv_dtm_dmi_result {
    uint32_t address;
    uint32_t data;
    bool valid;
    uint8_t operation;
    uint8_t response;
    uint8_t reserved;
} riscv_dtm_dmi_result_t;

typedef struct riscv_dtm_dmi_job_request {
    uint32_t address;
    uint32_t data;
    uint8_t operation;
    uint8_t reserved[3];
} riscv_dtm_dmi_job_request_t;

typedef struct riscv_dtm_dmi_job_result {
    uint32_t data;
    uint8_t response;
    uint8_t reserved[3];
} riscv_dtm_dmi_job_result_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_dtm_dmi_result_t, 12U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_dtm_dmi_result_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_dmi_result_t, address, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_dmi_result_t, valid, 8U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_dtm_dmi_result_t, reserved);

typedef struct riscv_dtm_info {
    uint32_t transport_generation;
    uint32_t idcode;
    uint32_t dtmcs;
    uint32_t busy_response_count;
    bool discovered;
    uint8_t version;
    uint8_t abits;
    uint8_t idle;
    uint8_t dmistat;
    uint8_t adaptive_extra_idle;
    uint8_t busy_retry_limit;
    uint8_t last_dmi_response;
} riscv_dtm_info_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_dtm_info_t, 24U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_dtm_info_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_info_t, transport_generation, 0U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_info_t, busy_response_count, 12U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_dtm_info_t, discovered, 16U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_dtm_info_t, last_dmi_response);

#if PROBEX_ENABLE_RISCV
#define RISCV_JTAG_MAX_CHAIN_TAPS 16U
#define RISCV_JTAG_MAX_CHAIN_IR_BITS 64U

typedef struct {
    uint32_t id[RISCV_JTAG_MAX_CHAIN_TAPS]; /* Zero for reset BYPASS. */
    uint8_t ir[RISCV_JTAG_MAX_CHAIN_TAPS];  /* Zero if boundaries are ambiguous. */
} riscv_jtag_taps_t;

typedef struct {
    riscv_jtag_taps_t taps;
    uint64_t capture;
    uint16_t dtm_mask; /* Bit i means TAP i passed the DTM probes. */
    uint8_t tap_count;
    uint8_t ir_bits;
} riscv_jtag_chain_t;

/** Inspect all TAPs without selecting one. Optional lengths apply only to
 * this scan. Ambiguous IR boundaries still yield the IDs and Capture-IR. */
probex_status_t riscv_dtm_query_jtag_chain(riscv_jtag_chain_t *chain, const uint8_t *ir_lengths, uint8_t count);
/** Invalidate discovery and cached DMI state for the current link. */
void riscv_dtm_invalidate(void);
/** Select a four-wire JTAG chain for this transport generation. TAPs are
 * ordered from TDO to TDI. Use (0xff, NULL, 0) to restore auto-detection. */
probex_status_t riscv_dtm_set_jtag_chain(uint8_t active, const uint8_t *ir_lengths, uint8_t count);
/** True only after discovery has confirmed a single TAP. */
bool riscv_dtm_single_tap(void);
/** Check whether discovery recognized the GD32VF103 DTM and companion TAP.
 * @return True when both TAPs were recognized.
 */
bool riscv_dtm_gd32vf103_chain(void);
/** Prefer packed DMI scans within a synchronous scope when the current backend supports them.
 * @param[in] enabled Whether to try binding the packed DMI backend for the scope.
 */
void riscv_dtm_packed_scope_begin(bool enabled);
/** End a packed DMI scope before the caller releases ownership. */
void riscv_dtm_packed_scope_end(void);
/** Whether an active scope has a bound packed backend.
 * @return true if packed DMI operations are active.
 */
bool riscv_dtm_packed_scope_active(void);
/** Use packed overlap when the scope is bound, with scalar DMI on other
 * transports. previous is non-NULL for a first read, NULL for a write.
 * @param[in] first DMI register for the first operation.
 * @param[in] write_data First payload if previous is NULL. Unused for a first read.
 * @param[out] previous First read destination. NULL selects a first write.
 * @param[in] next DMI register to read after the first operation.
 * @param[out] result Destination for the second read.
 * @return ProbeX status for the combined operation. A failed write-read pair may already have written the first register.
 */
probex_status_t riscv_dtm_dmi_read_after(uint32_t first, uint32_t write_data, uint32_t *previous,
                                        uint32_t next, uint32_t *result);


uint32_t riscv_dtm_activity_epoch(void);
/** Check cached DTM context against the live transport without driving the wire.
 * @param[in] transport_generation Saved transport generation to compare with live and cached state.
 * @return true if the current transport and DTM discovery still match.
 */
bool riscv_dtm_context_matches(uint32_t transport_generation);
/** Get the DTM capabilities and current DMI status counters.
 * @param[out] info Destination for discovered capabilities and counters. May be NULL to request discovery only.
 * @return ProbeX discovery status.
 */
probex_status_t riscv_dtm_get_info(riscv_dtm_info_t *info);
/** Reset the DMI state and return the DTMCS register afterward.
 * @param[out] dtmcs Optional DTMCS readback after resetting the pipeline.
 * @return ProbeX status for DMI reset and any readback.
 */
probex_status_t riscv_dtm_dmi_reset(uint32_t *dtmcs);
/** Reset the transport and invalidate the cached target discovery.
 * @return ProbeX status for chain discovery, the reset write and TAP reset.
 */
probex_status_t riscv_dtm_hard_reset(void);
/** Re-read the reset IDCODE and check the active JTAG chain. Changes to
 * the selected TAP, IDCODEs or IR lengths invalidate discovery.
 * Test-Logic-Reset discards any in-flight DMI transaction, so only call this
 * between operations.
 * @param[out] scanned_idcode Optional DTM IDCODE, or the first 32 reset
 * bits if the scan completed but the DTM could not be identified.
 * @return PROBER_STATUS_OK if the scanned IDCODE passed validation, or a ProbeX error status.
 */
probex_status_t riscv_dtm_verify_target_presence(uint32_t *scanned_idcode);
/** Request an additional Run-Test/Idle interval for a bounded benchmark or
 * transport operation. The DMI implementation always enforces DTMCS.idle;
 * this value can only increase the interval and is cleared on DMI reset.
 * @param[in] total_idle_cycles Requested total idle clocks, bounded below by DTMCS.idle. Zero clears the override.
 */
void riscv_dtm_set_idle_override(uint8_t total_idle_cycles);
uint8_t riscv_dtm_idle_override(void);
typedef enum riscv_dtm_progbuf_idle_phase {
    RISCV_DTM_PROGBUF_IDLE_DEFAULT,
    RISCV_DTM_PROGBUF_IDLE_SETUP,
    RISCV_DTM_PROGBUF_IDLE_FINISH,
    RISCV_DTM_PROGBUF_IDLE_READ_TAIL,
} riscv_dtm_progbuf_idle_phase_t;

/** Keep the qualified intervals across nested DMI overrides. Restore the
 * default before leaving the synchronous setup or finish operation.
 * @param[in] phase Synchronous Program Buffer phase that determines the qualified idle interval.
 */
void riscv_dtm_set_progbuf_idle_phase(riscv_dtm_progbuf_idle_phase_t phase);
/** Read a 32-bit DMI register and report the DMI response code.
 * @param[in] address DMI register index, limited by the discovered abits.
 * @param[out] data Writable 32-bit destination, valid on success.
 * @param[out] dmi_response Wire response status when requested. May be NULL.
 * @return ProbeX status for the transaction.
 */
probex_status_t riscv_dtm_dmi_read(uint32_t address, uint32_t *data, uint8_t *dmi_response);
/** Write a 32-bit DMI register and report the DMI response code.
 * @param[in] address DMI register index, limited by the discovered abits.
 * @param[in] data 32-bit register payload.
 * @param[out] dmi_response Wire response status when requested. May be NULL.
 * @return ProbeX status for the transaction.
 */
probex_status_t riscv_dtm_dmi_write(uint32_t address, uint32_t data, uint8_t *dmi_response);
/** Execute a bounded sequence of DMI frames as one batch.
 * @param[in] requests Request array in execution order.
 * @param[in] count Number of requests, 1 to 4.
 * @param[out] results Response array with count entries.
 * @return ProbeX status. The complete sequence is submitted once to the backend.
 */
probex_status_t riscv_dtm_dmi_job(const riscv_dtm_dmi_job_request_t *requests,
                                  unsigned count, riscv_dtm_dmi_job_result_t *results);
probex_status_t riscv_dtm_direct_data0_stream(uint8_t *read_data, const uint8_t *write_data, size_t words, bool batch,
                                            uint32_t busy_mask, uint32_t error_mask, unsigned poll_limit,
                                            uint32_t *abstractcs);
/** Transfer pairs through a verified halted-hart DATA1 SRAM program.
 * @param[out] read_data Destination or NULL for writes.
 * @param[in] write_data Source or NULL for reads.
 * @param[in] groups Number of complete 8-byte pairs.
 * @param[in] allow_burst Allow up to four pairs between status checks.
 * @param[in] busy_mask ABSTRACTCS busy bit.
 * @param[in] error_mask ABSTRACTCS cmderr mask.
 * @param[in] poll_limit Maximum polls per checkpoint.
 * @param[out] abstractcs Last abstract status.
 * @return First transport error or OK with status for the caller to check.
 */
probex_status_t riscv_dtm_rvswd_data1_stream(uint8_t *read_data, const uint8_t *write_data, size_t groups, bool allow_burst,
                                            uint32_t busy_mask, uint32_t error_mask, unsigned poll_limit,
                                            uint32_t *abstractcs);
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
/** Read the DM control/status pair, or access DATA/PROGBUF on a halted hart with AUTOEXEC off.
 * @param[in] base DMCONTROL, DATA0 or PROGBUF0.
 * @param[out] dst Read destination or NULL.
 * @param[in] src Write source or NULL.
 * @param[in] words Two, or three/six for PROGBUF.
 * @return First wire failure or OK after every checked STOP.
 */
probex_status_t riscv_dtm_rvswd_window(unsigned base, uint32_t *dst, const uint32_t *src, unsigned words);
#endif

/* Low-overhead four-DATA DMI streams for DTM v1 with abits=7. The data buffer
 * contains packed little-endian 32-bit words. These helpers select DMI once,
 * issue one pipelined request per word, and terminate with one NOP scan.
 * poll_each_group checks ABSTRACTCS after every DATA0-DATA3 group. When false,
 * DATA groups remain consecutive and ABSTRACTCS is checked only after the
 * final group; that mode requires separately qualified target timing because
 * a clean final status does not prove that intermediate read data was fresh.
 * Unsupported DTM profiles return PROBER_STATUS_UNAVAILABLE so callers can
 * retain the generic explicit-pipeline path. Any BUSY response resets the DMI
 * pipeline and returns PROBER_STATUS_BUSY; callers must restart the complete
 * batch after the DMI status has been recovered. */
probex_status_t riscv_dtm_dmi_stream_write_data4_polled(uint32_t data_address, const uint8_t *data, size_t group_count, uint32_t poll_address,
                                                        uint32_t busy_mask, uint32_t error_mask, uint32_t poll_limit, bool poll_each_group,
                                                        uint8_t trigger_delay_us, uint32_t *poll_count);

probex_status_t riscv_dtm_dmi_write_data_window(uint32_t data_address, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3);

probex_status_t riscv_dtm_dmi_stream_read_data4_polled(uint32_t data_address, uint8_t *data, size_t group_count, uint32_t poll_address, uint32_t busy_mask,
                                                       uint32_t error_mask, uint32_t poll_limit, bool poll_each_group, uint8_t trigger_delay_us,
                                                       bool scalar_tail, uint32_t *poll_count);

probex_status_t riscv_dtm_dmi_read_data_window(uint32_t data_base, uint32_t *r0, uint32_t *r1, uint32_t *r2, uint32_t *r3);

probex_status_t riscv_dtm_dmi_stream_write32(uint32_t address, const uint8_t *data, size_t word_count);
#ifdef PROBEX_JTAG_FRAME_DMA
/** Minimum packed SBA store count for frame DMA with a trailing SBCS exchange. */
#define RISCV_DTM_SBA_PACKET_DMA_WORDS 12U
#endif
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
/** Run a fixed DMI control exchange with an optional write and readback.
 * @param[in] address Debug Module register address.
 * @param[in] write Whether to write before reading back.
 * @param[in] data Value to write when requested.
 * @param[out] read Optional output for the read or readback.
 * @return Status, or UNAVAILABLE before any I/O if this is not a suitable link.
 */
probex_status_t riscv_dtm_sba_control(uint32_t address, bool write, uint32_t data, uint32_t *read);
#endif
/** Stream writes and report the exact prefix whose DMI write responses were
 * SUCCESS. On BUSY, the request shifted while BUSY was captured was ignored
 * by the sticky DMI state and is not included in accepted_words.
 * @param[in] address Fixed DMI register index written by every request.
 * @param[in] data Little-endian input buffer containing four bytes per word.
 * @param[in] word_count Number of 32-bit writes requested.
 * @param[out] accepted_words Number of writes confirmed by DMI success responses.
 * @param[out] trailing_sbcs Optional SBA status. Untouched if the fast path did not read it.
 * @return ProbeX status for the stream. A confirmed prefix remains valid if a later request fails.
 */
probex_status_t riscv_dtm_dmi_stream_write32_progress(uint32_t address, const uint8_t *data, size_t word_count,
                                                      size_t *accepted_words, uint32_t *trailing_sbcs);
void riscv_dtm_rtt_sba_tail(bool enabled);
/* An accelerated SBA stream may return a checked SBCS value with its final data
 * response. Leave trailing_sbcs untouched when the query was not submitted.
 * Set repeatable_ram only for an incrementing 32-bit RAM read via SBDATA0. */
probex_status_t riscv_dtm_dmi_stream_read32(uint32_t address, uint8_t *data, size_t word_count, uint32_t *trailing_sbcs, bool repeatable_ram);
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
/** Read SBDATA0 after the previous chunk verified the ready SBA state.
 * @param[out] data Little-endian destination with four bytes per word.
 * @param[in] word_count Number of words to read.
 * @param[out] trailing_sbcs Optional status output for backends that query it.
 * @return Status of the DMI read stream.
 */
probex_status_t riscv_dtm_dmi_continue_sba_read32(uint8_t *data, size_t word_count, uint32_t *trailing_sbcs);
#endif

/* Fixed-address DATA0 streams with completion polling. Each DATA0 access is
 * followed by pipelined reads of poll_address until busy_mask clears. The
 * caller-selected idle override is subject to the DTMCS minimum and the same
 * fixed transport guard as other DMI scans. Completion is determined by the
 * specification-defined status polling without paying for scalar DMI
 * transactions. */
/* Polled fixed-address streams interleave each active data request with
 * bounded reads of poll_address. The read variant optionally returns the last
 * decoded poll register value, including the value whose error_mask caused an
 * IO_FAULT, so the caller can preserve architecture-specific error mapping. */
probex_status_t riscv_dtm_dmi_stream_write32_polled(uint32_t address, const uint8_t *data, size_t word_count, uint32_t poll_address, uint32_t busy_mask,
                                                    uint32_t error_mask, uint32_t poll_limit, uint32_t *poll_count);
probex_status_t riscv_dtm_dmi_stream_read32_polled(uint32_t address, uint8_t *data, size_t word_count, uint32_t poll_address, uint32_t busy_mask,
                                                   uint32_t error_mask, uint32_t poll_limit, uint32_t *poll_count, uint32_t *final_poll_value);

/* Explicit pipelining for retry-safe batches. Each submit launches one DMI
 * request and returns the response to the preceding request. A BUSY response
 * resets and closes the pipeline; callers must retry the whole deterministic
 * batch through a safe path. */
probex_status_t riscv_dtm_dmi_pipeline_begin(riscv_dtm_dmi_pipeline_t *pipeline);
probex_status_t riscv_dtm_dmi_pipeline_read(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, riscv_dtm_dmi_result_t *completed);
probex_status_t riscv_dtm_dmi_pipeline_write(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, uint32_t data, riscv_dtm_dmi_result_t *completed);

probex_status_t riscv_dtm_dmi_pipeline_sample_batch(riscv_dtm_dmi_pipeline_t *pipeline,
    const debug_dmi_sample_region_t *regions, uint8_t region_count, uint16_t words, uint8_t width,
    uint8_t *records, uint32_t stride, uint16_t count, uint32_t period_cycles, bool *late);
probex_status_t riscv_dtm_dmi_pipeline_finish(riscv_dtm_dmi_pipeline_t *pipeline, riscv_dtm_dmi_result_t *completed);
void riscv_dtm_dmi_pipeline_abort(riscv_dtm_dmi_pipeline_t *pipeline);
#else
static inline void riscv_dtm_invalidate(void) {}
#endif
/** @} */

#endif
