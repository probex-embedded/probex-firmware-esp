/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file arm_dap.h @brief Arm Debug Access Port register, memory, and sampling operations. */
/** @addtogroup probex_target
 * @{ */
#ifndef PROBER_ARM_DAP_H
#define PROBER_ARM_DAP_H

#include "probex_features.h"
#include "probex_protocol.h"

#define ARM_DAP_MEMORY_MAX_WORDS ((PROBER_MAX_WIRE_PAYLOAD - 12U) / 4U)

#if PROBEX_ENABLE_ARM
#define ARM_DAP_BATCH_TRANSFER_CLOCKS (8U * 64U)
#define ARM_DAP_BATCH_REG_CLOCKS      (4U * ARM_DAP_BATCH_TRANSFER_CLOCKS)
#define ARM_DAP_BATCH_REG_RECOVERY_CLOCKS (7U * ARM_DAP_BATCH_TRANSFER_CLOCKS)
#define ARM_DAP_BATCH_MEM_CLOCKS      (12U * ARM_DAP_BATCH_TRANSFER_CLOCKS)
#define ARM_DAP_BATCH_MEM_RECOVERY_CLOCKS (17U * ARM_DAP_BATCH_TRANSFER_CLOCKS)
#define ARM_DAP_BATCH_TARGET_CLOCKS   (6U * ARM_DAP_BATCH_TRANSFER_CLOCKS + 128U)
#define ARM_DAP_BATCH_TARGET_WAKE_CLOCKS (6U * ARM_DAP_BATCH_TRANSFER_CLOCKS + 512U)
#define ARM_DAP_BATCH_APV2_CLOCKS     (10U * ARM_DAP_BATCH_TRANSFER_CLOCKS)
#define ARM_DAP_BATCH_EXT_MEM_CLOCKS  (27U * ARM_DAP_BATCH_TRANSFER_CLOCKS)
#define ARM_DAP_BATCH_CLEAR_TAR_CLOCKS (16U * ARM_DAP_BATCH_TRANSFER_CLOCKS)

/** Optional SWD failure slot. All fields are wire bytes. */
typedef struct {
    uint8_t version, stage, request, ack, retries, status;
    uint8_t abort_status, abort_ack, restore_status;
    uint8_t cleanup_stage, cleanup_status, cleanup_ack;
} arm_dap_diag_t;

/** Batch operation acknowledgement and fault continuation result. */
typedef struct arm_dap_batch_result {
    uint8_t ack;
    bool continued;
    arm_dap_diag_t *diag;
} arm_dap_batch_result_t;

/** One exclusive, request-local ADIv6 window. Close even after a failed open. */
typedef struct {
    uint32_t saved_csw;
    bool jtag, overrun, restore, long_address, failed;
} arm_dap_apv2_window_t;

/* Local to a single batch. asize == 0 invalidates both SELECT registers. */
typedef struct {
    uint64_t bank;
    uint8_t asize;
} arm_dap_apv2_cache_t;

probex_status_t arm_dap_block_begin(arm_dap_apv2_window_t *window, uint32_t hz,
                                    uint64_t base, bool rtt);
probex_status_t arm_dap_block_transfer(const arm_dap_apv2_window_t *window, uint64_t address,
                                       unsigned words, const uint8_t *write, uint8_t *read);
probex_status_t arm_dap_block_end(arm_dap_apv2_window_t *window, probex_status_t status);
probex_status_t arm_dap_core_begin(arm_dap_apv2_window_t *window, uint32_t hz, uint32_t base, uint32_t address);
probex_status_t arm_dap_core_end(arm_dap_apv2_window_t *window, uint32_t base);
probex_status_t arm_dap_core_read(arm_dap_apv2_window_t *window, const uint8_t *selector,
                                  uint32_t *dhcsr, uint32_t *data);
probex_status_t arm_dap_apv2_open(arm_dap_apv2_window_t *window, bool jtag, uint64_t base);
probex_status_t arm_dap_apv2_word(arm_dap_apv2_window_t *window, uint32_t address,
                                  uint32_t *value, bool write);
probex_status_t arm_dap_finish_apv2(arm_dap_apv2_window_t *window);
probex_status_t arm_dap_apv2_close(arm_dap_apv2_window_t *window);

/** Extended MEM-AP access with an architecture selector and byte address. */
typedef struct arm_dap_extended_mem {
    uint64_t ap;
    uint64_t address;
    uint8_t architecture;
    uint8_t width;
    bool read;
} arm_dap_extended_mem_t;

#ifdef PROBEX_ENABLE_ARM_STRICT_DUMP
/* Each step is a contiguous 32-bit read within one MEM-AP TAR window. */
#define ARM_DAP_SAMPLE_WINDOW_BYTES 1024U
typedef struct {
    uint32_t address;
    uint16_t words;
} arm_dap_sample_window_t;

probex_status_t arm_dap_sample_regions_begin(uint32_t hz, uint8_t ap);
probex_status_t arm_dap_sample_regions(const arm_dap_sample_window_t *windows, unsigned count,
                                      uint8_t *data);
#endif

/** Execute one raw ADIv5 word transaction on the wire already acquired by the caller.
 * @param[in] request Raw SWD request bits including APnDP, RnW and A[3:2].
 * @param[in,out] value A 32-bit write payload or the destination for a read response.
 * @param[out] ack Acknowledgement from the wire exchange.
 * @return ProbeX status for the SWD transaction.
 */
probex_status_t arm_dap_batch_word(uint8_t request, uint32_t *value, uint8_t *ack);
/** Access a DP or AP register on an acquired SWD or JTAG link.
 * @param[in] jtag true for a caller-owned JTAG link, false for SWD.
 * @param[in] flags Bit 0 selects AP rather than DP. Bit 1 selects read rather than write.
 * @param[in] ap APSEL index for an AP access.
 * @param[in] address Register byte offset. For AP the upper nibble selects the bank.
 * @param[in,out] value A 32-bit write payload or the destination for a read response.
 * @param[in] ignore_fault Whether to attempt recovery and continue after a recoverable fault.
 * @param[out] result Transaction acknowledgement and continuation state.
 * @return ProbeX status for the register access or fault recovery.
 */
probex_status_t arm_dap_batch_register(bool jtag, uint8_t flags, uint8_t ap, uint8_t address,
                                      uint32_t *value, bool ignore_fault, arm_dap_batch_result_t *result);
/** Select an SWD multidrop target and read its identity.
 * @param[in] targetsel TARGETSEL value to send on the open SWD link.
 * @param[in] wake Whether to issue the multidrop wake sequence before selection.
 * @param[out] identity Effective target identity assembled from the target's DP registers.
 * @param[out] ack Wire acknowledgement from the selection follow-up.
 * @return ProbeX status for selection and identity validation.
 */
probex_status_t arm_dap_batch_select_target(uint32_t targetsel, bool wake, uint64_t *identity, uint8_t *ack);
/** Probe DPIDR, trying Dormant-to-SWD once if SWJ selection gets no response. */
bool arm_dap_probe_swd(uint32_t hz, uint32_t *dpidr, uint8_t *ack);
/** Access an ADIv6 AP register addressed by @p address.
 * @param[in] jtag true for JTAG, false for SWD. The caller owns the link.
 * @param[in] read true for a read, false for a write.
 * @param[in] address ADIv6 AP component register byte address.
 * @param[in,out] value 32-bit write payload or read destination.
 * @param[in,out] result Wire acknowledgement and optional diagnostic destination.
 * @return ProbeX status for the selected AP register access.
 */
probex_status_t arm_dap_batch_apv2_cached(bool jtag, bool read, uint64_t address, uint32_t *value, arm_dap_batch_result_t *result,
                                         arm_dap_apv2_cache_t *cache);
probex_status_t arm_dap_batch_apv2(bool jtag, bool read, uint64_t address, uint32_t *value, arm_dap_batch_result_t *result);
/** Execute a single extended MEM-AP access.
 * @param[in] jtag true for JTAG, false for SWD. The caller owns the link.
 * @param[in] request MEM-AP address, target byte address, architecture, width and direction.
 * @param[in,out] value Write payload or read destination, sized to the requested access width.
 * @param[in,out] result Wire acknowledgement and optional diagnostic destination.
 * @return ProbeX status for setup, transfer, and completion checks.
 */
probex_status_t arm_dap_batch_extended_mem(bool jtag, const arm_dap_extended_mem_t *request,
                                           uint64_t *value, arm_dap_batch_result_t *result);
bool arm_dap_tar_high_needs_clear(uint8_t ap);
probex_status_t arm_dap_prepare_legacy_tar_high(bool jtag, uint8_t ap);
#ifdef PROBEX_ARM_MEM_PIPELINE
typedef struct {
    uint32_t csw;
    uint32_t tar;
    bool active;
    bool jtag;
    bool swd_overrun;
    bool restore;
    bool tar_valid;
    uint8_t failed_ack;
    arm_dap_diag_t *diag;
} arm_dap_mem_run_t;
probex_status_t arm_dap_mem_run_begin(arm_dap_mem_run_t *run, bool jtag, uint8_t ap);
probex_status_t arm_dap_mem_run_word(arm_dap_mem_run_t *run, uint32_t address, bool read, uint32_t *value);
probex_status_t arm_dap_mem_run_end(arm_dap_mem_run_t *run);
#endif
/** Execute a single MEM-AP access of @p width bytes on a caller-owned link.
 * @param[in] jtag true for JTAG, false for SWD. The caller owns the link.
 * @param[in] ap Legacy MEM-AP APSEL index.
 * @param[in] width Width in bits, one of 8, 16, or 32.
 * @param[in] address Aligned target byte address.
 * @param[in] read true for a read, false for a write.
 * @param[in,out] value Write payload in the low width bits or the read result.
 * @param[in] ignore_fault Whether to attempt recovery after a recoverable fault.
 * @param[out] result Transaction acknowledgement and whether recovery allowed continuation.
 * @return ProbeX status for the access or fault recovery.
 */
probex_status_t arm_dap_batch_memory(bool jtag, uint8_t ap, unsigned width, uint32_t address,
                                    bool read, uint32_t *value, bool ignore_fault, arm_dap_batch_result_t *result);
/** Transfer @p words 32-bit words through MEM-AP. A retained read batch must be closed before another wire user.
 * @param[in] hz Wire clock in Hz. Must match an already selected Arm JTAG link.
 * @param[in] ap MEM-AP APSEL index.
 * @param[in] address Four-byte-aligned starting target address.
 * @param[in] words Number of 32-bit words.
 * @param[in] write_data Little-endian payload of four bytes per word, or NULL to read.
 * @param[out] read_data Writable buffer of four bytes per word for a read. Unused for a write.
 * @param[in] keep_open Whether SWD may retain a sequential read batch after the transfer.
 * @return ProbeX status. A failed write may have already changed a prefix.
 */
probex_status_t arm_dap_memory(uint32_t hz, uint8_t ap, uint32_t address, unsigned words,
                              const uint8_t *write_data, uint8_t *read_data, bool keep_open);
/** Transfer RTT data through MEM-AP.
 * @param[in] hz Wire clock in Hz.
 * @param[in] ap MEM-AP APSEL index used for RTT.
 * @param[in] address Four-byte-aligned RTT target address.
 * @param[in] words Number of 32-bit words.
 * @param[in] write_data Little-endian payload of four bytes per word, or NULL to read.
 * @param[out] read_data Writable buffer of four bytes per word for a read. Unused for a write.
 * @return ProbeX status for the RTT transfer.
 */
probex_status_t arm_dap_rtt_memory(uint32_t hz, uint8_t ap, uint32_t address, unsigned words,
                                  const uint8_t *write_data, uint8_t *read_data);
/** Write a byte fragment within one word on the MEM-AP selected by RTT.
 * @param[in] address Target byte address of the fragment.
 * @param[in] data Buffer containing bytes to write.
 * @param[in] bytes Fragment length in bytes. The fragment must fit within one aligned 32-bit word.
 * @return ProbeX status for the partial-word write.
 */
probex_status_t arm_dap_rtt_write_edge(uint32_t address, const uint8_t *data, unsigned bytes);
/** Select banked data registers in an already open SWD read batch.
 * @param[in] hz Active wire clock in Hz.
 * @param[in] ap Active AP selector.
 * @param[in] base Aligned 16-byte window address.
 * @return OK on success, UNAVAILABLE for the ordinary path, or a wire error.
 */
probex_status_t arm_dap_window_begin(uint32_t hz, uint8_t ap, uint32_t base);
/** Read a banked word, optionally selecting a core register before DHCSR.
 * @param[in] offset Byte offset from the window base.
 * @param[out] value Data published after RDBUFF and CTRL/STAT succeed.
 * @param[in] selector Optional read-only DCRSR selector, valid only at offset zero.
 * @return Status of the ordered transfer.
 */
probex_status_t arm_dap_window_read(unsigned offset, uint32_t *value, const uint8_t *selector);
/** Restore bank zero before leaving the window.
 * @return Status of the SELECT write.
 */
probex_status_t arm_dap_window_end(void);
/** Close the retained memory batch and release its link state. */
void arm_dap_close_batch(void);
/** Close a successful drained memory batch, allowing the board to briefly park the link. */
void arm_dap_finish_batch(void);
/** Prepare a sequential MEM-AP read before taking its first sample timestamp.
 * @param[in] hz Wire clock in Hz.
 * @param[in] ap MEM-AP APSEL index.
 * @return ProbeX status for preparing the read batch.
 */
probex_status_t arm_dap_prepare_read_batch(uint32_t hz, uint8_t ap);
/** Whether the retained read batch matches the requested rate in Hz and AP selector.
 * @param[in] hz Candidate wire clock in Hz.
 * @param[in] ap Candidate APSEL index.
 * @return true if the retained read batch can use both values.
 */
bool arm_dap_read_batch_matches(uint32_t hz, uint8_t ap);
/** Start a fixed-address read scope that owns the MEM-AP until arm_dap_sample_end().
 * @param[in] hz Wire clock in Hz.
 * @param[in] ap APSEL index of the MEM-AP reserved for sampling.
 * @param[in] address Fixed four-byte-aligned target address.
 * @return PROBER_STATUS_OK when the scope is open, or a ProbeX error status.
 */
probex_status_t arm_dap_sample_begin(uint32_t hz, uint8_t ap, uint32_t address);
/** Start a posted read scope for the BD0–BD3 registers of a SWD MEM-AP.
 * @param[in] hz SWD clock in hertz.
 * @param[in] ap MEM-AP index.
 * @param[in] address Address within the 16-byte banked-data window to select.
 * @return Transport status.
 */
probex_status_t arm_dap_sample_banked_begin(uint32_t hz, uint8_t ap, uint32_t address);
/** Post a sample and collect the previous posted result, if requested.
 * @param[out] previous Four-byte little-endian destination for the preceding sample. Pass NULL when priming the pipeline.
 * @return ProbeX status for posting and collecting the prior response.
 */
probex_status_t arm_dap_sample_post(uint8_t *previous);
/** Collect the final posted result in a four-byte buffer.
 * @param[out] data Four writable bytes for the final little-endian sample.
 * @return ProbeX status for draining the final response.
 */
probex_status_t arm_dap_sample_flush(uint8_t data[4]);
/** Close the fixed-address sample scope. Call after every successful begin.
 * @param[in] ap The APSEL index used to start the scope.
 * @param[in] park Whether a successful cleanup may briefly park the SWD link.
 * @return ProbeX status for restoring the MEM-AP and ending the scope.
 */
probex_status_t arm_dap_sample_end(uint8_t ap, bool park);
#else
static inline void arm_dap_close_batch(void) {}
static inline void arm_dap_finish_batch(void) {}
#endif
/** @} */

#endif
