/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file jtag_dmi_backend.h @brief Board callbacks for fixed-width DMI acceleration. */
/** @addtogroup probex_transport
 * @{ */
#ifndef JTAG_DMI_BACKEND_H
#define JTAG_DMI_BACKEND_H

#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

/** Shift a 41-bit DMI frame with a full response.
 * @param[in] tdi Six bytes containing the request, LSB-first.
 * @param[out] tdo Six writable bytes for the response, LSB-first.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks after the scan.
 * @return true on wire completion. The low two TDO bits carry DMI status.
 */
typedef bool (*jtag_dmi_scan_data_fn_t)(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles);

/** Shift a 41-bit DMI frame and retain only its status.
 * @param[in] tdi Six bytes containing the request, LSB-first.
 * @param[out] response Byte receiving the two DMI status bits.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks after the scan.
 * @return true if the scan completed, independently of the status value.
 */
typedef bool (*jtag_dmi_scan_status_fn_t)(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles);

/** Completion marker above the two status bits and 32 data bits. */
#define JTAG_DMI_PACKED_VALID (UINT64_C(1) << 34U)

/** Add a completion marker to the status-and-data portion of a DMI response.
 * @param[in] response Unmarked response with status in bits 1:0 and data in bits 33:2.
 * @return Marked result containing the low 34 bits of the response.
 */
static inline uint64_t jtag_dmi_pack_data(uint64_t response)
{
    return JTAG_DMI_PACKED_VALID | (response & (JTAG_DMI_PACKED_VALID - 1U));
}

/** Shift a DMI frame using separate low and high request words.
 * @param[in] request_low Request bits 31:0, including the operation in bits 1:0.
 * @param[in] request_high Request bits 40:32, in the low nine bits.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks after the scan.
 * @return Response with JTAG_DMI_PACKED_VALID set, or zero on scan failure.
 */
typedef uint64_t (*jtag_dmi_scan_data_packed_fn_t)(uint32_t request_low, uint32_t request_high, uint32_t additional_idle_cycles);

/** Shift a packed DMI frame and discard response data.
 * @param[in] request_low Request bits 31:0, including the operation in bits 1:0.
 * @param[in] request_high Request bits 40:32, in the low nine bits.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks after the scan.
 * @return Two-bit DMI status with bit 2 set on completion, or zero if no scan completed.
 */
typedef uint32_t (*jtag_dmi_scan_status_packed_fn_t)(uint32_t request_low, uint32_t request_high, uint32_t additional_idle_cycles);

/** Shift an SBA write specialized for a source word in probe memory.
 * @param[in] data Four-byte-aligned pointer to one little-endian 32-bit word.
 * @param[in] request_high Prepacked high request word containing the invariant DMI address bits.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks after the scan.
 * @return Two-bit DMI status with bit 2 set on completion, or zero if no scan completed.
 */
typedef uint32_t (*jtag_dmi_scan_status_packed_word_fn_t)(const uint8_t *data, uint32_t request_high, uint32_t additional_idle_cycles);

struct debug_transport_dmi_stream;
struct debug_dmi_sample_region;
/** Periodic batch result flag indicating a missed capture deadline. */
#define JTAG_DMI_PERIODIC_BATCH_TIMEOUT (1U << 20U)
/** Periodic batch result flag indicating that the backend drained the final data response. */
#define JTAG_DMI_PERIODIC_BATCH_DRAINED (1U << 21U)
/** Shift a contiguous burst of 32-bit SBA words on the bound transport.
 * @param[in] write_data Little-endian source of four bytes per word, or NULL for a read burst.
 * @param[out] read_data Destination of four bytes per word for a read burst.
 * @param[in] count Number of 32-bit words requested.
 * @param[in] request_high Prepacked high request word for the fixed DMI address.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks for each DMI frame.
 * @param[in] stream Current binding, which the backend checks before driving the wire.
 * @param[in] abort_generation Optional caller-owned cancellation counter, valid throughout the burst.
 * @param[in] epoch Expected value of abort_generation when the pointer is supplied.
 * @return Completed word count in bits 31:0. The upper word is zero for success, a DMI error code,
 * or four if the scan did not complete.
 */
typedef uint64_t (*jtag_dmi_burst_fn_t)(const uint8_t *write_data, uint8_t *read_data, size_t count, uint32_t request_high, uint32_t additional_idle_cycles,
                                        const struct debug_transport_dmi_stream *stream, const _Atomic uint32_t *abort_generation, uint32_t epoch);
/** Collect the accelerated portion of an RTT SBA read after its initial setup scans.
 * @param[in] stream Current DMI binding with a primed SBA read pipeline.
 * @param[out] data Writable little-endian destination for the returned words.
 * @param[in] count Number of 32-bit words requested through this callback.
 * @return Zero on success, a nonzero DMI status, or four if the scan did not complete.
 */
typedef uint32_t (*jtag_dmi_rtt_read_fn_t)(const struct debug_transport_dmi_stream *stream, uint8_t *data, size_t count);
/** Execute a prebuilt DMI job and collect the responses.
 * @param[in] stream Current DMI binding.
 * @param[in] request_low DMI request bits [31:0] with operation in bits 1:0.
 * @param[in] request_high DMI address/data bits carried in bits [8:0].
 * @param[in] request_count Number of entries in the two request arrays.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks after each scan.
 * @param[out] responses Array of 41-bit responses including status in bits 1:0.
 * @return true when the complete job finished.
 */
typedef bool (*jtag_dmi_small_job_fn_t)(const struct debug_transport_dmi_stream *stream,
                                         const uint32_t *request_low, const uint32_t *request_high,
                                         unsigned request_count, uint32_t additional_idle_cycles,
                                         uint64_t *responses);
/** Capture repeated SBA sample sets, optionally leaving the final response for the caller to drain.
 * @param[in] stream Current DMI binding with SBA configured for the sample width.
 * @param[in] regions Array of region_count address/count descriptors in capture order.
 * @param[in] region_count Number of ranges per sample set.
 * @param[in] words Sum of single-width accesses across all ranges in one set.
 * @param[in] width Number of bytes per SBA access.
 * @param[out] records Storage for count records, each starting with an eight-byte little-endian cycle timestamp.
 * @param[in] stride Distance between consecutive records in bytes.
 * @param[in] count Number of sample sets requested.
 * @param[in] idle Extra Run-Test/Idle clocks per DMI scan.
 * @param[in] period_cycles Capture interval in probe CPU cycles, or zero for unpaced capture.
 * @param[in,out] late Lateness flag for paced capture. Initialize to false before calling.
 * @return Number of address/read pairs in bits 15:0 on success, with JTAG_DMI_PERIODIC_BATCH_DRAINED
 * if the final data response was collected, a flagged error result, or UINT32_MAX if unsupported.
 */
typedef uint32_t (*jtag_dmi_periodic_batch_fn_t)(const struct debug_transport_dmi_stream *stream,
                                                 const struct debug_dmi_sample_region *regions, uint8_t region_count, uint16_t words,
                                                 uint8_t width, uint8_t *records, uint32_t stride, uint16_t count, uint32_t idle,
                                                 uint32_t period_cycles, bool *late);

/** DMI capabilities filled at binding time. Optional fast paths may be NULL. */
typedef struct jtag_dmi_stream_backend {
    jtag_dmi_scan_data_fn_t scan_data;
    jtag_dmi_scan_status_fn_t scan_status;
    jtag_dmi_scan_data_packed_fn_t scan_data_packed;
    jtag_dmi_scan_status_packed_fn_t scan_status_packed;
    jtag_dmi_scan_status_packed_word_fn_t scan_status_packed_word;
    jtag_dmi_burst_fn_t burst;
    jtag_dmi_rtt_read_fn_t rtt_read;
    jtag_dmi_small_job_fn_t small_job;
    jtag_dmi_periodic_batch_fn_t periodic_batch;
} jtag_dmi_stream_backend_t;

#endif
/** @} */
