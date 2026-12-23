/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file debug_transport_stream.h @brief Accelerated DMI bound to the active wire configuration. */
/** @addtogroup probex_transport
 * @{ */
#ifndef DEBUG_TRANSPORT_STREAM_H
#define DEBUG_TRANSPORT_STREAM_H

#include <stdbool.h>
#include <stdint.h>

#include "jtag_dmi_backend.h"
#include "probex_protocol.h"
#include "executor_abort.h"

/** Bound scan operations and opaque safety state. Obtain through debug_transport_dmi_stream_bind(). */
typedef struct debug_transport_dmi_stream {
    jtag_dmi_stream_backend_t backend;
    uint32_t drive_generation;
    const volatile bool *emergency_disabled;
    const volatile uint32_t *drive_generation_source;
} debug_transport_dmi_stream_t;

/** A 32-bit SBA byte address and its count of accesses at the selected width. */
typedef struct debug_dmi_sample_region {
    uint32_t address;
    uint16_t words;
} debug_dmi_sample_region_t;

static inline __attribute__((always_inline)) void debug_dmi_sample_store(uint8_t *destination, uint8_t width, uint32_t value)
{
    if (width == 4U) {
        probex_store_le32(destination, value);
    } else if (width == 2U) {
        probex_store_le16(destination, (uint16_t)value);
    } else {
        *destination = (uint8_t)value;
    }
}

/**
 * Successful binding supplies private, volatile safety-state pointers. Keep
 * these checks in the caller translation unit so the packed scanner dispatch
 * does not pay an out-of-line wrapper call for every DMI word. The pointers
 * are opaque capabilities: only debug_transport_dmi_stream_bind() populates
 * them, and callers must use these helpers only after a successful bind.
 * @param[in] stream Successfully bound stream containing live safety-state pointers.
 * @return true if the operation is still admitted to drive the wire.
 */
static __attribute__((always_inline)) inline bool debug_transport_dmi_stream_bound_guard_fast_inline(const debug_transport_dmi_stream_t *stream)
{
    return !probex_core1_abort_pending() && !*stream->emergency_disabled && (stream->drive_generation == *stream->drive_generation_source);
}

static __attribute__((always_inline)) inline uint64_t debug_transport_dmi_stream_scan_data_packed_bound_fast_inline(const debug_transport_dmi_stream_t *stream,
                                                                                                                    jtag_dmi_scan_data_packed_fn_t scanner,
                                                                                                                    uint32_t request_low, uint32_t request_high,
                                                                                                                    uint32_t additional_idle_cycles)
{
    if (!debug_transport_dmi_stream_bound_guard_fast_inline(stream)) {
        return 0U;
    }
    return scanner(request_low, request_high, additional_idle_cycles);
}

static __attribute__((always_inline)) inline uint32_t
debug_transport_dmi_stream_scan_status_packed_bound_fast_inline(const debug_transport_dmi_stream_t *stream, jtag_dmi_scan_status_packed_fn_t scanner,
                                                                uint32_t request_low, uint32_t request_high, uint32_t additional_idle_cycles)
{
    if (!debug_transport_dmi_stream_bound_guard_fast_inline(stream)) {
        return 0U;
    }
    return scanner(request_low, request_high, additional_idle_cycles);
}

static __attribute__((always_inline)) inline uint32_t
debug_transport_dmi_stream_scan_status_packed_word_bound_fast_inline(const debug_transport_dmi_stream_t *stream, jtag_dmi_scan_status_packed_word_fn_t scanner,
                                                                     const uint8_t *data, uint32_t request_high, uint32_t additional_idle_cycles)
{
    if (!debug_transport_dmi_stream_bound_guard_fast_inline(stream)) {
        return 0U;
    }
    return scanner(data, request_high, additional_idle_cycles);
}
/** Bind @p stream to the current DMI backend and drive generation. Rebind after reconfiguration.
 * @param[out] stream Caller-owned binding storage. Keep it alive for all calls using the binding.
 * @return PROBER_STATUS_OK when bound, or a ProbeX error status if the binding is unavailable.
 */
/** Optional native reader for up to 16 DMI SBDATA0 responses.
 * @param[in] stream Active DMI binding.
 * @param[out] responses Aligned destination, including earlier pipelined responses.
 * @param[in] count Number of SBDATA0 frames to execute.
 * @param[in] idle Additional idle clocks per frame.
 * @return Completed count in the low word, DMI status or four for guard failure in the high word.
 */
typedef uint64_t (*debug_dmi_sample_head_fn_t)(const debug_transport_dmi_stream_t *stream,
                                              uint32_t *responses, uint16_t count, uint32_t idle);

/** Sample a contiguous 32-bit region by rewinding SBA once per set.
 * Read-on-address stays clear so rewinding triggers no extra reads. The last
 * word of each set is collected by the next set or the caller's final drain.
 * @param[in] stream Active DMI binding.
 * @param[in] address First address in the region.
 * @param[in] words Words per set. Must be at least two.
 * @param[out] records Destination for timestamps followed by little-endian words.
 * @param[in] stride Bytes between records.
 * @param[in] count Number of sets to capture.
 * @param[in] idle Extra DMI idle clocks per scan.
 * @param[in] read_head Optional board reader for the aligned, bounded response prefix.
 * @return Completed words or a DMI batch error. UINT32_MAX permits fallback.
 */
uint32_t debug_dmi_sample_contiguous(const debug_transport_dmi_stream_t *stream, uint32_t address,
                                    uint16_t words, uint8_t *records, uint32_t stride, uint16_t count,
                                    uint32_t idle, debug_dmi_sample_head_fn_t read_head);

probex_status_t debug_transport_dmi_stream_bind(debug_transport_dmi_stream_t *stream);

/**
 * Run a full scan after debug_transport_dmi_stream_bind() has
 * validated the backend and the caller has supplied non-null fixed-size
 * buffers. They retain the per-scan emergency-disable and generation guard,
 * but avoid repeating public-API argument/callback validation on every scan.
 * @param[in] stream Successfully bound stream with a full-response scanner.
 * @param[in] tdi Six-byte, LSB-first buffer containing a 41-bit DMI request.
 * @param[out] tdo Six writable bytes for the 41-bit response.
 * @param[in] additional_idle_cycles Extra Run-Test/Idle clocks after the scan.
 * @return true when the wire scan completed and the safety guard allowed it.
 */
bool debug_transport_dmi_stream_scan_data_fast(const debug_transport_dmi_stream_t *stream, const uint8_t tdi[6], uint8_t tdo[6],
                                               uint32_t additional_idle_cycles);

bool debug_transport_dmi_stream_scan_status_fast(const debug_transport_dmi_stream_t *stream, const uint8_t tdi[6], uint8_t *response,
                                                 uint32_t additional_idle_cycles);

#endif
/** @} */
