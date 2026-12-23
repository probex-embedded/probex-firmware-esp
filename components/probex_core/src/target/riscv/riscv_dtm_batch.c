/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "riscv_dtm_internal.h"
#include "riscv_sba.h"

#if PROBEX_ENABLE_RISCV

PROBER_DEBUG_RAMFUNC
void riscv_dtm_packed_scope_begin(bool enabled)
{
    g_dtm_rtt_dmi_bound = false;
    const debug_transport_status_t transport = debug_transport_get_status();
    if (!enabled || (transport.type != DEBUG_TRANSPORT_JTAG_GPIO && transport.type != DEBUG_TRANSPORT_CJTAG_GPIO) ||
#if defined(PROBEX_CJTAG_FRAME_SCAN) && defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION)
        transport.clock_hz == 0U ||
#elif defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION)
        (transport.type != DEBUG_TRANSPORT_JTAG_GPIO && transport.clock_hz <= 1000000U) ||
#else
        transport.clock_hz <= 1000000U ||
#endif
        g_dtm_progbuf_finish_idle_floor != 0U || g_dtm_progbuf_setup_idle_floor != 0U) {
        return;
    }
    if (dtm_discover_dtm() != PROBER_STATUS_OK || !dtm_fixed_dmi_scanner_eligible() ||
        dtm_select_ir(RISCV_JTAG_IR_DMI) != PROBER_STATUS_OK ||
        debug_transport_dmi_stream_bind(&g_dtm_rtt_dmi_stream) != PROBER_STATUS_OK ||
        g_dtm_rtt_dmi_stream.backend.scan_data_packed == NULL) {
        return;
    }
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        cjtag_gpio_bind_continuous_scanner(&g_dtm_rtt_dmi_stream.backend, false);
    }
    g_dtm_rtt_dmi_idle = dtm_dmi_additional_idle_cycles();
    g_dtm_rtt_dmi_bound = true;
    ++g_dtm_activity_epoch;
}

PROBER_DEBUG_RAMFUNC
void riscv_dtm_packed_scope_end(void)
{
    g_dtm_rtt_dmi_bound = false;
}

PROBER_DEBUG_RAMFUNC
bool riscv_dtm_packed_scope_active(void)
{
    return g_dtm_rtt_dmi_bound;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t rtt_dmi_scan(uint8_t operation, uint32_t address, uint32_t data, uint8_t *response,
                                    uint32_t *response_data, uint32_t idle)
{
    const uint32_t low = operation | (data << 2U);
    const uint32_t high = (address << 2U) | (data >> 30U);

    if (probex_transport_protocol_reset_pending()) {
        g_dtm_rtt_dmi_bound = false;
        return PROBER_STATUS_CANCELLED;
    }
    if (response_data == NULL && g_dtm_rtt_dmi_stream.backend.scan_status_packed != NULL) {
        const uint32_t value = debug_transport_dmi_stream_scan_status_packed_bound_fast_inline(
            &g_dtm_rtt_dmi_stream, g_dtm_rtt_dmi_stream.backend.scan_status_packed, low, high, idle);
        if ((value & 4U) == 0U) {
            return dtm_scan_failure_status();
        }
        *response = (uint8_t)(value & 3U);
        return PROBER_STATUS_OK;
    }
    uint64_t value;
    if (!stream_scan_41_packed_data(&g_dtm_rtt_dmi_stream, g_dtm_rtt_dmi_stream.backend.scan_data_packed, low, high, idle, &value)) {
        return dtm_scan_failure_status();
    }
    *response = (uint8_t)(value & 3U);
    if (response_data != NULL) {
        *response_data = (uint32_t)(value >> 2U);
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t dmi_transaction(uint8_t operation, uint32_t address, uint32_t write_data, uint32_t *read_data, uint8_t *dmi_response)
{
    probex_status_t status;
    uint8_t response = RISCV_DTM_DMI_RESPONSE_INVALID;
    uint32_t response_data = 0U;
    uint8_t attempts = 0U;

    if (dmi_response != NULL) {
        *dmi_response = RISCV_DTM_DMI_RESPONSE_INVALID;
    }
    if (!g_dtm_rtt_dmi_bound) {
        status = dtm_discover_dtm();
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    if (!dtm_address_is_valid(address)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }

    if (!g_dtm_rtt_dmi_bound) {
        const debug_transport_status_t transport = debug_transport_get_status();
        if (transport.clock_hz <= 1000000U) {
            probex_watchdog_progress();
        }
        if (transport.type == DEBUG_TRANSPORT_WCH_SDI) {
            ++g_dtm_activity_epoch;
            status = wch_sdi_exchange((uint8_t)address, write_data, read_data);
            if (status == PROBER_STATUS_OK && dmi_response != NULL)
                *dmi_response = RISCV_DTM_DMI_RESPONSE_SUCCESS;
            return status;
        }

        if (transport.type == DEBUG_TRANSPORT_WCH_RVSWD) {
            ++g_dtm_activity_epoch;
            status = wch_rvswd_exchange((uint8_t)address, write_data, read_data);
            if (dmi_response != NULL) {
                if (status == PROBER_STATUS_OK)
                    *dmi_response = RISCV_DTM_DMI_RESPONSE_SUCCESS;
                if (status == PROBER_STATUS_BUSY)
                    *dmi_response = RISCV_DTM_DMI_RESPONSE_BUSY;
            }
            return status;
        }
    }

    if (!g_dtm_rtt_dmi_bound &&
        debug_transport_get_status().type == DEBUG_TRANSPORT_JTAG_GPIO &&
        g_dtm_progbuf_setup_idle_floor == 0U && g_dtm_progbuf_finish_idle_floor == 0U) {
        debug_transport_dmi_stream_t stream;
        bool stream_bound = false;
        status = dtm_select_ir(RISCV_JTAG_IR_DMI);
        if (status == PROBER_STATUS_OK)
            status = dtm_stream_backend_bind(&stream, &stream_bound);
        if (status == PROBER_STATUS_OK && stream_bound && stream.backend.small_job != NULL) {
            const uint32_t request_low[1] = { (uint32_t)operation | (write_data << 2U) };
            const uint32_t request_high[1] = { (address << 2U) | (write_data >> 30U) };
            uint64_t job_response[1] = { 0U };
            if (!stream.backend.small_job(&stream, request_low, request_high, 1U,
                                          dtm_dmi_additional_idle_cycles(), job_response))
                return dtm_scan_failure_status();
            const uint64_t final_response = job_response[0];
            response = (uint8_t)(final_response & 3U);
            response_data = (uint32_t)(final_response >> 2U);
            if (response == RISCV_DTM_DMI_RESPONSE_BUSY) {
                /* The request was ignored; the regular path can safely retry it. */
                goto normal_dmi_path;
            }
            if (response != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
                (void)dtm_reset_dmi_pipeline(NULL);
                status = PROBER_STATUS_IO_FAULT;
            } else {
                g_dtm.info.last_dmi_response = response;
                g_dtm.info.dmistat = response;
                if (dmi_response != NULL)
                    *dmi_response = response;
                if (read_data != NULL)
                    *read_data = response_data;
                return PROBER_STATUS_OK;
            }
            return status;
        }
        if (status != PROBER_STATUS_OK)
            return status;
    }

normal_dmi_path:
    for (;;) {
        uint32_t idle_cycles = g_dtm_rtt_dmi_bound ? g_dtm_rtt_dmi_idle : dtm_dmi_additional_idle_cycles();
        if (g_dtm_progbuf_finish_idle_floor != 0U) {
            if (address == RISCV_DMI_ABSTRACTAUTO &&
                ((!g_dtm_progbuf_read_tail && operation == RISCV_DMI_OP_READ) || (operation == RISCV_DMI_OP_WRITE && write_data == 0U))) {
                if (idle_cycles < 11U)
                    idle_cycles = 11U;
            } else if (idle_cycles < g_dtm_progbuf_finish_idle_floor &&
                       ((operation == RISCV_DMI_OP_READ && (address == RISCV_DMI_ABSTRACTCS || (g_dtm_progbuf_read_tail && address == RISCV_DMI_ABSTRACTAUTO))) ||
                        (operation == RISCV_DMI_OP_WRITE && !g_dtm_progbuf_read_tail && (address == RISCV_DMI_DATA0 || address == RISCV_DMI_COMMAND)))) {
                idle_cycles = g_dtm_progbuf_finish_idle_floor;
            }
        }
#if   defined(PROBEX_CJTAG_FRAME_SCAN)
        const debug_transport_status_t link = debug_transport_get_status();
        const bool paired = link.type == DEBUG_TRANSPORT_CJTAG_GPIO && link.clock_hz != 0U &&
                            idle_cycles <= 18U && dtm_fixed_dmi_scanner_eligible();
        uint64_t frames[2];
        if (paired) {
            if (g_dtm_rtt_dmi_bound) {
                if (!debug_transport_dmi_stream_bound_guard_fast_inline(&g_dtm_rtt_dmi_stream)) {
                    return dtm_scan_failure_status();
                }
            } else {
                status = dtm_select_ir(RISCV_JTAG_IR_DMI);
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
            }
            const uint64_t tx[2] = {((uint64_t)address << 34U) | ((uint64_t)write_data << 2U) | operation, 0U};
            if (!probex_board_cjtag_sba_control(tx, frames, 2U, idle_cycles)) {
                return dtm_scan_failure_status();
            }
            response = frames[0] & 3U;
            status = PROBER_STATUS_OK;
        } else
#endif
        /* Capture precedes Update: BUSY here means this new request was
         * ignored, unlike BUSY in the following completion capture. */
        status = g_dtm_rtt_dmi_bound ? rtt_dmi_scan(operation, address, write_data, &response, NULL, idle_cycles) :
                                   dtm_scan_dmi(operation, address, write_data, &response, NULL, idle_cycles);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (response == RISCV_DTM_DMI_RESPONSE_BUSY) {
            status = dtm_drain_busy_dmi(&response, &response_data);
            if (status != PROBER_STATUS_OK) {
                break;
            }
            if (++attempts >= RISCV_DTM_BUSY_RETRY_LIMIT) {
                status = PROBER_STATUS_TIMEOUT;
                break;
            }
            continue; /* Only the ignored request may be submitted again. */
        }
        if (response != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
            (void)dtm_reset_dmi_pipeline(NULL);
            status = PROBER_STATUS_IO_FAULT;
            break;
        }
#if defined(PROBEX_CJTAG_FRAME_SCAN)
        if (paired) {
            response = (uint8_t)(frames[1] & 3U);
            response_data = (uint32_t)(frames[1] >> 2U);
            if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS && operation == RISCV_DMI_OP_READ && (frames[1] >> 34U) != address)
                return dtm_scan_failure_status();
            status = PROBER_STATUS_OK;
        } else
#endif
        status = g_dtm_rtt_dmi_bound ? rtt_dmi_scan(RISCV_DMI_OP_NOP, 0U, 0U, &response, read_data != NULL ? &response_data : NULL, 0U) :
                                   dtm_scan_dmi(RISCV_DMI_OP_NOP, 0U, 0U, &response, &response_data, 0U);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (response == RISCV_DTM_DMI_RESPONSE_BUSY) {
            status = dtm_drain_busy_dmi(&response, &response_data);
        } else if (response != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
            (void)dtm_reset_dmi_pipeline(NULL);
            status = PROBER_STATUS_IO_FAULT;
        }
        break;
    }
    g_dtm.info.last_dmi_response = response;
    g_dtm.info.dmistat = response;
    if (dmi_response != NULL) {
        *dmi_response = response;
    }
    if ((status == PROBER_STATUS_OK) && (read_data != NULL)) {
        *read_data = response_data;
    }
    return status;
}


/* A following read is issued while capturing the previous response. Sticky
 * DMI BUSY ignores the request in that scan. Drain the accepted operation
 * before issuing only the ignored request through the scalar path. */
PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os")))
probex_status_t riscv_dtm_dmi_read_after(uint32_t first, uint32_t write_data, uint32_t *previous,
                                        uint32_t next, uint32_t *result)
{
    uint8_t response;
    uint32_t discarded;
    const uint8_t operation = previous != NULL ? RISCV_DMI_OP_READ : RISCV_DMI_OP_WRITE;
    probex_status_t status = PROBER_STATUS_OK;
    if (g_dtm_rtt_dmi_bound) {
        if (!dtm_address_is_valid(first) || !dtm_address_is_valid(next))
            return PROBER_STATUS_INVALID_ARGUMENT;
#ifdef PROBEX_CJTAG_FRAME_SCAN
        /* Pair read-only status requests in one OScan1 batch. The NOP
         * retrieves the second response without issuing another read. */
        if (previous && result && debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
            const uint64_t tx[] = {DMI_FIXED_READ(first), DMI_FIXED_READ(next), 0U};
            uint64_t rx[3];
            if (!debug_transport_dmi_stream_bound_guard_fast_inline(&g_dtm_rtt_dmi_stream)) {
                return dtm_scan_failure_status();
            }
            const probex_status_t rc = dtm_cjtag_control(tx, rx, 3U);
            if (rc != PROBER_STATUS_UNAVAILABLE) {
                if (rc == PROBER_STATUS_OK) {
                    *previous = (uint32_t)(rx[1] >> 2U);
                    *result = (uint32_t)(rx[2] >> 2U);
                }
                return rc;
            }
        }
#endif
        status = rtt_dmi_scan(operation, first, write_data, &response, NULL, g_dtm_rtt_dmi_idle);
        if (status != PROBER_STATUS_OK)
            return status;
        if (response == RISCV_DTM_DMI_RESPONSE_BUSY) {
            status = dtm_drain_busy_dmi(&response, &discarded);
            /* In this capture the first request was ignored. */
        } else if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS) {
            status = rtt_dmi_scan(RISCV_DMI_OP_READ, next, 0U, &response, previous, g_dtm_rtt_dmi_idle);
            if (status != PROBER_STATUS_OK)
                return status;
            if (response == RISCV_DTM_DMI_RESPONSE_BUSY) {
                /* In this capture only the second request was ignored. */
                status = dtm_drain_busy_dmi(&response, previous != NULL ? previous : &discarded);
                return status == PROBER_STATUS_OK ? dmi_transaction(RISCV_DMI_OP_READ, next, 0U, result, NULL) : status;
            }
            if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS) {
                status = rtt_dmi_scan(RISCV_DMI_OP_NOP, 0U, 0U, &response, result, 0U);
                if (status != PROBER_STATUS_OK)
                    return status;
                if (response == RISCV_DTM_DMI_RESPONSE_BUSY)
                    return dtm_drain_busy_dmi(&response, result);
                if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS)
                    return stream_complete_response_fast(response);
            }
            return dtm_stream_complete_response(response);
        } else {
            return dtm_stream_complete_response(response);
        }
    }
    if (status == PROBER_STATUS_OK)
        status = dmi_transaction(operation, first, write_data, previous, NULL);
    return status == PROBER_STATUS_OK ? dmi_transaction(RISCV_DMI_OP_READ, next, 0U, result, NULL) : status;
}

PROBER_DEBUG_RAMFUNC
static void clear_pipeline_result(riscv_dtm_dmi_result_t *result)
{
    if (result != NULL) {
        result->address = 0U;
        result->data = 0U;
        result->valid = false;
        result->operation = 0U;
        result->response = RISCV_DTM_DMI_RESPONSE_INVALID;
        result->reserved = 0U;
    }
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
static probex_status_t complete_pipeline_request(riscv_dtm_dmi_pipeline_t *pipeline, uint8_t response, uint32_t response_data,
                                                 riscv_dtm_dmi_result_t *completed)
{
    probex_status_t status;

    g_dtm.info.last_dmi_response = response;
    g_dtm.info.dmistat = response;
    if (completed != NULL) {
        completed->valid = true;
        completed->operation = pipeline->pending_operation;
        completed->response = response;
        completed->address = pipeline->pending_address;
        completed->data = response_data;
    }

    if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS) {
        g_dtm.info.dmistat = RISCV_DTM_DMI_RESPONSE_SUCCESS;
        return PROBER_STATUS_OK;
    }

    pipeline->active = false;
    pipeline->pending = false;
    if (response == RISCV_DTM_DMI_RESPONSE_BUSY) {
        dtm_record_busy_response();
        status = dtm_reset_dmi_pipeline(NULL);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        /* The stream has an accepted, possibly side-effectful request whose
         * completion is not represented in its progress count. BUSY would
         * invite callers to replay that word. Report uncertain partial work. */
        return PROBER_STATUS_IO_FAULT;
    }
    status = dtm_reset_dmi_pipeline(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    return PROBER_STATUS_IO_FAULT;
}

static probex_status_t retry_ignored_rtt_request(riscv_dtm_dmi_pipeline_t *pipeline, uint8_t operation,
                                                uint32_t address, uint32_t data)
{
    /* BUSY recovery unbound the fixed scanner and increased the idle floor. */
    pipeline->stream.backend.scan_data_packed = NULL;
    for (unsigned attempt = 0; attempt < RISCV_DTM_BUSY_RETRY_LIMIT; ++attempt) {
        if (probex_transport_protocol_reset_pending()) {
            return PROBER_STATUS_CANCELLED;
        }
        uint8_t response;
        uint32_t ignored;
        pipeline->additional_idle_cycles = dtm_dmi_additional_idle_cycles();
        probex_status_t status = dtm_scan_dmi(operation, address, data, &response, NULL, pipeline->additional_idle_cycles);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (response != RISCV_DTM_DMI_RESPONSE_BUSY) {
            return stream_complete_response_fast(response);
        }
        status = dtm_drain_busy_dmi(&response, &ignored);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return PROBER_STATUS_TIMEOUT;
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
static probex_status_t submit_pipeline_request(riscv_dtm_dmi_pipeline_t *pipeline, uint8_t operation, uint32_t address, uint32_t data,
                                               riscv_dtm_dmi_result_t *completed)
{
    uint8_t response = RISCV_DTM_DMI_RESPONSE_INVALID;
    uint32_t response_data = 0U;
    probex_status_t status;

    clear_pipeline_result(completed);
    if ((pipeline == NULL) || !pipeline->active) {
        return PROBER_STATUS_INVALID_STATE;
    }
    if (g_dtm_rtt_sba_tail && probex_transport_protocol_reset_pending()) {
        pipeline->active = false;
        pipeline->pending = false;
        g_dtm_rtt_dmi_bound = false;
        return PROBER_STATUS_CANCELLED;
    }
    if (!dtm_address_is_valid(address)) {
        riscv_dtm_dmi_pipeline_abort(pipeline);
        return PROBER_STATUS_INVALID_ARGUMENT;
    }

    if (pipeline->stream.backend.scan_data_packed != NULL) {
        /* Keep the qualified scanner bound for this pipeline. Safety generation
         * and emergency-disable checks still run before every physical scan. */
        uint32_t idle = pipeline->additional_idle_cycles;
        if ((!pipeline->pending || completed == NULL) && pipeline->stream.backend.scan_status_packed != NULL) {
            uint32_t packed = debug_transport_dmi_stream_scan_status_packed_bound_fast_inline(&pipeline->stream, pipeline->stream.backend.scan_status_packed,
                                                                                              operation | (data << 2U), (address << 2U) | (data >> 30U),
                                                                                              idle);
            status = (packed & 4U) ? PROBER_STATUS_OK : dtm_scan_failure_status();
            response = (uint8_t)(packed & 3U);
        } else {
            uint64_t packed = debug_transport_dmi_stream_scan_data_packed_bound_fast_inline(&pipeline->stream, pipeline->stream.backend.scan_data_packed,
                                                                                            operation | (data << 2U), (address << 2U) | (data >> 30U),
                                                                                            idle);
            if ((packed & JTAG_DMI_PACKED_VALID) == 0U) {
                status = dtm_scan_failure_status();
            } else {
                response = (uint8_t)(packed & 3U);
                response_data = (uint32_t)(packed >> 2U);
                status = PROBER_STATUS_OK;
            }
        }
    } else {
        status = dtm_scan_dmi_selected(operation, address, data, &response, &response_data, pipeline->additional_idle_cycles);
        if (status == PROBER_STATUS_OK) {
            probex_watchdog_progress();
        }
    }
    if (status == PROBER_STATUS_OK && response == RISCV_DTM_DMI_RESPONSE_BUSY && g_dtm_rtt_sba_tail) {
        /* The prior operation is still outstanding. Update-DR ignored the
         * new request, so only the new request may be retried. */
        status = dtm_drain_busy_dmi(&response, &response_data);
        if (status == PROBER_STATUS_OK && pipeline->pending) {
            status = complete_pipeline_request(pipeline, response, response_data, completed);
        }
        pipeline->pending = false;
        if (status == PROBER_STATUS_OK) {
            status = retry_ignored_rtt_request(pipeline, operation, address, data);
        }
    }
    if (status != PROBER_STATUS_OK) {
        pipeline->active = false;
        pipeline->pending = false;
        pipeline->additional_idle_cycles = 0U;
        return status;
    }
    if (!pipeline->pending && response != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
        pipeline->active = false;
        return dtm_stream_complete_response(response);
    }
    if (pipeline->pending) {
        status = complete_pipeline_request(pipeline, response, response_data, completed);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }

    pipeline->pending = true;
    pipeline->pending_operation = operation;
    pipeline->pending_address = address;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_pipeline_begin(riscv_dtm_dmi_pipeline_t *pipeline)
{
    probex_status_t status;

    if (pipeline == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    pipeline->pending_address = 0U;
    pipeline->additional_idle_cycles = 0U;
    pipeline->active = false;
    pipeline->pending = false;
    pipeline->pending_operation = 0U;
    if (g_dtm_rtt_dmi_bound) {
        pipeline->stream = g_dtm_rtt_dmi_stream;
        pipeline->additional_idle_cycles = g_dtm_rtt_dmi_idle;
        pipeline->active = true;
        return PROBER_STATUS_OK;
    }
    memset(&pipeline->stream, 0, sizeof(pipeline->stream));
    status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* Cache the already-qualified idle count for the whole bounded stream.
     * This removes the transport-status lookup and frequency-table dispatch
     * from every inter-word handoff without changing the idle waveform. */
    pipeline->additional_idle_cycles = dtm_dmi_additional_idle_cycles();
    if (g_dtm.info.abits == RISCV_DMI_FAST_ABITS) {
        bool bound;
        status = dtm_stream_backend_bind(&pipeline->stream, &bound);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (!bound) {
            memset(&pipeline->stream, 0, sizeof(pipeline->stream));
        }
    }
    pipeline->active = true;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_pipeline_read(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, riscv_dtm_dmi_result_t *completed)
{
    return submit_pipeline_request(pipeline, RISCV_DMI_OP_READ, address, 0U, completed);
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_pipeline_write(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, uint32_t data, riscv_dtm_dmi_result_t *completed)
{
    return submit_pipeline_request(pipeline, RISCV_DMI_OP_WRITE, address, data, completed);
}



/* OSCAN1 already returns a packed DMI result. Keep its qualified
 * per-scan interrupt handling, including the continuous high-rate scanner. */
static PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os"))) uint32_t cjtag_sample_batch(
    const debug_transport_dmi_stream_t *stream, const debug_dmi_sample_region_t *regions,
    uint8_t region_count, uint8_t width, uint8_t *records, uint32_t stride, uint16_t count, uint32_t idle)
{
    jtag_dmi_stream_backend_t scanner;
    scanner.scan_data_packed = stream->backend.scan_data_packed;
    scanner.scan_status_packed = stream->backend.scan_status_packed;
    cjtag_gpio_bind_continuous_scanner(&scanner, true);

    uint8_t *previous = NULL;
    uint32_t complete = 0U;
    for (uint16_t i = 0U; i < count; ++i, records += stride) {
        const uint64_t ts = probex_pal_cycles_now();
        probex_store_le32(records, (uint32_t)ts);
        probex_store_le32(records + 4U, (uint32_t)(ts >> 32U));
        uint8_t *destination = records + 8U;
        for (uint8_t r = 0U; r < region_count; ++r) {
            uint32_t address = regions[r].address;
            for (uint16_t w = 0U; w < regions[r].words; ++w, address += width, destination += width) {
                const uint64_t sample = debug_transport_dmi_stream_scan_data_packed_bound_fast_inline(
                    stream, scanner.scan_data_packed, (address << 2U) | RISCV_DMI_OP_WRITE,
                    (0x39U << 2U) | (address >> 30U), idle);
                if ((sample & JTAG_DMI_PACKED_VALID) == 0U) {
                    return (1U << 16U) | complete;
                }
                const uint32_t first_ack = (uint32_t)sample & 3U;
                if (first_ack != 0U) {
                    return (first_ack << 18U) | complete;
                }
                const uint32_t response = debug_transport_dmi_stream_scan_status_packed_bound_fast_inline(
                    stream, scanner.scan_status_packed, RISCV_DMI_OP_READ, 0x3cU << 2U, idle);
                if ((response & 4U) == 0U) {
                    return (1U << 16U) | complete;
                }
                if ((response & 3U) != 0U) {
                    return (1U << 17U) | ((response & 3U) << 18U) | complete;
                }
                if (previous != NULL) {
                    debug_dmi_sample_store(previous, width, (uint32_t)(sample >> 2U));
                }
                previous = destination;
                ++complete;
            }
        }
    }
    return complete;
}

static inline __attribute__((always_inline)) uint64_t sample_scan(
    const debug_transport_dmi_stream_t *stream, uint32_t op, uint32_t reg, uint32_t value, uint32_t idle)
{
    if (probex_transport_protocol_reset_pending())
        return 0U;
    return debug_transport_dmi_stream_scan_data_packed_bound_fast_inline(stream, stream->backend.scan_data_packed,
        (value << 2U) | op, (reg << 2U) | (value >> 30U), idle);
}

static PROBER_DEBUG_RAMFUNC uint64_t sample_read_words(const debug_transport_dmi_stream_t *stream, uint8_t *data, uint16_t count, uint32_t idle)
{
    if (stream->backend.burst != NULL)
        return stream->backend.burst(NULL, data, count, 0x3cU << 2U, idle, stream, NULL, 0U);

    for (uint16_t i = 0U; i < count; ++i) {
        if ((i & 15U) == 0U)
            probex_watchdog_progress();
        const uint64_t response = sample_scan(stream, RISCV_DMI_OP_READ, 0x3cU, 0U, idle);
        if ((response & JTAG_DMI_PACKED_VALID) == 0U)
            return (4ULL << 32U) | i;
        const uint32_t ack = (uint32_t)response & 3U;
        if (ack != 0U)
            return ((uint64_t)ack << 32U) | i;
        probex_store_le32(data + (size_t)i * 4U, (uint32_t)(response >> 2U));
    }
    return count;
}

PROBER_DEBUG_RAMFUNC
uint32_t debug_dmi_sample_contiguous(const debug_transport_dmi_stream_t *stream, uint32_t address,
                                    uint16_t words, uint8_t *records, uint32_t stride, uint16_t count,
                                    uint32_t idle, debug_dmi_sample_head_fn_t read_head)
{
    enum { SBCS = 0x38U, SBADDRESS0 = 0x39U, SBADDRESS1 = 0x3aU,
           SBADDRESS2 = 0x3bU, SBADDRESS3 = 0x37U, SBDATA0 = 0x3cU };
    /* The final autoincrement can carry into SBADDRESS1 on wider SBAs. */
    if (words < 2U || count == 0U || stream->backend.scan_data_packed == NULL ||
        address > UINT32_MAX - (uint32_t)words * 4U)
        return UINT32_MAX;

    const uint32_t access = 2U << SBCS_SBACCESS_SHIFT;
    const uint32_t config = access | SBCS_SBREADONDATA | SBCS_SBAUTOINCREMENT;
    const uint32_t mask = (7U << SBCS_SBACCESS_SHIFT) | SBCS_AUTONOMOUS_MASK |
                          SBCS_SBBUSY | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK;
    uint64_t response;
    uint32_t complete = 0U;
    uint64_t result;
    uint8_t *tail = NULL;
    enum { response_words = 16U };
    uint32_t responses[response_words] = { 0U };
    const uint16_t head = words < response_words ? words : response_words;

#define SCAN(op, reg, value) do { \
    const uint32_t word = (value); \
    response = sample_scan(stream, (op), (reg), word, idle); \
    if ((response & JTAG_DMI_PACKED_VALID) == 0U) \
        return (1U << 16U) | complete; \
    if ((response & 3U) != 0U) \
        return (1U << 17U) | ((uint32_t)(response & 3U) << 18U) | complete; \
} while (0)

    SCAN(2U, SBCS, config);
    SCAN(1U, SBCS, 0U);
    SCAN(0U, 0U, 0U);
    const uint32_t sbcs = (uint32_t)(response >> 2U);
    const uint32_t actual = sbcs & mask;
    if (actual != config) {
        if ((actual & ~SBCS_AUTONOMOUS_MASK) != access)
            return 1U << 16U;
        /* Restore the caller's read-on-address mode before fallback. */
        const uint32_t initial = access | SBCS_SBREADONADDR;
        SCAN(2U, SBCS, initial);
        SCAN(1U, SBCS, 0U);
        SCAN(0U, 0U, 0U);
        return ((uint32_t)(response >> 2U) & mask) == initial ? UINT32_MAX : 1U << 16U;
    }

    /* A previous operation may have left the upper address registers set.
     * Reading on data allows us to clear them without issuing any bus read. */
    const uint32_t address_bits = (sbcs & SBCS_SBASIZE_MASK) >> 5U;
    if (address_bits > 96U)
        SCAN(2U, SBADDRESS3, 0U);
    if (address_bits > 64U)
        SCAN(2U, SBADDRESS2, 0U);
    if (address_bits > 32U)
        SCAN(2U, SBADDRESS1, 0U);
    SCAN(2U, SBADDRESS0, address);
    for (uint16_t sample = 0U; sample < count; ++sample, records += stride) {
        uint8_t *data = records + 8U;
        probex_store_le64(records, probex_pal_cycles_now());
        /* The first two DMI responses belong to the preceding requests.
         * A bounded burst leaves USB an interrupt opportunity between slices. */
        result = read_head ? read_head(stream, responses, head, idle) :
                             sample_read_words(stream, (uint8_t *)responses, head, idle);
        if (result != head)
            goto burst_error;
        if (tail != NULL)
            probex_store_le32(tail, responses[1]);
        const size_t head_bytes = (size_t)(head - 2U) * 4U;
        if (head_bytes != 0U)
            probex_memcpy(data, responses + 2U, head_bytes);
        if (words > head) {
            result = sample_read_words(stream, data + head_bytes, words - head, idle);
            if (result != (uint16_t)(words - head))
                goto burst_error;
        }
        data += (size_t)(words - 2U) * 4U;
        if (sample + 1U == count) {
            SCAN(2U, SBCS, access);
        } else {
            SCAN(2U, SBADDRESS0, address);
        }
        probex_store_le32(data, (uint32_t)(response >> 2U));
        tail = data + 4U;
        complete += words;
    }
    /* Confirm autonomous reads are off before requesting the final value. */
    SCAN(1U, SBCS, 0U);
    SCAN(0U, 0U, 0U);
    if (((uint32_t)(response >> 2U) & mask) != access)
        return (1U << 16U) | complete;
    SCAN(1U, SBDATA0, 0U);
#undef SCAN
    return complete;

burst_error: {
    const uint32_t ack = (uint32_t)(result >> 32U);
    return (ack > 3U || ack == 0U ? 1U << 16U : (1U << 17U) | (ack << 18U)) | complete;
}
}

/* A full chunk starts with no outstanding request and ends with the final
 * SBDATA0 still pending. The ordinary SBCS and drain code takes it from there. */
PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os")))
probex_status_t riscv_dtm_dmi_pipeline_sample_batch(riscv_dtm_dmi_pipeline_t *pipeline,
    const debug_dmi_sample_region_t *regions, uint8_t region_count, uint16_t words, uint8_t width,
    uint8_t *records, uint32_t stride, uint16_t count, uint32_t period_cycles, bool *late)
{
    const uint32_t pairs = (uint32_t)words * count;
    if (!pipeline->active || pipeline->pending || g_dtm_rtt_sba_tail || pairs > UINT16_MAX) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    uint32_t result;
    if (pipeline->stream.backend.periodic_batch != NULL) {
        result = pipeline->stream.backend.periodic_batch(&pipeline->stream, regions, region_count, words, width, records,
                                                        stride, count, pipeline->additional_idle_cycles, period_cycles, late);
    } else {
        const debug_transport_status_t transport = debug_transport_get_status();
        if (period_cycles != 0U || transport.type != DEBUG_TRANSPORT_CJTAG_GPIO || transport.clock_hz < 1000000U ||
            pipeline->stream.backend.scan_data_packed == NULL || pipeline->stream.backend.scan_status_packed == NULL) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        result = cjtag_sample_batch(&pipeline->stream, regions, region_count, width, records, stride, count,
                                    pipeline->additional_idle_cycles);
    }
    if (result == UINT32_MAX) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if ((result & JTAG_DMI_PERIODIC_BATCH_TIMEOUT) != 0U) {
        riscv_dtm_dmi_pipeline_abort(pipeline);
        return PROBER_STATUS_TIMEOUT;
    }
    const bool drained = (result & JTAG_DMI_PERIODIC_BATCH_DRAINED) != 0U;
    if (((result & ~JTAG_DMI_PERIODIC_BATCH_DRAINED) >> 16U) == 0U && (uint16_t)result == pairs) {
        g_dtm.info.last_dmi_response = RISCV_DTM_DMI_RESPONSE_SUCCESS;
        g_dtm.info.dmistat = RISCV_DTM_DMI_RESPONSE_SUCCESS;
        pipeline->pending = !drained;
        pipeline->pending_operation = RISCV_DMI_OP_READ;
        pipeline->pending_address = 0x3cU;
        return PROBER_STATUS_OK;
    }
    if ((result & (1U << 16U)) != 0U) {
        pipeline->active = false;
        pipeline->pending = false;
        return dtm_scan_failure_status();
    }
    const uint8_t response = (uint8_t)(result >> 18U);
    if ((uint16_t)result != 0U || (result & (1U << 17U)) != 0U) {
        pipeline->pending = true;
        return complete_pipeline_request(pipeline, response, 0U, NULL);
    }
    pipeline->active = false;
    return dtm_stream_complete_response(response);
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
probex_status_t dtm_cjtag_finish_sample(riscv_dtm_dmi_pipeline_t *pipeline, riscv_dtm_dmi_result_t *last,
                                       riscv_dtm_dmi_result_t *sbcs)
{
    if (!pipeline->active || !pipeline->pending || pipeline->pending_operation != RISCV_DMI_OP_READ ||
        pipeline->pending_address != RISCV_DMI_SBDATA0) {
        return PROBER_STATUS_INVALID_STATE;
    }
    /* Capture the last data word while posting SBCS. Only a NOP follows
     * it, so the caller still observes BUSY/errors before disabling SBA. */
    const uint64_t tx[2] = {DMI_FIXED_READ(RISCV_DMI_SBCS), 0U};
    uint64_t rx[2];
    probex_status_t status;
    if (!debug_transport_dmi_stream_bound_guard_fast_inline(&pipeline->stream) ||
        !probex_board_cjtag_sba_control(tx, rx, 2U, pipeline->additional_idle_cycles)) {
        status = dtm_scan_failure_status();
    } else {
        status = complete_pipeline_request(pipeline, rx[0] & 3U, (uint32_t)(rx[0] >> 2U), last);
        if (status == PROBER_STATUS_OK) {
            pipeline->pending_address = RISCV_DMI_SBCS;
            status = complete_pipeline_request(pipeline, rx[1] & 3U, (uint32_t)(rx[1] >> 2U), sbcs);
        }
    }
    pipeline->active = false;
    pipeline->pending = false;
    pipeline->additional_idle_cycles = 0U;
    return status;
}
#endif

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_pipeline_finish(riscv_dtm_dmi_pipeline_t *pipeline, riscv_dtm_dmi_result_t *completed)
{
    uint8_t response = RISCV_DTM_DMI_RESPONSE_INVALID;
    uint32_t response_data = 0U;
    probex_status_t status;

    clear_pipeline_result(completed);
    if ((pipeline == NULL) || !pipeline->active || !pipeline->pending) {
        return PROBER_STATUS_INVALID_STATE;
    }

    status = g_dtm_rtt_dmi_bound ? rtt_dmi_scan(RISCV_DMI_OP_NOP, 0U, 0U, &response, &response_data, 0U) :
                               dtm_scan_dmi_selected(RISCV_DMI_OP_NOP, 0U, 0U, &response, &response_data, 0U);
    if (status == PROBER_STATUS_OK && response == RISCV_DTM_DMI_RESPONSE_BUSY && g_dtm_rtt_sba_tail) {
        status = dtm_drain_busy_dmi(&response, &response_data);
    }
    if (status != PROBER_STATUS_OK) {
        pipeline->active = false;
        pipeline->pending = false;
        pipeline->additional_idle_cycles = 0U;
        return status;
    }
    status = complete_pipeline_request(pipeline, response, response_data, completed);
    pipeline->active = false;
    pipeline->pending = false;
    pipeline->additional_idle_cycles = 0U;
    return status;
}

PROBER_DEBUG_RAMFUNC
void riscv_dtm_dmi_pipeline_abort(riscv_dtm_dmi_pipeline_t *pipeline)
{
    if (pipeline == NULL) {
        return;
    }
    if (pipeline->active && pipeline->pending) {
        (void)dtm_reset_dmi_pipeline(NULL);
    }
    pipeline->active = false;
    pipeline->pending = false;
    pipeline->additional_idle_cycles = 0U;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_get_info(riscv_dtm_info_t *info)
{
    probex_status_t status = dtm_discover_dtm();

    if (status == PROBER_STATUS_OK && info != NULL) {
        *info = g_dtm.info;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_reset(uint32_t *dtmcs)
{
    probex_status_t status = dtm_discover_dtm();

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = dtm_reset_dmi_pipeline(dtmcs);
    if (status == PROBER_STATUS_OK) {
        g_dtm.info.last_dmi_response = RISCV_DTM_DMI_RESPONSE_SUCCESS;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_read(uint32_t address, uint32_t *data, uint8_t *dmi_response)
{
    if (data == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    return dmi_transaction(RISCV_DMI_OP_READ, address, 0U, data, dmi_response);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_write(uint32_t address, uint32_t data, uint8_t *dmi_response)
{
    return dmi_transaction(RISCV_DMI_OP_WRITE, address, data, NULL, dmi_response);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_job(const riscv_dtm_dmi_job_request_t *requests,
                                  unsigned count, riscv_dtm_dmi_job_result_t *results)
{
    if (requests == NULL || results == NULL || count == 0U || count > 4U ||
        g_dtm_rtt_dmi_bound || g_dtm_progbuf_setup_idle_floor != 0U ||
        g_dtm_progbuf_finish_idle_floor != 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    probex_status_t status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK)
        return status;
    /* WCH has no JTAG IR. Let run control use its scalar DMI path. */
    const debug_transport_type_t type = debug_transport_get_status().type;
    if (type == DEBUG_TRANSPORT_WCH_SDI || type == DEBUG_TRANSPORT_WCH_RVSWD)
        return PROBER_STATUS_UNAVAILABLE;
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK)
        return status;
    debug_transport_dmi_stream_t stream;
    bool stream_bound = false;
    status = dtm_stream_backend_bind(&stream, &stream_bound);
    if (status != PROBER_STATUS_OK || !stream_bound || stream.backend.small_job == NULL)
        return PROBER_STATUS_UNAVAILABLE;

    uint32_t request_low[4];
    uint32_t request_high[4];
    uint64_t responses[4];
    for (unsigned i = 0U; i < count; ++i) {
        if (!dtm_address_is_valid(requests[i].address))
            return PROBER_STATUS_INVALID_ARGUMENT;
        request_low[i] = (uint32_t)requests[i].operation | (requests[i].data << 2U);
        request_high[i] = (requests[i].address << 2U) | (requests[i].data >> 30U);
        results[i].response = RISCV_DTM_DMI_RESPONSE_INVALID;
        results[i].data = 0U;
    }
    if (!stream.backend.small_job(&stream, request_low, request_high, count,
                                  dtm_dmi_additional_idle_cycles(), responses)) {
        return dtm_scan_failure_status();
    }
    for (unsigned i = 0U; i < count; ++i) {
        results[i].response = (uint8_t)(responses[i] & 3U);
        results[i].data = (uint32_t)(responses[i] >> 2U);
        g_dtm.info.last_dmi_response = results[i].response;
        g_dtm.info.dmistat = results[i].response;
        if (results[i].response != RISCV_DTM_DMI_RESPONSE_SUCCESS)
            return results[i].response == RISCV_DTM_DMI_RESPONSE_BUSY ?
                PROBER_STATUS_BUSY : PROBER_STATUS_IO_FAULT;
    }
    return PROBER_STATUS_OK;
}

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_rvswd_window(unsigned base, uint32_t *dst, const uint32_t *src, unsigned words)
{
    if (!!dst == !!src || !wch_rvswd_window_valid(base, words, src != NULL))
        return PROBER_STATUS_INVALID_ARGUMENT;
    if (!wch_rvswd_data1_available()) return PROBER_STATUS_UNAVAILABLE;
    ++g_dtm_activity_epoch;
    return probex_wch_rvswd_window(base, dst, src, words);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t dtm_wch_stream(bool sdi, bool grouped, bool burst, uint8_t *dst, const uint8_t *src, size_t words,
                                      uint32_t busy_mask, uint32_t error_mask, unsigned limit, uint32_t *cs)
{
    if (busy_mask != (1U << 12U) || error_mask != (7U << 8U) || !limit || !cs || (!!src == !!dst)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    while (words) {
        const size_t count = MIN(words, WCH_STREAM_WORDS);
        /* Invalidate any cached DMI context even on a partial transfer. */
        ++g_dtm_activity_epoch;
        const probex_status_t status = probex_wch_direct_stream(sdi, grouped, burst, dst, src, count, limit, cs);
        if (status != PROBER_STATUS_OK || (*cs & error_mask)) {
            return status;
        }
        if (src) {
            src += count * 4U;
        } else {
            dst += count * 4U;
        }
        words -= count;
    }
    return PROBER_STATUS_OK;
}
#endif

#ifndef PROBEX_CDC_HOTPATH_ILM
PROBER_DEBUG_RAMFUNC
#endif
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_rvswd_data1_stream(uint8_t *read_data, const uint8_t *write_data, size_t groups, bool allow_burst,
                                            uint32_t busy_mask, uint32_t error_mask, unsigned poll_limit,
                                            uint32_t *abstractcs)
{
    if (!groups || groups > SIZE_MAX / 8U || !abstractcs || !poll_limit || (!!read_data == !!write_data))
        return PROBER_STATUS_INVALID_ARGUMENT;
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (!wch_rvswd_data1_available()) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    return dtm_wch_stream(false, true, allow_burst, read_data, write_data, groups * 2U, busy_mask, error_mask, poll_limit, abstractcs);
#else
    const bool write = write_data != NULL;
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_RVSWD_BURST)
    const bool batch = allow_burst && probex_wch_rvswd_can_batch();
#else
    (void)allow_burst;
    const bool batch = false;
#endif
    enum { pairs_per_check = 4U };
    uint8_t pending[pairs_per_check * 8U];
    size_t used = 0U;
    for (size_t group = 0U; group < groups; ++group) {
        const size_t offset = 8U * group;
        uint32_t data[2];
        if (write) {
            data[0] = probex_load_le32(write_data + offset);
            data[1] = probex_load_le32(write_data + offset + 4U);
        }
        /* SRAM AUTOEXEC only. Check each wire ACK, then sticky CMDERR
         * after at most four pairs (32 bytes), including the final short group. */
        const bool poll_status = !batch || (group + 1U) % pairs_per_check == 0U || group + 1U == groups;
        g_dtm_activity_epoch += poll_status ? 3U : 2U;
        probex_status_t status = wch_rvswd_data1_triple(data, write, poll_status ? abstractcs : NULL);
        if (status != PROBER_STATUS_OK)
            return status;
        /* DATA1 starts the next fetch. Publish no bytes from this group
         * until the final status confirms all autoexec operations. */
        if (!write) {
            probex_store_le32(pending + used, data[0]);
            probex_store_le32(pending + used + 4U, data[1]);
            used += 8U;
        }
        if (!poll_status)
            continue;
        for (unsigned poll = 1U; status == PROBER_STATUS_OK && (*abstractcs & busy_mask) && poll < poll_limit; ++poll) {
            ++g_dtm_activity_epoch;
            status = wch_rvswd_exchange(WCH_RVSWD_DMI_ABSTRACTCS, 0U, abstractcs);
        }
        if (status != PROBER_STATUS_OK)
            return status;
        if (*abstractcs & busy_mask)
            return PROBER_STATUS_TIMEOUT;
        if (*abstractcs & error_mask)
            break;
        if (!write) {
            memcpy(read_data + offset + 8U - used, pending, used);
            used = 0U;
        }
    }
    return PROBER_STATUS_OK;
#endif
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_direct_data0_stream(uint8_t *read_data, const uint8_t *write_data, size_t words, bool batch,
                                            uint32_t busy_mask, uint32_t error_mask, unsigned poll_limit,
                                            uint32_t *abstractcs)
{
    debug_transport_status_t transport;
    probex_status_t status = dtm_synchronize_transport(&transport);
    if (status != PROBER_STATUS_OK)
        return status;
    if (!debug_transport_is_direct_dmi(transport.type) || !g_dtm.info.discovered)
        return PROBER_STATUS_INVALID_STATE;

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    const bool sdi = transport.type == DEBUG_TRANSPORT_WCH_SDI;
    if (words > SIZE_MAX / 4U || (!sdi && transport.type != DEBUG_TRANSPORT_WCH_RVSWD)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    return dtm_wch_stream(sdi, sdi && batch, false, read_data, write_data, words, busy_mask, error_mask, poll_limit, abstractcs);
#else
    const bool write = write_data != NULL;
    uint32_t batch_data[WCH_SDI_BATCH_WORDS];
    probex_status_t (*exchange)(uint8_t, uint32_t, uint32_t *);
    if (transport.type == DEBUG_TRANSPORT_WCH_SDI) {
        exchange = wch_sdi_exchange;
    } else
    if (transport.type == DEBUG_TRANSPORT_WCH_RVSWD) {
        exchange = wch_rvswd_exchange;
    } else
    {
        return PROBER_STATUS_INVALID_STATE;
    }
    for (size_t index = 0U; index < words;) {
        uint32_t data = write ? probex_load_le32(write_data + 4U * index) : 0U;
        const uint32_t *result = &data;
        unsigned poll = 0U;
        size_t count = 1U;
        if (batch && transport.type == DEBUG_TRANSPORT_WCH_SDI) {
            count = MIN(words - index, WCH_SDI_BATCH_WORDS);
            status = probex_wch_sdi_data0_batch(write ? NULL : batch_data,
                write ? write_data + 4U * index : NULL, count, abstractcs);
            result = batch_data;
            g_dtm_activity_epoch += count + 1U;
            if (status != PROBER_STATUS_OK)
                return status;
            poll = 1U;
        }
        if (poll == 0U) {
            ++g_dtm_activity_epoch;
            status = exchange(RISCV_DMI_DATA0, data, write ? NULL : &data);
            if (status != PROBER_STATUS_OK)
                return status;
        }
        while ((poll == 0U || (*abstractcs & busy_mask)) && poll < poll_limit) {
            ++poll;
            ++g_dtm_activity_epoch;
            status = exchange(RISCV_DMI_ABSTRACTCS, 0U, abstractcs);
            if (status != PROBER_STATUS_OK)
                return status;
        }
        if (*abstractcs & busy_mask)
            return PROBER_STATUS_TIMEOUT;
        /* The Debug Module layer maps cmderr from the returned status. */
        if (*abstractcs & error_mask)
            return PROBER_STATUS_OK;
        if (read_data) {
            for (size_t i = 0U; i < count; ++i)
                probex_store_le32(read_data + 4U * (index + i), result[i]);
        }
        index += count;
    }
    return PROBER_STATUS_OK;
#endif
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
