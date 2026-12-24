/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "riscv_debug_internal.h"

#if PROBEX_ENABLE_RISCV

#if defined(PROBEX_CJTAG_FRAME_SCAN)
#include "riscv_dtm_internal.h"
#endif


PROBER_DEBUG_RAMFUNC
uint8_t rd_sbaccess_encoding(uint8_t access_size)
{
    switch (access_size) {
    case 1U:
        return 0U;
    case 2U:
        return 1U;
    case 4U:
        return 2U;
    case 8U:
        return 3U;
    default:
        return 0xFFU;
    }
}

PROBER_DEBUG_RAMFUNC
uint32_t rd_sbaccess_support_bit(uint8_t access_size)
{
    switch (access_size) {
    case 1U:
        return SBCS_SBACCESS8;
    case 2U:
        return SBCS_SBACCESS16;
    case 4U:
        return SBCS_SBACCESS32;
    case 8U:
        return SBCS_SBACCESS64;
    default:
        return 0U;
    }
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_wait_sba_ready(uint32_t *sbcs)
{
    uint32_t value = 0U;
    uint32_t poll;
    probex_status_t status;

    for (poll = 0U; poll < RISCV_SBA_POLL_LIMIT; ++poll) {
        status = PROBER_STATUS_UNAVAILABLE;
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
        status = riscv_dtm_sba_control(DMI_DM_SBCS, false, 0U, &value);
#endif
        if (status == PROBER_STATUS_UNAVAILABLE) {
            status = rd_dmi_read(DMI_DM_SBCS, &value);
        }
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((value & SBCS_SBBUSY) == 0U) {
            g_rd_debug.info.sbcs = value;
            g_rd_debug.info.last_sberror = (uint8_t)((value & SBCS_SBERROR_MASK) >> 12);
            if (sbcs != NULL) {
                *sbcs = value;
            }
            return PROBER_STATUS_OK;
        }
    }
    return PROBER_STATUS_TIMEOUT;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_map_sba_error(uint32_t sbcs)
{
    uint8_t error = (uint8_t)((sbcs & SBCS_SBERROR_MASK) >> 12);

    g_rd_debug.info.last_sberror = error;
    switch (error) {
    case 0U:
        break;
    case 1U:
        return PROBER_STATUS_TIMEOUT;
    case 2U:
    case 3U:
        return PROBER_STATUS_INVALID_ARGUMENT;
    case 4U:
        return PROBER_STATUS_UNAVAILABLE;
    case 7U:
    default:
        return PROBER_STATUS_IO_FAULT;
    }
    /* A real system-bus fault must not be hidden by a simultaneous pacing
     * error and then retried. SBBUSYERROR is recoverable only when SBERROR is
     * clear. */
    return ((sbcs & SBCS_SBBUSYERROR) != 0U) ? PROBER_STATUS_BUSY : PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
uint32_t rd_sba_config_value(uint8_t access_size, bool read_on_address, bool autoincrement, bool read_on_data)
{
    return ((uint32_t)rd_sbaccess_encoding(access_size) << SBCS_SBACCESS_SHIFT) | (read_on_address ? SBCS_SBREADONADDR : 0U) |
           (autoincrement ? SBCS_SBAUTOINCREMENT : 0U) | (read_on_data ? SBCS_SBREADONDATA : 0U) | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_rtt_chain_check_ready(uint32_t *sbcs)
{
    if (g_rd_rtt_metadata_ready || (g_rd_rtt_chain_active && g_rd_rtt_chain_status_valid)) {
        g_rd_rtt_metadata_ready = false;
        g_rd_rtt_chain_status_valid = false;
        *sbcs = g_rd_debug.info.sbcs;
        return PROBER_STATUS_OK;
    }
    return rd_wait_sba_ready(sbcs);
}


#ifdef PROBEX_JTAG_FRAME_DMA
static inline bool sba_frame_link(debug_transport_status_t transport)
{
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        return true;
    }
#endif
    return transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
}
#endif

PROBER_DEBUG_COLD_RAMFUNC
static probex_status_t sba_configure_readback(uint32_t config, uint32_t *sbcs)
{
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    const probex_status_t fast = riscv_dtm_sba_control(DMI_DM_SBCS, true, config, sbcs);
    if (fast != PROBER_STATUS_UNAVAILABLE) {
        return fast;
    }
#endif
    riscv_dtm_dmi_pipeline_t pipeline = {0};
    riscv_dtm_dmi_result_t completed;
    probex_status_t status = rd_pipeline_begin(&pipeline);
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_write(&pipeline, DMI_DM_SBCS, config, NULL);
    }
    if (status == PROBER_STATUS_OK) {
        /* Read back the setting while collecting the write ACK. The next
         * operation that can touch target memory is still behind this ACK. */
        status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, NULL);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_finish(&pipeline, &completed);
    }
    if (status != PROBER_STATUS_OK) {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
        return status;
    }
    if (!completed.valid || completed.operation != RISCV_DTM_DMI_OPERATION_READ || completed.address != DMI_DM_SBCS) {
        return PROBER_STATUS_INTERNAL_FAULT;
    }
    *sbcs = completed.data;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t configure_sba(uint8_t access_size, bool read_on_address, bool autoincrement,
                                     bool read_on_data, bool *optional_increment)
{
    uint32_t sbcs;
    uint32_t config;
    uint32_t required;
    uint8_t access = rd_sbaccess_encoding(access_size);
    probex_status_t status;

    if ((access == 0xFFU) || ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(access_size)) == 0U)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    status = rd_rtt_chain_check_ready(&sbcs);
    if (status != PROBER_STATUS_OK) {
        if (optional_increment != NULL) {
            /* No configuration was issued. Leave the previous owner's SBCS alone. */
            *optional_increment = false;
        }
        return status;
    }
    if (((sbcs >> SBCS_SBACCESS_SHIFT) & 7U) != access) {
        status = rd_quiesce_sba((uint32_t)access << SBCS_SBACCESS_SHIFT, &sbcs);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    required = (read_on_address ? SBCS_SBREADONADDR : 0U) | (autoincrement ? SBCS_SBAUTOINCREMENT : 0U) | (read_on_data ? SBCS_SBREADONDATA : 0U);
    config = rd_sba_config_value(access_size, read_on_address, autoincrement, read_on_data);
    if (g_rd_rtt_metadata_configuration || g_rd_rtt_chain_active
#ifdef PROBEX_CJTAG_FRAME_SCAN
        /* Sparse capture arms READONADDR without increment. Collect the
         * configuration ACK and readback in one checked control scan. */
        || (read_on_address && !autoincrement && !read_on_data &&
            debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO)
#endif
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
        /* FILL needs scalar DMI completion handling for a BUSY configuration ACK. */
        || (autoincrement && !read_on_data && !read_on_address && optional_increment == NULL)
#endif
#ifdef PROBEX_JTAG_FRAME_DMA
        || (autoincrement && read_on_address && read_on_data && optional_increment == NULL &&
            sba_frame_link(debug_transport_get_status()))
#endif
    ) {
        status = sba_configure_readback(config, &sbcs);
    } else {
        status = rd_dmi_write(DMI_DM_SBCS, config);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_SBCS, &sbcs);
        }
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    g_rd_debug.info.sbcs = sbcs;
    if (((sbcs >> SBCS_SBACCESS_SHIFT) & 7U) != access) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if ((sbcs & SBCS_AUTONOMOUS_MASK) != required) {
        /* A checked fill can use the verified fixed-address mode directly
         * when the DM ignores SBAUTOINCREMENT. Other writers require it. */
        if (optional_increment == NULL || required != SBCS_SBAUTOINCREMENT ||
            (sbcs & (SBCS_AUTONOMOUS_MASK | SBCS_SBBUSY | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK)) != 0U) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        *optional_increment = false;
    }
    return rd_map_sba_error(sbcs);
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_configure_sba(uint8_t access_size, bool read_on_address, bool autoincrement, bool read_on_data)
{
    return configure_sba(access_size, read_on_address, autoincrement, read_on_data, NULL);
}

static PROBER_DEBUG_COLD_RAMFUNC __attribute__((noinline)) probex_status_t sba_disable_streaming_checked(
    uint8_t access_size, uint32_t sbcs, probex_status_t status)
{
    uint8_t saved_error = g_rd_debug.info.last_sberror;
    uint8_t access = rd_sbaccess_encoding(access_size);
    uint32_t config_mask = SBCS_AUTONOMOUS_MASK | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK | (7U << SBCS_SBACCESS_SHIFT);
    bool needs_config = status == PROBER_STATUS_OK && (sbcs & config_mask) != (uint32_t)access << SBCS_SBACCESS_SHIFT;
    if (needs_config) {
        const uint32_t config = ((uint32_t)access << SBCS_SBACCESS_SHIFT) | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK;
        {
            status = rd_dmi_write(DMI_DM_SBCS, config);
            if (status == PROBER_STATUS_OK)
                status = rd_dmi_read(DMI_DM_SBCS, &sbcs);
        }
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.sbcs = sbcs;
        if ((sbcs & (SBCS_SBBUSY | SBCS_AUTONOMOUS_MASK | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK)) != 0U) {
            status = PROBER_STATUS_IO_FAULT;
        }
    }
    if (status != PROBER_STATUS_OK) {
        rd_invalidate_context();
    }
    if (g_rd_rtt_chain_active) {
        g_rd_rtt_chain_status_valid = status == PROBER_STATUS_OK;
        g_rd_rtt_chain_needs_cleanup = status != PROBER_STATUS_OK;
    }
    g_rd_debug.info.last_sberror = saved_error;
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_disable_sba_streaming(uint8_t access_size)
{
    const uint8_t saved_error = g_rd_debug.info.last_sberror;
    uint32_t sbcs = 0U;
    const probex_status_t status = rd_wait_sba_ready(&sbcs);
    const probex_status_t cleanup = sba_disable_streaming_checked(access_size, sbcs, status);
    g_rd_debug.info.last_sberror = saved_error;
    return cleanup;
}

/* Reuse the caller's SBCS readiness check. Verify that automatic accesses
 * are disabled before handing control back to the caller. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_disable_ready_sba(uint8_t access_size, uint32_t generation)
{
    const uint32_t config = (uint32_t)rd_sbaccess_encoding(access_size) << SBCS_SBACCESS_SHIFT;
    const uint32_t error_mask = SBCS_SBBUSYERROR | SBCS_SBERROR_MASK;
    const uint32_t mask = SBCS_SBBUSY | SBCS_AUTONOMOUS_MASK | error_mask | (7U << SBCS_SBACCESS_SHIFT);
    const debug_transport_status_t before = debug_transport_get_status();
    if (!before.configured || before.generation != generation || probex_transport_protocol_reset_pending()) {
        return PROBER_STATUS_CANCELLED;
    }
    uint32_t sbcs;
    const probex_status_t status = sba_configure_readback(config | error_mask, &sbcs);
    if (status == PROBER_STATUS_OK && (sbcs & mask) == config) {
        g_rd_debug.info.sbcs = sbcs;
        return PROBER_STATUS_OK;
    }
    /* A failed scan can discard DTM discovery without changing the transport
     * generation. Never rediscover a target to finish this transfer. */
    const debug_transport_status_t after = debug_transport_get_status();
    if (!after.configured || after.generation != generation || probex_transport_protocol_reset_pending()) {
        return PROBER_STATUS_CANCELLED;
    }
    if (!riscv_dtm_context_matches(generation)) {
        rd_invalidate_context();
        return PROBER_STATUS_IO_FAULT;
    }
    return rd_disable_sba_streaming(access_size);
}


PROBER_DEBUG_RAMFUNC
probex_status_t rd_write_sba_address(uint64_t address)
{
    probex_status_t status;

    if ((g_rd_debug.info.sbasize < 64U) && ((address >> g_rd_debug.info.sbasize) != 0U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if (g_rd_debug.info.sbasize > 32U) {
        status = rd_dmi_write(DMI_DM_SBADDRESS1, (uint32_t)(address >> 32));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    status = riscv_dtm_sba_control(DMI_DM_SBADDRESS0, true, (uint32_t)address, NULL);
    if (status != PROBER_STATUS_UNAVAILABLE) {
        return status;
    }
#endif
    return rd_dmi_write(DMI_DM_SBADDRESS0, (uint32_t)address);
}

PROBER_DEBUG_RAMFUNC
uint64_t rd_load_le_value(const uint8_t *data, uint8_t width)
{
    uint64_t value = 0U;
    uint8_t i;

    for (i = 0U; i < width; ++i) {
        value |= (uint64_t)data[i] << (8U * i);
    }
    return value;
}

PROBER_DEBUG_RAMFUNC
void rd_store_le_value(uint8_t *data, uint8_t width, uint64_t value)
{
    uint8_t i;

    for (i = 0U; i < width; ++i) {
        data[i] = (uint8_t)(value >> (8U * i));
    }
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_validate_memory_range(uint64_t address, uint8_t access_size, size_t length, size_t maximum_length)
{
    if (rd_sbaccess_encoding(access_size) == 0xFFU) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if ((length == 0U) || (length > maximum_length) || ((length % access_size) != 0U) || !riscv_debug_aligned64(address, access_size)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if ((uint64_t)(length - 1U) > (UINT64_MAX - address)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_validate_memory_request_limit(uint64_t address, uint8_t access_size, const void *data, size_t length, size_t maximum_length)
{
    probex_status_t status = rd_refresh_dm_info();
    if (status != PROBER_STATUS_OK)
        return status;
    return data ? rd_validate_memory_range(address, access_size, length, maximum_length) : PROBER_STATUS_INVALID_ARGUMENT;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_validate_memory_request(uint64_t address, uint8_t access_size, const void *data, size_t length)
{
    return rd_validate_memory_request_limit(address, access_size, data, length, RISCV_DEBUG_MAX_MEMORY_TRANSFER);
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_validate_sba_memory_request(uint64_t address, uint8_t access_size, const void *data, size_t length)
{
    return rd_validate_memory_request(address, access_size, data, length);
}

PROBER_DEBUG_RAMFUNC
bool rd_memory_range_fits_sba(uint64_t address, size_t length)
{
    uint64_t final_address = address + (uint64_t)(length - 1U);

    return (g_rd_debug.info.sbasize >= 64U) || ((final_address >> g_rd_debug.info.sbasize) == 0U);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t read_sba_data(uint8_t access_size, uint64_t *value)
{
    uint32_t low;
    uint32_t high = 0U;
    probex_status_t status;

    if (access_size == 8U) {
        status = rd_dmi_read(DMI_DM_SBDATA1, &high);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    status = rd_dmi_read(DMI_DM_SBDATA0, &low);
    if (status == PROBER_STATUS_OK) {
        *value = (uint64_t)low | ((uint64_t)high << 32);
    }
    return status;
}

/* Strict SBA uses the scalar DMI transaction's pending-completion drain:
 * accepted or transport-uncertain requests are never resubmitted. Only DMI
 * requests proven ignored by a pre-acceptance BUSY capture may be retried.
 * In particular, do not call the legacy streaming or whole-window retry paths. */
PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_memory_exact_sba(uint64_t address, uint8_t access_size, uint8_t *read_data, const uint8_t *write_data, size_t length,
                                             riscv_debug_memory_result_t *result)
{
    uint32_t sbcs, config, generation;
    uint64_t value;
    uint8_t sbasize;
    bool configured = false;
    bool transport_certain = true;
    bool read = read_data != NULL;
    probex_status_t status, cleanup = PROBER_STATUS_OK;

    if (result == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    memset(result, 0, sizeof(*result));
    result->stage = RISCV_DEBUG_MEMORY_STAGE_VALIDATE;
    if (rd_sbaccess_encoding(access_size) == 0xFFU || read == (write_data != NULL) || length == 0U || length > RISCV_DEBUG_MAX_MEMORY_TRANSFER ||
        !riscv_debug_aligned64(length, access_size) || !riscv_debug_aligned64(address, access_size) || (uint64_t)(length - 1U) > UINT64_MAX - address) {
        status = PROBER_STATUS_INVALID_ARGUMENT;
        goto done;
    }
    /* Acquiring a DM clears stale SBA errors and autonomous configuration.
     * Strict requests must not silently recover/reacquire a lost context. */
    debug_transport_status_t transport = debug_transport_get_status();
    if (!g_rd_debug.info.initialized || !transport.configured || transport.generation != g_rd_debug.info.transport_generation ||
        !riscv_dtm_context_matches(transport.generation)) {
        status = PROBER_STATUS_NOT_CONFIGURED;
        goto done;
    }
    generation = transport.generation;
    status = rd_wait_sba_ready(&sbcs);
    if (status != PROBER_STATUS_OK) {
        goto done;
    }
    sbasize = (uint8_t)((sbcs & SBCS_SBASIZE_MASK) >> 5);
    if (((sbcs & SBCS_SBVERSION_MASK) >> 29) != SBCS_SBVERSION_1 || sbasize == 0U || sbasize > 64U || (sbcs & rd_sbaccess_support_bit(access_size)) == 0U ||
        (sbasize < 64U && ((address + length - 1U) >> sbasize) != 0U)) {
        status = PROBER_STATUS_UNAVAILABLE;
        goto done;
    }
    result->stage = RISCV_DEBUG_MEMORY_STAGE_SETUP;
    status = rd_map_sba_error(sbcs);
    if (status != PROBER_STATUS_OK) {
        goto done;
    }
    if ((sbcs & SBCS_AUTONOMOUS_MASK) != 0U) {
        status = PROBER_STATUS_RESOURCE_CONFLICT;
        goto done; /* Do not inherit or recover another owner's active engine. */
    }
    config = ((uint32_t)rd_sbaccess_encoding(access_size) << SBCS_SBACCESS_SHIFT) | (read ? SBCS_SBREADONADDR : 0U);
    configured = true; /* A failed DMI write may nevertheless have executed. */
    {
        status = rd_dmi_write(DMI_DM_SBCS, config);
        if (status == PROBER_STATUS_OK)
            status = rd_dmi_read(DMI_DM_SBCS, &sbcs);
    }
    transport_certain = status == PROBER_STATUS_OK;
    if (status == PROBER_STATUS_OK && (sbcs & SBCS_SBBUSY) != 0U) {
        status = PROBER_STATUS_BUSY;
    }
    if (status == PROBER_STATUS_OK && (sbcs & (SBCS_AUTONOMOUS_MASK | (7UL << SBCS_SBACCESS_SHIFT))) != config) {
        status = PROBER_STATUS_UNAVAILABLE;
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_map_sba_error(sbcs);
    }
    for (size_t offset = 0U; status == PROBER_STATUS_OK && offset < length; offset += access_size) {
        result->stage = RISCV_DEBUG_MEMORY_STAGE_SETUP;
        if (sbasize > 32U) {
            status = rd_dmi_write(DMI_DM_SBADDRESS1, (uint32_t)((address + offset) >> 32));
            if (status != PROBER_STATUS_OK) {
                transport_certain = false;
                break;
            }
        }
        if (read) {
            result->flags |= RISCV_DEBUG_MEMORY_CURRENT_ITEM_MAY_HAVE_TAKEN_EFFECT;
            result->stage = RISCV_DEBUG_MEMORY_STAGE_SUBMIT;
        }
        status = rd_dmi_write(DMI_DM_SBADDRESS0, (uint32_t)(address + offset));
        if (status != PROBER_STATUS_OK) {
            transport_certain = false;
            break;
        }
        if (!read) {
            value = rd_load_le_value(&write_data[offset], access_size);
            if (access_size == 8U) {
                status = rd_dmi_write(DMI_DM_SBDATA1, (uint32_t)(value >> 32));
                if (status != PROBER_STATUS_OK) {
                    transport_certain = false;
                    break;
                }
            }
            result->flags |= RISCV_DEBUG_MEMORY_CURRENT_ITEM_MAY_HAVE_TAKEN_EFFECT;
            result->stage = RISCV_DEBUG_MEMORY_STAGE_SUBMIT;
            status = rd_dmi_write(DMI_DM_SBDATA0, (uint32_t)value);
            if (status != PROBER_STATUS_OK) {
                transport_certain = false;
                break;
            }
        }
        result->stage = RISCV_DEBUG_MEMORY_STAGE_COMPLETION;
        status = rd_wait_sba_ready(&sbcs);
        if (status != PROBER_STATUS_OK) {
            transport_certain = false;
            break;
        }
        status = rd_map_sba_error(sbcs);
        if (status != PROBER_STATUS_OK) {
            break;
        }
        if (read) {
            result->stage = RISCV_DEBUG_MEMORY_STAGE_DATA;
            status = read_sba_data(access_size, &value);
            if (status != PROBER_STATUS_OK) {
                transport_certain = false;
                break;
            }
            rd_store_le_value(&read_data[offset], access_size, value);
        }
        ++result->completed_items;
        result->flags &= ~RISCV_DEBUG_MEMORY_CURRENT_ITEM_MAY_HAVE_TAKEN_EFFECT;
    }
    if (configured) {
        /* No memory access occurs here. Preserve the first error and all SBA
         * W1C diagnostics; never touch SBCS while busy or reacquire a lost DM.
         * Any failed DMI call can have invalidated DTM discovery internally, so
         * skip cleanup instead of letting another scalar call rediscover it. */
        debug_transport_status_t transport = debug_transport_get_status();
        if (!transport_certain || !g_rd_debug.info.initialized || !transport.configured || transport.generation != generation ||
            !riscv_dtm_context_matches(generation)) {
            cleanup = PROBER_STATUS_INVALID_STATE;
        } else {
            cleanup = rd_wait_sba_ready(&sbcs);
            if (cleanup == PROBER_STATUS_OK) {
                const uint32_t neutral = (uint32_t)rd_sbaccess_encoding(access_size) << SBCS_SBACCESS_SHIFT;
                {
                    cleanup = rd_dmi_write(DMI_DM_SBCS, neutral);
                    if (cleanup == PROBER_STATUS_OK)
                        cleanup = rd_dmi_read(DMI_DM_SBCS, &sbcs);
                }
            }
            if (cleanup == PROBER_STATUS_OK && (sbcs & (SBCS_SBBUSY | SBCS_AUTONOMOUS_MASK)) != 0U) {
                cleanup = PROBER_STATUS_IO_FAULT;
            }
        }
        if (cleanup != PROBER_STATUS_OK) {
            result->flags |= RISCV_DEBUG_MEMORY_CLEANUP_UNCERTAIN;
            rd_invalidate_context();
        }
    }
done:
    result->primary_status = (uint8_t)status;
    result->cleanup_status = (uint8_t)cleanup;
    if (status == PROBER_STATUS_OK) {
        result->stage = cleanup == PROBER_STATUS_OK ? RISCV_DEBUG_MEMORY_STAGE_NONE : RISCV_DEBUG_MEMORY_STAGE_CLEANUP;
    }
    return status != PROBER_STATUS_OK ? status : cleanup;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t sba_read_memory_basic_timed(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, uint64_t *issue_cycle)
{
    size_t offset;
    uint32_t sbcs;
    uint64_t value;
    probex_status_t cleanup_status;
    probex_status_t status = rd_configure_sba(access_size, true, false, false);

    if (status != PROBER_STATUS_OK) {
        cleanup_status = rd_disable_sba_streaming(access_size);
        return (cleanup_status == PROBER_STATUS_OK) ? status : cleanup_status;
    }
    if (issue_cycle != NULL) {
        *issue_cycle = rd_region_sample_now();
    }
    for (offset = 0U; (status == PROBER_STATUS_OK) && (offset < length); offset += access_size) {
        status = rd_write_sba_address(address + offset);
        if (status != PROBER_STATUS_OK) {
            status = (status == PROBER_STATUS_UNAVAILABLE) ? PROBER_STATUS_IO_FAULT : status;
            break;
        }
        status = rd_wait_sba_ready(&sbcs);
        if (status != PROBER_STATUS_OK) {
            status = (status == PROBER_STATUS_UNAVAILABLE) ? PROBER_STATUS_IO_FAULT : status;
            break;
        }
        status = rd_map_sba_error(sbcs);
        if (status != PROBER_STATUS_OK) {
            status = (status == PROBER_STATUS_UNAVAILABLE) ? PROBER_STATUS_IO_FAULT : status;
            break;
        }
        status = read_sba_data(access_size, &value);
        if (status != PROBER_STATUS_OK) {
            status = (status == PROBER_STATUS_UNAVAILABLE) ? PROBER_STATUS_IO_FAULT : status;
            break;
        }
        rd_store_le_value(&data[offset], access_size, value);
    }
    cleanup_status = rd_disable_sba_streaming(access_size);
    if ((status == PROBER_STATUS_OK) && (cleanup_status == PROBER_STATUS_OK)) {
        rd_set_last_memory_path(false, RISCV_DEBUG_MEMORY_PATH_SBA_BASIC);
    }
    return (cleanup_status == PROBER_STATUS_OK) ? status : cleanup_status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t sba_read_memory_basic(uint64_t address, uint8_t access_size, uint8_t *data, size_t length)
{
    return sba_read_memory_basic_timed(address, access_size, data, length, NULL);
}


PROBER_DEBUG_RAMFUNC
probex_status_t rd_sba_write_data(uint8_t access_size, uint64_t value)
{
    probex_status_t status;

    if (access_size == 8U) {
        status = rd_dmi_write(DMI_DM_SBDATA1, (uint32_t)(value >> 32));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return rd_dmi_write(DMI_DM_SBDATA0, (uint32_t)value);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t sba_write_memory_basic(uint64_t address, uint8_t access_size, const uint8_t *data,
                                            size_t length, bool increment, size_t *committed)
{
    const uint32_t generation = g_rd_debug.info.transport_generation;
    bool submitted = false;
    uint32_t sbcs;
    probex_status_t status = configure_sba(access_size, false, increment, false, &increment);

    /* Retry a rejected configuration only before SBDATA. */
    if (increment && status == PROBER_STATUS_UNAVAILABLE) {
        increment = false;
        status = rd_configure_sba(access_size, false, false, false);
    }
    /* Keep the verified mode before rd_wait_sba_ready replaces the cached SBCS.
     * An inactive DM can acknowledge writes and return an all-zero status. */
    const uint32_t capability_mask = SBCS_SBVERSION_MASK | SBCS_SBASIZE_MASK;
    const uint32_t capabilities = (SBCS_SBVERSION_1 << 29) | ((uint32_t)g_rd_debug.info.sbasize << 5);
    const uint32_t mode_mask = (7U << SBCS_SBACCESS_SHIFT) | SBCS_AUTONOMOUS_MASK;
    const uint32_t expected = capabilities | (g_rd_debug.info.sbcs & mode_mask);
    for (size_t offset = 0U; status == PROBER_STATUS_OK && offset < length; offset += access_size) {
        if (!increment || offset == 0U) {
            status = rd_write_sba_address(address + offset);
            if (status != PROBER_STATUS_OK) {
                break;
            }
        }
        submitted = true;
        status = rd_sba_write_data(access_size, rd_load_le_value(&data[offset], access_size));
        if (status == PROBER_STATUS_OK) {
            status = rd_wait_sba_ready(&sbcs);
        }
        if (status != PROBER_STATUS_OK) {
            break;
        }
        if ((sbcs & (capability_mask | mode_mask)) != expected) {
            rd_invalidate_context();
            return PROBER_STATUS_IO_FAULT;
        }
        status = rd_map_sba_error(sbcs);
        if (status != PROBER_STATUS_OK) {
            /* The bus is idle even for SBERROR=timeout. Scalar AUTO fallback
             * also needs the sticky error cleared before the next request. */
            if (riscv_dtm_context_matches(generation) && !probex_transport_protocol_reset_pending()) {
                (void)sba_disable_streaming_checked(access_size, sbcs, PROBER_STATUS_OK);
            }
            return status == PROBER_STATUS_UNAVAILABLE ? PROBER_STATUS_IO_FAULT : status;
        }
        if (committed != NULL) {
            *committed = offset + access_size;
        }
    }
    if (status == PROBER_STATUS_OK) {
        rd_set_last_memory_path(true, RISCV_DEBUG_MEMORY_PATH_SBA_BASIC);
        if (increment) {
            status = rd_disable_ready_sba(access_size, generation);
        }
    } else if (status == PROBER_STATUS_TIMEOUT || !riscv_dtm_context_matches(generation) ||
               probex_transport_protocol_reset_pending()) {
        rd_invalidate_context();
    } else if (increment || submitted) {
        /* A transient DMI fault can leave the original DM usable. Check idle
         * once, never replay SBDATA or restart an exhausted busy poll. */
        if (status == PROBER_STATUS_IO_FAULT && g_rd_debug.info.initialized &&
            rd_dmi_read(DMI_DM_SBCS, &sbcs) == PROBER_STATUS_OK &&
            (sbcs & (capability_mask | SBCS_SBBUSY)) == capabilities) {
            (void)sba_disable_streaming_checked(access_size, sbcs, PROBER_STATUS_OK);
        } else {
            rd_invalidate_context();
        }
    }
    return submitted && status == PROBER_STATUS_UNAVAILABLE ? PROBER_STATUS_IO_FAULT : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_memory_sba_checked(uint64_t address, uint8_t access_size, const uint8_t *data,
                                                    size_t length, size_t *committed)
{
    if (committed == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    *committed = 0U;
    const probex_status_t status = rd_validate_sba_memory_request(address, access_size, data, length);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U || !rd_memory_range_fits_sba(address, length)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    /* With two stores the extra SBCS cleanup costs at least one address write. */
    return sba_write_memory_basic(address, access_size, data, length, length > 2U * access_size, committed);
}

static probex_status_t sba_read_memory_pipeline(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, bool *transferred);


static probex_status_t sba_read_memory_stream_burst(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, bool allow_replay, bool *transferred, bool *stream_active,
                                                      bool keep_streaming, bool repeatable_ram, bool read_on_address,
                                                      const uint32_t *wrap_address);

#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
probex_status_t riscv_debug_close_sba_stream(uint32_t generation)
{
    /* USB reset may have been consumed, leaving the old generation disabled. */
    if (!debug_transport_drive_allowed(generation) || probex_transport_protocol_reset_pending()) {
        return PROBER_STATUS_CANCELLED;
    }
    return rd_disable_sba_streaming(4U);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_memory_chunk(uint64_t address, uint8_t access_size, uint8_t *data, size_t length,
                                             bool more, const uint64_t *wrap_address, riscv_debug_sba_read_state_t *state)
{
    const debug_transport_status_t transport = debug_transport_get_status();
    const bool continuing = *state != RISCV_DEBUG_SBA_READ_CLOSED;
    const bool read_on_address = *state != RISCV_DEBUG_SBA_READ_PREFETCHED_WITHOUT_ADDRESS_TRIGGER;
    bool fixed_single_block = false;

    if (!continuing && ((!more && wrap_address == NULL && !fixed_single_block) || access_size != 4U || length < 8U ||
                        transport.type != DEBUG_TRANSPORT_JTAG_GPIO
#ifndef PROBEX_JTAG_SBA_WRITE_CONTINUATION
                        || transport.clock_hz != 50000000U
#endif
                        )) {
        return riscv_debug_read_memory(address, access_size, data, length);
    }
    probex_status_t status = continuing ? PROBER_STATUS_OK : rd_validate_sba_memory_request(address, access_size, data, length);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* SBDATA0 reads one word ahead. Keep that access inside both the request
     * span and the address width supported by this debug module. */
    const bool keep = more && address <= UINT64_MAX - (length + 3U) && rd_memory_range_fits_sba(address, length + 4U);
    const bool wrap = !more && wrap_address != NULL && g_rd_debug.info.sbasize == 32U &&
                      *wrap_address <= UINT32_MAX - 3U && riscv_debug_aligned64(*wrap_address, 4U);
    if (!continuing && !keep && !wrap && !fixed_single_block) {
        return riscv_debug_read_memory(address, access_size, data, length);
    }

    const uint32_t restart = wrap ? (uint32_t)*wrap_address : 0U;
    bool active = continuing;
    bool transferred;
    status = sba_read_memory_stream_burst(address, access_size, data, length, false, &transferred, &active, keep, false,
                                         read_on_address, wrap ? &restart : NULL);
    if (status == PROBER_STATUS_OK) {
        *state = RISCV_DEBUG_SBA_READ_CLOSED;
        if (keep || wrap) {
            *state = read_on_address && !wrap ? RISCV_DEBUG_SBA_READ_PREFETCHED :
                                                RISCV_DEBUG_SBA_READ_PREFETCHED_WITHOUT_ADDRESS_TRIGGER;
        }
        return status;
    }
    *state = RISCV_DEBUG_SBA_READ_CLOSED;
    if (active) {
        const probex_status_t cleanup = riscv_debug_close_sba_stream(transport.generation);
        if (cleanup != PROBER_STATUS_OK) {
            return cleanup;
        }
    }
    /* As for ordinary reads, a pacing error can replay the current whole
     * chunk from its start. The already emitted prefix stays committed. */
    if ((status == PROBER_STATUS_UNAVAILABLE && !transferred) ||
        (!wrap && (status == PROBER_STATUS_BUSY || status == PROBER_STATUS_INVALID_ARGUMENT))) {
        return riscv_debug_read_memory(address, access_size, data, length);
    }
    return status;
}
#endif

static inline probex_status_t sba_read_memory_bounded(uint64_t address, uint8_t access_size, uint8_t *data,
                                                      size_t length, bool repeatable_ram)
{
    bool any_transferred = false;
    /* A BUSY response to SBDATA0 may follow an accepted request that already
     * advanced SBADDRESS. Retry the entire bounded window from its start. */
    for (uint32_t retry = 0U;; ++retry) {
        bool transferred;
        probex_status_t status;
        if (access_size == 4U
        ) {
            status = sba_read_memory_stream_burst(address, access_size, data, length, true, &transferred, NULL,
                                                  false, repeatable_ram, true, NULL);
        } else {
            status = sba_read_memory_pipeline(address, access_size, data, length, &transferred);
        }
        any_transferred |= transferred;
        if (status != PROBER_STATUS_BUSY || retry >= FAST_SBA_BUSY_RETRY_LIMIT)
            return status == PROBER_STATUS_UNAVAILABLE && any_transferred ? PROBER_STATUS_IO_FAULT : status;
    }
}


PROBER_DEBUG_RAMFUNC
probex_status_t rd_sba_read_memory(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, bool repeatable_ram)
{
    probex_status_t status;

    rd_set_last_memory_path(false, RISCV_DEBUG_MEMORY_PATH_FALLBACK);
    if (((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) || ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(access_size)) == 0U) ||
        !rd_memory_range_fits_sba(address, length)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (debug_transport_is_direct_dmi(debug_transport_get_status().type))
        return sba_read_memory_basic(address, access_size, data, length);

    if (length > access_size) {
        status = sba_read_memory_bounded(address, access_size, data, length, repeatable_ram);
        if (status != PROBER_STATUS_UNAVAILABLE) {
            return status;
        }
    }
    /* If explicit pipelining is unavailable, use only fixed-address reads.
     * Never fall back to transparent DMI transactions while read-on-data and
     * autoincrement are active: replaying SBDATA0 after DMI BUSY can skip a
     * target word. */
    return sba_read_memory_basic(address, access_size, data, length);
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_sba_write_memory(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length)
{
    probex_status_t status;

    rd_set_last_memory_path(true, RISCV_DEBUG_MEMORY_PATH_FALLBACK);
    if (((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) || ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(access_size)) == 0U) ||
        !rd_memory_range_fits_sba(address, length)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (debug_transport_is_direct_dmi(debug_transport_get_status().type))
        return sba_write_memory_basic(address, access_size, data, length, false, NULL);

    if (length > access_size) {
        status = rd_sba_write_memory_autoincrement_pipeline(address, access_size, data, length, NULL);
        if (status != PROBER_STATUS_UNAVAILABLE) {
            return status;
        }
    }
    return sba_write_memory_basic(address, access_size, data, length, false, NULL);
}

/* Optimized SBA paths use explicit DMI pipelines so each response is matched
 * to the preceding request. Reads restart a bounded window on DMI BUSY.
 * Writes count only SBDATA requests with SUCCESS responses, validate aggregate
 * SBA status before publishing that prefix, and resume at the first request
 * ignored by sticky DMI BUSY. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_note_pipeline_status(probex_status_t status)
{
    if ((status == PROBER_STATUS_TIMEOUT) || (status == PROBER_STATUS_NOT_CONFIGURED) || (status == PROBER_STATUS_VERSION_MISMATCH)) {
        rd_invalidate_context();
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_pipeline_write(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, uint32_t data, riscv_dtm_dmi_result_t *completed)
{
    return rd_note_pipeline_status(riscv_dtm_dmi_pipeline_write(pipeline, address, data, completed));
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_pipeline_read(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, riscv_dtm_dmi_result_t *completed)
{
    return rd_note_pipeline_status(riscv_dtm_dmi_pipeline_read(pipeline, address, completed));
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_pipeline_begin(riscv_dtm_dmi_pipeline_t *pipeline)
{
    return rd_note_pipeline_status(riscv_dtm_dmi_pipeline_begin(pipeline));
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_pipeline_finish(riscv_dtm_dmi_pipeline_t *pipeline, riscv_dtm_dmi_result_t *completed)
{
    return rd_note_pipeline_status(riscv_dtm_dmi_pipeline_finish(pipeline, completed));
}

PROBER_DEBUG_RAMFUNC
static probex_status_t consume_sba_write_completion(const riscv_dtm_dmi_result_t *completed, uint8_t access_size, size_t length, size_t *committed)
{
    if (!completed->valid) {
        return PROBER_STATUS_OK;
    }
    if (completed->operation != RISCV_DTM_DMI_OPERATION_WRITE) {
        return PROBER_STATUS_INTERNAL_FAULT;
    }
    if (completed->address == DMI_DM_SBDATA1) {
        return (access_size == 8U) ? PROBER_STATUS_OK : PROBER_STATUS_INTERNAL_FAULT;
    }
    if ((completed->address != DMI_DM_SBDATA0) || ((*committed + access_size) > length)) {
        return PROBER_STATUS_INTERNAL_FAULT;
    }
    *committed += access_size;
    return PROBER_STATUS_OK;
}


#if defined(PROBEX_JTAG_FRAME_DMA)
PROBER_DEBUG_RAMFUNC
#endif
static __attribute__((noinline)) probex_status_t sba_write_memory_autoincrement_stream(
    uint64_t address, uint8_t access_size, const uint8_t *data, size_t length,
    size_t *committed_out, bool continuing, bool finish)
{
    size_t committed = 0U;
    size_t accepted_words = 0U;
    uint32_t busy_retries = 0U;
    uint32_t sbcs = 0U;
#if defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION)
    const uint32_t generation = g_rd_debug.info.transport_generation;
#endif
    probex_status_t status = continuing ? PROBER_STATUS_OK : rd_configure_sba(access_size, false, true, false);

    if (committed_out != NULL) {
        *committed_out = 0U;
    }
    if (status == PROBER_STATUS_OK && !continuing) {
        status = rd_write_sba_address(address);
    }
    while ((status == PROBER_STATUS_OK) && (committed < length)) {
        accepted_words = 0U;
        const uint8_t *source = data + committed;
        size_t remaining_words = (length - committed) / access_size;
        sbcs = SBCS_SBBUSY;
        const probex_status_t stream_status = riscv_dtm_dmi_stream_write32_progress(
            DMI_DM_SBDATA0, source, remaining_words, &accepted_words, &sbcs);

        if (accepted_words > remaining_words) {
            status = PROBER_STATUS_INTERNAL_FAULT;
            break;
        }
        if ((stream_status != PROBER_STATUS_OK) && (stream_status != PROBER_STATUS_BUSY)) {
            status = stream_status;
            break;
        }

        /* DMI SUCCESS means the Debug Module accepted each counted SBDATA0
         * request. Wait for the system-bus engine and validate its aggregate
         * status before publishing that prefix as target-committed. */
        if ((sbcs & SBCS_SBBUSY) != 0U) {
            status = rd_wait_sba_ready(&sbcs);
        } else {
            g_rd_debug.info.sbcs = sbcs;
            g_rd_debug.info.last_sberror = (uint8_t)((sbcs & SBCS_SBERROR_MASK) >> 12);
        }
        if (status != PROBER_STATUS_OK) {
            break;
        }
        if ((sbcs & SBCS_SBERROR_MASK) != 0U) {
            status = rd_map_sba_error(sbcs);
            break;
        }
        if ((sbcs & SBCS_SBBUSYERROR) != 0U) {
            /* The spec says an access attempted while sbbusy is set is not
             * performed, but does not identify its position in this burst.
             * Never classify that ambiguous prefix as recoverable BUSY. */
            status = PROBER_STATUS_IO_FAULT;
            break;
        }

        committed += accepted_words * access_size;
        if (committed_out != NULL) {
            *committed_out = committed;
        }
        if (stream_status == PROBER_STATUS_OK) {
            if (accepted_words != remaining_words) {
                status = PROBER_STATUS_INTERNAL_FAULT;
            }
            busy_retries = 0U;
            continue;
        }

        if (busy_retries++ >= FAST_SBA_BUSY_RETRY_LIMIT) {
            status = PROBER_STATUS_BUSY;
            break;
        }
        status = rd_configure_sba(access_size, false, true, false);
        if (status == PROBER_STATUS_OK) {
            status = rd_write_sba_address(address + committed);
        }
    }

    if (finish || status != PROBER_STATUS_OK) {
        probex_status_t cleanup_status;
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
        if (status == PROBER_STATUS_OK && committed == length && access_size == 4U) {
            cleanup_status = rd_disable_ready_sba(access_size, generation);
        } else
#endif
            cleanup_status = rd_disable_sba_streaming(access_size);
        if (cleanup_status != PROBER_STATUS_OK)
            status = cleanup_status;
    }
    /* An aggregate SBA error can hide stores already accepted by the DM.
     * Never let the caller replay that burst through a fallback writer. */
    if (status == PROBER_STATUS_UNAVAILABLE && (committed != 0U || accepted_words != 0U)) {
        status = PROBER_STATUS_IO_FAULT;
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_SBA_AUTOINCREMENT;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_sba_write_memory_autoincrement_stream32(uint64_t address, const uint8_t *data, size_t length,
                                                          size_t *committed_out, bool continuing, bool finish)
{
    return sba_write_memory_autoincrement_stream(address, 4U, data, length, committed_out, continuing, finish);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_memory_stream_chunk(uint64_t address, uint8_t access_size, const uint8_t *data,
                                                      size_t length, size_t *committed, uint64_t remaining,
                                                      bool *continuing)
{
    if (committed == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    *committed = 0U;
    if (continuing == NULL || data == NULL || remaining < length) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    const bool open = *continuing;
#else
    const bool open = false;
#endif
    const bool more = remaining > length;
    probex_status_t status = open ?
        rd_validate_memory_range(address, access_size, length, RISCV_DEBUG_MAX_MEMORY_TRANSFER) :
        rd_validate_sba_memory_request(address, access_size, data, length);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* Check the immutable window end before even a scalar first fragment can
     * write. An armed stream already passed this check. */
    const bool sba = (g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) != 0U;
    if (!open && more && sba && (remaining - 1U > UINT64_MAX - address ||
                                 !rd_memory_range_fits_sba(address + (remaining - 1U), 1U))) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    if (open || (more && sba && access_size == 4U && length > 4U &&
                 debug_transport_get_status().type == DEBUG_TRANSPORT_JTAG_GPIO)) {
        status = rd_sba_write_memory_autoincrement_stream32(address, data, length, committed, open, !more);
        *continuing = status == PROBER_STATUS_OK && more;
        if (open || status != PROBER_STATUS_UNAVAILABLE || *committed != 0U) {
            return status;
        }
    }
#endif
    if (length == access_size) {
        status = riscv_debug_write_memory(address, access_size, data, length);
        *committed = (status == PROBER_STATUS_OK) ? length : 0U;
        return status;
    }
    /* Only the response-tracked writer can report the confirmed prefix after DMI BUSY. */
    return rd_sba_write_memory_autoincrement_pipeline(address, access_size, data, length, committed);
}

PROBER_DEBUG_COLD_RAMFUNC
static __attribute__((noinline)) probex_status_t sba_write_memory_autoincrement_pipeline32_checked(uint64_t address, const uint8_t *data, size_t length, size_t *committed_out)
{
    riscv_dtm_dmi_pipeline_t pipeline = { 0 };
    riscv_dtm_dmi_result_t completed;
    size_t committed = 0U;
    size_t pending_end = 0U;
    uint32_t busy_retries = 0U;
    uint32_t sbcs = 0U;
    bool transferred = false;
    probex_status_t cleanup_status;
    probex_status_t status = rd_configure_sba(4U, false, true, false);

    if (status == PROBER_STATUS_OK) {
        status = rd_write_sba_address(address);
    }
    while ((status == PROBER_STATUS_OK) && (committed < length)) {
        uint32_t value = (uint32_t)rd_load_le_value(&data[committed], 4U);

        status = rd_pipeline_begin(&pipeline);
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_write(&pipeline, DMI_DM_SBDATA0, value, &completed);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, &completed);
            if (status == PROBER_STATUS_OK) {
                pending_end = committed;
                status = consume_sba_write_completion(&completed, 4U, length, &pending_end);
                if ((status == PROBER_STATUS_OK) && (pending_end != (committed + 4U))) {
                    status = PROBER_STATUS_INTERNAL_FAULT;
                }
                transferred = pending_end == (committed + 4U);
            }
        }

        while (status == PROBER_STATUS_OK) {
            if (pending_end == length) {
                status = rd_pipeline_finish(&pipeline, &completed);
            } else {
                value = (uint32_t)rd_load_le_value(&data[pending_end], 4U);
                status = rd_pipeline_write(&pipeline, DMI_DM_SBDATA0, value, &completed);
            }
            if (status != PROBER_STATUS_OK) {
                break;
            }
            if (!completed.valid || (completed.operation != RISCV_DTM_DMI_OPERATION_READ) || (completed.address != DMI_DM_SBCS)) {
                status = PROBER_STATUS_INTERNAL_FAULT;
                break;
            }
            sbcs = completed.data;
            g_rd_debug.info.sbcs = sbcs;
            if ((sbcs & SBCS_SBBUSY) != 0U) {
                status = PROBER_STATUS_BUSY;
                break;
            }
            status = rd_map_sba_error(sbcs);
            if (status != PROBER_STATUS_OK) {
                break;
            }

            committed = pending_end;
            busy_retries = 0U;
            if (committed == length) {
                break;
            }

            /* The SBDATA0 request submitted above is now pending. Submit its
             * SBCS read while collecting that data request's DMI response. */
            status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, &completed);
            if (status == PROBER_STATUS_OK) {
                pending_end = committed;
                status = consume_sba_write_completion(&completed, 4U, length, &pending_end);
                if ((status == PROBER_STATUS_OK) && (pending_end != (committed + 4U))) {
                    status = PROBER_STATUS_INTERNAL_FAULT;
                }
                if (pending_end == (committed + 4U)) {
                    transferred = true;
                }
            }
        }

        if ((status != PROBER_STATUS_OK) && pipeline.active) {
            riscv_dtm_dmi_pipeline_abort(&pipeline);
        }
        /* If BUSY belongs to the SBCS read, the preceding SBDATA0 write has
         * already returned DMI SUCCESS. Recover only the side-effect-free
         * status read; replaying SBDATA0 could duplicate an MMIO effect. */
        if ((status == PROBER_STATUS_BUSY) && (pending_end == (committed + 4U))) {
            status = rd_wait_sba_ready(&sbcs);
            if (status == PROBER_STATUS_OK) {
                status = rd_map_sba_error(sbcs);
            }
            if (status == PROBER_STATUS_OK) {
                committed = pending_end;
                busy_retries = 0U;
                continue;
            }
        }
        if ((status == PROBER_STATUS_BUSY) && (busy_retries++ < FAST_SBA_BUSY_RETRY_LIMIT)) {
            status = rd_configure_sba(4U, false, true, false);
            if (status == PROBER_STATUS_OK) {
                status = rd_write_sba_address(address + committed);
            }
        }
    }

    cleanup_status = rd_disable_sba_streaming(4U);
    if (cleanup_status != PROBER_STATUS_OK) {
        status = cleanup_status;
    }
    if ((status == PROBER_STATUS_UNAVAILABLE) && transferred) {
        status = PROBER_STATUS_IO_FAULT;
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_SBA_AUTOINCREMENT;
    }
    if (committed_out != NULL) {
        *committed_out = committed;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t sba_write_memory_autoincrement_pipeline32(uint64_t address, const uint8_t *data, size_t length, size_t *committed_out)
{
    size_t committed = 0U;
    probex_status_t status = rd_sba_write_memory_autoincrement_stream32(address, data, length, &committed, false, true);

    if ((status != PROBER_STATUS_UNAVAILABLE) || (committed != 0U)) {
        if (status == PROBER_STATUS_OK) {
            rd_set_last_memory_path(true, RISCV_DEBUG_MEMORY_PATH_SBA_STREAM);
        }
        if (committed_out != NULL) {
            *committed_out = committed;
        }
        return status;
    }
    status = sba_write_memory_autoincrement_pipeline32_checked(address, data, length, committed_out);
    if (status == PROBER_STATUS_OK) {
        rd_set_last_memory_path(true, RISCV_DEBUG_MEMORY_PATH_SBA_PIPELINE);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_sba_write_memory_autoincrement_pipeline(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length, size_t *committed_out)
{
    riscv_dtm_dmi_pipeline_t pipeline = { 0 };
    riscv_dtm_dmi_result_t completed;
    size_t committed = 0U;
    uint32_t busy_retries = 0U;
    uint32_t sbcs = 0U;
    bool transferred = false;
    probex_status_t cleanup_status;
    probex_status_t status;

    if (((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) || ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(access_size)) == 0U) ||
        !rd_memory_range_fits_sba(address, length) || (length <= access_size)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (committed_out != NULL) {
        *committed_out = 0U;
    }
    if (access_size == 4U) {
        return sba_write_memory_autoincrement_pipeline32(address, data, length, committed_out);
    }

    status = rd_configure_sba(access_size, false, true, false);
    if (status == PROBER_STATUS_OK) {
        status = rd_write_sba_address(address);
    }
    while ((status == PROBER_STATUS_OK) && (committed < length)) {
        size_t candidate = committed;
        uint64_t value = rd_load_le_value(&data[committed], access_size);

        status = rd_pipeline_begin(&pipeline);
        if ((status == PROBER_STATUS_OK) && (access_size == 8U)) {
            status = rd_pipeline_write(&pipeline, DMI_DM_SBDATA1, (uint32_t)(value >> 32U), &completed);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_write(&pipeline, DMI_DM_SBDATA0, (uint32_t)value, &completed);
            if (status == PROBER_STATUS_OK) {
                status = consume_sba_write_completion(&completed, access_size, length, &candidate);
            }
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, &completed);
            if (status == PROBER_STATUS_OK) {
                status = consume_sba_write_completion(&completed, access_size, length, &candidate);
                if ((status == PROBER_STATUS_OK) && (candidate != (committed + access_size))) {
                    status = PROBER_STATUS_INTERNAL_FAULT;
                }
                if (candidate == (committed + access_size)) {
                    transferred = true;
                }
            }
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_finish(&pipeline, &completed);
            if (status == PROBER_STATUS_OK) {
                if (!completed.valid || (completed.operation != RISCV_DTM_DMI_OPERATION_READ) || (completed.address != DMI_DM_SBCS)) {
                    status = PROBER_STATUS_INTERNAL_FAULT;
                } else {
                    sbcs = completed.data;
                    g_rd_debug.info.sbcs = sbcs;
                }
            }
        } else if (pipeline.active) {
            riscv_dtm_dmi_pipeline_abort(&pipeline);
        }

        /* A BUSY completion for the SBCS read occurs only after SBDATA itself
         * returned SUCCESS. Recover that side-effect-free status read without
         * replaying the accepted data request. */
        if ((status == PROBER_STATUS_BUSY) && (candidate == (committed + access_size))) {
            status = rd_wait_sba_ready(&sbcs);
        }
        if ((status == PROBER_STATUS_OK) && ((sbcs & SBCS_SBBUSY) != 0U)) {
            status = rd_wait_sba_ready(&sbcs);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_map_sba_error(sbcs);
        }
        if (status == PROBER_STATUS_OK) {
            committed = candidate;
            busy_retries = 0U;
            continue;
        }
        if (status == PROBER_STATUS_BUSY) {
            if (busy_retries++ >= FAST_SBA_BUSY_RETRY_LIMIT) {
                break;
            }
            /* The BUSY response belongs to the preceding request. The request
             * shifted in while that response was captured is ignored by the
             * sticky DMI BUSY state. Re-arm SBA at the first request that did
             * not return SUCCESS; this also safely rewrites an operation whose
             * completion was ambiguous at the transport boundary. */
            status = rd_configure_sba(access_size, false, true, false);
            if (status == PROBER_STATUS_OK) {
                status = rd_write_sba_address(address + committed);
            }
        }
    }

    if ((status == PROBER_STATUS_OK) && (committed != length)) {
        status = PROBER_STATUS_INTERNAL_FAULT;
    }
    cleanup_status = rd_disable_sba_streaming(access_size);
    if (cleanup_status != PROBER_STATUS_OK) {
        status = cleanup_status;
    }
    if ((status == PROBER_STATUS_UNAVAILABLE) && transferred) {
        status = PROBER_STATUS_IO_FAULT;
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_SBA_AUTOINCREMENT;
        rd_set_last_memory_path(true, RISCV_DEBUG_MEMORY_PATH_SBA_PIPELINE);
    }
    if (committed_out != NULL) {
        *committed_out = committed;
    }
    return status;
}

typedef struct sba_pipeline_read_state {
    uint32_t offset;
    uint32_t high;
    uint32_t sbcs;
    bool got_sbcs;
    uint8_t reserved[3];
} sba_pipeline_read_state_t;

PROBER_LAYOUT_ASSERT_SIZE(sba_pipeline_read_state_t, 16U);
PROBER_LAYOUT_ASSERT_ALIGN(sba_pipeline_read_state_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(sba_pipeline_read_state_t, got_sbcs, 12U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(sba_pipeline_read_state_t, reserved);

PROBER_DEBUG_COLD_RAMFUNC
static probex_status_t consume_sba_pipeline_result(const riscv_dtm_dmi_result_t *completed, uint8_t access_size, uint8_t *data, size_t length,
                                                   sba_pipeline_read_state_t *state)
{
    uint64_t value;

    if (!completed->valid || (completed->operation != RISCV_DTM_DMI_OPERATION_READ)) {
        return PROBER_STATUS_OK;
    }
    switch (completed->address) {
    case DMI_DM_SBDATA1:
        if (access_size != 8U) {
            return PROBER_STATUS_INTERNAL_FAULT;
        }
        state->high = completed->data;
        return PROBER_STATUS_OK;
    case DMI_DM_SBDATA0:
        if ((state->offset + access_size) > length) {
            return PROBER_STATUS_INTERNAL_FAULT;
        }
        value = (uint64_t)completed->data | ((uint64_t)state->high << 32);
        rd_store_le_value(&data[state->offset], access_size, value);
        state->offset += access_size;
        state->high = 0U;
        return PROBER_STATUS_OK;
    case DMI_DM_SBCS:
        state->sbcs = completed->data;
        state->got_sbcs = true;
        g_rd_debug.info.sbcs = completed->data;
        return PROBER_STATUS_OK;
    default:
        return PROBER_STATUS_INTERNAL_FAULT;
    }
}

PROBER_DEBUG_COLD_RAMFUNC
static probex_status_t submit_sba_pipeline_read(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, riscv_dtm_dmi_result_t *completed, uint8_t access_size,
                                                uint8_t *data, size_t length, sba_pipeline_read_state_t *state)
{
    probex_status_t status = rd_pipeline_read(pipeline, address, completed);

    if (status == PROBER_STATUS_OK) {
        status = consume_sba_pipeline_result(completed, access_size, data, length, state);
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
static probex_status_t submit_sba_pipeline_write(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, uint32_t value, riscv_dtm_dmi_result_t *completed,
                                                 uint8_t access_size, uint8_t *data, size_t length, sba_pipeline_read_state_t *state)
{
    probex_status_t status = rd_pipeline_write(pipeline, address, value, completed);

    if (status == PROBER_STATUS_OK) {
        status = consume_sba_pipeline_result(completed, access_size, data, length, state);
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
static probex_status_t finish_sba_read_pipeline(riscv_dtm_dmi_pipeline_t *pipeline, riscv_dtm_dmi_result_t *completed, uint8_t access_size, uint8_t *data,
                                                size_t length, sba_pipeline_read_state_t *state)
{
    probex_status_t status = rd_pipeline_finish(pipeline, completed);

    if (status == PROBER_STATUS_OK) {
        status = consume_sba_pipeline_result(completed, access_size, data, length, state);
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
static probex_status_t rtt_read_issue_address(uint32_t address, uint32_t *sbcs)
{
#ifdef PROBEX_CJTAG_FRAME_SCAN
    const uint64_t tx[3] = {DMI_FIXED_WRITE(DMI_DM_SBADDRESS0) | ((uint64_t)address << 2U),
                            DMI_FIXED_READ(DMI_DM_SBCS), 0U};
    uint64_t rx[3];
    const probex_status_t batched = dtm_cjtag_control(tx, rx, 3U);
    if (batched != PROBER_STATUS_UNAVAILABLE) {
        if (batched != PROBER_STATUS_OK) {
            return batched;
        }
        *sbcs = (uint32_t)(rx[2] >> 2U);
        return (*sbcs & SBCS_SBBUSY) ? rd_wait_sba_ready(sbcs) : PROBER_STATUS_OK;
    }
#endif
    riscv_dtm_dmi_pipeline_t pipeline = {0};
    riscv_dtm_dmi_result_t completed;
    probex_status_t status = rd_pipeline_begin(&pipeline);
    if (status == PROBER_STATUS_OK)
        status = rd_pipeline_write(&pipeline, DMI_DM_SBADDRESS0, address, NULL);
    /* SBA configuration was checked already. The next operation is only
     * an SBCS poll and cannot touch memory or consume the first word. */
    if (status == PROBER_STATUS_OK)
        status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, NULL);
    if (status == PROBER_STATUS_OK)
        status = rd_pipeline_finish(&pipeline, &completed);
    if (status != PROBER_STATUS_OK) {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
        return status;
    }
    if (!completed.valid || completed.operation != RISCV_DTM_DMI_OPERATION_READ || completed.address != DMI_DM_SBCS)
        return PROBER_STATUS_INTERNAL_FAULT;
    *sbcs = completed.data;
    return (*sbcs & SBCS_SBBUSY) != 0U ? rd_wait_sba_ready(sbcs) : PROBER_STATUS_OK;
}

#ifdef PROBEX_JTAG_FRAME_DMA
/* A short explicit USB transfer owns the scanner only for this request.
 * Use the final SBCS scan to collect the last data ACK, including for a
 * single write. Never consume the last read with SBREADONDATA enabled. */
static probex_status_t short_sba_payload(uint8_t *out, const uint8_t *in, size_t words, uint32_t *sbcs)
{
#ifdef PROBEX_CJTAG_FRAME_SCAN
    /* The address and mode have already been acknowledged. Read-on-data
     * is disabled by short_sba_run before its separate final read. */
    if (debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO && words <= 16U) {
        uint64_t tx[18], rx[18];
        for (size_t i = 0U; i < words; ++i) {
            tx[i] = in ? DMI_FIXED_WRITE(DMI_DM_SBDATA0) | ((uint64_t)probex_load_le32(in + 4U * i) << 2U)
                       : DMI_FIXED_READ(DMI_DM_SBDATA0);
        }
        tx[words] = DMI_FIXED_READ(DMI_DM_SBCS);
        tx[words + 1U] = 0U;
        probex_status_t rc = dtm_cjtag_control(tx, rx, words + 2U);
        if (rc != PROBER_STATUS_UNAVAILABLE) {
            if (rc != PROBER_STATUS_OK) {
                return rc;
            }
            *sbcs = (uint32_t)(rx[words + 1U] >> 2U);
            if (*sbcs & SBCS_SBBUSY) {
                rc = rd_wait_sba_ready(sbcs);
            }
            if (rc == PROBER_STATUS_OK) {
                rc = rd_map_sba_error(*sbcs);
            }
            if (out && rc == PROBER_STATUS_OK) {
                for (size_t i = 0U; i < words; ++i) {
                    probex_store_le32(out + 4U * i, (uint32_t)(rx[i + 1U] >> 2U));
                }
            }
            return rc;
        }
    }
#endif
    riscv_dtm_dmi_pipeline_t pipe = {0};
    riscv_dtm_dmi_result_t result;
    probex_status_t status = rd_pipeline_begin(&pipe);
    for (size_t i = 0U; i < words && status == PROBER_STATUS_OK; ++i) {
        if (in != NULL) {
            status = rd_pipeline_write(&pipe, DMI_DM_SBDATA0, probex_load_le32(in + 4U * i), NULL);
        } else {
            status = rd_pipeline_read(&pipe, DMI_DM_SBDATA0, &result);
            if (i != 0U && status == PROBER_STATUS_OK) {
                probex_store_le32(out + 4U * (i - 1U), result.data);
            }
        }
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_read(&pipe, DMI_DM_SBCS, &result);
    }
    if (status == PROBER_STATUS_OK) {
        if (out != NULL) {
            probex_store_le32(out + 4U * (words - 1U), result.data);
        }
        status = rd_pipeline_finish(&pipe, &result);
    }
    if (status != PROBER_STATUS_OK) {
        riscv_dtm_dmi_pipeline_abort(&pipe);
        return status;
    }
    *sbcs = result.data;
    if ((*sbcs & SBCS_SBBUSY) != 0U) {
        status = rd_wait_sba_ready(sbcs);
    }
    return status == PROBER_STATUS_OK ? rd_map_sba_error(*sbcs) : status;
}

static probex_status_t short_sba_run(uint32_t address, uint8_t *out, const uint8_t *in, size_t length,
                                     uint32_t sbcs, uint32_t generation)
{
    const bool read = out != NULL;
    const bool multi = length > 4U;
    const uint32_t mode = SBCS_AUTONOMOUS_MASK | (7U << SBCS_SBACCESS_SHIFT);
    const uint32_t config = rd_sba_config_value(4U, read, multi, read && multi);
    probex_status_t status = PROBER_STATUS_OK;
    bool address_done = false;
    if ((sbcs & mode) != (config & mode)) {
#ifdef PROBEX_CJTAG_FRAME_SCAN
        /* Both the checked old mode and the requested write mode have
         * SBREADONADDR clear. Setting SBADDRESS cannot start a transfer.
         * Gate all SBDATA writes on both the readback and the address ACK. */
        if (!read && !(sbcs & SBCS_SBREADONADDR) && debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
            const uint64_t tx[] = {DMI_FIXED_WRITE(DMI_DM_SBCS) | ((uint64_t)config << 2U),
                                   DMI_FIXED_READ(DMI_DM_SBCS),
                                   DMI_FIXED_WRITE(DMI_DM_SBADDRESS0) | ((uint64_t)address << 2U), 0U};
            uint64_t rx[4];
            status = dtm_cjtag_control(tx, rx, 4U);
            if (status == PROBER_STATUS_OK) {
                sbcs = (uint32_t)(rx[2] >> 2U);
                address_done = true;
            }
        }
#endif
        if (!address_done && (status == PROBER_STATUS_OK || status == PROBER_STATUS_UNAVAILABLE)) {
            status = sba_configure_readback(config, &sbcs);
        }
        if (status == PROBER_STATUS_OK && ((sbcs & mode) != (config & mode) ||
            (sbcs & (SBCS_SBBUSY | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK)) != 0U)) {
            status = PROBER_STATUS_IO_FAULT;
        }
    }
    if (status == PROBER_STATUS_OK && !address_done) {
        if (read) {
            status = rtt_read_issue_address(address, &sbcs);
            if (status == PROBER_STATUS_OK) {
                status = rd_map_sba_error(sbcs);
            }
        } else {
            /* Require a positive address ACK before submitting any store. */
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
            status = riscv_dtm_sba_control(DMI_DM_SBADDRESS0, true, address, NULL);
            /* The fixed control path declines long idle intervals before issuing any scan. */
            if (status == PROBER_STATUS_UNAVAILABLE) {
                status = rd_dmi_write(DMI_DM_SBADDRESS0, address);
            }
#else
            status = rd_dmi_write(DMI_DM_SBADDRESS0, address);
#endif
        }
    }
    if (status == PROBER_STATUS_OK && !read && length / 4U >= RISCV_DTM_SBA_PACKET_DMA_WORDS &&
        debug_transport_get_status().type == DEBUG_TRANSPORT_JTAG_GPIO) {
        /* DMA returns the accepted prefix. Never replay a partial store.
         * An unaligned source may use the scalar stream without an SBCS tail. */
        size_t accepted = 0U;
        sbcs = SBCS_SBBUSY;
        status = riscv_dtm_dmi_stream_write32_progress(DMI_DM_SBDATA0, in, length / 4U, &accepted, &sbcs);
        if (status == PROBER_STATUS_OK && accepted != length / 4U) {
            status = PROBER_STATUS_IO_FAULT;
        }
        if (status == PROBER_STATUS_OK && (sbcs & SBCS_SBBUSY) != 0U) {
            status = rd_wait_sba_ready(&sbcs);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_map_sba_error(sbcs);
        }
    } else if (status == PROBER_STATUS_OK && (!read || multi)) {
        status = short_sba_payload(out, in, length / 4U - (read ? 1U : 0U), &sbcs);
    }
    if (status != PROBER_STATUS_OK) {
        if (riscv_dtm_context_matches(generation) && !probex_transport_protocol_reset_pending()) {
            const probex_status_t cleanup = rd_disable_sba_streaming(4U);
            if (cleanup != PROBER_STATUS_OK) {
                return cleanup;
            }
        } else {
            rd_invalidate_context();
        }
        return status;
    }
    g_rd_debug.info.sbcs = sbcs;
    if (multi || read) {
        status = rd_disable_ready_sba(4U, generation);
    }
    if (read && status == PROBER_STATUS_OK) {
        status = short_sba_payload(out + length - 4U, NULL, 1U, &sbcs);
        if (status == PROBER_STATUS_OK) {
            g_rd_debug.info.sbcs = sbcs;
        }
    }
    return status;
}

probex_status_t riscv_debug_packet_sba32(uint64_t address, uint8_t *out, const uint8_t *in, size_t length)
{
    const debug_transport_status_t link = debug_transport_get_status();
    riscv_dtm_info_t dtm;
    if ((out == NULL) == (in == NULL) || length == 0U || (length & 3U) != 0U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    /* The active transport already validated the clock against the board bitmap. */
    if (length <= 64U && sba_frame_link(link) && link.clock_hz != 0U &&
        g_rd_debug.info.initialized && g_rd_debug.info.sbasize == 32U &&
        (g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) != 0U &&
        (g_rd_debug.info.sbaccess_mask & SBCS_SBACCESS32) != 0U &&
        g_rd_debug.info.transport_generation == link.generation && riscv_dtm_context_matches(link.generation) &&
        !riscv_dtm_packed_scope_active() && riscv_dtm_get_info(&dtm) == PROBER_STATUS_OK &&
        dtm.idcode == 0x1000563dU && dtm.dtmcs == 0x7071U && rd_memory_range_fits_sba(address, length) &&
        rd_validate_memory_range(address, 4U, length, RISCV_DEBUG_MAX_MEMORY_TRANSFER) == PROBER_STATUS_OK) {
        riscv_dtm_packed_scope_begin(true);
        if (riscv_dtm_packed_scope_active()) {
            uint32_t control, sbcs;
            probex_status_t status = rd_rtt_read_and_check(DMI_DM_DMCONTROL, &control, &sbcs, 0U);
            if (status == PROBER_STATUS_OK && (control & DMCONTROL_DMACTIVE) != 0U &&
                (sbcs & (SBCS_SBBUSY | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK | SBCS_AUTONOMOUS_MASK |
                         (7U << SBCS_SBACCESS_SHIFT))) == (2U << SBCS_SBACCESS_SHIFT)) {
                status = short_sba_run((uint32_t)address, out, in, length, sbcs, link.generation);
                riscv_dtm_packed_scope_end();
                rd_set_last_memory_path(in != NULL, RISCV_DEBUG_MEMORY_PATH_SBA_PIPELINE);
                return status;
            }
            if (status != PROBER_STATUS_OK) {
                riscv_dtm_packed_scope_end();
                return status;
            }
        }
        riscv_dtm_packed_scope_end();
    }
    /* Decline only before any address or data request. */
    return out != NULL ? riscv_debug_read_memory_sba(address, 4U, out, length)
                       : riscv_debug_write_memory_sba(address, 4U, in, length);
}
#endif

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t rd_rtt_read_and_check(uint32_t address, uint32_t *value, uint32_t *sbcs, uint32_t close_config)
{
#ifdef PROBEX_CJTAG_FRAME_SCAN
    const uint64_t tx[4] = {DMI_FIXED_WRITE(DMI_DM_SBCS) | ((uint64_t)close_config << 2U),
                            DMI_FIXED_READ(address), DMI_FIXED_READ(DMI_DM_SBCS), 0U};
    uint64_t rx[4];
    const unsigned skip = close_config ? 0U : 1U;
    const probex_status_t batched = dtm_cjtag_control(tx + skip, rx + skip, 4U - skip);
    if (batched != PROBER_STATUS_UNAVAILABLE) {
        if (batched == PROBER_STATUS_OK) {
            *value = (uint32_t)(rx[2] >> 2U);
            *sbcs = (uint32_t)(rx[3] >> 2U);
        }
        return batched;
    }
#endif
    riscv_dtm_dmi_pipeline_t pipeline = {0};
    riscv_dtm_dmi_result_t completed;
    probex_status_t status = rd_pipeline_begin(&pipeline);
    if (status == PROBER_STATUS_OK && close_config != 0U) {
        status = rd_pipeline_write(&pipeline, DMI_DM_SBCS, close_config, NULL);
    }
    if (status == PROBER_STATUS_OK)
        status = rd_pipeline_read(&pipeline, address, NULL);
    if (status == PROBER_STATUS_OK) {
        /* The DMI capture checks the close ACK before issuing the read. */
        status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, &completed);
        if (status == PROBER_STATUS_OK) {
            if (!completed.valid || completed.operation != RISCV_DTM_DMI_OPERATION_READ || completed.address != address)
                status = PROBER_STATUS_INTERNAL_FAULT;
            else
                *value = completed.data;
        }
    }
    if (status == PROBER_STATUS_OK)
        status = rd_pipeline_finish(&pipeline, &completed);
    if (status != PROBER_STATUS_OK) {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
        return status;
    }
    if (!completed.valid || completed.operation != RISCV_DTM_DMI_OPERATION_READ || completed.address != DMI_DM_SBCS)
        return PROBER_STATUS_INTERNAL_FAULT;
    *sbcs = completed.data;
    return PROBER_STATUS_OK;
}

#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
static PROBER_DEBUG_RAMFUNC probex_status_t sba_read_wrap32(uint32_t address, bool read_on_address, uint32_t *last_word)
{
    const uint32_t config = rd_sba_config_value(4U, false, true, true);
    const uint32_t mode_mask = (7U << SBCS_SBACCESS_SHIFT) | SBCS_AUTONOMOUS_MASK;
    probex_status_t status;
    uint32_t sbcs;

    /* The previous bulk word fetched the final word of this span. Disable
     * address-triggered access before replacing SBADDRESS0, so that write
     * preserves the final word in SBDATA0. */
    if (read_on_address) {
        status = sba_configure_readback(config, &sbcs);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        status = rd_map_sba_error(sbcs);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((sbcs & (SBCS_SBBUSY | mode_mask)) != (config & mode_mask)) {
            return PROBER_STATUS_IO_FAULT;
        }
    }
    status = rd_dmi_write(DMI_DM_SBADDRESS0, address);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* This read returns the old span's last word while initiating exactly
     * one target access at the new span's first address. */
    status = rd_rtt_read_and_check(DMI_DM_SBDATA0, last_word, &sbcs, 0U);
    if (status == PROBER_STATUS_OK && (sbcs & SBCS_SBBUSY) != 0U) {
        status = rd_wait_sba_ready(&sbcs);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    g_rd_debug.info.sbcs = sbcs;
    status = rd_map_sba_error(sbcs);
    if (status == PROBER_STATUS_OK && (sbcs & mode_mask) != (config & mode_mask)) {
        status = PROBER_STATUS_IO_FAULT;
    }
    return status;
}
#endif

#if   defined(PROBEX_JTAG_FRAME_DMA)
PROBER_DEBUG_RAMFUNC
#endif
static __attribute__((noinline)) probex_status_t sba_read_memory_stream_burst(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, bool allow_replay, bool *transferred, bool *stream_active,
                                                      bool keep_streaming, bool repeatable_ram, bool read_on_address,
                                                      const uint32_t *wrap_address)
{
    const uint32_t final_config = rd_sba_config_value(access_size, false, false, false);
    riscv_dtm_info_t dtm;
    uint32_t sbcs = 0U;
    uint32_t final_word = 0U;
    probex_status_t cleanup_status;
    probex_status_t status;

    bool continuing = stream_active != NULL && *stream_active;
    bool bulk_captured = false;
    const bool rtt_short = (g_rd_rtt_metadata_configuration || g_rd_rtt_chain_active) && !keep_streaming && length <= 256U;
    bool use_address_pipeline = rtt_short && g_rd_debug.info.sbasize == 32U;
#ifdef PROBEX_JTAG_SBA_DIRECT_TX
    if (!continuing && access_size == 4U && length >= 128U && g_rd_debug.info.sbasize == 32U) {
        const debug_transport_status_t transport = debug_transport_get_status();
#ifdef PROBEX_JTAG_FRAME_DMA
        use_address_pipeline |= sba_frame_link(transport);
#else
        use_address_pipeline |= transport.type == DEBUG_TRANSPORT_JTAG_GPIO
#ifndef PROBEX_JTAG_SBA_WRITE_CONTINUATION
                                && transport.clock_hz == 50000000U
#endif
                                ;
#endif
    }
#endif

    *transferred = continuing;
    if (((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) || ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(access_size)) == 0U) ||
        !rd_memory_range_fits_sba(address, length) || length < access_size || (length == access_size && !continuing && !keep_streaming) || (length % access_size != 0U)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    status = riscv_dtm_get_info(&dtm);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((dtm.version != 1U) || (dtm.abits != 7U)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (stream_active != NULL)
        *stream_active = true;
    size_t bulk_words = length / access_size - (keep_streaming ? 0U : 1U);

    if (continuing) {
        /* The previous checked packet left this packet's first word in
         * SBDATA0. The USB stream still owns the target and address range. */
        status = PROBER_STATUS_OK;
    } else {
        {
            status = rd_configure_sba(access_size, true, true, true);
            if (status == PROBER_STATUS_OK && use_address_pipeline) {
                *transferred = true;
#ifdef PROBEX_CJTAG_FRAME_SCAN
                /* Once the mode is verified, a 24-byte RTT header or
                 * descriptor is a bounded read of exactly six words.
                 * A sticky DMI failure suppresses later requests. Keep
                 * the SBCS fence before closing and draining word six. */
                if (g_rd_rtt_metadata_configuration && access_size == 4U && bulk_words == 5U &&
                    !(g_rd_debug.info.sbcs & SBCS_SBBUSY) &&
                    debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
                    const uint64_t fetch = DMI_FIXED_READ(DMI_DM_SBDATA0);
                    const uint64_t tx[] = {DMI_FIXED_WRITE(DMI_DM_SBADDRESS0) | (address << 2U),
                                           fetch, fetch, fetch, fetch, fetch, DMI_FIXED_READ(DMI_DM_SBCS), 0U};
                    uint64_t rx[8];
                    status = dtm_cjtag_control(tx, rx, 8U);
                    bulk_captured = status != PROBER_STATUS_UNAVAILABLE;
                    if (status == PROBER_STATUS_OK) {
                        for (unsigned i = 0U; i < 5U; ++i) {
                            probex_store_le32(data + 4U * i, (uint32_t)(rx[i + 2U] >> 2U));
                        }
                        sbcs = (uint32_t)(rx[7] >> 2U);
                        if (sbcs & SBCS_SBBUSY) {
                            status = rd_wait_sba_ready(&sbcs);
                        }
                    }
                }
#endif
                if (!bulk_captured) {
                    status = rtt_read_issue_address((uint32_t)address, &sbcs);
                }
            } else if (status == PROBER_STATUS_OK) {
                status = rd_write_sba_address(address);
                if (status == PROBER_STATUS_OK) {
                    /* SBREADONADDR has initiated the first target read. */
                    *transferred = true;
                }
            }
            if (status == PROBER_STATUS_OK && !use_address_pipeline) {
                /* Wait for the first read before consuming SBDATA0. */
                status = rd_wait_sba_ready(&sbcs);
            }
        }
    }
    if (!continuing && status == PROBER_STATUS_OK) {
        g_rd_debug.info.sbcs = sbcs;
        status = rd_map_sba_error(sbcs);
        uint32_t required = ((uint32_t)rd_sbaccess_encoding(access_size) << SBCS_SBACCESS_SHIFT) | SBCS_AUTONOMOUS_MASK;
        if (status == PROBER_STATUS_OK && (sbcs & ((7U << SBCS_SBACCESS_SHIFT) | SBCS_AUTONOMOUS_MASK)) != required) {
            status = PROBER_STATUS_UNAVAILABLE;
        }
    }
    /* Use the normal readiness poll unless the fused tail supplied a fresh
     * status with SBBUSY clear. */
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
    bool first_word_ready = continuing;
#if defined(PROBEX_JTAG_FRAME_DMA)
    /* A checked SBADDRESS0/SBCS pair establishes the same read-on-data
     * precondition as a continuation. Keep the checked USB burst
     * on its packed scanner from the first SBDATA0 response. */
    bool checked_first = stream_active != NULL;
#ifdef PROBEX_JTAG_FRAME_DMA
    /* Explicit SBA packets also issue the checked address/SBCS pair.
     * Frame DMA supplies the full SBDATA0 idle guard from the first word. */
    checked_first |= access_size == 4U && length >= 128U;
#endif
    if (!continuing && status == PROBER_STATUS_OK && checked_first && use_address_pipeline &&
        (sbcs & SBCS_SBBUSY) == 0U) {
        const debug_transport_status_t transport = debug_transport_get_status();
#ifdef PROBEX_JTAG_FRAME_DMA
        first_word_ready = sba_frame_link(transport);
#else
        first_word_ready = transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
        first_word_ready &= transport.clock_hz == 50000000U;
#endif
    }
#endif
#endif
    if (!bulk_captured) {
        sbcs = SBCS_SBBUSY;
    }
    if (!bulk_captured && status == PROBER_STATUS_OK && bulk_words != 0U) {
        /* Issue the SBDATA0 requests as one bounded speculative
         * stream. The sticky SBBUSYERROR check below rejects a block if the
         * target cannot sustain the trigger cadence, then restarts that full
         * window with the conservative per-word poll protocol. This keeps the
         * fast path available at 25 MHz without weakening SBA integrity. */
        uint32_t *trailing_sbcs = !keep_streaming && length <= 256U ? &sbcs : NULL;
#ifdef PROBEX_JTAG_FRAME_DMA
        if (access_size == 4U && length >= 128U && sba_frame_link(debug_transport_get_status())) {
            trailing_sbcs = &sbcs;
        }
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
        /* The checked address already triggered the first read. Stop one
         * word short so that the normal close cannot overrun the region. */
        bool scanned = false;
        if (rtt_short && access_size == 4U && bulk_words <= 16U && use_address_pipeline && !keep_streaming &&
            debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
            uint64_t tx[18], rx[18];
            for (unsigned i = 0U; i < bulk_words; ++i) {
                tx[i] = DMI_FIXED_READ(DMI_DM_SBDATA0);
            }
            tx[bulk_words] = DMI_FIXED_READ(DMI_DM_SBCS);
            tx[bulk_words + 1U] = 0U;
            const probex_status_t batched = dtm_cjtag_control(tx, rx, bulk_words + 2U);
            if (batched != PROBER_STATUS_UNAVAILABLE) {
                scanned = true;
                status = batched;
                if (status == PROBER_STATUS_OK) {
                    for (unsigned i = 0U; i < bulk_words; ++i) {
                        probex_store_le32(data + i * 4U, (uint32_t)(rx[i + 1U] >> 2U));
                    }
                    sbcs = (uint32_t)(rx[bulk_words + 1U] >> 2U);
                }
            }
        }
        if (!scanned) {
#endif
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
            if (first_word_ready) {
                status = riscv_dtm_dmi_continue_sba_read32(data, bulk_words, trailing_sbcs);
            } else
#endif
            {
                status = riscv_dtm_dmi_stream_read32(DMI_DM_SBDATA0, data, bulk_words, trailing_sbcs,
                                                     repeatable_ram && access_size == 4U && allow_replay);
            }
#ifdef PROBEX_CJTAG_FRAME_SCAN
        }
#endif
    }
    if (status == PROBER_STATUS_OK && (sbcs & SBCS_SBBUSY) != 0U) {
            status = rd_wait_sba_ready(&sbcs);
    }
    if (status == PROBER_STATUS_OK) {
        bool requires_polled_fallback = ((sbcs & SBCS_SBBUSYERROR) != 0U) && ((sbcs & SBCS_SBERROR_MASK) == 0U);

        g_rd_debug.info.sbcs = sbcs;
        status = rd_map_sba_error(sbcs);
        if (status == PROBER_STATUS_OK && (continuing || keep_streaming || wrap_address != NULL)) {
            const uint32_t required = ((uint32_t)rd_sbaccess_encoding(access_size) << SBCS_SBACCESS_SHIFT) |
                                      SBCS_SBREADONDATA | SBCS_SBAUTOINCREMENT |
                                      (read_on_address ? SBCS_SBREADONADDR : 0U);
            if ((sbcs & ((7U << SBCS_SBACCESS_SHIFT) | SBCS_AUTONOMOUS_MASK)) != required) {
                status = PROBER_STATUS_IO_FAULT;
            }
        }
        if (allow_replay && requires_polled_fallback) {
            /* The target cannot sustain the speculative trigger rate. Clear
             * the sticky pacing error and restart the complete window from
             * its original address; never infer or replay a partial suffix. */
            status = rd_configure_sba(access_size, true, true, true);
            if (status == PROBER_STATUS_OK) {
                status = rd_write_sba_address(address);
            }
            if (status == PROBER_STATUS_OK) {
                status = rd_wait_sba_ready(&sbcs);
            }
            if (status == PROBER_STATUS_OK) {
                status = rd_map_sba_error(sbcs);
            }
            if (status == PROBER_STATUS_OK && bulk_words != 0U) {
                    status = riscv_dtm_dmi_stream_read32_polled(DMI_DM_SBDATA0, data, bulk_words, DMI_DM_SBCS, SBCS_SBBUSY, SBCS_SBBUSYERROR | SBCS_SBERROR_MASK,
                                                            RISCV_SBA_POLL_LIMIT, NULL, &sbcs);
                if ((status == PROBER_STATUS_OK) || ((status == PROBER_STATUS_IO_FAULT) && ((sbcs & (SBCS_SBBUSYERROR | SBCS_SBERROR_MASK)) != 0U))) {
                    g_rd_debug.info.sbcs = sbcs;
                    status = rd_map_sba_error(sbcs);
                }
            }
        }
    }

    const debug_transport_status_t transport = debug_transport_get_status();
    bool pipeline_close = rtt_short && transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
                         transport.clock_hz == 30000000U;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    pipeline_close |= rtt_short && transport.type == DEBUG_TRANSPORT_CJTAG_GPIO;
#endif
#ifdef PROBEX_JTAG_FRAME_DMA
    /* The same guarded SBDATA0 scanner drains the last prefetched word.
     * Keep the configuration write, its acknowledgement and SBCS check. */
    pipeline_close |= use_address_pipeline && access_size == 4U && length >= 128U &&
                      sba_frame_link(transport);
#endif
    if (status == PROBER_STATUS_OK && !keep_streaming && !pipeline_close && wrap_address == NULL) {
        /* Stop read-on-data before collecting the prefetched final word. Keep
         * this boundary fully response-tracked: a two-request micro-pipeline
         * can associate a marginal final response with the wrong request at
         * the highest qualified JTAG rates. One conservative acknowledgement
         * per complete block has negligible throughput cost. */
        status = rd_dmi_write(DMI_DM_SBCS, final_config);
    }
    bool neutral = false;
    if (status == PROBER_STATUS_OK && !keep_streaming) {
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
        if (wrap_address != NULL) {
            status = sba_read_wrap32(*wrap_address, read_on_address, &final_word);
        } else
#endif
        if (pipeline_close || rtt_short) {
            {
                status = rd_rtt_read_and_check(DMI_DM_SBDATA0, &final_word, &sbcs, pipeline_close ? final_config : 0U);
            }
            const uint32_t mask = SBCS_SBBUSY | SBCS_AUTONOMOUS_MASK | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK |
                                  (7U << SBCS_SBACCESS_SHIFT);
            neutral = status == PROBER_STATUS_OK && (sbcs & mask) == ((uint32_t)rd_sbaccess_encoding(access_size) << SBCS_SBACCESS_SHIFT);
            if (status == PROBER_STATUS_OK && !neutral) {
                /* A completed plain data read cannot initiate a bus access.
                 * Treat any unexpected final mode or error as a hard fault. */
                status = PROBER_STATUS_IO_FAULT;
            }
            if (neutral) {
                g_rd_debug.info.sbcs = sbcs;
                if (g_rd_rtt_chain_active) {
                    g_rd_rtt_chain_status_valid = true;
                    g_rd_rtt_chain_needs_cleanup = false;
                }
            }
        } else {
            status = rd_dmi_read(DMI_DM_SBDATA0, &final_word);
        }
    }
    if (status == PROBER_STATUS_OK && !keep_streaming) {
        rd_store_le_value(&data[length - access_size], access_size, final_word);
    }

    if (status != PROBER_STATUS_OK || (!keep_streaming && !neutral && wrap_address == NULL)) {
        cleanup_status = rd_disable_sba_streaming(access_size);
        if (cleanup_status != PROBER_STATUS_OK) {
            status = cleanup_status;
        } else if (stream_active != NULL) {
            *stream_active = false;
        }
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_SBA_AUTOINCREMENT | RISCV_DEBUG_CAP_SBA_PIPELINED_READ;
        rd_set_last_memory_path(false, RISCV_DEBUG_MEMORY_PATH_SBA_STREAM);
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
static probex_status_t sba_read_memory_pipeline(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, bool *transferred)
{
    const uint32_t iterations = 1U;
    const uint32_t streaming_config = rd_sba_config_value(access_size, true, true, true);
    const uint32_t final_config = rd_sba_config_value(access_size, false, true, false);
    riscv_dtm_dmi_pipeline_t pipeline;
    riscv_dtm_dmi_result_t completed;
    sba_pipeline_read_state_t read_state;
    uint32_t iteration;
    size_t requested;
    probex_status_t cleanup_status;
    probex_status_t status;

    if (transferred != NULL) {
        *transferred = false;
    }
    if (((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) || ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(access_size)) == 0U) ||
        !rd_memory_range_fits_sba(address, length) || (length <= access_size)) {
        return PROBER_STATUS_UNAVAILABLE;
    }

    status = rd_configure_sba(access_size, true, true, true);
    if (status != PROBER_STATUS_OK) {
        cleanup_status = rd_disable_sba_streaming(access_size);
        if (cleanup_status != PROBER_STATUS_OK) {
            status = cleanup_status;
        }
        return status;
    }
    for (iteration = 0U; (status == PROBER_STATUS_OK) && (iteration < iterations); ++iteration) {
        read_state.offset = 0U;
        read_state.high = 0U;
        read_state.sbcs = 0U;
        read_state.got_sbcs = false;
        read_state.reserved[0] = 0U;
        read_state.reserved[1] = 0U;
        read_state.reserved[2] = 0U;
        status = rd_pipeline_begin(&pipeline);
        if ((status == PROBER_STATUS_OK) && (iteration != 0U)) {
            status = submit_sba_pipeline_write(&pipeline, DMI_DM_SBCS, streaming_config, &completed, access_size, data, length, &read_state);
        }
        if ((status == PROBER_STATUS_OK) && (g_rd_debug.info.sbasize > 32U)) {
            status = submit_sba_pipeline_write(&pipeline, DMI_DM_SBADDRESS1, (uint32_t)(address >> 32), &completed, access_size, data, length, &read_state);
        }
        if (status == PROBER_STATUS_OK) {
            status = submit_sba_pipeline_write(&pipeline, DMI_DM_SBADDRESS0, (uint32_t)address, &completed, access_size, data, length, &read_state);
            if ((status == PROBER_STATUS_OK) && (transferred != NULL)) {
                *transferred = true;
            }
        }

        for (requested = access_size; (status == PROBER_STATUS_OK) && (requested < length); requested += access_size) {
            if (access_size == 8U) {
                status = submit_sba_pipeline_read(&pipeline, DMI_DM_SBDATA1, &completed, access_size, data, length, &read_state);
            }
            if (status == PROBER_STATUS_OK) {
                status = submit_sba_pipeline_read(&pipeline, DMI_DM_SBDATA0, &completed, access_size, data, length, &read_state);
            }
        }
        if (status == PROBER_STATUS_OK) {
            status = submit_sba_pipeline_read(&pipeline, DMI_DM_SBCS, &completed, access_size, data, length, &read_state);
        }
        if (status == PROBER_STATUS_OK) {
            status = finish_sba_read_pipeline(&pipeline, &completed, access_size, data, length, &read_state);
        } else if (pipeline.active) {
            riscv_dtm_dmi_pipeline_abort(&pipeline);
        }
        if ((status == PROBER_STATUS_OK) && (!read_state.got_sbcs || (read_state.offset != (length - access_size)))) {
            status = PROBER_STATUS_INTERNAL_FAULT;
        }
        if ((status == PROBER_STATUS_OK) && ((read_state.sbcs & SBCS_SBBUSY) != 0U)) {
            status = rd_wait_sba_ready(&read_state.sbcs);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_map_sba_error(read_state.sbcs);
        }

        /* Consume the final value only after read-on-data is disabled, so the
         * optimized pipeline never initiates a read beyond the benchmark. */
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_begin(&pipeline);
        }
        if (status == PROBER_STATUS_OK) {
            status = submit_sba_pipeline_write(&pipeline, DMI_DM_SBCS, final_config, &completed, access_size, data, length, &read_state);
        }
        if ((status == PROBER_STATUS_OK) && (access_size == 8U)) {
            status = submit_sba_pipeline_read(&pipeline, DMI_DM_SBDATA1, &completed, access_size, data, length, &read_state);
        }
        if (status == PROBER_STATUS_OK) {
            status = submit_sba_pipeline_read(&pipeline, DMI_DM_SBDATA0, &completed, access_size, data, length, &read_state);
        }
        if (status == PROBER_STATUS_OK) {
            status = finish_sba_read_pipeline(&pipeline, &completed, access_size, data, length, &read_state);
        } else if (pipeline.active) {
            riscv_dtm_dmi_pipeline_abort(&pipeline);
        }
        if ((status == PROBER_STATUS_OK) && (read_state.offset != length)) {
            status = PROBER_STATUS_INTERNAL_FAULT;
        }
    }

    cleanup_status = rd_disable_sba_streaming(access_size);
    if (cleanup_status != PROBER_STATUS_OK) {
        status = cleanup_status;
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_SBA_AUTOINCREMENT | RISCV_DEBUG_CAP_SBA_PIPELINED_READ;
        rd_set_last_memory_path(false, RISCV_DEBUG_MEMORY_PATH_SBA_PIPELINE);
    }
    return status;
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
