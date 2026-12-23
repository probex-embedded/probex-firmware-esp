/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "riscv_debug_internal.h"
#if defined(PROBEX_CJTAG_FRAME_SCAN)
#include "riscv_dtm_internal.h"
#endif

#if PROBEX_ENABLE_RISCV


PROBER_DEBUG_RAMFUNC
static probex_status_t prepare_program_buffer_memory(uint64_t address, size_t length, uint8_t access_size, uint8_t *xlen_bytes)
{
    uint32_t dmstatus;
    uint8_t encoding;
    probex_status_t status;

    status = rd_read_hart_status(&dmstatus);
    if (status == PROBER_STATUS_OK) {
        status = rd_validate_selected_hart(dmstatus, true);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_discover_selected_hart_xlen(xlen_bytes);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (g_rd_debug.info.progbufsize < 2U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if ((*xlen_bytes == 4U) && ((address + length - 1U) > UINT32_MAX)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    encoding = rd_sbaccess_encoding(access_size);
    if ((encoding == 0xFFU) || ((access_size == 8U) && (*xlen_bytes != 8U))) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t install_program_buffer_words(const uint32_t *words, size_t word_count)
{
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if ((word_count == 2U || word_count == 3U) && rd_wch_x315()) {
        const probex_status_t rc = riscv_dtm_rvswd_window(DMI_DM_PROGBUF0, NULL, words, word_count);
        if (rc != PROBER_STATUS_UNAVAILABLE) return rd_note_pipeline_status(rc);
    }
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (word_count && word_count <= 8U && debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        uint64_t tx[9], rx[9];
        for (unsigned i = 0; i < word_count; ++i) {
            tx[i] = DMI_FIXED_WRITE(DMI_DM_PROGBUF0 + i) | ((uint64_t)words[i] << 2U);
        }
        tx[word_count] = 0U;
        const probex_status_t rc = dtm_cjtag_control(tx, rx, word_count + 1U);
        if (rc != PROBER_STATUS_UNAVAILABLE) {
            return rd_note_pipeline_status(rc);
        }
    }
#endif
    size_t index;
    probex_status_t status = PROBER_STATUS_OK;

    for (index = 0U; (status == PROBER_STATUS_OK) && (index < word_count); ++index) {
        status = rd_dmi_write(DMI_DM_PROGBUF0 + (uint32_t)index, words[index]);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t install_scalar_program_buffer(uint8_t access_size, bool write)
{
    uint8_t encoding = rd_sbaccess_encoding(access_size);
    uint32_t instruction = (write ? 0x00940023UL : 0x00040403UL) + ((uint32_t)encoding << 12);
    const uint32_t words[] = {instruction, RISCV_INSN_EBREAK};
    return install_program_buffer_words(words, sizeof(words) / sizeof(words[0]));
}

PROBER_DEBUG_RAMFUNC
static bool program_buffer_stream_available(uint8_t access_size, size_t length)
{
    return (g_rd_debug.info.progbufsize >= 3U) && (g_rd_debug.info.datacount >= 1U) &&
           (access_size <= 4U) && (length >= (size_t)access_size * 2U) &&
           !debug_transport_is_direct_dmi(debug_transport_get_status().type);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t install_stream_program_buffer(uint8_t access_size, bool write)
{
    uint8_t encoding = rd_sbaccess_encoding(access_size);
    uint32_t transfer = (write ? 0x00940023UL : 0x00040483UL) | ((uint32_t)encoding << 12);
    uint32_t increment = ((uint32_t)access_size << 20) | 0x00040413UL;
    const uint32_t words[] = {transfer, increment, RISCV_INSN_EBREAK};
    return install_program_buffer_words(words, sizeof(words) / sizeof(words[0]));
}

static probex_status_t restore_scratch_register(uint16_t regno, uint8_t xlen_bytes, uint64_t value, probex_status_t status);
static probex_status_t program_buffer_fast_stream_read(uint64_t address, uint8_t *data, size_t length, bool compressed, bool prepared);
static probex_status_t scalar_program_buffer_write(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length, uint8_t xlen_bytes);
static probex_status_t scalar_program_buffer_read(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, uint8_t xlen_bytes);

/* Fast cache-coherent RV32 stream. Each DATA0 autoexec trigger transfers one
 * word through s1 while the Program Buffer performs one target load/store and
 * advances s0 by four bytes. RV32C needs only two Program Buffer words:
 *
 *   write: c.sw s1, 0(s0); c.addi s0, 4; c.ebreak
 *   read:  c.lw s1, 0(s0); c.addi s0, 4; c.ebreak
 *
 * The uncompressed fallback has the same semantics in three words. Keeping the
 * pointer update in every execution gives write recovery an exact committed
 * boundary after an ambiguous DMI BUSY response. */
static const uint32_t s_program_buffer_fast_write_compressed[] = {
    0x0411C004UL, /* c.sw s1,0(s0); c.addi s0,4 */
    0x00009002UL, /* c.ebreak */
};

static const uint32_t s_program_buffer_fast_read_compressed[] = {
    0x04114004UL, /* c.lw s1,0(s0); c.addi s0,4 */
    0x00009002UL, /* c.ebreak */
};

PROBER_DEBUG_RAMFUNC
static bool program_buffer_fast_stream_available(uint8_t access_size, size_t length, uint8_t xlen_bytes, bool *compressed)
{
    riscv_dtm_info_t dtm;
    uint64_t misa = 0U;

    *compressed = false;
    if ((PROGBUF_FAST_STREAM_ENABLE == 0U) || (access_size != 4U) || (xlen_bytes != 4U) || (length < PROGBUF_FAST_STREAM_MIN_LENGTH) ||
        (g_rd_debug.info.datacount < 1U)) {
        return false;
    }
    if (!debug_transport_is_direct_dmi(debug_transport_get_status().type) &&
        ((riscv_dtm_get_info(&dtm) != PROBER_STATUS_OK) || (dtm.version != 1U) || (dtm.abits != 7U))) {
        return false;
    }

    if ((g_rd_debug.info.progbufsize >= 2U) && (rd_abstract_read_register_raw(CSR_MISA, 4U, &misa) == PROBER_STATUS_OK) && ((misa & (1UL << 2)) != 0U)) {
        *compressed = true;
        return true;
    }
    return g_rd_debug.info.progbufsize >= 3U;
}

PROBER_DEBUG_RAMFUNC
static bool hartinfo_data_window_base(uint32_t *base)
{
    uint32_t datasize = (g_rd_debug.hartinfo & HARTINFO_DATASIZE_MASK) >> HARTINFO_DATASIZE_SHIFT;
    uint32_t dataaddr = g_rd_debug.hartinfo & HARTINFO_DATAADDR_MASK;

    if (((g_rd_debug.hartinfo & HARTINFO_DATAACCESS) == 0U) || (datasize < 4U)) {
        return false;
    }
    if ((dataaddr & 0x800U) != 0U) {
        dataaddr |= 0xFFFFF000UL;
    }
    *base = dataaddr;
    return true;
}

PROBER_DEBUG_COLD_RAMFUNC
static bool program_buffer_data_window_candidate(uint8_t access_size, size_t length, uint8_t xlen_bytes, uint32_t *data_base, bool compressed)
{
    riscv_dtm_info_t dtm;
    uint64_t misa = 0U;

    /* Saving four additional GPRs costs more than the DATA0 stream for
     * short RV32 JTAG transfers. Use the same checked autoexec fallback. */
    if (length <= 128U && debug_transport_get_status().type == DEBUG_TRANSPORT_JTAG_GPIO) {
        return false;
    }
    if ((PROGBUF_DATA_WINDOW_ENABLE == 0U) || (access_size != 4U) || (xlen_bytes != 4U) || (length < PROGBUF_DATA_WINDOW_LENGTH) ||
        (g_rd_debug.info.datacount < PROGBUF_DATA_WINDOW_WORDS) || (g_rd_debug.info.progbufsize < PROGBUF_DATA_WINDOW_MIN_PROGBUFSIZE) ||
        !hartinfo_data_window_base(data_base)) {
        return false;
    }
    if ((riscv_dtm_get_info(&dtm) != PROBER_STATUS_OK) || (dtm.version != 1U) || (dtm.abits != 7U)) {
        return false;
    }
    /* The fast stream probe already checked MISA for this transfer. */
    return compressed || ((rd_abstract_read_register_raw(CSR_MISA, 4U, &misa) == PROBER_STATUS_OK) && ((misa & (1UL << 2)) != 0U));
}

static probex_status_t qualify_program_buffer_streams(size_t length, bool *burst, bool *fast_stream, bool *data_window)
{
    probex_status_t status = PROBER_STATUS_OK;
    /* Probe before any target memory access so fallback never replays a write. */
    if (*burst || *fast_stream) {
        bool available;
        status = rd_probe_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, &available);
        *burst &= available;
        *fast_stream &= available;
    }
    if (status == PROBER_STATUS_OK && *data_window && length >= 2U * PROGBUF_DATA_WINDOW_LENGTH) {
        status = rd_probe_autoexec(ABSTRACTAUTO_AUTOEXECDATA3, data_window);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static bool program_buffer_data_window_cached_available(uint32_t data_base)
{
    return g_rd_progbuf_data_window_known && g_rd_progbuf_data_window_available && (g_rd_progbuf_data_window_base == data_base);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t install_fast_stream_program_buffer(bool write, bool compressed)
{
    if (!compressed) {
        return install_stream_program_buffer(4U, write);
    }
    if (write) {
        return install_program_buffer_words(s_program_buffer_fast_write_compressed,
                                            sizeof(s_program_buffer_fast_write_compressed) / sizeof(s_program_buffer_fast_write_compressed[0]));
    }
    return install_program_buffer_words(s_program_buffer_fast_read_compressed,
                                        sizeof(s_program_buffer_fast_read_compressed) / sizeof(s_program_buffer_fast_read_compressed[0]));
}

PROBER_DEBUG_RAMFUNC
static probex_status_t quiesce_program_buffer_autoexec(uint8_t *cmderr)
{
    uint32_t abstractcs;
    uint32_t abstractauto;
    probex_status_t status = rd_wait_abstract_idle(&abstractcs);

    /* ABSTRACTAUTO writes are ignored while the abstract command is busy. */
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_write(DMI_DM_ABSTRACTAUTO, 0U);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &abstractauto);
        if (status == PROBER_STATUS_OK && abstractauto != 0U) {
            status = PROBER_STATUS_IO_FAULT;
        }
    }
    if (status == PROBER_STATUS_OK) {
        *cmderr = (uint8_t)((abstractcs & ABSTRACTCS_CMDERR_MASK) >> 8);
        if (*cmderr != 0U) {
            status = rd_clear_abstract_error();
        }
    }
    if (status != PROBER_STATUS_OK) {
        rd_invalidate_context();
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t stop_program_buffer_autoexec(probex_status_t status)
{
    uint8_t cmderr = 0U;
    probex_status_t cleanup = quiesce_program_buffer_autoexec(&cmderr);
    if (cleanup != PROBER_STATUS_OK)
        return cleanup;
    return status == PROBER_STATUS_OK ? rd_map_cmderr(cmderr) : status;
}

static probex_status_t wait_program_buffer_autoexec_result(void);

PROBER_DEBUG_RAMFUNC
static probex_status_t validate_program_buffer_dmi_result(const riscv_dtm_dmi_result_t *completed, uint8_t operation, uint32_t address, uint32_t *read_data)
{
    if (!completed->valid || (completed->operation != operation) || (completed->response != RISCV_DTM_DMI_RESPONSE_SUCCESS) ||
        (completed->address != address)) {
        return PROBER_STATUS_INTERNAL_FAULT;
    }
    if ((operation == RISCV_DTM_DMI_OPERATION_READ) && (read_data != NULL)) {
        *read_data = completed->data;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t map_program_buffer_abstractcs(uint32_t abstractcs)
{
    uint8_t cmderr;

    if ((abstractcs & ABSTRACTCS_BUSY) != 0U) {
        return wait_program_buffer_autoexec_result();
    }
    cmderr = (uint8_t)((abstractcs & ABSTRACTCS_CMDERR_MASK) >> 8);
    g_rd_debug.info.last_cmderr = cmderr;
    if (cmderr != 0U) {
        (void)rd_dmi_write(DMI_DM_ABSTRACTCS, ABSTRACTCS_CMDERR_MASK);
    }
    return rd_map_cmderr(cmderr);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t program_buffer_dmi_with_status(uint8_t operation, uint32_t address, uint32_t write_data, uint32_t *read_data)
{
    if (debug_transport_is_direct_dmi(debug_transport_get_status().type)) {
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
        if (operation == RISCV_DTM_DMI_OPERATION_WRITE && address == DMI_DM_COMMAND && rd_wch_x315())
            return rd_wch_command(0U, 0U, write_data, NULL);
#endif
        probex_status_t status = operation == RISCV_DTM_DMI_OPERATION_WRITE
            ? rd_dmi_write(address, write_data) : rd_dmi_read(address, read_data);
        return status == PROBER_STATUS_OK ? wait_program_buffer_autoexec_result() : status;
    }
    riscv_dtm_dmi_pipeline_t pipeline = { 0 };
    riscv_dtm_dmi_result_t completed;
    uint32_t abstractcs;
    probex_status_t status;

    riscv_dtm_set_idle_override(riscv_debug_progbuf_stream_idle_cycles());
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        const bool write = operation == RISCV_DTM_DMI_OPERATION_WRITE;
        const uint64_t tx[] = {write ? DMI_FIXED_WRITE(address) | ((uint64_t)write_data << 2U) : DMI_FIXED_READ(address),
                               DMI_FIXED_READ(DMI_DM_ABSTRACTCS), 0U};
        uint64_t rx[3];
        status = dtm_cjtag_control(tx, rx, 3U);
        if (status != PROBER_STATUS_UNAVAILABLE) {
            if (status == PROBER_STATUS_OK) {
                if (!write && read_data) {
                    *read_data = (uint32_t)(rx[1] >> 2U);
                }
                status = map_program_buffer_abstractcs((uint32_t)(rx[2] >> 2U));
            } else {
                status = rd_note_pipeline_status(status);
            }
            goto done;
        }
    }
#endif
    status = rd_pipeline_begin(&pipeline);

    if (status == PROBER_STATUS_OK) {
        if (operation == RISCV_DTM_DMI_OPERATION_WRITE) {
            status = rd_pipeline_write(&pipeline, address, write_data, &completed);
        } else {
            status = rd_pipeline_read(&pipeline, address, &completed);
        }
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_read(&pipeline, DMI_DM_ABSTRACTCS, &completed);
    }
    if (status == PROBER_STATUS_OK) {
        status = validate_program_buffer_dmi_result(&completed, operation, address, read_data);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_finish(&pipeline, &completed);
        if (status == PROBER_STATUS_BUSY) {
            /* The DATA0/COMMAND response was already confirmed successful.
             * Only the side-effect-free ABSTRACTCS read was BUSY, so retry the
             * status poll without replaying the triggering request. */
            status = wait_program_buffer_autoexec_result();
            goto done;
        }
    } else if (pipeline.active) {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
    }
    if (status != PROBER_STATUS_OK) {
        goto done;
    }
    status = validate_program_buffer_dmi_result(&completed, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_ABSTRACTCS, &abstractcs);
    if (status == PROBER_STATUS_OK) {
        status = map_program_buffer_abstractcs(abstractcs);
    }
done:
    riscv_dtm_set_idle_override(0U);
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t wait_program_buffer_autoexec_result(void)
{
    uint32_t abstractcs;
    uint8_t cmderr;
    probex_status_t status = rd_wait_abstract_idle(&abstractcs);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    cmderr = (uint8_t)((abstractcs & ABSTRACTCS_CMDERR_MASK) >> 8);
    g_rd_debug.info.last_cmderr = cmderr;
    status = rd_map_cmderr(cmderr);
    if (cmderr != 0U) {
        (void)rd_dmi_write(DMI_DM_ABSTRACTCS, ABSTRACTCS_CMDERR_MASK);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t execute_program_buffer_command_once(uint32_t command)
{
    probex_status_t status = rd_clear_abstract_error();

    if (status == PROBER_STATUS_OK) {
        status = program_buffer_dmi_with_status(RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_COMMAND, command, NULL);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static uint32_t encode_lw_x0(uint8_t rd, uint32_t address)
{
    return ((address & 0xFFFUL) << 20) | ((uint32_t)rd << 7) | 0x00002003UL;
}

PROBER_DEBUG_RAMFUNC
static uint32_t encode_sw_x0(uint8_t rs2, uint32_t address)
{
    uint32_t imm = address & 0xFFFUL;

    return ((imm & 0xFE0UL) << 20) | ((uint32_t)rs2 << 20) | 0x00002023UL | ((imm & 0x1FUL) << 7);
}

PROBER_DEBUG_COLD_RAMFUNC
static void build_data_window_program_buffer(uint32_t words[7], bool write, uint32_t data_base)
{
    if (write) {
        words[0] = encode_lw_x0(10U, data_base);
        words[1] = encode_lw_x0(11U, data_base + 4U);
        words[2] = encode_lw_x0(12U, data_base + 8U);
        words[3] = encode_lw_x0(13U, data_base + 12U);
        words[4] = 0xC04CC008UL; /* c.sw a0,0(s0);  c.sw a1,4(s0) */
        words[5] = 0xC454C410UL; /* c.sw a2,8(s0);  c.sw a3,12(s0) */
    } else {
        words[0] = 0x404C4008UL; /* c.lw a0,0(s0);  c.lw a1,4(s0) */
        words[1] = 0x44544410UL; /* c.lw a2,8(s0);  c.lw a3,12(s0) */
        words[2] = encode_sw_x0(10U, data_base);
        words[3] = encode_sw_x0(11U, data_base + 4U);
        words[4] = encode_sw_x0(12U, data_base + 8U);
        words[5] = encode_sw_x0(13U, data_base + 12U);
    }
    words[6] = 0x90020441UL; /* c.addi s0,16; c.ebreak */
}

PROBER_DEBUG_RAMFUNC
static probex_status_t install_data_window_program_buffer(bool write, uint32_t data_base)
{
    uint32_t words[7];

    build_data_window_program_buffer(words, write, data_base);
    return install_program_buffer_words(words, 7U);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t install_data_window_probe_program_buffer(bool store, uint32_t data_base)
{
    uint32_t words[5];
    uint8_t index;

    for (index = 0U; index < 4U; ++index) {
        words[index] = store ? encode_sw_x0((uint8_t)(10U + index), data_base + (4U * index)) : encode_lw_x0((uint8_t)(10U + index), data_base + (4U * index));
    }
    words[4] = RISCV_INSN_EBREAK;
    return install_program_buffer_words(words, sizeof(words) / sizeof(words[0]));
}

PROBER_DEBUG_COLD_RAMFUNC
static bool program_buffer_data_window_qualify(uint32_t data_base)
{
    static const uint32_t pattern[4] = {
        0x11223344UL,
        0x55667788UL,
        0x99AABBCCUL,
        0xDDEEFF00UL,
    };
    static const uint16_t regs[4] = {
        GPR_A0_ABSTRACT_REGNO,
        GPR_A1_ABSTRACT_REGNO,
        GPR_A2_ABSTRACT_REGNO,
        GPR_A3_ABSTRACT_REGNO,
    };
    uint8_t index;
    probex_status_t status = PROBER_STATUS_OK;

    if (g_rd_progbuf_data_window_known && (g_rd_progbuf_data_window_base == data_base)) {
        return g_rd_progbuf_data_window_available;
    }
    g_rd_progbuf_data_window_known = true;
    g_rd_progbuf_data_window_available = false;
    g_rd_progbuf_data_window_base = data_base;

    for (index = 0U; (status == PROBER_STATUS_OK) && (index < 4U); ++index) {
        status = rd_dmi_write(DMI_DM_DATA0 + index, 0U);
        if (status == PROBER_STATUS_OK) {
            status = rd_abstract_write_register_raw(regs[index], 4U, pattern[index], false);
        }
    }
    if (status == PROBER_STATUS_OK) {
        status = install_data_window_probe_program_buffer(true, data_base);
    }
    if (status == PROBER_STATUS_OK) {
        status = execute_program_buffer_command_once((2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC);
    }
    for (index = 0U; (status == PROBER_STATUS_OK) && (index < 4U); ++index) {
        uint32_t value;

        status = rd_dmi_read(DMI_DM_DATA0 + index, &value);
        if ((status == PROBER_STATUS_OK) && (value != pattern[index])) {
            return false;
        }
    }

    for (index = 0U; (status == PROBER_STATUS_OK) && (index < 4U); ++index) {
        status = rd_abstract_write_register_raw(regs[index], 4U, 0U, false);
    }
    for (index = 0U; (status == PROBER_STATUS_OK) && (index < 4U); ++index) {
        status = rd_dmi_write(DMI_DM_DATA0 + index, pattern[index] ^ 0xFFFFFFFFUL);
    }
    if (status == PROBER_STATUS_OK) {
        status = install_data_window_probe_program_buffer(false, data_base);
    }
    if (status == PROBER_STATUS_OK) {
        status = execute_program_buffer_command_once((2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC);
    }
    for (index = 0U; (status == PROBER_STATUS_OK) && (index < 4U); ++index) {
        uint64_t value;

        status = rd_abstract_read_register_raw(regs[index], 4U, &value);
        if ((status == PROBER_STATUS_OK) && ((uint32_t)value != (pattern[index] ^ 0xFFFFFFFFUL))) {
            return false;
        }
    }
    g_rd_progbuf_data_window_available = (status == PROBER_STATUS_OK);
    return g_rd_progbuf_data_window_available;
}

/* FENCE.I owns only a halted selected hart and a quiescent abstract engine.
 * Unlike memory helpers, this transaction must preserve the caller's DATA and
 * PROGBUF scratch too. Keep the first operation error separate from cleanup. */
PROBER_DEBUG_RAMFUNC
static void fence_record_cmderr(riscv_debug_fence_result_t *result)
{
    if (result->observed_cmderr == 0U) {
        result->observed_cmderr = g_rd_debug.info.last_cmderr;
    }
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_check_halted_hart_owner(uint32_t generation, uint32_t hart, uint8_t dm_version, uint32_t *dmstatus)
{
    uint32_t control;
    probex_status_t status;
    if (!riscv_dtm_context_matches(generation)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    status = rd_dmi_read(DMI_DM_DMCONTROL, &control);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((control & (DMCONTROL_DMACTIVE | DMCONTROL_NDMRESET | DMCONTROL_HARTRESET | DMCONTROL_HASEL | DMCONTROL_RESUMEREQ)) != DMCONTROL_DMACTIVE ||
        rd_decode_hartsel(control) != hart) {
        return PROBER_STATUS_INVALID_STATE;
    }
    status = rd_dmi_read(DMI_DM_DMSTATUS, dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((*dmstatus & DMSTATUS_VERSION_MASK) != dm_version) {
        return PROBER_STATUS_VERSION_MISMATCH;
    }
    if ((*dmstatus & DMSTATUS_AUTHENTICATED) == 0U || (*dmstatus & DMSTATUS_AUTHBUSY) != 0U) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }
    if ((*dmstatus & (DMSTATUS_ANYUNAVAIL | DMSTATUS_ANYNONEXISTENT | DMSTATUS_ANYRUNNING | DMSTATUS_ANYNDMRESETPENDING)) != 0U ||
        (*dmstatus & DMSTATUS_ANYHALTED) == 0U) {
        return PROBER_STATUS_INVALID_STATE;
    }
    return PROBER_STATUS_OK;
}

/* In the single-core unified image, keep ILM for the scan kernels.
 * Fence requests still use the resident DMI primitives. */
#ifndef PROBEX_LIMIT_DEBUG_ILM
PROBER_DEBUG_COLD_RAMFUNC
#endif
probex_status_t riscv_debug_fence_i(uint8_t xlen_bytes, riscv_debug_fence_result_t *result)
{
    uint32_t data[12], program[2], abstractcs, autoexec, dmstatus, value;
    uint32_t generation, hart, reset_event;
    uint64_t misa = 0U, dpc = 0U, verified_dpc = 0U;
    uint8_t data_count, program_count, implemented_program_count, dm_version;
    bool program_dirty = false, dpc_saved = false;
    probex_status_t status, cleanup, current;
    const uint32_t fence[2] = { RISCV_INSN_FENCE_I, RISCV_INSN_EBREAK };

    if (result == NULL) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    memset(result, 0, sizeof(*result));
    if (xlen_bytes != 4U && xlen_bytes != 8U) {
        status = PROBER_STATUS_INVALID_ARGUMENT;
        goto done;
    }
    if (g_rd_context_restore_failed) {
        result->flags = RISCV_DEBUG_FENCE_CONTEXT_UNCERTAIN;
        status = PROBER_STATUS_INVALID_STATE;
        goto done;
    }
    /* Do not call rd_refresh_dm_info here: acquiring a DM clears ABSTRACTAUTO
     * and changes hart selection, which would conceal foreign ownership. */
    if (!g_rd_debug.info.initialized || !g_rd_debug.selected_hart_valid) {
        status = PROBER_STATUS_NOT_CONFIGURED;
        goto done;
    }
    generation = g_rd_debug.info.transport_generation;
    hart = g_rd_debug.info.selected_hart;
    dm_version = g_rd_debug.info.dm_version;
    if (!riscv_dtm_context_matches(generation)) {
        status = PROBER_STATUS_SAFETY_INTERLOCK;
        goto done;
    }
    status = rd_wait_abstract_idle(&abstractcs);
    if (status != PROBER_STATUS_OK) {
        goto done;
    }
    status = rd_check_halted_hart_owner(generation, hart, dm_version, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        goto done;
    }
    reset_event = dmstatus & DMSTATUS_ANYHAVERESET;
    if (reset_event != 0U) {
        /* Leave pending reset events for the existing control/status path.
         * Starting with a sticky 1 would hide another completed reset. */
        status = PROBER_STATUS_SAFETY_INTERLOCK;
        goto done;
    }
    fence_record_cmderr(result);
    status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &autoexec);
    if (status != PROBER_STATUS_OK) {
        goto done;
    }
    if (autoexec != 0U) {
        status = PROBER_STATUS_RESOURCE_CONFLICT;
        goto done;
    }
    if (result->observed_cmderr != 0U) {
        status = rd_map_cmderr(result->observed_cmderr);
        goto done; /* Preserve a pre-existing error, including its W1C bits. */
    }
    data_count = (uint8_t)(abstractcs & ABSTRACTCS_DATACOUNT_MASK);
    program_count = (uint8_t)((abstractcs & ABSTRACTCS_PROGBUFSIZE_MASK) >> 24);
    if (data_count == 0U || data_count > 12U || program_count == 0U || program_count > 16U || (xlen_bytes == 8U && data_count < 2U) ||
        (program_count == 1U && (dmstatus & (1UL << 22)) == 0U)) {
        status = PROBER_STATUS_UNAVAILABLE;
        goto done;
    }
    implemented_program_count = program_count;
    program_count = program_count == 1U ? 1U : 2U;
    /* Save every implemented DATA register: failed abstract commands leave
     * all DATA contents unspecified, not just the successful command's arg0. */
    for (uint8_t i = 0U; i < data_count; ++i) {
        status = rd_dmi_read(DMI_DM_DATA0 + i, &data[i]);
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
    }
    value = 0U;
    for (uint8_t i = 0U; i < program_count; ++i) {
        status = rd_dmi_read(DMI_DM_PROGBUF0 + i, &program[i]);
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
        value |= program[i];
    }
    /* In Debug 1.0 PROGBUF reads are optional and return zero if unsupported.
     * Debug 0.13.2 requires readable PROGBUF, so zero is valid there. Without
     * a nonzero observation we cannot promise to restore the original words.
     * Reject the ambiguous all-zero case without modifying target state. */
    if (value == 0U && dm_version == DMSTATUS_VERSION_1_0) {
        for (uint8_t i = program_count; value == 0U && i < implemented_program_count; ++i) {
            status = rd_dmi_read(DMI_DM_PROGBUF0 + i, &value);
            if (status != PROBER_STATUS_OK) {
                goto done;
            }
        }
        if (value == 0U) {
            status = PROBER_STATUS_UNAVAILABLE;
            goto done;
        }
    }

    /* From the first abstract command onward DATA may have changed even if
     * DMI returns an error. Every exit now goes through guarded cleanup. */
    status = rd_abstract_read_register_raw(CSR_MISA, xlen_bytes, &misa);
    fence_record_cmderr(result);
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    /* Probe the requested width directly: some RV64 DMs only support
     * full-width CSR transfers. A successful transfer alone is not XLEN;
     * require MXL in the matching architectural bit position as well. */
    uint8_t mxl = (uint8_t)(misa >> (xlen_bytes * 8U - 2U));
    if (mxl != (xlen_bytes == 8U ? 2U : 1U)) {
        status = mxl == 0U ? PROBER_STATUS_UNAVAILABLE : PROBER_STATUS_INVALID_ARGUMENT;
        goto cleanup;
    }
    status = rd_abstract_read_register_raw(0x7b1U, xlen_bytes, &dpc);
    fence_record_cmderr(result);
    dpc_saved = status == PROBER_STATUS_OK;
    if (status == PROBER_STATUS_UNAVAILABLE && g_rd_debug.info.last_cmderr == 2U) {
        /* 0.13 section 3.7 and 1.0 section 4.9.2: if postexec can clobber
         * DPC, abstract access must exist. Width is already verified, so
         * unsupported is the non-clobbering case on both DM versions. */
        status = riscv_dtm_context_matches(generation) ? rd_clear_abstract_error() : PROBER_STATUS_SAFETY_INTERLOCK;
    }
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    program_dirty = true; /* An unsuccessful write may still have executed. */
    status = install_program_buffer_words(fence, program_count);
    for (uint8_t i = 0U; status == PROBER_STATUS_OK && i < program_count; ++i) {
        status = rd_dmi_read(DMI_DM_PROGBUF0 + i, &value);
        if (status == PROBER_STATUS_OK && value != fence[i]) {
            status = PROBER_STATUS_IO_FAULT;
        }
    }
    if (status != PROBER_STATUS_OK) {
        goto cleanup;
    }
    result->flags |= RISCV_DEBUG_FENCE_SUBMISSION_ATTEMPTED;
    status = rd_dmi_write(DMI_DM_COMMAND, ((xlen_bytes == 8U ? 3UL : 2UL) << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC);
    if (status == PROBER_STATUS_OK) {
        status = rd_wait_abstract_idle(&abstractcs);
        if (status == PROBER_STATUS_OK) {
            status = rd_map_cmderr((uint8_t)((abstractcs & ABSTRACTCS_CMDERR_MASK) >> 8));
        }
    }
    fence_record_cmderr(result);
    if (status == PROBER_STATUS_OK) {
        result->flags |= RISCV_DEBUG_FENCE_COMPLETED;
    }

cleanup:
    /* Never reacquire a lost/changed DM and never touch DATA, PROGBUF or
     * abstract-accessed DPC while the abstract engine may still be busy. */
    cleanup = riscv_dtm_context_matches(generation) ? rd_wait_abstract_idle(NULL) : PROBER_STATUS_SAFETY_INTERLOCK;
    if (cleanup == PROBER_STATUS_OK) {
        cleanup = rd_check_halted_hart_owner(generation, hart, dm_version, &dmstatus);
    }
    if (cleanup == PROBER_STATUS_OK && (dmstatus & DMSTATUS_ANYHAVERESET) != reset_event) {
        /* A completed reset can return to the same halted hart. Never write
         * the pre-reset DPC/scratch back into its new architectural context. */
        cleanup = PROBER_STATUS_SAFETY_INTERLOCK;
    }
    if (cleanup == PROBER_STATUS_OK) {
        cleanup = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &autoexec);
        if (cleanup == PROBER_STATUS_OK && autoexec != 0U) {
            cleanup = PROBER_STATUS_RESOURCE_CONFLICT;
        }
    }
    if (cleanup == PROBER_STATUS_OK) {
        cleanup = rd_clear_abstract_error();
    }
    if (cleanup != PROBER_STATUS_OK) {
        goto uncertain;
    }
    if (dpc_saved && (result->flags & RISCV_DEBUG_FENCE_SUBMISSION_ATTEMPTED) != 0U) {
        cleanup = rd_abstract_write_register_raw(0x7b1U, xlen_bytes, dpc, false);
        if (cleanup == PROBER_STATUS_OK) {
            cleanup = rd_abstract_read_register_raw(0x7b1U, xlen_bytes, &verified_dpc);
            if (cleanup == PROBER_STATUS_OK && verified_dpc != dpc) {
                cleanup = PROBER_STATUS_IO_FAULT;
            }
        }
        /* Even if restoring DPC failed, restore remaining scratch if the
         * engine is idle and its error can safely be cleared. */
        current = riscv_dtm_context_matches(generation) ? rd_clear_abstract_error() : PROBER_STATUS_SAFETY_INTERLOCK;
        if (current != PROBER_STATUS_OK) {
            if (cleanup == PROBER_STATUS_OK) {
                cleanup = current;
            }
            goto uncertain;
        }
    }
    for (uint8_t i = 0U; i < data_count; ++i) {
        current = rd_dmi_write(DMI_DM_DATA0 + i, data[i]);
        if (current == PROBER_STATUS_OK) {
            current = rd_dmi_read(DMI_DM_DATA0 + i, &value);
            if (current == PROBER_STATUS_OK && value != data[i]) {
                current = PROBER_STATUS_IO_FAULT;
            }
        }
        if (current != PROBER_STATUS_OK) {
            if (cleanup == PROBER_STATUS_OK) {
                cleanup = current;
            }
            goto uncertain;
        }
    }
    if (program_dirty) {
        for (uint8_t i = 0U; i < program_count; ++i) {
            current = rd_dmi_write(DMI_DM_PROGBUF0 + i, program[i]);
            if (current == PROBER_STATUS_OK) {
                current = rd_dmi_read(DMI_DM_PROGBUF0 + i, &value);
                if (current == PROBER_STATUS_OK && value != program[i]) {
                    current = PROBER_STATUS_IO_FAULT;
                }
            }
            if (current != PROBER_STATUS_OK) {
                if (cleanup == PROBER_STATUS_OK) {
                    cleanup = current;
                }
                goto uncertain;
            }
        }
    }
    if (cleanup == PROBER_STATUS_OK) {
        cleanup = rd_check_halted_hart_owner(generation, hart, dm_version, &dmstatus);
        if (cleanup == PROBER_STATUS_OK && (dmstatus & DMSTATUS_ANYHAVERESET) != reset_event) {
            cleanup = PROBER_STATUS_SAFETY_INTERLOCK;
        }
    }
    if (cleanup == PROBER_STATUS_OK) {
        result->flags |= RISCV_DEBUG_FENCE_CONTEXT_RESTORED;
        goto done;
    }
uncertain:
    result->cleanup_status = (uint8_t)cleanup;
    result->flags |= RISCV_DEBUG_FENCE_CONTEXT_UNCERTAIN;
    g_rd_context_restore_failed = true;
    rd_invalidate_context();
done:
    result->primary_status = (uint8_t)status;
    return status != PROBER_STATUS_OK ? status : (probex_status_t)result->cleanup_status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t program_buffer_data_window_read(uint64_t address, uint8_t *data, size_t length, uint32_t data_base, bool fast_tail)
{
    size_t bulk = length & ~(PROGBUF_DATA_WINDOW_LENGTH - 1U);
    uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC;
    uint8_t attempt;
    probex_status_t status = install_data_window_program_buffer(false, data_base);
    size_t chunk_count = bulk / PROGBUF_DATA_WINDOW_LENGTH;

    for (attempt = 0U; (status == PROBER_STATUS_OK) && (attempt <= PROGBUF_STREAM_RETRY_LIMIT); ++attempt) {
        size_t offset;

        status = rd_abstract_write_register_raw(GPR_S0_ABSTRACT_REGNO, 4U, address, false);
        if (status == PROBER_STATUS_OK) {
            status = execute_program_buffer_command_once(command);
        }
        if ((status == PROBER_STATUS_OK) && (chunk_count > 1U)) {
            status = rd_enable_autoexec(ABSTRACTAUTO_AUTOEXECDATA3, false);
        }

        if ((status == PROBER_STATUS_OK) && (chunk_count > 1U)) {
            riscv_dtm_set_idle_override(riscv_debug_progbuf_stream_idle_cycles());
            status = riscv_dtm_dmi_stream_read_data4_polled(DMI_DM_DATA0, data, chunk_count - 1U, DMI_DM_ABSTRACTCS, ABSTRACTCS_BUSY, ABSTRACTCS_CMDERR_MASK,
                                                            PROGBUF_FAST_STREAM_POLL_LIMIT, true, riscv_debug_progbuf_trigger_delay_us(),
                                                            bulk < length, NULL);
            riscv_dtm_set_idle_override(0U);
        }
        if ((status == PROBER_STATUS_OK) && (chunk_count > 1U)) {
            status = rd_dmi_write(DMI_DM_ABSTRACTAUTO, 0U);
        }
        if (status == PROBER_STATUS_OK) {
            uint32_t values[4];

            status = riscv_dtm_dmi_read_data_window(DMI_DM_DATA0, &values[0], &values[1], &values[2], &values[3]);
            for (offset = 0U; (status == PROBER_STATUS_OK) && (offset < 4U); ++offset) {
                rd_store_le_value(&data[bulk - PROGBUF_DATA_WINDOW_LENGTH + offset * 4U], 4U, values[offset]);
            }
        }
        status = stop_program_buffer_autoexec(status);
        if ((status != PROBER_STATUS_BUSY) || (attempt == PROGBUF_STREAM_RETRY_LIMIT)) {
            break;
        }
        status = PROBER_STATUS_OK;
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (bulk >= length) {
        return PROBER_STATUS_OK;
    }
    if (fast_tail && (length - bulk) >= PROGBUF_FAST_STREAM_MIN_LENGTH) {
        status = program_buffer_fast_stream_read(address + bulk, &data[bulk], length - bulk, true, false);
    } else {
        status = scalar_program_buffer_read(address + bulk, 4U, &data[bulk], length - bulk, 4U);
    }
    return status;
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
/* For RV32 requests through 64 bytes, keep the same two scratch registers
 * through the last word. No DATA3 window setup or separate tail program.
 * The caller disables AUTOEXEC and saves s0/s1 before entering this path. */
static bool cjtag_short_program(uint8_t width, size_t length, uint8_t xlen)
{
    return width == 4U && xlen == 4U && length >= 4U && length <= 64U && !(length & 3U) &&
           g_rd_debug.info.progbufsize >= 3U && debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO &&
           dtm_fixed_dmi_scanner_eligible() && dtm_dmi_additional_idle_cycles() <= 18U;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t cjtag_transfer_installed(uint64_t address, uint8_t *out, const uint8_t *in, size_t length,
                                                bool prepared)
{
    const uint32_t transfer = (2U << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | GPR_S1_ABSTRACT_REGNO;
    /* Prime the first load. Stores wait for their DATA0 payload. */
    probex_status_t status = rd_abstract_write_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, address,
                                                                out != NULL, prepared);
    unsigned polls = rd_cjtag_register_polls();
    for (size_t offset = 0; status == PROBER_STATUS_OK && offset < length; offset += 4U) {
        /* The previous command has passed BUSY and CMDERR checks. Consume
         * its DATA0 before the new COMMAND. The final load only publishes
         * s1, so no access crosses the requested range. */
        uint32_t previous = 0U;
        uint32_t command = transfer;
        uint64_t prefix = 0U;
        if (in) {
            prefix = DMI_FIXED_WRITE(DMI_DM_DATA0) | ((uint64_t)probex_load_le32(in + offset) << 2U);
            command |= COMMAND_WRITE | COMMAND_POSTEXEC;
        } else {
            if (offset) {
                prefix = DMI_FIXED_READ(DMI_DM_DATA0);
            }
            if (offset + 4U < length) {
                command |= COMMAND_POSTEXEC;
            }
        }
        probex_status_t result;
        status = rd_cjtag_access_register(command, prefix, out && offset ? &previous : NULL, &polls, &result);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        status = result;
        if (out && offset && status == PROBER_STATUS_OK) {
            probex_store_le32(out + offset - 4U, previous);
        }
    }
    if (out && status == PROBER_STATUS_OK) {
        uint32_t last;
        status = rd_dmi_read(DMI_DM_DATA0, &last);
        if (status == PROBER_STATUS_OK) {
            probex_store_le32(out + length - 4U, last);
        }
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t cjtag_transfer_short(uint64_t address, uint8_t *out, const uint8_t *in, size_t length)
{
    probex_status_t status = install_stream_program_buffer(4U, in != NULL);
    return status == PROBER_STATUS_OK ? cjtag_transfer_installed(address, out, in, length, false) : status;
}
#endif

PROBER_DEBUG_RAMFUNC
static probex_status_t program_buffer_fast_stream_read(uint64_t address, uint8_t *data, size_t length, bool compressed, bool prepared)
{
    size_t word_count = length / 4U;
    size_t autoexec_count = word_count - 2U;
    const bool batch = rd_allow_direct_data0_batch(address, word_count);
    uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | COMMAND_POSTEXEC | GPR_S1_ABSTRACT_REGNO;
    uint8_t attempt;
    probex_status_t status = install_fast_stream_program_buffer(false, compressed);

    for (attempt = 0U; (status == PROBER_STATUS_OK) && (attempt <= PROGBUF_STREAM_RETRY_LIMIT); ++attempt) {
        uint64_t value;
        uint32_t low;

        /* Prepared WCH can load word zero into s1 with the address write.
         * Retry through the checked sequence after a busy command. */
        const bool prime = prepared && attempt == 0U;
        status = rd_abstract_write_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, address, prime, prime);
        if (!prime && status == PROBER_STATUS_OK) {
            status = execute_program_buffer_command_once((2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC);
        }
        /* Publish word zero to DATA0, then load word one into s1. */
        if (status == PROBER_STATUS_OK) {
            status = prime ? program_buffer_dmi_with_status(RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_COMMAND, command, NULL)
                           : execute_program_buffer_command_once(command);
        }
        if ((status == PROBER_STATUS_OK) && (autoexec_count != 0U)) {
            status = rd_enable_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, debug_transport_is_direct_dmi(debug_transport_get_status().type));
        }

        if ((status == PROBER_STATUS_OK) && (autoexec_count != 0U)) {
            if (debug_transport_is_direct_dmi(debug_transport_get_status().type)) {
                status = rd_direct_data0_stream(data, NULL, autoexec_count, batch && attempt == 0U);
            } else {
                riscv_dtm_set_idle_override(riscv_debug_progbuf_stream_idle_cycles());
                status = riscv_dtm_dmi_stream_read32_polled(DMI_DM_DATA0, data, autoexec_count, DMI_DM_ABSTRACTCS, ABSTRACTCS_BUSY,
                                                            ABSTRACTCS_CMDERR_MASK, PROGBUF_FAST_STREAM_POLL_LIMIT, NULL, NULL);
                riscv_dtm_set_idle_override(0U);
            }
        }

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
        if (prime && autoexec_count && status == PROBER_STATUS_OK && rd_wch_x315())
            status = rd_wch_stop_data0();
        else
#endif
        if (!prime || autoexec_count || status != PROBER_STATUS_OK)
            status = stop_program_buffer_autoexec(status);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_DATA0, &low);
            if (status == PROBER_STATUS_OK) {
                rd_store_le_value(&data[autoexec_count * 4U], 4U, low);
            }
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_abstract_read_register_prepared(GPR_S1_ABSTRACT_REGNO, 4U, &value, prime, false);
            if (status == PROBER_STATUS_OK) {
                rd_store_le_value(&data[(word_count - 1U) * 4U], 4U, value);
            }
        }
        if ((status != PROBER_STATUS_BUSY) || (attempt == PROGBUF_STREAM_RETRY_LIMIT)) {
            return status;
        }

        /* Reads have no target-memory side effects, so restart the complete
         * segment after adaptive DMI spacing has been increased. */
        status = PROBER_STATUS_OK;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t program_buffer_fast_stream_write(uint64_t address, const uint8_t *data, size_t length, bool compressed, bool prepared)
{
    size_t committed = 0U;
    uint8_t retries = 0U;
    uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | COMMAND_WRITE | COMMAND_POSTEXEC | GPR_S1_ABSTRACT_REGNO;
    probex_status_t status = install_fast_stream_program_buffer(true, compressed);

    while ((status == PROBER_STATUS_OK) && (committed < length)) {
        uint64_t segment_address = address + committed;
        uint64_t pointer = segment_address;
        size_t words = (length - committed) / 4U;

        const bool prime = prepared && retries == 0U;
        status = rd_abstract_write_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, segment_address, false, prime);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_write(DMI_DM_DATA0, (uint32_t)rd_load_le_value(&data[committed], 4U));
        }
        if (status == PROBER_STATUS_OK) {
            status = prime ? program_buffer_dmi_with_status(RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_COMMAND, command, NULL)
                           : execute_program_buffer_command_once(command);
        }
        if ((status == PROBER_STATUS_OK) && (words > 1U)) {
            status = rd_enable_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, debug_transport_is_direct_dmi(debug_transport_get_status().type));
        }

        if ((status == PROBER_STATUS_OK) && (words > 1U)) {
            if (debug_transport_is_direct_dmi(debug_transport_get_status().type)) {
                status = rd_direct_data0_stream(NULL, &data[committed + 4U], words - 1U,
                    rd_allow_direct_data0_batch(segment_address + 4U, words - 1U));
            } else {
                riscv_dtm_set_idle_override(riscv_debug_progbuf_stream_idle_cycles());
                status = riscv_dtm_dmi_stream_write32_polled(DMI_DM_DATA0, &data[committed + 4U], words - 1U, DMI_DM_ABSTRACTCS, ABSTRACTCS_BUSY,
                                                             ABSTRACTCS_CMDERR_MASK, PROGBUF_FAST_STREAM_POLL_LIMIT, NULL);
                riscv_dtm_set_idle_override(0U);
            }
        }

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
        if (prime && words > 1U && status == PROBER_STATUS_OK && rd_wch_x315())
            status = rd_wch_stop_data0();
        else
#endif
            status = stop_program_buffer_autoexec(status);
        if (status == PROBER_STATUS_OK) {
            return PROBER_STATUS_OK;
        }
        if (status != PROBER_STATUS_BUSY) {
            return status;
        }

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
        if (rd_wch_x315()) return status;
#endif
        /* DATA0 writes are side-effecting. If the transport reports BUSY after
         * accepting a trigger, s0 is the exact next address because every
         * Program Buffer execution advances it immediately after its store. */
        status = rd_abstract_read_register_raw(GPR_S0_ABSTRACT_REGNO, 4U, &pointer);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((pointer < segment_address) || (pointer > address + length) || (((pointer - address) & 3U) != 0U)) {
            return PROBER_STATUS_IO_FAULT;
        }
        committed = (size_t)(pointer - address);
        if (committed == length) {
            return PROBER_STATUS_OK;
        }
        if (retries >= PROGBUF_STREAM_RETRY_LIMIT) {
            return PROBER_STATUS_BUSY;
        }
        ++retries;
        status = PROBER_STATUS_OK;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t program_buffer_data_window_write(uint64_t address, const uint8_t *data, size_t length, uint32_t data_base, bool fast_tail)
{
    size_t committed = 0U;
    size_t bulk = length & ~(PROGBUF_DATA_WINDOW_LENGTH - 1U);
    uint8_t retries = 0U;
    uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC;
    probex_status_t status = install_data_window_program_buffer(true, data_base);

    while ((status == PROBER_STATUS_OK) && (committed < bulk)) {
        uint64_t segment_address = address + committed;
        uint64_t pointer = segment_address;
        size_t remaining_groups = (bulk - committed) / PROGBUF_DATA_WINDOW_LENGTH;
        uint8_t index;

        status = rd_abstract_write_register_raw(GPR_S0_ABSTRACT_REGNO, 4U, segment_address, false);
        for (index = 0U; (status == PROBER_STATUS_OK) && (index < PROGBUF_DATA_WINDOW_WORDS); ++index) {
            status = rd_dmi_write(DMI_DM_DATA0 + index, (uint32_t)rd_load_le_value(&data[committed + ((size_t)index * 4U)], 4U));
        }
        if (status == PROBER_STATUS_OK) {
            status = execute_program_buffer_command_once(command);
        }
        if ((status == PROBER_STATUS_OK) && (remaining_groups > 1U)) {
            status = rd_enable_autoexec(ABSTRACTAUTO_AUTOEXECDATA3, false);
        }

        if ((status == PROBER_STATUS_OK) && (remaining_groups > 1U)) {
            riscv_dtm_set_idle_override(riscv_debug_progbuf_stream_idle_cycles());
            status = riscv_dtm_dmi_stream_write_data4_polled(DMI_DM_DATA0, &data[committed + PROGBUF_DATA_WINDOW_LENGTH], remaining_groups - 1U,
                                                             DMI_DM_ABSTRACTCS, ABSTRACTCS_BUSY, ABSTRACTCS_CMDERR_MASK, PROGBUF_FAST_STREAM_POLL_LIMIT, true,
                                                             riscv_debug_progbuf_trigger_delay_us(), NULL);
            riscv_dtm_set_idle_override(0U);
        }

        status = stop_program_buffer_autoexec(status);
        if (status == PROBER_STATUS_OK) {
            committed = bulk;
            break;
        }
        if (status != PROBER_STATUS_BUSY) {
            return status;
        }

        status = rd_abstract_read_register_raw(GPR_S0_ABSTRACT_REGNO, 4U, &pointer);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((pointer < segment_address) || (pointer > address + bulk) || (((pointer - address) & (PROGBUF_DATA_WINDOW_LENGTH - 1U)) != 0U)) {
            return PROBER_STATUS_IO_FAULT;
        }
        committed = (size_t)(pointer - address);
        if (committed == bulk) {
            break;
        }
        if (retries >= PROGBUF_STREAM_RETRY_LIMIT) {
            return PROBER_STATUS_BUSY;
        }
        ++retries;
        status = install_data_window_program_buffer(true, data_base);
    }

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (committed >= length) {
        return PROBER_STATUS_OK;
    }
    if (fast_tail && (length - committed) >= PROGBUF_FAST_STREAM_MIN_LENGTH) {
        status = program_buffer_fast_stream_write(address + committed, &data[committed], length - committed, true, false);
    } else {
        status = scalar_program_buffer_write(address + committed, 4U, &data[committed], length - committed, 4U);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t program_buffer_stream_write(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length, uint8_t xlen_bytes,
                                                   bool fast_stream, bool compressed)
{
    if (fast_stream) {
        return program_buffer_fast_stream_write(address, data, length, compressed, false);
    }
    size_t committed = 0U;
    uint8_t retries = 0U;
    uint32_t command = ((xlen_bytes == 8U ? 3UL : 2UL) << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | COMMAND_WRITE | COMMAND_POSTEXEC | GPR_S1_ABSTRACT_REGNO;

    while (committed < length) {
        uint64_t segment_address = address + committed;
        uint64_t pointer = segment_address;
        size_t offset;
        probex_status_t status;

        status = install_stream_program_buffer(access_size, true);

        if (status == PROBER_STATUS_OK) {
            status = rd_abstract_write_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, segment_address, false);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_write(DMI_DM_DATA0, (uint32_t)rd_load_le_value(&data[committed], access_size));
        }
        if (status == PROBER_STATUS_OK) {
            status = execute_program_buffer_command_once(command);
        }
        if ((status == PROBER_STATUS_OK) && (committed + access_size < length)) {
            status = rd_enable_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, false);
        }
        for (offset = committed + access_size; (status == PROBER_STATUS_OK) && (offset < length); offset += access_size) {
            status = program_buffer_dmi_with_status(RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_DATA0, (uint32_t)rd_load_le_value(&data[offset], access_size), NULL);
        }
        status = stop_program_buffer_autoexec(status);
        if (status == PROBER_STATUS_OK) {
            return PROBER_STATUS_OK;
        }
        if (status != PROBER_STATUS_BUSY) {
            return status;
        }

        /* A BUSY response from a side-effecting DATA0/COMMAND DMI request is
         * ambiguous on this DM: the store may already have executed. Read the
         * Program Buffer pointer and resume strictly after the committed
         * prefix, never replaying a store whose completion is uncertain. */
        status = rd_abstract_read_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, &pointer);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((pointer < segment_address) || (pointer > address + length) || !riscv_debug_aligned64(pointer - address, access_size)) {
            return PROBER_STATUS_IO_FAULT;
        }
        committed = (size_t)(pointer - address);
        if (committed == length) {
            return PROBER_STATUS_OK;
        }
        if (retries >= PROGBUF_STREAM_RETRY_LIMIT) {
            return PROBER_STATUS_BUSY;
        }
        ++retries;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t program_buffer_stream_read(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, uint8_t xlen_bytes)
{
    size_t element_count = length / access_size;
    size_t autoexec_count = element_count - 2U;
    uint32_t command = ((xlen_bytes == 8U ? 3UL : 2UL) << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | COMMAND_POSTEXEC | GPR_S1_ABSTRACT_REGNO;
    uint8_t attempt;

    for (attempt = 0U; attempt <= PROGBUF_STREAM_RETRY_LIMIT; ++attempt) {
        uint64_t value;
        uint32_t low;
        size_t index;
        probex_status_t status;

        status = install_stream_program_buffer(access_size, false);

        if (status == PROBER_STATUS_OK) {
            status = rd_abstract_write_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, address, false);
        }
        /* Prime s1 with the first element without transferring stale register
         * contents to DATA0. */
        if (status == PROBER_STATUS_OK) {
            status = execute_program_buffer_command_once(((xlen_bytes == 8U ? 3UL : 2UL) << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC);
        }
        /* Transfer element 0 to DATA0, then load element 1 into s1. */
        if (status == PROBER_STATUS_OK) {
            status = execute_program_buffer_command_once(command);
        }
        if ((status == PROBER_STATUS_OK) && (autoexec_count != 0U)) {
            status = rd_enable_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, false);
            for (index = 0U; (status == PROBER_STATUS_OK) && (index < autoexec_count); ++index) {
                status = program_buffer_dmi_with_status(RISCV_DTM_DMI_OPERATION_READ, DMI_DM_DATA0, 0U, &low);
                if (status == PROBER_STATUS_OK) {
                    rd_store_le_value(&data[index * access_size], access_size, low);
                }
            }
        }
        status = stop_program_buffer_autoexec(status);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_DATA0, &low);
            if (status == PROBER_STATUS_OK) {
                rd_store_le_value(&data[autoexec_count * access_size], access_size, low);
            }
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_abstract_read_register_raw(GPR_S1_ABSTRACT_REGNO, xlen_bytes, &value);
            if (status == PROBER_STATUS_OK) {
                rd_store_le_value(&data[(element_count - 1U) * access_size], access_size, value);
            }
        }
        if ((status != PROBER_STATUS_BUSY) || (attempt == PROGBUF_STREAM_RETRY_LIMIT)) {
            return status;
        }
        /* Reads have no target-memory side effects, so a BUSY response can be
         * recovered by restarting the stream after the DTM adaptive-idle
         * logic has increased the request spacing. */
    }
    return PROBER_STATUS_BUSY;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t scalar_program_buffer_read(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, uint8_t xlen_bytes)
{
    size_t offset;
    uint64_t value;
    probex_status_t status = install_scalar_program_buffer(access_size, false);

    for (offset = 0U; (status == PROBER_STATUS_OK) && (offset < length); offset += access_size) {
        status = rd_abstract_write_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, address + offset, true);
        if (status == PROBER_STATUS_OK) {
            status = rd_abstract_read_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, &value);
        }
        if (status == PROBER_STATUS_OK) {
            rd_store_le_value(&data[offset], access_size, value);
        }
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t scalar_program_buffer_write(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length, uint8_t xlen_bytes)
{
    size_t offset;
    probex_status_t status = install_scalar_program_buffer(access_size, true);

    for (offset = 0U; (status == PROBER_STATUS_OK) && (offset < length); offset += access_size) {
        status = rd_abstract_write_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, address + offset, false);
        if (status == PROBER_STATUS_OK) {
            status = rd_abstract_write_register_raw(GPR_S1_ABSTRACT_REGNO, xlen_bytes, rd_load_le_value(&data[offset], access_size), true);
        }
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t restore_scratch_prepared(uint16_t regno, uint8_t xlen_bytes, uint64_t value,
                                               probex_status_t status, bool prepared)
{
    probex_status_t restore_status = rd_abstract_write_register_prepared(regno, xlen_bytes, value, false, prepared);

    if (restore_status != PROBER_STATUS_OK) {
        g_rd_context_restore_failed = true;
        rd_invalidate_context();
        return restore_status;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t restore_scratch_register(uint16_t regno, uint8_t xlen_bytes, uint64_t value, probex_status_t status)
{
    return restore_scratch_prepared(regno, xlen_bytes, value, status, false);
}

/* Debug 0.13.2 section 3.7 and Debug 1.0 section 4.9.2 permit progbuf
 * to clobber DPC only if non-postexec abstract DPC access exists. Unsupported
 * access at the verified hart XLEN is the specified non-clobbering case,
 * not a reason to emulate the read via progbuf. */
PROBER_DEBUG_RAMFUNC
static probex_status_t save_program_buffer_dpc(uint8_t width, uint64_t *dpc, bool *saved, bool prepared)
{
    *saved = false;
    probex_status_t status = rd_abstract_read_register_prepared(0x7b1U, width, dpc, prepared, false);
    if (status == PROBER_STATUS_OK) {
        *saved = true;
    } else if ((status == PROBER_STATUS_UNAVAILABLE) && (g_rd_debug.info.last_cmderr == 2U)) {
        return rd_clear_abstract_error();
    }
    return status;
}

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
/* RVSWD DATA1 saves three GPRs and the program window. On X315 the
 * cheaper DATA0 stream wins through 128 B (abstract) or 64 B (ProgBuf).
 * A scalar head or tail adds at least another 48 B worth of setup. */
static bool wch_prefer_data0(uint64_t address, size_t length, bool progbuf)
{
    const size_t limit = (progbuf ? 64U : 128U) + (((address | length) & 4U) ? 48U : 0U);
    return length <= limit && rd_wch_x315();
}
#endif

#if PROBEX_ENABLE_WCH && (defined(PROBEX_WCH_SDI_NATIVE_CLOCK) || defined(PROBEX_WCH_PACKED_RVSWD))
static bool wch_short_program(uint64_t address, size_t length, uint8_t access_size)
{
    if (access_size != 4U || (address & 3U) || !length || (length & 3U) ||
        length > direct_dmi_sram_remaining(address)) return false;
#ifdef PROBEX_WCH_PACKED_RVSWD
    if (wch_prefer_data0(address, length, true)) return true;
#endif
#ifdef PROBEX_WCH_SDI_NATIVE_CLOCK
    return debug_transport_get_status().type == DEBUG_TRANSPORT_WCH_SDI;
#else
    return false;
#endif
}
#endif

/* A scalar load uses s0, a stream or store also needs s1, and DATA1
 * programs also need a0. DPC always restores last. The saved context is
 * local to this request, including when dispatch falls back to a cold path. */
typedef struct {
    unsigned count;
    uint32_t values[4];
} wch_scratch_t;

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
static probex_status_t wch_scratch_transfer(wch_scratch_t *scratch, bool write)
{
    static const uint16_t regs[] = {GPR_A0_ABSTRACT_REGNO, GPR_S1_ABSTRACT_REGNO, GPR_S0_ABSTRACT_REGNO, 0x7b1U};
    return rd_wch_registers(regs + 4U - scratch->count, scratch->values, scratch->count, write, NULL);
}
#endif

/* Called only after rd_validate_memory_request refreshed this session.
 * Cold discovery, a reset, active AUTOEXEC and sticky errors still use
 * the full quiesce sequence before any DATA register access. */
PROBER_DEBUG_RAMFUNC
static probex_status_t begin_program_buffer_transfer(uint64_t address, size_t length, uint8_t access_size,
                                                     uint8_t *width, uint64_t *dpc, bool *saved,
                                                     wch_scratch_t *scratch, bool write)
{
    probex_status_t status;
    scratch->count = 0U;
    (void)write;
#if PROBEX_ENABLE_WCH && (defined(PROBEX_WCH_SDI_NATIVE_CLOCK) || defined(PROBEX_WCH_PACKED_RVSWD))
    if (g_rd_debug.selected_hart_xlen == 4U && g_rd_debug.info.progbufsize >= 2U &&
        wch_short_program(address, length, access_size)) {
        uint32_t dmstatus, abstractcs, autoexec;
        status = rd_read_hart_status_after_refresh(&dmstatus);
        if (status == PROBER_STATUS_OK)
            status = rd_validate_selected_hart(dmstatus, true);
        if (status != PROBER_STATUS_OK)
            return status;
        if (g_rd_debug.selected_hart_xlen == 4U) {
            status = PROBER_STATUS_UNAVAILABLE;
#ifdef PROBEX_WCH_PACKED_RVSWD
            if (rd_wch_x315()) {
                autoexec = UINT32_MAX;
                status = rd_wch_autoexec(&abstractcs, &autoexec);
            }
#endif
            if (status == PROBER_STATUS_UNAVAILABLE) {
                status = rd_wait_abstract_idle(&abstractcs);
                if (status == PROBER_STATUS_OK)
                    status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &autoexec);
            }
            if (status != PROBER_STATUS_OK) {
                rd_invalidate_context();
                return status;
            }
            if (!(abstractcs & (ABSTRACTCS_BUSY | ABSTRACTCS_CMDERR_MASK)) && !autoexec) {
                *width = 4U;
#ifdef PROBEX_WCH_PACKED_RVSWD
                if (rd_wch_x315()) {
                    scratch->count = write || length > 4U ? 3U : 2U;
                    status = wch_scratch_transfer(scratch, false);
                    if (status == PROBER_STATUS_OK) {
                        *dpc = scratch->values[scratch->count - 1U];
                        *saved = true;
                    }
                    return status;
                }
#endif
                return save_program_buffer_dpc(4U, dpc, saved, true);
            }
        }
    }
#endif
    status = stop_program_buffer_autoexec(PROBER_STATUS_OK);
    if (status == PROBER_STATUS_OK)
        status = prepare_program_buffer_memory(address, length, access_size, width);
    return status == PROBER_STATUS_OK ? save_program_buffer_dpc(*width, dpc, saved, false) : status;
}

#if PROBEX_ENABLE_WCH && (defined(PROBEX_WCH_SDI_NATIVE_CLOCK) || defined(PROBEX_WCH_PACKED_RVSWD))
/* The caller has disabled AUTOEXEC and just completed a checked DPC read.
 * Scalar lw s0,0(s0) leaves s1 untouched. Each prepared command still
 * checks BUSY and CMDERR before the next DATA0 access. */
PROBER_DEBUG_RAMFUNC
static probex_status_t try_wch_program_buffer(uint64_t address, uint8_t *dst, const uint8_t *src,
                                             size_t length, uint64_t dpc, wch_scratch_t *scratch, bool *handled)
{
    *handled = false;
    const bool stream = length > 4U;
    if (stream) {
        /* Use the three RV32I instructions when they fit. This avoids a
         * MISA transaction without assuming compressed ISA support. */
        if (g_rd_debug.info.progbufsize < 3U || !g_rd_debug.info.datacount)
            return PROBER_STATUS_OK;
        bool available;
        probex_status_t rc = rd_probe_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, &available);
        if (rc != PROBER_STATUS_OK || !available)
            return rc;
    }
    *handled = true;
    uint64_t s0 = 0U, s1 = 0U, value;
    probex_status_t status = PROBER_STATUS_OK;
    if (!scratch->count) {
        status = rd_abstract_read_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, &s0, true, false);
        if ((src || stream) && status == PROBER_STATUS_OK)
            status = rd_abstract_read_register_prepared(GPR_S1_ABSTRACT_REGNO, 4U, &s1, true, false);
    }
    if (!stream && status == PROBER_STATUS_OK)
        status = install_scalar_program_buffer(4U, src != NULL);
    if (status != PROBER_STATUS_OK)
        return status;

    if (stream) {
        status = src ? program_buffer_fast_stream_write(address, src, length, false, true)
                     : program_buffer_fast_stream_read(address, dst, length, false, true);
    } else {
        status = rd_abstract_write_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, address, !src, true);
        if (status == PROBER_STATUS_OK) {
            if (src)
                status = rd_abstract_write_register_prepared(GPR_S1_ABSTRACT_REGNO, 4U, rd_load_le_value(src, 4U), true, true);
            else
                status = rd_abstract_read_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, &value, true, false);
        }
    }
    /* Streams verify AUTOEXEC off before returning success. Scalar
     * operations leave it off. Re-establish idle on any error. */
    if (status != PROBER_STATUS_OK) {
        probex_status_t cleanup = stop_program_buffer_autoexec(PROBER_STATUS_OK);
        if (cleanup != PROBER_STATUS_OK) {
            g_rd_context_restore_failed = true;
            rd_invalidate_context();
            return cleanup;
        }
    }
#ifdef PROBEX_WCH_PACKED_RVSWD
    if (scratch->count) {
        const probex_status_t cleanup = wch_scratch_transfer(scratch, true);
        if (cleanup != PROBER_STATUS_OK) {
            g_rd_context_restore_failed = true;
            rd_invalidate_context();
            return cleanup;
        }
    } else
#endif
    {
        if (src || stream)
            status = restore_scratch_prepared(GPR_S1_ABSTRACT_REGNO, 4U, s1, status, status == PROBER_STATUS_OK);
        status = restore_scratch_prepared(GPR_S0_ABSTRACT_REGNO, 4U, s0, status, status == PROBER_STATUS_OK);
        status = restore_scratch_prepared(0x7b1U, 4U, dpc, status, status == PROBER_STATUS_OK);
    }
    if (status == PROBER_STATUS_OK) {
        if (stream)
            g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_PROGBUF_BURST;
        else if (dst)
            rd_store_le_value(dst, 4U, value);
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_PROGBUF;
    }
    return status;
}
#endif

#ifdef RD_CAPTURE_PIPELINE
/* Only direct spans whose addresses have already passed validation share
 * a pending word. Stack and pointer dependencies always drain first. */
PROBER_DEBUG_RAMFUNC
static probex_status_t capture_spans(const riscv_debug_read_span_t *spans, unsigned count, uint8_t *out)
{
    const uint32_t access = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER;
    const uint32_t prime = access | COMMAND_WRITE | COMMAND_POSTEXEC | GPR_S0_ABSTRACT_REGNO;
    const uint32_t publish = access | GPR_S1_ABSTRACT_REGNO;
    uint8_t *pending = NULL;
    for (unsigned n = 0; n < count; ++n) {
        uint32_t value;
        probex_status_t status = rd_capture_command(prime, &spans[n].address, pending ? &value : NULL);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (pending) {
            probex_store_le32(pending, value);
            pending = NULL;
        }
        for (unsigned i = 0; i < spans[n].words; ++i) {
            /* The final transfer publishes s1 without touching the next address. */
            const uint32_t cmd = publish | (i + 1U < spans[n].words ? COMMAND_POSTEXEC : 0U);
            status = rd_capture_command(cmd, NULL, pending ? &value : NULL);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            if (pending) {
                probex_store_le32(pending, value);
            }
            pending = out;
            out += 4U;
        }
    }
    if (!pending) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    uint32_t last;
    probex_status_t status = rd_dmi_read(DMI_DM_DATA0, &last);
    if (status == PROBER_STATUS_OK) {
        probex_store_le32(pending, last);
    }
    return status;
}
#endif

/* All transport scheduling stays below the DM API. Postexec primes the first
 * word of each new span. The final transfer must not load the next address. */
PROBER_DEBUG_RAMFUNC
static probex_status_t readv_span(const riscv_debug_read_span_t *span, uint8_t *out)
{
#ifdef RD_CAPTURE_PIPELINE
    if (rd_capture_pipeline_available()) {
        return capture_spans(span, 1U, out);
    }
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (span->words > 1U && cjtag_short_program(4U, 4U * span->words, 4U)) {
        return cjtag_transfer_installed(span->address, out, NULL, 4U * span->words, true);
    }
#endif
    const uint32_t transfer = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | GPR_S1_ABSTRACT_REGNO;
    probex_status_t status =
        rd_abstract_write_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, span->address, true, true);
    for (unsigned i = 0; i < span->words && status == PROBER_STATUS_OK; ++i) {
        uint32_t value;
        uint32_t command = transfer | (i + 1U < span->words ? COMMAND_POSTEXEC : 0U);
        status = program_buffer_dmi_with_status(RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_COMMAND, command, NULL);
        if (status == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_DATA0, &value);
        }
        if (status == PROBER_STATUS_OK) {
            probex_store_le32(out + 4U * i, value);
        }
    }
    return status;
}

/* Neither snapshot path arms AUTOEXEC. Verify both registers in one
 * read-only transaction. On a dirty DM use the full idle/clear/verify path. */
PROBER_DEBUG_RAMFUNC
static probex_status_t verify_readv_idle(uint8_t *cmderr)
{
    uint32_t abstractcs, automatic;
    probex_status_t status = riscv_dtm_dmi_read_after(DMI_DM_ABSTRACTCS, 0U, &abstractcs,
                                                    DMI_DM_ABSTRACTAUTO, &automatic);
    if (status != PROBER_STATUS_OK) {
        return rd_note_pipeline_status(status);
    }
    if (automatic || (abstractcs & (ABSTRACTCS_BUSY | ABSTRACTCS_CMDERR_MASK))) {
        return quiesce_program_buffer_autoexec(cmderr);
    }
    *cmderr = 0U;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t begin_readv(riscv_debug_register_batch_t *batch)
{
    if (g_rd_context_restore_failed) {
        return PROBER_STATUS_INVALID_STATE;
    }
    probex_status_t status = batch->read_snapshot ? PROBER_STATUS_OK : riscv_debug_begin_register_reads(batch);
    if (status != PROBER_STATUS_OK || !batch->read_snapshot) {
        return status == PROBER_STATUS_OK ? PROBER_STATUS_INVALID_STATE : status;
    }
    uint8_t cmderr = 0U;
    status = verify_readv_idle(&cmderr);
    if (status != PROBER_STATUS_OK || cmderr != 0U) {
        return status == PROBER_STATUS_OK ? rd_map_cmderr(cmderr) : status;
    }
    /* begin_register_reads already validated this hart and reset epoch. */
    uint8_t xlen = g_rd_debug.selected_hart_xlen;
    if (!xlen) {
        status = rd_discover_selected_hart_xlen(&xlen);
    }
    if (status != PROBER_STATUS_OK || xlen != 4U || g_rd_debug.info.progbufsize < 3U || !g_rd_debug.info.datacount) {
        return status == PROBER_STATUS_OK ? PROBER_STATUS_UNAVAILABLE : status;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t finish_readv(probex_status_t status, uint64_t s0, uint64_t s1, uint64_t dpc, bool have_dpc)
{
    /* Never restore a GPR through DATA0 until idle and autoexec-off are proven. */
    uint8_t cmderr = 0;
    probex_status_t cleanup = status == PROBER_STATUS_OK ? verify_readv_idle(&cmderr) :
                                                       quiesce_program_buffer_autoexec(&cmderr);
    if (cleanup != PROBER_STATUS_OK) {
        g_rd_context_restore_failed = true;
        rd_invalidate_context();
        return cleanup;
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_map_cmderr(cmderr);
    }
    status = restore_scratch_prepared(GPR_S1_ABSTRACT_REGNO, 4U, s1, status, status == PROBER_STATUS_OK);
    status = restore_scratch_prepared(GPR_S0_ABSTRACT_REGNO, 4U, s0, status, status == PROBER_STATUS_OK);
    if (have_dpc) {
        status = restore_scratch_prepared(0x7b1U, 4U, dpc, status, status == PROBER_STATUS_OK);
    }
    return status;
}

/* Only the first PC is an instruction address. A return address identifies
 * the previous call site, including a compressed call at the end of a FDE. */
static bool stop_cfi_matches(const riscv_stop_range_t *ranges, unsigned count, uint32_t pc, unsigned level)
{
    if (!pc || (pc & 1U)) {
        return false;
    }
    uint32_t lookup = level ? pc - 2U : pc;
    for (unsigned i = 0; i < count; ++i) {
        if (lookup < ranges[i].end) {
            return lookup >= ranges[i].start;
        }
    }
    return false;
}

/* A root reference must name one captured GPR or four bytes within a single
 * requested RAM span. It cannot straddle spans or refer to the growing trace. */
static probex_status_t validate_walk(const riscv_debug_walk_t *walk, const riscv_debug_read_span_t *spans,
                                     unsigned count, size_t reg_bytes, size_t room)
{
    if (!walk->budget || walk->budget > 1024U || walk->range_count > 4U ||
        !walk->path_count || walk->path_count > 64U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    for (unsigned i = 0; i < walk->range_count; ++i) {
        uint32_t size = walk->length[i];
        if (!size || size > 65536U || walk->start[i] > UINT32_MAX - (size - 1U)) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
    }
    for (unsigned i = 0; i < walk->path_count; ++i) {
        const riscv_walk_path_t *path = &walk->paths[i];
        unsigned width = path->width;
        if (!path->depth || path->depth > 3U || !width || width > 8U || (width & (width - 1U))) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        size_t pos = path->source;
        if (pos == UINT16_MAX || (pos < reg_bytes && !(pos & 3U))) {
            continue;
        }
        size_t base = reg_bytes;
        bool valid = false;
        for (unsigned j = 0; j < count; ++j) {
            size_t end = base + 4U * spans[j].words;
            if (pos >= base && pos + 4U <= end) {
                valid = true;
                break;
            }
            base = end;
        }
        if (!valid) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
    }
    /* One record per distinct run, at least one word per run. */
    unsigned records = walk->path_count * 3U;
    if (records > walk->budget / 4U) {
        records = walk->budget / 4U;
    }
    return room >= 1U + 6U * records + walk->budget ? PROBER_STATUS_OK : PROBER_STATUS_OVERFLOW;
}

typedef struct {
    uint32_t address;
    uint8_t index;
    uint8_t range;
    uint8_t skip;
    uint8_t length;
} walk_load_t;

/* The pointer itself and all bytes touched by the aligned load must be in
 * the same caller-authorized range. Keep exclusive ends wide at 0xffffffff. */
static bool walk_location(const riscv_debug_walk_t *walk, uint32_t ptr, uint32_t offset,
                          unsigned width, walk_load_t *load)
{
    if (!ptr || offset > UINT32_MAX - ptr) {
        return false;
    }
    const uint32_t address = ptr + offset;
    const uint64_t mask = width == 8U ? 7U : 3U;
    const uint32_t start = address & ~(uint32_t)mask;
    const uint64_t end = ((uint64_t)address + width + mask) & ~mask;
    for (unsigned i = 0; i < walk->range_count; ++i) {
        uint64_t limit = (uint64_t)walk->start[i] + walk->length[i];
        if (ptr >= walk->start[i] && ptr < limit && start >= walk->start[i] && end <= limit) {
            load->range = (uint8_t)i;
            load->address = start;
            load->skip = (uint8_t)(address - start);
            load->length = (uint8_t)(end - start);
            return true;
        }
    }
    return false;
}

/* The response is also the per-call read cache. Only previous indirect
 * reads in this same range are eligible, never the unrestricted root data. */
static const uint8_t *walk_cached(const uint8_t *record, const uint8_t *end, const walk_load_t *load)
{
    while (record < end) {
        uint32_t base = probex_load_le32(record + 1U);
        unsigned bytes = 4U * record[5];
        if (record[0] == load->range && load->address >= base &&
            (uint64_t)load->address + load->length <= (uint64_t)base + bytes) {
            return record + 6U + (load->address - base) + load->skip;
        }
        record += 6U + bytes;
    }
    return NULL;
}

/* Schedule one dependency level at a time. Returning the exact trace lets
 * the host verify blocked paths, coalescing, and the aligned byte budget. */
PROBER_DEBUG_RAMFUNC
static probex_status_t execute_walk(const riscv_debug_walk_t *walk, uint8_t *out, size_t *pos,
                                   probex_status_t (*read_span)(const riscv_debug_read_span_t *, uint8_t *))
{
    uint32_t ptr[64];
    walk_load_t loads[64];
    unsigned left = walk->budget;
    uint8_t *records = out + (*pos)++;
    *records = 0U;
    for (unsigned i = 0; i < walk->path_count; ++i) {
        const riscv_walk_path_t *path = &walk->paths[i];
        ptr[i] = path->source == UINT16_MAX ? path->literal : probex_load_le32(out + path->source);
    }
    for (unsigned step = 0; step < 3U; ++step) {
        unsigned n = 0;
        for (unsigned i = 0; i < walk->path_count; ++i) {
            const riscv_walk_path_t *path = &walk->paths[i];
            if (step >= path->depth || !ptr[i]) {
                continue;
            }
            walk_load_t load = { .index = (uint8_t)i };
            bool next = step + 1U < path->depth;
            bool allowed = walk_location(walk, ptr[i], path->offsets[step], next ? 4U : path->width, &load);
            ptr[i] = 0U;
            if (!allowed) {
                continue;
            }
            const uint8_t *cached = walk_cached(records + 1U, out + *pos, &load);
            if (cached) {
                if (next) {
                    ptr[i] = probex_load_le32(cached);
                }
                continue;
            }
            unsigned j = n++;
            while (j && (loads[j - 1U].range > load.range ||
                         (loads[j - 1U].range == load.range && loads[j - 1U].address > load.address))) {
                loads[j] = loads[j - 1U];
                --j;
            }
            loads[j] = load;
        }
        for (unsigned i = 0; i < n;) {
            const walk_load_t first = loads[i];
            if (first.length > left) {
                ++i;
                continue;
            }
            unsigned bytes = first.length;
            unsigned end = i + 1U;
            while (end < n && loads[end].range == first.range) {
                uint32_t delta = loads[end].address - first.address;
                if (delta > bytes || delta + loads[end].length > left || delta + loads[end].length > 256U) {
                    break;
                }
                if (bytes < delta + loads[end].length) {
                    bytes = delta + loads[end].length;
                }
                ++end;
            }
            const riscv_debug_read_span_t span = { .address = first.address, .words = (uint8_t)(bytes / 4U) };
            uint8_t *record = out + *pos;
            record[0] = first.range;
            probex_store_le32(record + 1U, span.address);
            record[5] = span.words;
            probex_status_t status = read_span(&span, record + 6U);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            ++*records;
            *pos += 6U + bytes;
            left -= bytes;
            for (; i < end; ++i) {
                unsigned k = loads[i].index;
                if (step + 1U < walk->paths[k].depth) {
                    ptr[k] = probex_load_le32(record + 6U + (loads[i].address - first.address) + loads[i].skip);
                }
            }
        }
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t validate_readv(uint32_t gprs, const riscv_debug_read_span_t *spans, uint8_t count,
                                      const riscv_debug_walk_t *walk, size_t capacity)
{
    if (!spans || (!count && !walk) || count > RISCV_DEBUG_READV_MAX_SPANS) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    size_t length = 0;
    for (unsigned i = 0; i < count; ++i) {
        const size_t bytes = 4U * spans[i].words;
        if (!bytes || bytes > 256U || (spans[i].address & 3U) || spans[i].address > UINT32_MAX - (bytes - 1U)) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        length += bytes;
    }
    size_t register_bytes = 0U;
    for (uint32_t bits = gprs; bits; bits &= bits - 1U) {
        register_bytes += 4U;
    }
    if (length > 1024U || length + register_bytes > capacity) {
        return PROBER_STATUS_OVERFLOW;
    }
    if (walk) {
        probex_status_t valid = validate_walk(walk, spans, count, register_bytes, capacity - length - register_bytes);
        if (valid != PROBER_STATUS_OK) {
            return valid;
        }
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t readv_body(uint32_t gprs, const riscv_debug_read_span_t *spans, uint8_t count,
                                  const riscv_debug_walk_t *walk, uint8_t *out, size_t *length,
                                  uint64_t s0, uint64_t s1, bool installed)
{
    probex_status_t status = PROBER_STATUS_OK;
    size_t pos = 0;
    for (unsigned n = 0; n < 32U && status == PROBER_STATUS_OK; ++n) {
        if (!(gprs & (1UL << n))) {
            continue;
        }
        uint64_t value = n == 8U ? s0 : s1;
        if (n != 8U && n != 9U) {
            status = rd_abstract_read_register_prepared((uint16_t)(0x1000U + n), 4U, &value, true, true);
        }
        if (status == PROBER_STATUS_OK) {
            probex_store_le32(out + pos, (uint32_t)value);
            pos += 4U;
        }
    }
    if (status == PROBER_STATUS_OK && !installed) {
        status = install_stream_program_buffer(4U, false);
    }
    if (status != PROBER_STATUS_OK) {
        /* The caller owns any earlier postexec scratch state. */
        return status;
    }
#ifdef RD_CAPTURE_PIPELINE
    if (count && rd_capture_pipeline_available()) {
        status = capture_spans(spans, count, out + pos);
        for (unsigned i = 0; i < count; ++i) {
            pos += 4U * spans[i].words;
        }
    } else
#endif
    {
        for (unsigned i = 0; i < count && status == PROBER_STATUS_OK; ++i) {
            status = readv_span(&spans[i], out + pos);
            pos += 4U * spans[i].words;
        }
    }
    if (walk && status == PROBER_STATUS_OK) {
        status = execute_walk(walk, out, &pos, readv_span);
    }
    *length = pos;
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_readv(uint32_t gprs, const riscv_debug_read_span_t *spans, uint8_t count,
                                  const riscv_debug_walk_t *walk, uint8_t *out, size_t capacity, size_t *written)
{
    if (!out || !written) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    *written = 0;
    probex_status_t valid = validate_readv(gprs, spans, count, walk, capacity);
    if (valid != PROBER_STATUS_OK) {
        return valid;
    }
    riscv_debug_register_batch_t batch = { 0 };
    probex_status_t status = begin_readv(&batch);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    uint64_t dpc = 0, s0 = 0, s1 = 0;
    bool have_dpc = false;
    /* After saving DPC (or clearing unsupported access), reuse each
     * verified completion until the first failure. No AUTOEXEC is armed. */
    status = save_program_buffer_dpc(4U, &dpc, &have_dpc, false);
    if (status == PROBER_STATUS_OK) {
        status = rd_abstract_read_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, &s0, true, true);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_abstract_read_register_prepared(GPR_S1_ABSTRACT_REGNO, 4U, &s1, true, true);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    size_t pos = SIZE_MAX;
    status = readv_body(gprs, spans, count, walk, out, &pos, s0, s1, false);
    if (pos == SIZE_MAX) {
        /* Register reads or program installation failed before any postexec. */
        return status;
    }
    status = finish_readv(status, s0, s1, dpc, have_dpc);
    if (status == PROBER_STATUS_OK) {
        status = riscv_debug_end_register_reads(&batch);
    }
    if (status == PROBER_STATUS_OK) {
        *written = pos;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t capture_stop(const riscv_stop_range_t *ranges, unsigned count, unsigned depth,
                                    riscv_stop_snapshot_t *result, riscv_debug_register_batch_t *batch,
                                    riscv_stop_walk_t *follow)
{
    probex_status_t status = begin_readv(batch);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    static const uint16_t regs[] = { CSR_DPC, 0x1002U, 0x1001U, GPR_S0_ABSTRACT_REGNO,
                                     GPR_A0_ABSTRACT_REGNO, GPR_A1_ABSTRACT_REGNO, CSR_DCSR, 0x300U };
    result->count = 0U;
#ifdef RD_CAPTURE_PIPELINE
    if (rd_capture_pipeline_available()) {
        status = rd_capture_registers(batch, regs, result->regs, 8U);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    } else
#endif
    {
        for (unsigned i = 0U; i < 8U; ++i) {
            uint64_t value;
            uint32_t next = i < 7U ? regs[i + 1U] : UINT32_MAX;
            status = riscv_debug_read_register_batch_item(batch, regs[i], 4U, &value, next);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            result->regs[i] = (uint32_t)value;
        }
    }

    const uint32_t start = result->regs[1];
    uint32_t sp = start, fp = result->regs[3], pc = result->regs[0];
    uint64_t s1 = 0U;
    while (result->count < depth && !(fp & 3U) && fp >= sp && fp - sp >= 8U &&
           fp - start <= 1024U * 1024U && stop_cfi_matches(ranges, count, pc, result->count)) {
        if (!result->count) {
            status = rd_abstract_read_register_prepared(GPR_S1_ABSTRACT_REGNO, 4U, &s1, true, true);
            if (status == PROBER_STATUS_OK) {
                status = install_stream_program_buffer(4U, false);
            }
            if (status != PROBER_STATUS_OK) {
                return status;
            }
        }
        const riscv_debug_read_span_t span = { .address = fp - 8U, .words = 2U };
        uint8_t *pair = result->pairs + 8U * result->count;
        status = readv_span(&span, pair);
        if (status != PROBER_STATUS_OK) {
            break;
        }
        ++result->count;
        sp = fp;
        fp = probex_load_le32(pair);
        pc = probex_load_le32(pair + 4U);
    }
    /* The host resolved locations against a previous hit. All guard bytes
     * must match before the first speculative RAM address can be used.
     * A miss returns the ordinary snapshot without executing the walk. */
    if (status == PROBER_STATUS_OK && follow && result->count == follow->expected.count &&
        !memcmp(result->regs, follow->expected.regs, sizeof(result->regs)) &&
        !memcmp(result->pairs, follow->expected.pairs, 8U * result->count)) {
        size_t pos = 0U;
        status = readv_body(follow->gprs, follow->spans, follow->count, &follow->walk, follow->out, &pos,
                            result->regs[3], s1, true);
        if (status == PROBER_STATUS_OK) {
            follow->written = pos;
        }
    }
    if (result->count || status != PROBER_STATUS_OK) {
        status = finish_readv(status, result->regs[3], s1, result->regs[0], true);
    }
    return status == PROBER_STATUS_OK ? riscv_debug_end_register_reads(batch) : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_stop_snapshot(const riscv_stop_range_t *ranges, unsigned count, unsigned depth,
                                         riscv_stop_snapshot_t *result, riscv_stop_wait_t *wait,
                                         riscv_stop_walk_t *follow)
{
    if (!result || (count && !ranges) || count > RISCV_STOP_MAX_RANGES || depth > RISCV_STOP_MAX_PAIRS) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    for (unsigned i = 0; i < count; ++i) {
        if (ranges[i].start >= ranges[i].end || ((ranges[i].start | ranges[i].end) & 1U) ||
            (i && ranges[i].start < ranges[i - 1U].end)) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
    }
    if (follow) {
        follow->written = 0U;
        if (!follow->out || !follow->expected.count || follow->expected.count > depth) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        probex_status_t valid = validate_readv(follow->gprs, follow->spans, follow->count,
                                               &follow->walk, follow->capacity);
        if (valid != PROBER_STATUS_OK) {
            return valid;
        }
    }
    riscv_debug_register_batch_t batch = { 0 };
    if (!wait) {
        return capture_stop(ranges, count, depth, result, &batch, follow);
    }
    if (!wait->limit || wait->limit > 64U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    wait->captured = false;
    wait->polls = 0U;
    wait->capture = PROBER_STATUS_OK;
    do {
        probex_status_t status = rd_observe_register_hart(&batch, &wait->hart);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        ++wait->polls;
        if (batch.read_snapshot) {
            /* Reuse the final poll as the opening guard. Preserve the halt receipt
             * even if scratch cleanup or the final generation check fails. */
            wait->capture = capture_stop(ranges, count, depth, result, &batch, follow);
            wait->captured = wait->capture == PROBER_STATUS_OK;
            return PROBER_STATUS_OK;
        }
    } while (wait->polls < wait->limit &&
             (wait->hart.flags & ~RISCV_HART_STATUS_RESUME_ACK) ==
                 (RISCV_HART_STATUS_RUNNING | RISCV_HART_STATUS_AUTHENTICATED) &&
             !(wait->hart.dmstatus & DMSTATUS_ANYNDMRESETPENDING));
    return PROBER_STATUS_OK;
}

#define WCH_DATA1_AUTOEXEC (1U << 1)
#define WCH_PAIR_SIZE 8U

/* The packed stream checks the last group before completion. While
 * AUTOEXEC is disabled, a plain DATA or PROGBUF access cannot launch a
 * command, so the next register transfer can reuse that idle check. */
#ifdef PROBEX_WCH_PACKED_RVSWD
#define WCH_PAIR_PREPARED true
#else
#define WCH_PAIR_PREPARED false
#endif

/* Only adjacent DATA0/1 and PROGBUF words are independent here. The
 * caller owns a halted hart and has verified that AUTOEXEC is off.
 * Never replay a partially executed window as individual DMI writes. */
static probex_status_t wch_pair_window(uint32_t *dst, const uint32_t *src, unsigned words)
{
    const unsigned start = words == 2U ? DMI_DM_DATA0 : DMI_DM_PROGBUF0;
#ifdef PROBEX_WCH_PACKED_RVSWD
    const probex_status_t batch = riscv_dtm_rvswd_window(start, dst, src, words);
    if (batch != PROBER_STATUS_UNAVAILABLE) return rd_note_pipeline_status(batch);
#endif
    for (unsigned i = 0; i < words; ++i) {
        const probex_status_t status = src ? rd_dmi_write(start + i, src[i]) : rd_dmi_read(start + i, &dst[i]);
        if (status != PROBER_STATUS_OK) return status;
    }
    return PROBER_STATUS_OK;
}

static probex_status_t wch_set_data1_autoexec(uint32_t mask, bool *supported)
{
    uint32_t value;
#ifdef PROBEX_WCH_PACKED_RVSWD
    if (wch_rvswd_x315()) {
        value = mask;
        const probex_status_t batch = rd_wch_autoexec(NULL, &value);
        if (batch != PROBER_STATUS_UNAVAILABLE) {
            *supported = batch == PROBER_STATUS_OK && value == mask;
            return batch;
        }
    }
#endif
    probex_status_t status = rd_dmi_write(DMI_DM_ABSTRACTAUTO, mask);
    if (status == PROBER_STATUS_OK)
        status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &value);
    *supported = status == PROBER_STATUS_OK && value == mask;
    return status;
}

static probex_status_t wch_quiesce_pairs(void)
{
#ifdef PROBEX_WCH_PACKED_RVSWD
    if (wch_rvswd_x315()) {
        uint32_t cs, mask = UINT32_MAX;
        const probex_status_t status = rd_wch_autoexec(&cs, &mask);
        if (status == PROBER_STATUS_OK) {
            if (!(cs & (ABSTRACTCS_BUSY | ABSTRACTCS_CMDERR_MASK)) && !mask)
                return PROBER_STATUS_OK;
        } else if (status != PROBER_STATUS_UNAVAILABLE) {
            return status;
        }
    }
#endif
    return stop_program_buffer_autoexec(PROBER_STATUS_OK);
}

static const uint32_t s_wch_pair_read_rvc[] = {
    0xc0884008U, /* c.lw a0,0(s0); c.sw a0,0(s1) */
    0xc0c84048U, /* c.lw a0,4(s0); c.sw a0,4(s1) */
    0x90020421U, /* c.addi s0,8; c.ebreak */
};

static const uint32_t s_wch_pair_write_rvc[] = {
    0xc0084088U, /* c.lw a0,0(s1); c.sw a0,0(s0) */
    0xc04840c8U, /* c.lw a0,4(s1); c.sw a0,4(s0) */
    0x90020421U, /* c.addi s0,8; c.ebreak */
};

static probex_status_t wch_program_buffer_pair_transfer(uint64_t address, uint8_t *read_data,
                                                         const uint8_t *write_data, size_t length, uint32_t data_base,
                                                         unsigned program_words)
{
    const bool write = write_data != NULL;
    /* s0 points to SRAM, s1 to DATA0, and a0 carries each word. */
    const uint32_t load = write ? 0x0004a503U : 0x00042503U; /* lw a0,0(s1/s0) */
    const uint32_t store = write ? 0x00a42023U : 0x00a4a023U; /* sw a0,0(s0/s1) */
    const uint32_t program[] = {
        load, store, load | (4U << 20), store | (4U << 7),
        0x00840413U, RISCV_INSN_EBREAK, /* addi s0,s0,8; ebreak */
    };
    const uint32_t *instructions = program_words == 3U
        ? (write ? s_wch_pair_write_rvc : s_wch_pair_read_rvc) : program;
    bool allow_burst = true;
#ifdef PROBEX_WCH_PACKED_RVSWD
    /* X315 on HSI can finish the first pair but still be busy during
     * the following four. Check both RCC routing and the PLL reference
     * with AUTOEXEC disarmed and DATA0/1 saved. Do not retain a clock
     * decision over a debugger write or a resume. No RCC writes here. */
    allow_burst = wch_rvswd_x315() && wch_rvswd_pullup_ack();
    for (unsigned i = 0U; allow_burst && i < 2U; ++i) {
        /* RV32 and a clean previous command were checked while
         * saving the registers. DATA1 holds the memory address. */
        uint32_t clock;
        probex_status_t rc = rd_wch_command(DMI_DM_DATA1, i ? 0x4002102cU : 0x40021004U,
                                            COMMAND_TYPE_ACCESS_MEMORY | (2UL << COMMAND_AAMSIZE_SHIFT), &clock);
        if (rc != PROBER_STATUS_OK)
            return rc;
        allow_burst = clock == (i ? 0x10000101U : 0x3060010aU);
    }
#endif
    probex_status_t status = wch_pair_window(NULL, instructions, program_words);
    if (status == PROBER_STATUS_OK)
        status = rd_abstract_write_register_prepared(GPR_S1_ABSTRACT_REGNO, 4U, data_base, false, WCH_PAIR_PREPARED);
    if (status == PROBER_STATUS_OK)
        status = rd_abstract_write_register_prepared(GPR_S0_ABSTRACT_REGNO, 4U, address, false, WCH_PAIR_PREPARED);
    if (write && status == PROBER_STATUS_OK) {
        const uint32_t first[2] = {probex_load_le32(write_data), probex_load_le32(write_data + 4U)};
        status = wch_pair_window(NULL, first, 2U);
    }
    if (status == PROBER_STATUS_OK) {
        /* The S0 write checked ABSTRACTCS. Loading the first pair
         * with AUTOEXEC off cannot start another abstract command. */
        const uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC;
#ifdef PROBEX_WCH_PACKED_RVSWD
        status = wch_rvswd_x315() ? rd_wch_command(0U, 0U, command, NULL)
                                  : program_buffer_dmi_with_status(RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_COMMAND, command, NULL);
#else
        status = execute_program_buffer_command_once(command);
#endif
    }
    if (status == PROBER_STATUS_OK) {
        bool armed;
        status = wch_set_data1_autoexec(WCH_DATA1_AUTOEXEC, &armed);
        if (status == PROBER_STATUS_OK && !armed)
            status = PROBER_STATUS_IO_FAULT;
    }
    if (status == PROBER_STATUS_OK) {
        uint32_t abstractcs;
        status = riscv_dtm_rvswd_data1_stream(read_data, write ? write_data + WCH_PAIR_SIZE : NULL,
            length / WCH_PAIR_SIZE - 1U, allow_burst, ABSTRACTCS_BUSY, ABSTRACTCS_CMDERR_MASK, ABSTRACT_POLL_LIMIT, &abstractcs);
        if (status == PROBER_STATUS_OK)
            status = map_program_buffer_abstractcs(abstractcs);
    }
    if (status == PROBER_STATUS_OK && WCH_PAIR_PREPARED) {
        /* The stream's final checked status is also our idle proof.
         * Verify disarm before reading DATA1. Errors take full cleanup. */
        bool disarmed;
        status = wch_set_data1_autoexec(0U, &disarmed);
        if (status == PROBER_STATUS_OK && !disarmed)
            status = PROBER_STATUS_IO_FAULT;
    } else if (status == PROBER_STATUS_OK) {
        status = stop_program_buffer_autoexec(status);
    }
    if (!write && status == PROBER_STATUS_OK) {
        /* The last pair is already in DATA0/1. Disarm before reading it so
         * the Program Buffer never reads beyond the requested range. */
        uint32_t last[2];
        status = wch_pair_window(last, NULL, 2U);
        if (status == PROBER_STATUS_OK) {
            probex_store_le32(read_data + length - WCH_PAIR_SIZE, last[0]);
            probex_store_le32(read_data + length - 4U, last[1]);
        }
    }
    return status;
}

static probex_status_t wch_program_buffer_edge(uint64_t address, uint8_t access_size, uint8_t *read_data,
                                               const uint8_t *write_data, size_t offset, size_t length)
{
    if (length == 0U)
        return PROBER_STATUS_OK;
    return write_data ? scalar_program_buffer_write(address + offset, access_size, write_data + offset, length, 4U)
                      : scalar_program_buffer_read(address + offset, access_size, read_data + offset, length, 4U);
}

/* Only widen accesses to known SRAM. The edge accesses keep the caller's
 * width, and a started transfer is never replayed via another memory method. */
probex_status_t rd_try_wch_pair_memory(uint64_t address, uint8_t access_size, uint8_t *read_data,
                                          const uint8_t *write_data, size_t length, bool progbuf, bool *handled)
{
    *handled = false;
    if (debug_transport_get_status().type != DEBUG_TRANSPORT_WCH_RVSWD ||
        !wch_rvswd_data1_available() || access_size > 4U ||
        g_rd_debug.info.datacount < 2U || g_rd_debug.info.progbufsize < 3U ||
        (g_rd_debug.hartinfo & HARTINFO_DATAACCESS) == 0U ||
        ((g_rd_debug.hartinfo & HARTINFO_DATASIZE_MASK) >> HARTINFO_DATASIZE_SHIFT) < 2U)
        return PROBER_STATUS_OK;

    const size_t remaining = direct_dmi_sram_remaining(address);
    const size_t sram_length = MIN(length, remaining);
    const size_t head = (WCH_PAIR_SIZE - (address & (WCH_PAIR_SIZE - 1U))) & (WCH_PAIR_SIZE - 1U);
    if (sram_length < head + 64U)
        return PROBER_STATUS_OK;
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (access_size == 4U && !((address | length) & 3U) && sram_length == length &&
        wch_prefer_data0(address, length, progbuf))
        return PROBER_STATUS_OK;
#endif
    const size_t body = (sram_length - head) & ~(size_t)(WCH_PAIR_SIZE - 1U);
    const size_t tail = head + body;
    const uint32_t data_offset = g_rd_debug.hartinfo & HARTINFO_DATAADDR_MASK;
    if ((data_offset & 3U) != 0U || data_offset > 0xff8U)
        return PROBER_STATUS_OK;
    const uint32_t data_base = 0xe0000000U + data_offset;

    /* Request validation already refreshed DMCONTROL. Still sample
     * DMSTATUS for every request, including after a hart reset. */
    uint32_t dmstatus;
    probex_status_t status = WCH_PAIR_PREPARED ? rd_read_hart_status_after_refresh(&dmstatus)
                                               : rd_read_hart_status(&dmstatus);
    if (status != PROBER_STATUS_OK)
        return status;
    if (rd_validate_selected_hart(dmstatus, true) != PROBER_STATUS_OK)
        return PROBER_STATUS_OK;

    status = wch_quiesce_pairs();
    uint32_t saved_data[2];
    if (status == PROBER_STATUS_OK)
        status = wch_pair_window(saved_data, NULL, 2U);
    if (status != PROBER_STATUS_OK)
        return status;

    uint8_t xlen;
    unsigned program_words = g_rd_wch_data1_program_words;
    const bool probe_window = program_words == 0U;
    bool supported = !probe_window;
    const bool prepared = WCH_PAIR_PREPARED && !probe_window && g_rd_debug.selected_hart_xlen == 4U;
    if (prepared)
        xlen = 4U;
    else
        status = rd_discover_selected_hart_xlen(&xlen);
    if (status == PROBER_STATUS_OK && xlen != 4U)
        supported = false;
    if (probe_window && status == PROBER_STATUS_OK && xlen == 4U) {
        uint64_t misa;
        status = rd_abstract_read_register_raw(CSR_MISA, 4U, &misa);
        if (status == PROBER_STATUS_OK) {
            program_words = (misa & (1UL << 2)) != 0U ? 3U : 6U;
            if (g_rd_debug.info.progbufsize >= program_words) {
                status = wch_set_data1_autoexec(WCH_DATA1_AUTOEXEC, &supported);
                if (status == PROBER_STATUS_OK)
                    status = stop_program_buffer_autoexec(status);
            }
        }
    }

    static const uint16_t regs[] = { GPR_S0_ABSTRACT_REGNO, GPR_S1_ABSTRACT_REGNO, GPR_A0_ABSTRACT_REGNO };
    uint64_t saved_regs[3];
    uint64_t saved_dpc;
    bool saved_dpc_valid = false;
    uint32_t saved_program[6];
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    wch_scratch_t scratch = {0};
#endif
    if (supported && status == PROBER_STATUS_OK) {
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
        if (prepared && rd_wch_x315()) {
            scratch.count = 4U;
            status = wch_scratch_transfer(&scratch, false);
        } else
#endif
        {
            status = save_program_buffer_dpc(4U, &saved_dpc, &saved_dpc_valid, prepared);
            for (unsigned i = 0U; status == PROBER_STATUS_OK && i < 3U; ++i)
                status = rd_abstract_read_register_prepared(regs[i], 4U, &saved_regs[i], WCH_PAIR_PREPARED, false);
        }
    }
    if (supported && status == PROBER_STATUS_OK)
        status = wch_pair_window(saved_program, NULL, program_words);

    const bool context_dirty = supported && status == PROBER_STATUS_OK;
    if (probe_window && context_dirty) {
        /* QingKe HARTINFO reports DATA0 relative to 0xe0000000. Verify
         * the window using a read of DATA1 before touching target SRAM. */
        const uint32_t marker = 0x6b3db05aU;
        const uint32_t probe[] = { 0x0044a503U, RISCV_INSN_EBREAK }; /* lw a0,4(s1) */
        status = rd_abstract_write_register_raw(GPR_S1_ABSTRACT_REGNO, 4U, data_base, false);
        if (status == PROBER_STATUS_OK)
            status = rd_dmi_write(DMI_DM_DATA1, marker);
        if (status == PROBER_STATUS_OK)
            status = install_program_buffer_words(probe, 2U);
        if (status == PROBER_STATUS_OK) {
            status = execute_program_buffer_command_once((2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_POSTEXEC);
            if ((status == PROBER_STATUS_UNAVAILABLE && g_rd_debug.info.last_cmderr == 2U) ||
                (status == PROBER_STATUS_IO_FAULT && g_rd_debug.info.last_cmderr == 3U)) {
                supported = false;
                status = rd_clear_abstract_error();
            }
        }
        if (supported && status == PROBER_STATUS_OK) {
            uint64_t value;
            status = rd_abstract_read_register_raw(GPR_A0_ABSTRACT_REGNO, 4U, &value);
            supported = status == PROBER_STATUS_OK && value == marker;
            if (supported)
                g_rd_wch_data1_program_words = (uint8_t)program_words;
        }
    }
    if (supported && status == PROBER_STATUS_OK) {
        *handled = true;
        status = wch_program_buffer_edge(address, access_size, read_data, write_data, 0U, head);
        if (status == PROBER_STATUS_OK)
            status = wch_program_buffer_pair_transfer(address + head, read_data ? read_data + head : NULL,
                                                       write_data ? write_data + head : NULL, body, data_base,
                                                       program_words);
        if (status == PROBER_STATUS_OK)
            status = wch_program_buffer_edge(address, access_size, read_data, write_data, tail, sram_length - tail);
    }

    /* A completed pair transfer has already disabled and read back
     * ABSTRACTAUTO. A scalar suffix or any error needs full cleanup. */
    const bool disarmed = WCH_PAIR_PREPARED && *handled && status == PROBER_STATUS_OK && tail == sram_length;
    uint8_t cmderr = 0U;
    probex_status_t cleanup = disarmed ? PROBER_STATUS_OK : quiesce_program_buffer_autoexec(&cmderr);
    if (context_dirty) {
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
        if (scratch.count) {
            if (cleanup == PROBER_STATUS_OK) cleanup = wch_scratch_transfer(&scratch, true);
        } else
#endif
        {
            for (unsigned i = 0U; cleanup == PROBER_STATUS_OK && i < 3U; ++i)
                cleanup = rd_abstract_write_register_prepared(regs[i], 4U, saved_regs[i], false, WCH_PAIR_PREPARED);
            if (cleanup == PROBER_STATUS_OK && saved_dpc_valid)
                cleanup = rd_abstract_write_register_prepared(0x7b1U, 4U, saved_dpc, false, WCH_PAIR_PREPARED);
        }
        if (cleanup == PROBER_STATUS_OK)
            cleanup = wch_pair_window(NULL, saved_program, program_words);
    }
    if (cleanup == PROBER_STATUS_OK)
        cleanup = wch_pair_window(NULL, saved_data, 2U);
    if (cleanup != PROBER_STATUS_OK) {
        g_rd_context_restore_failed = true;
        rd_invalidate_context();
        return cleanup;
    }
    if (status == PROBER_STATUS_OK)
        status = rd_map_cmderr(cmderr);
    if (status != PROBER_STATUS_OK)
        g_rd_wch_data1_program_words = 0U;
    if (!*handled || status != PROBER_STATUS_OK)
        return status;
    g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_PROGBUF | RISCV_DEBUG_CAP_MEMORY_PROGBUF_BURST;
    if (sram_length == length)
        return PROBER_STATUS_OK;

    /* The prefix is complete and its context restored. Dispatch only the
     * suffix at the SRAM limit, which is ineligible for the pair path. */
    const uint64_t suffix_address = address + sram_length;
    const size_t suffix_length = length - sram_length;
    if (write_data != NULL) {
        return progbuf
            ? riscv_debug_write_memory_progbuf(suffix_address, access_size, write_data + sram_length, suffix_length)
            : riscv_debug_write_memory(suffix_address, access_size, write_data + sram_length, suffix_length);
    }
    return progbuf
        ? riscv_debug_read_memory_progbuf(suffix_address, access_size, read_data + sram_length, suffix_length)
        : riscv_debug_read_memory(suffix_address, access_size, read_data + sram_length, suffix_length);
}

probex_status_t rd_try_wch_sdi_aligned_memory(uint64_t address, uint8_t access_size, uint8_t *read_data,
                                                 const uint8_t *write_data, size_t length,
                                                 wch_sdi_memory_method_t method, bool *handled)
{
    *handled = false;
    if (access_size >= 4U || debug_transport_get_status().type != DEBUG_TRANSPORT_WCH_SDI ||
        length > direct_dmi_sram_remaining(address) ||
        !wch_sdi_can_batch_data0() ||
        !(write_data ? wch_sdi_can_bypass_write() : wch_sdi_can_bypass_read()))
        return PROBER_STATUS_OK;

    const size_t head = (4U - (address & 3U)) & 3U;
    if (length < head + 64U)
        return PROBER_STATUS_OK;

    /* Widen only the aligned SRAM body. Small edge transfers and word
     * accesses stay on their normal path when called from this loop. */
    const size_t body = (length - head) & ~(size_t)3U;
    const size_t count[] = { head, body, length - head - body };
    size_t offset = 0U;
    *handled = true;
    for (unsigned i = 0U; i < 3U; ++i) {
        if (count[i] == 0U)
            continue;
        const uint8_t width = i == 1U ? 4U : access_size;
        probex_status_t status;
        if (method == WCH_SDI_MEMORY_ABSTRACT) {
            status = rd_abstract_memory_transfer(address + offset, width, read_data ? read_data + offset : NULL,
                write_data ? write_data + offset : NULL, count[i]);
        } else if (write_data != NULL) {
            status = method == WCH_SDI_MEMORY_PROGBUF
                ? riscv_debug_write_memory_progbuf(address + offset, width, write_data + offset, count[i])
                : riscv_debug_write_memory(address + offset, width, write_data + offset, count[i]);
        } else {
            status = method == WCH_SDI_MEMORY_PROGBUF
                ? riscv_debug_read_memory_progbuf(address + offset, width, read_data + offset, count[i])
                : riscv_debug_read_memory(address + offset, width, read_data + offset, count[i]);
        }
        if (status != PROBER_STATUS_OK)
            return status; /* The completed prefix must not be replayed. */
        offset += count[i];
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_memory_progbuf(uint64_t address, uint8_t access_size, uint8_t *data, size_t length)
{
    wch_scratch_t scratch;
    uint64_t saved_dpc = 0U;
    bool saved_dpc_valid = false;
    uint64_t saved_s0 = 0U;
    uint64_t saved_s1 = 0U;
    uint64_t saved_a[4] = { 0U, 0U, 0U, 0U };
    static const uint16_t a_regs[4] = {
        GPR_A0_ABSTRACT_REGNO,
        GPR_A1_ABSTRACT_REGNO,
        GPR_A2_ABSTRACT_REGNO,
        GPR_A3_ABSTRACT_REGNO,
    };
    uint32_t data_base = 0U;
    uint8_t xlen_bytes;
    uint8_t index;
    bool burst;
    bool compressed = false;
    bool data_window = false;
    bool data_window_cached;
    bool data_window_candidate;
    bool data_window_full;
    bool fast_stream;
    bool saved_a_valid[4] = { false, false, false, false };
    bool saved_s0_valid = false;
    bool saved_s1_valid = false;
    probex_status_t status = rd_validate_memory_request(address, access_size, data, length);

    if (status == PROBER_STATUS_OK) {
        bool handled;
        status = rd_try_wch_sdi_aligned_memory(address, access_size, data, NULL, length, WCH_SDI_MEMORY_PROGBUF, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    if (status == PROBER_STATUS_OK) {
        bool handled;
        status = rd_try_wch_pair_memory(address, access_size, data, NULL, length, true, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    if (status == PROBER_STATUS_OK) {
        status = begin_program_buffer_transfer(address, length, access_size, &xlen_bytes, &saved_dpc, &saved_dpc_valid, &scratch, false);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
#if PROBEX_ENABLE_WCH && (defined(PROBEX_WCH_SDI_NATIVE_CLOCK) || defined(PROBEX_WCH_PACKED_RVSWD))
    if (saved_dpc_valid && xlen_bytes == 4U && wch_short_program(address, length, access_size)) {
        bool handled;
        status = try_wch_program_buffer(address, data, NULL, length, saved_dpc, &scratch, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
    const bool short_stream = cjtag_short_program(access_size, length, xlen_bytes);
    if (short_stream) {
        burst = true;
        fast_stream = false;
        data_window_candidate = false;
    } else
#endif
    {
        burst = program_buffer_stream_available(access_size, length);
        fast_stream = program_buffer_fast_stream_available(access_size, length, xlen_bytes, &compressed);
        data_window_candidate = program_buffer_data_window_candidate(access_size, length, xlen_bytes, &data_base, compressed);
        status = qualify_program_buffer_streams(length, &burst, &fast_stream, &data_window_candidate);
    }
    data_window_full = data_window_candidate && ((length & (PROGBUF_DATA_WINDOW_LENGTH - 1U)) == 0U);
    data_window_cached = data_window_candidate && program_buffer_data_window_cached_available(data_base);
    data_window = data_window_cached;

    if (status == PROBER_STATUS_OK) {
        status = rd_abstract_read_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, &saved_s0);
        saved_s0_valid = (status == PROBER_STATUS_OK);
    }
    if ((!data_window_candidate || !data_window_full) && (status == PROBER_STATUS_OK)) {
        status = rd_abstract_read_register_raw(GPR_S1_ABSTRACT_REGNO, xlen_bytes, &saved_s1);
        saved_s1_valid = (status == PROBER_STATUS_OK);
    }
    for (index = 0U; data_window_candidate && (status == PROBER_STATUS_OK) && (index < 4U); ++index) {
        status = rd_abstract_read_register_raw(a_regs[index], xlen_bytes, &saved_a[index]);
        saved_a_valid[index] = (status == PROBER_STATUS_OK);
    }

    if (data_window_candidate && !data_window_cached && (status == PROBER_STATUS_OK)) {
        data_window = program_buffer_data_window_qualify(data_base);
    }

#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (short_stream && status == PROBER_STATUS_OK) {
        status = cjtag_transfer_short(address, data, NULL, length);
    } else
#endif
    if (data_window && (status == PROBER_STATUS_OK)) {
        status = program_buffer_data_window_read(address, data, length, data_base, fast_stream);
    } else if (fast_stream && (status == PROBER_STATUS_OK)) {
        if (!saved_s1_valid) {
            status = rd_abstract_read_register_raw(GPR_S1_ABSTRACT_REGNO, xlen_bytes, &saved_s1);
            saved_s1_valid = (status == PROBER_STATUS_OK);
        }
        if (status == PROBER_STATUS_OK) {
            status = program_buffer_fast_stream_read(address, data, length, compressed, false);
        }
    } else {
        if (status == PROBER_STATUS_OK) {
            if (!saved_s1_valid) {
                status = rd_abstract_read_register_raw(GPR_S1_ABSTRACT_REGNO, xlen_bytes, &saved_s1);
                saved_s1_valid = (status == PROBER_STATUS_OK);
            }
        }
        if (burst && (status == PROBER_STATUS_OK)) {
            status = program_buffer_stream_read(address, access_size, data, length, xlen_bytes);
        } else if (!burst && (status == PROBER_STATUS_OK)) {
            status = scalar_program_buffer_read(address, access_size, data, length, xlen_bytes);
        }
    }

    /* Even on an error path, establish idle and disable/verify autoexec
     * before restoring DATA-backed GPRs or DPC. */
    probex_status_t cleanup_status = stop_program_buffer_autoexec(PROBER_STATUS_OK);
    if (cleanup_status != PROBER_STATUS_OK) {
        g_rd_context_restore_failed = true;
        rd_invalidate_context();
        return cleanup_status;
    }
    for (index = 4U; index > 0U; --index) {
        uint8_t reg_index = (uint8_t)(index - 1U);

        if (saved_a_valid[reg_index]) {
            status = restore_scratch_register(a_regs[reg_index], xlen_bytes, saved_a[reg_index], status);
        }
    }
    if (saved_s1_valid) {
        status = restore_scratch_register(GPR_S1_ABSTRACT_REGNO, xlen_bytes, saved_s1, status);
    }
    if (saved_s0_valid) {
        status = restore_scratch_register(GPR_S0_ABSTRACT_REGNO, xlen_bytes, saved_s0, status);
    }
    if (saved_dpc_valid) {
        probex_status_t restore_status = rd_abstract_write_register_raw(0x7b1U, xlen_bytes, saved_dpc, false);
        if (restore_status != PROBER_STATUS_OK) {
            g_rd_context_restore_failed = true;
            rd_invalidate_context();
            status = restore_status;
        }
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_PROGBUF;
        if (data_window || fast_stream || burst) {
            g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_PROGBUF_BURST;
        }
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_memory_progbuf(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length)
{
    wch_scratch_t scratch;
    uint64_t saved_dpc = 0U;
    bool saved_dpc_valid = false;
    uint64_t saved_s0 = 0U;
    uint64_t saved_s1 = 0U;
    uint64_t saved_a[4] = { 0U, 0U, 0U, 0U };
    static const uint16_t a_regs[4] = {
        GPR_A0_ABSTRACT_REGNO,
        GPR_A1_ABSTRACT_REGNO,
        GPR_A2_ABSTRACT_REGNO,
        GPR_A3_ABSTRACT_REGNO,
    };
    uint32_t data_base = 0U;
    uint8_t xlen_bytes;
    uint8_t index;
    bool burst;
    bool compressed = false;
    bool data_window = false;
    bool data_window_cached;
    bool data_window_candidate;
    bool fast_stream;
    bool saved_a_valid[4] = { false, false, false, false };
    bool saved_s0_valid = false;
    bool saved_s1_valid = false;
    probex_status_t status = rd_validate_memory_request(address, access_size, data, length);

    if (status == PROBER_STATUS_OK) {
        bool handled;
        status = rd_try_wch_sdi_aligned_memory(address, access_size, NULL, data, length, WCH_SDI_MEMORY_PROGBUF, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    if (status == PROBER_STATUS_OK) {
        bool handled;
        status = rd_try_wch_pair_memory(address, access_size, NULL, data, length, true, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    if (status == PROBER_STATUS_OK) {
        status = begin_program_buffer_transfer(address, length, access_size, &xlen_bytes, &saved_dpc, &saved_dpc_valid, &scratch, true);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
#if PROBEX_ENABLE_WCH && (defined(PROBEX_WCH_SDI_NATIVE_CLOCK) || defined(PROBEX_WCH_PACKED_RVSWD))
    if (saved_dpc_valid && xlen_bytes == 4U && wch_short_program(address, length, access_size)) {
        bool handled;
        status = try_wch_program_buffer(address, NULL, data, length, saved_dpc, &scratch, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
    const bool short_stream = cjtag_short_program(access_size, length, xlen_bytes);
    if (short_stream) {
        burst = true;
        fast_stream = false;
        data_window_candidate = false;
    } else
#endif
    {
        burst = program_buffer_stream_available(access_size, length);
        fast_stream = program_buffer_fast_stream_available(access_size, length, xlen_bytes, &compressed);
        data_window_candidate = program_buffer_data_window_candidate(access_size, length, xlen_bytes, &data_base, compressed);
        status = qualify_program_buffer_streams(length, &burst, &fast_stream, &data_window_candidate);
    }
    data_window_cached = data_window_candidate && program_buffer_data_window_cached_available(data_base);
    data_window = data_window_cached;

    if (status == PROBER_STATUS_OK) {
        status = rd_abstract_read_register_raw(GPR_S0_ABSTRACT_REGNO, xlen_bytes, &saved_s0);
        saved_s0_valid = (status == PROBER_STATUS_OK);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_abstract_read_register_raw(GPR_S1_ABSTRACT_REGNO, xlen_bytes, &saved_s1);
        saved_s1_valid = (status == PROBER_STATUS_OK);
    }
    for (index = 0U; data_window_candidate && (status == PROBER_STATUS_OK) && (index < 4U); ++index) {
        status = rd_abstract_read_register_raw(a_regs[index], xlen_bytes, &saved_a[index]);
        saved_a_valid[index] = (status == PROBER_STATUS_OK);
    }

    if (data_window_candidate && !data_window_cached && (status == PROBER_STATUS_OK)) {
        data_window = program_buffer_data_window_qualify(data_base);
    }

#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (short_stream && status == PROBER_STATUS_OK) {
        status = cjtag_transfer_short(address, NULL, data, length);
    } else
#endif
    if (data_window && (status == PROBER_STATUS_OK)) {
        status = program_buffer_data_window_write(address, data, length, data_base, fast_stream);
    } else if ((fast_stream || burst) && (status == PROBER_STATUS_OK)) {
        status = program_buffer_stream_write(address, access_size, data, length, xlen_bytes, fast_stream, compressed);
    } else if (!burst && (status == PROBER_STATUS_OK)) {
        status = scalar_program_buffer_write(address, access_size, data, length, xlen_bytes);
    }

    /* Even on an error path, establish idle and disable/verify autoexec
     * before restoring DATA-backed GPRs or DPC. */
    probex_status_t cleanup_status = stop_program_buffer_autoexec(PROBER_STATUS_OK);
    if (cleanup_status != PROBER_STATUS_OK) {
        g_rd_context_restore_failed = true;
        rd_invalidate_context();
        return cleanup_status;
    }
    for (index = 4U; index > 0U; --index) {
        uint8_t reg_index = (uint8_t)(index - 1U);

        if (saved_a_valid[reg_index]) {
            status = restore_scratch_register(a_regs[reg_index], xlen_bytes, saved_a[reg_index], status);
        }
    }
    if (saved_s1_valid) {
        status = restore_scratch_register(GPR_S1_ABSTRACT_REGNO, xlen_bytes, saved_s1, status);
    }
    if (saved_s0_valid) {
        status = restore_scratch_register(GPR_S0_ABSTRACT_REGNO, xlen_bytes, saved_s0, status);
    }
    if (saved_dpc_valid) {
        probex_status_t restore_status = rd_abstract_write_register_raw(0x7b1U, xlen_bytes, saved_dpc, false);
        if (restore_status != PROBER_STATUS_OK) {
            g_rd_context_restore_failed = true;
            rd_invalidate_context();
            status = restore_status;
        }
    }
    if (status == PROBER_STATUS_OK) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_PROGBUF;
        if (data_window || fast_stream || burst) {
            g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_PROGBUF_BURST;
        }
    }
    return status;
}

#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
