/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "riscv_debug_internal.h"
#include "riscv_dtm_internal.h"
#include "board_hal.h"

#if PROBEX_ENABLE_RISCV

riscv_debug_context_t g_rd_debug;
static uint32_t s_debug_discovery_epoch;
static bool s_direct_data0_autoexec_verified;
uint8_t g_rd_wch_data1_program_words;
static uint8_t s_direct_aam_postinc_verified;

bool g_rd_progbuf_data_window_known;
bool g_rd_progbuf_data_window_available;
uint32_t g_rd_progbuf_data_window_base;
static riscv_debug_memory_path_t s_last_write_memory_path = RISCV_DEBUG_MEMORY_PATH_FALLBACK;
static riscv_debug_memory_path_t s_last_read_memory_path = RISCV_DEBUG_MEMORY_PATH_FALLBACK;
static riscv_dtm_dmi_pipeline_t s_paced_pipeline;
static uint32_t s_paced_generation;
static uint8_t s_paced_width;

static struct {
    struct {
        uint32_t address;
        uint32_t config;
        uint16_t words;
        uint8_t width;
        bool burst;
    } regions[RISCV_DEBUG_SAMPLE_REGION_MAX];
    uint8_t count;
    uint32_t config;
    uint32_t period_cycles;
    uint8_t *tail;
    bool check_pending;
} s_paced_set;


#ifdef PROBEX_JTAG_FIXED_STREAM
static bool s_fixed_disarmed;
static probex_status_t drain_fixed_words(uint32_t words[2]);

unsigned riscv_debug_fixed_clocks(uint32_t period_us)
{
    const debug_transport_status_t link = debug_transport_get_status();
    if (!link.configured || link.type != DEBUG_TRANSPORT_JTAG_GPIO || !dtm_fixed_dmi_scanner_eligible()) {
        return 0U;
    }
    return probex_board_jtag_capture_clocks(link.clock_hz, dtm_dmi_additional_idle_cycles(), period_us);
}

static probex_status_t start_fixed_words(uint32_t address, uint32_t period_us, uint32_t total, uint16_t frame)
{
    const unsigned clocks = riscv_debug_fixed_clocks(period_us);
    if (clocks == 0U || total < 2U ||
        !(g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) ||
        !(g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(4U))) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    debug_transport_dmi_stream_t *const stream = &s_paced_pipeline.stream;
    probex_status_t status = debug_transport_dmi_stream_bind(stream);
    if (status != PROBER_STATUS_OK || stream->backend.scan_data_packed == NULL) {
        return status == PROBER_STATUS_OK ? PROBER_STATUS_UNAVAILABLE : status;
    }
    status = rd_configure_sba(4U, false, false, true);
    if (status == PROBER_STATUS_OK) {
        status = rd_write_sba_address(address);
    }
    if (status == PROBER_STATUS_OK) {
        status = probex_board_info()->paced_stream->start_fixed(stream, total, frame, clocks, drain_fixed_words);
    }
    if (status != PROBER_STATUS_OK) {
        const probex_status_t cleanup = rd_disable_ready_sba(4U, s_paced_generation);
        if (cleanup != PROBER_STATUS_OK) {
            return cleanup;
        }
    }
    return status;
}
#endif

probex_status_t riscv_debug_paced_word_start(uint64_t address, uint32_t period_us,
                                           uint32_t total, uint16_t frame)
{
    if (address > UINT32_MAX || !rd_memory_range_fits_sba(address, 4U))
        return PROBER_STATUS_UNAVAILABLE;
    const debug_transport_status_t transport = debug_transport_get_status();
    s_paced_generation = transport.generation;
    s_paced_width = 4U;
#ifdef PROBEX_JTAG_FIXED_STREAM
    s_fixed_disarmed = false;
    if (probex_board_info()->paced_stream->start_fixed != NULL) {
        return start_fixed_words((uint32_t)address, period_us, total == 0U ? UINT32_MAX : total, frame);
    }
#endif
    probex_status_t status = g_rd_debug.info.sbasize > 32U ? rd_dmi_write(DMI_DM_SBADDRESS1, 0U) : PROBER_STATUS_OK;
    if (status == PROBER_STATUS_OK)
        status = rd_configure_sba(4U, true, false, true);
    if (status == PROBER_STATUS_OK)
        status = rd_pipeline_begin(&s_paced_pipeline);
    if (status == PROBER_STATUS_OK && transport.type == DEBUG_TRANSPORT_CJTAG_GPIO)
        cjtag_gpio_bind_continuous_scanner(&s_paced_pipeline.stream.backend, true);
    if (status == PROBER_STATUS_OK)
        status = probex_board_info()->paced_stream->start_word(&s_paced_pipeline.stream,
            s_paced_pipeline.additional_idle_cycles, (uint32_t)address, period_us, total, frame);
    if (status != PROBER_STATUS_OK)
        (void)rd_disable_ready_sba(4U, s_paced_generation);
    return status;
}

probex_status_t riscv_debug_paced_sample_stop(void)
{
    probex_board_info()->paced_stream->stop();
#ifdef PROBEX_JTAG_FIXED_STREAM
    if (s_fixed_disarmed) {
        s_fixed_disarmed = false;
        return PROBER_STATUS_OK;
    }
#endif
    return rd_disable_ready_sba(s_paced_width, s_paced_generation);
}

typedef struct {
    uint8_t *destination;
    uint8_t width;
    uint32_t deadline;
    probex_status_t status;
} paced_set_pipeline_t;


static PROBER_PACED_RAMFUNC uint32_t paced_set_scan(paced_set_pipeline_t *pipeline, uint8_t operation, uint8_t reg,
                                       uint32_t value, uint8_t *destination, uint8_t width)
{
    if (pipeline->status != PROBER_STATUS_OK)
        return 0U;
    if ((int32_t)((uint32_t)probex_get_mcycle() - pipeline->deadline) >= 0) {
        pipeline->status = PROBER_STATUS_TIMEOUT;
        return 0U;
    }
    const debug_transport_dmi_stream_t *stream = &s_paced_pipeline.stream;
    const uint64_t response = debug_transport_dmi_stream_scan_data_packed_bound_fast_inline(
        stream, stream->backend.scan_data_packed, (value << 2U) | operation,
        ((uint32_t)reg << 2U) | (value >> 30U), s_paced_pipeline.additional_idle_cycles);
    if ((response & JTAG_DMI_PACKED_VALID) == 0U || (response & 3U) != 0U) {
        pipeline->status = PROBER_STATUS_IO_FAULT;
        return 0U;
    }
    const uint32_t data = (uint32_t)(response >> 2U);
    if (pipeline->destination != NULL)
        debug_dmi_sample_store(pipeline->destination, pipeline->width, data);
    pipeline->destination = destination;
    pipeline->width = width;
    return data;
}

static inline void paced_set_configure(paced_set_pipeline_t *pipeline, uint32_t config)
{
    if (s_paced_set.config != config) {
        paced_set_scan(pipeline, RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_SBCS, config, NULL, 0U);
        s_paced_set.config = config;
    }
}

static bool paced_set_config_is(uint32_t sbcs, uint32_t config)
{
    const uint32_t mask = SBCS_SBBUSY | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK |
                          SBCS_AUTONOMOUS_MASK | (7U << SBCS_SBACCESS_SHIFT);
    return (sbcs & mask) == config;
}



static PROBER_PACED_RAMFUNC probex_status_t capture_paced_set(uint8_t *data, uint32_t deadline, bool verify)
{
    (void)verify;
    paced_set_pipeline_t pipeline = { .deadline = deadline, .status = PROBER_STATUS_OK };
    for (uint8_t i = 0U; i < s_paced_set.count && pipeline.status == PROBER_STATUS_OK; ++i) {
        const uint8_t width = s_paced_set.regions[i].width;
        uint16_t words = s_paced_set.regions[i].words;
        uint32_t address = s_paced_set.regions[i].address;
        const uint32_t config = s_paced_set.regions[i].config;
        if (s_paced_set.regions[i].burst) {
            paced_set_configure(&pipeline, config | SBCS_SBREADONDATA | SBCS_SBAUTOINCREMENT);
            paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_SBADDRESS0, address, NULL, 0U);
            while (words > 1U && pipeline.status == PROBER_STATUS_OK) {
                paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBDATA0, 0U, data, width);
                data += width;
                --words;
            }
            /* The preceding data read launched the final access. Disable
             * read-on-data before collecting it, including for MMIO. */
            paced_set_configure(&pipeline, config);
            paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBDATA0, 0U, data, width);
            data += width;
        } else {
            paced_set_configure(&pipeline, config);
            while (words-- != 0U && pipeline.status == PROBER_STATUS_OK) {
                paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_SBADDRESS0, address, NULL, 0U);
                if (width == 8U)
                    paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBDATA1, 0U, data + 4U, 4U);
                paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBDATA0, 0U, data, width == 8U ? 4U : width);
                data += width;
                address += width;
            }
        }
    }
    /* Drain the last data response and reject the entire set on an SBA
     * fault. Completed earlier sets are independent of this one. */
    paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBCS, 0U, NULL, 0U);
    const uint32_t sbcs = paced_set_scan(&pipeline, 0U, 0U, 0U, NULL, 0U);
    if (pipeline.status != PROBER_STATUS_OK)
        return pipeline.status;
    if ((int32_t)((uint32_t)probex_get_mcycle() - deadline) >= 0)
        return PROBER_STATUS_TIMEOUT;
    return paced_set_config_is(sbcs, s_paced_set.config) ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
}

/* SBADDRESS is rewound with SBREADONADDR clear. The next timed SBDATA0
 * scan launches the first read and collects the previous set's tail.
 * SBCS is checked before the resulting frame can reach USB. */
static PROBER_PACED_RAMFUNC probex_status_t capture_paced_window(uint8_t *data, uint32_t deadline, bool verify)
{
    paced_set_pipeline_t pipeline = { .deadline = deadline, .status = PROBER_STATUS_OK };
    const uint8_t width = s_paced_set.regions[0].width;
    const uint16_t words = s_paced_set.regions[0].words;
    const uint32_t sbcs = paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBDATA0, 0U, s_paced_set.tail, width);
    if (s_paced_set.check_pending && pipeline.status == PROBER_STATUS_OK &&
        !paced_set_config_is(sbcs, s_paced_set.config))
        return PROBER_STATUS_IO_FAULT;
    for (uint16_t word = 1U; word < words && pipeline.status == PROBER_STATUS_OK; ++word, data += width)
        paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBDATA0, 0U, data, width);

    paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_SBADDRESS0, s_paced_set.regions[0].address, NULL, 0U);
    if (verify)
        paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBCS, 0U, NULL, 0U);
    s_paced_set.tail = data;
    s_paced_set.check_pending = verify;
    if (pipeline.status == PROBER_STATUS_OK && (int32_t)((uint32_t)probex_get_mcycle() - deadline) >= 0)
        return PROBER_STATUS_TIMEOUT;
    return pipeline.status;
}

static PROBER_PACED_RAMFUNC probex_status_t finish_paced_window(void)
{
    /* Draining runs after the timer stops and may need several DMI scans. */
    const uint32_t drain_floor = probex_pal_cycles_hz() / 1000U;
    const uint32_t drain_cycles = s_paced_set.period_cycles > drain_floor ? s_paced_set.period_cycles : drain_floor;
    paced_set_pipeline_t pipeline = {
        .deadline = (uint32_t)probex_get_mcycle() + drain_cycles,
        .status = PROBER_STATUS_OK,
    };
    const uint32_t config = s_paced_set.config & ~SBCS_AUTONOMOUS_MASK;
    const uint32_t before = paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_WRITE, DMI_DM_SBCS, config, NULL, 0U);
    if (s_paced_set.check_pending && pipeline.status == PROBER_STATUS_OK &&
        !paced_set_config_is(before, s_paced_set.config))
        return PROBER_STATUS_IO_FAULT;
    paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBCS, 0U, NULL, 0U);
    const uint32_t after = paced_set_scan(&pipeline, 0U, 0U, 0U, NULL, 0U);
    if (pipeline.status != PROBER_STATUS_OK)
        return pipeline.status;
    if (!paced_set_config_is(after, config))
        return PROBER_STATUS_IO_FAULT;
    paced_set_scan(&pipeline, RISCV_DTM_DMI_OPERATION_READ, DMI_DM_SBDATA0, 0U, s_paced_set.tail, s_paced_set.regions[0].width);
    paced_set_scan(&pipeline, 0U, 0U, 0U, NULL, 0U);
    return pipeline.status;
}

probex_status_t riscv_debug_paced_set_start(const riscv_debug_sample_region_t *regions, uint8_t region_count,
                                            uint32_t record_size, uint32_t period_us, uint32_t total, uint16_t *frame)
{
    const debug_transport_status_t transport = debug_transport_get_status();
    const bool cjtag = transport.type == DEBUG_TRANSPORT_CJTAG_GPIO;
    if ((transport.type != DEBUG_TRANSPORT_JTAG_GPIO && !cjtag) || !transport.configured ||
        transport.clock_hz == 0U || period_us == 0U || period_us > 1000000U ||
        region_count == 0U || region_count > RISCV_DEBUG_SAMPLE_REGION_MAX ||
        (g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U)
        return PROBER_STATUS_UNAVAILABLE;

    bool window = region_count == 1U;
    uint32_t burst_widths = 0U;
    for (uint8_t i = 0U; i < region_count; ++i) {
        const uint8_t width = regions[i].access_size;
        const uint32_t length = regions[i].length;
        const uint64_t address = regions[i].address;
        const uint32_t support = rd_sbaccess_support_bit(width);
        if ((g_rd_debug.info.sbaccess_mask & support) == 0U || address > UINT32_MAX ||
            length == 0U || (length - 1U > UINT32_MAX - address) || !rd_memory_range_fits_sba(address, length) ||
            !riscv_debug_aligned64(address, width) || !riscv_debug_aligned64(length, width))
            return PROBER_STATUS_UNAVAILABLE;
        const uint32_t words = length / width;
        if (words > UINT16_MAX)
            return PROBER_STATUS_UNAVAILABLE;
        s_paced_set.regions[i].address = (uint32_t)address;
        s_paced_set.regions[i].config = ((uint32_t)rd_sbaccess_encoding(width) << SBCS_SBACCESS_SHIFT) | SBCS_SBREADONADDR;
        s_paced_set.regions[i].width = width;
        s_paced_set.regions[i].words = (uint16_t)words;
        /* Both fast paths rewind only SBADDRESS0. On a wider bus the
         * increment after the last read must not carry into SBADDRESS1. */
        const bool increment = width <= 4U &&
            (g_rd_debug.info.sbasize <= 32U || length <= UINT32_MAX - address);
        window = window && increment && words > 1U;
        s_paced_set.regions[i].burst = increment && words >= 5U;
        if (s_paced_set.regions[i].burst)
            burst_widths |= width;
    }


    s_paced_generation = transport.generation;
    s_paced_width = regions[0].access_size;
    probex_status_t status = PROBER_STATUS_OK;
    if (window) {
        status = rd_configure_sba(s_paced_width, false, true, true);
        if (status == PROBER_STATUS_UNAVAILABLE) {
            window = false;
            status = PROBER_STATUS_OK;
        } else if (status == PROBER_STATUS_OK) {
            status = rd_write_sba_address(regions[0].address);
        }
    }
    for (uint8_t width = 1U; !window && width <= 4U && status == PROBER_STATUS_OK; width <<= 1U) {
        if ((burst_widths & width) == 0U)
            continue;
        status = rd_configure_sba(width, true, true, true);
        if (status == PROBER_STATUS_UNAVAILABLE) {
            burst_widths &= ~((uint32_t)width);
            status = PROBER_STATUS_OK;
        }
    }
    if (status == PROBER_STATUS_OK && !window && g_rd_debug.info.sbasize > 32U)
        status = rd_dmi_write(DMI_DM_SBADDRESS1, 0U);
    if (status == PROBER_STATUS_OK && !window)
        status = rd_configure_sba(s_paced_width, true, false, false);
    if (status == PROBER_STATUS_OK)
        status = rd_pipeline_begin(&s_paced_pipeline);
    if (status == PROBER_STATUS_OK && cjtag)
        cjtag_gpio_bind_continuous_scanner(&s_paced_pipeline.stream.backend, true);

    uint32_t scans = 2U; /* Read SBCS and drain the response. */
    uint32_t config = s_paced_set.regions[region_count - 1U].config;
    for (uint8_t i = 0U; i < region_count; ++i) {
        const uint8_t width = s_paced_set.regions[i].width;
        s_paced_set.regions[i].burst &= (burst_widths & width) != 0U;
        const uint32_t words = s_paced_set.regions[i].words;
        scans += s_paced_set.regions[i].burst ? words + 3U :
                 words * (width == 8U ? 3U : 2U) + (config != s_paced_set.regions[i].config);
        config = s_paced_set.regions[i].config;
    }
    if (status == PROBER_STATUS_OK) {
        /* Reject a period shorter than the estimated wire work. The foreground
         * worker checks the deadline again during capture. */
        if (window)
            scans = s_paced_set.regions[0].words + 2U; /* Rewind and frame check. */
        const uint32_t clocks = scans * ((cjtag ? 3U : 1U) *
            ((window ? 46U : 51U) + s_paced_pipeline.additional_idle_cycles));
        uint64_t wire_us = ((uint64_t)clocks * 1000000U + transport.clock_hz - 1U) / transport.clock_hz;
        const uint64_t budget_us = wire_us + (window ? 2U + scans / 8U : (scans + 1U) / 2U + 4U);
        if (s_paced_pipeline.stream.backend.scan_data_packed == NULL || budget_us > period_us) {
            status = PROBER_STATUS_UNAVAILABLE;
        } else {
            s_paced_set.count = region_count;
            s_paced_set.period_cycles = (probex_pal_cycles_hz() / 1000000U) * period_us;
            s_paced_set.config = s_paced_set.regions[0].config;
            if (window)
                s_paced_set.config = (s_paced_set.config & ~SBCS_SBREADONADDR) | SBCS_SBREADONDATA | SBCS_SBAUTOINCREMENT;
            s_paced_set.tail = NULL;
            s_paced_set.check_pending = false;
            status = probex_board_info()->paced_stream->start_set(
                &s_paced_pipeline.stream, window ? capture_paced_window : capture_paced_set,
                window ? finish_paced_window : NULL, record_size, period_us, total, frame);
        }
    }
    if (status != PROBER_STATUS_OK) {
        const probex_status_t cleanup = rd_disable_ready_sba(s_paced_width, s_paced_generation);
        if (cleanup != PROBER_STATUS_OK)
            return cleanup;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
void rd_set_last_memory_path(bool write, riscv_debug_memory_path_t path)
{
    if (write) {
        s_last_write_memory_path = path;
    } else {
        s_last_read_memory_path = path;
    }
}

PROBER_DEBUG_RAMFUNC
uint8_t riscv_debug_progbuf_stream_idle_cycles(void)
{
#ifdef PROBEX_JTAG_FRAME_DMA
    /* The packed DATA3 group schedules the poll separately from DMI idle.
     * Keep the DTM minimum, frequency guard and adaptive backoff. */
    const debug_transport_status_t link = debug_transport_get_status();
    bool grouped = link.type == DEBUG_TRANSPORT_JTAG_GPIO;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    grouped |= link.type == DEBUG_TRANSPORT_CJTAG_GPIO;
#endif
    if (grouped && dtm_fixed_dmi_scanner_eligible()) {
        return 0U;
    }
#endif
    return PROGBUF_FAST_STREAM_IDLE_CYCLES;
}

PROBER_DEBUG_RAMFUNC
uint8_t riscv_debug_progbuf_trigger_delay_us(void)
{
    debug_transport_status_t transport;

    transport = debug_transport_get_status();
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
#ifdef PROBEX_CJTAG_FRAME_SCAN
    /* The OScan1 DATA4 backend polls ABSTRACTCS in the same DMA group.
     * A foreground delay would select the per-frame fallback. */
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO &&
        dtm_fixed_dmi_scanner_eligible() && dtm_dmi_additional_idle_cycles() <= 18U) {
        return 0U;
    }
#endif
    if (transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
        dtm_fixed_dmi_scanner_eligible() && dtm_dmi_additional_idle_cycles() <= 32U) {
        /* The board checks ABSTRACTCS after each group and never issues the
         * next autoexec trigger while the current group is busy. */
        return 0U;
    }
#endif
    return (transport.clock_hz >= 45000000U || (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO && transport.clock_hz >= 43000000U)) ? 7U : 0U;
}

bool g_rd_context_restore_failed;
bool g_rd_rtt_metadata_configuration;
bool g_rd_rtt_metadata_ready;
/* Reuse checked SBA state only within one aligned, non-wrapping command. */
bool g_rd_rtt_chain_active;
bool g_rd_rtt_chain_status_valid;
bool g_rd_rtt_chain_needs_cleanup;

PROBER_DEBUG_RAMFUNC
void rd_invalidate_context(void)
{
    ++s_debug_discovery_epoch;
    memset(&g_rd_debug, 0, sizeof(g_rd_debug));
    s_direct_data0_autoexec_verified = false;
    g_rd_wch_data1_program_words = 0U;
    s_direct_aam_postinc_verified = 0U;
    g_rd_progbuf_data_window_known = false;
    g_rd_progbuf_data_window_available = false;
    g_rd_progbuf_data_window_base = 0U;
    g_rd_rtt_metadata_configuration = false;
    g_rd_rtt_metadata_ready = false;
    g_rd_rtt_chain_active = false;
    g_rd_rtt_chain_status_valid = false;
    g_rd_rtt_chain_needs_cleanup = false;
}

PROBER_DEBUG_RAMFUNC
void riscv_debug_invalidate(void)
{
    rd_set_last_memory_path(true, RISCV_DEBUG_MEMORY_PATH_FALLBACK);
    rd_set_last_memory_path(false, RISCV_DEBUG_MEMORY_PATH_FALLBACK);
    rd_invalidate_context();
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_dmi_read(uint32_t address, uint32_t *value)
{
    uint8_t response;
    probex_status_t status = riscv_dtm_dmi_read(address, value, &response);

    if ((status == PROBER_STATUS_TIMEOUT) || (status == PROBER_STATUS_NOT_CONFIGURED) || (status == PROBER_STATUS_VERSION_MISMATCH)) {
        rd_invalidate_context();
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_dmi_write(uint32_t address, uint32_t value)
{
    uint8_t response;
    probex_status_t status = riscv_dtm_dmi_write(address, value, &response);

    if ((status == PROBER_STATUS_TIMEOUT) || (status == PROBER_STATUS_NOT_CONFIGURED) || (status == PROBER_STATUS_VERSION_MISMATCH)) {
        rd_invalidate_context();
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static uint32_t build_dmcontrol(uint32_t hart_index)
{
    return DMCONTROL_DMACTIVE | ((hart_index & 0x3FFU) << 16) | (((hart_index >> 10) & 0x3FFU) << 6);
}

PROBER_DEBUG_RAMFUNC
uint32_t rd_decode_hartsel(uint32_t dmcontrol)
{
    return ((dmcontrol >> 16) & 0x3FFU) | (((dmcontrol >> 6) & 0x3FFU) << 10);
}

PROBER_DEBUG_RAMFUNC
static uint8_t bit_width_u32(uint32_t value)
{
    uint8_t bits = 0U;

    while (value != 0U) {
        ++bits;
        value >>= 1;
    }
    return bits;
}

PROBER_DEBUG_RAMFUNC
static uint8_t hart_status_flags(uint32_t dmstatus)
{
    uint8_t flags = 0U;

    if ((dmstatus & DMSTATUS_ANYHALTED) != 0U) {
        flags |= RISCV_HART_STATUS_HALTED;
    }
    if ((dmstatus & DMSTATUS_ANYRUNNING) != 0U) {
        flags |= RISCV_HART_STATUS_RUNNING;
    }
    if ((dmstatus & DMSTATUS_ANYUNAVAIL) != 0U) {
        flags |= RISCV_HART_STATUS_UNAVAILABLE;
    }
    if ((dmstatus & DMSTATUS_ANYNONEXISTENT) != 0U) {
        flags |= RISCV_HART_STATUS_NONEXISTENT;
    }
    if ((dmstatus & DMSTATUS_ANYRESUMEACK) != 0U) {
        flags |= RISCV_HART_STATUS_RESUME_ACK;
    }
    if ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U) {
        flags |= RISCV_HART_STATUS_HAVE_RESET;
    }
    if ((dmstatus & DMSTATUS_AUTHENTICATED) != 0U) {
        flags |= RISCV_HART_STATUS_AUTHENTICATED;
    }
    return flags;
}

/*
 * **Read-and-clear, because the DM's reset flag is sticky.**
 *
 * `dmstatus.anyhavereset` is set by the DM when the hart is reset, and the only
 * thing that clears it is a `dmcontrol.ackhavereset` write - nothing clears it
 * on its own. Measured on the fixture: it reads 1 on the very first poll after
 * attach and stays 1 for ever afterwards, so as it stands it says "this hart has
 * been reset at some point", which no host can act on. That is why a target
 * resetting itself went unreported: the one bit that could have said so was
 * already set, so there was no edge to notice.
 *
 * Reading it and clearing it is what makes it an edge, and the reader that
 * observes it is the reader that consumes it. The write goes out with the same
 * dmcontrol base the hart was selected with, so it acknowledges the hart that
 * was actually read.
 *
 * **The rule this creates: a host-facing observation of the hart consumes the
 * edge; internal reads and actions do not.** It is called from the two
 * functions whose whole purpose is to answer "what is this hart doing" -
 * `riscv_debug_get_hart_status` and `riscv_debug_select_hart` - and deliberately
 * not from `rd_read_hart_status`, which the firmware also calls for its own
 * reasons (the reset transaction among them) and would otherwise eat the edge
 * before any host could see it. It is not called from `riscv_debug_halt`
 * either: halting is an action, it reports what it saw, and the next
 * observation reports the reset.
 *
 * `dmstatus` is the value read *before* the write, so the reply built from it
 * still carries the flag. That ordering is the whole point.
 */
PROBER_DEBUG_RAMFUNC
static probex_status_t ack_have_reset(uint32_t dmstatus, uint32_t dmcontrol_base)
{
    probex_status_t status;
    if ((dmstatus & DMSTATUS_ANYHAVERESET) == 0U) {
        return PROBER_STATUS_OK;
    }
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    return rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_ACKHAVERESET);
}

PROBER_DEBUG_RAMFUNC
void rd_fill_hart_status(uint32_t dmstatus, riscv_hart_status_t *hart_status)
{
    if (hart_status != NULL) {
        hart_status->hart_index = g_rd_debug.info.selected_hart;
        hart_status->dmstatus = dmstatus;
        hart_status->flags = hart_status_flags(dmstatus);
        hart_status->reserved[0] = 0U;
        hart_status->reserved[1] = 0U;
        hart_status->reserved[2] = 0U;
    }
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_wait_abstract_idle(uint32_t *abstractcs)
{
    uint32_t value = 0U;
    uint32_t poll;
    probex_status_t status;

    for (poll = 0U; poll < ABSTRACT_POLL_LIMIT; ++poll) {
        status = rd_dmi_read(DMI_DM_ABSTRACTCS, &value);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((value & ABSTRACTCS_BUSY) == 0U) {
            g_rd_debug.info.abstractcs = value;
            g_rd_debug.info.last_cmderr = (uint8_t)((value & ABSTRACTCS_CMDERR_MASK) >> 8);
            if (abstractcs != NULL) {
                *abstractcs = value;
            }
            return PROBER_STATUS_OK;
        }
    }
    return PROBER_STATUS_TIMEOUT;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_clear_abstract_error(void)
{
    uint32_t abstractcs;
    probex_status_t status = rd_wait_abstract_idle(&abstractcs);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((abstractcs & ABSTRACTCS_CMDERR_MASK) == 0U) {
        return PROBER_STATUS_OK;
    }
    status = rd_dmi_write(DMI_DM_ABSTRACTCS, ABSTRACTCS_CMDERR_MASK);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_wait_abstract_idle(&abstractcs);
    if ((status == PROBER_STATUS_OK) && ((abstractcs & ABSTRACTCS_CMDERR_MASK) != 0U)) {
        return PROBER_STATUS_IO_FAULT;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_map_cmderr(uint8_t cmderr)
{
    switch (cmderr) {
    case 0U:
        return PROBER_STATUS_OK;
    case 1U:
        return PROBER_STATUS_BUSY;
    case 2U:
        return PROBER_STATUS_UNAVAILABLE;
    case 4U:
        return PROBER_STATUS_INVALID_STATE;
    case 3U:
    case 5U:
    case 6U:
    case 7U:
    default:
        return PROBER_STATUS_IO_FAULT;
    }
}

PROBER_DEBUG_RAMFUNC
static probex_status_t abstract_command_result(uint32_t abstractcs)
{
    g_rd_debug.info.abstractcs = abstractcs;
    const uint8_t cmderr = (uint8_t)((abstractcs & ABSTRACTCS_CMDERR_MASK) >> 8);
    g_rd_debug.info.last_cmderr = cmderr;
    if (cmderr != 0U) {
        (void)rd_dmi_write(DMI_DM_ABSTRACTCS, ABSTRACTCS_CMDERR_MASK);
    }
    return rd_map_cmderr(cmderr);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t execute_prepared_abstract_command(uint32_t command)
{
    uint32_t abstractcs;
    probex_status_t status = rd_dmi_write(DMI_DM_COMMAND, command);
    if (status == PROBER_STATUS_OK)
        status = rd_wait_abstract_idle(&abstractcs);
    return status == PROBER_STATUS_OK ? abstract_command_result(abstractcs) : status;
}

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
PROBER_DEBUG_RAMFUNC
probex_status_t rd_wch_autoexec(uint32_t *cs, uint32_t *mask)
{
    ++g_dtm_activity_epoch;
    const probex_status_t status = probex_wch_rvswd_autoexec(cs, mask);
    return status == PROBER_STATUS_UNAVAILABLE ? status : rd_note_pipeline_status(status);
}

/* Issue COMMAND once. A BUSY reply inhibits the optional DATA0
 * read in hardware. Only poll status and drain the missing read. */
PROBER_DEBUG_RAMFUNC
static probex_status_t wch_run_command(unsigned arg_reg, uint32_t arg, const uint32_t *data0,
                                       uint32_t command, uint32_t *result)
{
    uint32_t cs;
    ++g_dtm_activity_epoch;
    probex_status_t status = probex_wch_rvswd_command(arg_reg, arg, data0, command, &cs, result);
    if (status == PROBER_STATUS_UNAVAILABLE) {
        if (data0) {
            status = rd_dmi_write(DMI_DM_DATA0, *data0);
            if (status != PROBER_STATUS_OK) return status;
        }
        status = arg_reg ? rd_dmi_write(arg_reg, arg) : PROBER_STATUS_OK;
        if (status == PROBER_STATUS_OK) status = execute_prepared_abstract_command(command);
    } else {
        if (status != PROBER_STATUS_OK) return rd_note_pipeline_status(status);
        if (!(cs & ABSTRACTCS_BUSY)) return abstract_command_result(cs);
        status = rd_wait_abstract_idle(&cs);
        if (status == PROBER_STATUS_OK) status = abstract_command_result(cs);
    }
    return status == PROBER_STATUS_OK && result ? rd_dmi_read(DMI_DM_DATA0, result) : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_wch_command(unsigned arg_reg, uint32_t arg, uint32_t command, uint32_t *result)
{
    return wch_run_command(arg_reg, arg, NULL, command, result);
}

/* The hart is halted, AUTOEXEC is off and ABSTRACTCS was checked.
 * A busy command has already been issued. Only drain its missing result,
 * then start the unissued suffix. Never replay an accepted write. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_wch_registers(const uint16_t *regs, uint32_t *values, unsigned count,
                                bool write, probex_status_t *errors)
{
    uint32_t commands[32];
    if (!count || count > 32U || (write && errors)) return PROBER_STATUS_INVALID_ARGUMENT;
    const uint32_t access = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | (write ? COMMAND_WRITE : 0U);
    for (unsigned i = 0U; i < count; ++i) commands[i] = access | regs[i];
    if (errors) memset(errors, 0, count * sizeof(*errors));
    unsigned i = 0U;
    while (i < count) {
        uint32_t cs;
        unsigned done;
        ++g_dtm_activity_epoch;
        probex_status_t status = probex_wch_rvswd_registers(&commands[i], &values[i], count - i, write, &done, &cs);
        if (status == PROBER_STATUS_UNAVAILABLE) {
            /* Narrow replies cannot use the checked balanced window. */
            status = rd_wch_command(write ? DMI_DM_DATA0 : 0U, write ? values[i] : 0U,
                                    commands[i], write ? NULL : &values[i]);
        } else {
            if (status != PROBER_STATUS_OK) return rd_note_pipeline_status(status);
            i += done;
            if (i == count) return abstract_command_result(cs);
            if (cs & ABSTRACTCS_BUSY) {
                status = rd_wait_abstract_idle(&cs);
                if (status != PROBER_STATUS_OK) return status;
            }
            status = abstract_command_result(cs);
            if (status == PROBER_STATUS_OK && !write) {
                status = rd_dmi_read(DMI_DM_DATA0, &values[i]);
                if (status != PROBER_STATUS_OK) return status;
            }
        }
        if (status != PROBER_STATUS_OK) {
            if (!errors || !g_rd_debug.info.last_cmderr) return status;
            values[i] = 0U;
            errors[i] = status;
            status = rd_clear_abstract_error();
            if (status != PROBER_STATUS_OK) return status;
        }
        ++i;
    }
    return PROBER_STATUS_OK;
}

/* Both scalar and post-increment commands use the same checked store.
 * Post-increment reads leave DATA0 untouched until autoexec is armed. */
static probex_status_t wch_memory_command(uint32_t address, const uint8_t *write_data,
                                          uint32_t command, uint32_t *result)
{
    const uint32_t word = write_data ? probex_load_le32(write_data) : 0U;
    return wch_run_command(DMI_DM_DATA1, address, write_data ? &word : NULL, command, result);
}
#endif

#ifdef PROBEX_RV32_REGISTER_PIPELINE
static probex_status_t read_register_batch_hart_status(uint32_t *dmstatus);

static inline bool register_frame_transport(void)
{
    const debug_transport_status_t transport = debug_transport_get_status();
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        return transport.clock_hz != 0U;
    }
#endif
    return transport.type == DEBUG_TRANSPORT_JTAG_GPIO && transport.clock_hz != 0U;
}

/* An outer register snapshot owns its binding. Only open a new scope
 * after discovery and never carry a scanner across a request boundary. */
static inline bool begin_primitive_scope(void)
{
    if (!g_rd_debug.info.initialized || riscv_dtm_packed_scope_active() || !register_frame_transport() ||
        !riscv_dtm_context_matches(g_rd_debug.info.transport_generation)) {
        return false;
    }
    riscv_dtm_packed_scope_begin(true);
    return true;
}
#endif

static inline bool register_frame_bound(void)
{
#ifdef PROBEX_RV32_REGISTER_PIPELINE
    return riscv_dtm_packed_scope_active() && register_frame_transport();
#else
    return false;
#endif
}

/* Budget from COMMAND submission, including scan time. A slow wire
 * consumes the budget itself. ABSTRACTCS still determines completion. */
enum { REGISTER_POLL_HALF_US = 15U, GPR_POLL_HALF_US = 13U };

static inline uint32_t register_poll_start(void)
{
#ifdef PROBEX_RV32_REGISTER_PIPELINE
    return (uint32_t)probex_get_mcycle();
#else
    return 0U;
#endif
}

PROBER_DEBUG_RAMFUNC
static probex_status_t submit_register_poll(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t start, unsigned half_us)
{
#ifdef PROBEX_RV32_REGISTER_PIPELINE
    if (register_frame_bound()) {
        const uint32_t cycles = (probex_pal_cycles_hz() / 2000000U) * half_us;
        while ((uint32_t)probex_get_mcycle() - start < cycles) {
            if (probex_transport_protocol_reset_pending()) {
                return PROBER_STATUS_CANCELLED;
            }
        }
    }
#else
    (void)start;
    (void)half_us;
#endif
    return rd_pipeline_read(pipeline, DMI_DM_ABSTRACTCS, NULL);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t finish_register_command(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t start,
                                               riscv_dtm_dmi_result_t *result)
{
    const probex_status_t status = submit_register_poll(pipeline, start, REGISTER_POLL_HALF_US);
    return status == PROBER_STATUS_OK ? rd_pipeline_finish(pipeline, result) : status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t poll_register_command(uint32_t command, bool prepared)
{
    uint32_t abstractcs;
    probex_status_t status = prepared ? PROBER_STATUS_OK : rd_clear_abstract_error();
    if (status == PROBER_STATUS_OK) {
        if (register_frame_bound()) {
            riscv_dtm_dmi_pipeline_t pipeline = {0};
            riscv_dtm_dmi_result_t result;
            status = rd_pipeline_begin(&pipeline);
            if (status == PROBER_STATUS_OK) {
                const uint32_t start = register_poll_start();
                status = rd_pipeline_write(&pipeline, DMI_DM_COMMAND, command, NULL);
                if (status == PROBER_STATUS_OK) {
                    status = finish_register_command(&pipeline, start, &result);
                }
            }
            if (status != PROBER_STATUS_OK) {
                riscv_dtm_dmi_pipeline_abort(&pipeline);
                return rd_note_pipeline_status(status);
            }
            abstractcs = result.data;
        } else {
            status = riscv_dtm_dmi_read_after(DMI_DM_COMMAND, command, NULL, DMI_DM_ABSTRACTCS, &abstractcs);
        }
        if (status == PROBER_STATUS_OK && (abstractcs & ABSTRACTCS_BUSY) != 0U)
            status = rd_wait_abstract_idle(&abstractcs);
    }
    return status == PROBER_STATUS_OK ? abstract_command_result(abstractcs) : rd_note_pipeline_status(status);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t execute_abstract_command(uint32_t command)
{
    probex_status_t status = rd_clear_abstract_error();

    return (status == PROBER_STATUS_OK) ? execute_prepared_abstract_command(command) : status;
}

/* Quiesce before changing SBADDRESS. HPM6700 can re-latch alignment
 * errors on an SBCS write while a preceding byte transfer left an unaligned
 * address. Aligning the saved address with read-on-address disabled, then clearing
 * errors again, also makes subsequent transfer-width changes safe. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_quiesce_sba(uint32_t access_config, uint32_t *sbcs)
{
    uint32_t config = access_config | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK;
    uint32_t address;
    uint32_t alignment_mask = (1UL << (access_config >> SBCS_SBACCESS_SHIFT)) - 1U;
    probex_status_t status = rd_dmi_write(DMI_DM_SBCS, config);

    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_read(DMI_DM_SBCS, sbcs);
    }
    if (status == PROBER_STATUS_OK && ((*sbcs & (SBCS_SBBUSY | SBCS_AUTONOMOUS_MASK)) != 0U)) {
        return PROBER_STATUS_IO_FAULT;
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_read(DMI_DM_SBADDRESS0, &address);
    }
    if (status == PROBER_STATUS_OK && (address & alignment_mask) != 0U) {
        status = rd_dmi_write(DMI_DM_SBADDRESS0, address & ~alignment_mask);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_write(DMI_DM_SBCS, config);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_read(DMI_DM_SBCS, sbcs);
    }
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t rd_refresh_dm_info(void)
{
    riscv_dtm_info_t dtm;
    uint32_t dmcontrol;
    uint32_t dmstatus;
    uint32_t hartinfo;
    uint32_t abstractcs;
    uint32_t abstractauto;
    uint32_t sbcs;
    uint32_t hartsel_mask;
    uint32_t selected_hart = 0U;
    uint32_t poll;
    probex_status_t status;

    status = riscv_dtm_get_info(&dtm);
    if (status != PROBER_STATUS_OK) {
        rd_invalidate_context();
        return status;
    }
    if (g_rd_debug.info.transport_generation == dtm.transport_generation) {
        selected_hart = g_rd_debug.info.selected_hart;
        if (g_rd_debug.info.initialized) {
            status = PROBER_STATUS_UNAVAILABLE;
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
            status = riscv_dtm_sba_control(DMI_DM_DMCONTROL, false, 0U, &dmcontrol);
#endif
            if (status == PROBER_STATUS_UNAVAILABLE || status == PROBER_STATUS_BUSY) {
                status = rd_dmi_read(DMI_DM_DMCONTROL, &dmcontrol);
            }
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            if ((dmcontrol & DMCONTROL_DMACTIVE) != 0U) {
                return PROBER_STATUS_OK;
            }
            /* DM reset does not change the USB transport generation. Cached
             * discovery would accept ignored abstract commands as zero-valued
             * registers. Re-activate and rebuild DM state for the same hart. */
        }
    }

    rd_invalidate_context();
    g_rd_debug.info.transport_generation = dtm.transport_generation;
    g_rd_debug.info.selected_hart = selected_hart;

    status = rd_dmi_read(DMI_DM_DMCONTROL, &dmcontrol);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (((dmcontrol & DMCONTROL_DMACTIVE) == 0U) || ((dmcontrol & DMCONTROL_NDMRESET) != 0U)) {
        /* Activation also establishes a known, non-resetting hart selection. */
        status = rd_dmi_write(DMI_DM_DMCONTROL, DMCONTROL_DMACTIVE | (dmcontrol & (DMCONTROL_HARTRESET | DMCONTROL_HASEL | DMCONTROL_HARTSEL_MASK)));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        for (poll = 0U; poll < RUN_CONTROL_POLL_LIMIT; ++poll) {
            status = rd_dmi_read(DMI_DM_DMCONTROL, &dmcontrol);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            if ((dmcontrol & DMCONTROL_DMACTIVE) != 0U) {
                break;
            }
        }
        if ((dmcontrol & DMCONTROL_DMACTIVE) == 0U) {
            return PROBER_STATUS_TIMEOUT;
        }
    }

    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    g_rd_debug.info.dm_version = (uint8_t)(dmstatus & DMSTATUS_VERSION_MASK);
    if ((g_rd_debug.info.dm_version != DMSTATUS_VERSION_0_13) && (g_rd_debug.info.dm_version != DMSTATUS_VERSION_1_0)) {
        return PROBER_STATUS_VERSION_MISMATCH;
    }
    if (((dmstatus & DMSTATUS_AUTHBUSY) != 0U) || ((dmstatus & DMSTATUS_AUTHENTICATED) == 0U)) {
        return PROBER_STATUS_SAFETY_INTERLOCK;
    }

    status = rd_wait_abstract_idle(&abstractcs);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* Do not change hart selection while an earlier debugger's hartreset is asserted. */
    if ((dmcontrol & DMCONTROL_HARTRESET) != 0U) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, DMCONTROL_DMACTIVE | (dmcontrol & (DMCONTROL_HASEL | DMCONTROL_HARTSEL_MASK)));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }

    status = rd_dmi_write(DMI_DM_ABSTRACTAUTO, 0U);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &abstractauto);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (abstractauto != 0U) {
        rd_invalidate_context();
        return PROBER_STATUS_IO_FAULT;
    }

    status = rd_dmi_write(DMI_DM_DMCONTROL, DMCONTROL_DMACTIVE | DMCONTROL_HARTSEL_MASK);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_DMCONTROL, &dmcontrol);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    hartsel_mask = rd_decode_hartsel(dmcontrol);
    g_rd_debug.info.hartsel_bits = bit_width_u32(hartsel_mask);

    if ((selected_hart & ~hartsel_mask) != 0U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    g_rd_debug.dmcontrol_base = build_dmcontrol(selected_hart);
    status = rd_dmi_write(DMI_DM_DMCONTROL, g_rd_debug.dmcontrol_base);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    g_rd_debug.info.selected_hart = selected_hart;
    g_rd_debug.selected_hart_valid = true;

    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_HARTINFO, &hartinfo);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_ABSTRACTCS, &abstractcs);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_SBCS, &sbcs);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((((sbcs & SBCS_SBASIZE_MASK) >> 5) != 0U) && (((sbcs & SBCS_SBVERSION_MASK) >> 29) == SBCS_SBVERSION_1)) {
        for (poll = 0U; ((sbcs & SBCS_SBBUSY) != 0U) && (poll < RISCV_SBA_POLL_LIMIT); ++poll) {
            status = rd_dmi_read(DMI_DM_SBCS, &sbcs);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
        }
        if ((sbcs & SBCS_SBBUSY) != 0U) {
            rd_invalidate_context();
            return PROBER_STATUS_TIMEOUT;
        }
        if ((sbcs & (SBCS_AUTONOMOUS_MASK | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK)) != 0U) {
            status = rd_quiesce_sba(sbcs & (7UL << SBCS_SBACCESS_SHIFT), &sbcs);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            if ((sbcs & (SBCS_SBBUSY | SBCS_AUTONOMOUS_MASK | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK)) != 0U) {
                rd_invalidate_context();
                return PROBER_STATUS_IO_FAULT;
            }
        }
    }

    g_rd_debug.info.dmstatus = dmstatus;
    g_rd_debug.hartinfo = hartinfo;
    g_rd_debug.info.abstractcs = abstractcs;
    g_rd_debug.info.sbcs = sbcs;
    g_rd_debug.info.datacount = (uint8_t)(abstractcs & ABSTRACTCS_DATACOUNT_MASK);
    g_rd_debug.info.progbufsize = (uint8_t)((abstractcs & ABSTRACTCS_PROGBUFSIZE_MASK) >> 24);
    g_rd_debug.info.sbasize = (uint8_t)((sbcs & SBCS_SBASIZE_MASK) >> 5);
    g_rd_debug.info.sbaccess_mask = (uint8_t)(sbcs & 0x1FU);
    g_rd_debug.info.capabilities = RISCV_DEBUG_CAP_RUN_CONTROL;
    if (g_rd_debug.info.datacount >= 1U) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_ABSTRACT_REG32;
    }
    /* REG64 is a selected-hart capability, not just a data-register count.
     * Leave it clear at discovery time and latch it after a successful 64-bit
     * abstract register transfer. Host tools can still use datacount >= 2 to
     * decide whether a 64-bit probe is representable. */
    if ((g_rd_debug.info.sbasize != 0U) && (g_rd_debug.info.sbaccess_mask != 0U) && (((sbcs & SBCS_SBVERSION_MASK) >> 29) == SBCS_SBVERSION_1)) {
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_SBA;
    }

    /* Cache only for this DM discovery. rd_invalidate_context clears the map. */
    if (debug_transport_is_direct_dmi(debug_transport_get_status().type)) {
        uint32_t chip;
        uint8_t response;
        if (riscv_dtm_dmi_read(0x7FU, &chip, &response) == PROBER_STATUS_OK && response == 0U)
            g_rd_debug.wch_sram_kib = wch_sram_kib(chip);
    }
    g_rd_debug.info.initialized = true;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_get_info(riscv_debug_info_t *info)
{
    probex_status_t status = rd_refresh_dm_info();

    if ((status == PROBER_STATUS_OK) && (info != NULL)) {
        *info = g_rd_debug.info;
    }
    return status;
}

static bool trigger_owner_current(const riscv_debug_trigger_owner_t *owner)
{
    return g_rd_debug.info.initialized && g_rd_debug.selected_hart_valid &&
           g_rd_debug.info.selected_hart == owner->hart &&
           g_rd_debug.info.transport_generation == owner->generation &&
           (!owner->confirmed || owner->discovery_epoch == s_debug_discovery_epoch) &&
           riscv_dtm_context_matches(owner->generation);
}

probex_status_t riscv_debug_check_trigger_owner(riscv_debug_trigger_owner_t *owner, riscv_hart_status_t *observed)
{
    uint32_t dmstatus = 0U;
    const uint32_t discovery_epoch = s_debug_discovery_epoch;
    if (observed != NULL)
        memset(observed, 0, sizeof(*observed));
    if (!trigger_owner_current(owner))
        return PROBER_STATUS_INVALID_STATE;
    probex_status_t status = rd_check_halted_hart_owner(owner->generation, owner->hart,
                                                       g_rd_debug.info.dm_version, &dmstatus);
    if (observed != NULL)
        observed->dmstatus = dmstatus;
    if (status != PROBER_STATUS_OK)
        return status;
    if ((dmstatus & DMSTATUS_ANYHAVERESET) != 0U || s_debug_discovery_epoch != discovery_epoch ||
        !trigger_owner_current(owner))
        return PROBER_STATUS_INVALID_STATE;
    if (observed != NULL)
        rd_fill_hart_status(dmstatus, observed);
    owner->discovery_epoch = discovery_epoch;
    owner->confirmed = true;
    return PROBER_STATUS_OK;
}

probex_status_t riscv_debug_write_trigger_csr(riscv_debug_trigger_owner_t *owner, uint16_t regno, uint32_t value)
{
    if (!owner->confirmed || (regno != CSR_TSELECT && regno != CSR_TDATA1))
        return PROBER_STATUS_INVALID_STATE;
    const probex_status_t status = riscv_debug_check_trigger_owner(owner, NULL);
    return status == PROBER_STATUS_OK ? rd_abstract_write_register_raw(regno, 4U, value, false) : status;
}
PROBER_DEBUG_RAMFUNC
probex_status_t rd_read_hart_status(uint32_t *dmstatus)
{
    probex_status_t status = rd_refresh_dm_info();
    return status == PROBER_STATUS_OK ? rd_read_hart_status_after_refresh(dmstatus) : status;
}

/* Within a request whose validation already refreshed DMCONTROL. Always
 * read live DMSTATUS so a reset invalidates the remembered XLEN. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_read_hart_status_after_refresh(uint32_t *dmstatus)
{
    uint32_t value;
    probex_status_t status = rd_dmi_read(DMI_DM_DMSTATUS, &value);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    g_rd_debug.info.dmstatus = value;
    if ((value & DMSTATUS_ANYHAVERESET) != 0U) {
        g_rd_debug.selected_hart_xlen = 0U;
    }
    if (dmstatus != NULL) {
        *dmstatus = value;
    }
    return PROBER_STATUS_OK;
}

/*
 * **The same answer, without consuming the reset edge.**
 *
 * `riscv_debug_get_hart_status` clears `dmstatus.anyhavereset` as it reports it
 * (see `ack_have_reset`), because a host observation is what turns that sticky
 * bit into an edge. A caller that is *not* telling a host what the hart is
 * doing - `WAIT_HART_STOP`, which polls in a loop - must not consume an edge it
 * is not reporting, or a reset would be swallowed by a wait.
 */
PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_peek_hart_status(riscv_hart_status_t *hart_status)
{
    uint32_t dmstatus;
    probex_status_t status = rd_read_hart_status(&dmstatus);

    if (status == PROBER_STATUS_OK) {
        rd_fill_hart_status(dmstatus, hart_status);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_get_hart_status(riscv_hart_status_t *hart_status)
{
    uint32_t dmstatus;
#ifdef PROBEX_RV32_REGISTER_PIPELINE
    /* The DMSTATUS request can capture the DMCONTROL response. Keep
     * acknowledgement of the sticky reset edge after both replies. */
    const bool bind = begin_primitive_scope();
    probex_status_t status = register_frame_bound() ? read_register_batch_hart_status(&dmstatus)
                                                   : rd_read_hart_status(&dmstatus);
    if (bind) {
        riscv_dtm_packed_scope_end();
    }
#else
    probex_status_t status = rd_read_hart_status(&dmstatus);
#endif

    if (status == PROBER_STATUS_OK) {
        rd_fill_hart_status(dmstatus, hart_status);
        status = ack_have_reset(dmstatus, g_rd_debug.dmcontrol_base);
    }
    return status;
}

probex_status_t riscv_debug_select_hart(uint32_t hart_index, riscv_hart_status_t *hart_status)
{
    uint32_t previous_dmcontrol_base;
    uint32_t candidate_dmcontrol;
    uint32_t dmcontrol = 0U;
    uint32_t dmstatus;
    uint32_t hartinfo = 0U;
    bool selection_attempted = false;
    probex_status_t rollback_status;
    probex_status_t status = rd_refresh_dm_info();

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((hart_index >= (1UL << 20)) || ((g_rd_debug.info.hartsel_bits < 20U) && (hart_index >= (1UL << g_rd_debug.info.hartsel_bits)))) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    previous_dmcontrol_base = g_rd_debug.dmcontrol_base;
    candidate_dmcontrol = build_dmcontrol(hart_index);
    selection_attempted = true;
    status = rd_dmi_write(DMI_DM_DMCONTROL, candidate_dmcontrol);
    if (status != PROBER_STATUS_OK) {
        goto rollback;
    }
    status = rd_dmi_read(DMI_DM_DMCONTROL, &dmcontrol);
    if (status != PROBER_STATUS_OK) {
        goto rollback;
    }
    if (rd_decode_hartsel(dmcontrol) != hart_index) {
        status = PROBER_STATUS_INVALID_ARGUMENT;
        goto rollback;
    }

    status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
    if (status != PROBER_STATUS_OK) {
        goto rollback;
    }
    rd_fill_hart_status(dmstatus, hart_status);
    /* The base this hart was selected with, not the one being replaced: the
     * acknowledgement has to name the hart whose status was just read. */
    status = ack_have_reset(dmstatus, candidate_dmcontrol);
    if (status != PROBER_STATUS_OK) {
        goto rollback;
    }
    if (hart_status != NULL) {
        hart_status->hart_index = hart_index;
    }
    if ((dmstatus & DMSTATUS_ANYNONEXISTENT) != 0U) {
        status = PROBER_STATUS_INVALID_ARGUMENT;
        goto rollback;
    }
    status = rd_dmi_read(DMI_DM_HARTINFO, &hartinfo);
    if (status != PROBER_STATUS_OK) {
        goto rollback;
    }

    if (hart_index != g_rd_debug.info.selected_hart || hartinfo != g_rd_debug.hartinfo) {
        g_rd_progbuf_data_window_known = false;
    }
    g_rd_debug.dmcontrol_base = candidate_dmcontrol;
    g_rd_debug.info.selected_hart = hart_index;
    g_rd_debug.info.dmstatus = dmstatus;
    g_rd_debug.hartinfo = hartinfo;
    g_rd_debug.selected_hart_valid = true;
    g_rd_debug.selected_hart_xlen = 0U;
    s_direct_data0_autoexec_verified = false;
    g_rd_wch_data1_program_words = 0U;
    s_direct_aam_postinc_verified = 0U;
    return PROBER_STATUS_OK;

rollback:
    if (!selection_attempted) {
        return status;
    }
    rollback_status = rd_dmi_write(DMI_DM_DMCONTROL, previous_dmcontrol_base);
    if (rollback_status != PROBER_STATUS_OK) {
        rd_invalidate_context();
        return rollback_status;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_validate_selected_hart(uint32_t dmstatus, bool require_halted)
{
    if (!g_rd_debug.selected_hart_valid) {
        return PROBER_STATUS_INVALID_STATE;
    }
    if ((dmstatus & DMSTATUS_ANYNONEXISTENT) != 0U) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if ((dmstatus & DMSTATUS_ANYUNAVAIL) != 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (require_halted && ((dmstatus & DMSTATUS_ANYHALTED) == 0U)) {
        return PROBER_STATUS_INVALID_STATE;
    }
    return PROBER_STATUS_OK;
}

probex_status_t riscv_debug_halt(riscv_hart_status_t *hart_status)
{
    uint32_t dmcontrol_base;
    uint32_t dmstatus = 0U;
    uint32_t poll;
    uint64_t started;
    uint64_t budget = debug_transport_get_cpu_clock_hz(); /* one second */
    bool job_submitted = false;
    riscv_dtm_dmi_job_request_t job_requests[2];
    riscv_dtm_dmi_job_result_t job_results[2];
    probex_status_t status = rd_refresh_dm_info();

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    dmcontrol_base = g_rd_debug.dmcontrol_base;
    job_requests[0] = (riscv_dtm_dmi_job_request_t){
        .address = DMI_DM_DMCONTROL,
        .data = dmcontrol_base | DMCONTROL_HALTREQ,
        .operation = RISCV_DMI_OP_WRITE,
    };
    job_requests[1] = (riscv_dtm_dmi_job_request_t){
        .address = DMI_DM_DMSTATUS,
        .operation = RISCV_DMI_OP_READ,
    };
    status = riscv_dtm_dmi_job(job_requests, 2U, job_results);
    if (status == PROBER_STATUS_OK) {
        job_submitted = true;
        dmstatus = job_results[1].data;
        if ((dmstatus & DMSTATUS_ANYHALTED) != 0U)
            goto halt_clear;
    } else if (status != PROBER_STATUS_UNAVAILABLE && status != PROBER_STATUS_BUSY) {
        /* The write may have executed before the job failed. Never replay it
         * blindly; clear HALTREQ in the bounded cleanup path below. */
        goto halt_clear;
    } else {
        status = PROBER_STATUS_OK;
    }
    if (!job_submitted) {
        status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_HALTREQ);
        if (status != PROBER_STATUS_OK) {
            /* A failed transfer can still have asserted HALTREQ. */
            probex_status_t cleanup = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base);
            if (cleanup != PROBER_STATUS_OK) {
                rd_invalidate_context();
                return cleanup;
            }
            return status;
        }
    }

    started = rd_run_control_now();
    /* A scan count is not a time budget: accelerated links may finish 1024
     * polls before a reset/resume transient ends. Keep HALTREQ pending while
     * the hart is temporarily unavailable and bound the wait by elapsed time. */
    for (poll = 0U;; ++poll) {
        uint64_t now = rd_run_control_now();
        if (now - started >= budget) {
            status = PROBER_STATUS_TIMEOUT;
            break;
        }
        status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
        if (status != PROBER_STATUS_OK) {
            break;
        }
        status = rd_validate_selected_hart(dmstatus, false);
        if (status == PROBER_STATUS_UNAVAILABLE) {
            if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 && (dmstatus & DMSTATUS_STICKYUNAVAIL) != 0U) {
                status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_HALTREQ | DMCONTROL_ACKUNAVAIL);
                if (status != PROBER_STATUS_OK) {
                    break;
                }
            }
            continue;
        }
        if (status != PROBER_STATUS_OK) {
            break;
        }
        if ((dmstatus & DMSTATUS_ANYHALTED) != 0U) {
            status = PROBER_STATUS_OK;
            break;
        }
        if ((poll & 31U) == 0U) {
            /* Resetting harts can lose an earlier request. Reassert the same
             * level after availability returns, without changing hart select. */
            status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_HALTREQ);
            if (status != PROBER_STATUS_OK) {
                break;
            }
        }
    }
halt_clear:
    {
        probex_status_t clear_status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base);
        if (clear_status != PROBER_STATUS_OK) {
            rd_invalidate_context();
            status = clear_status;
        }
    }
    if ((status == PROBER_STATUS_OK) && ((dmstatus & DMSTATUS_ANYHALTED) == 0U)) {
        status = PROBER_STATUS_TIMEOUT;
    }
    g_rd_debug.info.dmstatus = dmstatus;
    rd_fill_hart_status(dmstatus, hart_status);
    return status;
}

static probex_status_t resume_selected(bool wait_for_halt, uint32_t *final_dmstatus,
                                       riscv_debug_trigger_owner_t *owner, bool *resume_requested)
{
    uint32_t dmcontrol_base = g_rd_debug.dmcontrol_base;
    uint32_t dmstatus = 0U;
    uint64_t started;
    uint64_t budget = debug_transport_get_cpu_clock_hz(); /* one second */
    bool resume_ack = false;
    probex_status_t status;
    probex_status_t clear_status;

    if (g_rd_context_restore_failed) {
        return PROBER_STATUS_INVALID_STATE;
    }
    status = rd_wait_abstract_idle(NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (owner != NULL) {
        status = riscv_debug_check_trigger_owner(owner, NULL);
        if (status != PROBER_STATUS_OK)
            return status;
        *resume_requested = true;
    }
    /* The hart can change misa while running. */
    g_rd_wch_data1_program_words = 0U;
    status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_RESUMEREQ);
    if (status != PROBER_STATUS_OK) {
        /* The request may have reached the DM even on a transport error. */
        if (owner != NULL && !trigger_owner_current(owner))
            return status;
        probex_status_t cleanup = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base);
        if (cleanup != PROBER_STATUS_OK) {
            rd_invalidate_context();
            return cleanup;
        }
        return status;
    }

    started = rd_run_control_now();
    for (;;) {
        if (rd_run_control_now() - started >= budget) {
            status = PROBER_STATUS_TIMEOUT;
            goto clear_request;
        }
        status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
        if (status != PROBER_STATUS_OK) {
            goto clear_request;
        }
        if (owner != NULL && (!trigger_owner_current(owner) || (dmstatus & DMSTATUS_ANYHAVERESET) != 0U)) {
            status = PROBER_STATUS_INVALID_STATE;
            goto clear_request;
        }
        status = rd_validate_selected_hart(dmstatus, false);
        if (status == PROBER_STATUS_UNAVAILABLE) {
            if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 && (dmstatus & DMSTATUS_STICKYUNAVAIL) != 0U) {
                status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_ACKUNAVAIL);
                if (status != PROBER_STATUS_OK) {
                    goto clear_request;
                }
            }
            continue;
        }
        if (status != PROBER_STATUS_OK) {
            goto clear_request;
        }
        if ((dmstatus & DMSTATUS_ANYRESUMEACK) != 0U) {
            resume_ack = true;
            break;
        }
    }
clear_request:
    if (owner != NULL && !trigger_owner_current(owner))
        return PROBER_STATUS_INVALID_STATE;
    clear_status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base);
    if (clear_status != PROBER_STATUS_OK) {
        rd_invalidate_context();
        return clear_status;
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (!resume_ack) {
        return PROBER_STATUS_TIMEOUT;
    }

    if (wait_for_halt) {
        started = rd_run_control_now();
        for (;;) {
            if (rd_run_control_now() - started >= budget) {
                return PROBER_STATUS_TIMEOUT;
            }
            status = rd_dmi_read(DMI_DM_DMSTATUS, &dmstatus);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            if (owner != NULL && (!trigger_owner_current(owner) || (dmstatus & DMSTATUS_ANYHAVERESET) != 0U))
                return PROBER_STATUS_INVALID_STATE;
            status = rd_validate_selected_hart(dmstatus, false);
            if (status == PROBER_STATUS_UNAVAILABLE) {
                if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 && (dmstatus & DMSTATUS_STICKYUNAVAIL) != 0U) {
                    status = rd_dmi_write(DMI_DM_DMCONTROL, dmcontrol_base | DMCONTROL_ACKUNAVAIL);
                    if (status != PROBER_STATUS_OK) {
                        return status;
                    }
                }
                continue;
            }
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            if ((dmstatus & DMSTATUS_ANYHALTED) != 0U) {
                break;
            }
        }
        if ((dmstatus & DMSTATUS_ANYHALTED) == 0U) {
            return PROBER_STATUS_TIMEOUT;
        }
    }

    if (final_dmstatus != NULL) {
        *final_dmstatus = dmstatus;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_validate_register_width(uint8_t width_bytes)
{
    if (width_bytes == 4U) {
        return (g_rd_debug.info.datacount >= 1U) ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
    }
    if (width_bytes == 8U) {
        return (g_rd_debug.info.datacount >= 2U) ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
    }
    return PROBER_STATUS_INVALID_ARGUMENT;
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
static bool cjtag_register_eligible(void)
{
    return debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO &&
           dtm_fixed_dmi_scanner_eligible() && dtm_dmi_additional_idle_cycles() <= 18U;
}

/* The optional DATA0 transfer belongs to a completed read or prepares
 * this write. Never fetch new data until ABSTRACTCS confirms completion.
 * Keep the transport result separate from per-register command errors. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_cjtag_access_register(uint32_t command, uint64_t prefix, uint32_t *previous,
                                             unsigned *poll_count, probex_status_t *result)
{
    const unsigned polls = *poll_count;
    const uint64_t poll = DMI_FIXED_READ(DMI_DM_ABSTRACTCS);
    /* At an independent span boundary, capture the previous DATA0 in
     * the scan that writes the next address. Neither access uses AUTOEXEC. */
    const bool carry = previous && (prefix & 3U) == RISCV_DMI_OP_WRITE;
    const uint64_t tx[] = {DMI_FIXED_READ(DMI_DM_DATA0), prefix,
                           DMI_FIXED_WRITE(DMI_DM_COMMAND) | ((uint64_t)command << 2U),
                           poll, polls == 2U ? poll : 0U, 0U};
    uint64_t rx[6];
    const unsigned skip = carry ? 0U : (prefix ? 1U : 2U);
    probex_status_t status = dtm_cjtag_control(tx + skip, rx + skip, 4U + polls - skip);
    if (status != PROBER_STATUS_OK) {
        return rd_note_pipeline_status(status);
    }
    if (previous) {
        *previous = (uint32_t)(rx[skip + 1U] >> 2U);
    }
    /* Use the first poll of this command to schedule the next one
     * within this batch only. The final status is always checked. */
    *poll_count = ((uint32_t)(rx[4] >> 2U) & ABSTRACTCS_BUSY) ? 2U : 1U;
    uint32_t abstractcs = (uint32_t)(rx[3U + polls] >> 2U);
    if (abstractcs & ABSTRACTCS_BUSY) {
        status = rd_wait_abstract_idle(&abstractcs);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    *result = abstract_command_result(abstractcs);
    return PROBER_STATUS_OK;
}

unsigned rd_cjtag_register_polls(void)
{
    /* Same 7.5 us initial poll budget as submit_register_poll. */
    const unsigned slots = 3U * (46U + dtm_dmi_additional_idle_cycles());
    return debug_transport_get_status().clock_hz * REGISTER_POLL_HALF_US > slots * 2000000U ? 2U : 1U;
}

static probex_status_t cjtag_single_register(uint32_t command, uint64_t prefix, bool prepared)
{
    probex_status_t status = prepared ? PROBER_STATUS_OK : rd_clear_abstract_error();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    probex_status_t result;
    unsigned polls = rd_cjtag_register_polls();
    status = rd_cjtag_access_register(command, prefix, NULL, &polls, &result);
    return status == PROBER_STATUS_OK ? result : status;
}
#endif

PROBER_DEBUG_RAMFUNC
static probex_status_t abstract_read_register_job(uint32_t command, uint32_t *value)
{
    uint32_t abstractcs;
    probex_status_t status = rd_wait_abstract_idle(&abstractcs);
    if (status != PROBER_STATUS_OK)
        return status;
    if ((abstractcs & ABSTRACTCS_CMDERR_MASK) != 0U) {
        status = rd_dmi_write(DMI_DM_ABSTRACTCS, ABSTRACTCS_CMDERR_MASK);
        if (status != PROBER_STATUS_OK)
            return status;
    }

    const riscv_dtm_dmi_job_request_t requests[4] = {
        { .address = DMI_DM_COMMAND, .data = command, .operation = RISCV_DMI_OP_WRITE },
        { .address = DMI_DM_ABSTRACTCS, .operation = RISCV_DMI_OP_READ },
        { .address = DMI_DM_DATA0, .operation = RISCV_DMI_OP_READ },
        { .address = DMI_DM_DATA0 + 1U, .operation = RISCV_DMI_OP_READ },
    };
    riscv_dtm_dmi_job_result_t results[4];
    status = riscv_dtm_dmi_job(requests, 3U, results);
    if (status != PROBER_STATUS_OK)
        return status;
    abstractcs = results[1].data;
    if ((abstractcs & ABSTRACTCS_BUSY) != 0U) {
        status = rd_wait_abstract_idle(&abstractcs);
        if (status != PROBER_STATUS_OK)
            return status;
        status = rd_dmi_read(DMI_DM_DATA0, value);
        if (status != PROBER_STATUS_OK)
            return status;
    } else {
        *value = results[2].data;
    }
    return abstract_command_result(abstractcs);
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_abstract_read_register_prepared(uint16_t regno, uint8_t width_bytes, uint64_t *value, bool prepared, bool batch)
{
    uint32_t low;
    uint32_t high = 0U;
    uint32_t command;
    probex_status_t status;

    command = ((width_bytes == 8U ? 3UL : 2UL) << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | regno;
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (width_bytes == 4U && rd_wch_x315()) {
        if (!prepared && (status = rd_clear_abstract_error()) != PROBER_STATUS_OK) return status;
        status = rd_wch_command(0U, 0U, command, &low);
        if (status == PROBER_STATUS_OK) *value = low;
        return status;
    }
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (cjtag_register_eligible()) {
        status = cjtag_single_register(command, 0U, prepared);
    } else
#endif
    {
        /* A bound scanner cannot start a small job. Avoid its idle probe
         * and let the regular command path perform the checked preparation. */
        if (!prepared && !batch && width_bytes == 4U && !register_frame_bound()) {
            status = abstract_read_register_job(command, &low);
            if (status != PROBER_STATUS_UNAVAILABLE) {
                if (status == PROBER_STATUS_OK)
                    *value = low;
                return status;
            }
        }
        if (batch || register_frame_bound()) {
            status = poll_register_command(command, prepared);
        } else {
            status = prepared ? execute_prepared_abstract_command(command) : execute_abstract_command(command);
        }
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = rd_dmi_read(DMI_DM_DATA0, &low);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (width_bytes == 8U) {
        status = rd_dmi_read(DMI_DM_DATA0 + 1U, &high);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    *value = (uint64_t)low | ((uint64_t)high << 32);
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_abstract_read_register_raw(uint16_t regno, uint8_t width_bytes, uint64_t *value)
{
    return rd_abstract_read_register_prepared(regno, width_bytes, value, false, false);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t abstract_write_register_job(uint32_t command, uint32_t value)
{
    uint32_t abstractcs;
    probex_status_t status = rd_wait_abstract_idle(&abstractcs);
    if (status != PROBER_STATUS_OK)
        return status;
    const riscv_dtm_dmi_job_request_t requests[4] = {
        { .address = DMI_DM_ABSTRACTCS, .data = ABSTRACTCS_CMDERR_MASK, .operation = RISCV_DMI_OP_WRITE },
        { .address = DMI_DM_DATA0, .data = value, .operation = RISCV_DMI_OP_WRITE },
        { .address = DMI_DM_COMMAND, .data = command, .operation = RISCV_DMI_OP_WRITE },
        { .address = DMI_DM_ABSTRACTCS, .operation = RISCV_DMI_OP_READ },
    };
    riscv_dtm_dmi_job_result_t results[4];
    status = riscv_dtm_dmi_job(requests, 4U, results);
    if (status != PROBER_STATUS_OK)
        return status;
    abstractcs = results[3].data;
    if ((abstractcs & ABSTRACTCS_BUSY) != 0U)
        status = rd_wait_abstract_idle(&abstractcs);
    return status == PROBER_STATUS_OK ? abstract_command_result(abstractcs) : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_abstract_write_register_prepared(uint16_t regno, uint8_t width_bytes, uint64_t value, bool postexec, bool prepared)
{
    uint32_t command;
    probex_status_t status;

    command = ((width_bytes == 8U ? 3UL : 2UL) << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | COMMAND_WRITE | regno | (postexec ? COMMAND_POSTEXEC : 0U);
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (width_bytes == 4U && rd_wch_x315()) {
        if (!prepared && (status = rd_clear_abstract_error()) != PROBER_STATUS_OK) return status;
        return rd_wch_command(DMI_DM_DATA0, (uint32_t)value, command, NULL);
    }
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (width_bytes == 4U && cjtag_register_eligible()) {
        const uint64_t prefix = DMI_FIXED_WRITE(DMI_DM_DATA0) | ((uint64_t)(uint32_t)value << 2U);
        return cjtag_single_register(command, prefix, prepared);
    }
#endif
    if (!prepared && width_bytes == 4U && !register_frame_bound()) {
        status = abstract_write_register_job(command, (uint32_t)value);
        if (status != PROBER_STATUS_UNAVAILABLE)
            return status;
    }
    if (!prepared) {
        status = rd_clear_abstract_error();
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    status = rd_dmi_write(DMI_DM_DATA0, (uint32_t)value);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (width_bytes == 8U) {
        status = rd_dmi_write(DMI_DM_DATA0 + 1U, (uint32_t)(value >> 32));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }

    if (!postexec && register_frame_bound()) {
        return poll_register_command(command, true);
    }
    return execute_prepared_abstract_command(command);
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_abstract_write_register_raw(uint16_t regno, uint8_t width_bytes, uint64_t value, bool postexec)
{
    return rd_abstract_write_register_prepared(regno, width_bytes, value, postexec, false);
}

/* Recheck DM activity and halt state before each item. DMSTATUS is safe
 * to query while capturing DMCONTROL; inactive DM takes normal discovery. */
PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os")))
static probex_status_t read_register_batch_hart_status(uint32_t *dmstatus)
{
    uint32_t dmcontrol;
    if (!g_rd_debug.info.initialized || !riscv_dtm_context_matches(g_rd_debug.info.transport_generation))
        return rd_read_hart_status(dmstatus);
    probex_status_t status = PROBER_STATUS_UNAVAILABLE;
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (rd_wch_x315()) {
        uint32_t pair[2];
        status = riscv_dtm_rvswd_window(DMI_DM_DMCONTROL, pair, NULL, 2U);
        if (status == PROBER_STATUS_OK) {
            dmcontrol = pair[0];
            *dmstatus = pair[1];
        }
    }
#endif
    if (status == PROBER_STATUS_UNAVAILABLE)
        status = riscv_dtm_dmi_read_after(DMI_DM_DMCONTROL, 0U, &dmcontrol, DMI_DM_DMSTATUS, dmstatus);
    if (status != PROBER_STATUS_OK)
        return rd_note_pipeline_status(status);
    if ((dmcontrol & DMCONTROL_DMACTIVE) == 0U)
        return rd_read_hart_status(dmstatus);
    g_rd_debug.info.dmstatus = *dmstatus;
    if ((*dmstatus & DMSTATUS_ANYHAVERESET) != 0U)
        g_rd_debug.selected_hart_xlen = 0U;
    return PROBER_STATUS_OK;
}

static bool register_snapshot_context_matches(const riscv_debug_register_batch_t *batch)
{
    return batch->discovery_epoch == s_debug_discovery_epoch &&
           riscv_dtm_context_matches(batch->generation);
}

#ifdef RD_CAPTURE_PIPELINE
static inline bool capture_bound(void)
{
#ifdef PROBEX_JTAG_FRAME_DMA
    return register_frame_bound();
#else
    /* The portable scope already checked the transport, chain, DMI width
     * and idle support before binding the JTAG or cJTAG scanner. */
    return riscv_dtm_packed_scope_active();
#endif
}

/* This scope is bound only for RV32 captures after ABSTRACTAUTO=0 and
 * idle have been verified. Choose the schedule before the first command. */
PROBER_DEBUG_RAMFUNC
bool rd_capture_pipeline_available(void)
{
#ifdef PROBEX_JTAG_FRAME_DMA
    if (!register_frame_bound() || !dtm_fixed_dmi_scanner_eligible()) {
        return false;
    }
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (cjtag_register_eligible()) {
        return true;
    }
#endif
    return debug_transport_get_status().type == DEBUG_TRANSPORT_JTAG_GPIO;
#else
    return capture_bound();
#endif
}

/* One dependency group: [consume completed DATA0], [write address],
 * COMMAND, ABSTRACTCS poll(s), drain. Never schedule the next DATA0
 * access until the last poll has completed without a command error. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_capture_command(uint32_t command, const uint32_t *address, uint32_t *previous)
{
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        uint64_t prefix = previous ? DMI_FIXED_READ(DMI_DM_DATA0) : 0U;
        if (address) {
            prefix = DMI_FIXED_WRITE(DMI_DM_DATA0) | ((uint64_t)*address << 2U);
        }
        unsigned polls = rd_cjtag_register_polls();
        probex_status_t result;
        probex_status_t status = rd_cjtag_access_register(command, prefix, previous, &polls, &result);
        return status == PROBER_STATUS_OK ? result : status;
    }
#endif
    riscv_dtm_dmi_pipeline_t pipeline = { 0 };
    riscv_dtm_dmi_result_t data = { 0 }, result;
    probex_status_t status = rd_pipeline_begin(&pipeline);
    if (previous && status == PROBER_STATUS_OK) {
        status = rd_pipeline_read(&pipeline, DMI_DM_DATA0, NULL);
    }
    if (address && status == PROBER_STATUS_OK) {
        status = rd_pipeline_write(&pipeline, DMI_DM_DATA0, *address, previous ? &data : NULL);
    }
    if (status == PROBER_STATUS_OK) {
        const uint32_t start = register_poll_start();
        status = rd_pipeline_write(&pipeline, DMI_DM_COMMAND, command, previous && !address ? &data : NULL);
        if (status == PROBER_STATUS_OK) {
            status = finish_register_command(&pipeline, start, &result);
        }
    }
    if (status != PROBER_STATUS_OK) {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
        return status;
    }
    uint32_t abstractcs = result.data;
    if (abstractcs & ABSTRACTCS_BUSY) {
        status = rd_wait_abstract_idle(&abstractcs);
    }
    if (status == PROBER_STATUS_OK) {
        status = abstract_command_result(abstractcs);
    }
    if (previous && status == PROBER_STATUS_OK) {
        if (!data.valid || data.address != DMI_DM_DATA0 || data.operation != RISCV_DTM_DMI_OPERATION_READ) {
            return PROBER_STATUS_IO_FAULT;
        }
        *previous = data.data;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_capture_registers(const riscv_debug_register_batch_t *batch, const uint16_t *regs,
                                     uint32_t *values, unsigned count)
{
    probex_status_t status = rd_validate_register_width(4U);
    if (status != PROBER_STATUS_OK || !count || !batch->read_snapshot) {
        return status != PROBER_STATUS_OK ? status : PROBER_STATUS_INVALID_STATE;
    }
    for (unsigned i = 0; i < count; ++i) {
        if (!register_snapshot_context_matches(batch) || !capture_bound()) {
            return PROBER_STATUS_INVALID_STATE;
        }
        const uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | regs[i];
        status = rd_capture_command(command, NULL, i ? &values[i - 1U] : NULL);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return rd_dmi_read(DMI_DM_DATA0, &values[count - 1U]);
}
#endif

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_begin_register_reads(riscv_debug_register_batch_t *batch)
{
    return rd_observe_register_hart(batch, NULL);
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_observe_register_hart(riscv_debug_register_batch_t *batch, riscv_hart_status_t *hart)
{
    uint32_t dmstatus;
    probex_status_t status = read_register_batch_hart_status(&dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (hart) {
        rd_fill_hart_status(dmstatus, hart);
        const uint32_t unsafe = DMSTATUS_ANYRUNNING | DMSTATUS_ANYUNAVAIL | DMSTATUS_ANYNONEXISTENT |
                                DMSTATUS_ANYHAVERESET | DMSTATUS_ANYNDMRESETPENDING;
        if (!(dmstatus & DMSTATUS_ANYHALTED) || (dmstatus & unsafe)) {
            return PROBER_STATUS_OK;
        }
    }
    status = rd_validate_selected_hart(dmstatus, true);
    /* An already latched reset cannot serve as evidence of a new reset. */
    if (status == PROBER_STATUS_OK && (dmstatus & DMSTATUS_ANYHAVERESET) == 0U) {
        batch->generation = g_rd_debug.info.transport_generation;
        batch->discovery_epoch = s_debug_discovery_epoch;
        batch->read_snapshot = true;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_end_register_reads(const riscv_debug_register_batch_t *batch)
{
    if (!batch->read_snapshot) {
        return PROBER_STATUS_OK;
    }
    if (!register_snapshot_context_matches(batch)) {
        return PROBER_STATUS_INVALID_STATE;
    }
    uint32_t dmstatus;
    probex_status_t status = read_register_batch_hart_status(&dmstatus);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (!register_snapshot_context_matches(batch) || (dmstatus & DMSTATUS_ANYHAVERESET) != 0U) {
        return PROBER_STATUS_INVALID_STATE;
    }
    return rd_validate_selected_hart(dmstatus, true);
}

#ifdef PROBEX_RV32_REGISTER_PIPELINE
/* A snapshot needs both DMCONTROL and DMSTATUS even if the last
 * register failed. Keep the generation and reset checks on both links. */
static probex_status_t validate_snapshot_tail(const riscv_debug_register_batch_t *batch,
                                              uint32_t control, uint32_t status)
{
    if (!register_snapshot_context_matches(batch) || !(control & DMCONTROL_DMACTIVE)) {
        return PROBER_STATUS_INVALID_STATE;
    }
    g_rd_debug.info.dmstatus = status;
    if (status & DMSTATUS_ANYHAVERESET) {
        g_rd_debug.selected_hart_xlen = 0U;
        return PROBER_STATUS_INVALID_STATE;
    }
    return rd_validate_selected_hart(status, true);
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
/* ABSTRACTAUTO is clear. Once a command has completed, issue its DATA0
 * read immediately before the next COMMAND. The following poll and drain
 * are in the same DMA transfer. No command follows an unchecked status. */
PROBER_DEBUG_RAMFUNC
static probex_status_t read_cjtag_gprs(const riscv_debug_register_batch_t *batch, const uint16_t *regs, unsigned count,
                                      uint32_t *values, probex_status_t *errors)
{
    uint64_t pending = 0U;
    unsigned polls = rd_cjtag_register_polls();
    for (unsigned i = 0U; i < count; ++i) {
        if (!register_snapshot_context_matches(batch) || !register_frame_bound()) {
            return PROBER_STATUS_INVALID_STATE;
        }
        const uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | regs[i];
        const probex_status_t status = rd_cjtag_access_register(command, pending, pending ? &values[i - 1U] : NULL,
                                                             &polls, &errors[i]);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        pending = errors[i] == PROBER_STATUS_OK ? DMI_FIXED_READ(DMI_DM_DATA0) : 0U;
    }
    /* Carry the last DATA0 reply in DMCONTROL. The final snapshot
     * still checks generation, reset, DM activity and halt state. */
    if (!pending) {
        return riscv_debug_end_register_reads(batch);
    }
    if (!register_snapshot_context_matches(batch) || !register_frame_bound()) {
        return PROBER_STATUS_INVALID_STATE;
    }
    const uint64_t tx[] = {pending, DMI_FIXED_READ(DMI_DM_DMCONTROL), DMI_FIXED_READ(DMI_DM_DMSTATUS), 0U};
    uint64_t rx[4];
    const probex_status_t status = dtm_cjtag_control(tx, rx, 4U);
    if (status != PROBER_STATUS_OK) {
        return rd_note_pipeline_status(status);
    }
    if ((rx[1] >> 34U) != DMI_DM_DATA0) {
        return PROBER_STATUS_IO_FAULT;
    }
    values[count - 1U] = (uint32_t)(rx[1] >> 2U);
    return validate_snapshot_tail(batch, (uint32_t)(rx[2] >> 2U), (uint32_t)(rx[3] >> 2U));
}
#endif

/* Read all four admission registers with a single drain. The first
 * COMMAND is issued only after the entire group has been checked. */
static probex_status_t read_snapshot_state(uint32_t *control, uint32_t *status,
                                           uint32_t *autoexec, uint32_t *abstractcs)
{
    riscv_dtm_dmi_pipeline_t pipe = {0};
    riscv_dtm_dmi_result_t result;
    probex_status_t rc = rd_pipeline_begin(&pipe);
    if (rc == PROBER_STATUS_OK) rc = rd_pipeline_read(&pipe, DMI_DM_DMCONTROL, NULL);
    if (rc == PROBER_STATUS_OK) rc = rd_pipeline_read(&pipe, DMI_DM_DMSTATUS, &result);
    if (rc == PROBER_STATUS_OK) {
        *control = result.data;
        rc = rd_pipeline_read(&pipe, DMI_DM_ABSTRACTAUTO, &result);
    }
    if (rc == PROBER_STATUS_OK) {
        *status = result.data;
        rc = rd_pipeline_read(&pipe, DMI_DM_ABSTRACTCS, &result);
    }
    if (rc == PROBER_STATUS_OK) {
        *autoexec = result.data;
        rc = rd_pipeline_finish(&pipe, &result);
    }
    if (rc == PROBER_STATUS_OK) {
        *abstractcs = result.data;
    } else {
        riscv_dtm_dmi_pipeline_abort(&pipe);
    }
    return rc;
}

/* Access Register postincrement is ignored on this DTM. Keep explicit
 * COMMANDs. DATA0 is read-only with ABSTRACTAUTO clear, so it can carry
 * the preceding ABSTRACTCS response. No COMMAND follows an unchecked poll. */
PROBER_DEBUG_RAMFUNC
static probex_status_t read_gpr_pipeline(riscv_debug_register_batch_t *batch, const uint16_t *regs, unsigned count,
                                         uint32_t *values, probex_status_t *errors)
{
    riscv_dtm_dmi_pipeline_t pipeline = {0};
    riscv_dtm_dmi_result_t result;
    probex_status_t status = rd_pipeline_begin(&pipeline);
    for (unsigned i = 0U; i < count && status == PROBER_STATUS_OK; ++i) {
        if (!register_snapshot_context_matches(batch)) {
            status = PROBER_STATUS_INVALID_STATE;
            break;
        }
        const uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | regs[i];
        const uint32_t start = register_poll_start();
        status = rd_pipeline_write(&pipeline, DMI_DM_COMMAND, command, &result);
        if (status != PROBER_STATUS_OK) {
            break;
        }
        if (i != 0U) {
            values[i - 1U] = result.data;
        }
        const unsigned delay = regs[i] >= 0x1000U ? GPR_POLL_HALF_US : REGISTER_POLL_HALF_US;
        status = submit_register_poll(&pipeline, start, delay);
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_read(&pipeline, DMI_DM_DATA0, &result);
        }
        if (status != PROBER_STATUS_OK) {
            break;
        }
        uint32_t abstractcs = result.data;
        if ((abstractcs & (ABSTRACTCS_BUSY | ABSTRACTCS_CMDERR_MASK)) == 0U) {
            errors[i] = abstract_command_result(abstractcs);
            continue;
        }

        /* Discard the speculative word. A busy DATA0 access can itself
         * latch CMDERR. Check the final status before reading again and
         * never issue the same COMMAND twice. Preserve per-item errors. */
        status = rd_pipeline_finish(&pipeline, &result);
        if (status == PROBER_STATUS_OK && (abstractcs & ABSTRACTCS_BUSY) != 0U) {
            status = rd_wait_abstract_idle(&abstractcs);
        }
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        errors[i] = abstract_command_result(abstractcs);
        if (errors[i] == PROBER_STATUS_OK) {
            status = rd_dmi_read(DMI_DM_DATA0, &values[i]);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
        }
        for (++i; i < count; ++i) {
            uint64_t value = 0U;
            errors[i] = riscv_debug_read_register_batch_item(batch, regs[i], 4U, &value, UINT32_MAX);
            values[i] = (uint32_t)value;
        }
        return riscv_debug_end_register_reads(batch);
    }
    /* Collect the last DATA0 in the first of the two hart checks. */
    if (status == PROBER_STATUS_OK) status = rd_pipeline_read(&pipeline, DMI_DM_DMCONTROL, &result);
    if (status == PROBER_STATUS_OK) {
        values[count - 1U] = result.data;
        status = rd_pipeline_read(&pipeline, DMI_DM_DMSTATUS, &result);
    }
    if (status == PROBER_STATUS_OK) {
        const uint32_t control = result.data;
        status = rd_pipeline_finish(&pipeline, &result);
        if (status == PROBER_STATUS_OK) return validate_snapshot_tail(batch, control, result.data);
    }
    riscv_dtm_dmi_pipeline_abort(&pipeline);
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_try_gpr_reads(const uint16_t *regs, unsigned count, uint32_t *values,
                                         probex_status_t *errors, bool *handled)
{
    *handled = false;
    if (count < 2U || count > RISCV_DEBUG_SNAPSHOT_REGS) return PROBER_STATUS_OK;
    for (unsigned i = 0; i < count; ++i) {
        if ((regs[i] < 0x1000U || regs[i] > 0x101fU) && regs[i] != CSR_DPC && regs[i] != 0x300U)
            return PROBER_STATUS_OK;
    }
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (rd_wch_x315()) {
        if (count < 4U || count > 32U || regs[0] < 0x1000U) return PROBER_STATUS_OK;
        for (unsigned i = 1; i < count; ++i)
            if (regs[i] != regs[0] + i) return PROBER_STATUS_OK;
        riscv_debug_register_batch_t snapshot = {0};
        riscv_hart_status_t hart;
        probex_status_t rc = rd_observe_register_hart(&snapshot, &hart);
        /* Preserve the caller's halt/resume policy for a running hart. */
        if (rc != PROBER_STATUS_OK || !snapshot.read_snapshot) return rc;
        uint32_t cs, mask = UINT32_MAX;
        rc = rd_wch_autoexec(&cs, &mask);
        if (rc == PROBER_STATUS_UNAVAILABLE) return PROBER_STATUS_OK;
        if (rc != PROBER_STATUS_OK) return rc;
        if (cs & (ABSTRACTCS_BUSY | ABSTRACTCS_CMDERR_MASK)) {
            /* The conditional window suppressed the mask read. */
            rc = rd_clear_abstract_error();
            if (rc == PROBER_STATUS_OK) rc = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &mask);
            if (rc != PROBER_STATUS_OK) return rc;
        }
        if (mask || !g_rd_debug.info.datacount || !register_snapshot_context_matches(&snapshot))
            return PROBER_STATUS_INVALID_STATE;
        *handled = true;
        rc = rd_wch_registers(regs, values, count, false, errors);
        return rc == PROBER_STATUS_OK ? riscv_debug_end_register_reads(&snapshot) : rc;
    }
#endif
    if (g_dtm.info.idcode != 0x1000563dU || g_dtm.info.dtmcs != 0x7071U || !begin_primitive_scope()) {
        return PROBER_STATUS_OK;
    }
    probex_status_t status = PROBER_STATUS_OK;
    riscv_debug_register_batch_t batch = {0};
    uint32_t control, dmstatus, autoexec, abstractcs;
    if (!register_frame_bound()) {
        goto done;
    }
#ifdef PROBEX_CJTAG_FRAME_SCAN
    /* All four admission checks are read-only. No DATA register is
     * touched until the selected hart and ABSTRACTAUTO are validated. */
    const bool grouped = cjtag_register_eligible();
    if (grouped) {
        const uint64_t tx[] = {DMI_FIXED_READ(DMI_DM_DMCONTROL), DMI_FIXED_READ(DMI_DM_DMSTATUS),
                               DMI_FIXED_READ(DMI_DM_ABSTRACTAUTO), DMI_FIXED_READ(DMI_DM_ABSTRACTCS), 0U};
        uint64_t rx[5];
        status = rd_note_pipeline_status(dtm_cjtag_control(tx, rx, 5U));
        if (status != PROBER_STATUS_OK) goto done;
        control = (uint32_t)(rx[1] >> 2U);
        dmstatus = (uint32_t)(rx[2] >> 2U);
        autoexec = (uint32_t)(rx[3] >> 2U);
        abstractcs = (uint32_t)(rx[4] >> 2U);
    } else
#endif
    {
        status = read_snapshot_state(&control, &dmstatus, &autoexec, &abstractcs);
        if (status != PROBER_STATUS_OK) goto done;
    }
    if (!(control & DMCONTROL_DMACTIVE) || !register_frame_bound()) goto done;
    g_rd_debug.info.dmstatus = dmstatus;
    if (dmstatus & DMSTATUS_ANYHAVERESET) {
        g_rd_debug.selected_hart_xlen = 0U;
        goto done;
    }
    if (rd_validate_selected_hart(dmstatus, true) != PROBER_STATUS_OK ||
        rd_validate_register_width(4U) != PROBER_STATUS_OK) {
        goto done;
    }
    batch.generation = g_rd_debug.info.transport_generation;
    batch.discovery_epoch = s_debug_discovery_epoch;
    batch.read_snapshot = true;
    if (autoexec != 0U) {
        status = PROBER_STATUS_INVALID_STATE;
        goto done;
    }
    if (!register_frame_bound() || (abstractcs & (ABSTRACTCS_BUSY | ABSTRACTCS_CMDERR_MASK)) != 0U) {
        goto done;
    }
    *handled = true;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (grouped) {
        status = read_cjtag_gprs(&batch, regs, count, values, errors);
        goto done;
    }
#endif
    status = read_gpr_pipeline(&batch, regs, count, values, errors);
done:
    riscv_dtm_packed_scope_end();
    return status;
}
#endif

/* A checked read snapshot reuses the hart state within one synchronous
 * request. Writes and mixed batches retain per-item hart checks. */
/* DATA0 belongs to a command already confirmed idle. Capture its result in
 * the scan that submits the next Access Register command, then retain that
 * command's ABSTRACTCS for the next item. Never replay a submitted command. */
PROBER_DEBUG_RAMFUNC
static probex_status_t pipeline_register_read(riscv_debug_register_batch_t *batch, uint16_t next_regno, uint64_t *value)
{
    const uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | next_regno;
    riscv_dtm_dmi_pipeline_t pipeline = { 0 };
    riscv_dtm_dmi_result_t completed;
    probex_status_t status = rd_pipeline_begin(&pipeline);
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_read(&pipeline, DMI_DM_DATA0, NULL);
    }
    const uint32_t start = register_poll_start();
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_write(&pipeline, DMI_DM_COMMAND, command, &completed);
    }
    const probex_status_t data_status = status;
    if (data_status == PROBER_STATUS_OK) {
        *value = completed.data;
        status = finish_register_command(&pipeline, start, &completed);
    }
    if (status == PROBER_STATUS_OK) {
        batch->next_ready = true;
        batch->next_abstractcs = completed.data;
    } else {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
        batch->pipeline_error = status;
    }
    return data_status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t read_register_snapshot_item(riscv_debug_register_batch_t *batch, uint16_t regno,
                                                  uint8_t width_bytes, uint64_t *value, bool prepared, uint32_t next_regno)
{
    if (batch->pipeline_error != PROBER_STATUS_OK) {
        return batch->pipeline_error;
    }
    if (width_bytes != 4U || debug_transport_is_direct_dmi(debug_transport_get_status().type)) {
        return rd_abstract_read_register_prepared(regno, width_bytes, value, prepared, true);
    }

    probex_status_t status;
    if (batch->next_ready) {
        batch->next_ready = false;
        uint32_t abstractcs = batch->next_abstractcs;
        status = (abstractcs & ABSTRACTCS_BUSY) != 0U ? rd_wait_abstract_idle(&abstractcs) : PROBER_STATUS_OK;
        if (status == PROBER_STATUS_OK) {
            status = abstract_command_result(abstractcs);
        }
    } else {
        const uint32_t command = (2UL << COMMAND_AARSIZE_SHIFT) | COMMAND_TRANSFER | regno;
        status = poll_register_command(command, prepared);
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (next_regno <= UINT16_MAX && riscv_dtm_packed_scope_active()) {
        return pipeline_register_read(batch, (uint16_t)next_regno, value);
    }
    uint32_t data;
    status = rd_dmi_read(DMI_DM_DATA0, &data);
    if (status == PROBER_STATUS_OK) {
        *value = data;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os")))
static probex_status_t register_batch_item(uint16_t regno, uint8_t width_bytes, uint64_t *value, bool write, riscv_debug_register_batch_t *batch, uint32_t next_regno)
{
    uint32_t dmstatus = 0U;
    bool prepared = false;
    probex_status_t status;

    if (value == NULL) {
        if (batch != NULL) {
            batch->prepared = false;
        }
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    const bool snapshot = !write && batch != NULL && batch->read_snapshot;
    if (snapshot) {
        status = register_snapshot_context_matches(batch) ? PROBER_STATUS_OK : PROBER_STATUS_INVALID_STATE;
    } else {
        const bool pair_status = (!write && batch != NULL) || register_frame_bound();
        status = pair_status ? read_register_batch_hart_status(&dmstatus) : rd_read_hart_status(&dmstatus);
        if (status == PROBER_STATUS_OK) {
            status = rd_validate_selected_hart(dmstatus, true);
        }
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_validate_register_width(width_bytes);
    }
    if (status != PROBER_STATUS_OK) {
        if (batch != NULL) {
            batch->prepared = false;
        }
        return status;
    }
    if (batch != NULL) {
        prepared = batch->prepared && batch->generation == g_rd_debug.info.transport_generation && batch->discovery_epoch == s_debug_discovery_epoch &&
                   (dmstatus & DMSTATUS_ANYHAVERESET) == 0U;
        batch->prepared = false;
    }
    if (write && regno == CSR_MISA) {
        g_rd_debug.selected_hart_xlen = 0U;
        g_rd_wch_data1_program_words = 0U;
    }
    if (write) {
        status = rd_abstract_write_register_prepared(regno, width_bytes, *value, false, prepared);
    } else if (snapshot) {
        status = read_register_snapshot_item(batch, regno, width_bytes, value, prepared, next_regno);
    } else {
        status = rd_abstract_read_register_prepared(regno, width_bytes, value, prepared, batch != NULL);
    }
    if ((status == PROBER_STATUS_OK) && (width_bytes == 8U)) {
        /* Transfer width does not establish hart XLEN (RV32+D). */
        g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_ABSTRACT_REG64;
    }
    if (batch != NULL && status == PROBER_STATUS_OK && (dmstatus & DMSTATUS_ANYHAVERESET) == 0U) {
        if (!snapshot) {
            batch->generation = g_rd_debug.info.transport_generation;
            batch->discovery_epoch = s_debug_discovery_epoch;
        }
        batch->prepared = true;
    }
    return status;
}

static inline probex_status_t single_register(uint16_t regno, uint8_t width_bytes, uint64_t *value, bool write)
{
#ifdef PROBEX_RV32_REGISTER_PIPELINE
    const bool bind = value != NULL && begin_primitive_scope();
#endif
    const probex_status_t status = register_batch_item(regno, width_bytes, value, write, NULL, UINT32_MAX);
#ifdef PROBEX_RV32_REGISTER_PIPELINE
    if (bind) {
        riscv_dtm_packed_scope_end();
    }
#endif
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_register(uint16_t regno, uint8_t width_bytes, uint64_t *value)
{
    return single_register(regno, width_bytes, value, false);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_register(uint16_t regno, uint8_t width_bytes, uint64_t value)
{
    return single_register(regno, width_bytes, &value, true);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_register_batch_item(riscv_debug_register_batch_t *batch, uint16_t regno, uint8_t width_bytes, uint64_t *value, uint32_t next_regno)
{
    return register_batch_item(regno, width_bytes, value, false, batch, next_regno);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_register_batch_item(riscv_debug_register_batch_t *batch, uint16_t regno, uint8_t width_bytes, uint64_t value)
{
    return register_batch_item(regno, width_bytes, &value, true, batch, UINT32_MAX);
}

static probex_status_t read_run_control_dcsr(uint8_t *width, uint64_t *dcsr)
{
    probex_status_t status = rd_discover_selected_hart_xlen(width);

    /* A minimal DM may expose only the required debug registers. Use a
     * successful full-width DCSR read for run control without caching XLEN. */
    if (status == PROBER_STATUS_UNAVAILABLE) {
        *width = g_rd_debug.info.datacount >= 2U ? 8U : 4U;
        status = riscv_debug_read_register(CSR_DCSR, *width, dcsr);
        if (status == PROBER_STATUS_UNAVAILABLE && *width == 8U && g_rd_debug.info.last_cmderr == 2U) {
            *width = 4U;
            status = riscv_debug_read_register(CSR_DCSR, *width, dcsr);
        }
        return status;
    }
    return status == PROBER_STATUS_OK ? riscv_debug_read_register(CSR_DCSR, *width, dcsr) : status;
}

probex_status_t riscv_debug_resume(riscv_hart_status_t *hart_status)
{
    if (g_rd_context_restore_failed) {
        return PROBER_STATUS_INVALID_STATE;
    }
    uint32_t dmstatus = 0U;
    uint64_t dcsr;
    uint8_t width;
    probex_status_t status = rd_read_hart_status(&dmstatus);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (g_rd_debug.info.dm_version == DMSTATUS_VERSION_1_0 &&
        (dmstatus & (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) == (DMSTATUS_STICKYUNAVAIL | DMSTATUS_ANYUNAVAIL)) {
        status = rd_wait_abstract_idle(NULL);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        status = rd_dmi_write(DMI_DM_DMCONTROL, g_rd_debug.dmcontrol_base | DMCONTROL_ACKUNAVAIL);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        status = rd_read_hart_status(&dmstatus);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    status = rd_validate_selected_hart(dmstatus, true);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    status = read_run_control_dcsr(&width, &dcsr);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((dcsr & DCSR_STEP) != 0U) {
        status = riscv_debug_write_register(CSR_DCSR, width, dcsr & ~DCSR_STEP);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    status = resume_selected(false, &dmstatus, NULL, NULL);
    g_rd_debug.info.dmstatus = dmstatus;
    rd_fill_hart_status(dmstatus, hart_status);
    return status;
}

static probex_status_t step_with_dcsr(uint8_t width, uint64_t dcsr, bool interrupts_enabled,
                                      riscv_debug_trigger_owner_t *owner, bool *resume_requested,
                                      riscv_hart_status_t *hart_status)
{
    uint32_t dmstatus = 0U;
    const uint64_t step_dcsr = (dcsr & ~DCSR_STEPIE) | DCSR_STEP | (interrupts_enabled ? DCSR_STEPIE : 0U);
    const uint32_t generation = owner != NULL ? owner->generation : g_rd_debug.info.transport_generation;
    const uint32_t hart = owner != NULL ? owner->hart : g_rd_debug.info.selected_hart;
    const uint8_t dm_version = g_rd_debug.info.dm_version;
    const uint32_t reset_event = owner != NULL ? 0U : g_rd_debug.info.dmstatus & DMSTATUS_ANYHAVERESET;
    probex_status_t status;
    if (owner != NULL) {
        status = riscv_debug_check_trigger_owner(owner, NULL);
        if (status != PROBER_STATUS_OK)
            return status;
        status = rd_abstract_write_register_raw(CSR_DCSR, width, step_dcsr, false);
    } else {
        status = riscv_debug_write_register(CSR_DCSR, width, step_dcsr);
    }
    if (status == PROBER_STATUS_UNAVAILABLE && g_rd_debug.info.last_cmderr == 2U) {
        return status;
    }
    if (status == PROBER_STATUS_OK) {
        status = resume_selected(true, &dmstatus, owner, resume_requested);
    }
    /* Read back after stepping. The hart updated cause and privilege on
     * re-entry. Restore only the control bits that this command changed. */
    probex_status_t cleanup_status = owner != NULL && !trigger_owner_current(owner) ?
        PROBER_STATUS_INVALID_STATE : rd_check_halted_hart_owner(generation, hart, dm_version, &dmstatus);
    if (cleanup_status == PROBER_STATUS_OK && (dmstatus & DMSTATUS_ANYHAVERESET) != reset_event) {
        cleanup_status = PROBER_STATUS_INVALID_STATE;
    }
    uint64_t stopped_dcsr;
    if (cleanup_status == PROBER_STATUS_OK) {
        cleanup_status = rd_abstract_read_register_raw(CSR_DCSR, width, &stopped_dcsr);
    }
    if (status == PROBER_STATUS_OK && cleanup_status == PROBER_STATUS_OK && ((stopped_dcsr >> 6U) & 7U) == 3U) {
        /* A halt request can beat single-step before the hart executes. */
        status = PROBER_STATUS_CANCELLED;
    }
    if (cleanup_status == PROBER_STATUS_OK && owner != NULL && !trigger_owner_current(owner))
        cleanup_status = PROBER_STATUS_INVALID_STATE;
    if (cleanup_status == PROBER_STATUS_OK) {
        stopped_dcsr = (stopped_dcsr & ~(DCSR_STEP | DCSR_STEPIE)) | (dcsr & DCSR_STEPIE);
        cleanup_status = rd_abstract_write_register_raw(CSR_DCSR, width, stopped_dcsr, false);
    }
    if (cleanup_status != PROBER_STATUS_OK) {
        g_rd_context_restore_failed = true;
        rd_invalidate_context();
        status = cleanup_status;
    }
    g_rd_debug.info.dmstatus = dmstatus;
    rd_fill_hart_status(dmstatus, hart_status);
    return status;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t riscv_debug_step(bool interrupts_enabled, riscv_hart_status_t *hart_status)
{
    if (g_rd_context_restore_failed)
        return PROBER_STATUS_INVALID_STATE;
    uint64_t dcsr;
    uint8_t width;
#ifdef PROBEX_JTAG_FRAME_DMA
    /* Use one request-local scanner for both DCSR transfers and cleanup.
     * Keep all ownership, halt and abstract command checks in step_with_dcsr. */
    const bool bind = debug_transport_get_status().type == DEBUG_TRANSPORT_JTAG_GPIO &&
                      begin_primitive_scope();
#endif
    probex_status_t status = read_run_control_dcsr(&width, &dcsr);
    if (status == PROBER_STATUS_OK)
        status = step_with_dcsr(width, dcsr, interrupts_enabled, NULL, NULL, hart_status);
#ifdef PROBEX_JTAG_FRAME_DMA
    if (bind)
        riscv_dtm_packed_scope_end();
#endif
    return status;
}

probex_status_t riscv_debug_step_trigger_owner(riscv_debug_trigger_owner_t *owner, uint32_t dcsr,
                                              bool *resume_requested, riscv_hart_status_t *observed)
{
    *resume_requested = false;
    if (g_rd_context_restore_failed || !owner->confirmed || (dcsr & DCSR_STEP) != 0U)
        return PROBER_STATUS_INVALID_STATE;
    return step_with_dcsr(4U, dcsr, false, owner, resume_requested, observed);
}



/* When MISA is zero or inaccessible, distinguish XLEN by executing a
 * width-dependent shift. A successful 64-bit register transfer alone is
 * insufficient: some RV32 DMs accept it and extend the result. */
static probex_status_t probe_hart_xlen_with_program(uint32_t dmstatus, uint8_t *width)
{
    const uint32_t program[] = {
        0x00200293U, /* addi t0, zero, 2 */
        0x01f29293U, /* slli t0, t0, 31 */
        RISCV_INSN_EBREAK,
    };
    uint32_t saved_program[3], saved_data[12], autoexec;
    uint64_t t0, dpc, result = 0U;
    const uint8_t data_count = g_rd_debug.info.datacount;
    const uint8_t available = g_rd_debug.info.progbufsize;
    const uint8_t words = available >= 3U ? 3U : 2U;
    const uint32_t generation = g_rd_debug.info.transport_generation;
    const uint32_t hart = g_rd_debug.info.selected_hart;
    const uint8_t dm_version = g_rd_debug.info.dm_version;
    const uint32_t reset_event = dmstatus & DMSTATUS_ANYHAVERESET;

    if (data_count > 12U || available < 2U || available > 16U ||
        (words == 2U && (dmstatus & (1UL << 22)) == 0U)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    probex_status_t status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &autoexec);
    if (status != PROBER_STATUS_OK || autoexec != 0U) {
        return status == PROBER_STATUS_OK ? PROBER_STATUS_RESOURCE_CONFLICT : status;
    }
    for (uint8_t i = 0U; i < data_count; ++i) {
        status = rd_dmi_read(DMI_DM_DATA0 + i, &saved_data[i]);
        if (status != PROBER_STATUS_OK)
            return status;
    }
    uint32_t readable = 0U;
    for (uint8_t i = 0U; i < available && (i < words || (dm_version == DMSTATUS_VERSION_1_0 && readable == 0U)); ++i) {
        uint32_t word;
        status = rd_dmi_read(DMI_DM_PROGBUF0 + i, &word);
        if (status != PROBER_STATUS_OK)
            return status;
        if (i < words)
            saved_program[i] = word;
        readable |= word;
    }
    if (dm_version == DMSTATUS_VERSION_1_0 && readable == 0U) {
        /* Debug 1.0 may return all zeros for an unreadable Program Buffer. */
        return PROBER_STATUS_UNAVAILABLE;
    }

    status = rd_abstract_read_register_raw(GPR_T0_ABSTRACT_REGNO, 8U, &t0);
    bool narrow_gpr = false;
    if (status == PROBER_STATUS_UNAVAILABLE && g_rd_debug.info.last_cmderr == 2U) {
        /* A conforming abstract GPR implementation supports reads up to
         * DXLEN. Confirm the narrow read without writing a register. */
        status = rd_abstract_read_register_raw(GPR_T0_ABSTRACT_REGNO, 4U, &t0);
        narrow_gpr = status == PROBER_STATUS_OK;
    }
    if (status == PROBER_STATUS_OK && !narrow_gpr) {
        status = rd_abstract_read_register_raw(CSR_DPC, 8U, &dpc);
        if (status == PROBER_STATUS_OK)
            status = rd_check_halted_hart_owner(generation, hart, dm_version, &dmstatus);
        if (status == PROBER_STATUS_OK && (dmstatus & DMSTATUS_ANYHAVERESET) != reset_event)
            status = PROBER_STATUS_INVALID_STATE;
    }

    const bool attempted = status == PROBER_STATUS_OK && !narrow_gpr;
    if (attempted) {
        for (uint8_t i = 0U; i < words && status == PROBER_STATUS_OK; ++i)
            status = rd_dmi_write(DMI_DM_PROGBUF0 + i, program[i]);
        if (status == PROBER_STATUS_OK)
            status = execute_abstract_command(COMMAND_POSTEXEC);
        if (status == PROBER_STATUS_OK)
            status = rd_abstract_read_register_raw(GPR_T0_ABSTRACT_REGNO, 8U, &result);
    }

    probex_status_t cleanup = rd_check_halted_hart_owner(generation, hart, dm_version, &dmstatus);
    if (cleanup == PROBER_STATUS_OK && (dmstatus & DMSTATUS_ANYHAVERESET) != reset_event)
        cleanup = PROBER_STATUS_INVALID_STATE;
    if (attempted && cleanup == PROBER_STATUS_OK)
        cleanup = rd_abstract_write_register_raw(GPR_T0_ABSTRACT_REGNO, 8U, t0, false);
    if (attempted && cleanup == PROBER_STATUS_OK)
        cleanup = rd_abstract_write_register_raw(CSR_DPC, 8U, dpc, false);
    for (uint8_t i = 0U; attempted && i < words && cleanup == PROBER_STATUS_OK; ++i)
        cleanup = rd_dmi_write(DMI_DM_PROGBUF0 + i, saved_program[i]);
    for (uint8_t i = 0U; i < data_count && cleanup == PROBER_STATUS_OK; ++i)
        cleanup = rd_dmi_write(DMI_DM_DATA0 + i, saved_data[i]);
    if (cleanup != PROBER_STATUS_OK) {
        g_rd_context_restore_failed = true;
        rd_invalidate_context();
        return cleanup;
    }
    if (status != PROBER_STATUS_OK)
        return status;
    if (result == (UINT64_C(1) << 32U)) {
        *width = 8U;
    } else if (result == 0U) {
        *width = 4U;
    } else {
        return PROBER_STATUS_UNAVAILABLE;
    }
    return PROBER_STATUS_OK;
}

static bool misa_probe_can_fallback(probex_status_t status)
{
    return status == PROBER_STATUS_OK ||
           (status == PROBER_STATUS_UNAVAILABLE && g_rd_debug.info.last_cmderr == 2U) ||
           (status == PROBER_STATUS_IO_FAULT && g_rd_debug.info.last_cmderr == 3U);
}

#ifdef PROBEX_LIMIT_DEBUG_ILM
static __attribute__((noinline))
#else
static inline __attribute__((always_inline))
#endif
probex_status_t discover_uncached_hart_xlen(uint32_t dmstatus, uint8_t *xlen_bytes)
{
    uint64_t misa;
    uint8_t width = 0U;
    probex_status_t status;
    if (g_rd_debug.info.datacount == 0U)
        return PROBER_STATUS_UNAVAILABLE;

    /* On a DM with one DATA register the abstract interface can only
     * support RV32. A wider DM needs architectural evidence. */
    if (g_rd_debug.info.datacount == 1U) {
        width = 4U;
    } else {
        /* Try the full CSR first. Some targets reject a narrow MISA read. */
        status = rd_abstract_read_register_raw(CSR_MISA, 8U, &misa);
        if (!misa_probe_can_fallback(status))
            return status;
        if (status == PROBER_STATUS_OK && (misa >> 62U) == 2U) {
            width = 8U;
        } else {
            status = rd_abstract_read_register_raw(CSR_MISA, 4U, &misa);
            if (!misa_probe_can_fallback(status))
                return status;
            if (status == PROBER_STATUS_OK && ((uint32_t)misa >> 30U) == 1U) {
                width = 4U;
            } else {
                status = probe_hart_xlen_with_program(dmstatus, &width);
                if (status != PROBER_STATUS_OK)
                    return status;
            }
        }
    }

    g_rd_debug.selected_hart_xlen = width;
    *xlen_bytes = width;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t rd_discover_selected_hart_xlen(uint8_t *xlen_bytes)
{
    uint32_t dmstatus;
    probex_status_t status = rd_read_hart_status(&dmstatus);
    if (status != PROBER_STATUS_OK)
        return status;
    status = rd_validate_selected_hart(dmstatus, true);
    if (status != PROBER_STATUS_OK)
        return status;
    if (g_rd_debug.selected_hart_xlen == 0U)
        return discover_uncached_hart_xlen(dmstatus, xlen_bytes);
    *xlen_bytes = g_rd_debug.selected_hart_xlen;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_get_hart_xlen(uint8_t *width_bytes)
{
    return rd_discover_selected_hart_xlen(width_bytes);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t abstract_argument_write(uint8_t argument, uint8_t xlen_bytes, uint64_t value)
{
    uint8_t base = (uint8_t)(argument * (xlen_bytes / 4U));
    probex_status_t status = rd_dmi_write(DMI_DM_DATA0 + base, (uint32_t)value);

    if ((status == PROBER_STATUS_OK) && (xlen_bytes == 8U)) {
        status = rd_dmi_write(DMI_DM_DATA0 + base + 1U, (uint32_t)(value >> 32));
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t abstract_argument_read(uint8_t argument, uint8_t xlen_bytes, uint64_t *value)
{
    uint8_t base = (uint8_t)(argument * (xlen_bytes / 4U));
    uint32_t low;
    uint32_t high = 0U;
    probex_status_t status = rd_dmi_read(DMI_DM_DATA0 + base, &low);

    if ((status == PROBER_STATUS_OK) && (xlen_bytes == 8U)) {
        status = rd_dmi_read(DMI_DM_DATA0 + base + 1U, &high);
    }
    if (status == PROBER_STATUS_OK) {
        *value = (uint64_t)low | ((uint64_t)high << 32);
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t abstract_memory_transfer_scalar(uint64_t address, uint8_t access_size, uint8_t *read_data, const uint8_t *write_data, size_t length)
{
    size_t offset;
    uint64_t value;
    uint32_t command;
    uint8_t xlen_bytes;
    probex_status_t status = rd_discover_selected_hart_xlen(&xlen_bytes);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((access_size > xlen_bytes) || ((xlen_bytes == 4U) && ((address + length - 1U) > UINT32_MAX)) ||
        (g_rd_debug.info.datacount < (uint8_t)(2U * (xlen_bytes / 4U)))) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    command = COMMAND_TYPE_ACCESS_MEMORY | ((uint32_t)rd_sbaccess_encoding(access_size) << COMMAND_AAMSIZE_SHIFT) | ((write_data != NULL) ? COMMAND_WRITE : 0U);
    for (offset = 0U; offset < length; offset += access_size) {
        status = rd_clear_abstract_error();
        if (status != PROBER_STATUS_OK) {
            if ((status == PROBER_STATUS_UNAVAILABLE) && (offset != 0U)) {
                return PROBER_STATUS_IO_FAULT;
            }
            return status;
        }
        if (write_data != NULL) {
            status = abstract_argument_write(0U, xlen_bytes, rd_load_le_value(&write_data[offset], access_size));
            if (status != PROBER_STATUS_OK) {
                if ((status == PROBER_STATUS_UNAVAILABLE) && (offset != 0U)) {
                    return PROBER_STATUS_IO_FAULT;
                }
                return status;
            }
        }
        status = abstract_argument_write(1U, xlen_bytes, address + offset);
        if (status != PROBER_STATUS_OK) {
            if ((status == PROBER_STATUS_UNAVAILABLE) && (offset != 0U)) {
                return PROBER_STATUS_IO_FAULT;
            }
            return status;
        }
        status = execute_prepared_abstract_command(command);
        if (status != PROBER_STATUS_OK) {
            /* A confirmed unsupported first command can fall back. A
             * transport failure or a partial write cannot be replayed. */
            if ((status == PROBER_STATUS_UNAVAILABLE) &&
                ((offset != 0U) || (write_data != NULL && g_rd_debug.info.last_cmderr != 2U))) {
                return PROBER_STATUS_IO_FAULT;
            }
            return status;
        }
        if (read_data != NULL) {
            status = abstract_argument_read(0U, xlen_bytes, &value);
            if (status != PROBER_STATUS_OK) {
                if ((status == PROBER_STATUS_UNAVAILABLE) && (offset != 0U)) {
                    return PROBER_STATUS_IO_FAULT;
                }
                return status;
            }
            rd_store_le_value(&read_data[offset], access_size, value);
        }
    }
    g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_ABSTRACT;
    return PROBER_STATUS_OK;
}

/* Clear autoexec only after the outstanding abstract command has completed.
 * A failed cleanup invalidates the cached DM context: its command/autoexec
 * state must not be trusted by a later operation. */
PROBER_DEBUG_RAMFUNC
static probex_status_t abstract_memory_stop_autoexec(probex_status_t status)
{
    uint32_t abstractcs;
    uint32_t autoexec;
    probex_status_t cleanup = rd_wait_abstract_idle(&abstractcs);

    if (cleanup == PROBER_STATUS_OK) {
        cleanup = rd_dmi_write(DMI_DM_ABSTRACTAUTO, 0U);
    }
    if (cleanup == PROBER_STATUS_OK) {
        cleanup = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &autoexec);
        if ((cleanup == PROBER_STATUS_OK) && (autoexec != 0U)) {
            cleanup = PROBER_STATUS_IO_FAULT;
        }
    }
    if (cleanup == PROBER_STATUS_OK && (abstractcs & ABSTRACTCS_CMDERR_MASK) != 0U) {
        g_rd_debug.info.last_cmderr = (uint8_t)((abstractcs & ABSTRACTCS_CMDERR_MASK) >> 8);
        if (status == PROBER_STATUS_OK) {
            status = rd_map_cmderr(g_rd_debug.info.last_cmderr);
        }
        cleanup = rd_dmi_write(DMI_DM_ABSTRACTCS, ABSTRACTCS_CMDERR_MASK);
        if (cleanup == PROBER_STATUS_OK) {
            cleanup = rd_wait_abstract_idle(&abstractcs);
            if ((cleanup == PROBER_STATUS_OK) && ((abstractcs & ABSTRACTCS_CMDERR_MASK) != 0U)) {
                cleanup = PROBER_STATUS_IO_FAULT;
            }
        }
    }
    if (cleanup != PROBER_STATUS_OK) {
        rd_invalidate_context();
        return cleanup;
    }
    return status;
}

probex_status_t rd_probe_autoexec(uint32_t mask, bool *available)
{
    const bool cache_data0 = mask == ABSTRACTAUTO_AUTOEXECDATA0 &&
        debug_transport_is_direct_dmi(debug_transport_get_status().type);
    if (cache_data0 && s_direct_data0_autoexec_verified) {
        *available = true;
        return PROBER_STATUS_OK;
    }
    uint32_t autoexec;
    probex_status_t status = rd_dmi_write(DMI_DM_ABSTRACTAUTO, mask);
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &autoexec);
    }
    status = abstract_memory_stop_autoexec(status);
    *available = status == PROBER_STATUS_OK && (autoexec & mask) == mask;
    if (cache_data0)
        s_direct_data0_autoexec_verified = *available;
    return status;
}

probex_status_t rd_enable_autoexec(uint32_t mask, bool direct)
{
    uint32_t autoexec;
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (direct && (mask == ABSTRACTAUTO_AUTOEXECDATA0 || !mask) && rd_wch_x315()) {
        autoexec = mask;
        probex_status_t batch = rd_wch_autoexec(NULL, &autoexec);
        if (batch != PROBER_STATUS_UNAVAILABLE) {
            if (batch == PROBER_STATUS_OK && autoexec != mask) batch = PROBER_STATUS_IO_FAULT;
            if (batch != PROBER_STATUS_OK) s_direct_data0_autoexec_verified = false;
            return batch;
        }
    }
#endif
    probex_status_t status = rd_dmi_write(DMI_DM_ABSTRACTAUTO, mask);
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_read(DMI_DM_ABSTRACTAUTO, &autoexec);
        if (status == PROBER_STATUS_OK) {
            /* Generic DTM targets only need to confirm the requested bit.
             * WCH streams require every other autoexec bit to be clear. */
            const uint32_t check = direct ? UINT32_MAX : mask;
            if ((autoexec & check) != mask)
                status = PROBER_STATUS_IO_FAULT;
        }
    }
    if (direct && status != PROBER_STATUS_OK)
        s_direct_data0_autoexec_verified = false;
    return status;
}

#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
/* Only after the last DATA0 trigger returned a clean ABSTRACTCS.
 * Verify disarm even on the fast path. If it fails, quiesce before
 * returning the original failure, without replaying a DATA0 access. */
probex_status_t rd_wch_stop_data0(void)
{
    probex_status_t status = rd_enable_autoexec(0U, true);
    return status == PROBER_STATUS_OK ? status : abstract_memory_stop_autoexec(status);
}
#endif

/* The stream paths verify AUTOEXECDATA0 separately. Limit unpolled SDI
 * batches to SRAM and an SDI timing profile that supports batching. */
bool rd_allow_direct_data0_batch(uint64_t address, size_t words)
{
    return words > 1U && direct_dmi_sram_range(address, words) &&
        debug_transport_get_status().type == DEBUG_TRANSPORT_WCH_SDI &&
        wch_sdi_can_batch_data0();
}

/* Direct DMI returns the response to the current request. It can reuse the
 * same DATA0 autoexec sequence without a JTAG scan or response pipeline. */
PROBER_DEBUG_RAMFUNC
probex_status_t rd_direct_data0_stream(uint8_t *read_data, const uint8_t *write_data, size_t words, bool batch)
{
    if (debug_transport_is_direct_dmi(debug_transport_get_status().type)) {
        uint32_t abstractcs = g_rd_debug.info.abstractcs;
        const probex_status_t status = riscv_dtm_direct_data0_stream(read_data, write_data, words, batch,
            ABSTRACTCS_BUSY, ABSTRACTCS_CMDERR_MASK, ABSTRACT_POLL_LIMIT, &abstractcs);
        if (status == PROBER_STATUS_OK) {
            g_rd_debug.info.abstractcs = abstractcs;
            g_rd_debug.info.last_cmderr = (uint8_t)((abstractcs & ABSTRACTCS_CMDERR_MASK) >> 8);
            const probex_status_t command_status = rd_map_cmderr(g_rd_debug.info.last_cmderr);
            /* Only a busy response on side-effect-free reads is retryable. */
            if (batch && command_status != PROBER_STATUS_OK && (write_data != NULL || command_status != PROBER_STATUS_BUSY))
                return PROBER_STATUS_IO_FAULT;
            return command_status;
        }
        if (status == PROBER_STATUS_TIMEOUT || status == PROBER_STATUS_NOT_CONFIGURED ||
            status == PROBER_STATUS_VERSION_MISMATCH)
            rd_invalidate_context();
        return status;
    }
    (void)batch;
    for (size_t word = 0U; word < words; ++word) {
        uint32_t value;
        probex_status_t status = read_data != NULL
            ? rd_dmi_read(DMI_DM_DATA0, &value)
            : rd_dmi_write(DMI_DM_DATA0, (uint32_t)rd_load_le_value(write_data + word * 4U, 4U));
        if (status == PROBER_STATUS_OK) {
            status = rd_wait_abstract_idle(NULL);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_map_cmderr(g_rd_debug.info.last_cmderr);
        }
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (read_data != NULL) {
            rd_store_le_value(read_data + word * 4U, 4U, value);
        }
    }
    return PROBER_STATUS_OK;
}

/* Try the RV32 word stream without repeating an already performed access.
 * `completed` is nonzero only when the caller may continue with the scalar
 * path at the next element; any failure after the first command is terminal. */
PROBER_DEBUG_RAMFUNC

static probex_status_t abstract_memory_stream_data0(uint8_t *read_data, const uint8_t *write_data, size_t words)
{
    if (read_data != NULL)
        return riscv_dtm_dmi_stream_read32_polled(DMI_DM_DATA0, read_data, words, DMI_DM_ABSTRACTCS, ABSTRACTCS_BUSY,
                                                  ABSTRACTCS_CMDERR_MASK, ABSTRACT_POLL_LIMIT, NULL, NULL);
    return riscv_dtm_dmi_stream_write32_polled(DMI_DM_DATA0, write_data, words, DMI_DM_ABSTRACTCS, ABSTRACTCS_BUSY,
                                               ABSTRACTCS_CMDERR_MASK, ABSTRACT_POLL_LIMIT, NULL);
}

static probex_status_t abstract_memory_try_stream(uint64_t address, uint8_t *read_data, const uint8_t *write_data, size_t length,
                                                 bool batch, size_t *completed)
{
    riscv_dtm_info_t dtm;
    uint32_t next_address;
    uint32_t value;
    bool autoexec_available;
    uint32_t command = COMMAND_TYPE_ACCESS_MEMORY | (2UL << COMMAND_AAMSIZE_SHIFT) | COMMAND_AAMPOSTINCREMENT | ((write_data != NULL) ? COMMAND_WRITE : 0U);
    probex_status_t status;

    *completed = 0U;
    status = riscv_dtm_get_info(&dtm);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    const bool direct = debug_transport_is_direct_dmi(debug_transport_get_status().type);
    const uint8_t postinc = direct && direct_dmi_sram_range(address, length / 4U)
        ? (write_data != NULL ? 2U : 1U) : 0U;
    if (!direct && ((dtm.version != 1U) || (dtm.abits != 7U))) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    status = rd_clear_abstract_error();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* WARL probe touches no DATA register and therefore performs no memory
     * operation. Always disable and verify autoexec before continuing. */
    status = rd_probe_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, &autoexec_available);
    if (status != PROBER_STATUS_OK) {
        /* An unavailable transport after attempting to change ABSTRACTAUTO
         * cannot safely fall back to DATA-register operations. */
        if (status == PROBER_STATUS_UNAVAILABLE || status == PROBER_STATUS_INVALID_STATE) {
            return PROBER_STATUS_IO_FAULT;
        }
        return status;
    }
    if (!autoexec_available) {
        return PROBER_STATUS_UNAVAILABLE;
    }
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (postinc && rd_wch_x315()) {
        status = wch_memory_command((uint32_t)address, write_data, command, NULL);
    } else
#endif
    {
        if (write_data != NULL) {
            status = abstract_argument_write(0U, 4U, rd_load_le_value(write_data, 4U));
            if (status != PROBER_STATUS_OK) {
                return status;
            }
        }
        status = abstract_argument_write(1U, 4U, address);
        if (status == PROBER_STATUS_OK) {
            status = execute_prepared_abstract_command(command);
        }
    }
    if (status != PROBER_STATUS_OK) {
        s_direct_aam_postinc_verified &= (uint8_t)~postinc;
        /* A target reporting command-not-supported did not execute it. Other
         * write failures may have committed and must never be replayed. */
        if ((status == PROBER_STATUS_UNAVAILABLE) && (g_rd_debug.info.last_cmderr == 2U)) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        return (status == PROBER_STATUS_UNAVAILABLE || status == PROBER_STATUS_INVALID_STATE) ? PROBER_STATUS_IO_FAULT : status;
    }
    *completed = 4U;
    if ((s_direct_aam_postinc_verified & postinc) == 0U) {
        status = rd_dmi_read(DMI_DM_DATA0 + 1U, &next_address);
        if (status != PROBER_STATUS_OK) {
            return (status == PROBER_STATUS_UNAVAILABLE || status == PROBER_STATUS_INVALID_STATE) ? PROBER_STATUS_IO_FAULT : status;
        }
        if (next_address != (uint32_t)(address + 4U)) {
            /* An implementation without post-increment may have completed
             * the first access. Continue at the next address without replay. */
            if (next_address != (uint32_t)address) {
                return PROBER_STATUS_IO_FAULT;
            }
            if (read_data != NULL) {
                status = rd_dmi_read(DMI_DM_DATA0, &value);
                if (status != PROBER_STATUS_OK) {
                    return (status == PROBER_STATUS_UNAVAILABLE || status == PROBER_STATUS_INVALID_STATE) ? PROBER_STATUS_IO_FAULT : status;
                }
                rd_store_le_value(read_data, 4U, value);
            }
            return PROBER_STATUS_UNAVAILABLE;
        }
    }

    status = rd_enable_autoexec(ABSTRACTAUTO_AUTOEXECDATA0, direct);
    if (status == PROBER_STATUS_OK) {
        if (direct) {
            status = rd_direct_data0_stream(read_data, write_data != NULL ? write_data + 4U : NULL, length / 4U - 1U, batch);
        } else {
            status = abstract_memory_stream_data0(read_data, write_data != NULL ? write_data + 4U : NULL, length / 4U - 1U);
        }
    }
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    if (status == PROBER_STATUS_OK && postinc && rd_wch_x315())
        status = rd_wch_stop_data0();
    else
#endif
        status = abstract_memory_stop_autoexec(status);
    if (status != PROBER_STATUS_OK) {
        s_direct_aam_postinc_verified &= (uint8_t)~postinc;
        return (status == PROBER_STATUS_UNAVAILABLE || status == PROBER_STATUS_INVALID_STATE) ? PROBER_STATUS_IO_FAULT : status;
    }
    if (read_data != NULL) {
        status = rd_dmi_read(DMI_DM_DATA0, &value);
        if (status != PROBER_STATUS_OK) {
            return (status == PROBER_STATUS_UNAVAILABLE || status == PROBER_STATUS_INVALID_STATE) ? PROBER_STATUS_IO_FAULT : status;
        }
        rd_store_le_value(&read_data[length - 4U], 4U, value);
    }
    *completed = length;
    s_direct_aam_postinc_verified |= postinc;
    g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_ABSTRACT;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_COLD_RAMFUNC
probex_status_t rd_abstract_memory_transfer(uint64_t address, uint8_t access_size, uint8_t *read_data, const uint8_t *write_data, size_t length)
{
    uint8_t xlen_bytes;
    size_t completed = 0U;
    probex_status_t status;
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
    /* Validation already refreshed DMCONTROL. Sample DMSTATUS here,
     * retaining the full XLEN discovery if a reset invalidated it. */
    if (access_size == 4U && !(address & 3U) && g_rd_debug.selected_hart_xlen == 4U && g_rd_debug.info.datacount >= 2U &&
        rd_wch_x315() && length <= direct_dmi_sram_remaining(address)) {
        uint32_t dmstatus;
        status = rd_read_hart_status_after_refresh(&dmstatus);
        if (status == PROBER_STATUS_OK) status = rd_validate_selected_hart(dmstatus, true);
        if (status != PROBER_STATUS_OK) return status;
        if (g_rd_debug.selected_hart_xlen == 4U && length == 4U) {
            uint32_t value;
            status = rd_clear_abstract_error();
            if (status != PROBER_STATUS_OK) return status;
            const uint32_t command = COMMAND_TYPE_ACCESS_MEMORY | (2UL << COMMAND_AAMSIZE_SHIFT)
                                     | (write_data ? COMMAND_WRITE : 0U);
            status = wch_memory_command((uint32_t)address, write_data, command, read_data ? &value : NULL);
            if (status == PROBER_STATUS_OK) {
                if (read_data) probex_store_le32(read_data, value);
                g_rd_debug.info.capabilities |= RISCV_DEBUG_CAP_MEMORY_ABSTRACT;
            } else if (write_data && status == PROBER_STATUS_UNAVAILABLE && g_rd_debug.info.last_cmderr != 2U) {
                return PROBER_STATUS_IO_FAULT;
            }
            return status;
        }
        xlen_bytes = g_rd_debug.selected_hart_xlen;
        if (!xlen_bytes) status = rd_discover_selected_hart_xlen(&xlen_bytes);
    } else
#endif
    {
        status = rd_discover_selected_hart_xlen(&xlen_bytes);
    }

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((xlen_bytes == 4U) && (access_size == 4U) && (length >= 8U) && (address + length - 1U <= UINT32_MAX) && (g_rd_debug.info.datacount >= 2U)) {
        const bool batch = rd_allow_direct_data0_batch(address, length / 4U);
        status = abstract_memory_try_stream(address, read_data, write_data, length, batch, &completed);
        if (status == PROBER_STATUS_BUSY && batch && read_data != NULL)
            status = abstract_memory_try_stream(address, read_data, NULL, length, false, &completed);
        if (status != PROBER_STATUS_UNAVAILABLE) {
            return status;
        }
    }
    status = abstract_memory_transfer_scalar(address + completed, access_size, read_data != NULL ? read_data + completed : NULL,
                                             write_data != NULL ? write_data + completed : NULL, length - completed);
    /* The scalar tail must not make the generic caller replay a first access
     * that the post-increment probe has already completed. */
    if ((completed != 0U) && ((status == PROBER_STATUS_UNAVAILABLE) || (status == PROBER_STATUS_INVALID_STATE))) {
        return PROBER_STATUS_IO_FAULT;
    }
    return status;
}


PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_memory(uint64_t address, uint8_t access_size, uint8_t *data, size_t length)
{
    probex_status_t abstract_status;
    probex_status_t status = rd_validate_sba_memory_request(address, access_size, data, length);

    rd_set_last_memory_path(false, RISCV_DEBUG_MEMORY_PATH_FALLBACK);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* Avoid entering the SBA image solely to reject an unsupported method. */
    status = (g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) != 0U
                 ? rd_sba_read_memory(address, access_size, data, length, true)
                 : PROBER_STATUS_UNAVAILABLE;
    /* The debug module's system-bus master cannot reach every address the hart
     * can (core-private blocks such as MCHTMR answer SBERROR=bad address), and
     * the DM on these 32-bit cores only advertises 32-bit SBA transfers. Both
     * come back as UNAVAILABLE or INVALID_ARGUMENT and mean "this path cannot
     * serve this read", so the fallback chain must try the abstract command and
     * then the program buffer before giving up. */
    if ((status != PROBER_STATUS_UNAVAILABLE) && (status != PROBER_STATUS_INVALID_ARGUMENT)) {
        return status;
    }
    /* Both WCH wide paths require at least one aligned 64-byte body. */
    if (length >= 64U) {
        bool handled;
        if (access_size < 4U) {
            status = rd_try_wch_sdi_aligned_memory(address, access_size, data, NULL, length, WCH_SDI_MEMORY_ORDINARY, &handled);
            if (handled || status != PROBER_STATUS_OK)
                return status;
        }
        status = rd_try_wch_pair_memory(address, access_size, data, NULL, length, false, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    abstract_status = rd_abstract_memory_transfer(address, access_size, data, NULL, length);
    if ((abstract_status == PROBER_STATUS_OK) || ((abstract_status != PROBER_STATUS_UNAVAILABLE) && (abstract_status != PROBER_STATUS_INVALID_STATE))) {
        return abstract_status;
    }
    status = riscv_debug_read_memory_progbuf(address, access_size, data, length);
    if ((status == PROBER_STATUS_UNAVAILABLE) && (abstract_status == PROBER_STATUS_INVALID_STATE)) {
        return abstract_status;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_memory_abstract(uint64_t address, uint8_t access_size, uint8_t *data, size_t length)
{
    probex_status_t status = rd_validate_memory_request(address, access_size, data, length);
    if (status == PROBER_STATUS_OK) {
        bool handled;
        status = rd_try_wch_sdi_aligned_memory(address, access_size, data, NULL, length, WCH_SDI_MEMORY_ABSTRACT, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    return status == PROBER_STATUS_OK ? rd_abstract_memory_transfer(address, access_size, data, NULL, length) : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_memory_abstract(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length)
{
    probex_status_t status = rd_validate_memory_request(address, access_size, data, length);
    if (status == PROBER_STATUS_OK) {
        bool handled;
        status = rd_try_wch_sdi_aligned_memory(address, access_size, NULL, data, length, WCH_SDI_MEMORY_ABSTRACT, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    return status == PROBER_STATUS_OK ? rd_abstract_memory_transfer(address, access_size, NULL, data, length) : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_memory_sba(uint64_t address, uint8_t access_size, uint8_t *data, size_t length)
{
    probex_status_t status = rd_validate_sba_memory_request(address, access_size, data, length);

    return (status == PROBER_STATUS_OK) ? rd_sba_read_memory(address, access_size, data, length, false) : status;
}


PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_ram_sba32(uint64_t address, uint8_t *data, size_t length)
{
    const probex_status_t status = rd_validate_sba_memory_request(address, 4U, data, length);
    return status == PROBER_STATUS_OK ? rd_sba_read_memory(address, 4U, data, length, true) : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_read_rtt_metadata(uint64_t address, uint8_t *data, size_t length)
{
    const debug_transport_status_t transport = debug_transport_get_status();
    g_rd_rtt_metadata_configuration = !debug_transport_is_direct_dmi(transport.type);
    probex_status_t status = PROBER_STATUS_OK;
    uint32_t dmcontrol = 0U;
    uint32_t sbcs;
    bool packed_state = transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    packed_state |= transport.type == DEBUG_TRANSPORT_CJTAG_GPIO;
#endif
    if (!g_rd_rtt_chain_active && packed_state &&
        g_rd_debug.info.initialized && g_rd_debug.info.transport_generation == transport.generation) {
        /* Read both registers before touching SBA. The same response tracker
         * used for the read tail checks both ACKs and register identities. */
        status = rd_rtt_read_and_check(DMI_DM_DMCONTROL, &dmcontrol, &sbcs, 0U);
    }
    if (status == PROBER_STATUS_OK && (dmcontrol & (DMCONTROL_DMACTIVE | DMCONTROL_NDMRESET)) == DMCONTROL_DMACTIVE) {
        if ((sbcs & SBCS_SBBUSY) == 0U) {
            g_rd_debug.info.sbcs = sbcs;
            g_rd_debug.info.last_sberror = (uint8_t)((sbcs & SBCS_SBERROR_MASK) >> 12U);
            g_rd_rtt_metadata_ready = true;
        }
        status = data ? rd_validate_memory_range(address, 4U, length, RISCV_DEBUG_MAX_MEMORY_TRANSFER) : PROBER_STATUS_INVALID_ARGUMENT;
        if (status == PROBER_STATUS_OK) {
            status = rd_sba_read_memory(address, 4U, data, length, false);
        }
    } else if (status == PROBER_STATUS_OK) {
        status = riscv_debug_read_memory_sba(address, 4U, data, length);
    }
    g_rd_rtt_metadata_ready = false;
    g_rd_rtt_metadata_configuration = false;
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_memory(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length)
{
    probex_status_t abstract_status;
    probex_status_t status = rd_validate_memory_request(address, access_size, data, length);

    rd_set_last_memory_path(true, RISCV_DEBUG_MEMORY_PATH_FALLBACK);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* Avoid entering the SBA image solely to reject an unsupported method. */
    status = (g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) != 0U
                 ? rd_sba_write_memory(address, access_size, data, length)
                 : PROBER_STATUS_UNAVAILABLE;
    if (status != PROBER_STATUS_UNAVAILABLE) {
        return status;
    }
    /* Both WCH wide paths require at least one aligned 64-byte body. */
    if (length >= 64U) {
        bool handled;
        if (access_size < 4U) {
            status = rd_try_wch_sdi_aligned_memory(address, access_size, NULL, data, length, WCH_SDI_MEMORY_ORDINARY, &handled);
            if (handled || status != PROBER_STATUS_OK)
                return status;
        }
        status = rd_try_wch_pair_memory(address, access_size, NULL, data, length, false, &handled);
        if (handled || status != PROBER_STATUS_OK)
            return status;
    }
    abstract_status = rd_abstract_memory_transfer(address, access_size, NULL, data, length);
    if ((abstract_status == PROBER_STATUS_OK) || ((abstract_status != PROBER_STATUS_UNAVAILABLE) && (abstract_status != PROBER_STATUS_INVALID_STATE))) {
        return abstract_status;
    }
    status = riscv_debug_write_memory_progbuf(address, access_size, data, length);
    if ((status == PROBER_STATUS_UNAVAILABLE) && (abstract_status == PROBER_STATUS_INVALID_STATE)) {
        return abstract_status;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_memory_sba(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length)
{
    probex_status_t status = rd_validate_sba_memory_request(address, access_size, data, length);
    return status == PROBER_STATUS_OK ? rd_sba_write_memory(address, access_size, data, length) : status;
}

PROBER_DEBUG_RAMFUNC
bool riscv_debug_rtt_chain_begin(void)
{
    riscv_dtm_info_t dtm;
    if ((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_SBA_AUTOINCREMENT) == 0U ||
        riscv_dtm_get_info(&dtm) != PROBER_STATUS_OK || dtm.abits != 7U ||
        dtm.transport_generation != g_rd_debug.info.transport_generation) {
        return false;
    }
    const uint32_t mask = SBCS_SBBUSY | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK | SBCS_AUTONOMOUS_MASK |
                          (7U << SBCS_SBACCESS_SHIFT);
    g_rd_rtt_chain_active = true;
    g_rd_rtt_chain_status_valid = (g_rd_debug.info.sbcs & mask) == (2U << SBCS_SBACCESS_SHIFT);
    g_rd_rtt_chain_needs_cleanup = false;
    return true;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_rtt_chain_finish(probex_status_t status)
{
    if (g_rd_rtt_chain_needs_cleanup) {
        probex_status_t cleanup = rd_disable_sba_streaming(4U);
        if (cleanup != PROBER_STATUS_OK) {
            status = cleanup;
        }
    }
    g_rd_rtt_chain_active = false;
    g_rd_rtt_chain_status_valid = false;
    g_rd_rtt_chain_needs_cleanup = false;
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_rtt_chain_write(uint64_t address, const uint8_t *data, size_t length)
{
    probex_status_t status = rd_validate_sba_memory_request(address, 4U, data, length);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (!rd_memory_range_fits_sba(address, length)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    size_t committed = 0U;
    g_rd_rtt_chain_needs_cleanup = true;
    status = rd_sba_write_memory_autoincrement_stream32(address, data, length, &committed, false, false);
    if (status == PROBER_STATUS_OK) {
        if (committed != length) {
            return PROBER_STATUS_INTERNAL_FAULT;
        }
        /* The writer has already polled SBA readiness and checked the sticky
         * error bits. The metadata read can change modes from this state. */
        g_rd_rtt_chain_status_valid = true;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_write_rtt_offset(uint64_t address, const uint8_t data[4])
{
    uint32_t sbcs;
    if (rd_validate_sba_memory_request(address, 4U, data, 4U) != PROBER_STATUS_OK) {
        return riscv_debug_write_memory_sba(address, 4U, data, 4U);
    }

    /* A checked metadata read restores neutral 32-bit SBA mode. Confirm
     * that state on the target before reusing it to publish the offset. */
    probex_status_t status = rd_rtt_chain_check_ready(&sbcs);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    const uint32_t mask = SBCS_AUTONOMOUS_MASK | SBCS_SBBUSYERROR | SBCS_SBERROR_MASK | (7U << SBCS_SBACCESS_SHIFT);
    if ((sbcs & mask) != (2U << SBCS_SBACCESS_SHIFT)) {
        return riscv_debug_write_memory_sba(address, 4U, data, 4U);
    }
    const bool address32 = g_rd_debug.info.sbasize == 32U && rd_memory_range_fits_sba(address, 4U);
    if (g_rd_rtt_chain_active && address32) {
        /* Neutral SBA mode makes the address write side-effect free. DMI
         * captures the previous ACK before Update-DR can issue the next
         * request. A fault leaves the publish outcome ambiguous, so never
         * retry the offset write. */
#ifdef PROBEX_CJTAG_FRAME_SCAN
        if (debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
            const uint64_t tx[] = {DMI_FIXED_WRITE(DMI_DM_SBADDRESS0) | (address << 2U),
                                   DMI_FIXED_WRITE(DMI_DM_SBDATA0) | ((uint64_t)probex_load_le32(data) << 2U),
                                   DMI_FIXED_READ(DMI_DM_SBCS), 0U};
            uint64_t rx[4];
            status = dtm_cjtag_control(tx, rx, 4U);
            if (status != PROBER_STATUS_UNAVAILABLE) {
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
                sbcs = (uint32_t)(rx[3] >> 2U);
                if (sbcs & SBCS_SBBUSY) {
                    status = rd_wait_sba_ready(&sbcs);
                    if (status != PROBER_STATUS_OK) {
                        return status;
                    }
                }
                g_rd_debug.info.sbcs = sbcs;
                return rd_map_sba_error(sbcs);
            }
        }
#endif
        riscv_dtm_dmi_pipeline_t pipeline = {0};
        riscv_dtm_dmi_result_t completed;
        status = rd_pipeline_begin(&pipeline);
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_write(&pipeline, DMI_DM_SBADDRESS0, (uint32_t)address, NULL);
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_pipeline_write(&pipeline, DMI_DM_SBDATA0, (uint32_t)rd_load_le_value(data, 4U), NULL);
        }
        if (status == PROBER_STATUS_OK) {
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
        sbcs = completed.data;
        if ((sbcs & SBCS_SBBUSY) == 0U) {
            g_rd_debug.info.sbcs = sbcs;
            return rd_map_sba_error(sbcs);
        }
        status = rd_wait_sba_ready(&sbcs);
    } else {
        status = rd_write_sba_address(address);
        if (status == PROBER_STATUS_OK) {
            status = rd_sba_write_data(4U, rd_load_le_value(data, 4U));
        }
        if (status == PROBER_STATUS_OK) {
            status = rd_wait_sba_ready(&sbcs);
        }
    }
    return (status == PROBER_STATUS_OK) ? rd_map_sba_error(sbcs) : status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t consume_sample_pipeline_result(const riscv_dtm_dmi_result_t *completed, uint8_t access_size, uint8_t *records, uint16_t sample_count,
                                                      uint16_t *completed_samples, uint32_t *high, bool *high_valid)
{
    uint64_t value;
    uint8_t *record;

    if (!completed->valid || (completed->operation != RISCV_DTM_DMI_OPERATION_READ)) {
        return PROBER_STATUS_OK;
    }
    if (completed->address == DMI_DM_SBDATA1) {
        if (access_size != 8U) {
            return PROBER_STATUS_INTERNAL_FAULT;
        }
        *high = completed->data;
        *high_valid = true;
        return PROBER_STATUS_OK;
    }
    if (completed->address != DMI_DM_SBDATA0) {
        return PROBER_STATUS_OK;
    }
    if ((*completed_samples >= sample_count) || ((access_size == 8U) && !*high_valid)) {
        return PROBER_STATUS_INTERNAL_FAULT;
    }

    value = completed->data;
    if (access_size == 8U) {
        value |= (uint64_t)*high << 32U;
        *high_valid = false;
    }
    record = &records[(size_t)*completed_samples * (8U + access_size)];
    probex_store_le64(record, probex_get_mcycle());
    rd_store_le_value(&record[8], access_size, value);
    ++*completed_samples;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t consume_periodic_sample32(const riscv_dtm_dmi_result_t *completed, uint8_t *records, uint16_t sample_count, uint16_t *completed_samples)
{
    uint8_t *record;

    /* The fixed 32-bit periodic path only ever consumes DATA0 reads. Keep
     * the same response validation semantics as the generic sampler while
     * avoiding access-width branches and generic 64-bit value assembly in
     * the per-sample hot path. */
    if (!completed->valid || (completed->operation != RISCV_DTM_DMI_OPERATION_READ) || (completed->address != DMI_DM_SBDATA0)) {
        return PROBER_STATUS_OK;
    }
    if (*completed_samples >= sample_count) {
        return PROBER_STATUS_INTERNAL_FAULT;
    }

    record = &records[(size_t)*completed_samples * 12U];
    probex_store_le64(record, probex_get_mcycle());
    probex_store_le32(&record[8], completed->data);
    ++*completed_samples;
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_debug_sample_memory_sba(uint64_t address, uint8_t access_size, uint8_t *records, uint16_t sample_count)
{
    riscv_dtm_dmi_pipeline_t pipeline;
    riscv_dtm_dmi_result_t completed;
    uint16_t requested;
    uint16_t completed_samples = 0U;
    uint32_t high = 0U;
    uint32_t sbcs;
    bool high_valid = false;
    probex_status_t cleanup_status;
    probex_status_t status;

    memset(&pipeline, 0, sizeof(pipeline));
    status = rd_validate_memory_request_limit(address, access_size, records, access_size, access_size);
    if ((status != PROBER_STATUS_OK) || (sample_count == 0U)) {
        return (status == PROBER_STATUS_OK) ? PROBER_STATUS_INVALID_ARGUMENT : status;
    }
    if (((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) || ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(access_size)) == 0U) ||
        !rd_memory_range_fits_sba(address, access_size)) {
        return PROBER_STATUS_UNAVAILABLE;
    }

    status = rd_configure_sba(access_size, true, false, false);
    if ((status == PROBER_STATUS_OK) && (g_rd_debug.info.sbasize > 32U)) {
        /* The sampled address is fixed, so its upper half only needs to be
         * programmed once. SBADDRESS0 remains the per-sample read trigger. */
        status = rd_dmi_write(DMI_DM_SBADDRESS1, (uint32_t)(address >> 32U));
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_begin(&pipeline);
    }
    for (requested = 0U; (status == PROBER_STATUS_OK) && (requested < sample_count); ++requested) {
        status = rd_pipeline_write(&pipeline, DMI_DM_SBADDRESS0, (uint32_t)address, &completed);
        if (status == PROBER_STATUS_OK) {
            if (access_size == 4U) {
                status = consume_periodic_sample32(&completed, records, sample_count, &completed_samples);
            } else {
                status = consume_sample_pipeline_result(&completed, access_size, records, sample_count, &completed_samples, &high, &high_valid);
            }
        }
        if ((status == PROBER_STATUS_OK) && (access_size == 8U)) {
            status = rd_pipeline_read(&pipeline, DMI_DM_SBDATA1, &completed);
            if (status == PROBER_STATUS_OK) {
                status = consume_sample_pipeline_result(&completed, access_size, records, sample_count, &completed_samples, &high, &high_valid);
            }
        }
        if (status == PROBER_STATUS_OK) {
            /* For 32-bit samples this completion is always the address-write
             * response and cannot produce a sample. Do not clear or inspect a
             * result structure on this hot-path handoff. */
            status = rd_pipeline_read(&pipeline, DMI_DM_SBDATA0, (access_size == 4U) ? NULL : &completed);
        }
        if ((status == PROBER_STATUS_OK) && (access_size != 4U)) {
            status = consume_sample_pipeline_result(&completed, access_size, records, sample_count, &completed_samples, &high, &high_valid);
        }
    }

    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, &completed);
        if (status == PROBER_STATUS_OK) {
            if (access_size == 4U) {
                status = consume_periodic_sample32(&completed, records, sample_count, &completed_samples);
            } else {
                status = consume_sample_pipeline_result(&completed, access_size, records, sample_count, &completed_samples, &high, &high_valid);
            }
        }
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_finish(&pipeline, &completed);
        if (status == PROBER_STATUS_OK && (!completed.valid || (completed.operation != RISCV_DTM_DMI_OPERATION_READ) || (completed.address != DMI_DM_SBCS))) {
            status = PROBER_STATUS_INTERNAL_FAULT;
        }
        if (status == PROBER_STATUS_OK) {
            sbcs = completed.data;
            g_rd_debug.info.sbcs = sbcs;
            if ((sbcs & SBCS_SBBUSY) != 0U) {
                status = rd_wait_sba_ready(&sbcs);
            }
            if (status == PROBER_STATUS_OK) {
                status = rd_map_sba_error(sbcs);
            }
        }
    } else if (pipeline.active) {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
    }
    if ((status == PROBER_STATUS_OK) && ((completed_samples != sample_count) || high_valid)) {
        status = PROBER_STATUS_INTERNAL_FAULT;
    }

    cleanup_status = rd_disable_sba_streaming(access_size);
    if (cleanup_status != PROBER_STATUS_OK) {
        status = cleanup_status;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
uint64_t rd_region_sample_now(void)
{
    return probex_get_mcycle();
}

static __attribute__((always_inline)) inline probex_status_t consume_region_read(
    const riscv_dtm_dmi_result_t *completed, uint8_t **pending_data, uint8_t pending_width)
{
    const bool read_complete = completed->valid && completed->operation == RISCV_DTM_DMI_OPERATION_READ &&
                               completed->address == DMI_DM_SBDATA0;
    if (read_complete != (*pending_data != NULL)) {
        return PROBER_STATUS_INTERNAL_FAULT;
    }
    if (read_complete) {
        rd_store_le_value(*pending_data, pending_width, completed->data);
        *pending_data = NULL;
    }
    return PROBER_STATUS_OK;
}

#ifdef PROBEX_JTAG_FIXED_WORD_CAPTURE
static PROBER_DEBUG_RAMFUNC probex_status_t finish_sba_words(const debug_transport_dmi_stream_t *stream,
                                                             uint32_t generation, bool increment,
                                                             probex_status_t status, uint32_t words[2])
{
    uint64_t tail_response = 0U;
    uint32_t sbcs;
    if (status == PROBER_STATUS_OK) {
        /* Drain the final DMI response without triggering a bus access.
         * It holds the penultimate sample because SBDATA0 both returns the
         * previous register value and starts the next system-bus read. */
        if (stream_scan_41_packed_data(stream, stream->backend.scan_data_packed, 0U, 0U, 0U, &tail_response)) {
            status = stream_validate_response_fast((uint8_t)(tail_response & 3U));
        } else {
            status = dtm_scan_failure_status();
        }
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_wait_sba_ready(&sbcs);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_map_sba_error(sbcs);
        const uint32_t expected = SBCS_SBREADONDATA | (increment ? SBCS_SBAUTOINCREMENT : 0U);
        if (status == PROBER_STATUS_OK && (sbcs & SBCS_AUTONOMOUS_MASK) != expected) {
            status = PROBER_STATUS_IO_FAULT;
        }
    }
    /* Disable read-on-data before collecting the last sample. The final
     * SBDATA0 read must not trigger an additional target access. */
    const debug_transport_status_t transport = debug_transport_get_status();
    if (!transport.configured || transport.generation != generation || probex_transport_protocol_reset_pending()) {
        return PROBER_STATUS_CANCELLED;
    }
    const probex_status_t cleanup = status == PROBER_STATUS_OK ? rd_disable_ready_sba(4U, generation) :
        rd_disable_sba_streaming(4U);
    if (cleanup != PROBER_STATUS_OK) {
        return cleanup;
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_dmi_read(DMI_DM_SBDATA0, &words[1]);
    }
    if (status == PROBER_STATUS_OK) {
        words[0] = (uint32_t)(tail_response >> 2U);
    }
    return status;
}

#ifdef PROBEX_JTAG_FIXED_STREAM
static probex_status_t drain_fixed_words(uint32_t words[2])
{
    const probex_status_t status = finish_sba_words(&s_paced_pipeline.stream, s_paced_generation, false,
                                                    PROBER_STATUS_OK, words);
    s_fixed_disarmed = status == PROBER_STATUS_OK;
    return status;
}
#endif

static PROBER_DEBUG_RAMFUNC probex_status_t capture_sba_words(const riscv_debug_sample_region_t *regions,
                                                            unsigned region_count, unsigned words,
                                                            uint8_t *records, uint32_t stride, uint16_t count,
                                                            uint32_t period_cycles, uint32_t generation)
{
    const uint64_t address = regions[0].address;
    const bool increment = words > 1U && region_count == 1U;
#ifdef PROBEX_JTAG_FRAME_DMA
    enum { capture_words = 2048U };
#ifdef PROBEX_PLUS_SCAN
    uint32_t *const samples = probex_board_capture_buffer();
#else
    PROBER_NONCACHEABLE_BSS(32) static uint32_t single[PROBEX_JTAG_FIXED_WORD_MAX_SAMPLES];
    static uint32_t multi[capture_words];
    uint32_t *const samples = words == 1U ? single : multi;
#endif
    uint8_t *captured = (uint8_t *)samples;
#else
    static _Alignas(4) uint8_t captured[4U * PROBEX_JTAG_FIXED_WORD_MAX_SAMPLES];
#endif
    debug_transport_dmi_stream_t stream;
    probex_status_t status = debug_transport_dmi_stream_bind(&stream);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (stream.backend.scan_data_packed == NULL) {
        return PROBER_STATUS_UNAVAILABLE;
    }

    uint64_t first_cycle;
    uint32_t tail[2];
    unsigned idle = dtm_dmi_additional_idle_cycles();
#ifdef PROBEX_JTAG_FRAME_DMA
    /* Frame DMA uses one physical DR41 per request. Respect learned backoff
     * and only promise a paced interval if the entire frame fits in it. */
    const uint32_t cpu_hz = probex_pal_cycles_hz();
    const uint32_t hz = debug_transport_get_status().clock_hz;
    unsigned clocks = riscv_debug_fixed_clocks(period_cycles / (cpu_hz / 1000000U));
    if (!clocks || !hz || (period_cycles && (uint64_t)period_cycles * hz != (uint64_t)clocks * cpu_hz)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (words > 1U) {
        clocks += clocks & 1U;
    }
    idle = clocks - 46U;
    unsigned stride_clocks = clocks;
    if (words > 1U) {
        if (words > 16U || words * count > capture_words || idle > 20U) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        stride_clocks *= increment ? words + 1U : words * 2U;
    }
    const uint64_t scaled = (uint64_t)stride_clocks * cpu_hz;
    period_cycles = scaled / hz;
    const uint32_t remainder = scaled % hz;
    uint32_t carry = 0U;

#endif
    /* Only a DATA read can trigger an access. Rewinding the base between
     * contiguous sets cannot fetch an extra word beyond the region. */
    status = rd_configure_sba(4U, false, increment, true);
    if (status == PROBER_STATUS_OK) {
        status = rd_write_sba_address(address);
    }
    if (status == PROBER_STATUS_OK) {
#ifdef PROBEX_JTAG_FRAME_DMA
        if (words > 1U) {
            uint32_t addresses[16];
            unsigned index = 0U;
            for (unsigned i = 0U; i < region_count; ++i) {
                for (unsigned offset = 0U; offset < regions[i].length; offset += 4U) {
                    addresses[index++] = (uint32_t)regions[i].address + offset;
                }
            }
            const unsigned response = probex_wire_jtag_capture_region_words(&stream, addresses, words, increment,
                                                                             samples, count, clocks,
                                                                             &first_cycle);
            status = response > 3U ? dtm_scan_failure_status() : stream_validate_response_fast((uint8_t)response);
        } else
#endif
        if (!probex_wire_jtag_capture_fixed_words(&stream, captured, count, idle, &first_cycle)) {
            status = probex_transport_protocol_reset_pending() ? PROBER_STATUS_CANCELLED : PROBER_STATUS_IO_FAULT;
        }
    }
    status = finish_sba_words(&stream, generation, increment, status, tail);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    for (uint16_t sample = 0U; sample < count; ++sample) {
#ifdef PROBEX_JTAG_FRAME_DMA
        const bool aligned = ((uintptr_t)records & 3U) == 0U;
        if (aligned) {
            __builtin_memcpy(__builtin_assume_aligned(records, 4U), &first_cycle, 8U);
        } else {
            probex_store_le64(records, first_cycle);
        }
        for (unsigned i = 0U; i < words; ++i) {
            const unsigned pos = sample * words + i + 2U;
            const uint32_t value = pos < count * words ? samples[pos] :
                pos == count * words ? tail[0] : tail[1];
            uint8_t *const out = records + 8U + 4U * i;
            if (aligned) {
                __builtin_memcpy(__builtin_assume_aligned(out, 4U), &value, 4U);
            } else {
                probex_store_le32(out, value);
            }
        }
#else
        const uint32_t value = sample + 2U < count ? probex_load_le32(captured + 4U * (sample + 2U)) :
            sample + 1U == count ? tail[1] : tail[0];
        probex_store_le64(records, first_cycle);
        probex_store_le32(records + 8U, value);
#endif
        records += stride;
        first_cycle += period_cycles;
#ifdef PROBEX_JTAG_FRAME_DMA
        carry += remainder;
        if (carry >= hz) {
            ++first_cycle;
            carry -= hz;
        }
#endif
    }
    return PROBER_STATUS_OK;
}
#endif

PROBER_DEBUG_RAMFUNC __attribute__((optimize("Os")))
probex_status_t riscv_debug_sample_regions_sba(const riscv_debug_sample_region_t *regions, uint8_t region_count, uint8_t access_size, uint8_t *records,
                                               uint32_t record_bytes, uint16_t *sample_count, uint64_t period_cycles, uint64_t *next_due_cycle, bool *late,
                                               bool (*yield_requested)(void), bool buffered_paced)
{
    riscv_dtm_dmi_pipeline_t pipeline;
    riscv_dtm_dmi_result_t completed;
    uint32_t sample_bytes = 0U;
    uint8_t active_width = 0U;
    uint32_t index;
    uint8_t *pending_data = NULL;
    uint8_t pending_width = 0U;
    uint32_t sbcs = 0U;
    probex_status_t cleanup_status;
    probex_status_t status;

    memset(&pipeline, 0, sizeof(pipeline));
    if ((regions == NULL) || (records == NULL) || (region_count == 0U) || (region_count > RISCV_DEBUG_SAMPLE_REGION_MAX) || (*sample_count == 0U) || (record_bytes == 0U) ||
        ((access_size != 1U) && (access_size != 2U) && (access_size != 4U) && (access_size != 0xFFU))) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    for (index = 0U; index < region_count; ++index) {
        uint8_t width = (access_size == 0xFFU) ? regions[index].access_size : access_size;
        /* **32-bit addresses only.** SBADDRESS1 carries the upper half, and it
         * would have to be rewritten between an address write and its data read
         * - which is the alternation the pipeline is built on. A range above
         * 4 GiB is refused here and the caller keeps its slower path. */
        if (((width != 1U) && (width != 2U) && (width != 4U)) || (regions[index].length == 0U) || (regions[index].length > RISCV_DEBUG_MAX_MEMORY_TRANSFER) ||
            ((regions[index].length % width) != 0U) || !riscv_debug_aligned64(regions[index].address, width) || (regions[index].address > UINT32_MAX) ||
            (regions[index].length - 1U > UINT32_MAX - regions[index].address) || !rd_memory_range_fits_sba(regions[index].address, regions[index].length)) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        if ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(width)) == 0U) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        sample_bytes += regions[index].length;
    }
    if (record_bytes < 8U + sample_bytes || sample_bytes > UINT16_MAX) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if ((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }


    const uint32_t generation = debug_transport_get_status().generation;
#ifdef PROBEX_JTAG_FIXED_WORD_CAPTURE
#ifdef PROBEX_JTAG_FRAME_DMA
    const bool fixed = buffered_paced || (period_cycles == 0U && riscv_debug_fixed_clocks(0U) != 0U);
#else
    const bool fixed = buffered_paced &&
        period_cycles == (probex_pal_cycles_hz() / 1000000U) * PROBEX_JTAG_FIXED_WORD_PERIOD_US;
#endif
    bool eligible = region_count == 1U && sample_bytes == 4U;
#ifdef PROBEX_JTAG_FRAME_DMA
    /* Limit this path to a complete, unpaced 32-bit USB frame. A wider
     * autoincrement that carries into SBADDRESS1 needs a new high address. */
    eligible |= period_cycles == 0U && sample_bytes >= 8U && sample_bytes <= 64U &&
                *sample_count <= PROBER_MAX_WIRE_PAYLOAD / (8U + sample_bytes) &&
                dtm_dmi_additional_idle_cycles() <= 20U &&
                (region_count != 1U || regions[0].address <= UINT32_MAX - sample_bytes);
#endif
    if (fixed && eligible && dtm_fixed_dmi_scanner_eligible() && access_size == 4U && *sample_count >= 2U &&
        *sample_count <= PROBEX_JTAG_FIXED_WORD_MAX_SAMPLES) {
        return capture_sba_words(regions, region_count, sample_bytes / 4U, records, record_bytes,
                                 *sample_count, (uint32_t)period_cycles, generation);
    }
#endif
    active_width = (access_size == 0xFFU) ? regions[0].access_size : access_size;
    status = rd_configure_sba(active_width, true, false, false);
    /* All regions fit below 4 GiB. Clear any high bits left by a prior access
     * before either the worker or the foreground starts writing SBADDRESS0. */
    if (status == PROBER_STATUS_OK && g_rd_debug.info.sbasize > 32U) {
        status = rd_dmi_write(DMI_DM_SBADDRESS1, 0U);
    }
    if (status == PROBER_STATUS_OK) {
        status = rd_pipeline_begin(&pipeline);
    }
    bool ran_batch = false;
    bool batch_allowed = period_cycles == 0U || buffered_paced;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    const bool paced_oscan = period_cycles && *sample_count > 1U && region_count == 1U &&
        period_cycles <= 50U * (probex_pal_cycles_hz() / 1000000U) &&
        debug_transport_get_status().clock_hz == 50000000U &&
        sample_bytes == 4U && access_size == 4U && next_due_cycle &&
        debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO;
    batch_allowed |= paced_oscan;
#endif
    if (status == PROBER_STATUS_OK && batch_allowed && period_cycles <= UINT32_MAX && access_size != 0xFFU) {
        debug_dmi_sample_region_t plan[RISCV_DEBUG_SAMPLE_REGION_MAX];
        for (index = 0U; index < region_count; ++index) {
            plan[index].address = (uint32_t)regions[index].address;
            plan[index].words = (uint16_t)(regions[index].length / access_size);
        }
#ifdef PROBEX_CJTAG_FRAME_SCAN
        if (paced_oscan) {
            while (*next_due_cycle && (int64_t)(*next_due_cycle - rd_region_sample_now()) > 0) {
                if (probex_transport_protocol_reset_pending()) {
                    break;
                }
            }
        }
#endif
        const probex_status_t result = riscv_dtm_dmi_pipeline_sample_batch(&pipeline, plan, region_count,
            (uint16_t)(sample_bytes / access_size), access_size, records, record_bytes, *sample_count,
            (uint32_t)period_cycles, late);
        if (result != PROBER_STATUS_UNAVAILABLE || buffered_paced) {
            ran_batch = true;
            status = rd_note_pipeline_status(result);
            if (status == PROBER_STATUS_OK) {
#ifdef PROBEX_CJTAG_FRAME_SCAN
                if (paced_oscan) {
                    if (*next_due_cycle && rd_load_le_value(records, 8U) > *next_due_cycle && late) {
                        *late = true;
                    }
                    *next_due_cycle = rd_load_le_value(records + (*sample_count - 1U) * record_bytes, 8U) + period_cycles;
                }
#endif
                if (pipeline.pending) {
                    pending_data = records + (*sample_count - 1U) * record_bytes + 8U + sample_bytes - access_size;
                    pending_width = access_size;
                }
            }
        }
    }
    for (uint16_t sample = 0U; !ran_batch && status == PROBER_STATUS_OK && sample < *sample_count; ++sample, records += record_bytes) {
        if (period_cycles != 0U && sample != 0U && yield_requested()) {
            *sample_count = sample;
            break;
        }
        uint64_t now = rd_region_sample_now();
        if (period_cycles != 0U && next_due_cycle != NULL && *next_due_cycle != 0U &&
            (int64_t)(now - *next_due_cycle) > 0 && late != NULL) {
            *late = true;
        }
        while (period_cycles != 0U && next_due_cycle != NULL && *next_due_cycle != 0U &&
               (int64_t)(*next_due_cycle - rd_region_sample_now()) > 0) {
            if (probex_transport_protocol_reset_pending()) {
                status = PROBER_STATUS_CANCELLED;
                break;
            }
            probex_watchdog_progress();
        }
        if (status != PROBER_STATUS_OK) {
            break;
        }
        now = rd_region_sample_now();
        const uint64_t sample_start = now;
        probex_store_le64(records, now);
        uint8_t *destination = records + 8U;
        for (index = 0U; status == PROBER_STATUS_OK && index < region_count; ++index) {
            const riscv_debug_sample_region_t *region = &regions[index];
            const uint8_t width = access_size == 0xFFU ? region->access_size : access_size;
            uint32_t address = (uint32_t)region->address;
            if (width != active_width) {
                status = rd_pipeline_write(&pipeline, DMI_DM_SBCS,
                                        rd_sba_config_value(width, true, false, false) & ~(SBCS_SBBUSYERROR | SBCS_SBERROR_MASK), &completed);
                if (status == PROBER_STATUS_OK) {
                    status = consume_region_read(&completed, &pending_data, pending_width);
                }
                active_width = width;
            }
            for (uint32_t remaining = region->length; status == PROBER_STATUS_OK && remaining != 0U; remaining -= width) {
                status = rd_pipeline_write(&pipeline, DMI_DM_SBADDRESS0, address, &completed);
                if (status == PROBER_STATUS_OK) {
                    status = consume_region_read(&completed, &pending_data, pending_width);
                }
                if (status == PROBER_STATUS_OK) {
                    status = rd_pipeline_read(&pipeline, DMI_DM_SBDATA0, NULL);
                }
                if (status == PROBER_STATUS_OK) {
                    pending_data = destination;
                    pending_width = width;
                    address += width;
                    destination += width;
                }
            }
        }
        if (period_cycles != 0U && next_due_cycle != NULL) {
            *next_due_cycle = sample_start + period_cycles;
        }
    }
    /* Collect any pending data response and check the SBA status. */
    bool drained = false;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (status == PROBER_STATUS_OK && ran_batch && pending_data && pipeline.stream.backend.periodic_batch &&
        debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        riscv_dtm_dmi_result_t last;
        status = rd_note_pipeline_status(dtm_cjtag_finish_sample(&pipeline, &last, &completed));
        if (status == PROBER_STATUS_OK) {
            status = consume_region_read(&last, &pending_data, pending_width);
            drained = true;
        }
    }
#endif
    if (status == PROBER_STATUS_OK && !drained) {
        status = rd_pipeline_read(&pipeline, DMI_DM_SBCS, &completed);
        if (status == PROBER_STATUS_OK) {
            status = consume_region_read(&completed, &pending_data, pending_width);
        }
    }
    if (status == PROBER_STATUS_OK) {
        if (!drained) {
            status = rd_pipeline_finish(&pipeline, &completed);
        }
        if ((status == PROBER_STATUS_OK) && (!completed.valid || (completed.operation != RISCV_DTM_DMI_OPERATION_READ) || (completed.address != DMI_DM_SBCS))) {
            status = PROBER_STATUS_INTERNAL_FAULT;
        }
        if (status == PROBER_STATUS_OK) {
            sbcs = completed.data;
            g_rd_debug.info.sbcs = sbcs;
            if ((sbcs & SBCS_SBBUSY) != 0U) {
                status = rd_wait_sba_ready(&sbcs);
            }
            if (status == PROBER_STATUS_OK) {
                status = rd_map_sba_error(sbcs);
            }
        }
    } else if (pipeline.active) {
        riscv_dtm_dmi_pipeline_abort(&pipeline);
    }
    if ((status == PROBER_STATUS_OK) && pending_data != NULL) {
        status = PROBER_STATUS_INTERNAL_FAULT;
    }

    cleanup_status = (status == PROBER_STATUS_OK && ran_batch) ? rd_disable_ready_sba(active_width, generation) : rd_disable_sba_streaming(active_width);
    if (cleanup_status != PROBER_STATUS_OK) {
        status = cleanup_status;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static uint8_t widest_sba_access(uint64_t address, size_t remaining)
{
    static const uint8_t widths[] = { 8U, 4U, 2U, 1U };
    size_t index;

    for (index = 0U; index < (sizeof(widths) / sizeof(widths[0])); ++index) {
        uint8_t width = widths[index];

        if ((remaining >= width) && riscv_debug_aligned64(address, width) && ((g_rd_debug.info.sbaccess_mask & rd_sbaccess_support_bit(width)) != 0U)) {
            return width;
        }
    }
    return 0U;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t sample_memory_block_once(uint64_t address, uint8_t *data, size_t length)
{
    uint8_t preferred;
    size_t offset = 0U;
    probex_status_t status;

    preferred = widest_sba_access(0U, 8U);
    if (preferred == 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    while (offset < length) {
        size_t remaining = length - offset;
        uint64_t current_address = address + offset;
        uint8_t width = widest_sba_access(current_address, remaining);
        size_t chunk;

        if (width == 0U) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        /* Edge elements advance toward the preferred alignment one exact
         * access at a time. Once aligned, consume the complete body in one
         * optimized SBA operation and leave only a narrow suffix. */
        chunk = width;
        if (width == preferred) {
            chunk = remaining - (remaining % width);
        }
        status = rd_sba_read_memory(current_address, width, &data[offset], chunk, false);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        offset += chunk;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_plan_memory_block(uint64_t address, uint32_t length, bool aligned_envelope, riscv_debug_memory_block_plan_t *plan)
{
    uint64_t final_address;
    uint64_t final_transfer_address;
    uint8_t access_size = 0U;
    probex_status_t status;

    status = rd_refresh_dm_info();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((plan == NULL) || (length == 0U) || (length > RISCV_DEBUG_MAX_MEMORY_TRANSFER) || ((uint64_t)(length - 1U) > (UINT64_MAX - address))) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    if ((g_rd_debug.info.capabilities & RISCV_DEBUG_CAP_MEMORY_SBA) == 0U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    memset(plan, 0, sizeof(*plan));
    plan->transfer_address = address;
    plan->transfer_length = length;
    if (!aligned_envelope) {
        return rd_memory_range_fits_sba(address, length) ? PROBER_STATUS_OK : PROBER_STATUS_UNAVAILABLE;
    }

    /* The qualified fast path is 32-bit SBA. Fall back to a naturally aligned
     * 16- or 8-bit envelope only on targets without 32-bit SBA support. */
    if ((g_rd_debug.info.sbaccess_mask & SBCS_SBACCESS32) != 0U) {
        access_size = 4U;
    } else if ((g_rd_debug.info.sbaccess_mask & SBCS_SBACCESS16) != 0U) {
        access_size = 2U;
    } else if ((g_rd_debug.info.sbaccess_mask & SBCS_SBACCESS8) != 0U) {
        access_size = 1U;
    } else {
        return PROBER_STATUS_UNAVAILABLE;
    }
    final_address = address + length - 1U;
    plan->transfer_address = address & ~((uint64_t)access_size - 1U);
    final_transfer_address = final_address | ((uint64_t)access_size - 1U);
    plan->transfer_length = (uint32_t)((final_transfer_address - plan->transfer_address) + 1U);
    plan->data_offset = (uint16_t)(address - plan->transfer_address);
    plan->access_size = access_size;
    if (!rd_memory_range_fits_sba(plan->transfer_address, plan->transfer_length)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_debug_sample_memory_block_sba(const riscv_debug_memory_block_plan_t *plan, uint8_t *records, uint16_t sample_count)
{
    uint16_t sample;
    size_t record_size;
    probex_status_t status;

    if ((plan == NULL) || (records == NULL) || (plan->transfer_length == 0U) || (sample_count == 0U) ||
        ((plan->access_size != 0U) &&
         (!riscv_debug_aligned64(plan->transfer_address, plan->access_size) || !riscv_debug_aligned64(plan->transfer_length, plan->access_size)))) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }

    record_size = 16U + plan->transfer_length;
    for (sample = 0U; sample < sample_count; ++sample) {
        uint8_t *record = &records[(size_t)sample * record_size];

        probex_store_le64(record, probex_get_mcycle());
        status = (plan->access_size == 0U) ? sample_memory_block_once(plan->transfer_address, &record[16], plan->transfer_length) :
                                             rd_sba_read_memory(plan->transfer_address, plan->access_size, &record[16], plan->transfer_length, false);
        probex_store_le64(&record[8], probex_get_mcycle());
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return PROBER_STATUS_OK;
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
