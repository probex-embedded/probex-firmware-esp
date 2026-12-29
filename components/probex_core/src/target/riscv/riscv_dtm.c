/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "riscv_dtm_internal.h"
#include "jtag_tap.h"

#if PROBEX_ENABLE_RISCV

riscv_dtm_context_t g_dtm;
uint8_t g_dtm_progbuf_setup_idle_floor;
uint8_t g_dtm_progbuf_finish_idle_floor;
bool g_dtm_progbuf_read_tail;
uint32_t g_dtm_activity_epoch;
bool g_dtm_rtt_sba_tail;
debug_transport_dmi_stream_t g_dtm_rtt_dmi_stream;
bool g_dtm_rtt_dmi_bound;
uint32_t g_dtm_rtt_dmi_idle;

static uint64_t dmi_sampling_irq_save(void)
{
    debug_transport_status_t transport = debug_transport_get_status();
    if (transport.clock_hz < 45000000U && !(transport.type == DEBUG_TRANSPORT_CJTAG_GPIO && transport.clock_hz >= 43000000U)) {
        return 0U;
    }
    return (UINT64_C(1) << 32U) | (uint64_t)probex_pal_irq_lock();
}

static void dmi_sampling_irq_restore(uint64_t state)
{
    if ((state >> 32U) != 0U) {
        probex_pal_irq_unlock((uint32_t)state);
    }
}

uint32_t riscv_dtm_activity_epoch(void)
{
    return g_dtm_activity_epoch;
}


PROBER_DEBUG_RAMFUNC
probex_status_t dtm_scan_failure_status(void)
{
    bool configured = debug_transport_get_status().configured;

    riscv_dtm_invalidate();
    return configured ? PROBER_STATUS_IO_FAULT : PROBER_STATUS_NOT_CONFIGURED;
}

PROBER_DEBUG_RAMFUNC
void riscv_dtm_invalidate(void)
{
    ++g_dtm_activity_epoch;
    g_dtm_rtt_sba_tail = false;
    g_dtm_rtt_dmi_bound = false;
    g_dtm_rtt_dmi_idle = 0U;
    probex_memset(&g_dtm_rtt_dmi_stream, 0, sizeof(g_dtm_rtt_dmi_stream));
    probex_memset(&g_dtm, 0, sizeof(g_dtm));
    g_dtm.info.busy_retry_limit = RISCV_DTM_BUSY_RETRY_LIMIT;
    g_dtm.info.last_dmi_response = RISCV_DTM_DMI_RESPONSE_INVALID;
}

PROBER_DEBUG_RAMFUNC
bool riscv_dtm_context_matches(uint32_t transport_generation)
{
    debug_transport_status_t transport = debug_transport_get_status();
    return transport.configured && transport.generation == transport_generation && g_dtm.info.discovered &&
           g_dtm.info.transport_generation == transport_generation;
}

PROBER_DEBUG_RAMFUNC
void riscv_dtm_set_idle_override(uint8_t total_idle_cycles)
{
    g_dtm.idle_override = total_idle_cycles;
}

PROBER_DEBUG_RAMFUNC
uint8_t riscv_dtm_idle_override(void)
{
    return g_dtm.idle_override;
}

PROBER_DEBUG_RAMFUNC
static uint8_t progbuf_control_idle_floor(void)
{
    return 0U;
}

PROBER_DEBUG_RAMFUNC
void riscv_dtm_set_progbuf_idle_phase(riscv_dtm_progbuf_idle_phase_t phase)
{
    const uint8_t idle = phase == RISCV_DTM_PROGBUF_IDLE_DEFAULT ? 0U : progbuf_control_idle_floor();
    g_dtm_progbuf_setup_idle_floor = phase == RISCV_DTM_PROGBUF_IDLE_SETUP ? idle : 0U;
    g_dtm_progbuf_read_tail = phase == RISCV_DTM_PROGBUF_IDLE_READ_TAIL;
    g_dtm_progbuf_finish_idle_floor = phase == RISCV_DTM_PROGBUF_IDLE_FINISH || g_dtm_progbuf_read_tail ? idle : 0U;
}

PROBER_DEBUG_RAMFUNC
probex_status_t dtm_synchronize_transport(debug_transport_status_t *transport)
{
    debug_transport_status_t current = debug_transport_get_status();

    if (!current.configured) {
        riscv_dtm_invalidate();
        return PROBER_STATUS_NOT_CONFIGURED;
    }
    if (g_dtm.info.transport_generation != current.generation) {
        riscv_dtm_invalidate();
        g_dtm.info.transport_generation = current.generation;
    }
    if (transport != NULL) {
        *transport = current;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t dtm_select_ir(uint8_t instruction)
{
    if (instruction != RISCV_JTAG_IR_DMI) {
        g_dtm_rtt_dmi_bound = false;
    }
    ++g_dtm_activity_epoch;
    if (g_dtm.current_ir == instruction) {
        return PROBER_STATUS_OK;
    }

    /* The DTM instruction is zero-extended across its entire IR. All
     * instructions on both sides of it are all-ones BYPASS. */
    uint8_t tdi[RISCV_JTAG_MAX_CHAIN_IR_BITS / 8U];
    uint8_t tdo[sizeof(tdi)];
    const unsigned bits = g_dtm.ir_bits ? g_dtm.ir_bits : RISCV_JTAG_MIN_IR_BITS;
    tdi[0] = instruction;
    if (bits > RISCV_JTAG_MIN_IR_BITS) {
        probex_memset(tdi, 0xff, sizeof(tdi));
        unsigned opcode = instruction;
        for (unsigned i = 0U; i < g_dtm.dtm_ir_bits; ++i, opcode >>= 1U) {
            const unsigned bit = g_dtm.ir_offset + i;
            if (!(opcode & 1U))
                tdi[bit / 8U] &= (uint8_t)~(1U << (bit % 8U));
        }
    }
    if (!debug_transport_tap_scan_ir(tdi, tdo, bits)) {
        return dtm_scan_failure_status();
    }
    g_dtm.current_ir = instruction;
    return PROBER_STATUS_OK;
}

/* Each other TAP consumes one BYPASS bit. TDI and TDO use the same offset
 * from the TDO end of the chain, including whole bytes on longer chains. */
static __attribute__((noinline)) bool scan_chain_dr(const uint8_t *tdi, uint8_t *tdo, size_t bits, uint32_t idle)
{
    uint8_t transmit[(RISCV_DMI_MAX_SCAN_BITS + RISCV_JTAG_MAX_CHAIN_TAPS - 1U + 7U) / 8U] = { 0U };
    uint8_t receive[sizeof(transmit) + 1U] = { 0U };
    const unsigned offset = g_dtm.active_tap / 8U;
    const unsigned shift = g_dtm.active_tap % 8U;
    const size_t bytes = (bits + 7U) / 8U;
    const size_t end = bits + g_dtm.active_tap;
    const uint8_t mask = (uint8_t)(0xffU >> (bytes * 8U - bits));

    unsigned carry = 0U;
    for (size_t i = 0; i < bytes; ++i) {
        const unsigned data = i + 1U == bytes ? tdi[i] & mask : tdi[i];
        carry |= data << shift;
        transmit[offset + i] = (uint8_t)carry;
        carry >>= 8U;
    }
    if (end > (offset + bytes) * 8U)
        transmit[offset + bytes] = (uint8_t)carry;

    if (!debug_transport_tap_scan_dr_idle(transmit, receive, bits + g_dtm.tap_count - 1U, idle))
        return false;
    for (size_t i = 0; i < bytes; ++i)
        tdo[i] = (uint8_t)(probex_load_le16(receive + offset + i) >> shift);
    tdo[bytes - 1U] &= mask;
    return true;
}

static __attribute__((always_inline)) inline bool dtm_scan_dr_idle(const uint8_t *tdi, uint8_t *tdo, size_t bits, uint32_t idle)
{
    return g_dtm.tap_count > 1U ? scan_chain_dr(tdi, tdo, bits, idle) : debug_transport_tap_scan_dr_idle(tdi, tdo, bits, idle);
}

static bool scan_discovery_dr(const uint8_t *tdi, uint8_t *tdo, unsigned bits)
{
    return debug_transport_tap_scan_dr(tdi, tdo, bits);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t scan_dr_u32(uint32_t write_value, uint32_t *read_value)
{
    uint8_t tdi[4];
    uint8_t tdo[4];

    probex_store_le32(tdi, write_value);
    const bool ok = g_dtm.tap_count > 1U ? scan_chain_dr(tdi, tdo, 32U, 0U) : scan_discovery_dr(tdi, tdo, 32U);
    if (!ok) {
        return dtm_scan_failure_status();
    }
    if (read_value != NULL) {
        *read_value = probex_load_le32(tdo);
    }
    return PROBER_STATUS_OK;
}

/* Keep discovery-only data out of the DMI hot path and the Cortex-M7
 * stack region. The selection survives DMI recovery until the link changes. */
static PROBER_NONCACHEABLE_BSS(4) struct {
    uint32_t generation;
    uint8_t active;
    uint8_t count;
    uint8_t lengths[RISCV_JTAG_MAX_CHAIN_TAPS];
} s_jtag_selection;

static PROBER_NONCACHEABLE_BSS(4) riscv_jtag_taps_t s_discovered_chain;

static bool valid_ir_lengths(const uint8_t *lengths, uint8_t count)
{
    if (!lengths || !count || count > RISCV_JTAG_MAX_CHAIN_TAPS)
        return false;
    unsigned bits = 0U;
    for (unsigned i = 0U; i < count; ++i) {
        bits += lengths[i];
        if (lengths[i] < 2U || bits > RISCV_JTAG_MAX_CHAIN_IR_BITS)
            return false;
    }
    return true;
}

probex_status_t riscv_dtm_set_jtag_chain(uint8_t active, const uint8_t *ir_lengths, uint8_t count)
{
    const debug_transport_status_t link = debug_transport_get_status();
    if (!link.configured)
        return PROBER_STATUS_NOT_CONFIGURED;
    if (link.type != DEBUG_TRANSPORT_JTAG_GPIO)
        return PROBER_STATUS_UNAVAILABLE;
    if (count == 0U && active == 0xffU) {
        s_jtag_selection.count = 0U;
    } else {
        if (!valid_ir_lengths(ir_lengths, count) || active >= count ||
            ir_lengths[active] < RISCV_JTAG_MIN_IR_BITS)
            return PROBER_STATUS_INVALID_ARGUMENT;
        s_jtag_selection.generation = link.generation;
        s_jtag_selection.active = active;
        s_jtag_selection.count = count;
        probex_memcpy(s_jtag_selection.lengths, ir_lengths, count);
    }
    riscv_dtm_invalidate();
    return PROBER_STATUS_OK;
}

static bool measure_jtag_chain(uint64_t *capture)
{
    /* The delay of the single zero is the combined IR length. The trailing
     * ones select BYPASS without relying on any manufacturer's IDCODE. */
    const unsigned marker = RISCV_JTAG_MAX_CHAIN_IR_BITS - 1U;
    uint8_t tdi[3U * RISCV_JTAG_MAX_CHAIN_IR_BITS / 8U];
    uint8_t tdo[sizeof(tdi)];
    probex_memset(tdi, 0xff, sizeof(tdi));
    tdi[marker / 8U] &= (uint8_t)~(1U << (marker % 8U));
    if (!debug_transport_tap_scan_ir(tdi, tdo, sizeof(tdi) * 8U))
        return false;

    *capture = probex_load_le64(tdo);
    unsigned ir_bits = 0U;
    for (unsigned bit = marker + 1U; bit < sizeof(tdo) * 8U; ++bit) {
        if (!(tdo[bit / 8U] & (1U << (bit % 8U)))) {
            if (ir_bits)
                return false;
            ir_bits = bit - marker;
        }
    }
    if (ir_bits < 2U || ir_bits > RISCV_JTAG_MAX_CHAIN_IR_BITS)
        return false;
    *capture &= UINT64_MAX >> (RISCV_JTAG_MAX_CHAIN_IR_BITS - ir_bits);

    /* Each BYPASS register captures one zero, even on TAPs without IDCODE. */
    if (!scan_discovery_dr(tdi, tdo, 32U))
        return false;
    const uint32_t bypass = probex_load_le32(tdo);
    for (unsigned taps = 1U; taps <= RISCV_JTAG_MAX_CHAIN_TAPS; ++taps) {
        if (bypass == (UINT32_MAX << taps) && ir_bits >= 2U * taps) {
            g_dtm.tap_count = taps;
            g_dtm.ir_bits = ir_bits;
            return true;
        }
    }
    return false;
}

/* Each TAP captures 01 in its two least significant IR bits. Upper bits
 * are unspecified, so extra possible boundaries need an explicit layout. */
static probex_status_t split_jtag_ir(riscv_jtag_taps_t *chain, uint64_t capture, const uint8_t *lengths, uint8_t n)
{
    const unsigned count = g_dtm.tap_count;
    const unsigned bits = g_dtm.ir_bits;
    if ((capture & 3U) != 1U)
        return PROBER_STATUS_IO_FAULT;
    if (lengths) {
        if (n != count)
            return PROBER_STATUS_IO_FAULT;
        unsigned pos = 0U;
        for (unsigned i = 0U; i < count; ++i) {
            chain->ir[i] = lengths[i];
            if (pos + chain->ir[i] > bits || ((capture >> pos) & 3U) != 1U)
                return PROBER_STATUS_IO_FAULT;
            pos += chain->ir[i];
        }
        return pos == bits ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
    }
    unsigned start = 0U, tap = 0U;
    if (count > 1U) {
        for (unsigned pos = 2U; pos + 1U < bits; ++pos) {
            if (((capture >> pos) & 3U) == 1U) {
                if (tap + 1U >= count)
                    return PROBER_STATUS_RESOURCE_CONFLICT;
                chain->ir[tap++] = pos - start;
                start = pos;
            }
        }
    }
    chain->ir[tap] = bits - start;
    return tap + 1U == count ? PROBER_STATUS_OK : PROBER_STATUS_IO_FAULT;
}

/* At reset each TAP contributes either an IDCODE (low bit one) or one
 * BYPASS zero. An extra word of ones verifies the end of the chain. */
static bool read_jtag_ids(riscv_jtag_taps_t *chain, const uint8_t first[8])
{
    if (g_dtm.tap_count == 1U) {
        if (probex_load_le64(first) == UINT64_MAX - 1U)
            return true; /* Single BYPASS TAP, no IDCODE. */
        chain->id[0] = probex_load_le32(first);
        return (chain->id[0] & 1U) && chain->id[0] != UINT32_MAX && probex_load_le32(first + 4U) == UINT32_MAX;
    }
    uint8_t tdi[4U * (RISCV_JTAG_MAX_CHAIN_TAPS + 1U)];
    uint8_t tdo[sizeof(tdi)];
    const size_t bytes = 4U * (g_dtm.tap_count + 1U);
    probex_memset(tdi, 0xff, bytes);
    if (!debug_transport_tap_reset() || !scan_discovery_dr(tdi, tdo, 8U * bytes) || memcmp(tdo, first, 8U))
        return false;
    /* The initial 64-bit scan covers at most two IDCODEs. Both candidate
     * probes use this same ID list, so verify the rest independently. */
    if (g_dtm.tap_count > 2U) {
        uint8_t confirm[sizeof(tdi)];
        if (!debug_transport_tap_reset() || !scan_discovery_dr(tdi, confirm, 8U * bytes) ||
            memcmp(tdo, confirm, bytes))
            return false;
    }
    unsigned pos = 0U;
    for (unsigned i = 0U; i < g_dtm.tap_count; ++i) {
        if ((tdo[pos / 8U] >> (pos % 8U)) & 1U) {
            uint32_t value = probex_load_le32(tdo + pos / 8U) >> (pos % 8U);
            if (pos % 8U)
                value |= (uint32_t)tdo[pos / 8U + 4U] << (32U - pos % 8U);
            if (value == UINT32_MAX)
                return false;
            chain->id[i] = value;
            pos += 32U;
        } else {
            ++pos;
        }
    }
    for (; pos < bytes * 8U; ++pos) {
        if (!((tdo[pos / 8U] >> (pos % 8U)) & 1U))
            return false;
    }
    return true;
}

static void select_jtag_tap(const riscv_jtag_taps_t *chain, unsigned tap)
{
    g_dtm.active_tap = tap;
    g_dtm.ir_offset = 0U;
    for (unsigned i = 0; i < tap; ++i)
        g_dtm.ir_offset += chain->ir[i];
    g_dtm.dtm_ir_bits = chain->ir[tap];
    g_dtm.current_ir = 0U;
}

/* Confirm a 32-bit register at the selected offset. The marker shifts
 * entirely out before Update-DR, leaving zeros in DTMCS. A short BYPASS
 * response must not look like a valid control word. */
static probex_status_t probe_jtag_register(uint8_t instruction, uint8_t marker, uint32_t *value)
{
    const uint8_t tdi[8] = { marker };
    uint8_t tdo[8];
    probex_status_t status = dtm_select_ir(instruction);
    if (status != PROBER_STATUS_OK)
        return status;
    if (!scan_discovery_dr(tdi, tdo, 64U))
        return PROBER_STATUS_IO_FAULT;
    const uint64_t data = probex_load_le64(tdo);
    const uint64_t mask = (uint64_t)UINT32_MAX << g_dtm.active_tap;
    const uint64_t echo = (uint64_t)tdi[0] << (32U + g_dtm.tap_count - 1U);
    if ((data & ~mask) != echo)
        return PROBER_STATUS_UNAVAILABLE;
    *value = (uint32_t)(data >> g_dtm.active_tap);
    return PROBER_STATUS_OK;
}

static bool valid_dtmcs(uint32_t value)
{
    const unsigned abits = (value & RISCV_DTMCS_ABITS_MASK) >> 4U;
    return (value & RISCV_DTMCS_VERSION_MASK) == RISCV_DTM_VERSION_1 &&
           abits >= RISCV_DTM_MIN_ABITS && abits <= RISCV_DTM_MAX_ABITS;
}

/* A non-DTM TAP can also expose 32-bit registers at 0x01 and 0x10.
 * Verify that the selected DMI has exactly the advertised width. The
 * marker exits before Update-DR, so the operation latched is NOP. */
static probex_status_t probe_dmi_width(unsigned abits, uint8_t marker)
{
    const unsigned bits = RISCV_DMI_BASE_BITS + abits + g_dtm.tap_count - 1U;
    const uint8_t tdi[12] = { marker };
    uint8_t tdo[sizeof(tdi)];
    probex_status_t status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK)
        return status;
    if (!scan_discovery_dr(tdi, tdo, sizeof(tdi) * 8U))
        return PROBER_STATUS_IO_FAULT;
    for (unsigned i = bits; i < sizeof(tdi) * 8U; ++i) {
        const unsigned j = i - bits;
        if (((tdo[i / 8U] >> (i % 8U)) & 1U) != ((tdi[j / 8U] >> (j % 8U)) & 1U))
            return PROBER_STATUS_UNAVAILABLE;
    }
    return PROBER_STATUS_OK;
}

static probex_status_t probe_jtag_dtm(uint32_t expected_id, uint8_t marker, uint8_t *abits)
{
    uint32_t value;
    probex_status_t status = probe_jtag_register(RISCV_JTAG_IR_IDCODE, marker, &value);
    if (status != PROBER_STATUS_OK)
        return status;
    if (value != expected_id)
        return PROBER_STATUS_UNAVAILABLE;

    /* Preserve the retry window for a DTM whose control register is
     * still settling. Even a lone TAP must pass before a reset write. */
    for (unsigned attempt = 0U; attempt < 4U; ++attempt) {
        status = probe_jtag_register(RISCV_JTAG_IR_DTMCS, marker, &value);
        if (status != PROBER_STATUS_OK)
            return status;
        if (valid_dtmcs(value)) {
            *abits = (value & RISCV_DTMCS_ABITS_MASK) >> 4U;
            return probe_dmi_width(*abits, marker);
        }
    }
    if (g_dtm.tap_count == 1U && (value & RISCV_DTMCS_VERSION_MASK) != RISCV_DTM_VERSION_1)
        return PROBER_STATUS_VERSION_MISMATCH;
    return PROBER_STATUS_UNAVAILABLE;
}

/* Enumeration and attachment must classify the same TAPs. A manual
 * attachment probes only its target, even when other TAPs have IDCODEs. */
static probex_status_t inspect_jtag_chain(riscv_jtag_chain_t *chain, const uint8_t *lengths,
                                          uint8_t count, uint8_t active, uint32_t *idcode, uint8_t *selected_abits)
{
    uint8_t first[8], ones[8];
    probex_memset(chain, 0, sizeof(*chain));
    probex_memset(ones, 0xff, sizeof(ones));
    if (!debug_transport_tap_reset() || !scan_discovery_dr(ones, first, 64U))
        return PROBER_STATUS_IO_FAULT;
    *idcode = probex_load_le32(first);
    if (*idcode == UINT32_MAX || *idcode == 0U)
        return PROBER_STATUS_IO_FAULT;

    if (!measure_jtag_chain(&chain->capture) || !read_jtag_ids(&chain->taps, first))
        return PROBER_STATUS_IO_FAULT;
    chain->tap_count = g_dtm.tap_count;
    chain->ir_bits = g_dtm.ir_bits;
    probex_status_t status = split_jtag_ir(&chain->taps, chain->capture, lengths, count);
    if (status != PROBER_STATUS_OK)
        return status;

    for (unsigned tap = 0; tap < chain->tap_count; ++tap) {
        if ((active != 0xffU && tap != active) || !chain->taps.id[tap] || chain->taps.ir[tap] < RISCV_JTAG_MIN_IR_BITS)
            continue;
        select_jtag_tap(&chain->taps, tap);
        /* A fixed capture can imitate one marker. A transient failure on the
         * second DTM must not turn a multi-DTM chain into an automatic choice. */
        uint8_t first_width = 0U, second_width = 0U;
        status = probe_jtag_dtm(chain->taps.id[tap], 0x5aU, &first_width);
        if (status != PROBER_STATUS_OK && status != PROBER_STATUS_UNAVAILABLE && status != PROBER_STATUS_VERSION_MISMATCH)
            return status;
        const probex_status_t confirm = probe_jtag_dtm(chain->taps.id[tap], 0xa5U, &second_width);
        if (confirm != status || first_width != second_width)
            return PROBER_STATUS_IO_FAULT;
        if (status == PROBER_STATUS_UNAVAILABLE)
            continue;
        if (status != PROBER_STATUS_OK)
            return status;
        chain->dtm_mask |= 1U << tap;
        if (selected_abits)
            *selected_abits = first_width; /* Used only when exactly one TAP qualifies. */
    }
    return PROBER_STATUS_OK;
}

probex_status_t riscv_dtm_query_jtag_chain(riscv_jtag_chain_t *chain, const uint8_t *ir_lengths, uint8_t count)
{
    const debug_transport_status_t link = debug_transport_get_status();
    if (!link.configured)
        return PROBER_STATUS_NOT_CONFIGURED;
    if (link.type != DEBUG_TRANSPORT_JTAG_GPIO)
        return PROBER_STATUS_UNAVAILABLE;
    if (!chain || ((ir_lengths || count) && !valid_ir_lengths(ir_lengths, count)))
        return PROBER_STATUS_INVALID_ARGUMENT;

    uint32_t ignored;
    debug_transport_set_compatibility_shifts(true);
    probex_status_t status = inspect_jtag_chain(chain, ir_lengths, count, 0xffU, &ignored, NULL);
    /* Reset the scan state and forget any cached instruction or stream.
     * The per-generation selection is independent of this one-shot query. */
    const bool reset = debug_transport_tap_reset();
    riscv_dtm_invalidate();
    if (!reset)
        return PROBER_STATUS_IO_FAULT;
    if (status == PROBER_STATUS_RESOURCE_CONFLICT) {
        /* Do not publish even a partial guess about the IR layout. */
        probex_memset(chain->taps.ir, 0, sizeof(chain->taps.ir));
        return PROBER_STATUS_OK;
    }
    return status == PROBER_STATUS_VERSION_MISMATCH ? PROBER_STATUS_OK : status;
}

static probex_status_t discover_jtag_chain(uint32_t *idcode)
{
    riscv_jtag_chain_t chain;
    uint8_t abits = 0U;
    const bool manual = s_jtag_selection.count && s_jtag_selection.generation == g_dtm.info.transport_generation;
    probex_status_t status = inspect_jtag_chain(&chain, manual ? s_jtag_selection.lengths : NULL,
                                               manual ? s_jtag_selection.count : 0U,
                                               manual ? s_jtag_selection.active : 0xffU, idcode, &abits);
    if (status != PROBER_STATUS_OK)
        return status;
    if (!chain.dtm_mask)
        return PROBER_STATUS_IO_FAULT;
    if (chain.dtm_mask & (chain.dtm_mask - 1U))
        return PROBER_STATUS_RESOURCE_CONFLICT;
    const unsigned found = __builtin_ctz(chain.dtm_mask);
    *idcode = chain.taps.id[found];
    if (g_dtm.info.discovered && (g_dtm.info.abits != abits ||
                                  memcmp(&chain.taps, &s_discovered_chain, sizeof(chain.taps)) != 0))
        return PROBER_STATUS_IO_FAULT;
    g_dtm.info.abits = abits;
    s_discovered_chain = chain.taps;
    select_jtag_tap(&chain.taps, found);
    return dtm_select_ir(RISCV_JTAG_IR_IDCODE);
}

static __attribute__((noinline)) probex_status_t scan_reset_idcode(debug_transport_type_t type, uint32_t *idcode)
{
    g_dtm_rtt_dmi_bound = false;
    if (type == DEBUG_TRANSPORT_JTAG_GPIO) {
        probex_status_t status = discover_jtag_chain(idcode);
        if (status != PROBER_STATUS_OK) {
            (void)debug_transport_tap_reset();
            riscv_dtm_invalidate();
        }
        return status;
    }

    /* cJTAG OScan1 exposes a single DTM. */
    uint8_t zero[4] = {0}, tdo[4];
    if (!debug_transport_tap_reset() || !scan_discovery_dr(zero, tdo, 32U))
        return dtm_scan_failure_status();
    *idcode = probex_load_le32(tdo);
    if (*idcode == UINT32_MAX || !(*idcode & 1U))
        return dtm_scan_failure_status();
    g_dtm.tap_count = 1U;
    g_dtm.active_tap = 0U;
    g_dtm.ir_bits = g_dtm.dtm_ir_bits = RISCV_JTAG_MIN_IR_BITS;
    g_dtm.ir_offset = 0U;
    g_dtm.current_ir = RISCV_JTAG_IR_IDCODE;
    return PROBER_STATUS_OK;
}

bool riscv_dtm_single_tap(void)
{
    return g_dtm.info.discovered && g_dtm.tap_count == 1U;
}

bool riscv_dtm_gd32vf103_chain(void)
{
    /* Capability bit 58 identifies this specific pair, independent of discovery. */
    return g_dtm.info.discovered && g_dtm.tap_count == 2U && g_dtm.active_tap == 0U &&
           g_dtm.ir_bits == 10U && g_dtm.dtm_ir_bits == 5U &&
           g_dtm.info.idcode == UINT32_C(0x1000563d) && s_discovered_chain.id[1] == UINT32_C(0x790007a3);
}

PROBER_DEBUG_RAMFUNC
static void update_dtmcs_info(uint32_t dtmcs)
{
    g_dtm.info.dtmcs = dtmcs;
    g_dtm.info.version = (uint8_t)(dtmcs & RISCV_DTMCS_VERSION_MASK);
    g_dtm.info.abits = (uint8_t)((dtmcs & RISCV_DTMCS_ABITS_MASK) >> 4);
    g_dtm.info.dmistat = (uint8_t)((dtmcs & RISCV_DTMCS_DMISTAT_MASK) >> 10);
    g_dtm.info.idle = (uint8_t)((dtmcs & RISCV_DTMCS_IDLE_MASK) >> 12);
}

static __attribute__((noinline)) probex_status_t read_dtmcs(uint32_t *dtmcs)
{
    probex_status_t status;
    uint32_t value = 0U;
    bool discovered = g_dtm.info.discovered;

    status = dtm_select_ir(RISCV_JTAG_IR_DTMCS);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    /* Validate control words before publishing cached geometry; abits=0 would reject every DMI address
     * while the cached discovered flag prevents another discovery. */
    for (uint32_t attempt = 0U; attempt < 4U; ++attempt) {
        status = scan_dr_u32(0U, &value);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (valid_dtmcs(value)) {
            /* A different shift width can turn a DMI read into a write.
             * Never replace a measured or previously established width. */
            if (g_dtm.info.abits && g_dtm.info.abits != ((value & RISCV_DTMCS_ABITS_MASK) >> 4U)) {
                riscv_dtm_invalidate();
                return PROBER_STATUS_IO_FAULT;
            }
            update_dtmcs_info(value);
            if (dtmcs != NULL) {
                *dtmcs = value;
            }
            return PROBER_STATUS_OK;
        }
    }
    riscv_dtm_invalidate();
    return !discovered && (value & RISCV_DTMCS_VERSION_MASK) != RISCV_DTM_VERSION_1 ? PROBER_STATUS_VERSION_MISMATCH : PROBER_STATUS_IO_FAULT;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t write_dtmcs_command(uint32_t command, uint32_t *dtmcs)
{
    probex_status_t status;

    status = dtm_select_ir(RISCV_JTAG_IR_DTMCS);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = scan_dr_u32(command, NULL);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    return read_dtmcs(dtmcs);
}

PROBER_DEBUG_RAMFUNC
probex_status_t dtm_discover_dtm(void)
{
    debug_transport_status_t transport;
    probex_status_t status;
    uint32_t idcode;
    uint32_t dtmcs;

    status = dtm_synchronize_transport(&transport);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (g_dtm.info.discovered) {
        return PROBER_STATUS_OK;
    }

    if (transport.type == DEBUG_TRANSPORT_WCH_SDI) {
        /* Configure has already validated CPBR. SDI has no JTAG IDCODE,
         * DTMCS, idle clocks, or posted DMI status field. */
        g_dtm.info.abits = WCH_SDI_ADDRESS_BITS;
        g_dtm.info.busy_retry_limit = 0U;
        g_dtm.info.discovered = true;
        return PROBER_STATUS_OK;
    }

    if (transport.type == DEBUG_TRANSPORT_WCH_RVSWD) {
        g_dtm.info.abits = WCH_RVSWD_ADDRESS_BITS;
        g_dtm.info.busy_retry_limit = 0U;
        g_dtm.info.discovered = true;
        return PROBER_STATUS_OK;
    }

    /* Discovery must work before we know whether the target needs the
     * conservative scanner. Select the fast path only after reading DTMCS. */
    debug_transport_set_compatibility_shifts(true);
    status = scan_reset_idcode(transport.type, &idcode);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    g_dtm.info.idcode = idcode;

    status = read_dtmcs(&dtmcs);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    debug_transport_set_compatibility_shifts(g_dtm.tap_count > 1U || g_dtm.info.idle == 7U);

    if (g_dtm.info.dmistat != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
        status = write_dtmcs_command(RISCV_DTMCS_DMIRESET, &dtmcs);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (g_dtm.info.dmistat != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
            return PROBER_STATUS_IO_FAULT;
        }
    }

    g_dtm.info.discovered = true;
    g_dtm.info.transport_generation = transport.generation;
    return PROBER_STATUS_OK;
}

/* A 41-bit DMI register can use the timed scanner. BUSY is handled by
 * increasing idle clocks, rather than reducing physical TCK frequency. */
bool dtm_fixed_dmi_scanner_eligible(void)
{
    if (g_dtm.info.abits != RISCV_DMI_FAST_ABITS || g_dtm.tap_count > 1U)
        return false;
    if (g_dtm.info.idle == 0U)
        return true;
    const probex_board_info_t *board = probex_board_info();
    if (!board->dmi_41_variable_idle)
        return false;
    const debug_transport_status_t transport = debug_transport_get_status();
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO && board->cjtag_dmi_41_variable_idle)
        return true;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        return true;
    }
#endif
    return transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
}


PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t dtm_scan_dmi_selected(uint8_t operation, uint32_t address, uint32_t data, uint8_t *response, uint32_t *response_data,
                                         uint32_t additional_idle_cycles)
{
    uint8_t tdi[RISCV_DMI_MAX_SCAN_BYTES];
    uint8_t tdo[RISCV_DMI_MAX_SCAN_BYTES];
    size_t scan_bits = RISCV_DMI_BASE_BITS + g_dtm.info.abits;

    /* DMI is always op[1:0], data[33:2], address[33+abits:34].
     * Pack the fixed fields directly instead of running a per-bit helper loop
     * for every 41-bit scan. Assign all nine possible bytes so no memset is
     * needed even when a DTM implements the maximum 32 address bits. */
    tdi[0] = (uint8_t)(operation | (data << 2));
    tdi[1] = (uint8_t)(data >> 6);
    tdi[2] = (uint8_t)(data >> 14);
    tdi[3] = (uint8_t)(data >> 22);
    tdi[4] = (uint8_t)((data >> 30) | (address << 2));
    tdi[5] = (uint8_t)(address >> 6);
    tdi[6] = (uint8_t)(address >> 14);
    tdi[7] = (uint8_t)(address >> 22);
    tdi[8] = (uint8_t)(address >> 30);

    if (dtm_fixed_dmi_scanner_eligible()) {
        if (!debug_transport_tap_scan_dr_41_idle_data(tdi, tdo, additional_idle_cycles)) {
            return dtm_scan_failure_status();
        }
    } else if (!dtm_scan_dr_idle(tdi, tdo, scan_bits, additional_idle_cycles)) {
        return dtm_scan_failure_status();
    }
    if (response != NULL) {
        *response = tdo[0] & 0x03U;
    }
    if (response_data != NULL) {
        *response_data =
            ((uint32_t)tdo[0] >> 2) | ((uint32_t)tdo[1] << 6) | ((uint32_t)tdo[2] << 14) | ((uint32_t)tdo[3] << 22) | ((uint32_t)(tdo[4] & 0x03U) << 30);
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
probex_status_t dtm_scan_dmi(uint8_t operation, uint32_t address, uint32_t data, uint8_t *response, uint32_t *response_data, uint32_t additional_idle_cycles)
{
    probex_status_t status = dtm_select_ir(RISCV_JTAG_IR_DMI);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    return dtm_scan_dmi_selected(operation, address, data, response, response_data, additional_idle_cycles);
}

static uint32_t dmi_default_additional_idle_cycles(void);
#define DMI_MIDRATE_GUARD 2U

static uint32_t dmi_gpio_clock(debug_transport_status_t transport)
{
    return transport.clock_hz;
}

/* The caller already included the frequency guard, target/ProgBuf minimum
 * and BUSY backoff. Replace only the guard, once per bulk transfer. */
static inline uint32_t dmi_bulk_data_idle(uint32_t idle)
{
#ifdef PROBEX_JTAG_BULK_GUARD_20MHZ
    const debug_transport_status_t transport = debug_transport_get_status();
    if (transport.type == DEBUG_TRANSPORT_JTAG_GPIO && dmi_gpio_clock(transport) == 20000000U)
        return idle + (PROBEX_JTAG_BULK_GUARD_20MHZ - DMI_MIDRATE_GUARD);
#endif
    return idle;
}

#ifndef PROBEX_RTT_DMA_SMALL_BURST_LIMIT
#define PROBEX_RTT_DMA_SMALL_BURST_LIMIT 0U
#endif

static inline bool dtm_rtt_use_dma_burst(size_t words)
{
    return words > PROBEX_RTT_DMA_SMALL_BURST_LIMIT;
}

PROBER_DEBUG_RAMFUNC
static uint32_t dmi_frequency_extra_idle_cycles(void)
{
    debug_transport_status_t transport = debug_transport_get_status();

    switch (dmi_gpio_clock(transport)) {
    case 8000000U:
    case 9000000U:
    case 10000000U:
    case 12000000U:
    case 15000000U:
    case 18000000U:
    case 20000000U:
        return DMI_MIDRATE_GUARD;
    case 25000000U:
#ifdef PROBEX_JTAG_GUARD_25MHZ
        if (transport.type == DEBUG_TRANSPORT_JTAG_GPIO) {
            return PROBEX_JTAG_GUARD_25MHZ;
        }
#endif
        return 6U;
    case 30000000U:
        return 6U;
    case 33000000U:
    case 36000000U:
    case 37500000U:
        return 8U;
    case 40000000U:
    case 42000000U:
    case 45000000U:
        return 10U;
    case 50000000U:
        return 14U;
    case 60000000U:
        return 17U;
    case 75000000U:
        return 21U;
    case 80000000U:
        return 23U;
    case 100000000U:
        return 28U;
    default:
        return 0U;
    }
}


PROBER_DEBUG_RAMFUNC
void dtm_record_busy_response(void)
{
    g_dtm_rtt_dmi_bound = false;
    ++g_dtm.info.busy_response_count;
    uint32_t extra = g_dtm.info.adaptive_extra_idle;
    /* Saturating backoff is shared by single, pipelined and streamed DMI.
     * Keep it until transport invalidation; a success must not remove the
     * margin required by this target at the current physical clock. */
    g_dtm.info.adaptive_extra_idle = extra == 0U ? 1U : (extra >= 64U ? 128U : (uint8_t)(extra * 2U));
}

PROBER_DEBUG_RAMFUNC
__attribute__((noinline)) probex_status_t dtm_stream_complete_response(uint8_t response)
{
    probex_status_t status;

    g_dtm.info.last_dmi_response = response;
    g_dtm.info.dmistat = response;
    if (response == RISCV_DTM_DMI_RESPONSE_SUCCESS) {
        return PROBER_STATUS_OK;
    }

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





static __attribute__((always_inline)) inline void stream_publish_success_response(void)
{
    g_dtm.info.last_dmi_response = RISCV_DTM_DMI_RESPONSE_SUCCESS;
    g_dtm.info.dmistat = RISCV_DTM_DMI_RESPONSE_SUCCESS;
}

PROBER_DEBUG_RAMFUNC
static bool stream_scan_41(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles)
{
    if (!dtm_fixed_dmi_scanner_eligible()) {
        return dtm_scan_dr_idle(tdi, tdo, 41U, additional_idle_cycles);
    }
    return debug_transport_tap_scan_dr_41_idle_data(tdi, tdo, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
static bool stream_scan_41_conservative(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles)
{
    return dtm_scan_dr_idle(tdi, tdo, 41U, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
static bool stream_scan_41_status(const uint8_t tdi[6], uint8_t *response, uint32_t additional_idle_cycles)
{
    if (!dtm_fixed_dmi_scanner_eligible()) {
        uint8_t tdo[6];
        if (!dtm_scan_dr_idle(tdi, tdo, 41U, additional_idle_cycles)) {
            return false;
        }
        *response = tdo[0] & 3U;
        return true;
    }
    return debug_transport_tap_scan_dr_41_idle_status(tdi, response, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
probex_status_t dtm_stream_backend_bind(debug_transport_dmi_stream_t *stream, bool *stream_bound)
{
    probex_status_t status;

    *stream_bound = false;
    if (!dtm_fixed_dmi_scanner_eligible()) {
        return PROBER_STATUS_OK;
    }
    if (g_dtm_rtt_dmi_bound) {
        *stream = g_dtm_rtt_dmi_stream;
        *stream_bound = true;
        return PROBER_STATUS_OK;
    }
    status = debug_transport_dmi_stream_bind(stream);
    if (status == PROBER_STATUS_OK) {
        *stream_bound = true;
        return PROBER_STATUS_OK;
    }
    if (status == PROBER_STATUS_UNAVAILABLE) {
        return PROBER_STATUS_OK;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static bool stream_scan_41_selected(const debug_transport_dmi_stream_t *stream, bool stream_bound, const uint8_t tdi[6], uint8_t tdo[6],
                                    uint32_t additional_idle_cycles)
{
    return stream_bound ? debug_transport_dmi_stream_scan_data_fast(stream, tdi, tdo, additional_idle_cycles) :
                          stream_scan_41(tdi, tdo, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
static bool stream_scan_41_status_selected(const debug_transport_dmi_stream_t *stream, bool stream_bound, const uint8_t tdi[6], uint8_t *response,
                                           uint32_t additional_idle_cycles)
{
    return stream_bound ? debug_transport_dmi_stream_scan_status_fast(stream, tdi, response, additional_idle_cycles) :
                          stream_scan_41_status(tdi, response, additional_idle_cycles);
}

PROBER_DEBUG_RAMFUNC
static bool stream_has_packed_data_scanner(const debug_transport_dmi_stream_t *stream, bool stream_bound)
{
    return stream_bound && (stream != NULL) && (stream->backend.scan_data_packed != NULL);
}

PROBER_DEBUG_RAMFUNC
static __attribute__((always_inline)) inline bool stream_select_packed_data_path(bool packed_data)
{
    return packed_data;
}

PROBER_DEBUG_RAMFUNC
static bool stream_has_packed_status_scanner(const debug_transport_dmi_stream_t *stream, bool stream_bound)
{
    return stream_bound && (stream != NULL) && (stream->backend.scan_status_packed != NULL);
}



PROBER_DEBUG_RAMFUNC
static __attribute__((always_inline)) inline bool stream_scan_41_packed_status(const debug_transport_dmi_stream_t *stream,
                                                                               jtag_dmi_scan_status_packed_fn_t scanner, uint32_t request_low,
                                                                               uint32_t request_high, uint32_t additional_idle_cycles,
                                                                               uint32_t *packed_response)
{
    uint32_t response;

    if (packed_response == NULL) {
        return false;
    }
    response = debug_transport_dmi_stream_scan_status_packed_bound_fast_inline(stream, scanner, request_low, request_high, additional_idle_cycles);
    if ((response & (1U << 2)) == 0U) {
        return false;
    }
    *packed_response = response;
    return true;
}

PROBER_DEBUG_RAMFUNC
static void unpack_stream_word(const uint8_t tdo[6], uint8_t data[4])
{
#ifdef __riscv
    uint32_t raw;
    uint32_t high;

    /* The fallback is selected only when data is unaligned.  The stream
     * scanner keeps its six-byte TDO scratch buffer word-aligned, so the
     * source load remains a single lw while the result uses byte stores. */
    __asm__ volatile("lw   %[raw], 0(%[tdo])\n"
                     "lbu  %[high], 4(%[tdo])\n"
                     "srli %[raw], %[raw], 2\n"
                     "andi %[high], %[high], 3\n"
                     "slli %[high], %[high], 30\n"
                     "or   %[raw], %[raw], %[high]\n"
                     "sb   %[raw], 0(%[data])\n"
                     "srli %[raw], %[raw], 8\n"
                     "sb   %[raw], 1(%[data])\n"
                     "srli %[raw], %[raw], 8\n"
                     "sb   %[raw], 2(%[data])\n"
                     "srli %[raw], %[raw], 8\n"
                     "sb   %[raw], 3(%[data])\n"
                     : [raw] "=&r"(raw), [high] "=&r"(high)
                     : [tdo] "r"(tdo), [data] "r"(data)
                     : "memory");
#else
    const uint32_t raw = ((uint32_t)tdo[0] >> 2) | ((uint32_t)tdo[1] << 6) |
                         ((uint32_t)tdo[2] << 14) | ((uint32_t)tdo[3] << 22) |
                         ((uint32_t)(tdo[4] & 0x03U) << 30);
    probex_store_le32(data, raw);
#endif
}

static __attribute__((always_inline)) inline void unpack_stream_word_aligned(const uint8_t tdo[6], uint8_t data[4])
{
#ifdef __riscv
    uint32_t raw;
    uint32_t high;

    __asm__ volatile("lw   %[raw], 0(%[tdo])\n"
                     "lbu  %[high], 4(%[tdo])\n"
                     "srli %[raw], %[raw], 2\n"
                     "andi %[high], %[high], 3\n"
                     "slli %[high], %[high], 30\n"
                     "or   %[raw], %[raw], %[high]\n"
                     "sw   %[raw], 0(%[data])\n"
                     : [raw] "=&r"(raw), [high] "=&r"(high)
                     : [tdo] "r"(tdo), [data] "r"(data)
                     : "memory");
#else
    const uint32_t low = probex_load_le32(tdo);
    const uint32_t raw = (low >> 2) | (((uint32_t)(tdo[4] & 0x03U)) << 30);
    probex_store_le32(data, raw);
#endif
}

static __attribute__((always_inline)) inline probex_status_t validate_and_unpack_stream_word_aligned(const uint8_t tdo[6], uint8_t data[4])
{
#ifdef __riscv
    uint32_t raw;

    __asm__ volatile("lw %[raw], 0(%[tdo])\n" : [raw] "=&r"(raw) : [tdo] "r"(tdo) : "memory");
    {
        probex_status_t status = stream_validate_response_fast((uint8_t)(raw & 0x03U));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    {
        uint32_t high;

        __asm__ volatile("lbu  %[high], 4(%[tdo])\n"
                         "srli %[raw], %[raw], 2\n"
                         "andi %[high], %[high], 3\n"
                         "slli %[high], %[high], 30\n"
                         "or   %[raw], %[raw], %[high]\n"
                         "sw   %[raw], 0(%[data])\n"
                         : [raw] "+&r"(raw), [high] "=&r"(high)
                         : [tdo] "r"(tdo), [data] "r"(data)
                         : "memory");
    }
    return PROBER_STATUS_OK;
#else
    const uint32_t raw = probex_load_le32(tdo);
    const probex_status_t status = stream_validate_response_fast((uint8_t)(raw & 0x03U));
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    probex_store_le32(data, (raw >> 2) | (((uint32_t)(tdo[4] & 0x03U)) << 30));
    return PROBER_STATUS_OK;
#endif
}

static __attribute__((always_inline)) inline void unpack_stream_word_selected(const uint8_t tdo[6], uint8_t data[4])
{
    if (((((uintptr_t)tdo) | ((uintptr_t)data)) & (sizeof(uint32_t) - 1U)) == 0U) {
        unpack_stream_word_aligned(tdo, data);
        return;
    }
    unpack_stream_word(tdo, data);
}

PROBER_DEBUG_RAMFUNC
static uint32_t unpack_stream_u32(const uint8_t tdo[6])
{
#ifdef __riscv
    if ((((uintptr_t)tdo) & (sizeof(uint32_t) - 1U)) == 0U) {
        uint32_t raw;
        uint32_t high;

        __asm__ volatile("lw   %[raw], 0(%[tdo])\n"
                         "lbu  %[high], 4(%[tdo])\n"
                         "srli %[raw], %[raw], 2\n"
                         "andi %[high], %[high], 3\n"
                         "slli %[high], %[high], 30\n"
                         "or   %[raw], %[raw], %[high]\n"
                         : [raw] "=&r"(raw), [high] "=&r"(high)
                         : [tdo] "r"(tdo)
                         : "memory");
        return raw;
    }
#endif
    return ((uint32_t)tdo[0] >> 2) | ((uint32_t)tdo[1] << 6) | ((uint32_t)tdo[2] << 14) | ((uint32_t)tdo[3] << 22) | ((uint32_t)(tdo[4] & 0x03U) << 30);
}

static __attribute__((always_inline)) inline uint32_t load_stream_input_word_aligned(const uint8_t *data)
{
#ifdef __riscv
    uint32_t value;

    __asm__ volatile("lw %[value], 0(%[data])\n" : [value] "=&r"(value) : [data] "r"(data) : "memory");
    return value;
#else
    return probex_load_le32(data);
#endif
}

static __attribute__((always_inline)) inline uint32_t load_stream_input_word_unaligned(const uint8_t *data)
{
#ifdef __riscv
    uint32_t value;
    uint32_t b1;
    uint32_t b2;
    uint32_t b3;

    /*
     * The USB/parser path can hand the stream writer a byte-offset payload.
     * Keep this case defined without relying on a target-side unaligned lw;
     * four explicit byte loads also make the generated sequence stable under
     * the NDS compiler and avoid an out-of-line helper call in the word loop.
     */
    __asm__ volatile("lbu  %[value], 0(%[data])\n"
                     "lbu  %[b1], 1(%[data])\n"
                     "lbu  %[b2], 2(%[data])\n"
                     "lbu  %[b3], 3(%[data])\n"
                     "slli %[b1], %[b1], 8\n"
                     "slli %[b2], %[b2], 16\n"
                     "slli %[b3], %[b3], 24\n"
                     "or   %[value], %[value], %[b1]\n"
                     "or   %[value], %[value], %[b2]\n"
                     "or   %[value], %[value], %[b3]\n"
                     : [value] "=&r"(value), [b1] "=&r"(b1), [b2] "=&r"(b2), [b3] "=&r"(b3)
                     : [data] "r"(data)
                     : "memory");
    return value;
#else
    return probex_load_le32(data);
#endif
}

static __attribute__((always_inline)) inline uint32_t load_stream_input_word_selected(const uint8_t *data, bool aligned)
{
    if (aligned) {
        return load_stream_input_word_aligned(data);
    }
    return load_stream_input_word_unaligned(data);
}

static __attribute__((always_inline)) inline void store_stream_output_word(uint8_t *data, uint32_t value, bool aligned)
{
#ifdef __riscv
    if (aligned) {
        __asm__ volatile("sw %[value], 0(%[data])\n" : : [value] "r"(value), [data] "r"(data) : "memory");
        return;
    }
#else
    (void)aligned;
#endif
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

PROBER_DEBUG_RAMFUNC
static void pack_stream_request_words(uint32_t *request_low, uint32_t *request_high, uint8_t operation, uint32_t address, uint32_t data)
{
    *request_low = (uint32_t)operation | (data << 2);
    *request_high = (data >> 30) | ((address & 0x7FU) << 2);
}

PROBER_DEBUG_RAMFUNC
static void pack_stream_request(uint8_t tdi[6], uint8_t operation, uint32_t address, uint32_t data)
{
    uint32_t low;
    uint32_t high;

    /* All callers provide a four-byte-aligned six-byte scratch buffer.  Pack
     * the 41-bit DMI request with two stores so the hot path does not perform
     * six separate byte stores for every SBA word. */
    pack_stream_request_words(&low, &high, operation, address, data);
#ifdef __riscv
    __asm__ volatile("sw   %[low], 0(%[tdi])\n"
                     "sh   %[high], 4(%[tdi])\n"
                     :
                     : [low] "r"(low), [high] "r"(high), [tdi] "r"(tdi)
                     : "memory");
#else
    probex_store_le32(tdi, low);
    tdi[4] = (uint8_t)high;
    tdi[5] = (uint8_t)(high >> 8);
#endif
}


PROBER_DEBUG_RAMFUNC
static uint32_t dmi_default_additional_idle_cycles(void)
{
    return dtm_dmi_additional_idle_cycles();
}

PROBER_DEBUG_RAMFUNC
static probex_status_t validate_polled_status(const uint8_t tdo[6], uint32_t busy_mask, uint32_t error_mask, bool *busy, uint32_t *poll_value)
{
    uint32_t value;
    probex_status_t status = stream_complete_response_fast(tdo[0] & 0x03U);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    value = unpack_stream_u32(tdo);
    if (poll_value != NULL) {
        *poll_value = value;
    }
    *busy = (value & busy_mask) != 0U;
    if (!*busy && ((value & error_mask) != 0U)) {
        return PROBER_STATUS_IO_FAULT;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t finish_polled_stream(const uint8_t nop_tdi[6], uint32_t poll_idle_cycles, uint32_t busy_mask, uint32_t error_mask, uint32_t *poll_value)
{
    uint8_t tdo[6] __attribute__((aligned(4)));
    bool busy;
    probex_status_t status;

    if (!stream_scan_41(nop_tdi, tdo, poll_idle_cycles)) {
        return dtm_scan_failure_status();
    }
    status = validate_polled_status(tdo, busy_mask, error_mask, &busy, poll_value);
    if ((status == PROBER_STATUS_OK) && busy) {
        status = PROBER_STATUS_INTERNAL_FAULT;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t poll_stream_completion(const uint8_t poll_tdi[6], uint32_t poll_idle_cycles, uint32_t busy_mask, uint32_t error_mask,
                                              uint32_t poll_limit, uint32_t *total_poll_count, uint32_t *poll_value)
{
    uint8_t tdo[6] __attribute__((aligned(4)));
    uint32_t poll;
    bool busy;
    probex_status_t status;

    for (poll = 0U; poll < poll_limit; ++poll) {
        if (!stream_scan_41(poll_tdi, tdo, poll_idle_cycles)) {
            return dtm_scan_failure_status();
        }
        ++*total_poll_count;
        status = validate_polled_status(tdo, busy_mask, error_mask, &busy, poll_value);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (!busy) {
            return PROBER_STATUS_OK;
        }
    }

    /* A poll remains outstanding. Clear sticky status only; this does not
     * cancel that poll or prove that the target command stopped. */
    status = dtm_reset_dmi_pipeline(NULL);
    return (status == PROBER_STATUS_OK) ? PROBER_STATUS_TIMEOUT : status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_write_data_window(uint32_t data_address, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3)
{
    uint8_t tdi[6] __attribute__((aligned(4)));
    uint8_t response;
    uint32_t idle_cycles;
    uint32_t words[4] = { w0, w1, w2, w3 };
    uint8_t index;
    probex_status_t status = dtm_discover_dtm();

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if ((data_address > UINT32_MAX - 3U) || !dtm_address_is_valid(data_address + 3U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    idle_cycles = dmi_bulk_data_idle(dmi_default_additional_idle_cycles());

    for (index = 0U; index < 4U; ++index) {
        pack_stream_request(tdi, RISCV_DMI_OP_WRITE, data_address + index, words[index]);
        if (!stream_scan_41_status(tdi, &response, idle_cycles)) {
            return dtm_scan_failure_status();
        }
        if (index != 0U) {
            status = dtm_stream_complete_response(response);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
        }
    }
    tdi[0] = 0U;
    tdi[1] = 0U;
    tdi[2] = 0U;
    tdi[3] = 0U;
    tdi[4] = 0U;
    tdi[5] = 0U;

    if (!stream_scan_41_status(tdi, &response, 0U)) {
        return dtm_scan_failure_status();
    }
    return dtm_stream_complete_response(response);
}

/* Retain a bound scanner throughout a four-register ProgBuf stream. The
 * packed ABI avoids a six-byte request/response round trip on every DATA and
 * ABSTRACTCS scan. Backends without it retain the byte scanner. */
typedef struct polled_data4_stream {
    debug_transport_dmi_stream_t stream;
    jtag_dmi_scan_data_packed_fn_t packed_scanner;
    bool bound;
} polled_data4_stream_t;

static __attribute__((always_inline)) inline bool polled_data4_scan(const polled_data4_stream_t *stream, uint8_t operation, uint32_t address, uint32_t value,
                                                                    uint32_t idle_cycles, uint64_t *response)
{
    if (stream->packed_scanner != NULL) {
        return stream_scan_41_packed_data(&stream->stream, stream->packed_scanner, operation | (value << 2), (value >> 30) | (address << 2), idle_cycles,
                                          response);
    } else {
        uint8_t tdi[6] __attribute__((aligned(4)));
        uint8_t tdo[6] __attribute__((aligned(4)));

        pack_stream_request(tdi, operation, address, value);
        if (!stream_scan_41_selected(&stream->stream, stream->bound, tdi, tdo, idle_cycles)) {
            return false;
        }
        *response = (uint64_t)(tdo[0] & 3U) | ((uint64_t)unpack_stream_u32(tdo) << 2);
        return true;
    }
}

static inline bool polled_data4_scan_ack(const polled_data4_stream_t *stream, uint8_t operation, uint32_t address, uint32_t value, uint32_t idle_cycles,
                                         uint64_t *response)
{
    if (stream->bound && stream->stream.backend.scan_status_packed != NULL) {
        uint32_t status;
        if (!stream_scan_41_packed_status(&stream->stream, stream->stream.backend.scan_status_packed, operation | (value << 2), (value >> 30) | (address << 2),
                                          idle_cycles, &status)) {
            return false;
        }
        *response = status & 3U;
        return true;
    }
    return polled_data4_scan(stream, operation, address, value, idle_cycles, response);
}

PROBER_DEBUG_RAMFUNC
static probex_status_t validate_polled_data4_status(uint64_t response, uint32_t busy_mask, uint32_t error_mask, bool *busy)
{
    uint32_t value = (uint32_t)(response >> 2);
    probex_status_t status = stream_complete_response_fast(response & 3U);

    if (status != PROBER_STATUS_OK) {
        return status;
    }
    *busy = (value & busy_mask) != 0U;
    return (!*busy && ((value & error_mask) != 0U)) ? PROBER_STATUS_IO_FAULT : PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t poll_data4_completion(const polled_data4_stream_t *stream, uint32_t poll_address, uint32_t idle_cycles, uint32_t busy_mask,
                                             uint32_t error_mask, uint32_t poll_limit, uint32_t *total_poll_count)
{
    uint32_t poll;
    probex_status_t status;

    for (poll = 0U; poll < poll_limit; ++poll) {
        uint64_t response;
        bool busy;

        if (!polled_data4_scan(stream, RISCV_DMI_OP_READ, poll_address, 0U, idle_cycles, &response)) {
            return dtm_scan_failure_status();
        }
        ++*total_poll_count;
        status = validate_polled_data4_status(response, busy_mask, error_mask, &busy);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (!busy) {
            return PROBER_STATUS_OK;
        }
    }
    /* As in the byte stream, dmireset clears sticky status, not the pending
     * poll. TIMEOUT leaves completion of the target command uncertain. */
    status = dtm_reset_dmi_pipeline(NULL);
    return (status == PROBER_STATUS_OK) ? PROBER_STATUS_TIMEOUT : status;
}

/* At 25 MHz JTAG, the first ABSTRACTCS reply changes from BUSY to ready
 * between 5 and 6 us after DATA3. Keep the same checked poll, but start it
 * halfway through that interval. The Core1 clock is read once per stream. */
static inline void data4_trigger_delay(uint8_t delay_us, uint32_t half_us_cycles)
{
    if (half_us_cycles != 0U) {
        uint32_t start, now;
        debug_transport_delay_us(5U);
        start = probex_pal_cycles32_now();
        do {
            now = probex_pal_cycles32_now();
        } while ((uint32_t)(now - start) < half_us_cycles);
    } else if (delay_us != 0U) {
        debug_transport_delay_us(delay_us);
    }
}

static inline void data4_stream_idle_cycles(uint32_t *data_idle, uint32_t *trigger_idle, uint32_t *poll_idle)
{
    *poll_idle = dmi_default_additional_idle_cycles();
    *data_idle = dmi_bulk_data_idle(*poll_idle);
    *trigger_idle = *data_idle;
}

PROBER_DEBUG_RAMFUNC
static probex_status_t finish_data4_stream(const polled_data4_stream_t *stream, uint32_t idle_cycles, uint32_t busy_mask, uint32_t error_mask)
{
    uint64_t response;
    bool busy;
    probex_status_t status;

    if (!polled_data4_scan(stream, RISCV_DMI_OP_NOP, 0U, 0U, idle_cycles, &response)) {
        return dtm_scan_failure_status();
    }
    status = validate_polled_data4_status(response, busy_mask, error_mask, &busy);
    return ((status == PROBER_STATUS_OK) && busy) ? PROBER_STATUS_INTERNAL_FAULT : status;
}




#if defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION) && (defined(PROBEX_JTAG_FRAME_DMA))
static probex_status_t board_progbuf_polled(
    uint32_t address, uint32_t poll_address, const uint8_t *write, uint8_t *read, size_t count,
    unsigned group_words, uint32_t idle, uint32_t busy_mask, uint32_t error_mask, uint32_t limit,
    uint32_t *poll_count, uint32_t *final_poll_value);
#endif

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_stream_write_data4_polled(uint32_t data_address, const uint8_t *data, size_t group_count, uint32_t poll_address,
                                                        uint32_t busy_mask, uint32_t error_mask, uint32_t poll_limit, bool poll_each_group,
                                                        uint8_t trigger_delay_us, uint32_t *poll_count)
{
    polled_data4_stream_t stream;
    uint64_t response;
    uint32_t data_idle_cycles;
    uint64_t irq_state = 0U;
    uint32_t trigger_idle_cycles;
    uint32_t poll_idle_cycles;
    uint32_t half_us_cycles = 0U;
    uint32_t total_poll_count = 0U;
    bool data_aligned;
    size_t group;
    probex_status_t status;

    if ((data == NULL) || (group_count == 0U) || (poll_limit == 0U) || (busy_mask == 0U) || (data_address > UINT32_MAX - 3U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (!dtm_address_is_valid(data_address) || !dtm_address_is_valid(data_address + 3U) || !dtm_address_is_valid(poll_address)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    data4_stream_idle_cycles(&data_idle_cycles, &trigger_idle_cycles, &poll_idle_cycles);
#if defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION) && (defined(PROBEX_JTAG_FRAME_DMA))
    if (poll_each_group && trigger_delay_us == 0U) {
        status = board_progbuf_polled(data_address, poll_address, data, NULL, group_count * 4U, 4U,
                                       trigger_idle_cycles, busy_mask, error_mask, poll_limit, poll_count, NULL);
        if (status != PROBER_STATUS_UNAVAILABLE) {
            return status;
        }
    }
#endif

    data_aligned = (((uintptr_t)data & (sizeof(uint32_t) - 1U)) == 0U);
    status = dtm_stream_backend_bind(&stream.stream, &stream.bound);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    stream.packed_scanner = stream_has_packed_data_scanner(&stream.stream, stream.bound) ? stream.stream.backend.scan_data_packed : NULL;
    irq_state = dmi_sampling_irq_save();

    for (group = 0U; group < group_count; ++group, data += 16U) {
        uint8_t index;

        for (index = 0U; index < 4U; ++index) {
            uint32_t value = load_stream_input_word_selected(&data[index * 4U], data_aligned);
            uint32_t idle_cycles = (index == 3U) ? trigger_idle_cycles : data_idle_cycles;

            /* DATA0 can return the preceding ABSTRACTCS value. Other
             * write responses require only the DMI operation status. */
            bool scan_ok = poll_each_group && group != 0U && index == 0U ?
                               polled_data4_scan(&stream, RISCV_DMI_OP_WRITE, data_address + index, value, idle_cycles, &response) :
                               polled_data4_scan_ack(&stream, RISCV_DMI_OP_WRITE, data_address + index, value, idle_cycles, &response);
            if (!scan_ok) {
                status = dtm_scan_failure_status();
                goto done;
            }
            if (poll_each_group && (group != 0U) && (index == 0U)) {
                bool busy;

                status = validate_polled_data4_status(response, busy_mask, error_mask, &busy);
                if ((status != PROBER_STATUS_OK) || busy) {
                    status = (status == PROBER_STATUS_OK) ? PROBER_STATUS_INTERNAL_FAULT : status;
                    goto done;
                }
            } else if ((index != 0U) || (!poll_each_group && (group != 0U))) {
                status = stream_complete_response_fast(response & 0x03U);
                if (status != PROBER_STATUS_OK) {
                    goto done;
                }
            }
        }
        data4_trigger_delay(trigger_delay_us, half_us_cycles);

        if (poll_each_group) {
            if (!polled_data4_scan_ack(&stream, RISCV_DMI_OP_READ, poll_address, 0U, poll_idle_cycles, &response)) {
                status = dtm_scan_failure_status();
                goto done;
            }
            status = stream_complete_response_fast(response & 0x03U);
            if (status != PROBER_STATUS_OK) {
                goto done;
            }
            status = poll_data4_completion(&stream, poll_address, poll_idle_cycles, busy_mask, error_mask, poll_limit, &total_poll_count);
            if (status != PROBER_STATUS_OK) {
                goto done;
            }
        }
    }

    if (!poll_each_group) {
        if (!polled_data4_scan(&stream, RISCV_DMI_OP_READ, poll_address, 0U, poll_idle_cycles, &response)) {
            status = dtm_scan_failure_status();
            goto done;
        }
        status = stream_complete_response_fast(response & 0x03U);
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
        status = poll_data4_completion(&stream, poll_address, poll_idle_cycles, busy_mask, error_mask, poll_limit, &total_poll_count);
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
    }

    status = finish_data4_stream(&stream, poll_idle_cycles, busy_mask, error_mask);
done:
    dmi_sampling_irq_restore(irq_state);
    if (poll_count != NULL) {
        *poll_count += total_poll_count;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_stream_read_data4_polled(uint32_t data_address, uint8_t *data, size_t group_count, uint32_t poll_address, uint32_t busy_mask,
                                                       uint32_t error_mask, uint32_t poll_limit, bool poll_each_group, uint8_t trigger_delay_us,
                                                       bool scalar_tail, uint32_t *poll_count)
{
    polled_data4_stream_t stream;
    uint64_t response;
    uint32_t data_idle_cycles;
    uint64_t irq_state = 0U;
    uint32_t trigger_idle_cycles;
    uint32_t poll_idle_cycles;
    uint32_t half_us_cycles = 0U;
    uint32_t total_poll_count = 0U;
    bool data_aligned;
    size_t group;
    probex_status_t status;

    if ((data == NULL) || (group_count == 0U) || (poll_limit == 0U) || (busy_mask == 0U) || (data_address > UINT32_MAX - 3U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (!dtm_address_is_valid(data_address) || !dtm_address_is_valid(data_address + 3U) || !dtm_address_is_valid(poll_address)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    data4_stream_idle_cycles(&data_idle_cycles, &trigger_idle_cycles, &poll_idle_cycles);
#if defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION) && (defined(PROBEX_JTAG_FRAME_DMA))
    if (poll_each_group && trigger_delay_us == 0U) {
        status = board_progbuf_polled(data_address, poll_address, NULL, data, group_count * 4U, 4U,
                                       trigger_idle_cycles, busy_mask, error_mask, poll_limit, poll_count, NULL);
        if (status != PROBER_STATUS_UNAVAILABLE) {
            return status;
        }
    }
#endif
    (void)scalar_tail;

    status = dtm_stream_backend_bind(&stream.stream, &stream.bound);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    stream.packed_scanner = stream_has_packed_data_scanner(&stream.stream, stream.bound) ? stream.stream.backend.scan_data_packed : NULL;
    data_aligned = (((uintptr_t)data & (sizeof(uint32_t) - 1U)) == 0U);
    irq_state = dmi_sampling_irq_save();

    for (group = 0U; group < group_count; ++group) {
        uint8_t index;

        for (index = 0U; index < 4U; ++index) {
            uint32_t idle_cycles = (index == 3U) ? trigger_idle_cycles : data_idle_cycles;

            if (!polled_data4_scan(&stream, RISCV_DMI_OP_READ, data_address + index, 0U, idle_cycles, &response)) {
                status = dtm_scan_failure_status();
                goto done;
            }
            if (poll_each_group && (group != 0U) && (index == 0U)) {
                bool busy;

                status = validate_polled_data4_status(response, busy_mask, error_mask, &busy);
                if ((status != PROBER_STATUS_OK) || busy) {
                    status = (status == PROBER_STATUS_OK) ? PROBER_STATUS_INTERNAL_FAULT : status;
                    goto done;
                }
            } else if (index != 0U) {
                status = stream_complete_response_fast(response & 0x03U);
                if (status != PROBER_STATUS_OK) {
                    goto done;
                }
                store_stream_output_word(&data[group * 16U + (index - 1U) * 4U], (uint32_t)(response >> 2), data_aligned);
            } else if (group != 0U) {
                status = stream_complete_response_fast(response & 0x03U);
                if (status != PROBER_STATUS_OK) {
                    goto done;
                }
                store_stream_output_word(&data[group * 16U - 4U], (uint32_t)(response >> 2), data_aligned);
            }
        }
        data4_trigger_delay(trigger_delay_us, half_us_cycles);

        if (poll_each_group) {
            if (!polled_data4_scan(&stream, RISCV_DMI_OP_READ, poll_address, 0U, poll_idle_cycles, &response)) {
                status = dtm_scan_failure_status();
                goto done;
            }
            status = stream_complete_response_fast(response & 0x03U);
            if (status != PROBER_STATUS_OK) {
                goto done;
            }
            store_stream_output_word(&data[group * 16U + 12U], (uint32_t)(response >> 2), data_aligned);
            status = poll_data4_completion(&stream, poll_address, poll_idle_cycles, busy_mask, error_mask, poll_limit, &total_poll_count);
            if (status != PROBER_STATUS_OK) {
                goto done;
            }
        }
    }

    if (!poll_each_group) {
        if (!polled_data4_scan(&stream, RISCV_DMI_OP_READ, poll_address, 0U, poll_idle_cycles, &response)) {
            status = dtm_scan_failure_status();
            goto done;
        }
        status = stream_complete_response_fast(response & 0x03U);
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
        store_stream_output_word(&data[group_count * 16U - 4U], (uint32_t)(response >> 2), data_aligned);
        status = poll_data4_completion(&stream, poll_address, poll_idle_cycles, busy_mask, error_mask, poll_limit, &total_poll_count);
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
    }

    status = finish_data4_stream(&stream, poll_idle_cycles, busy_mask, error_mask);
done:
    dmi_sampling_irq_restore(irq_state);
    if (poll_count != NULL) {
        *poll_count += total_poll_count;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
static __attribute__((always_inline)) inline uint32_t stream_write32_scan_packed(const debug_transport_dmi_stream_t *stream,
                                                                                 jtag_dmi_scan_status_packed_fn_t scanner, uint32_t address, uint32_t value,
                                                                                 uint32_t additional_idle_cycles)
{
    uint32_t request_low;
    uint32_t request_high;
    uint32_t packed_response;

    pack_stream_request_words(&request_low, &request_high, RISCV_DMI_OP_WRITE, address, value);
    packed_response = debug_transport_dmi_stream_scan_status_packed_bound_fast_inline(stream, scanner, request_low, request_high, additional_idle_cycles);
    if ((packed_response & (1U << 2)) == 0U) {
        return 0U;
    }
    return packed_response;
}

#if UINTPTR_MAX == UINT32_MAX
_Static_assert(offsetof(debug_transport_dmi_stream_t, drive_generation) == 36U && offsetof(debug_transport_dmi_stream_t, emergency_disabled) == 40U &&
                   offsetof(debug_transport_dmi_stream_t, drive_generation_source) == 44U,
               "JTAG burst guard layout changed");
#endif

static probex_status_t jtag_dmi_burst_result(uint64_t result, size_t *completed)
{
    const uint32_t response = (uint32_t)(result >> 32U);
    *completed = (uint32_t)result;
    if (response != 0U) {
        return response == 4U ? dtm_scan_failure_status() : stream_validate_response_fast(response);
    }
    return PROBER_STATUS_OK;
}

static probex_status_t jtag_dmi_burst(const uint8_t *write_data, uint8_t *read_data, size_t count, uint32_t high, uint32_t idle,
                                     const debug_transport_dmi_stream_t *stream, size_t *completed)
{
    /* The Lite backend batches and checks the transport guard internally. */
    return jtag_dmi_burst_result(stream->backend.burst(write_data, read_data, count, high, idle, stream, NULL, 0U), completed);
}

#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
static __attribute__((always_inline)) inline probex_status_t finish_sba_write_tail(const uint64_t rx[2], size_t *accepted, uint32_t *trailing_sbcs)
{
    probex_status_t status = stream_validate_response_fast((uint8_t)(rx[0] & 3U));
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    ++*accepted;
    uint32_t sbcs = (uint32_t)(rx[1] >> 2U);
    uint8_t response = (uint8_t)(rx[1] & 3U);
    status = response == RISCV_DTM_DMI_RESPONSE_BUSY ?
        dtm_drain_busy_dmi(&response, &sbcs) : stream_complete_response_fast(response);
    if (status == PROBER_STATUS_OK) {
        *trailing_sbcs = sbcs;
    }
    return status;
}

#ifdef PROBEX_CJTAG_FRAME_SCAN
PROBER_DEBUG_RAMFUNC
probex_status_t dtm_cjtag_control(const uint64_t *tx, uint64_t *rx, unsigned count)
{
    const debug_transport_status_t link = debug_transport_get_status();
    if (link.type != DEBUG_TRANSPORT_CJTAG_GPIO || !dtm_fixed_dmi_scanner_eligible()) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    const unsigned idle = dtm_dmi_additional_idle_cycles();
    if (idle > 18U || count < 2U || count > 18U || tx[count - 1U]) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    const probex_status_t selected = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (selected != PROBER_STATUS_OK) {
        return selected;
    }
    if (!probex_board_cjtag_sba_control(tx, rx, count, idle)) {
        return dtm_scan_failure_status();
    }
    for (unsigned i = 0; i < count; ++i) {
        probex_status_t status = stream_validate_response_fast((uint8_t)(rx[i] & 3U));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    return PROBER_STATUS_OK;
}
#endif

static inline bool frame_control_available(debug_transport_status_t transport, unsigned idle)
{
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        return idle <= 18U;
    }
#endif
    return transport.type == DEBUG_TRANSPORT_JTAG_GPIO && idle <= 32U;
}

static inline bool frame_control(debug_transport_status_t transport, const uint64_t *tx, uint64_t *rx,
                                 unsigned count, unsigned idle)
{
#ifdef PROBEX_CJTAG_FRAME_SCAN
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        return probex_board_cjtag_sba_control(tx, rx, count, idle);
    }
#endif
    return transport.type == DEBUG_TRANSPORT_JTAG_GPIO && probex_board_jtag_sba_control(tx, rx, count, idle);
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_sba_control(uint32_t address, bool write, uint32_t data, uint32_t *read)
{
    const debug_transport_status_t transport = debug_transport_get_status();
    if (!dtm_fixed_dmi_scanner_eligible() || !dtm_address_is_valid(address)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    unsigned idle = dtm_dmi_additional_idle_cycles();
    if (!frame_control_available(transport, idle)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    probex_status_t status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    uint64_t tx[3] = { 0U }, rx[3];
    unsigned count = 0U;
    if (write) {
        tx[count++] = ((uint64_t)address << 34U) | ((uint64_t)data << 2U) | RISCV_DMI_OP_WRITE;
    }
    if (read != NULL) {
        tx[count++] = ((uint64_t)address << 34U) | RISCV_DMI_OP_READ;
    }
    ++count;
    if (!frame_control(transport, tx, rx, count, idle)) {
        return dtm_scan_failure_status();
    }
    for (unsigned i = 1; i < count; ++i) {
        status = stream_validate_response_fast((uint8_t)(rx[i] & 3U));
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    if (read != NULL) {
        *read = (uint32_t)(rx[count - 1U] >> 2U);
    }
    return PROBER_STATUS_OK;
}
#endif

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_stream_write32(uint32_t address, const uint8_t *data, size_t word_count)
{
    size_t accepted_words;

    return riscv_dtm_dmi_stream_write32_progress(address, data, word_count, &accepted_words, NULL);
}


PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_stream_write32_progress(uint32_t address, const uint8_t *data, size_t word_count,
                                                      size_t *accepted_words, uint32_t *trailing_sbcs)
{
#ifndef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    (void)trailing_sbcs;
#endif
    debug_transport_dmi_stream_t stream;
    uint8_t tdi[6] __attribute__((aligned(4)));
    uint8_t response;
    uint32_t idle_cycles;
    bool data_aligned;
    bool stream_bound;
    bool packed_status;
    bool packed_word_status;
    jtag_dmi_scan_status_packed_fn_t packed_status_scanner;
    jtag_dmi_scan_status_packed_word_fn_t packed_word_status_scanner;
    probex_status_t status;
    size_t accepted = 0U;
    size_t word;
    uint32_t request_high_base;

    if (accepted_words != NULL) {
        *accepted_words = 0U;
    }
    if ((data == NULL) || (word_count == 0U) || (accepted_words == NULL)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (!dtm_address_is_valid(address)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    status = dtm_stream_backend_bind(&stream, &stream_bound);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    packed_status = stream_has_packed_status_scanner(&stream, stream_bound);
    packed_status_scanner = packed_status ? stream.backend.scan_status_packed : NULL;
    idle_cycles = dtm_dmi_additional_idle_cycles();
    if (address == RISCV_DMI_SBDATA0) {
        idle_cycles = dmi_bulk_data_idle(idle_cycles);
    }
    data_aligned = (((uintptr_t)data & (sizeof(uint32_t) - 1U)) == 0U);
    packed_word_status = packed_status && data_aligned && (stream.backend.scan_status_packed_word != NULL);
    packed_word_status_scanner = packed_word_status ? stream.backend.scan_status_packed_word : NULL;
    request_high_base = (address & 0x7FU) << 2;
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
    const debug_transport_status_t transport = debug_transport_get_status();
    bool use_burst = word_count >= 16U;
#ifdef PROBEX_JTAG_FRAME_DMA
    /* The frame backend applies the negotiated rate's idle floor. Only
     * lower the threshold for a bound packet with a checked SBCS tail. */
    use_burst |= word_count >= RISCV_DTM_SBA_PACKET_DMA_WORDS && trailing_sbcs != NULL &&
                 riscv_dtm_packed_scope_active();
#endif
    if (packed_word_status && stream.backend.burst != NULL && address == 0x3cU && use_burst &&
        frame_control_available(transport, idle_cycles)) {
        size_t captured;
        uint64_t rx[2];
        bool combined_tail = false;
            status = jtag_dmi_burst(data, NULL, word_count, request_high_base, idle_cycles, &stream, &captured);
        accepted = captured == 0U ? 0U : captured - 1U;
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
        if (trailing_sbcs != NULL) {
            /* Confirm the last store while posting an SBCS read. The next
             * scan receives its reply, so the committed prefix still depends
             * on both DMI acknowledgement and the system-bus status. */
            const uint64_t tx[2] = { ((uint64_t)RISCV_DMI_SBCS << 34U) | RISCV_DMI_OP_READ, 0U };
            if (!combined_tail && (!debug_transport_dmi_stream_bound_guard_fast_inline(&stream) ||
                !frame_control(transport, tx, rx, 2U, idle_cycles))) {
                status = dtm_scan_failure_status();
                goto done;
            }
            status = finish_sba_write_tail(rx, &accepted, trailing_sbcs);
            goto done;
        }
    } else
#endif
#if defined(PROBEX_JTAG_FRAME_DMA) || defined(PROBEX_PLB_DMA)
    if (packed_status && stream.backend.burst != NULL && address == RISCV_DMI_SBDATA0 &&
        (debug_transport_get_status().type == DEBUG_TRANSPORT_JTAG_GPIO ||
         debug_transport_get_status().type == DEBUG_TRANSPORT_CJTAG_GPIO) && dtm_rtt_use_dma_burst(word_count)) {
        size_t captured;
        status = jtag_dmi_burst(data, NULL, word_count, request_high_base, idle_cycles, &stream, &captured);
        accepted = captured == 0U ? 0U : captured - 1U;
        if (status != PROBER_STATUS_OK) {
            goto done;
        }
    } else
#endif
    if (packed_word_status) {
        uint32_t packed_response =
            debug_transport_dmi_stream_scan_status_packed_word_bound_fast_inline(&stream, packed_word_status_scanner, data, request_high_base, idle_cycles);

        if ((packed_response & (1U << 2)) == 0U) {
            status = dtm_scan_failure_status();
            goto done;
        }
        if (word_count > 1U && stream.backend.burst != NULL && dtm_rtt_use_dma_burst(word_count)) {
            status = jtag_dmi_burst(&data[4], NULL, word_count - 1U, request_high_base, idle_cycles, &stream, &accepted);
            if (status != PROBER_STATUS_OK) {
                goto done;
            }
        } else
            for (word = 1U; word < word_count; ++word) {
                data += 4U;
                packed_response = debug_transport_dmi_stream_scan_status_packed_word_bound_fast_inline(&stream, packed_word_status_scanner, data,
                                                                                                       request_high_base, idle_cycles);

                if ((packed_response & (1U << 2)) == 0U) {
                    status = dtm_scan_failure_status();
                    goto done;
                }
                if ((packed_response & 0x03U) != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
                    status = dtm_stream_complete_response((uint8_t)(packed_response & 0x03U));
                    goto done;
                }
                ++accepted;
            }
    } else if (packed_status) {
        if (data_aligned) {
            uint32_t value = load_stream_input_word_aligned(data);
            uint32_t packed_response;

            packed_response = stream_write32_scan_packed(&stream, packed_status_scanner, address, value, idle_cycles);
            if (packed_response == 0U) {
                status = dtm_scan_failure_status();
                goto done;
            }
            for (word = 1U; word < word_count; ++word) {
                data += 4U;
                value = load_stream_input_word_aligned(data);
                packed_response = stream_write32_scan_packed(&stream, packed_status_scanner, address, value, idle_cycles);
                if (packed_response == 0U) {
                    status = dtm_scan_failure_status();
                    goto done;
                }
                if ((packed_response & 0x03U) != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
                    status = dtm_stream_complete_response((uint8_t)(packed_response & 0x03U));
                    goto done;
                }
                ++accepted;
            }
        } else {
            uint32_t value = load_stream_input_word_unaligned(data);
            uint32_t packed_response;

            packed_response = stream_write32_scan_packed(&stream, packed_status_scanner, address, value, idle_cycles);
            if (packed_response == 0U) {
                status = dtm_scan_failure_status();
                goto done;
            }
            for (word = 1U; word < word_count; ++word) {
                data += 4U;
                value = load_stream_input_word_unaligned(data);
                packed_response = stream_write32_scan_packed(&stream, packed_status_scanner, address, value, idle_cycles);
                if (packed_response == 0U) {
                    status = dtm_scan_failure_status();
                    goto done;
                }
                if ((packed_response & 0x03U) != RISCV_DTM_DMI_RESPONSE_SUCCESS) {
                    status = dtm_stream_complete_response((uint8_t)(packed_response & 0x03U));
                    goto done;
                }
                ++accepted;
            }
        }
    } else if (data_aligned) {
        for (word = 0U; word < word_count; ++word, data += 4U) {
            uint32_t value = load_stream_input_word_aligned(data);

            pack_stream_request(tdi, RISCV_DMI_OP_WRITE, address, value);
            if (!stream_scan_41_status_selected(&stream, stream_bound, tdi, &response, idle_cycles)) {
                status = dtm_scan_failure_status();
                goto done;
            }
            if (word != 0U) {
                status = stream_validate_response_fast(response);
                if (status != PROBER_STATUS_OK) {
                    goto done;
                }
                ++accepted;
            }
        }
    } else {
        for (word = 0U; word < word_count; ++word, data += 4U) {
            uint32_t value = load_stream_input_word_unaligned(data);

            pack_stream_request(tdi, RISCV_DMI_OP_WRITE, address, value);
            if (!stream_scan_41_status_selected(&stream, stream_bound, tdi, &response, idle_cycles)) {
                status = dtm_scan_failure_status();
                goto done;
            }
            if (word != 0U) {
                status = stream_validate_response_fast(response);
                if (status != PROBER_STATUS_OK) {
                    goto done;
                }
                ++accepted;
            }
        }
    }

    if (packed_status) {
        uint32_t packed_response;

        if (!stream_scan_41_packed_status(&stream, packed_status_scanner, 0U, 0U, 0U, &packed_response)) {
            status = dtm_scan_failure_status();
            goto done;
        }
        response = (uint8_t)(packed_response & 0x03U);
    } else {
        tdi[0] = 0U;
        tdi[1] = 0U;
        tdi[2] = 0U;
        tdi[3] = 0U;
        tdi[4] = 0U;
        tdi[5] = 0U;
        if (!stream_scan_41_status_selected(&stream, stream_bound, tdi, &response, 0U)) {
            status = dtm_scan_failure_status();
            goto done;
        }
    }
    status = stream_validate_response_fast(response);
    if (status == PROBER_STATUS_OK) {
        ++accepted;
        stream_publish_success_response();
    }
done:
    *accepted_words = accepted;
    return status;
}

PROBER_DEBUG_RAMFUNC
probex_status_t riscv_dtm_dmi_read_data_window(uint32_t data_base, uint32_t *r0, uint32_t *r1, uint32_t *r2, uint32_t *r3)
{
    uint8_t tdi[6] __attribute__((aligned(4))) = { 0U };
    uint8_t tdo[6] __attribute__((aligned(4)));
    uint32_t idle_cycles;
    probex_status_t status;
    uint32_t addrs[4] = { data_base, data_base + 1U, data_base + 2U, data_base + 3U };
    uint8_t idx;

    if ((r0 == NULL) || (r1 == NULL) || (r2 == NULL) || (r3 == NULL)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
        return PROBER_STATUS_UNAVAILABLE;
    }

    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    idle_cycles = dmi_bulk_data_idle(dtm_dmi_additional_idle_cycles());
    if (g_dtm_progbuf_finish_idle_floor != 0U && idle_cycles < 13U
#if defined(PROBEX_CJTAG_FRAME_SCAN)
        && debug_transport_get_status().type != DEBUG_TRANSPORT_CJTAG_GPIO
#endif
    ) {
        idle_cycles = 13U;
    }
    for (idx = 0U; idx < 4U; ++idx) {
        uint32_t addr = addrs[idx];

        tdi[0] = RISCV_DMI_OP_READ;
        tdi[4] = (uint8_t)(addr << 2);
        tdi[5] = (uint8_t)(addr >> 6);
        if (!stream_scan_41(tdi, tdo, idle_cycles)) {
            return dtm_scan_failure_status();
        }
        if (idx != 0U) {
            uint32_t value;

            status = stream_complete_response_fast(tdo[0] & 0x03U);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            value =
                ((uint32_t)tdo[0] >> 2) | ((uint32_t)tdo[1] << 6) | ((uint32_t)tdo[2] << 14) | ((uint32_t)tdo[3] << 22) | ((uint32_t)(tdo[4] & 0x03U) << 30);
            switch (idx) {
            case 1U:
                *r0 = value;
                break;
            case 2U:
                *r1 = value;
                break;
            case 3U:
                *r2 = value;
                break;
            }
        }
    }
    /* NOP scan captures the last pipelined response. */
    tdi[0] = 0U;
    tdi[1] = 0U;
    tdi[2] = 0U;
    tdi[3] = 0U;
    tdi[4] = 0U;
    tdi[5] = 0U;

    if (!stream_scan_41(tdi, tdo, 0U)) {
        return dtm_scan_failure_status();
    }
    status = stream_complete_response_fast(tdo[0] & 0x03U);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    *r3 = ((uint32_t)tdo[0] >> 2) | ((uint32_t)tdo[1] << 6) | ((uint32_t)tdo[2] << 14) | ((uint32_t)tdo[3] << 22) | ((uint32_t)(tdo[4] & 0x03U) << 30);
    return PROBER_STATUS_OK;
}

static __attribute__((always_inline)) inline bool
stream_scan_sba_read_fenced(const debug_transport_dmi_stream_t *stream, bool whole_frame, bool worker_frame,
                            const uint8_t tdi[6], uint8_t tdo[6], uint32_t idle)
{
    if (whole_frame) {
        /* The bound RTT scope is already in Idle. On failure the common
         * stream error path handles recovery, without replaying this frame. */
        return debug_transport_dmi_stream_bound_guard_fast_inline(stream) && jtag_gpio_rtt_read_sba(tdo, idle);
    }
    if (worker_frame) {
        /* The generic TAP path contributes two more idle clocks. Keep that
         * margin while sending the complete frame in one worker job. */
        return stream_scan_41_selected(stream, true, tdi, tdo, idle + 2U);
    }
    return stream_scan_41_conservative(tdi, tdo, idle);
}

PROBER_DEBUG_RAMFUNC
void riscv_dtm_rtt_sba_tail(bool enabled)
{
    g_dtm_rtt_sba_tail = enabled;
}

static PROBER_DEBUG_RAMFUNC probex_status_t
dtm_dmi_stream_read32(uint32_t address, uint8_t *data, size_t word_count, uint32_t *trailing_sbcs,
                      bool sba_ready, bool repeatable_ram)
{
    debug_transport_dmi_stream_t stream;
    uint8_t tdi[6] __attribute__((aligned(4))) = { 0U };
    uint8_t tdo[6] __attribute__((aligned(4)));
    uint32_t idle_cycles;
    bool data_aligned;
    bool fence_initial_data_responses;
    bool fence_final_data_response;
    bool stream_bound;
    bool packed_data;
    jtag_dmi_scan_data_packed_fn_t packed_data_scanner;
    uint32_t request_low;
    uint32_t request_high;
    uint64_t packed_response;
    probex_status_t status;
    size_t protected_response_count;
    size_t word;

    if ((data == NULL) || (word_count == 0U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    const debug_transport_status_t transport = debug_transport_get_status();
    const bool rtt_jtag_short = g_dtm_rtt_dmi_bound && g_dtm.info.version == RISCV_DTM_VERSION_1 &&
        address == 0x3cU && word_count <= 63U &&
        transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
    if (!rtt_jtag_short) {
        status = dtm_discover_dtm();
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
            return PROBER_STATUS_UNAVAILABLE;
        }
        if (!dtm_address_is_valid(address)) {
            return PROBER_STATUS_INVALID_ARGUMENT;
        }
        status = dtm_select_ir(RISCV_JTAG_IR_DMI);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    } else if (probex_transport_protocol_reset_pending()) {
        return PROBER_STATUS_CANCELLED;
    } else {
        /* The bound scope established the DMI IR and address width. */
        ++g_dtm_activity_epoch;
    }
    status = dtm_stream_backend_bind(&stream, &stream_bound);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    packed_data = stream_has_packed_data_scanner(&stream, stream_bound);
    packed_data_scanner = packed_data ? stream.backend.scan_data_packed : NULL;
    idle_cycles = rtt_jtag_short ? g_dtm_rtt_dmi_idle : dtm_dmi_additional_idle_cycles();
    data_aligned = (((uintptr_t)data & (sizeof(uint32_t) - 1U)) == 0U);
    /* Only the local copy may acquire the RAM-only callback. The shared
     * backend is also used by DMI writes and fixed-address sampling. */
    const bool ram_burst = repeatable_ram && address == RISCV_DMI_SBDATA0 && packed_data &&
                           transport.type == DEBUG_TRANSPORT_JTAG_GPIO && transport.clock_hz >= 8000000U;
    if (ram_burst) {
        stream.backend.burst = probex_wire_jtag_sba_burst;
    }
    /* At 20 MHz four-wire JTAG also needs the conservative scanner at the
     * transition from the first SBDATA0 request to the response burst. */
    const uint32_t gpio_clock = dmi_gpio_clock(transport);
    fence_initial_data_responses = gpio_clock >= RISCV_DMI_FIRST_RESPONSE_FENCE_MIN_HZ ||
        (transport.type == DEBUG_TRANSPORT_JTAG_GPIO && gpio_clock == 20000000U);
#ifdef PROBEX_CJTAG_FRAME_SCAN

    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO && gpio_clock > 30000000U &&
        address == RISCV_DMI_SBDATA0 && packed_data && stream.backend.burst != NULL) {
        fence_initial_data_responses = false;
    }
#endif
    fence_final_data_response = transport.clock_hz == RISCV_DMI_FINAL_RESPONSE_FENCE_HZ;
    tdi[0] = RISCV_DMI_OP_READ;
    tdi[4] = (uint8_t)(address << 2);
    tdi[5] = (uint8_t)(address >> 6);
    pack_stream_request_words(&request_low, &request_high, RISCV_DMI_OP_READ, address, 0U);


    if (address == 0x3cU) {
        idle_cycles = dmi_bulk_data_idle(idle_cycles);
#ifdef PROBEX_JTAG_SBA_READ_GUARD_30MHZ
        /* Give read-on-data extra turnaround before capturing the next response. */
        if (!rtt_jtag_short && transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
            transport.clock_hz == 30000000U)
            idle_cycles += PROBEX_JTAG_SBA_READ_GUARD_30MHZ;
#endif
    }
#if defined(PROBEX_JTAG_SBA_READ_CONTINUATION) || defined(PROBEX_JTAG_FRAME_DMA)
    bool checked_read = transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    checked_read |= transport.type == DEBUG_TRANSPORT_CJTAG_GPIO;
#endif
#endif
#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
    bool burst_output_aligned = data_aligned;
#ifdef PROBEX_PLB_DMA
    /* P5 stages unaligned payloads in noncacheable SRAM in either direction. */
    burst_output_aligned |= address == RISCV_DMI_SBDATA0 && transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
#endif
#ifdef PROBEX_JTAG_SBA_DIRECT_TX

    burst_output_aligned |= address == 0x3cU && transport.type == DEBUG_TRANSPORT_JTAG_GPIO &&
                            ((uintptr_t)data & 1U) == 0U;
#endif
#if defined(PROBEX_CJTAG_FRAME_SCAN)
    burst_output_aligned |= address == RISCV_DMI_SBDATA0 && transport.type == DEBUG_TRANSPORT_CJTAG_GPIO;
#endif
#ifdef PROBEX_JTAG_FRAME_DMA
    burst_output_aligned |= address == RISCV_DMI_SBDATA0 && transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
#endif
    /* Prime the verified prefetched word before the bulk SBDATA0 scans. */
    if (sba_ready && checked_read &&
        burst_output_aligned && packed_data && stream.backend.burst != NULL && idle_cycles <= 21U && word_count >= 16U &&
        dtm_rtt_use_dma_burst(word_count)) {
        fence_initial_data_responses = false;
    }
#else
    (void)sba_ready;
#endif
    const bool whole_fenced_frame = rtt_jtag_short && stream_bound && idle_cycles <= 18U;
    bool worker_fenced_frame = false;
#ifdef PROBEX_JTAG_FRAME_DMA
    /* A short descriptor read needs the protected responses but not a
     * separate six-channel raw scan. Keep the extra two clocks. */
    worker_fenced_frame = stream_bound && stream.backend.scan_data != NULL && idle_cycles <= 32U &&
        transport.type == DEBUG_TRANSPORT_JTAG_GPIO && address == RISCV_DMI_SBDATA0;
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
    /* Keep each protected DR41 intact, including the two guard clocks.
     * A generic TAP walk would arm a full scan for every state change. */
    worker_fenced_frame |= stream_bound && stream.backend.scan_data != NULL && idle_cycles <= 16U &&
        transport.type == DEBUG_TRANSPORT_CJTAG_GPIO && address == RISCV_DMI_SBDATA0;
#endif
    protected_response_count = 0U;
    if (fence_initial_data_responses) {
        protected_response_count = word_count - 1U;
        if (protected_response_count > 3U) {
            protected_response_count = 3U;
        }
    }

    word = 1U;
    if (whole_fenced_frame && stream.backend.rtt_read != NULL && idle_cycles == 12U && protected_response_count == 3U) {
        const uint32_t response = stream.backend.rtt_read(&stream, data, word_count - 1U);
        if (response != 0U) {
            return response == 4U ? dtm_scan_failure_status() : stream_validate_response_fast((uint8_t)response);
        }
        word = word_count;
    } else if (stream_select_packed_data_path(packed_data)) {
        if (!stream_scan_41_packed_data(&stream, packed_data_scanner, request_low, request_high, idle_cycles, &packed_response)) {
            return dtm_scan_failure_status();
        }
        /* A sticky failure on the priming scan suppresses its request.
         * Do not launch a batch against an unprimed pipeline. */
        if (ram_burst && (packed_response & 3U)) {
            return stream_validate_response_fast((uint8_t)(packed_response & 3U));
        }
    } else if (!stream_scan_41_selected(&stream, stream_bound, tdi, tdo, idle_cycles)) {
        return dtm_scan_failure_status();
    }


    if (data_aligned) {
        for (; word <= protected_response_count; ++word) {
            if (!stream_scan_sba_read_fenced(&stream, whole_fenced_frame, worker_fenced_frame, tdi, tdo, idle_cycles)) {
                return dtm_scan_failure_status();
            }
            status = validate_and_unpack_stream_word_aligned(tdo, &data[(word - 1U) * 4U]);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
        }
        if (stream_select_packed_data_path(packed_data)) {
            if (word < word_count && stream.backend.burst != NULL && dtm_rtt_use_dma_burst(word_count)) {
                size_t completed;
                status = jtag_dmi_burst(NULL, &data[(word - 1U) * 4U], word_count - word, request_high, idle_cycles, &stream, &completed);
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
                word += completed;
            }
            for (; word < word_count; ++word) {
                if (!stream_scan_41_packed_data(&stream, packed_data_scanner, request_low, request_high, idle_cycles, &packed_response)) {
                    return dtm_scan_failure_status();
                }
                status = stream_validate_response_fast((uint8_t)(packed_response & 0x03U));
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
                store_stream_output_word(&data[(word - 1U) * 4U], (uint32_t)(packed_response >> 2), true);
            }
        } else {
            for (; word < word_count; ++word) {
                if (!stream_scan_41_selected(&stream, stream_bound, tdi, tdo, idle_cycles)) {
                    return dtm_scan_failure_status();
                }
                status = validate_and_unpack_stream_word_aligned(tdo, &data[(word - 1U) * 4U]);
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
            }
        }
    } else {
        for (; word <= protected_response_count; ++word) {
            if (!stream_scan_sba_read_fenced(&stream, whole_fenced_frame, worker_fenced_frame, tdi, tdo, idle_cycles)) {
                return dtm_scan_failure_status();
            }
            status = stream_validate_response_fast(tdo[0] & 0x03U);
            if (status != PROBER_STATUS_OK) {
                return status;
            }
            unpack_stream_word(tdo, &data[(word - 1U) * 4U]);
        }
        if (stream_select_packed_data_path(packed_data)) {
#if defined(PROBEX_PLB_DMA) && !defined(PROBEX_JTAG_SBA_READ_CONTINUATION)
            /* HPM5E31 stages both directions in aligned noncacheable SRAM. */
            const bool burst_output_aligned = address == RISCV_DMI_SBDATA0;
#endif
#if defined(PROBEX_JTAG_SBA_DIRECT_TX) || defined(PROBEX_JTAG_FRAME_DMA) || defined(PROBEX_PLB_DMA)
            const bool can_burst = burst_output_aligned;
#else
            /* C6 captures into its own aligned DMA buffer and stores the
             * words bytewise, including unaligned RTT reply payloads. */
            const bool can_burst = ram_burst;
#endif
            if (can_burst && word < word_count && stream.backend.burst != NULL && dtm_rtt_use_dma_burst(word_count)) {
                size_t completed;
                status = jtag_dmi_burst(NULL, &data[(word - 1U) * 4U], word_count - word, request_high, idle_cycles, &stream, &completed);
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
                word += completed;
            }
            for (; word < word_count; ++word) {
                if (!stream_scan_41_packed_data(&stream, packed_data_scanner, request_low, request_high, idle_cycles, &packed_response)) {
                    return dtm_scan_failure_status();
                }
                status = stream_validate_response_fast((uint8_t)(packed_response & 0x03U));
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
                store_stream_output_word(&data[(word - 1U) * 4U], (uint32_t)(packed_response >> 2), false);
            }
        } else {
            for (; word < word_count; ++word) {
                if (!stream_scan_41_selected(&stream, stream_bound, tdi, tdo, idle_cycles)) {
                    return dtm_scan_failure_status();
                }
                status = stream_validate_response_fast(tdo[0] & 0x03U);
                if (status != PROBER_STATUS_OK) {
                    return status;
                }
                unpack_stream_word(tdo, &data[(word - 1U) * 4U]);
            }
        }
    }

    bool query_sbcs = g_dtm_rtt_sba_tail && trailing_sbcs != NULL;
#ifdef PROBEX_JTAG_FRAME_DMA
    /* Issue SBCS while collecting the last bulk response, then drain it
     * with NOP. The caller still polls SBBUSY and checks sticky faults. */
    query_sbcs |= trailing_sbcs != NULL && address == RISCV_DMI_SBDATA0 && word_count >= 16U &&
                  checked_read && packed_data && stream.backend.burst != NULL;
#endif
    if (query_sbcs) {
        if (probex_transport_protocol_reset_pending()) {
            return PROBER_STATUS_CANCELLED;
        }
        if (transport.clock_hz <= 1000000U) {
            probex_watchdog_progress();
        }
    }
    /* Capture the final data response with the original scanner. RTT can
     * post a read-only SBCS query during this scan. A failed DMI capture
     * suppresses the new request. */
    const uint32_t tail_op = query_sbcs ? RISCV_DMI_OP_READ : RISCV_DMI_OP_NOP;
    const uint32_t tail_address = query_sbcs ? RISCV_DMI_SBCS << 2U : 0U;
    const uint32_t tail_idle = query_sbcs ? idle_cycles : 0U;
    if (fence_final_data_response || (fence_initial_data_responses && (word_count <= 3U))) {
        tdi[0] = (uint8_t)tail_op;
        tdi[4] = (uint8_t)tail_address;
        tdi[5] = 0U;
        if (!stream_scan_41_conservative(tdi, tdo, tail_idle)) {
            return dtm_scan_failure_status();
        }
        packed_data = false;
    } else if (stream_select_packed_data_path(packed_data)) {
        if (!stream_scan_41_packed_data(&stream, packed_data_scanner, tail_op, tail_address, tail_idle, &packed_response)) {
            return dtm_scan_failure_status();
        }
    } else {
        tdi[0] = (uint8_t)tail_op;
        tdi[4] = (uint8_t)tail_address;
        tdi[5] = 0U;
        if (!stream_scan_41_selected(&stream, stream_bound, tdi, tdo, tail_idle)) {
            return dtm_scan_failure_status();
        }
    }
    if (packed_data) {
        status = stream_validate_response_fast((uint8_t)(packed_response & 0x03U));
        if (status == PROBER_STATUS_OK) {
            store_stream_output_word(&data[(word_count - 1U) * 4U], (uint32_t)(packed_response >> 2), data_aligned);
        }
    } else if (data_aligned) {
        status = validate_and_unpack_stream_word_aligned(tdo, &data[(word_count - 1U) * 4U]);
    } else {
        status = stream_validate_response_fast(tdo[0] & 0x03U);
        if (status == PROBER_STATUS_OK) {
            unpack_stream_word(tdo, &data[(word_count - 1U) * 4U]);
        }
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (!query_sbcs) {
        stream_publish_success_response();
        return PROBER_STATUS_OK;
    }
    if (probex_transport_protocol_reset_pending()) {
        return PROBER_STATUS_CANCELLED;
    }

    uint8_t response;
    uint32_t sbcs;
    if (packed_data_scanner != NULL) {
        if (!stream_scan_41_packed_data(&stream, packed_data_scanner, 0U, 0U, 0U, &packed_response)) {
            return dtm_scan_failure_status();
        }
        response = (uint8_t)(packed_response & 3U);
        sbcs = (uint32_t)(packed_response >> 2U);
    } else {
        status = dtm_scan_dmi_selected(RISCV_DMI_OP_NOP, 0U, 0U, &response, &sbcs, 0U);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }
    /* BUSY on this capture belongs to the accepted SBCS read. Drain it
     * without replaying either the status read or the data request. */
    status = response == RISCV_DTM_DMI_RESPONSE_BUSY ? dtm_drain_busy_dmi(&response, &sbcs) : stream_complete_response_fast(response);
    if (status == PROBER_STATUS_OK) {
        *trailing_sbcs = sbcs;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC probex_status_t
riscv_dtm_dmi_stream_read32(uint32_t address, uint8_t *data, size_t word_count, uint32_t *trailing_sbcs, bool repeatable_ram)
{
    return dtm_dmi_stream_read32(address, data, word_count, trailing_sbcs, false, repeatable_ram);
}

#ifdef PROBEX_JTAG_SBA_READ_CONTINUATION
PROBER_DEBUG_RAMFUNC probex_status_t
riscv_dtm_dmi_continue_sba_read32(uint8_t *data, size_t word_count, uint32_t *trailing_sbcs)
{
    return dtm_dmi_stream_read32(0x3cU, data, word_count, trailing_sbcs, true, false);
}
#endif

#if defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION) && (defined(PROBEX_JTAG_FRAME_DMA))
static PROBER_DEBUG_RAMFUNC probex_status_t board_progbuf_polled(
    uint32_t address, uint32_t poll_address, const uint8_t *write, uint8_t *read, size_t count,
    unsigned group_words, uint32_t idle, uint32_t busy_mask, uint32_t error_mask, uint32_t limit,
    uint32_t *poll_count, uint32_t *final_poll_value)
{
    const debug_transport_status_t transport = debug_transport_get_status();
    bool eligible = transport.type == DEBUG_TRANSPORT_JTAG_GPIO;
#ifdef PROBEX_CJTAG_FRAME_SCAN
    const bool compact = transport.type == DEBUG_TRANSPORT_CJTAG_GPIO;
    eligible |= compact && idle <= 18U && group_words == 4U;
#endif
    if (!eligible || idle > 32U ||
        !dtm_fixed_dmi_scanner_eligible() || address != 0x04U || poll_address != 0x16U ||
        busy_mask != (1U << 12) || error_mask != (7U << 8)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
#ifdef PROBEX_JTAG_FRAME_DMA
    /* Longer scans need the generic split-idle path to retain the DMI ACK. */
    if (group_words != 4U || idle > 21U) {
        return PROBER_STATUS_UNAVAILABLE;
    }
#endif
    for (size_t offset = 0U; offset < count;) {
        const unsigned batch = count - offset > 1024U ? 1024U : count - offset;
        unsigned done, polls;
        uint32_t abstractcs;
        uint8_t response;
        const uint8_t *src = write ? write + offset * 4U : NULL;
        uint8_t *dst = read ? read + offset * 4U : NULL;
        bool ok;
#ifdef PROBEX_CJTAG_FRAME_SCAN
        if (compact) {
            ok = probex_board_cjtag_data4(src, dst, batch, idle, limit, &done, &response, &abstractcs, &polls);
        } else
#endif
        {
            ok = probex_board_jtag_progbuf_batch(src, dst, batch, group_words, idle, limit,
                                                &done, &response, &abstractcs, &polls);
        }
        if (!ok) {
            return dtm_scan_failure_status();
        }
        if (poll_count != NULL) {
            *poll_count += polls;
        }
        if (final_poll_value != NULL) {
            *final_poll_value = abstractcs;
        }
        if (response != 0U) {
            return response > 3U ? dtm_scan_failure_status() : stream_complete_response_fast(response);
        }
        if (done != batch) {
            return (abstractcs & busy_mask) != 0U ? PROBER_STATUS_TIMEOUT : PROBER_STATUS_IO_FAULT;
        }
        offset += done;
    }
    stream_publish_success_response();
    return PROBER_STATUS_OK;
}
#endif

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_stream_write32_polled(uint32_t address, const uint8_t *data, size_t word_count, uint32_t poll_address, uint32_t busy_mask,
                                                    uint32_t error_mask, uint32_t poll_limit, uint32_t *poll_count)
{
    uint8_t data_tdi[6] __attribute__((aligned(4)));
    uint8_t poll_tdi[6] __attribute__((aligned(4)));
    uint8_t nop_tdi[6] __attribute__((aligned(4)));
    uint8_t tdo[6] __attribute__((aligned(4)));
    uint64_t irq_state = 0U;
    uint32_t trigger_idle_cycles;
    uint32_t poll_idle_cycles;
    uint32_t total_poll_count = 0U;
    bool data_aligned;
    size_t word;
    probex_status_t status;

    if ((data == NULL) || (word_count == 0U) || (poll_limit == 0U) || (busy_mask == 0U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (!dtm_address_is_valid(address) || !dtm_address_is_valid(poll_address)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    poll_idle_cycles = dmi_default_additional_idle_cycles();
    trigger_idle_cycles = dmi_bulk_data_idle(poll_idle_cycles);
    data_aligned = (((uintptr_t)data & (sizeof(uint32_t) - 1U)) == 0U);
    pack_stream_request(poll_tdi, RISCV_DMI_OP_READ, poll_address, 0U);
    nop_tdi[0] = 0U;
    nop_tdi[1] = 0U;
    nop_tdi[2] = 0U;
    nop_tdi[3] = 0U;
    nop_tdi[4] = 0U;
    nop_tdi[5] = 0U;
    irq_state = dmi_sampling_irq_save();

    for (word = 0U; word < word_count; ++word, data += 4U) {
        bool busy;
        uint32_t value = load_stream_input_word_selected(data, data_aligned);

        pack_stream_request(data_tdi, RISCV_DMI_OP_WRITE, address, value);
        if (!stream_scan_41(data_tdi, tdo, trigger_idle_cycles)) {
            status = dtm_scan_failure_status();
            break;
        }
        if (word != 0U) {
            /* This is the speculative poll submitted while the preceding
             * word's first non-busy result was captured. */
            status = validate_polled_status(tdo, busy_mask, error_mask, &busy, NULL);
            if (status != PROBER_STATUS_OK) {
                break;
            }
            if (busy) {
                status = PROBER_STATUS_INTERNAL_FAULT;
                break;
            }
        }

        /* Submit the first ABSTRACTCS poll while capturing the DATA0 write
         * response. The poll result is returned by the next scan. */
        if (!stream_scan_41(poll_tdi, tdo, poll_idle_cycles)) {
            status = dtm_scan_failure_status();
            break;
        }
        status = stream_complete_response_fast(tdo[0] & 0x03U);
        if (status != PROBER_STATUS_OK) {
            break;
        }
        status = poll_stream_completion(poll_tdi, poll_idle_cycles, busy_mask, error_mask, poll_limit, &total_poll_count, NULL);
        if (status != PROBER_STATUS_OK) {
            break;
        }
    }

    if (status == PROBER_STATUS_OK) {
        status = finish_polled_stream(nop_tdi, poll_idle_cycles, busy_mask, error_mask, NULL);
    }
    dmi_sampling_irq_restore(irq_state);
    if (poll_count != NULL) {
        *poll_count += total_poll_count;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
PROBER_FUNCTION_OPTIMIZE_O3
probex_status_t riscv_dtm_dmi_stream_read32_polled(uint32_t address, uint8_t *data, size_t word_count, uint32_t poll_address, uint32_t busy_mask,
                                                   uint32_t error_mask, uint32_t poll_limit, uint32_t *poll_count, uint32_t *final_poll_value)
{
    uint8_t data_tdi[6] __attribute__((aligned(4)));
    uint8_t poll_tdi[6] __attribute__((aligned(4)));
    uint8_t nop_tdi[6] __attribute__((aligned(4)));
    uint8_t tdo[6] __attribute__((aligned(4)));
    uint64_t irq_state = 0U;
    uint32_t trigger_idle_cycles;
    uint32_t poll_idle_cycles;
    uint32_t total_poll_count = 0U;
    bool data_aligned;
    bool fence_first_data_response;
    size_t word;
    probex_status_t status;

    if (final_poll_value != NULL) {
        *final_poll_value = 0U;
    }
    if ((data == NULL) || (word_count == 0U) || (poll_limit == 0U) || (busy_mask == 0U)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_discover_dtm();
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if ((g_dtm.info.version != RISCV_DTM_VERSION_1) || (g_dtm.info.abits != RISCV_DMI_FAST_ABITS)) {
        return PROBER_STATUS_UNAVAILABLE;
    }
    if (!dtm_address_is_valid(address) || !dtm_address_is_valid(poll_address)) {
        return PROBER_STATUS_INVALID_ARGUMENT;
    }
    status = dtm_select_ir(RISCV_JTAG_IR_DMI);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    poll_idle_cycles = dmi_default_additional_idle_cycles();
    trigger_idle_cycles = dmi_bulk_data_idle(poll_idle_cycles);
    data_aligned = (((uintptr_t)data & (sizeof(uint32_t) - 1U)) == 0U);
    fence_first_data_response = debug_transport_get_status().clock_hz >= RISCV_DMI_FIRST_RESPONSE_FENCE_MIN_HZ;
    pack_stream_request(data_tdi, RISCV_DMI_OP_READ, address, 0U);
    pack_stream_request(poll_tdi, RISCV_DMI_OP_READ, poll_address, 0U);
    nop_tdi[0] = 0U;
    nop_tdi[1] = 0U;
    nop_tdi[2] = 0U;
    nop_tdi[3] = 0U;
    nop_tdi[4] = 0U;
    nop_tdi[5] = 0U;
    irq_state = dmi_sampling_irq_save();

    if (data_aligned) {
        for (word = 0U; word < word_count; ++word) {
            bool busy;

            if (!stream_scan_41(data_tdi, tdo, trigger_idle_cycles)) {
                status = dtm_scan_failure_status();
                break;
            }
            if (word != 0U) {
                status = validate_polled_status(tdo, busy_mask, error_mask, &busy, final_poll_value);
                if (status != PROBER_STATUS_OK) {
                    break;
                }
                if (busy) {
                    status = PROBER_STATUS_INTERNAL_FAULT;
                    break;
                }
            }

            /* Submit the first status poll and capture the DATA0 value returned by
             * this word's read/autoexec trigger. At high-rate clocks, only the
             * first response after the generic-to-fast transition is captured by
             * the conservative scanner. Later responses remain on the unchanged
             * N+1 fast pipeline. */
            if (!((fence_first_data_response && (word == 0U)) ? stream_scan_41_conservative(poll_tdi, tdo, poll_idle_cycles) :
                                                                stream_scan_41(poll_tdi, tdo, poll_idle_cycles))) {
                status = dtm_scan_failure_status();
                break;
            }
            status = stream_complete_response_fast(tdo[0] & 0x03U);
            if (status != PROBER_STATUS_OK) {
                break;
            }
            unpack_stream_word_aligned(tdo, &data[word * 4U]);
            status = poll_stream_completion(poll_tdi, poll_idle_cycles, busy_mask, error_mask, poll_limit, &total_poll_count, final_poll_value);
            if (status != PROBER_STATUS_OK) {
                break;
            }
        }
    } else {
        for (word = 0U; word < word_count; ++word) {
            bool busy;

            if (!stream_scan_41(data_tdi, tdo, trigger_idle_cycles)) {
                status = dtm_scan_failure_status();
                break;
            }
            if (word != 0U) {
                status = validate_polled_status(tdo, busy_mask, error_mask, &busy, final_poll_value);
                if (status != PROBER_STATUS_OK) {
                    break;
                }
                if (busy) {
                    status = PROBER_STATUS_INTERNAL_FAULT;
                    break;
                }
            }

            /* Submit the first status poll and capture the DATA0 value returned by
             * this word's read/autoexec trigger. At high-rate clocks, only the
             * first response after the generic-to-fast transition is captured by
             * the conservative scanner. Later responses remain on the unchanged
             * N+1 fast pipeline. */
            if (!((fence_first_data_response && (word == 0U)) ? stream_scan_41_conservative(poll_tdi, tdo, poll_idle_cycles) :
                                                                stream_scan_41(poll_tdi, tdo, poll_idle_cycles))) {
                status = dtm_scan_failure_status();
                break;
            }
            status = stream_complete_response_fast(tdo[0] & 0x03U);
            if (status != PROBER_STATUS_OK) {
                break;
            }
            unpack_stream_word(tdo, &data[word * 4U]);
            status = poll_stream_completion(poll_tdi, poll_idle_cycles, busy_mask, error_mask, poll_limit, &total_poll_count, final_poll_value);
            if (status != PROBER_STATUS_OK) {
                break;
            }
        }
    }

    if (status == PROBER_STATUS_OK) {
        status = finish_polled_stream(nop_tdi, poll_idle_cycles, busy_mask, error_mask, final_poll_value);
    }
    dmi_sampling_irq_restore(irq_state);
    if (poll_count != NULL) {
        *poll_count += total_poll_count;
    }
    return status;
}

PROBER_DEBUG_RAMFUNC
uint32_t dtm_dmi_additional_idle_cycles(void)
{
    uint32_t total_idle = g_dtm.info.idle;
    /* DTMCS.idle is the protocol minimum. The ordinary frequency guard
     * applies before the operation's floor and adaptive BUSY backoff. */
    if (total_idle < g_dtm.idle_override) {
        total_idle = g_dtm.idle_override;
    }
#if defined(PROBEX_CJTAG_FRAME_SCAN)
    const debug_transport_status_t link = debug_transport_get_status();
    if (link.type == DEBUG_TRANSPORT_CJTAG_GPIO) {
        /* Update-DR to Run-Test/Idle supplies the first idle clock. At
         * 50 MHz, back-to-back OScan1 scans need more than DTMCS.idle
         * on HPM5151. Keep TCKC continuous and extend only Run-Test/Idle. */
        uint32_t idle = total_idle != 0U ? total_idle - 1U : 0U;
        if (link.clock_hz == 50000000U) {
            return (idle < 12U ? 12U : idle) + g_dtm.info.adaptive_extra_idle;
        }
        return idle;
    }
#endif
    uint32_t extra_idle = dmi_frequency_extra_idle_cycles();
    if (total_idle > 0U) {
        extra_idle += total_idle - 1U;
    }
    if (extra_idle < g_dtm_progbuf_setup_idle_floor) {
        extra_idle = g_dtm_progbuf_setup_idle_floor;
    }
    return extra_idle + g_dtm.info.adaptive_extra_idle;
}

PROBER_DEBUG_RAMFUNC
probex_status_t dtm_reset_dmi_pipeline(uint32_t *dtmcs)
{
    /* Any DMI reset/error clears the caller-selected idle override. */
    g_dtm.idle_override = 0U;
    probex_status_t status = write_dtmcs_command(RISCV_DTMCS_DMIRESET, dtmcs);

    if ((status == PROBER_STATUS_OK) && (g_dtm.info.dmistat != RISCV_DTM_DMI_RESPONSE_SUCCESS)) {
        return PROBER_STATUS_IO_FAULT;
    }
    return status;
}

probex_status_t riscv_dtm_hard_reset(void)
{
    debug_transport_status_t transport;
    probex_status_t status = dtm_synchronize_transport(&transport);
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (!g_dtm.info.discovered && transport.type == DEBUG_TRANSPORT_JTAG_GPIO) {
        uint32_t ignored;
        debug_transport_set_compatibility_shifts(true);
        status = scan_reset_idcode(transport.type, &ignored);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
    }

    status = dtm_select_ir(RISCV_JTAG_IR_DTMCS);
    if (status == PROBER_STATUS_OK) {
        status = scan_dr_u32(RISCV_DTMCS_DMIHARDRESET | RISCV_DTMCS_DMIRESET, NULL);
    }
    if (!debug_transport_tap_reset() && status == PROBER_STATUS_OK) {
        return dtm_scan_failure_status();
    }
    riscv_dtm_invalidate();
    return status;
}

probex_status_t riscv_dtm_verify_target_presence(uint32_t *scanned_idcode)
{
    debug_transport_status_t transport;
    probex_status_t status;
    uint32_t idcode = 0U;

    status = dtm_synchronize_transport(&transport);
    if (status != PROBER_STATUS_OK) {
        return status;
    }

    const uint8_t active_tap = g_dtm.active_tap;
    status = scan_reset_idcode(transport.type, &idcode);
    if (scanned_idcode != NULL) {
        *scanned_idcode = idcode;
    }
    if (status != PROBER_STATUS_OK) {
        return status;
    }
    if (g_dtm.info.discovered && (idcode != g_dtm.info.idcode || active_tap != g_dtm.active_tap)) {
        riscv_dtm_invalidate();
        return PROBER_STATUS_IO_FAULT;
    }
    return PROBER_STATUS_OK;
}

PROBER_DEBUG_RAMFUNC
bool dtm_address_is_valid(uint32_t address)
{
    if (g_dtm.info.abits >= 32U) {
        return true;
    }
    return address < ((uint32_t)1U << g_dtm.info.abits);
}

/* A BUSY capture suppresses Update-DR, including NOP. Thus the first
 * successful capture after dmireset still belongs to the outstanding request.
 * Do not insert a successful NOP before consuming its data (subsequent NOP
 * capture data is unspecified), and never replay an accepted request. */
PROBER_DEBUG_RAMFUNC
probex_status_t dtm_drain_busy_dmi(uint8_t *response, uint32_t *data)
{
    for (uint8_t retry = 0U; retry < RISCV_DTM_BUSY_RETRY_LIMIT; ++retry) {
        dtm_record_busy_response();
        probex_status_t status = dtm_reset_dmi_pipeline(NULL);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        if (!debug_transport_tap_idle_cycles(dtm_dmi_additional_idle_cycles() + 1U)) {
            return dtm_scan_failure_status();
        }
        status = dtm_scan_dmi(RISCV_DMI_OP_NOP, 0U, 0U, response, data, 0U);
        if (status != PROBER_STATUS_OK) {
            return status;
        }
        g_dtm.info.last_dmi_response = *response;
        g_dtm.info.dmistat = *response;
        if (*response == RISCV_DTM_DMI_RESPONSE_SUCCESS) {
            return PROBER_STATUS_OK;
        }
        if (*response != RISCV_DTM_DMI_RESPONSE_BUSY) {
            return PROBER_STATUS_IO_FAULT;
        }
    }
    /* Still outstanding: TIMEOUT does not mean not-executed. Leave sticky
     * BUSY in place; a hard reset cannot roll back a target side effect. */
    return PROBER_STATUS_TIMEOUT;
}
#else
typedef int probex_tu_disabled_t;
#endif /* PROBEX_ENABLE_RISCV */
