/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "wch_rvswd.h"

#if PROBEX_ENABLE_WCH
#include "scan_overlay.h"

#include "probex_layout.h"
#include "wch_sdi.h"

#include <string.h>

#define RVSWD_DMSTATUS 0x11U
#define RVSWD_CPBR 0x7cU
#define RVSWD_CONFIG 0x7dU
#define RVSWD_SHADOW 0x7eU
#define RVSWD_OUTPUT_ENABLE 0x5aa50400U


static bool s_long_frame;
static bool s_allow_pullup_ack;
static bool s_release_read_early;
#ifdef PROBEX_WCH_PACKED_RVSWD
static bool s_x315;
#endif

#ifndef PROBEX_WCH_PACKED_RVSWD
static void put_wire_value(uint8_t *symbols, unsigned bits, uint32_t value)
{
    while (bits != 0U)
        *symbols++ = (uint8_t)((value >> --bits) & 1U);
}

static probex_status_t rvswd_phased_exchange(uint8_t address, uint16_t header, uint32_t write_data,
                                           bool write, wch_rvswd_capture_t *capture)
{
    uint8_t symbols[WCH_RVSWD_FRAME_SLOTS];
    const unsigned slots = s_long_frame ? WCH_RVSWD_FRAME_SLOTS : WCH_RVSWD_SHORT_FRAME_SLOTS;
    if (s_long_frame) {
        memset(symbols, WCH_RVSWD_RELEASE, slots);
        put_wire_value(symbols, 7U, address);
        memset(symbols + WCH_RVSWD_LONG_TX_DATA_START, write ? WCH_RVSWD_PAYLOAD_BIT : 0U, 32U);
        put_wire_value(symbols + 39U, 2U, write ? 2U : 1U);
        symbols[41] = 0U;
    } else {
        wch_rvswd_short_symbols(symbols, header, write ? &write_data : NULL, s_release_read_early);
    }

    return probex_wch_rvswd_run(symbols, slots, true, write ? &write_data : NULL, capture);
}

#else
static probex_status_t rvswd_phased_exchange(uint8_t address, uint16_t header, uint32_t write_data,
                                            bool write, wch_rvswd_capture_t *capture)
{
    const bool pullup = s_allow_pullup_ack || (!write && address == RVSWD_CPBR);
    return probex_wch_rvswd_fast_short((uint8_t)header, write ? &write_data : NULL,
                                       s_release_read_early, pullup, capture);
}
#endif

static inline __attribute__((always_inline))
probex_status_t rvswd_check_reply(uint8_t address, bool write, const wch_rvswd_capture_t *capture,
                                 uint32_t *read_data)
{
    /* X315 and V407 can leave the status slots high with a complete reply.
     * Identify it from a parity-checked short CPBR response before using
     * this trailer for any other transaction. Writes confirm emission. */
    const bool short_reply_probe = !s_long_frame && address == RVSWD_CPBR && !write &&
        wch_cpbr_matches_dual_mode(capture->payload);
    if (!s_long_frame) {
#ifdef PROBEX_WCH_PACKED_RVSWD
        /* Hardware checked the parity and ACK before allowing another
         * frame. The CPBR exception still requires the actual signature. */
        if (!s_allow_pullup_ack && !short_reply_probe && ((capture->tail >> 4U) & 3U) == 3U)
            return PROBER_STATUS_BUSY;
#else
        const probex_status_t status =
            wch_rvswd_short_status(capture, write, s_allow_pullup_ack || short_reply_probe);
        if (status != PROBER_STATUS_OK)
            return status;
#endif
    } else {
        const unsigned ack = (capture->tail >> 6U) & 3U;
        if (ack != 0U)
            return ack == 3U ? PROBER_STATUS_BUSY : PROBER_STATUS_IO_FAULT;
    }
    if (read_data != NULL) {
        if (short_reply_probe)
            s_allow_pullup_ack = true;
        *read_data = capture->payload;
    }
    return PROBER_STATUS_OK;
}

PROBEX_SCAN_SHARED_RAMFUNC
probex_status_t wch_rvswd_exchange(uint8_t address, uint32_t write_data, uint32_t *read_data)
{
    if (address >= 1U << WCH_RVSWD_ADDRESS_BITS)
        return PROBER_STATUS_INVALID_ARGUMENT;

    wch_rvswd_capture_t capture;
    const bool write = read_data == NULL;
#ifdef PROBEX_WCH_PACKED_RVSWD
    if (address == 0x7fU)
        s_x315 = false;
#endif
    const uint16_t header = ((uint16_t)address << 1U) | write;
    const probex_status_t status =
        rvswd_phased_exchange(address, header, write_data, write, &capture);
    if (status != PROBER_STATUS_OK)
        return status;

    const probex_status_t reply = rvswd_check_reply(address, write, &capture, read_data);
#ifdef PROBEX_WCH_PACKED_RVSWD
    if (address == 0x7fU && !write && reply == PROBER_STATUS_OK)
        s_x315 = *read_data == 0x31500010U;
#endif
    return reply;
}


#ifdef PROBEX_WCH_PACKED_RVSWD
bool wch_rvswd_pullup_ack(void)
{
    return s_allow_pullup_ack;
}

bool wch_rvswd_x315(void)
{
    return s_x315;
}

PROBEX_SCAN_SHARED_RAMFUNC
probex_status_t wch_rvswd_data0_pair(uint32_t *data, bool write, uint32_t *abstractcs)
{
    return probex_wch_rvswd_data0_pair(data, write, s_allow_pullup_ack, abstractcs);
}
#endif

bool wch_rvswd_data1_available(void)
{
    return !s_long_frame;
}

PROBEX_SCAN_SHARED_RAMFUNC
probex_status_t wch_rvswd_data1_triple(uint32_t data[2], bool write, uint32_t *abstractcs)
{
    const probex_status_t fast = probex_wch_rvswd_data1_triple(data, write, s_allow_pullup_ack, s_release_read_early, abstractcs);
    if (fast != PROBER_STATUS_UNAVAILABLE || !abstractcs)
        return fast;
    for (unsigned i = 0U; i < 2U; ++i) {
        probex_status_t status = wch_rvswd_exchange((uint8_t)(4U + i), write ? data[i] : 0U,
                                                   write ? NULL : &data[i]);
        if (status != PROBER_STATUS_OK)
            return status;
    }
    return wch_rvswd_exchange(WCH_RVSWD_DMI_ABSTRACTCS, 0U, abstractcs);
}

static probex_status_t rvswd_attach(uint32_t clock_hz, bool long_frame, bool narrow_reply)
{
    s_allow_pullup_ack = false;
#ifdef PROBEX_WCH_PACKED_RVSWD
    s_x315 = false;
#endif
    probex_status_t status = probex_wch_rvswd_start(clock_hz, narrow_reply);
    if (status != PROBER_STATUS_OK)
        return status;
    s_long_frame = long_frame;
#ifndef PROBEX_WCH_PACKED_RVSWD
    if (long_frame) {
        status = probex_wch_rvswd_run(NULL, 100U, true, NULL, NULL);
        if (status == PROBER_STATUS_OK)
            status = probex_wch_rvswd_run(NULL, 99U, false, NULL, NULL);
    }
#endif
    /* The unlock sequence advances even when the first response is BUSY.
     * DMSTATUS then distinguishes a responding target from a pulled-up line. */
    if (status == PROBER_STATUS_OK)
        status = wch_rvswd_exchange(RVSWD_SHADOW, RVSWD_OUTPUT_ENABLE, NULL);
    if (status == PROBER_STATUS_OK || status == PROBER_STATUS_BUSY)
        status = wch_rvswd_exchange(RVSWD_CONFIG, RVSWD_OUTPUT_ENABLE, NULL);
    if (status == PROBER_STATUS_OK || status == PROBER_STATUS_BUSY) {
        uint32_t dmstatus;
        if (!long_frame)
            (void)wch_rvswd_exchange(RVSWD_CPBR, 0U, &dmstatus);
        status = wch_rvswd_exchange(RVSWD_DMSTATUS, 0U, &dmstatus);
        if (status == PROBER_STATUS_BUSY || (status == PROBER_STATUS_OK &&
            ((dmstatus & 15U) != 2U || (narrow_reply && !s_allow_pullup_ack))))
            status = PROBER_STATUS_IO_FAULT;
    }
    if (status != PROBER_STATUS_OK)
        probex_wch_rvswd_stop();
    return status;
}

probex_status_t wch_rvswd_acquire(uint32_t clock_hz, bool long_frame, bool narrow_reply)
{
    if (!wch_rvswd_clock_supported(clock_hz) || long_frame)
        return PROBER_STATUS_INVALID_ARGUMENT;
#ifdef PROBEX_WCH_PACKED_RVSWD

    s_release_read_early = !narrow_reply;
#else
    /* At 600 and 700 kHz the balanced reply needs the early handoff on the
     * first CPBR read, before a late release can shift the reply. */
    s_release_read_early = (clock_hz == 600000U || clock_hz == 700000U) && !narrow_reply;
#endif
    const probex_status_t status = rvswd_attach(clock_hz, false, narrow_reply);
    if (status == PROBER_STATUS_IO_FAULT || status == PROBER_STATUS_TIMEOUT) {
        s_release_read_early = !s_release_read_early;
        return rvswd_attach(clock_hz, false, narrow_reply);
    }
    return status;
}
#endif /* PROBEX_ENABLE_WCH */
