/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "wch_sdi.h"

#if PROBEX_ENABLE_WCH
#include <stddef.h>

#define WCH_SDI_CPBR 0x7cU
#define WCH_SDI_CFGR 0x7dU
#define WCH_SDI_SHDWCFGR 0x7eU
#define WCH_SDI_OUTEN (1U << 10U)
#define WCH_SDI_KEY 0x5aa50000U
/* IOMODECFG, OUTEN, CMDEXTEN, CHECKEN, SOPNCFG, TDIVCFG. */
#define WCH_SDI_CONFIG_FIELDS 0x1f33U
#define WCH_SDI_RVSWD_SHADOW 0x0401U
#define WCH_SDI_RVSWD_COMMIT 0x8403U
#define WCH_SDI_PACED_WIRE_REFERENCE_HZ 8000000U
#define WCH_SDI_CHIP_ID 0x7fU
#define WCH_CH32V407_CHIP_ID 0x46700010U
#define WCH_CH32V407_CHIP_ID_MASK 0xfffffff0U

static bool s_sdi_batch_ready;
static bool s_sdi_bypass_read_ready;
static bool s_sdi_bypass_write_ready;
static bool s_sdi_rvswd_v407_shadow;
static bool s_sdi_rvswd_narrow_reply;

static probex_status_t wch_sdi_probe_bypass(uint32_t cpbr)
{
    uint32_t reply;
    s_sdi_bypass_read_ready = probex_wch_sdi_bypass_read(&reply) == PROBER_STATUS_OK && reply == cpbr;
    if (!s_sdi_bypass_read_ready ||
        wch_sdi_interface_read(WCH_SDI_SHDWCFGR, &reply) != PROBER_STATUS_OK ||
        (uint16_t)reply != WCH_SDI_OUTEN)
        return PROBER_STATUS_OK;

    /* OUTEN is already set. Test the write decoder using the shadow
     * register only. CFGR is never committed by this probe. */
    const bool qualified = wch_sdi_interface_write(WCH_SDI_SHDWCFGR, WCH_SDI_OUTEN) == PROBER_STATUS_OK &&
        probex_wch_sdi_bypass_write(WCH_SDI_KEY) == PROBER_STATUS_OK &&
        wch_sdi_interface_read(WCH_SDI_SHDWCFGR, &reply) == PROBER_STATUS_OK && (uint16_t)reply == 0U;
    probex_status_t status = wch_sdi_interface_write(WCH_SDI_SHDWCFGR, WCH_SDI_OUTEN);
    if (status == PROBER_STATUS_OK)
        status = wch_sdi_interface_read(WCH_SDI_SHDWCFGR, &reply);
    if (status == PROBER_STATUS_OK && (uint16_t)reply != WCH_SDI_OUTEN)
        status = PROBER_STATUS_IO_FAULT;
    if (status != PROBER_STATUS_OK)
        wch_sdi_release();
    s_sdi_bypass_write_ready = qualified && status == PROBER_STATUS_OK;
    return status;
}

probex_status_t wch_sdi_exchange(uint8_t address, uint32_t write_data, uint32_t *read_data)
{
    if (address >= (1U << WCH_SDI_ADDRESS_BITS))
        return PROBER_STATUS_INVALID_ARGUMENT;

    const bool commit = address == WCH_SDI_CFGR && !read_data &&
        write_data == (WCH_SDI_KEY | WCH_SDI_RVSWD_COMMIT);
    const bool use_narrow_reply = commit && s_sdi_rvswd_v407_shadow;
    s_sdi_rvswd_v407_shadow = false;
    s_sdi_rvswd_narrow_reply = false;

    bool v407_shadow = false;
    if (address == WCH_SDI_SHDWCFGR && !read_data &&
        write_data == (WCH_SDI_KEY | WCH_SDI_RVSWD_SHADOW)) {
        /* Both chips can report the same CPBR. Read the chip ID before the
         * shadow write so the shadow and commit stay adjacent on the wire. */
        uint32_t chip_id;
        const probex_status_t status = probex_wch_sdi_frame(WCH_SDI_CHIP_ID, 0U, &chip_id, NULL);
        if (status != PROBER_STATUS_OK)
            return status;
        v407_shadow = (chip_id & WCH_CH32V407_CHIP_ID_MASK) == WCH_CH32V407_CHIP_ID;
    }

    const probex_status_t status = probex_wch_sdi_frame(address, write_data, read_data, NULL);
    s_sdi_rvswd_v407_shadow = status == PROBER_STATUS_OK && v407_shadow;
    s_sdi_rvswd_narrow_reply = status == PROBER_STATUS_OK && use_narrow_reply;
    return status;
}

probex_status_t wch_sdi_data0_pair(uint32_t *data, bool write, uint32_t *abstractcs)
{
    return probex_wch_sdi_frame(0x04U, *data, write ? NULL : data, abstractcs);
}

probex_status_t wch_sdi_interface_read(uint8_t address, uint32_t *value)
{
    if (address < WCH_SDI_CPBR || address > WCH_SDI_SHDWCFGR || value == NULL)
        return PROBER_STATUS_INVALID_ARGUMENT;
    const probex_status_t status = wch_sdi_exchange(address, 0U, value);
    if (status == PROBER_STATUS_OK && *value == UINT32_MAX)
        return PROBER_STATUS_IO_FAULT; /* Every documented interface register has reserved zero bits. */
    return status;
}

probex_status_t wch_sdi_interface_write(uint8_t address, uint16_t value)
{
    if (address != WCH_SDI_CFGR && address != WCH_SDI_SHDWCFGR)
        return PROBER_STATUS_INVALID_ARGUMENT;
    /* The RVSWD commit also applies the mode bit at bit 15. */
    if ((value & ~WCH_SDI_CONFIG_FIELDS) != 0U &&
        (address != WCH_SDI_CFGR || value != WCH_SDI_RVSWD_COMMIT))
        return PROBER_STATUS_INVALID_ARGUMENT;
    return wch_sdi_exchange(address, WCH_SDI_KEY | value, NULL);
}

static probex_status_t wch_sdi_acquire_wire(uint32_t reference_hz, uint32_t *cpbr)
{
    probex_status_t status = probex_wch_sdi_start(reference_hz);
    if (status != PROBER_STATUS_OK)
        return status;

    /* §2.4 resets the SDI peripheral and then enables the target's driver
     * via shadow and commit writes. It does not reset the target hart. */
    status = probex_wch_sdi_reset();
    if (status == PROBER_STATUS_OK)
        status = wch_sdi_interface_write(WCH_SDI_SHDWCFGR, WCH_SDI_OUTEN);
    if (status == PROBER_STATUS_OK)
        status = wch_sdi_interface_write(WCH_SDI_CFGR, WCH_SDI_OUTEN);
    if (status == PROBER_STATUS_OK)
        status = wch_sdi_interface_read(WCH_SDI_CPBR, cpbr);
    /* Dual-mode targets can report divider 1 or 3. Check the reserved
     * low bits too: an interrupted reply can retain the entire version
     * prefix and read back all ones for the rest of the packet. */
    if (status == PROBER_STATUS_OK) {
        const bool single = (*cpbr & 0xffff0403U) == (0x00010000U | WCH_SDI_OUTEN | 1U);
        if ((*cpbr & 0xccU) || (!single && !wch_cpbr_matches_dual_mode(*cpbr)))
            status = PROBER_STATUS_IO_FAULT;
    }
    if (status != PROBER_STATUS_OK)
        probex_wch_sdi_stop();
    return status;
}

probex_status_t wch_sdi_acquire(uint32_t reference_hz)
{
    if (!wch_sdi_clock_supported(reference_hz))
        return PROBER_STATUS_INVALID_ARGUMENT;

    s_sdi_batch_ready = false;
    s_sdi_bypass_read_ready = false;
    s_sdi_bypass_write_ready = false;
    uint32_t cpbr;
    probex_status_t status = wch_sdi_acquire_wire(reference_hz, &cpbr);
#ifndef PROBEX_WCH_SDI_NATIVE_CLOCK
    /* Only legacy transports implement rate limiting between 8 MHz packets. */
    if (reference_hz < WCH_SDI_PACED_WIRE_REFERENCE_HZ &&
        (status == PROBER_STATUS_IO_FAULT || (status == PROBER_STATUS_OK && wch_cpbr_matches_dual_mode(cpbr)))) {
        if (status == PROBER_STATUS_OK)
            probex_wch_sdi_stop();
        status = wch_sdi_acquire_wire(WCH_SDI_PACED_WIRE_REFERENCE_HZ, &cpbr);
        if (status != PROBER_STATUS_OK)
            return status;
        if (!wch_cpbr_matches_dual_mode(cpbr)) {
            probex_wch_sdi_stop();
            return PROBER_STATUS_IO_FAULT;
        }
        const uint32_t frame_cycles_us = 12U * WCH_SDI_FRAME_SLOTS * 1000000U;
        const uint32_t requested_us = (frame_cycles_us + reference_hz - 1U) / reference_hz;
        probex_wch_sdi_set_frame_delay(requested_us - frame_cycles_us / WCH_SDI_PACED_WIRE_REFERENCE_HZ);
        reference_hz = WCH_SDI_PACED_WIRE_REFERENCE_HZ;
    }
#endif
    if (status != PROBER_STATUS_OK)
        return status;
#ifdef PROBEX_WCH_SDI_NATIVE_CLOCK

    s_sdi_batch_ready = true;
#else
    s_sdi_batch_ready = reference_hz >= 7000000U;
#endif
    return s_sdi_batch_ready ? wch_sdi_probe_bypass(cpbr) : PROBER_STATUS_OK;
}

bool wch_sdi_can_batch_data0(void)
{
    return s_sdi_batch_ready;
}

bool wch_sdi_can_bypass_read(void)
{
    return s_sdi_bypass_read_ready;
}

bool wch_sdi_can_bypass_write(void)
{
    return s_sdi_bypass_write_ready;
}

bool wch_sdi_rvswd_narrow_reply(void)
{
    return s_sdi_rvswd_narrow_reply;
}

void wch_sdi_release(void)
{
    s_sdi_batch_ready = false;
    s_sdi_bypass_read_ready = false;
    s_sdi_bypass_write_ready = false;
    s_sdi_rvswd_v407_shadow = false;
    s_sdi_rvswd_narrow_reply = false;
    probex_wch_sdi_stop();
}
#endif /* PROBEX_ENABLE_WCH */
