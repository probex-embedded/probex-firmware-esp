/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file wch_sdi.h @brief WCH SDI link discovery and DMI exchange. */
#ifndef WCH_SDI_H
#define WCH_SDI_H

#include "probex_features.h"
#include "probex_protocol.h"
#include "wch_clocks.h"

/* Shared SDI/RVSWD capability signature with target output enabled. */
static inline bool wch_cpbr_matches_dual_mode(uint32_t cpbr)
{
    return (cpbr & 0xffff8401U) == 0x11538401U;
}

#define WCH_SDI_ADDRESS_BITS 7U
#define WCH_SDI_HEADER_SLOTS (WCH_SDI_ADDRESS_BITS + 2U)
#define WCH_SDI_FRAME_SLOTS (WCH_SDI_HEADER_SLOTS + 32U)
#define WCH_SDI_BYPASS_HEADER_SLOTS 1U
#define WCH_SDI_BYPASS_FRAME_SLOTS (WCH_SDI_BYPASS_HEADER_SLOTS + 32U)
#define WCH_SDI_BATCH_WORDS 16U

#if PROBEX_ENABLE_WCH
/** @ingroup probex_transport
 * Acquire the SDI link at the requested reference rate in Hz.
 * @param[in] reference_hz Requested SDI reference frequency in Hz.
 * @return ProbeX status for link acquisition and capability discovery.
 */
probex_status_t wch_sdi_acquire(uint32_t reference_hz);
/** @ingroup probex_transport
 * Release the SDI link and discard its discovered capabilities. */
void wch_sdi_release(void);
bool wch_sdi_can_batch_data0(void);
bool wch_sdi_can_bypass_read(void);
bool wch_sdi_can_bypass_write(void);
bool wch_sdi_rvswd_narrow_reply(void);
/** @ingroup probex_transport
 * Access a DMI register over SDI. A NULL @p read_data selects a write.
 * @param[in] address SDI interface register index. It must fit WCH_SDI_ADDRESS_BITS.
 * @param[in] write_data Payload for the write. Ignored for reads.
 * @param[out] read_data Writable 32-bit destination for a read, or NULL to perform a write.
 * @return ProbeX status for framing and target response.
 */
probex_status_t wch_sdi_exchange(uint8_t address, uint32_t write_data, uint32_t *read_data);
probex_status_t wch_sdi_interface_read(uint8_t address, uint32_t *value);
probex_status_t wch_sdi_interface_write(uint8_t address, uint16_t value);

/* Board engine sends packed address and payload, most significant bit first. */
probex_status_t probex_wch_sdi_start(uint32_t reference_hz);
void probex_wch_sdi_stop(void);
#ifndef PROBEX_WCH_SDI_NATIVE_CLOCK
void probex_wch_sdi_set_frame_delay(uint32_t delay_us);
#endif
probex_status_t probex_wch_sdi_reset(void);
probex_status_t probex_wch_sdi_frame(uint8_t address, uint32_t payload, uint32_t *read_data, uint32_t *status_data);
probex_status_t probex_wch_sdi_bypass_read(uint32_t *read_data);
probex_status_t probex_wch_sdi_bypass_write(uint32_t payload);
probex_status_t wch_sdi_data0_pair(uint32_t *data, bool write, uint32_t *abstractcs);
probex_status_t probex_wch_sdi_data0_batch(uint32_t *read_data, const uint8_t *write_data, size_t words, uint32_t *abstractcs);
#else
static inline probex_status_t wch_sdi_acquire(uint32_t reference_hz) { (void)reference_hz; return PROBER_STATUS_UNAVAILABLE; }
static inline void wch_sdi_release(void) {}
static inline bool wch_sdi_can_batch_data0(void) { return false; }
static inline bool wch_sdi_can_bypass_read(void) { return false; }
static inline bool wch_sdi_can_bypass_write(void) { return false; }
static inline bool wch_sdi_rvswd_narrow_reply(void) { return false; }
static inline probex_status_t wch_sdi_exchange(uint8_t address, uint32_t write_data, uint32_t *read_data)
{
    (void)address; (void)write_data; (void)read_data; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t wch_sdi_interface_read(uint8_t address, uint32_t *value)
{
    (void)address; (void)value; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t wch_sdi_interface_write(uint8_t address, uint16_t value)
{
    (void)address; (void)value; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t wch_sdi_data0_pair(uint32_t *data, bool write, uint32_t *abstractcs)
{
    (void)data; (void)write; (void)abstractcs; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t probex_wch_sdi_data0_batch(uint32_t *read_data, const uint8_t *write_data, size_t words, uint32_t *abstractcs)
{
    (void)read_data; (void)write_data; (void)words; (void)abstractcs; return PROBER_STATUS_UNAVAILABLE;
}
#endif

#endif
