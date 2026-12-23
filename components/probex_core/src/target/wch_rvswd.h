/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file wch_rvswd.h @brief WCH RVSWD acquisition and DMI framing. */
#ifndef WCH_RVSWD_H
#define WCH_RVSWD_H

#include "probex_features.h"
#include "probex_protocol.h"
#include "wch_clocks.h"

#define WCH_RVSWD_ADDRESS_BITS 7U
#define WCH_RVSWD_HOST_HIGH 1U
#define WCH_RVSWD_RELEASE 2U
#define WCH_RVSWD_PAYLOAD_BIT 4U
#define WCH_RVSWD_SHORT_FRAME_SLOTS 52U
#define WCH_RVSWD_FRAME_SLOTS 84U
#define WCH_RVSWD_SHORT_TX_DATA_START 14U
#define WCH_RVSWD_LONG_TX_DATA_START 7U
#define WCH_RVSWD_DMI_ABSTRACTCS 0x16U

typedef struct {
    uint32_t payload;
    uint8_t tail;
} wch_rvswd_capture_t;

#if PROBEX_ENABLE_WCH
/** @ingroup probex_transport
 * Acquire RVSWD at @p clock_hz using the requested frame and reply format.
 * @param[in] clock_hz Requested wire clock in Hz.
 * @param[in] long_frame Whether to use long RVSWD framing for DMI.
 * @param[in] narrow_reply Whether to sample the narrow reply format.
 * @return ProbeX status for RVSWD setup.
 */
probex_status_t wch_rvswd_acquire(uint32_t clock_hz, bool long_frame, bool narrow_reply);
/** @ingroup probex_transport
 * Access a DMI register over RVSWD. A NULL @p read_data selects a write.
 * @param[in] address DMI register index. It must fit WCH_RVSWD_ADDRESS_BITS.
 * @param[in] write_data Payload for a write. Unused for reads.
 * @param[out] read_data Writable 32-bit destination for a read, or NULL to perform a write.
 * @return ProbeX status for framing and target response.
 */
probex_status_t wch_rvswd_exchange(uint8_t address, uint32_t write_data, uint32_t *read_data);

probex_status_t probex_wch_rvswd_start(uint32_t clock_hz, bool narrow_reply);
void probex_wch_rvswd_stop(void);
#ifdef PROBEX_WCH_PACKED_RVSWD
#define WCH_STREAM_WORDS 256U
/** @return True if CPBR qualified the all-high RVSWD acknowledgment. */
bool wch_rvswd_pullup_ack(void);
/** @return True after a checked CH32X315 ID read on this attachment. */
bool wch_rvswd_x315(void);

/** Limit DMA windows to independent DMI accesses. The control pair
 * is read-only. DATA and PROGBUF require a halted hart and AUTOEXEC off. */
static inline bool wch_rvswd_window_valid(unsigned base, unsigned words, bool write)
{
    if (base == 0x20U) return words == 2U || words == 3U || words == 6U;
    return words == 2U && (base == 4U || (!write && base == 0x10U));
}

/** Run a resident window of consecutive registers.
 * @param[in] base DATA0, PROGBUF0 or DMCONTROL (read only).
 * @param[out] dst Destination for a read, NULL for a write.
 * @param[in] src Source for a write, NULL for a read.
 * @param[in] words Two words, or three/six at PROGBUF0.
 * @return UNAVAILABLE only before the first frame when the mode is unsupported.
 */
probex_status_t probex_wch_rvswd_window(unsigned base, uint32_t *dst, const uint32_t *src, unsigned words);

/** Issue one prepared abstract command and check its first status.
 * @param[in] arg_reg Optional DATA0/1 register number or zero.
 * @param[in] arg Argument to write before COMMAND.
 * @param[in] data0 Optional store value to write before the DATA1 address.
 * @param[in] command Value for COMMAND.
 * @param[out] cs First ABSTRACTCS reply.
 * @param[out] result Optional DATA0 destination, valid only on clean status.
 * @return Wire status. UNAVAILABLE is only possible before launch.
 */
probex_status_t probex_wch_rvswd_command(unsigned arg_reg, uint32_t arg, const uint32_t *data0,
                                        uint32_t command, uint32_t *cs, uint32_t *result);

/** Submit explicit register transfers with AUTOEXEC off. The first
 * unclean ABSTRACTCS stops the chain before the next COMMAND.
 * @param[in] commands Prepared RV32 Access Register commands, all in one direction.
 * @param[in,out] values Source words for writes or verified results for reads.
 * @param[in] count Register count from 1 to 32.
 * @param[in] write Send DATA0 before each COMMAND rather than reading it afterwards.
 * @param[out] completed Number of commands with clean status and checked data.
 * @param[out] cs Last ABSTRACTCS, including a possible BUSY or CMDERR.
 * @return Wire status. UNAVAILABLE is returned only before launch.
 */
probex_status_t probex_wch_rvswd_registers(const uint32_t *commands, uint32_t *values, unsigned count,
                                          bool write, unsigned *completed, uint32_t *cs);

/** Check AUTOEXEC before a pair stream or change it on an idle hart.
 * @param[out] cs Read ABSTRACTCS first, or NULL to write AUTOEXEC instead.
 * @param[in,out] mask Write 0, 1 or 2 when cs is NULL. Returns the readback
 *                     when status is clean or after a successful write.
 * @return Wire status. UNAVAILABLE is only possible before launch.
 */
probex_status_t probex_wch_rvswd_autoexec(uint32_t *cs, uint32_t *mask);

/** Submit a resident AUTOEXEC stream with hardware ABSTRACTCS checks.
 * @param[in] sdi Select SDI instead of RVSWD.
 * @param[in] grouped Use qualified SDI DATA0 groups or RVSWD DATA0/DATA1
 * pairs. RVSWD pairs require halted, verified SRAM and DATA1 AUTOEXEC.
 * @param[in] burst Allow RVSWD grouped status checks on qualified X315 SRAM.
 * @param[out] dst Little-endian receive buffer, NULL on write.
 * @param[in] src Little-endian send buffer, NULL on read.
 * @param[in] words Number of payload words, 1 through WCH_STREAM_WORDS.
 * @param[in] limit Maximum status reads per group, including the first.
 * @param[out] abstractcs Last status, including CMDERR for DM mapping.
 * @return Transport status. A failed group never publishes the batch buffer.
 */
probex_status_t probex_wch_direct_stream(bool sdi, bool grouped, bool burst, uint8_t *dst, const uint8_t *src,
                                         size_t words, unsigned limit, uint32_t *abstractcs);

/** Submit a short frame with hardware parity and status checking.
 * @param[in] header Seven address bits followed by the write bit.
 * @param[in] write_payload Word to send, or NULL for a read.
 * @param[in] early Release slot 13 on reads.
 * @param[in] pullup Permit status 11 for a qualified target or CPBR probe.
 * @param[out] capture Payload and trailer on success.
 * @return Frame completion status.
 */
probex_status_t probex_wch_rvswd_fast_short(uint8_t header, const uint32_t *write_payload,
                                           bool early, bool pullup, wch_rvswd_capture_t *capture);
/** Transfer DATA0 and read ABSTRACTCS in one short-frame sequence.
 * @param[in,out] data DATA0 input for a write or destination for a read.
 * @param[in] write Select a DATA0 write.
 * @param[out] abstractcs Returned status after DATA0.
 * @return First frame error or success.
 */
probex_status_t wch_rvswd_data0_pair(uint32_t *data, bool write, uint32_t *abstractcs);
/** Submit a packed DATA0 and ABSTRACTCS pair to the wire engine.
 * @param[in,out] data DATA0 input for a write or destination for a read.
 * @param[in] write Select a DATA0 write.
 * @param[in] pullup Allow an all-high ACK on a qualified target.
 * @param[out] abstractcs Returned status after DATA0.
 * @return First frame error or success.
 */
probex_status_t probex_wch_rvswd_data0_pair(uint32_t *data, bool write, bool pullup, uint32_t *abstractcs);
#endif
static inline void wch_rvswd_short_symbols(uint8_t *symbols, uint8_t header,
                                           const uint32_t *payload, bool early)
{
    for (unsigned i = 0; i < 8; ++i)
        symbols[i] = (header >> (7U - i)) & 1U;
    symbols[8] = __builtin_parity(header);
    __builtin_memset(symbols + 9, WCH_RVSWD_RELEASE, 41);
    symbols[12] = 0;
    if (payload || !early)
        symbols[13] = WCH_RVSWD_HOST_HIGH;
    if (payload) {
        __builtin_memset(symbols + WCH_RVSWD_SHORT_TX_DATA_START, WCH_RVSWD_PAYLOAD_BIT, 32);
        symbols[46] = __builtin_parity(*payload);
    }
    symbols[50] = symbols[51] = WCH_RVSWD_HOST_HIGH;
}

/* With symbols absent this emits wake clocks with SWDIO held high.
 * HDMA delivers the native-endian payload and the following wire byte. */
probex_status_t probex_wch_rvswd_run(const uint8_t *symbols, unsigned clocks, bool stop,
                                const uint32_t *write_payload, wch_rvswd_capture_t *capture);

static inline probex_status_t wch_rvswd_short_status(const wch_rvswd_capture_t *capture,
                                                     bool write, bool allow_pullup_ack)
{
    const unsigned ack = (capture->tail >> 4U) & 3U;
    if (ack == 3U && !allow_pullup_ack)
        return PROBER_STATUS_BUSY;
    if (ack != 1U && ack != 3U)
        return PROBER_STATUS_IO_FAULT;
    if (!write && (capture->tail >> 7U) != (unsigned)__builtin_parity(capture->payload))
        return PROBER_STATUS_IO_FAULT;
    return PROBER_STATUS_OK;
}

#ifdef PROBEX_WCH_RVSWD_BURST
/** @return True if the active wire timing supports grouped SRAM status checks. */
bool probex_wch_rvswd_can_batch(void);
#endif
/* A NULL status requests only the two DATA frames on a qualified burst backend. */
probex_status_t probex_wch_rvswd_data1_triple(uint32_t data[2], bool write, bool allow_pullup_ack, bool early,
                                              uint32_t *abstractcs);
bool wch_rvswd_data1_available(void);
probex_status_t wch_rvswd_data1_triple(uint32_t data[2], bool write, uint32_t *abstractcs);
#else
static inline probex_status_t wch_rvswd_acquire(uint32_t clock_hz, bool long_frame, bool narrow_reply)
{
    (void)clock_hz; (void)long_frame; (void)narrow_reply; return PROBER_STATUS_UNAVAILABLE;
}
static inline probex_status_t wch_rvswd_exchange(uint8_t address, uint32_t write_data, uint32_t *read_data)
{
    (void)address; (void)write_data; (void)read_data; return PROBER_STATUS_UNAVAILABLE;
}
static inline void probex_wch_rvswd_stop(void) {}
static inline bool wch_rvswd_data1_available(void) { return false; }
static inline probex_status_t wch_rvswd_data1_triple(uint32_t data[2], bool write, uint32_t *abstractcs)
{
    (void)data; (void)write; (void)abstractcs; return PROBER_STATUS_UNAVAILABLE;
}
#endif

#endif
