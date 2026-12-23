/* SPDX-License-Identifier: BSD-3-Clause */
/**
 * @file
 * @brief Board hardware SPI engine: capability queries, transfer and completion.
 *
 * Use a validated instance ID from probex_spi_count(); getters do not check bounds.
 * The board uses hardware SPI1 despite the historical driver filename. Its lane
 * mask is distinct from the private software QSPI tunnel. Start/poll/reap run
 * on the serialized engine thread. A successful start is not wire completion.
 */
#ifndef PROBEX_EVK_SPI0_DMA_H
#define PROBEX_EVK_SPI0_DMA_H

#include "probex_protocol.h"

/** Minimum selectable wire rate (Hz). */
#define PROBEX_SPI_MIN_HZ 50000U
/** Maximum accepted rate (Hz); not a measurement of board signal quality. */
#define PROBEX_SPI_MAX_HZ 80000000U
/** Maximum address phase width, in bytes. */
#define PROBEX_SPI_MAX_ADDRESS_BYTES 4U
/** Maximum count of dummy units; one unit is eight bits across the selected data lanes. */
#define PROBEX_SPI_MAX_DUMMY_UNITS 4U

/** Hardware SPI transaction phases. The command is always emitted on one lane. */
typedef struct {
    uint32_t address; /**< Numeric address; address_len selects the transmitted width. */
    uint8_t command; /**< One-byte command opcode. */
    uint8_t address_lanes; /**< Number of address lanes (one or a supported data width). */
    uint8_t data_lanes; /**< Data lane count; consult probex_spi_lane_mask(). */
    uint8_t address_len; /**< Address length in bytes (0..4; reads require an address). */
    uint8_t dummy_clocks; /**< Number of dummy clock cycles before data, subject to whole-unit alignment. */
} probex_spi_phases_t;

/** @return Number of wired hardware SPI instances; valid IDs are zero to count minus one. */
uint8_t probex_spi_count(void);
/** Maximum receive size supported by the shared SPI transfer engine.
 * @return Maximum bytes per transfer before applying the host's response limit.
 */
uint16_t probex_spi_rx_limit(void);
/** Query supported data widths.
 * @param[in] id Valid SPI instance.
 * @return Bit 0 = single, bit 1 = dual, bit 2 = quad.
 */
uint8_t probex_spi_lane_mask(uint8_t id);
/** Close every instance and release its pads. */
void probex_spi_close_all(void);
/** Configure one hardware bus.
 * @param[in] id Valid SPI instance.
 * @param[in] requested_hz Requested maximum clock frequency in Hz.
 * @param[in] mode SPI mode 0..3: CPOL in bit 1, CPHA in bit 0.
 * @return PROBER_STATUS_OK when configured; query probex_spi_clock_hz() for actual rate.
 */
probex_status_t probex_spi_open(uint8_t id, uint32_t requested_hz, uint8_t mode);
/** Stop and close the selected hardware bus.
 * @param[in] id Valid SPI instance.
 */
void probex_spi_close(uint8_t id);
/** @param[in] id Valid SPI instance.
 * @return Configured wire rate in Hz, or zero when closed.
 */
uint32_t probex_spi_clock_hz(uint8_t id);
/** @param[in] id Valid SPI instance.
 * @return Configured SPI mode (0..3); meaningful only when open.
 */
uint8_t probex_spi_mode(uint8_t id);
/** @param[in] id Valid SPI instance.
 * @return True when the engine records CS as asserted, not an electrical measurement.
 */
bool probex_spi_selected(uint8_t id);
/** Start a non-blocking SPI transfer. Buffers remain owned until the result is reaped.
 * @param[in] id Valid SPI instance.
 * @param[in] begin Assert CS for the start of a transaction.
 * @param[in] end Deassert CS at completion; clear to continue the transaction.
 * @param[in] duplex True for simultaneous TX/RX; otherwise write then read.
 * @param[in] tx Source storage (NULL when no bytes are sent).
 * @param[in] tx_length Transmit length in bytes.
 * @param[out] rx Writable receive storage (NULL when no bytes are received).
 * @param[in] rx_length Receive length in bytes.
 * @return PROBER_STATUS_OK if completion must be reaped. A rejected start leaves no new transfer to reap.
 */
probex_status_t probex_spi_transfer_start(uint8_t id, bool begin, bool end, bool duplex,
                                         const uint8_t *tx, uint16_t tx_length,
                                         uint8_t *rx, uint16_t rx_length);
/** Start command/address/dummy/data read; buffers must remain valid until completion.
 * @param[in] id Valid SPI instance.
 * @param[in] phases Validated phases with a nonzero address length.
 * @param[out] rx Receive storage, writable for rx_length bytes.
 * @param[in] rx_length Data length in bytes (nonzero).
 * @return PROBER_STATUS_OK if accepted for poll/done/reap, otherwise the failure status.
 */
probex_status_t probex_spi_read_phased_start(uint8_t id, const probex_spi_phases_t *phases,
                                            uint8_t *rx, uint16_t rx_length);
/** Start a command, optional address, and data write.
 * @param[in] id Valid SPI instance.
 * @param[in] phases Phase configuration compatible with the wired lane mask.
 * @param[in] tx Source buffer, valid until completion.
 * @param[in] tx_length Data length in bytes (nonzero).
 * @return PROBER_STATUS_OK if accepted for poll/done/reap, otherwise the failure status.
 */
probex_status_t probex_spi_write_phased_start(uint8_t id, const probex_spi_phases_t *phases,
                                             const uint8_t *tx, uint16_t tx_length);
/** Advance the active transfer by one bounded state-machine step. */
void probex_spi_poll(void);
/** Report whether the active transfer has a terminal result.
 * @param[out] status Terminal transfer status.
 * @return True when the transfer is complete and must be reaped.
 */
bool probex_spi_transfer_done(probex_status_t *status);
/** Release a completed transfer result. */
void probex_spi_transfer_reap(void);
/** Abort and release the active transfer. */
void probex_spi_transfer_cancel(void);
/** Access optional FPGA configuration signals; not supported by the P5 profile.
 * @param[in] id Valid SPI instance.
 * @param[in] change Whether to update the drive state.
 * @param[in] drive Zero to assert the configuration line; nonzero to release.
 * @param[out] done Sampled DONE on success only.
 * @return PROBER_STATUS_UNAVAILABLE when the board omits these lines.
 */
probex_status_t probex_spi_aux(uint8_t id, bool change, uint8_t drive, uint8_t *done);

#endif
