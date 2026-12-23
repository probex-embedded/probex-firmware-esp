// SPDX-License-Identifier: BSD-3-Clause
/**
 * @file
 * @brief Session-level reset control and board primitives for the P5 connector.
 *
 * Board primitives are for the serialized protocol engine, not arbitrary IRQ
 * or concurrent access. Before a QSPI transaction the engine validates the
 * frame, checks the shared pads are free, and excludes other pin users.
 */
#ifndef PROBEX_P5_PROTOCOL_H
#define PROBEX_P5_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/** Logical P5 pin counts, masks and reset identifiers. */
enum {
    P5_GPIO_COUNT = 6, /**< Number of independently numbered GPIO lines, IO0 to IO5. */
    P5_QSPI_MASK = 15, /**< DQ0 through DQ3 (bit 0 through bit 3). */
    P5_NRST = 0,       /**< Target system reset line. */
    P5_NTRST = 1       /**< Target TAP reset line. */
};

/** Product-specific tunnel identifiers and transfer limits. */
enum {
    P5_GPIO_TUNNEL = 0x80, /**< Logical GPIO and reset control. */
    P5_GPIO_RESET = 5,     /**< Reset-line operation in the GPIO tunnel. */
    P5_QSPI_TUNNEL = 0x81, /**< Software QSPI transactions. */
    P5_QSPI_HZ = 100000,   /**< Requested SCLK ceiling in Hz; GPIO overhead reduces actual rate. */
    P5_QSPI_MAX = 256      /**< Maximum data payload per transaction, in bytes. */
};

/** Return logical GPIOs to input and release both target resets. */
void probex_p5_session_reset(void);

/** @return True if this session requested nTRST assertion; not a sampled pad level. */
bool probex_p5_trst_asserted(void);

/** Query or change a session's reset drive request.
 * @param[in] line P5_NRST or P5_NTRST.
 * @param[in] operation 0 = no change, 1 = assert, 2 = release.
 * @return True if accepted; false for invalid IDs, invalid operations, or a blocked assertion.
 */
bool probex_p5_reset_line(unsigned line, unsigned operation);

/** Configure a numbered GPIO on P5.
 * @param[in] line Logical line index, less than P5_GPIO_COUNT.
 * @param[in] output True to enable output; false for input with no internal pull.
 * @param[in] high Initial output level, ignored for input.
 */
void p5_gpio_config(unsigned line, bool output, bool high);

/** Set an already-configured logical output.
 * @param[in] line Logical line index, less than P5_GPIO_COUNT.
 * @param[in] high True to drive high; false to drive low.
 */
void p5_gpio_write(unsigned line, bool high);

/** Sample a logical GPIO pad.
 * @param[in] line Logical line index, less than P5_GPIO_COUNT.
 * @return Sampled high (true) or low (false).
 */
bool p5_gpio_read(unsigned line);

/** Emulate open drain: drive low when asserted, otherwise release the pad.
 * @param[in] line P5_NRST or P5_NTRST.
 * @param[in] asserted True asserts, false returns the pad to input (external pull-up required).
 */
void p5_reset_drive(unsigned line, bool asserted);

/** Prepare an idle mode-0 bus with CS high, SCLK low, data pads released. */
void p5_qspi_open(void);

/** End the transaction; deassert CS, then return shared pads to inputs.
 * @param[in] half Minimum half-period delay in CPU timer cycles.
 */
void p5_qspi_close(uint32_t half);

/** Drive CS low after the bus has been prepared. */
void p5_qspi_select(void);

/** Change the direction of all four data pads, releasing pins before enabling outputs.
 * @param[in] mask Bit i sets DQi to output (initially low); clear bits select input.
 */
void p5_qspi_direction(uint8_t mask);

/** Drive selected data, clock once and sample before lowering SCLK.
 * @param[in] driven Low four bits select which output levels to update; must match pad directions.
 * @param[in] value DQ3:DQ0 levels for the selected pads.
 * @param[in] half Minimum delay per clock half, in CPU timer cycles.
 * @return Sampled DQ3:DQ0 as a nibble (DQ0 in bit 0).
 */
uint8_t p5_qspi_cycle(uint8_t driven, uint8_t value, uint32_t half);

#endif
