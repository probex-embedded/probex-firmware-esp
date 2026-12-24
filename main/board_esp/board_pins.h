/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_ESP_BOARD_PINS_H
#define PROBEX_ESP_BOARD_PINS_H

#include "sdkconfig.h"

/* Strapping-free, hardware-accelerated debug pinout (QSPI removed).
 *
 * ESP32-C6-DevKitC-1 v1.2 defaults (zero strapping pins touched — GPIO 4/5/8/9/15 avoided;
 * GPIO 14 is not broken out on ESP32-C6-WROOM-1):
 *   GPIO  6 (J1-5)  -> TCK / TCKC / SWCLK / RVSWD_CLK / SPI_SCLK (FSPICLK IO_MUX, PARLIO)
 *   GPIO  7 (J1-6)  -> TMS / TMSC / SWDIO / RVSWD_IO  / SDI      (FSPID IO_MUX, PARLIO/RMT)
 *   GPIO 18 (J3-10) -> TDI / SPI_CS#                             (FSPICS2, non-strapping)
 *   GPIO  2 (J1-12) -> TDO / SPI_MISO                            (FSPIQ IO_MUX, PARLIO RX)
 *   DATA_nOE        -> -1 (direct connection; legacy one-way buffer disabled)
 *   GPIO 10 (J1-10) -> nRST  (target system reset, open-drain active-low)
 *   GPIO 11 (J1-11) -> nTRST (target JTAG TAP reset, open-drain active-low)
 *   GPIO 20, 21, 22, 23, 19, 3 (J3-8..J3-5, J3-9, J1-13) -> Logical IO0..IO5 (non-strapping)
 */

#define ESP_PIN_TCK      CONFIG_PROBEX_PIN_TCK
#define ESP_PIN_TMS      CONFIG_PROBEX_PIN_TMS
#define ESP_PIN_TDI      CONFIG_PROBEX_PIN_TDI
#define ESP_PIN_TDO      CONFIG_PROBEX_PIN_TDO
#define ESP_PIN_DATA_NOE CONFIG_PROBEX_PIN_DATA_NOE
#define ESP_PIN_NRST     CONFIG_PROBEX_PIN_NRST
#define ESP_PIN_NTRST    CONFIG_PROBEX_PIN_NTRST

#define ESP_PIN_IO0      CONFIG_PROBEX_PIN_IO0
#define ESP_PIN_IO1      CONFIG_PROBEX_PIN_IO1
#define ESP_PIN_IO2      CONFIG_PROBEX_PIN_IO2
#define ESP_PIN_IO3      CONFIG_PROBEX_PIN_IO3
#define ESP_PIN_IO4      CONFIG_PROBEX_PIN_IO4
#define ESP_PIN_IO5      CONFIG_PROBEX_PIN_IO5

/* These are selectable clock requests, not measured wire throughput. */
#define ESP_JTAG_MAX_HZ      20000000U
#define ESP_SWD_MAX_HZ       20000000U
#if CONFIG_PROBEX_TWOWIRE_SPI
#define ESP_CJTAG_MAX_HZ     10000000U
#define ESP_CJTAG_BM_W0      0x00000537U /* sub-MHz + 1, 2, 4, 5, 8, 10 MHz */
#else
#define ESP_CJTAG_MAX_HZ      1000000U
#define ESP_CJTAG_BM_W0      0x00000003U
#endif
#define ESP_WCH_SDI_MAX_HZ   10000000U

/* Word 0: bit 0 = sub-MHz; bits 1,2,3,4,5,6,8,10,12,15,20 = integer MHz rates */
#define ESP_FREQ_BM_W0    0x0010957FU
/* Word 3: global bits 101 (100 kHz) and 107 (500 kHz) */
#define ESP_FREQ_BM_W3    0x00000820U

static inline bool esp_rate_supported_20m(uint32_t hz)
{
    if (hz == 100000U || hz == 500000U) {
        return true;
    }
    switch (hz) {
    case 1000000U:
    case 2000000U:
    case 3000000U:
    case 4000000U:
    case 5000000U:
    case 6000000U:
    case 8000000U:
    case 10000000U:
    case 12000000U:
    case 15000000U:
    case 20000000U:
        return true;
    default:
        return false;
    }
}

#endif /* PROBEX_ESP_BOARD_PINS_H */
