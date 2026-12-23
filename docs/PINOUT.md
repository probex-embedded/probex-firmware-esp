# Pinout Guide (Standard J-Link 20-Pin)

[简体中文](PINOUT_zh.md) · [Protocol & BLE Setup](PROTOCOL.md) · [Development](DEVELOPMENT.md)

The debug interface maps directly onto the standard **ARM J-Link 20-pin (2.54 mm IDC)**
connector. **Hardware/software QSPI (`DQ2`/`DQ3`, `0x81`) has been removed**, so
**zero ESP32-C6 strapping pins** (`GPIO 4, 5, 8, 9, 15`) are used by the debug header.

## Per-Protocol Wiring Summary (ESP32-C6-DevKitC-1 v1.2)

| ESP32-C6 GPIO | DevKitC-1 v1.2 (Silk) | J-Link | 4-Wire JTAG | Arm SWD | cJTAG (OScan1) | WCH SDI | WCH RVSWD | SPI2 (`0x11`) |
| ---: | --- | ---: | --- | --- | --- | --- | --- | --- |
| **GPIO 6** | `J1-5` (`6`) | **9** | **TCK** | **SWCLK** | **TCKC** | — | **SWCLK** | **SCLK** |
| **GPIO 7** | `J1-6` (`7`) | **7** | **TMS** | **SWDIO** | **TMSC** | **SDI** (OD) | **SWDIO** | **MOSI** / `IO0` |
| **GPIO 18** | `J3-10` (`18`) | **5** | **TDI** | — | — | — | — | **CS#** |
| **GPIO 2** | `J1-12` (`2`) | **13** | **TDO** | — | — | — | — | **MISO** / `IO1` |
| **GPIO 10** | `J1-10` (`10`) | **15** | nRST (opt.) | nRST (opt.) | nRST (opt.) | nRST (opt.) | nRST (opt.) | — |
| **GPIO 11** | `J1-11` (`11`) | **3** | nTRST (opt.) | — | — | — | — | — |
| **GND** | `J1-15` / `J3-1,12,15` (`G`) | **Even** | **GND** | **GND** | **GND** | **GND** | **GND** | **GND** |

> Note: WCH SDI is open-drain (external pull-up recommended at high rates such as 10 MHz). Direct-wired 3.3 V targets only.

## J-Link 20-Pin Mapping (ESP32-C6-DevKitC-1 v1.2 Defaults)

Pin header numbers (`J1` = left header, `J3` = right header, viewed with the PCB antenna at the top) correspond to **ESP32-C6-DevKitC-1 v1.2** (`ESP32-C6-WROOM-1`).

| J-Link Pin | Standard Name | ProbeX Signal | ESP32-C6 GPIO | DevKitC-1 v1.2 Header (Silk) | Hardware Accelerator |
| ---: | --- | --- | ---: | --- | --- |
| **1** | `VTref` | Target 3.3 V reference | — | *(do not short to `3V3` if target is self-powered)* | Fixed 3.3 V target (no ADC/level shifter yet) |
| **2** | `NC` / `Vsupply` | Not connected | — | — | — |
| **3** | `nTRST` | JTAG TAP reset (open-drain) | **11** | `J1-11` (`11`) | Non-strapping GPIO |
| **4, 6, 8, 10, 12, 14, 16, 18, 20** | `GND` | Ground | **GND** | `J1-15`, `J3-1`, `J3-12`, `J3-15` (`G`) | — |
| **5** | `TDI` | JTAG `TDI` / SPI `CS#` | **18** | `J3-10` (`18`) | PARLIO TX `data[0]` / `FSPICS2` |
| **7** | `TMS / SWDIO` | `TMS` / `TMSC` / `SWDIO` / `RVSWD_IO` / `SDI` / SPI `MOSI` | **7** | `J1-6` (`7`) | **Native `FSPID` IO_MUX** · PARLIO TX/RX · RMT TX/RX (`80 MHz`, 12.5 ns/tick) |
| **9** | `TCK / SWCLK` | `TCK` / `TCKC` / `SWCLK` / `RVSWD_CLK` / SPI `SCLK` | **6** | `J1-5` (`6`) | **Native `FSPICLK` IO_MUX** · PARLIO TX data[2] / RX clk_in (nominal 20 MHz) |
| **11** | `RTCK` | Optional `IO0` | **20** | `J3-8` (`20`) | Non-strapping GPIO |
| **13** | `TDO / SWO` | JTAG `TDO` / SPI `MISO` | **2** | `J1-12` (`2`) | **Native `FSPIQ` IO_MUX** · PARLIO RX `data[0]` |
| **15** | `nSRST / nRST` | Target system reset (open-drain) | **10** | `J1-10` (`10`) | Non-strapping GPIO |
| **17** | `DBGRQ` | Optional `IO1` | **21** | `J3-7` (`21`) | Non-strapping GPIO |
| **19** | `DBGACK / 5V` | Optional `IO2` (do **not** feed 5 V into GPIO) | **22** | `J3-6` (`22`) | Non-strapping GPIO |

### Auxiliary & Internal Signals (Not on J-Link Header)

| Signal | ESP32-C6 GPIO | DevKitC-1 v1.2 Header (Silk) | Purpose |
| --- | ---: | --- | --- |
| `IO3, IO4, IO5` | **23, 19, 3** | `J3-5` (`23`), `J3-9` (`19`), `J1-13` (`3`) | Auxiliary non-strapping logical GPIOs (`0x80`). `IO4` uses `GPIO 19` because `GPIO 14` is not broken out on `ESP32-C6-WROOM-1`. |
| **`DATA_nOE`** | **`-1`** *(disabled)* | — | Default `CONFIG_PROBEX_PIN_DATA_NOE=-1` uses direct DevKit wiring. A legacy one-way output buffer (configurable via `menuconfig`, e.g. on free `GPIO 0`/`1`) is not supported for SWD, SDI, cJTAG, RVSWD, or SPI x1/x2. |

### ESP32-C6-DevKitC-1 v1.2 Board Header Reference (`J1` & `J3`)

Viewed from the top with the PCB antenna pointing **up** (USB-C connectors at the bottom):

| `J1` (Left) | Silk | ProbeX Assignment | `J3` (Right) | Silk | ProbeX Assignment |
| --- | --- | --- | --- | --- | --- |
| `J1-1` | `3V3` | Board 3.3 V rail | `J3-1` | `G` | **GND** |
| `J1-2` | `RST` | Board reset (`CHIP_PU`) | `J3-2` | `TX` | Reserved: UART0 TX (`GPIO 16` / `UART` USB-C) |
| `J1-3` | `4` | Free (strapping `MTMS`) | `J3-3` | `RX` | Reserved: UART0 RX (`GPIO 17` / `UART` USB-C) |
| `J1-4` | `5` | Free (strapping `MTDI`) | `J3-4` | `15` | Free (strapping `GPIO 15`) |
| `J1-5` | `6` | **`TCK / SWCLK / SPI_SCLK`** (J-Link 9) | `J3-5` | `23` | **`IO3`** (aux GPIO) |
| `J1-6` | `7` | **`TMS / SWDIO / SDI / MOSI`** (J-Link 7) | `J3-6` | `22` | **`IO2`** (J-Link 19, 3.3 V only) |
| `J1-7` | `0` | Free (non-strapping `GPIO 0`) | `J3-7` | `21` | **`IO1`** (J-Link 17) |
| `J1-8` | `1` | Free (non-strapping `GPIO 1`) | `J3-8` | `20` | **`IO0`** (J-Link 11) |
| `J1-9` | `8` | Onboard WS2812 RGB LED + strapping | `J3-9` | `19` | **`IO4`** (aux GPIO) |
| `J1-10` | `10` | **`nRST / nSRST`** (J-Link 15) | `J3-10` | `18` | **`TDI / SPI_CS#`** (J-Link 5) |
| `J1-11` | `11` | **`nTRST`** (J-Link 3) | `J3-11` | `9` | Onboard **BOOT** button (hold 3 s = Wi-Fi reset) |
| `J1-12` | `2` | **`TDO / SPI_MISO`** (J-Link 13) | `J3-12` | `G` | **GND** |
| `J1-13` | `3` | **`IO5`** (aux GPIO) | `J3-13` | `13` | Reserved: Native USB `D+` (`USB` USB-C) |
| `J1-14` | `5V` | Board 5 V rail | `J3-14` | `12` | Reserved: Native USB `D-` (`USB` USB-C) |
| `J1-15` | `G` | **GND** | `J3-15` | `G` | **GND** |
| `J1-16` | `NC` | Not connected | `J3-16` | `NC` | Not connected |

> **USB-C ports on ESP32-C6-DevKitC-1 v1.2:** Connect your host PC to the **`USB`** port (native USB Serial/JTAG on `GPIO 12/13`) for `idf.py flash monitor` and the `wifi-reset` console, as `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` is enabled by default. (`GPIO 14` is not broken out on `ESP32-C6-WROOM-1`, and `GPIO 24–30` are internal SPI Flash.)

## Clock Targets & Hardware Engines

| Transport | Max Clock | Hardware Engine | External Buffer Needed? |
| --- | ---: | --- | --- |
| **RISC-V & Arm JTAG** | **20 MHz** | PARLIO TX data lanes + RX (two TX samples per TCK), exact GPIO tails; common DMI/DAP: single 40/48/56/64-clock transfers | No |
| **Arm SWD** | **20 MHz** | SPI2 3-wire half-duplex, polled FIFO (no DMA) (`FSPICLK=6`, `FSPID=7` native IO_MUX) | No |
| **WCH SDI** | **10 MHz** | RMT TX+RX open-drain (`PLL_F80M`, 12.5 ns/tick) | No |
| **WCH RVSWD** | **1 MHz** | Direct GPIO | No |
| **cJTAG (OScan1)** | **1 MHz** | Direct GPIO | No |
| **Hardware SPI2 (`0x11`)** | `x1`/`x2` up to 80 MHz spec | SPI2 + GDMA (`6/7/2`, `CS#=18`) | No |

> **Verification status:** All rates are requested/nominal, not measured guarantees. The direct-wired board is fixed 3.3 V and has no target-side VTref measurement or level conversion; use 3.3 V targets only. Scope timing, signal integrity, and real-target tests are required before claiming the upper rates.
