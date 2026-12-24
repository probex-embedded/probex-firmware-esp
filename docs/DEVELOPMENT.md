# Development Guide

[简体中文](DEVELOPMENT_zh.md) · [Pinout](PINOUT.md) · [Protocol](PROTOCOL.md)

## Repository Layout

```text
probex-firmware-esp/
├── CMakeLists.txt                  # Top-level ESP-IDF project
├── partitions.csv                  # NVS + OTA_0/OTA_1 (>= 4 MB flash)
├── sdkconfig.defaults              # Shared lwIP core-locking, NimBLE, TWDT defaults
├── sdkconfig.defaults.esp32c6      # ESP32-C6 tuning (unicore, 4092 B payload, free BLE)
├── components/probex_core/         # Self-contained portable core + raw lwIP TCP server
├── main/
│   ├── app_main.c                  # Task creation & console CLI
│   ├── esp_pal.c                   # ESP-IDF PAL (cycle counter, timer, MAC UID, TWDT, RTC fault)
│   ├── esp_transport.c             # TCP-only owner implementing probex_transport.h
│   ├── wifi_prov.{c,h}             # NVS + Wi-Fi STA + NimBLE provisioning + BOOT button
│   ├── mdns_service.{c,h}          # _probex._tcp:7799 advertisement
│   └── board_esp/                  # Board HAL + full debug/SPI/GPIO backends
│       ├── board_pins.h            # Kconfig-backed J-Link 20-pin map & clock caps
│       ├── esp_gpio_fast.h         # IRAM w1ts/w1tc bank-0 GPIO helpers
│       ├── esp_parlio_wire.h       # Shared PARLIO TX+RX DMA helper (up to 20 MHz)
│       ├── esp_board_profile.c     # Capabilities, GPIO/reset hooks (QSPI removed)
│       ├── esp_jtag.c              # 4-wire RISC-V JTAG (PARLIO TX+RX DMA)
│       ├── esp_arm.c               # Arm SWD (polling SPI2 3-wire) + Arm JTAG (PARLIO)
│       ├── esp_cjtag.c             # IEEE 1149.7 OScan1 cJTAG (direct GPIO)
│       ├── esp_wch.c               # WCH SDI (RMT 80 MHz) + RVSWD (direct GPIO)
│       └── esp_spi.c               # Hardware SPI2 + GDMA x1/x2 (tunnel 0x11)
├── tools/swd_diag.py               # Read C6 SWD diagnostic counters
└── tools/ble_provision.py          # Desktop BLE Wi-Fi provisioning helper
```

## Build Commands

Only ESP32-C6 builds are enabled. Keep the project config inside the build directory:

```sh
source /path/to/esp-idf/export.sh

# ESP32-C6
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32c6" set-target esp32c6
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig build
```

> **Tip:** To avoid filling `/`, place ESP-IDF and `IDF_TOOLS_PATH` on a large
> partition (for example `/mnt/dde-data/esp`).

## Key Kconfig Options (`ProbeX ESP Configuration`)

| Option | ESP32-C6 default | Description |
| --- | --- | --- |
| `PROBEX_TCP_PORT` | `7799` | TCP listener port |
| `PROBEX_MAX_WIRE_PAYLOAD` | `4092` | Max ProbeX body bytes per frame |
| `PROBEX_ENGINE_CORE` | `-1` | No core selection is needed on C6 |
| `PROBEX_SWD_SPI_FAST` | `y` | Use the SPI2 FIFO directly. Disable to run ESP-IDF polling transactions. |
| `PROBEX_SWD_DIAGNOSTICS` | `n` | Keep SWD ACK counters and the first error in RAM for bench tests. |
| `PROBEX_SWD_COMBINE_REQUEST_ACK` | `y` | Send the SWD request and receive ACK in one SPI2 transaction. Disable for a two-transaction baseline |
| `PROBEX_BLE_POP_CUSTOM` | `""` | Custom PoP (empty derives `px-xxxxxx` from MAC) |
| `PROBEX_FREE_BLE_AFTER_PROV` | `y` | Release BLE memory after Wi-Fi provisioning |
| `PROBEX_PROV_RESET_GPIO` | `9` | Active-low button held 3 s to clear Wi-Fi creds |
| `PROBEX_PIN_*` | See [PINOUT.md](PINOUT.md) | Override any debug, SPI, reset, or logical GPIO pin |

Wi-Fi reconnects with exponential backoff (1/2/4/8/16/30 s), retaining saved credentials. Re-provision explicitly using BOOT or wifi-reset.

## Hardware Acceleration & Status

1. **Implemented (verified by cross-build, pending silicon/scope verification):**
   - **PARLIO TX+RX DMA (up to 20 MHz):** 4-wire JTAG (RV & Arm), plus exact GPIO control sequences. cJTAG OScan1 and WCH RVSWD use direct GPIO (1 MHz requested maximum); no unsupported one-way-buffer acceleration.
   - **SPI2 3-wire half-duplex polling (up to 20 MHz):** Arm SWD on native IO_MUX (`GPIO 6` / `GPIO 7`) with a session-held bus lock and direct FIFO access.
   - **RMT TX+RX at 80 MHz / 12.5 ns tick (up to 10 MHz):** WCH SDI open-drain on `GPIO 7`.
   - **SPI2 + GDMA `x1`/`x2` (tunnel `0x11`):** polling mode for short frames (`≤64 B`).
   - **Hot-path tuning:** `WIFI_PS_NONE` after BLE provisioning ends, direct FreeRTOS task notification wake (`xTaskNotifyGive`), `w1ts`/`w1tc` bank-0 GPIO helpers.
2. **Next (Hardware Bring-Up & Optimization):**
   - Scope-verify edge alignment, 20 MHz signal integrity, and real-target attach across all transports.
   - Qualify SBA read bursts on hardware. Dedicated `rtt_read` and `periodic_batch` callbacks remain unbound.

C6 PARLIO TX encodes TDI/TMS/TCK on three data lanes (two TX samples per TCK). RX uses actual TCK; exact GPIO control and tail sequences may be slower than the requested wire clock. The 64-bit protocol timestamp scales monotonic microseconds by nominal CPU frequency (1 µs resolution); GPIO timing still uses the native 32-bit cycle counter. CLI BLE provisioning requires the activated ESP-IDF environment and the test-specific Python dependencies (`install.sh --enable-test-specific`, then source export.sh again).

### Arm SWD request and ACK

In three-wire mode, SPI2 sends the 8-bit request header LSB first in the [SPI command phase](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/peripherals/spi_master.html#command-and-address-phases). One optional leading idle clock extends the command to 9 bits. The probe releases SWDIO and samples four clocks for reads (turnaround and three ACK bits) or five for writes (one more turnaround). There are no dummy clocks. Firmware checks ACK and ORUNDETECT before deciding whether to transfer data. A failed SPI transaction ends the exchange without replaying the request.

SWD packets and raw sequences use SPI2 at all 13 rates. The divider rounds up from the 80 MHz source to keep the nominal frequency within the request. See the [protocol guide](PROTOCOL.md) for the resulting rates. Static `SWJ_PINS` acquires GPIO separately. If SPI2 initialization fails, requests up to 1 MHz can fall back to slower GPIO.

With `CONFIG_PROBEX_SWD_SPI_FAST` enabled, ESP-IDF acquires SPI2 and sets up the clock and pins. SWD accesses the FIFO while it owns the bus. Each phase waits for UPDATE and USR to finish. A 10 ms timeout blocks subsequent transfers until reacquisition. TX lengths with a one-bit remainder modulo eight still use the driver's one-bit command followed by data. The packet engine checks each ACK before starting the write data phase. The FIFO path and request combining can be disabled independently.

On C6 SPI2 the first three received bits are ACK. On reads the fourth bit is D0. The packet adapter saves D0 and joins it to the following samples before checking parity. GPIO retains its turnaround bit and raw SWJ reads return the original samples. At acquisition the probe samples released SWCLK and chooses mode 0 for idle low or mode 3 for idle high. Matching the idle level avoids an extra rising edge between independent commands.

Run `python3 tests/test_c6_arm_spi.py` to test combined and split transfers, WAIT, FAULT and parity errors. With an OK response and two trailing idle clocks, combining drops reads from four SPI submissions to three and writes from three to two. Both take 48 wire clocks without a leading idle. Earlier C6 v0.1 captures with a DSLogic U3Pro16 at 500 MS/s and 1 GS/s verified all 13 clock rates, header bit order and turnaround clock counts.

### SWD diagnostics on ESP32-C6

Enable `CONFIG_PROBEX_SWD_DIAGNOSTICS` for an instrumented build. With the debug client disconnected, run `python3 tools/swd_diag.py HOST --clear` before a test and `python3 tools/swd_diag.py HOST` after it. The tool opens a V2 control session without sending SWD commands. The private control command 0x72 accepts `SWD1` followed by one byte (0 to read, 1 to read then clear). The 27 little-endian 32-bit words follow `swd_diag_report_t`. State lasts until clear or reboot. Counters wrap at 32 bits. Recording adds overhead.

Each sampled ACK has a counter, including OK, WAIT, FAULT and invalid values. ACK 7 is a sampled 111. A failure before sampling uses first_ack 8. Parity errors also count as ACK OK. The first event is latched across frames. Values of `first_kind` are 0 (none), 1 (non-OK ACK), 2 (parity), 3 (request failed), 4 (later phase failed) and 5 (sticky bits seen in a completed memory status read). A failed transfer may prevent that status read. No extra SWD transfers are issued to collect diagnostics.

For native memory reads, `address` is the frame base, `span` the current TAR base and `drw` the one-based DRW request number within that span. An AP read returns the preceding result, so the faulting request may be reporting an earlier access. The last two fields measure CPU cycles between packet starts and from the current start to first error detection. No target payload is retained.

### Native RP2350 SWD

Only a DPIDR probe with no response (ACK 7) tries Dormant-to-SWD once. Native SWD memory commands map AP indices 0 and 1 to the RP2350 APv2 components at `0x2000` and `0x4000` after verifying DPIDR, TARGETID and AP IDR. The AHB5-AP uses secure transfers only when SDeviceEn permits them. The probe restores CSW when it closes the batch. Other ADIv6 layouts require explicit APv2 addresses through DAP batches.

Run `python3 tests/test_c6_arm_memory.py` for selection, address banking, CSW restoration and ADIv5 regression cases. The RP2350 hardware test checks both Cortex-M33 CPUIDs (`0x411FD210`) and cross-checks writes through the other core's AP at all 13 rates. Reserve a scratch range before running a write test, save its contents and verify restoration through both APs.

**Known issue, investigation deferred (2026-12-24).** Native SWD attach and basic RAM reads and writes passed on Pico 2. Sustained SRAM reads through Core 1 (AP1) intermittently returned `IO_FAULT` at 10 and 20 MHz. A reset was reported during testing. Its timing was not captured, so its role in individual failures remains unconfirmed. Five incidents showed `ACK=FAULT` and `STICKYERR`. One showed only WAIT. No read parity errors were observed. If this recurs without an intentional reset, retain the first error record and correlate it with a timestamped reset trace.

### RISC-V RAM reads

In `idf.py menuconfig`, open **ProbeX ESP Configuration → Maximum PARLIO frames per RISC-V RAM read burst**. Choose 1 for single scans, 2 (default), 4 or 8. Use 1 as a baseline and qualify higher settings with the same target, clock and Wi-Fi load.

For four-wire JTAG at 8–20 MHz, the probe can combine consecutive SBDATA0 reads in the middle of an incrementing 32-bit RAM transfer. It prepares one waveform and reuses it for each group. A frame occupies 48, 56 or 64 clocks including the target's minimum idle and backoff. Longer delays and a single leftover word use the ordinary scanner. The 20 MHz path still protects up to three initial responses. The probe checks each group before issuing another, drains the pending response, checks SBCS and disables read-on-data before collecting the final prefetched word.

Run `python3 tests/test_c6_dmi_burst.py` to exercise all four settings. For 64 words at 20 MHz and two idle clocks, the simulated data scans use 64, 35, 21 and 14 TX/RX pairs respectively. The model substitutes single scans for protected responses and mocks SBA setup and cleanup. Measure target throughput, BUSY frequency and cancellation latency separately. A cancellation can arrive while a complete group is already on the wire.
