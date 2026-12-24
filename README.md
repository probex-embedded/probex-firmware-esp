# ProbeX ESP Firmware (`probex-firmware-esp`)

[简体中文](README.zh-CN.md) · [Pinout](docs/PINOUT.md) · [Protocol & BLE Setup](docs/PROTOCOL.md) · [Development](docs/DEVELOPMENT.md)

Self-contained ProbeX V2.0 wireless debug and peripheral probe firmware for
**ESP32-C6**, built on **ESP-IDF v6.1+**.

Connects over **Wi-Fi (IPv4 TCP port 7799)** and works directly with
`probex-host-tools` (`probex-cli --probe tcp://<ip-or-mdns>:7799 probe-info`).
First-time Wi-Fi setup uses **Bluetooth Low Energy (NimBLE)** via Espressif's
unified `network_provisioning` protocol (Security 1 with Curve25519 + AES-CTR + PoP).

## Enabled Profiles

All ProbeX profiles are enabled for the default direct-wired C6 image. The clock rates below are selectable requests, not HIL-qualified throughput. A legacy one-way buffer configuration cannot support bidirectional debug modes.

| Tunnel | Function | Notes |
| --- | --- | --- |
| `0x00` | Control, discovery, reset | Standard ProbeX V2.0 control plane |
| `0x01` | RISC-V Debug | SBA, abstract commands, program buffer, triggers. [PARLIO bursts](docs/DEVELOPMENT.md#risc-v-ram-reads) for contiguous 32-bit RAM reads at ≥8 MHz |
| `0x02` | Raw 4-wire JTAG | Up to 20 MHz requested (PARLIO + exact GPIO control sequences) |
| `0x03` | Arm CoreSight (SWD & JTAG) | Up to 20 MHz requested (polled SPI2 FIFO for 3-wire SWD / PARLIO JTAG) |
| `0x04` | WCH Direct (SDI / RVSWD) | SDI reference up to 10 MHz (RMT) · RVSWD up to 1 MHz (direct GPIO) |
| `0x05` | Raw cJTAG (OScan1) | Up to 1 MHz requested (direct GPIO) |
| `0x11` | Hardware SPI2 + GDMA | `x1`/`x2` DMA on native FSPI IO_MUX (QSPI removed) |
| `0x80` | Logical GPIO & Reset | 6 logical GPIOs (`IO0`–`IO5`) + open-drain `nRST`/`nTRST` |

> **Security notice:** ProbeX TCP port `7799` has **no
> authentication or encryption**. Use on an isolated, trusted lab LAN only.

## Target Hardware

| Feature | ESP32-C6 (`ESP32-C6-DevKitC-1 v1.2`) |
| --- | --- |
| CPU | 1× 32-bit RISC-V @ 160 MHz |
| SRAM | 512 KB HP SRAM (no PSRAM) |
| Radio | Wi-Fi 6 + BLE 5.3 + 802.15.4 |
| Core Allocation | Single core (BLE freed after provisioning) |
| Default `MAX_WIRE_PAYLOAD` | `4092` B |
| Console / Flash | Native USB Serial/JTAG (GPIO 12/13) |

## ESP32-C6-DevKitC-1 v1.2 Per-Protocol Pinout Summary

See [docs/PINOUT.md](docs/PINOUT.md) for the full `J1`/`J3` header map and J-Link 20-pin table. QSPI has been removed, so **zero strapping pins** are used, and every default GPIO is physically broken out on `J1`/`J3`:

| ESP32-C6 GPIO | DevKitC-1 v1.2 (Silk) | J-Link | 4-Wire JTAG | Arm SWD | cJTAG | WCH SDI | WCH RVSWD | SPI2 (`0x11`) |
| ---: | --- | ---: | --- | --- | --- | --- | --- | --- |
| **GPIO 6** | `J1-5` (`6`) | **9** | **TCK** | **SWCLK** | **TCKC** | — | **SWCLK** | **SCLK** |
| **GPIO 7** | `J1-6` (`7`) | **7** | **TMS** | **SWDIO** | **TMSC** | **SDI** (OD) | **SWDIO** | **MOSI** / `IO0` |
| **GPIO 18** | `J3-10` (`18`) | **5** | **TDI** | — | — | — | — | **CS#** |
| **GPIO 2** | `J1-12` (`2`) | **13** | **TDO** | — | — | — | — | **MISO** / `IO1` |
| **GPIO 10** | `J1-10` (`10`) | **15** | nRST (opt.) | nRST (opt.) | nRST (opt.) | nRST (opt.) | nRST (opt.) | — |
| **GPIO 11** | `J1-11` (`11`) | **3** | nTRST (opt.) | — | — | — | — | — |
| **GND** | `J1-15` / `J3-1,12,15` (`G`) | **Even** | **GND** | **GND** | **GND** | **GND** | **GND** | **GND** |

Logical GPIOs (`0x80`): `IO0`–`IO5` map to `GPIO 20, 21, 22, 23, 19, 3` (`J3-8..5`, `J3-9`, `J1-13`; `GPIO 14` is not broken out on DevKitC-1 v1.2).

## Build

Requires **ESP-IDF v6.1.1+**.

```sh
source /path/to/esp-idf/export.sh

# ESP32-C6 (entry-level)
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32c6" set-target esp32c6
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig build flash monitor
```

All GPIO pins, TCP port, BLE PoP, and core affinity can be customized via `idf.py menuconfig` under **ProbeX ESP Configuration**.

## First-Time Wi-Fi Setup (Bluetooth LE)

When no Wi-Fi credentials are stored in NVS, the firmware automatically starts **BLE provisioning**:

- **BLE Name:** `PROBEX-XXXXXX` (last 3 bytes of the Wi-Fi STA MAC)
- **Default PoP (password):** **`probex1234`** (configurable via `CONFIG_PROBEX_BLE_POP_CUSTOM`; leave empty to derive per-device `px-xxxxxx` from the MAC)

> **2.4 GHz Wi-Fi only** (ESP32-C6 does not support 5 GHz).

### Option A: Mobile App (`ESP BLE Prov`)

1. Open Espressif's **ESP BLE Prov** app (iOS / Android).
2. On the QR scanner screen, tap **"I don't have a QR code"** for manual setup.
3. Select **`PROBEX-XXXXXX`** and enter PoP **`probex1234`**.
4. Choose your 2.4 GHz Wi-Fi network and enter the password.

### Option B: Desktop CLI (`tools/ble_provision.py`)

1. One-time setup — install ESP-IDF's `test-specific` Python dependencies (`bleak`, `protobuf`, `cryptography`):
   ```sh
   $IDF_PATH/install.sh --enable-test-specific
   source $IDF_PATH/export.sh
   ```
2. Run the provisioning script (`--pop` defaults to `probex1234`):
   ```sh
   python3 tools/ble_provision.py \
     --name PROBEX-XXXXXX \
     --ssid <YOUR_2G4_SSID> \
     --pass <WIFI_PASSWORD>
   ```
   *(Pass `--pop <custom>` if you changed `CONFIG_PROBEX_BLE_POP_CUSTOM`.)*

### Find the Assigned IP & Connect

**mDNS is disabled by default** (enable `CONFIG_PROBEX_ENABLE_MDNS` in `menuconfig` if desired). After provisioning completes, find the IPv4 address using either method:

1. **Serial console (recommended):** Connect to the **`USB`** port (`115200` baud). The firmware logs `Connected! IP: x.x.x.x (tcp://x.x.x.x:7799)`, and you can run `wifi-status` at any time.
2. **Router DHCP client list:** Look for hostname **`probex-xxxxxx`** (lowercase BLE name, e.g. `PROBEX-023630` → `probex-023630`).

Then verify with `probex-host-tools`:

```sh
probex-cli --probe tcp://<IP>:7799 probe-info
```

**Re-provisioning:** Hold the **BOOT** button (`GPIO 9`) for ~3 seconds, or send `wifi-reset` over the **`USB`** Serial/JTAG console. Temporary Wi-Fi outages retry with bounded exponential backoff without erasing saved credentials.

## Onboard RGB Status LED (GPIO 8)

The ESP32-C6-DevKitC-1 onboard WS2812 RGB LED is driven via an unused RMT TX channel (default brightness 20%; adjustable `0–100%` via control opcode `0x28`):

| Pattern | Meaning |
| --- | --- |
| **Red fast blink** (200 ms) | Error (e.g. TCP bind failure) |
| **Blue breathing** (~1.6 s) | BLE provisioning active |
| **Amber slow blink** (500 ms) | Connecting to Wi-Fi |
| **Purple solid** | Debug transport active (pins owned) |
| **Cyan solid** | TCP client connected (idle) |
| **Green solid** | Wi-Fi connected, TCP listening |

## License & Provenance

BSD-3-Clause. See [LICENSE](LICENSE), [licenses/](licenses/), and [docs/SOURCE-PROVENANCE.md](docs/SOURCE-PROVENANCE.md).
