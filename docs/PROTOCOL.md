# Wire Protocol, Discovery & BLE Provisioning

[简体中文](PROTOCOL_zh.md) · [Pinout](PINOUT.md) · [Development](DEVELOPMENT.md)

## 1. Frame Format (TCP Port 7799)

`probex-firmware-esp` serves the exact **ProbeX V2.0** application frame format
over IPv4 TCP (default port `7799`, configurable via `CONFIG_PROBEX_TCP_PORT`)
using an lwIP raw TCP server.

| Byte offset | Request | Response |
| --- | --- | --- |
| `0` | Tunnel ID | Tunnel ID |
| `1` | Flags / frame class (ordinary request `0`, see Arm streams below) | Flags / frame class (`1` = response, bit 2 = error) |
| `2–3` | Nonzero request tag (LE) | Matching tag |
| `4–5` | Body length (LE) | Body length (LE) |
| `6` | Opcode | Opcode |
| `7` | Instance | Status |

- Maximum body length is `4092` B on ESP32-C6
  (`CONFIG_PROBEX_MAX_WIRE_PAYLOAD`, negotiated via `HELLO` and `GET_LIMITS`).
- Only one TCP client may own the probe session at a time. New connections are
  rejected (`tcp_abort`) while a session is active, resetting, or owned by USB.
- Both probe and host disable Nagle's algorithm (`TCP_NODELAY`).
- Clients must complete `CONTROL_OP_HELLO` within 5 seconds of connecting (and
  after `CONTROL_OP_RESET_SESSION`).
- TCP keepalive (`10 s` idle, `3 s` interval, `3` probes) and a `5 s` progress
  watchdog (incomplete request, stalled TX, or link drop) automatically clean up
  dead peers and release target pins.
- `CONTROL_OP_ENTER_BOOTLOADER` (`0x0A`) is not supported over TCP.
- When consecutive RISC-V read primitives (`0x03`, `0x07`, `0x10`, `0x1C`) are
  already queued in the TCP RX ring, the server may pack up to 15 replies
  (each ≤ 128 B) into one segment via `TCP_WRITE_FLAG_MORE` with a `2 ms` flush
  guard. Frame headers and boundaries are unchanged.
- For full ProbeX V2.0 framing, dual-transport arbitration, and command details,
  see the main ProbeX V2.0 Wire Protocol Specification (`ProbeX-Protocol.md`).

## 2. Tunnel Discovery

After `HELLO`, hosts query `ENUM_TUNNELS` and `GET_LIMITS` rather than assuming
features from a board name:

| Tunnel | Name | Version | Capability |
| --- | --- | --- | --- |
| `0x00` | Control | `2.0` | Session setup, `ENUM_TUNNELS`, `GET_LIMITS`, `RESET_SESSION` (plus bench-only `0x72` SWD diagnostics when `CONFIG_PROBEX_SWD_DIAGNOSTICS=y`) |
| `0x01` | RISC-V Debug | `1.32` | SBA, abstract register/memory access, progbuf, triggers |
| `0x02` | Raw JTAG | `1.4` | 4-wire IEEE 1149.1 scans (up to **20 MHz**, PARLIO TX+RX DMA) |
| `0x03` | Arm CoreSight | `1.4` | SWD (SPI2 3-wire) and JTAG-DP (PARLIO), up to **20 MHz** |
| `0x04` | WCH Direct | `1.0` | SDI (up to **10 MHz**, RMT 80 MHz) and RVSWD (up to **10 MHz**, SPI2) |
| `0x05` | Raw cJTAG | `1.4` | IEEE 1149.7 OScan1 (TCKC up to **10 MHz**, SPI2 + PCNT) |
| `0x11` | Hardware SPI2 | `1.3` | `x1`/`x2` GDMA transfers on native FSPI IO_MUX (QSPI removed) |
| `0x80` | Private GPIO/Reset | `2.0` | 6 logical GPIOs (`IO0`–`IO5`) + `nRST` / `nTRST` (wire format below) |

### Private GPIO / Reset Tunnel (`0x80` v2.0)

Requires `instance = 0`. Session reset or disconnect returns all 6 GPIOs to
input and releases both `nRST` and `nTRST`.

| Opcode | Operation | Request Body | Success Response Body / Notes |
| --- | --- | --- | --- |
| `0x01` | `GET_CAPS` | Empty | `gpio_mask:u8 (0x3F), reset_mask:u8 (0x03)` (bit 0=`nRST`, bit 1=`nTRST`) |
| `0x02` | `CONFIG` | `mask:u8, output_mask:u8, init_high_mask:u8` | Empty (`mask` non-zero subset of `0x3F`; `output_mask ⊆ mask`; `init_high_mask ⊆ output_mask`) |
| `0x03` | `READ` | `mask:u8` | `sampled_levels:u8` (bits outside `mask` are `0`) |
| `0x04` | `WRITE` | `mask:u8, high_mask:u8` | Empty (`high_mask ⊆ mask`; returns `NOT_CONFIGURED` if any selected line is not an output) |
| `0x05` | `RESET` | `line:u8 (0=nRST, 1=nTRST), op:u8 (0=query, 1=assert, 2=release)` | `asserted:u8 (0\|1)`; asserting `nTRST` while debug/SPI owns pins returns `RESOURCE_CONFLICT` |

> **Bench-only SWD Diagnostics (`Control 0x72`)**: Available only when built with
> `CONFIG_PROBEX_SWD_DIAGNOSTICS=y`. Request body is 5 bytes: ASCII `"SWD1"` +
> `clear:u8 (0=read, 1=read & clear)`. Response body is 108 bytes (`27 × u32`
> little-endian ACK counters and first-error metadata).

On C6, SWD phases (up to 64 bits) use the polled SPI2 FIFO. Tunnel `0x11` still uses GDMA. SWD uses an 80 MHz source and a divider that keeps the nominal SWCLK at or below the request. Requests of 3, 6, 12 and 15 MHz yield approximately 2.963, 5.714, 11.429 and 13.333 MHz respectively. The remaining nine rates divide evenly. These rates exclude gaps between transactions.

At 8 MHz and above, **only** dedicated RV DMI / Arm JTAG-DP scans may append 0–7 clocks in Run-Test/Idle. The requested minimum idle always comes first. For a 46-clock DMI frame, minimum idle values 0, 7 and 18 give 48, 56 and 64 TCK respectively. A 40-clock Arm scan already fits. One BYPASS bit adds one clock and rounds the scan up to 48. Slower links and raw JTAG vectors keep the exact requested count.

All 13 four-wire JTAG rates divide evenly from 240 MHz. Each waveform byte spans one TCK period. A raw 46-clock scan uses one DMA transfer with 46 clock pulses followed by two bytes that hold TCK low. For capture, the probe completes the last byte inside the receiver and clears unused bits before returning data. The target sees exactly 46 rising edges. Nominal rates exclude individual GPIO clocks and gaps between DMA blocks.

A 48-clock scan captures 6 TDO bytes and a 56-clock scan captures 7. Both use an 8-byte DMA buffer aligned to a whole 32-bit word. A mismatched receive count fails the scan without replay.

Ordinary reads (`0x12`), stream reads (`0x15`) and explicit SBA reads (`0x27`) assume repeatable RAM. Their aligned 32-bit SBA path and contiguous RTT RAM segments may use [multi-frame DMA](DEVELOPMENT.md#risc-v-ram-reads). The probe has no target memory map. Use exact SBA (width flag `0x80`) for MMIO, FIFOs and read-clear registers. Writes, exact operations and periodic samples keep their existing paths.

Four-wire `SEQUENCE` skips RX when no record requests TDO. Mixed sequences still capture all clocks and return only the selected bits.

Raw `EXECUTE` always clocks exactly the count in the request. A host using `probex-core` may explicitly call `jtag_execute_packed_allow_idle` to append zero TMS/TDI pairs to a complete four-wire vector whose final TAP state is proven idle. The host hides those TDO bits; the firmware does not infer state or change the raw wire ABI.

On ESP32-C6, ARM `SWJ_PINS` can drive the clock, mode/data, JTAG TDI and target reset. To assert `nTRST`, release the debug session first and use the GPIO/Reset tunnel (`0x80`).

Supported debug clock steps:
- **JTAG / Arm JTAG / Arm SWD:** `100 kHz, 500 kHz, 1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20 MHz` (**13 steps**)
- **cJTAG / RVSWD (direct wiring, `DATA_nOE = -1`):** `100 kHz, 500 kHz, 1, 2, 4, 5, 8, 10 MHz` (**8 steps**). These are clocks within an SPI2 transaction. With `PROBEX_TWOWIRE_SPI` off, only the first three rates are available.
- **WCH SDI:** `100 kHz, 500 kHz, 1–10 MHz` (**12 steps**). A regular slot spans 12 reference periods. Open-drain rise time limits the usable rate.
- **Hardware SPI2 (`0x11`):** `50 kHz – 80 MHz` (upper bound, rounded down to an available divider rate and reported in integer Hz)

### Arm streams in 0.7.0

Check for C6 Arm v1.4 with `ENUM_TUNNELS`. Both producers use tunnel `0x03`, opcode `0x10`. Select the format in header byte 1 (FLAGS) of the first request with parameters. No separate handshake is needed. Stop the sole active producer with `03 00 TT TT 00 00 10 00`, using a fresh nonzero little-endian tag TT TT. Responses and pushes omit the mode bits.

Older C6 clients must set RTT request flags to `0x20` and move continuous sampling to opcode `0x10` with flags `0x10`. Parameter and push layouts are unchanged. Bounded USB captures still use flags `0`. C6 does not implement that format. Arm opcode `0x11` is reserved for SWO.

### SEGGER RTT push over SWD

Start one up-channel with opcode `0x10` and flags `0x20`. The subscription uses SWD APSEL only. Use one-shot up/down transfers (`0x08`) for APv2. All fields below are little-endian.

- Start with a 16-byte body `<IIHBBI` containing the word-aligned control block address, SWD clock in Hz, maximum data bytes per frame (1 to negotiated body limit minus 12, up to 4080 on C6), AP index, channel (0–15) and idle poll interval (1–1000 ms). Success returns an empty normal response.
- Read pushes with the start tag, opcode `0x10` and flags `0x0B`. The prefix `<HHII` contains byte count, zero, sampled WrOff and updated RdOff, followed by the bytes. Empty polls send nothing. A terminal error has flags `0x07`, nonzero status and no body.
- Stop with an empty request using the same opcode and a fresh tag. Drain any earlier pushes until the matching normal response. Its `<III` fields count idle polls, frames and payload bytes modulo 2³². Only stop and session reset are accepted during streaming. Disconnect also ends the subscription.

Keep the RAM region reserved and use a single reader. The probe caches the header and descriptor, polls both cursors when idle and rechecks metadata every 32 polls, on cursor changes and before committing RdOff. A conflicting change terminates the stream. The probe advances RdOff before host receipt, so disconnects can lose in-flight data.

### Continuous SWD sampling

Start with opcode `0x10` and flags `0x10`. Use `0x07` for a single batch. As with RTT, start returns an empty response, pushes reuse the start tag with flags `0x0B`, and terminal errors use `0x07` flags. Only stop or session reset is permitted while active. Disconnect also releases the sampler.

- Start with little-endian `<IBIHHI` for SWD Hz, AP index, address, byte width, samples per frame and minimum period in microseconds (zero for maximum speed). Append up to seven `<IH` address/width pairs. Use repeatable, word-aligned RAM reads, positive widths divisible by four and at most 64 bytes total per sample. The frame must fit the negotiated limit and samples × period must not exceed 250000 µs.
- Each push starts with `<IHH` for timer Hz, total width and sample count. Each record contains a 64-bit issue timestamp in timer ticks followed by the regions in request order. Use timestamps to detect gaps. If both buffers fill, acquisition pauses until a buffer is free. Missed periods are never replayed.
- Send an empty `0x10` with flags zero with a new tag to stop. Drain queued pushes until the matching response. The three little-endian uint32 counters report frames handed to TX, buffered samples discarded at stop and episodes of backpressure that delayed acquisition. The latter counts pauses, not missed samples.

### Arm DAP batches

Read the operation limit from byte 1 of the Arm capabilities reply (`0x0A`). This firmware accepts up to 64 operations per `0x0B` request within the negotiated frame sizes and the existing 20 ms clock budget. Split requests at slower clocks or for expensive operations. Use the returned completion count and ACK on failure. Never replay a partially executed batch blindly.

At 20 MHz, SWD batches of four or more operations can use dedicated GPIO for reads. Writes and ORUNDETECT transfers retain SPI2 timing. Consecutive SWD APv2 reads of the same register share the selection, with fresh data and status checks on each operation.

## 3. Bluetooth LE Wi-Fi Provisioning

- Framework: Espressif `espressif/network_provisioning` over **NimBLE**
  (`wifi_provisioning` was removed in ESP-IDF v6.0).
- Security: **Security 1** (Curve25519 key exchange, AES-CTR encryption, PoP).
- Advertising name: `PROBEX-XXXXXX` (last 3 bytes of Wi-Fi STA MAC).
- Default PoP: **`probex1234`** (override with `CONFIG_PROBEX_BLE_POP_CUSTOM`; leave empty to derive `px-xxxxxx` from the MAC).
- Service UUID: `b4df5a1c-3f6b-f4bf-ea4a-820304901a02`.
- After provisioning completes, credentials are stored in NVS. When
  `CONFIG_PROBEX_FREE_BLE_AFTER_PROV=y` (default on ESP32-C6), BLE controller
  and host RAM are freed to maximize heap and eliminate 2.4 GHz coexistence jitter.
- **Desktop CLI script:** From an activated ESP-IDF shell with `test-specific` dependencies installed (`$IDF_PATH/install.sh --enable-test-specific`):
  ```sh
  python3 tools/ble_provision.py --name PROBEX-XXXXXX --ssid <SSID> --pass <PASS>
  ```
- **Mobile app (`ESP BLE Prov`):** Tap **"I don't have a QR code"** on the QR scanner screen, select `PROBEX-XXXXXX`, and enter PoP `probex1234`.
- **BLE capabilities note:** `ESP BLE Prov` displays provisioning protocol capabilities (`wifi_scan`, `wifi_prov`, `sec1`), not ProbeX debug capabilities. Query ProbeX capabilities over TCP `7799` via `probe-info`.

```mermaid
sequenceDiagram
    participant U as Phone / CLI
    participant E as ProbeX ESP
    participant R as Wi-Fi Router
    participant H as probex-cli
    E->>E: No creds in NVS -> start NimBLE prov
    U->>E: Connect PROBEX-XXXXXX (Security 1 + PoP: probex1234)
    U->>E: Send SSID + password
    E->>R: Associate STA & DHCP
    R-->>E: IPv4 address
    E->>E: Save NVS, optionally free BLE RAM
    E->>E: Start TCP :7799 (mDNS disabled by default)
    H->>E: tcp://<IP>:7799 (HELLO)
    E-->>H: Capabilities & limits
```

## 4. Finding the IP & Optional mDNS

**mDNS is disabled by default** (`CONFIG_PROBEX_ENABLE_MDNS=n`). After provisioning, locate the IP via:
1. **`USB` serial console (`115200` baud):** read `Connected! IP: x.x.x.x` or run `wifi-status`.
2. **Router DHCP client list:** look for hostname `probex-xxxxxx` (e.g. `PROBEX-023630` → `probex-023630`).

If you enable `CONFIG_PROBEX_ENABLE_MDNS=y` in `menuconfig`, the firmware also advertises:

| Field | Value |
| --- | --- |
| Hostname | `probex-xxxxxx.local` |
| Service | `_probex._tcp` |
| Port | `7799` (`CONFIG_PROBEX_TCP_PORT`) |
| TXT `board` | `esp32c6` |
| TXT `proto` | `2.0` |
| TXT `serial` | `PXESP-XXXXXX` |

## 5. Serial Console Commands

Connect to the native USB Serial/JTAG port (`115200` baud / `idf.py monitor`):

- `wifi-status` — Show serial, hostname, IP, and BLE provisioning state
- `wifi-reset` — Clear stored Wi-Fi credentials from NVS and reboot into BLE provisioning
- `help` — List commands

## 6. Security Notice

TCP port `7799` transmits **unencrypted, unauthenticated** ProbeX frames. Do not
expose it to untrusted networks or forward it over the internet.

### Arm Native Debug (`0x0E`)

The native Arm mask is `0x0003DFFE`. Bits 1–11 select actions. Bit 12 extends APv2 with point operations and register batches. Read-register operation 12 is nested under action 11 and only needs bit 11. Bit 13 is reserved. Bits 14–17 indicate confirmed FPB exhaustion, reset/lockup reporting on WAIT, grouped execution points and opt-in extended DWT receipts. For action 7 with a retained watchpoint and extended receipts enabled, allow 60 bytes. RESULT replays the receipt without repeating the mutation.

- **Action 11 (APv2 core operations)**: 24-byte little-endian body
  `[11, operation, wait_ms:u16, hz:u32, token:u32, argument:u32, base:u64]` with
  a 4 KiB aligned component base below `2^52`. Supports status (`1`), halt (`2`),
  resume (`3`), step (`4`), wait (`5`), result (`9`), step with registers (`10`),
  and register read (`12`, halted core with wait/token/argument zero). Each call
  preserves/restores CSW security attributes and reserves `(27 + 4 × N) × 512`
  clocks (`N = 68` for register snapshots, `16` otherwise); fall back to explicit
  APv2 transfers before execution if the reservation exceeds `500 ms` or the
  reply would not fit.
- **Action 10 (step with register snapshot)**: Uses the `STEP` header and a new
  nonzero mutation token. On success, the 32-byte receipt is followed by 17
  little-endian `u32` words (`R0–R15, xPSR`). Failure/cleanup errors and `RESULT`
  return only the 32-byte receipt. Never retry the step after an ambiguous reply.
## Arm APv2 memory and RTT

Use an attached, powered DPv3. JTAG requires JTAG-DP protocol v1 in Run-Test/Idle. Keep the selected DP and clock unchanged for the request. Component addresses are 4 KiB aligned and below 2^52. They select the MEM-AP independently of the target memory address.

The empty Arm `GET_DFP_CAPS` query (0x0A) retains the v1 layout. Send a single byte `02` for v2. At offset 2 the little-endian 16-bit mask advertises SWD read/write in bits 0/1, JTAG read/write in bits 2/3, TAR high in bit 4 and SWD/JTAG RTT in bits 5/6. Check the matching bit before use. Older probes may reject the extended query.

- For MEM_READ and MEM_WRITE (0x03 and 0x04), use AP zero and set byte 11 to 1. Append the little-endian 64-bit component base to the 12-byte header. Set byte 11 to 3 when appending an additional 32-bit target address high word. Write data follows the extended header. A failed write may already have changed memory. Never replay it.
- For RTT (0x08), keep the direction in bit 7 and channel in bits 0–3. Set exactly one route bit in byte 11, 0x40 for SWD or 0x20 for JTAG. Use AP zero and append the same component base. Down data starts at byte 20. Do not substitute APSEL zero if the probe lacks support.
- For register batches (0x09), require native action bits 11 and 12. Set bit 7 of the count and append the component base after the items. For native debug (0x0E), use action 11 as the APv2 envelope, put the actual action at byte 1 and the base at byte 16. Stop receipts and execution points are scoped to the component.

Run `python3 tests/arm_native_contract.py` for offline SWD and JTAG checks. The fixture covers posted reads, 1 KiB TAR boundaries, ring wrap, route rejection and CSW restoration.

### RISC-V Debug v1.32

For four-wire JTAG use `0x41` to enumerate and validate TAPs and IR lengths, then select a TAP with `0x01`. Fixed-length scans and raw GPCR reset require a confirmed single TAP.
