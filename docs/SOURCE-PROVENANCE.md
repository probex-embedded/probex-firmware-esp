# Source Provenance

`probex-firmware-esp` is a self-contained repository. Selected portable ProbeX
firmware sources and license notices were imported directly so no sibling
repository or Git submodule is required to build:

- **`probex-embedded/probex-firmware`** at `ec464bd4f631c6633c29198db7cb14167ed3c972` and portable ProbeX core modules:
  - Portable core contracts (`probex_pal.h`, `board_hal.h`) and protocol engine
  - `components/probex_core/src/runtime/`
  - `components/probex_core/src/protocol/` (including `tunnel_spi.c`, `p5_protocol.c`)
  - `components/probex_core/src/target/` (Arm, RISC-V, WCH protocol layers)
  - `components/probex_core/src/jtag/` (portable `jtag_tap.c`, `jtag_gpio.c`, headers)
  - `components/probex_core/src/network/tcp_server.{c,h}` (lwIP raw TCP server)
  - `components/probex_core/src/usb/probex_vendor_tx_slots.{c,h}` and framing headers

ESP32-native platform, Wi-Fi/BLE provisioning, mDNS, transport glue, and board
backends (GPIO JTAG, Arm SWD/JTAG, OScan1 cJTAG, WCH SDI/RVSWD, Hardware SPI2+GDMA)
live under `main/` and `main/board_esp/`.

All BSD-3-Clause notices are retained in `LICENSE` and `licenses/`.
