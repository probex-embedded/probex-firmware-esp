# 代码来源说明

`probex-firmware-esp` 是一个完全自包含的仓库。以下可移植 ProbeX 源码及许可证声明已直接导入本仓库，无需外部兄弟仓库或 Git 子模块即可独立构建：

- **`probex-embedded/probex-firmware`**（commit `ec464bd4f631c6633c29198db7cb14167ed3c972`）及可移植 ProbeX 核心模块：
  - 可移植核心接口契约（`probex_pal.h`、`board_hal.h`）与协议引擎
  - `components/probex_core/src/runtime/`
  - `components/probex_core/src/protocol/`（含 `tunnel_spi.c`、`p5_protocol.c`）
  - `components/probex_core/src/target/`（Arm、RISC-V、WCH 协议层）
  - `components/probex_core/src/jtag/`（可移植的 `jtag_tap.c`、`jtag_gpio.c` 与头文件）
  - `components/probex_core/src/network/tcp_server.{c,h}`（lwIP 原始 TCP 服务端）
  - `components/probex_core/src/usb/probex_vendor_tx_slots.{c,h}` 与帧头文件

ESP32 原生平台层、Wi-Fi/BLE 配网、mDNS、传输层胶水与板级后端（GPIO JTAG、Arm SWD/JTAG、OScan1 cJTAG、WCH SDI/RVSWD、硬件 SPI2+GDMA）均位于 `main/` 与 `main/board_esp/`。

全部 BSD-3-Clause 许可证文本已保留在 `LICENSE` 与 `licenses/` 中。
