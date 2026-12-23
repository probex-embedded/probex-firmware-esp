# ProbeX ESP 固件（`probex-firmware-esp`）

[English](README.md) · [引脚定义](docs/PINOUT_zh.md) · [协议与配网](docs/PROTOCOL_zh.md) · [开发指南](docs/DEVELOPMENT_zh.md)

面向 **ESP32-C6**的自包含 ProbeX V2.0 无线调试与外设探针固件，基于 **ESP-IDF v6.1+** 构建。

通过 **Wi-Fi（IPv4 TCP 7799 端口）** 连接主机，可直接兼容 `probex-host-tools`（`probex-cli --probe tcp://<ip-or-mdns>:7799 probe-info`）。首次配网采用 **Bluetooth Low Energy（NimBLE）** 和乐鑫统一的 `network_provisioning` 协议（Security 1：Curve25519 + AES-CTR + PoP 校验）。

## 已启用的完整协议 Profile

单份镜像启用全部 ProbeX 调试与外设隧道：

| 隧道 ID | 功能 | 说明 |
| --- | --- | --- |
| `0x00` | 控制、能力发现、会话复位 | 标准 ProbeX V2.0 控制面 |
| `0x01` | RISC-V Debug | SBA、抽象命令、Progbuf、触发器；≥8 MHz、无需额外空闲时，46 拍 DMI 用一笔 48 拍 PARLIO 传输 |
| `0x02` | Raw 4-wire JTAG | 请求最高 20 MHz（PARLIO + 精确 GPIO 控制序列） |
| `0x03` | Arm CoreSight（SWD 与 JTAG） | 请求最高 20 MHz（SPI2 FIFO 轮询收发三线 SWD / PARLIO JTAG） |
| `0x04` | WCH Direct（SDI / RVSWD） | SDI 参考时钟最高 10 MHz（RMT）· RVSWD 最高 1 MHz（直连 GPIO） |
| `0x05` | Raw cJTAG（OScan1） | 请求最高 1 MHz（直连 GPIO） |
| `0x11` | 硬件 SPI2 + GDMA | 原生 FSPI IO_MUX `x1`/`x2` DMA（已移除 QSPI） |
| `0x80` | 逻辑 GPIO 与复位 | 6 路逻辑 GPIO（`IO0`–`IO5`）+ 开漏 `nRST`/`nTRST` |

以上能力以默认直连 C6 配置为前提。频率为请求值，并非实测保证。旧版单向缓冲器不支持双向调试模式。

> **安全说明：** ProbeX TCP `7799` 端口当前**不包含认证或加密**。请仅在隔离、可信的实验室局域网中使用。

## 目标硬件

| 特性 | ESP32-C6（`ESP32-C6-DevKitC-1 v1.2`） |
| --- | --- |
| CPU | 单核 32 位 RISC-V @ 160 MHz |
| SRAM | 512 KB HP SRAM（无 PSRAM） |
| 无线能力 | Wi-Fi 6 + BLE 5.3 + 802.15.4 |
| 核心分配 | 单核运行（配网完成后自动释放 BLE 内存） |
| 默认 `MAX_WIRE_PAYLOAD` | `4092` B |
| 控制台 / 烧录 | 原生 USB Serial/JTAG（GPIO 12/13） |

## ESP32-C6-DevKitC-1 v1.2 各协议脚位速查

完整 `J1`/`J3` 排针总览与 J-Link 20-Pin 对照表请见 [docs/PINOUT_zh.md](docs/PINOUT_zh.md)。已移除 QSPI，整个调试排针**零 strapping 引脚冲突**，所有默认引脚均在 `J1`/`J3` 排针上物理引出：

| ESP32-C6 GPIO | DevKitC-1 v1.2（丝印） | J-Link | 4-Wire JTAG | Arm SWD | cJTAG | WCH SDI | WCH RVSWD | SPI2（`0x11`） |
| ---: | --- | ---: | --- | --- | --- | --- | --- | --- |
| **GPIO 6** | `J1-5`（`6`） | **9** | **TCK** | **SWCLK** | **TCKC** | — | **SWCLK** | **SCLK** |
| **GPIO 7** | `J1-6`（`7`） | **7** | **TMS** | **SWDIO** | **TMSC** | **SDI**（开漏） | **SWDIO** | **MOSI** / `IO0` |
| **GPIO 18** | `J3-10`（`18`） | **5** | **TDI** | — | — | — | — | **CS#** |
| **GPIO 2** | `J1-12`（`2`） | **13** | **TDO** | — | — | — | — | **MISO** / `IO1` |
| **GPIO 10** | `J1-10`（`10`） | **15** | nRST（可选） | nRST（可选） | nRST（可选） | nRST（可选） | nRST（可选） | — |
| **GPIO 11** | `J1-11`（`11`） | **3** | nTRST（可选） | — | — | — | — | — |
| **GND** | `J1-15` / `J3-1,12,15`（`G`） | **偶脚** | **GND** | **GND** | **GND** | **GND** | **GND** | **GND** |

逻辑 GPIO（`0x80`）：`IO0`–`IO5` 对应 `GPIO 20, 21, 22, 23, 19, 3`（`J3-8..5`、`J3-9`、`J1-13`；DevKitC-1 v1.2 未引出 `GPIO 14`）。

## 构建方法

需要 **ESP-IDF v6.1.1+**。

```sh
source /path/to/esp-idf/export.sh

# ESP32-C6（入门级）
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32c6" set-target esp32c6
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig build flash monitor
```

所有引脚、TCP 端口、BLE PoP 与核心亲和性均可通过 `idf.py menuconfig` 中的 **ProbeX ESP Configuration** 菜单调整。

## 首次蓝牙配网（BLE）

1. 烧录并启动设备。当 NVS 中尚无 Wi-Fi 凭证时，固件会自动开启 **BLE 配网**，并在串口打印：
   - **BLE 名称：** `PROBEX-XXXXXX`
   - **PoP（校验码）：** `px-xxxxxx`（默认由 Wi-Fi STA MAC 派生，也可通过 `CONFIG_PROBEX_BLE_POP_CUSTOM` 固定）
2. 可使用以下任一方式完成 Wi-Fi 配置：
   - 乐鑫官方 **ESP BLE Prov** App（iOS / Android）
   - 命令行脚本：`python3 tools/ble_provision.py --name PROBEX-XXXXXX --pop px-xxxxxx --ssid <SSID> --pass <PASS>`
3. 连上路由器后，设备会通过 mDNS 广播 **`probex-xxxxxx.local`**（`_probex._tcp` 端口 `7799`）并启动 TCP `7799` 服务。
4. 使用 `probex-host-tools` 连接：
   ```sh
   probex-cli --probe tcp://probex-xxxxxx.local:7799 probe-info
   ```
5. Wi-Fi 断线采用退避重连，保留已保存的凭证。**重新配网：** 长按 **BOOT** 按键（ESP32-C6 为 `GPIO 9`）约 3 秒，或在 USB Serial/JTAG 控制台输入 `wifi-reset`。

## 许可证与来源

BSD-3-Clause。详见 [LICENSE](LICENSE)、[licenses/](licenses/) 与 [docs/SOURCE-PROVENANCE_zh.md](docs/SOURCE-PROVENANCE_zh.md)。
