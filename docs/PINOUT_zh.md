# 引脚定义指南（标准 J-Link 20-Pin）

[English](PINOUT.md) · [协议与配网](PROTOCOL_zh.md) · [开发指南](DEVELOPMENT_zh.md)

调试接口直接映射到标准 **ARM J-Link 20-Pin（2.54 mm IDC）** 排针。已**移除硬件/软件 QSPI（`DQ2`/`DQ3`、`0x81`）**，因此整个调试排针**不占用任何 ESP32-C6 strapping 引脚**（完全避开 `GPIO 4, 5, 8, 9, 15`）。

## 各调试协议脚位速查表（ESP32-C6-DevKitC-1 v1.2）

| ESP32-C6 GPIO | DevKitC-1 v1.2（丝印） | J-Link | 4-Wire JTAG | Arm SWD | cJTAG（OScan1） | WCH SDI | WCH RVSWD | SPI2（`0x11`） |
| ---: | --- | ---: | --- | --- | --- | --- | --- | --- |
| **GPIO 6** | `J1-5`（`6`） | **9** | **TCK** | **SWCLK** | **TCKC** | — | **SWCLK** | **SCLK** |
| **GPIO 7** | `J1-6`（`7`） | **7** | **TMS** | **SWDIO** | **TMSC** | **SDI**（开漏） | **SWDIO** | **MOSI** / `IO0` |
| **GPIO 18** | `J3-10`（`18`） | **5** | **TDI** | — | — | — | — | **CS#** |
| **GPIO 2** | `J1-12`（`2`） | **13** | **TDO** | — | — | — | — | **MISO** / `IO1` |
| **GPIO 10** | `J1-10`（`10`） | **15** | nRST（可选） | nRST（可选） | nRST（可选） | nRST（可选） | nRST（可选） | — |
| **GPIO 11** | `J1-11`（`11`） | **3** | nTRST（可选） | — | — | — | — | — |
| **GND** | `J1-15` / `J3-1,12,15`（`G`） | **偶脚** | **GND** | **GND** | **GND** | **GND** | **GND** | **GND** |

> 注：WCH SDI 为开漏单线，高速（如 10 MHz）建议外接上拉电阻；所有协议均仅支持 3.3 V 目标板。

## J-Link 20-Pin 映射（ESP32-C6-DevKitC-1 v1.2 默认值）

排针编号（正面朝上、天线朝上时：`J1` 为左侧排针，`J3` 为右侧排针）直接对应 **ESP32-C6-DevKitC-1 v1.2**（模组 `ESP32-C6-WROOM-1`）。

| J-Link 引脚 | 标准名称 | ProbeX 信号 | ESP32-C6 GPIO | DevKitC-1 v1.2 排针（丝印） | 硬件加速引擎 |
| ---: | --- | --- | ---: | --- | --- |
| **1** | `VTref` | 目标板 3.3 V 参考 | — | *（目标板自供电时勿与 `3V3` 短接）* | 固定 3.3 V（暂未接 ADC / 电平转换） |
| **2** | `NC` / `Vsupply` | 空脚 | — | — | — |
| **3** | `nTRST` | JTAG TAP 复位（开漏） | **11** | `J1-11`（`11`） | 非 strapping GPIO |
| **4, 6, 8, 10, 12, 14, 16, 18, 20** | `GND` | 地 | **GND** | `J1-15`、`J3-1`、`J3-12`、`J3-15`（`G`） | — |
| **5** | `TDI` | JTAG `TDI` / SPI `CS#` | **18** | `J3-10`（`18`） | PARLIO TX `data[0]` / `FSPICS2` |
| **7** | `TMS / SWDIO` | `TMS` / `TMSC` / `SWDIO` / `RVSWD_IO` / `SDI` / SPI `MOSI` | **7** | `J1-6`（`7`） | **原生 `FSPID` IO_MUX** · PARLIO TX/RX · RMT TX/RX（`80 MHz`，12.5 ns/tick） |
| **9** | `TCK / SWCLK` | `TCK` / `TCKC` / `SWCLK` / `RVSWD_CLK` / SPI `SCLK` | **6** | `J1-5`（`6`） | **原生 `FSPICLK` IO_MUX** · PARLIO TX data[2] / RX clk_in（标称 20 MHz） |
| **11** | `RTCK` | 可选 `IO0` | **20** | `J3-8`（`20`） | 非 strapping GPIO |
| **13** | `TDO / SWO` | JTAG `TDO` / SPI `MISO` | **2** | `J1-12`（`2`） | **原生 `FSPIQ` IO_MUX** · PARLIO RX `data[0]` |
| **15** | `nSRST / nRST` | 目标系统复位（开漏） | **10** | `J1-10`（`10`） | 非 strapping GPIO |
| **17** | `DBGRQ` | 可选 `IO1` | **21** | `J3-7`（`21`） | 非 strapping GPIO |
| **19** | `DBGACK / 5V` | 可选 `IO2`（**严禁**将 5 V 接入 GPIO） | **22** | `J3-6`（`22`） | 非 strapping GPIO |

### 辅助与板内控制信号（不引出到 J-Link 排针）

| 信号 | ESP32-C6 GPIO | DevKitC-1 v1.2 排针（丝印） | 用途 |
| --- | ---: | --- | --- |
| `IO3, IO4, IO5` | **23, 19, 3** | `J3-5`（`23`）、`J3-9`（`19`）、`J1-13`（`3`） | 预留辅助非 strapping 逻辑 GPIO（隧道 `0x80`）。因 `ESP32-C6-WROOM-1` 未引出 `GPIO 14`，`IO4` 使用 `GPIO 19`。 |
| **`DATA_nOE`** | **`-1`** *（禁用）* | — | 默认 `CONFIG_PROBEX_PIN_DATA_NOE=-1`（开发板直连）。旧版外置单向缓冲器（可通过 `menuconfig` 改配空闲的 `GPIO 0`/`1`）不支持 SWD、SDI、cJTAG、RVSWD 或 SPI x1/x2。 |

### ESP32-C6-DevKitC-1 v1.2 排针总览（`J1` 与 `J3`）

开发板正面朝上、PCB 天线朝**上**（两个 USB-C 接口在下方）：

| `J1`（左侧） | 丝印 | ProbeX 分配 | `J3`（右侧） | 丝印 | ProbeX 分配 |
| --- | --- | --- | --- | --- | --- |
| `J1-1` | `3V3` | 板载 3.3 V 电源 | `J3-1` | `G` | **GND** |
| `J1-2` | `RST` | 开发板复位（`CHIP_PU`） | `J3-2` | `TX` | 保留：UART0 TX（`GPIO 16` / `UART` 口） |
| `J1-3` | `4` | 空闲（strapping `MTMS`） | `J3-3` | `RX` | 保留：UART0 RX（`GPIO 17` / `UART` 口） |
| `J1-4` | `5` | 空闲（strapping `MTDI`） | `J3-4` | `15` | 空闲（strapping `GPIO 15`） |
| `J1-5` | `6` | **`TCK / SWCLK / SPI_SCLK`**（J-Link 9） | `J3-5` | `23` | **`IO3`**（辅助 GPIO） |
| `J1-6` | `7` | **`TMS / SWDIO / SDI / MOSI`**（J-Link 7） | `J3-6` | `22` | **`IO2`**（J-Link 19，仅限 3.3 V） |
| `J1-7` | `0` | 空闲（非 strapping `GPIO 0`） | `J3-7` | `21` | **`IO1`**（J-Link 17） |
| `J1-8` | `1` | 空闲（非 strapping `GPIO 1`） | `J3-8` | `20` | **`IO0`**（J-Link 11） |
| `J1-9` | `8` | 板载 WS2812 RGB 灯 + strapping | `J3-9` | `19` | **`IO4`**（辅助 GPIO） |
| `J1-10` | `10` | **`nRST / nSRST`**（J-Link 15） | `J3-10` | `18` | **`TDI / SPI_CS#`**（J-Link 5） |
| `J1-11` | `11` | **`nTRST`**（J-Link 3） | `J3-11` | `9` | 板载 **BOOT** 按键（长按 3 秒重置 Wi-Fi） |
| `J1-12` | `2` | **`TDO / SPI_MISO`**（J-Link 13） | `J3-12` | `G` | **GND** |
| `J1-13` | `3` | **`IO5`**（辅助 GPIO） | `J3-13` | `13` | 保留：原生 USB `D+`（`USB` 口） |
| `J1-14` | `5V` | 板载 5 V 电源 | `J3-14` | `12` | 保留：原生 USB `D-`（`USB` 口） |
| `J1-15` | `G` | **GND** | `J3-15` | `G` | **GND** |
| `J1-16` | `NC` | 空脚 | `J3-16` | `NC` | 空脚 |

> **ESP32-C6-DevKitC-1 v1.2 双 USB-C 口说明：** 固件默认启用 `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`，请将电脑连接到标有 **`USB`** 的接口（原生 USB Serial/JTAG，对应 `GPIO 12/13`）进行 `idf.py flash monitor` 烧录、查看配网 PoP 和输入 `wifi-reset`。（模组 `ESP32-C6-WROOM-1` 未引出 `GPIO 14`，`GPIO 24–30` 为内部 SPI Flash 严禁连接。）

## 目标频率与硬件引擎

| 传输协议 | 最高频率 | 硬件加速引擎 | 是否需要外置缓冲器 |
| --- | ---: | --- | --- |
| **RISC-V 与 Arm JTAG** | **20 MHz** | PARLIO TX 数据位 + RX（每 TCK 两个 TX 采样），短尾 GPIO；常见 DMI/DAP 可单笔传 40/48/56/64 拍 | 否 |
| **Arm SWD** | **20 MHz** | SPI2 FIFO（轮询，无 DMA） 3 线半双工（`FSPICLK=6`、`FSPID=7` 原生 IO_MUX） | 否 |
| **WCH SDI** | **10 MHz** | RMT TX+RX 开漏（`PLL_F80M`，12.5 ns/tick） | 否 |
| **WCH RVSWD** | **10 MHz** | SPI2 | 否 |
| **cJTAG（OScan1）** | **10 MHz** | SPI2 + PCNT | 否 |
| **硬件 SPI2（`0x11`）** | `x1`/`x2` 最高 80 MHz 规格 | SPI2 + GDMA（`6/7/2`，`CS#=18`） | 否 |

> **验证状态：** 表中均为请求/参考频率，不代表实测保证。当前固定 3.3 V，未实现 VTref 测量或电平转换，仅连接 3.3 V 目标。上限需进行实际波形、信号完整性和目标板联调。
