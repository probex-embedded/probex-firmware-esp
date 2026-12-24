# ProbeX ESP 固件（`probex-firmware-esp`）

[English](README.md) · [引脚定义](docs/PINOUT_zh.md) · [协议与配网](docs/PROTOCOL_zh.md) · [开发指南](docs/DEVELOPMENT_zh.md)

面向 **ESP32-C6**的自包含 ProbeX V2.0 无线调试与外设探针固件，基于 **ESP-IDF v6.1+** 构建。

通过 **Wi-Fi（IPv4 TCP 7799 端口）** 连接主机，可直接兼容 `probex-host-tools`（`probex-cli --probe tcp://<ip-or-mdns>:7799 probe-info`）。首次配网采用 **Bluetooth Low Energy（NimBLE）** 和乐鑫统一的 `network_provisioning` 协议（Security 1：Curve25519 + AES-CTR + PoP 校验）。

## 已启用的完整协议 Profile

单份镜像启用全部 ProbeX 调试与外设隧道：

| 隧道 ID | 功能 | 说明 |
| --- | --- | --- |
| `0x00` | 控制、能力发现、会话复位 | 标准 ProbeX V2.0 控制面 |
| `0x01` | RISC-V Debug | SBA、抽象命令、Progbuf、触发器。≥8 MHz 时，连续 32 位 RAM 读取支持 [PARLIO 多帧传输](docs/DEVELOPMENT_zh.md#risc-v-连续-ram-读取) |
| `0x02` | Raw 4-wire JTAG | 请求最高 20 MHz（PARLIO + 精确 GPIO 控制序列） |
| `0x03` | Arm CoreSight（SWD 与 JTAG） | 请求最高 20 MHz（SPI2 FIFO 轮询收发三线 SWD / PARLIO JTAG） |
| `0x04` | WCH Direct（SDI / RVSWD） | SDI 参考时钟最高 10 MHz（RMT）· RVSWD 最高 10 MHz（SPI2） |
| `0x05` | Raw cJTAG（OScan1） | TCKC 最高 10 MHz（SPI2 + PCNT） |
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

首次烧录启动时，NVS 中没有 Wi-Fi 凭证，固件会自动开启 **BLE 配网**：

- **BLE 广播名：** `PROBEX-XXXXXX`（取自 Wi-Fi STA MAC 后 3 字节）
- **默认 PoP（校验码）：** **`probex1234`**（可通过 `CONFIG_PROBEX_BLE_POP_CUSTOM` 修改；留空则按 MAC 生成 `px-xxxxxx`）

> 仅支持 **2.4 GHz Wi-Fi**（ESP32-C6 不支持 5 GHz）。

### 方式 A：手机 App 配网（ESP BLE Prov）

1. 打开乐鑫官方 **ESP BLE Prov** App（iOS / Android）。
2. 在扫码界面下方点击 **“I don't have a QR code”**（没有二维码）进入手动模式。
3. 选择 **`PROBEX-XXXXXX`**，输入 PoP **`probex1234`**。
4. 选择你的 2.4 GHz Wi-Fi 并输入密码，等待连接完成。

### 方式 B：电脑端脚本配网（`tools/ble_provision.py`）

1. 确保已安装 ESP-IDF 的 `test-specific` Python 依赖（包含 `bleak`、`protobuf`、`cryptography`，仅需执行一次）：
   ```sh
   $IDF_PATH/install.sh --enable-test-specific
   source $IDF_PATH/export.sh
   ```
2. 执行配网脚本（`--pop` 默认即为 `probex1234`，可省略）：
   ```sh
   python3 tools/ble_provision.py \
     --name PROBEX-XXXXXX \
     --ssid <你的2.4G_Wi-Fi名称> \
     --pass <Wi-Fi密码>
   ```
   *(若自定义了 PoP，可额外传 `--pop <自定义PoP>`。)*

### 获取实际 IP 并开始使用

出于兼容性考虑，固件**默认关闭 mDNS**（如需开启，可在 `menuconfig` 中启用 `CONFIG_PROBEX_ENABLE_MDNS`）。配网成功后，可用以下任一方式获取实际 IPv4 地址：

1. **查看串口（最直接）：** 连接到开发板的 **`USB`** 口（`115200` 波特率），配网成功会打印 `Connected! IP: x.x.x.x (tcp://x.x.x.x:7799)`，随时输入 `wifi-status` 也可查询。
2. **查看路由器 DHCP 列表：** 搜索主机名 **`probex-xxxxxx`**（对应 BLE 名称小写，如 `PROBEX-023630` → `probex-023630`）。

拿到 IP 后，用 `probex-host-tools` 验证连接：

```sh
probex-cli --probe tcp://<IP>:7799 probe-info
```

**重新配网：** 长按开发板 **BOOT** 按键（`GPIO 9`）约 3 秒，或在 **`USB`** 串口控制台输入 `wifi-reset`。Wi-Fi 临时断线会按指数退避自动重连，不会清空已保存凭证。

## 板载 RGB 状态灯（GPIO 8）

ESP32-C6-DevKitC-1 板载 WS2812 RGB 灯通过 RMT TX 通道驱动（默认亮度 20%，支持通过控制指令 `0x28` 调整 `0–100%`）：

| 灯光效果 | 状态含义 |
| --- | --- |
| **红灯快闪**（200 ms） | 错误（如 TCP 端口绑定失败） |
| **蓝灯呼吸**（~1.6 s） | BLE 配网中 |
| **琥珀色慢闪**（500 ms） | Wi-Fi 连接中 / 未连接 |
| **紫灯常亮** | 正在调试目标（调试引脚已被占用） |
| **青灯常亮** | TCP 上位机已连接（空闲待命） |
| **绿灯常亮** | Wi-Fi 已连接，TCP 服务就绪（等待上位机） |

## 许可证与来源

BSD-3-Clause。详见 [LICENSE](LICENSE)、[licenses/](licenses/) 与 [docs/SOURCE-PROVENANCE_zh.md](docs/SOURCE-PROVENANCE_zh.md)。
