# 线协议、发现与蓝牙配网

[English](PROTOCOL.md) · [引脚定义](PINOUT_zh.md) · [开发指南](DEVELOPMENT_zh.md)

## 1. 帧格式（TCP 7799 端口）

`probex-firmware-esp` 通过 lwIP 原始 TCP 服务端在 IPv4 TCP（默认端口 `7799`，可通过 `CONFIG_PROBEX_TCP_PORT` 配置）上提供完全兼容的 **ProbeX V2.0** 应用帧格式。

| 字节偏移 | 请求 | 响应 |
| --- | --- | --- |
| `0` | Tunnel ID | Tunnel ID |
| `1` | Flags / 帧类别（普通请求为 `0`，Arm 推流见下文） | Flags / 帧类别（`1` = 响应，bit 2 = 错误） |
| `2–3` | 非零请求 tag（小端） | 匹配 tag |
| `4–5` | Body 字节长度（小端） | Body 字节长度（小端） |
| `6` | Opcode | Opcode |
| `7` | Instance | Status |

- 单帧最大 body 长度：ESP32-C6 默认 `4092` B（`CONFIG_PROBEX_MAX_WIRE_PAYLOAD`，通过 `HELLO` 与 `GET_LIMITS` 协商）。
- 同一时刻仅允许一个 TCP 客户端占用调试会话；在会话活动、清理复位或 USB 占用期间会直接拒绝新连接（`tcp_abort`）。
- 探针与主机两端均须关闭 Nagle 算法（`TCP_NODELAY`）。
- 客户端建立连接后（以及成功执行 `CONTROL_OP_RESET_SESSION` 后）须在 5 秒内完成 `CONTROL_OP_HELLO`。
- 开启 TCP keepalive（空闲 `10 s`、间隔 `3 s`、探测 `3` 次）与 `5 s` 进度看门狗（半帧超时、发送停滞或链路断开），异常断线后自动清理会话并释放目标引脚。
- TCP 会话不支持 `CONTROL_OP_ENTER_BOOTLOADER`（`0x0A`）。
- 当 TCP RX 环中已排队多条连续 RISC-V 读原语（`0x03`、`0x07`、`0x10`、`0x1C`）时，服务端可通过 `TCP_WRITE_FLAG_MORE` 将最多 15 条响应（单条 ≤ 128 B）合包发送，并以 `2 ms` 兜底刷新；各帧帧头与边界不变。
- 完整的 ProbeX V2.0 应用帧格式、双传输仲裁与通用命令规格见主协议文档（`ProbeX-Protocol.zh-CN.md`）。

## 2. 隧道能力发现

主机完成 `HELLO` 后，通过 `ENUM_TUNNELS` 与 `GET_LIMITS` 动态获取能力：

| 隧道 | 名称 | 版本 | 能力 |
| --- | --- | --- | --- |
| `0x00` | Control | `2.0` | 会话建立、`ENUM_TUNNELS`、`GET_LIMITS`、`RESET_SESSION`（开启 `CONFIG_PROBEX_SWD_DIAGNOSTICS=y` 时另含台架诊断 `0x72`） |
| `0x01` | RISC-V Debug | `1.32` | SBA、抽象寄存器/内存读写、Progbuf、触发器 |
| `0x02` | Raw JTAG | `1.4` | 4 线 IEEE 1149.1 扫描（最高 **20 MHz**，PARLIO TX+RX DMA） |
| `0x03` | Arm CoreSight | `1.4` | SWD（SPI2 3 线）与 JTAG-DP（PARLIO），最高 **20 MHz** |
| `0x04` | WCH Direct | `1.0` | SDI（参考频率最高 **10 MHz**，RMT）与 RVSWD（最高 **10 MHz**，SPI2） |
| `0x05` | Raw cJTAG | `1.4` | IEEE 1149.7 OScan1（TCKC 最高 **10 MHz**，SPI2 + PCNT） |
| `0x11` | 硬件 SPI2 | `1.3` | 原生 FSPI IO_MUX `x1`/`x2` GDMA 传输（已移除 QSPI） |
| `0x80` | 私有 GPIO/复位 | `2.0` | 6 路逻辑 GPIO（`IO0`–`IO5`）+ `nRST` / `nTRST`（线格式见下表） |

### 私有 GPIO / 复位通道（`0x80` v2.0）

要求 `instance = 0`。会话重置或断开时，6 路 GPIO 全部恢复为输入并释放 `nRST` 与 `nTRST`。

| Opcode | 操作 | 请求 Body | 成功响应 Body / 说明 |
| --- | --- | --- | --- |
| `0x01` | `GET_CAPS` | 空 | `gpio_mask:u8 (0x3F), reset_mask:u8 (0x03)`（bit 0=`nRST`，bit 1=`nTRST`） |
| `0x02` | `CONFIG` | `mask:u8, output_mask:u8, init_high_mask:u8` | 空（`mask` 为 `0x3F` 非空子集；`output_mask ⊆ mask`；`init_high_mask ⊆ output_mask`） |
| `0x03` | `READ` | `mask:u8` | `sampled_levels:u8`（`mask` 之外的位恒为 `0`） |
| `0x04` | `WRITE` | `mask:u8, high_mask:u8` | 空（`high_mask ⊆ mask`；所选引脚未配置为输出时返回 `NOT_CONFIGURED`） |
| `0x05` | `RESET` | `line:u8 (0=nRST, 1=nTRST), op:u8 (0=查询, 1=拉低, 2=释放)` | `asserted:u8 (0\|1)`；调试/SPI 占用引脚时拉低 `nTRST` 返回 `RESOURCE_CONFLICT` |

> **台架专用 SWD 诊断（`Control 0x72`）**：仅在启用 `CONFIG_PROBEX_SWD_DIAGNOSTICS=y` 时可用。请求体为 5 字节：ASCII `"SWD1"` + `clear:u8`（`0`=仅读，`1`=读后清除）；响应体为 108 字节（27 个小端 `u32` ACK 计数与首错元数据）。

C6 的 SWD 短相位（最多 64 位）使用 SPI2 FIFO 轮询，普通 SPI 隧道 `0x11` 仍用 GDMA。SWD 用 80 MHz 时钟源选择不超过请求值的分频档。请求 3、6、12、15 MHz 时，标称 SWCLK 分别约为 2.963、5.714、11.429、13.333 MHz。其余 9 档可整除。档位表示传输期间的时钟频率，不含事务间隙。

8 MHz 及以上，仅 RV DMI 和 Arm JTAG-DP 的专用扫描允许在满足最小空闲拍数后，在 Run-Test/Idle 多发 0～7 拍。典型 DMI 帧本身 46 拍，要求至少空闲 0、7、18 拍时，实际分别为 48、56、64 拍。Arm 单 TAP 的 40 拍不用补，另有一个 BYPASS 位时则从 41 补到 48。低速与原始 JTAG 均保持请求拍数。

四线 JTAG 的 13 档时钟均可由 240 MHz 硬件分频得到。每个波形字节表示一个 TCK 周期。原始 46 拍扫描用一次 DMA 发送 46 拍，随后两个字节保持 TCK 为低。仅在采集时，探针为接收器内部补足最后一个字节，返回前清除多余位。目标只看到 46 个上升沿。单拍 GPIO 操作和 DMA 块之间的间隔不计入标称频率。

48 拍和 56 拍分别接收 6 和 7 字节 TDO，DMA 缓冲区容量均按 32 位对齐到 8 字节。驱动回报的长度必须与有效接收长度一致，否则本次扫描失败，固件不会重发。

普通读取（`0x12`）、流式读取（`0x15`）和显式 SBA 读取（`0x27`）按可重复读取的 RAM 处理。对齐的 32 位 SBA 读和 RTT 环形缓冲区的连续 RAM 段可使用[多帧 DMA](DEVELOPMENT_zh.md#risc-v-连续-ram-读取)。探针没有目标内存映射，MMIO、FIFO 和读清寄存器请使用精确 SBA（宽度标志 `0x80`）。写入、精确操作和周期采样沿用原路径。

四线 `SEQUENCE` 整批均未要求 TDO 时跳过 RX。混合序列仍采集所有时钟，仅返回选中的位。

原始 `EXECUTE` 始终精确执行报文指定的拍数。上位机可显式调用 `probex-core` 的 `jtag_execute_packed_allow_idle`：仅在完整四线向量的终态已确认为空闲时，补发 TMS=TDI=0 的时钟，并在返回时屏蔽多采的 TDO。固件不猜测 TAP 状态，也不改变原始线协议。

ESP32-C6 的 ARM `SWJ_PINS` 可控制时钟、模式/数据、JTAG TDI 和目标复位。若要拉低 `nTRST`，请先释放调试会话，再使用 GPIO/复位通道（`0x80`）。

可选调试时钟请求值（非实测保证）：
- **JTAG / Arm JTAG / Arm SWD：** `100 kHz, 500 kHz, 1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20 MHz`（**13 档**）
- **cJTAG / RVSWD（直连 `DATA_nOE = -1`）：** `100 kHz, 500 kHz, 1, 2, 4, 5, 8, 10 MHz`（**8 档**）。表中为 SPI2 事务内时钟。关闭 `PROBEX_TWOWIRE_SPI` 后仅支持前三档。
- **WCH SDI：** `100 kHz, 500 kHz, 1–10 MHz`（**12 档**）。每个常规时隙为 12 个参考周期，开漏上升时间会限制实际可用档位。
- **硬件 SPI2（`0x11`）：** `50 kHz – 80 MHz`（请求值为上限，选择不超限的分频档位，按整数 Hz 回报）

### Arm 推流与 0.7.0 迁移

先通过 `ENUM_TUNNELS` 确认 C6 的 Arm 隧道为 v1.4。两种推流共用 `0x03 / 0x10`，只在带参数的首个请求中设置帧头第 1 字节（FLAGS）。无需额外握手。用新标签发送空请求 `03 00 TT TT 00 00 10 00` 即可停止当前流，TT TT 为小端非零标签。只允许一条流，响应和推送不回显模式位。

旧客户端需将 RTT 请求的 FLAGS 从 `0` 改为 `0x20`，连续采样改用操作码 `0x10` 和 FLAGS `0x10`。请求体和数据帧布局不变。USB 定量采样仍用 FLAGS `0`，C6 不支持该格式。Arm 操作码 `0x11` 留给 SWO。

### 通过 SWD 主动推送 SEGGER RTT 数据

使用 `0x10` 和 FLAGS `0x20` 订阅一个 SWD APSEL 上行通道。APv2 使用单次传输。原有单次上行和下行仍使用 `0x08`。以下字段均为小端序。

- 启动请求体为 16 字节 `<IIHBBI`，依次为 4 字节对齐的控制块地址、SWD 时钟频率（Hz）、单帧数据上限（1 至协商的帧体上限减 12，C6 最大 4080）、AP 索引、通道号（0–15）和空闲轮询间隔（1–1000 ms）。成功时返回空的普通响应。
- 推送帧沿用启动请求的标签和操作码，标志为 `0x0B`。前缀 `<HHII` 依次为数据字节数、零、采样时的 WrOff 和更新后的 RdOff，随后是数据。空轮询不发帧。终止错误帧的标志为 `0x07`，状态非零，帧体为空。
- 停止时使用新标签发送同一操作码的空请求。继续接收先前排队的推送帧，直到收到对应标签的普通响应。响应体 `<III` 依次统计空闲轮询次数、帧数和数据字节数，均为 32 位无符号计数。订阅期间只接受停止和会话重置。断线也会结束订阅。

订阅期间请保留对应 RAM，确保只有一个读取方。探针缓存控制块头和描述符，空闲时读取两个游标，每 32 次轮询、游标变化时及提交 RdOff 前复核元数据。检测到冲突时终止推送。探针在主机收到数据前已推进 RdOff，断线可能丢失在途数据。

### SWD 连续周期采样

使用 `0x10` 和 FLAGS `0x10` 开始采样，原有单批采样保留 `0x07`。启动成功返回空响应。推送帧沿用启动标签，标志为 `0x0B`，终止错误帧标志为 `0x07`。采样期间只允许停止或重置会话，断线自动释放采样器。

- 启动请求体使用小端序 `<IBIHHI`，依次为 SWD 频率（Hz）、AP 索引、地址、字节宽度、每帧样本数和最小周期（µs，零表示全速）。可追加最多七组 `<IH` 地址和宽度。只用于可重复读取的 RAM，地址须按 4 字节对齐，宽度须为 4 的正整数倍，每个样本合计最多 64 字节。帧体须满足协商上限，样本数乘以周期不得超过 250000 µs。
- 推送帧以 `<IHH` 开头，依次为计时器频率（Hz）、总宽度和样本数。每个样本以 64 位发起时间戳（计时器刻度）开头，随后按请求顺序存放各区域数据。两个缓冲区均满时暂停采集，腾出空间后恢复，不补采错过的周期。可通过时间戳识别间隙。
- 停止时用新标签发送FLAGS 为零的空 `0x10` 请求，继续接收排队的推送帧，直到收到对应响应。响应包含三个小端序 uint32 计数，依次为已交给发送端的帧数、停止时丢弃的缓冲样本数和因双缓冲已满而推迟采样的次数。最后一项按暂停事件计数，不能直接换算成漏采的样本数。

### Arm DAP 批处理

从 Arm 能力响应（`0x0A`）的第 1 字节（偏移 1）获取操作数上限。本版每次 `0x0B` 请求最多执行 64 个操作，仍受协商帧长和 20 ms 时钟预算限制。低速或复杂操作应拆分请求。失败时检查已完成数量和 ACK，避免重复执行已完成的操作。

20 MHz 下，包含至少 4 个操作的 SWD 批次可用 Dedicated GPIO 加速读取。写入和 ORUNDETECT 传输沿用 SPI2。同一批内连续读取同一 APv2 寄存器时复用选择状态，每次都重新读取数据并检查状态。

## 3. 蓝牙 LE 配网（BLE Provisioning）

- 框架：乐鑫 `espressif/network_provisioning` + **NimBLE**（ESP-IDF v6.0 已移除旧版 `wifi_provisioning`）。
- 安全模式：**Security 1**（Curve25519 密钥交换、AES-CTR 加密、PoP 校验）。
- 广播名称：`PROBEX-XXXXXX`（取自 Wi-Fi STA MAC 后三字节）。
- 默认 PoP：**`probex1234`**（可通过 `CONFIG_PROBEX_BLE_POP_CUSTOM` 修改；留空则按 MAC 生成 `px-xxxxxx`）。
- 服务 UUID：`b4df5a1c-3f6b-f4bf-ea4a-820304901a02`。
- 配网成功后凭证保存至 NVS。当开启 `CONFIG_PROBEX_FREE_BLE_AFTER_PROV=y`（ESP32-C6 默认开启）时，自动释放 BLE 控制器与协议栈内存，提升可用堆并降低 2.4 GHz 共存抖动。
- **电脑端配网脚本：** 在已激活 ESP-IDF 并安装 `test-specific` 依赖（`$IDF_PATH/install.sh --enable-test-specific`）的终端中执行：
  ```sh
  python3 tools/ble_provision.py --name PROBEX-XXXXXX --ssid <SSID> --pass <PASS>
  ```
- **手机 App 配网（ESP BLE Prov）：** 在扫码界面点击 **“I don't have a QR code”**，手动选择 `PROBEX-XXXXXX` 并输入 PoP `probex1234`。
- **关于 BLE 显示的设备能力：** 官方 `ESP BLE Prov` App 仅展示配网协议能力（如 `wifi_scan`、`wifi_prov`、`sec1`），不展示 ProbeX 调试能力；调试能力请连上 TCP `7799` 后通过 `probe-info` 获取。

```mermaid
sequenceDiagram
    participant U as 手机 App / CLI
    participant E as ProbeX ESP
    participant R as Wi-Fi 路由器
    participant H as probex-cli
    E->>E: NVS 无凭证 -> 启动 NimBLE 配网
    U->>E: 连接 PROBEX-XXXXXX（Security 1 + PoP: probex1234）
    U->>E: 下发 SSID 与密码
    E->>R: 发起 STA 关联与 DHCP
    R-->>E: 分配 IPv4 地址
    E->>E: 保存至 NVS，按需释放 BLE RAM
    E->>E: 启动 TCP :7799（默认关闭 mDNS）
    H->>E: tcp://<IP>:7799 (HELLO)
    E-->>H: 返回能力与缓冲区上限
```

## 4. IP 获取与可选 mDNS

**mDNS 默认关闭**（`CONFIG_PROBEX_ENABLE_MDNS=n`）。配网成功后通过以下方式获取 IP：
1. **`USB` 串口（`115200` 波特率）：** 查看 `Connected! IP: x.x.x.x` 日志，或随时输入 `wifi-status`。
2. **路由器 DHCP 列表：** 查找主机名 `probex-xxxxxx`（如 `PROBEX-023630` → `probex-023630`）。

若在 `menuconfig` 中开启 `CONFIG_PROBEX_ENABLE_MDNS=y`，设备会额外广播：

| 字段 | 值 |
| --- | --- |
| 主机名 | `probex-xxxxxx.local` |
| 服务类型 | `_probex._tcp` |
| 端口 | `7799`（`CONFIG_PROBEX_TCP_PORT`） |
| TXT `board` | `esp32c6` |
| TXT `proto` | `2.0` |
| TXT `serial` | `PXESP-XXXXXX` |

## 5. 串口控制台命令

通过原生 USB Serial/JTAG 端口（`115200` 波特率 / `idf.py monitor`）输入：

- `wifi-status` — 查看序列号、主机名、IP 与 BLE 配网状态
- `wifi-reset` — 清除 NVS 中的 Wi-Fi 凭证并重启进入 BLE 配网
- `help` — 显示命令列表

## 6. 安全提示

TCP `7799` 端口传输的是**未加密、未认证**的 ProbeX 原始帧。请勿暴露在不可信网络中，也不要做公网端口映射。

### Arm 原生调试（`0x0E`）

Arm 原生调试能力掩码为 `0x0003DFFE`。位 1–11 对应动作，位 12 扩展 APv2 断点和寄存器批处理。动作 11 内的读寄存器操作 12 只要求位 11。位 13 保留。位 14–17 分别表示确认 FPB 已满、WAIT 报告复位或锁死、批量执行断点和可选的 DWT 扩展回执。动作 7 请求扩展回执且保留观察点时，主机需接收 60 字节。RESULT 只读回执，不重复执行。

- **动作 11（APv2 核操作）**：24 字节小端请求体 `[11, 操作, wait_ms:u16, hz:u32, token:u32, argument:u32, base:u64]`，`base` 按 4 KiB 对齐且小于 `2^52`。支持状态（`1`）、暂停（`2`）、恢复（`3`）、单步（`4`）、等待（`5`）、回执查询（`9`）、单步带快照（`10`）以及停机寄存器读取（`12`，等待/令牌/参数均为零）。每次调用保留并恢复 CSW 安全属性，预留 `(27 + 4 × N) × 512` 个时钟周期（快照 `N = 68`，其余 `16`）；若预留超 `500 ms` 或回包超限，执行前改用显式 APv2 访问。
- **动作 10（单步带寄存器快照）**：沿用 `STEP` 头部与新的非零操作令牌。成功时 32 字节回执后附 17 个小端 `u32`（`R0–R15、xPSR`）；失败、清理错误及 `RESULT` 均只返回 32 字节回执。响应不确定时禁止重发单步。


### RISC-V 调试 v1.32

四线 JTAG 用 `0x41` 枚举并验证 TAP 和 IR 长度，用 `0x01` 选择 TAP。仅在确认单 TAP 后启用固定长度扫描和原始 GPCR 复位。
