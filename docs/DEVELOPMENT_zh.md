# 开发指南

[English](DEVELOPMENT.md) · [引脚定义](PINOUT_zh.md) · [协议与配网](PROTOCOL_zh.md)

## 仓库结构

```text
probex-firmware-esp/
├── CMakeLists.txt                  # 顶层 ESP-IDF 工程
├── partitions.csv                  # NVS + OTA_0/OTA_1 分区（支持 >= 4 MB Flash）
├── sdkconfig.defaults              # 公共配置（lwIP 核心锁、NimBLE、TWDT）
├── sdkconfig.defaults.esp32c6      # ESP32-C6 调优（单核、4092 B 载荷、释放 BLE）
├── components/probex_core/         # 自包含可移植核心 + lwIP 原始 TCP 服务端
├── main/
│   ├── app_main.c                  # 任务调度与串口控制台
│   ├── esp_pal.c                   # ESP-IDF PAL（周期计数、定时器、MAC UID、TWDT、RTC 故障记录）
│   ├── esp_transport.c             # TCP 独占传输层，实现 probex_transport.h
│   ├── wifi_prov.{c,h}             # NVS + Wi-Fi STA + NimBLE 配网 + BOOT 长按复位
│   ├── mdns_service.{c,h}          # _probex._tcp:7799 局域网广播
│   └── board_esp/                  # 板级 HAL 与全套调试/SPI/GPIO 后端
│       ├── board_pins.h            # 基于 Kconfig 的 J-Link 20-Pin 映射与时钟上限
│       ├── esp_gpio_fast.h         # IRAM w1ts/w1tc 寄存器级 GPIO 宏
│       ├── esp_parlio_wire.h       # 共用 PARLIO TX+RX DMA 辅助层（最高 20 MHz）
│       ├── esp_board_profile.c     # 能力声明、GPIO/复位接口（已移除 QSPI）
│       ├── esp_jtag.c              # 4 线 RISC-V JTAG（PARLIO TX+RX DMA）
│       ├── esp_arm.c               # Arm SWD（SPI2 3 线轮询）+ Arm JTAG（PARLIO）
│       ├── esp_cjtag.c             # IEEE 1149.7 OScan1 cJTAG（SPI2 + PCNT）
│       ├── esp_twowire_spi.h       # cJTAG 与 RVSWD 共用的 SPI2 三线模式
│       ├── esp_wch.c               # WCH SDI（RMT）+ RVSWD（SPI2）
│       └── esp_spi.c               # 硬件 SPI2 + GDMA x1/x2（隧道 0x11）
├── tools/swd_diag.py               # 读取 C6 SWD 诊断计数
└── tools/ble_provision.py          # 桌面端 BLE Wi-Fi 配网辅助脚本
```

## 构建命令

仅支持 ESP32-C6 构建。将 `sdkconfig` 放在构建目录内，避免覆盖其他工作配置：

```sh
source /path/to/esp-idf/export.sh

# ESP32-C6
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32c6" set-target esp32c6
idf.py -B build-c6 -DSDKCONFIG=build-c6/sdkconfig build
```

> **提示：** 如果根分区空间紧张，可将 ESP-IDF 和 `IDF_TOOLS_PATH` 安装到大容量分区（例如 `/mnt/dde-data/esp`）。

## 主要 Kconfig 选项（`ProbeX ESP Configuration`）

| 选项 | ESP32-C6 默认值 | 说明 |
| --- | --- | --- |
| `PROBEX_TCP_PORT` | `7799` | TCP 监听端口 |
| `PROBEX_MAX_WIRE_PAYLOAD` | `4092` | 单帧最大 ProbeX body 字节数 |
| `PROBEX_ENGINE_CORE` | `-1` | C6 只有一个应用核，不需要绑核 |
| `PROBEX_SWD_SPI_FAST` | `y` | 直接读写 SPI2 FIFO。关闭后使用 ESP-IDF 轮询事务。 |
| `PROBEX_SWD_BURST_IDLE` | `y` | 启用直接 FIFO 和请求与 ACK 合并时，将连续 MEM-AP 读取的两拍空闲并入下一笔请求头。最后一笔仍单独发送空闲拍。 |
| `PROBEX_SWD_DEDIC_READ` | 满足依赖时为 `y` | 20 MHz 连续读取 DRW 和固定地址采样时使用 Dedicated GPIO。关闭后全程走 SPI2。 |
| `PROBEX_SWD_DEDIC_WRITE` | 依赖读取加速，默认 `y` | 20 MHz 多字 DRW 写入使用 Dedicated GPIO。单独关闭本项可保留读取加速。 |
| `PROBEX_SWD_DIAGNOSTICS` | `n` | 台架诊断。在 RAM 保存 SWD 各种 ACK 的计数和首次异常。 |
| `PROBEX_SWD_COMBINE_REQUEST_ACK` | `y` | SPI2 在一次事务内发送 SWD 请求头并接收 ACK。关闭后分两次收发，便于对比 |
| `PROBEX_TWOWIRE_SPI` | `y` | cJTAG 使用 SPI2 与 PCNT，RVSWD 使用 SPI2。关闭后保留原 GPIO 实现，最高 1 MHz。 |
| `PROBEX_BLE_POP_CUSTOM` | `""` | 自定义 PoP（留空时由 MAC 派生 `px-xxxxxx`） |
| `PROBEX_FREE_BLE_AFTER_PROV` | `y` | 配网完成后释放 BLE 内存 |
| `PROBEX_PROV_RESET_GPIO` | `9` | 长按 3 秒清除 Wi-Fi 凭证的低有效按键引脚 |
| `PROBEX_PIN_*` | 见 [PINOUT_zh.md](PINOUT_zh.md) | 覆盖任意调试、SPI、复位或逻辑 GPIO 引脚 |

Wi-Fi 断线时采用 1/2/4/8/16/30 秒退避重试，不自动清除凭证；显式长按 BOOT 或输入 wifi-reset 才重新配网。

## 硬件加速与当前状态

1. **已实现（已通过交叉编译，待真机与示波器验证）：**
   - **PARLIO TX+RX DMA（最高 20 MHz）：** 4 线 JTAG（RV 与 Arm），配合精确 GPIO 控制序列。cJTAG OScan1 与 WCH RVSWD 通过 SPI2 支持至 10 MHz。
   - **SPI2 3 线半双工轮询（最高 20 MHz）：** 原生 IO_MUX（`GPIO 6` / `GPIO 7`）Arm SWD，会话期间持有总线锁并直接访问 FIFO。
   - **RMT TX+RX（参考频率最高 10 MHz）：** `GPIO 7` 开漏 WCH SDI。
   - **SPI2 + GDMA `x1`/`x2`（隧道 `0x11`）：** `≤64 B` 短帧自动走轮询模式。
   - **热路径优化：** 配网结束后关闭 Wi-Fi 省电（`WIFI_PS_NONE`）、直连 FreeRTOS 任务通知唤醒（`xTaskNotifyGive`）、`w1ts`/`w1tc` Bank-0 寄存器操作。
2. **下一步（真机联调与进一步优化）：**
   - 示波器核验 20 MHz / 10 MHz 边沿对齐与信号完整性，完成全协议真机连接测试。
   - 实板验证 SBA 多帧读取。专用 `rtt_read` 和 `periodic_batch` 回调尚未接入。

C6 的 64 位协议时间戳按标称 CPU 频率缩放单调微秒时间（分辨率 1 µs），GPIO 热路径仍直接读取 32 位周期计数器。若使用 CLI BLE 配网，需激活 ESP-IDF 环境并安装其 test-specific Python 依赖（`install.sh --enable-test-specific`，随后重新 source export.sh）。

### 四线 JTAG 时钟

PARLIO TX 的数据线 0、1、2 分别输出 TDI、TMS 和 TCK。240 MHz 时钟源按每拍两个样本分频，100 kHz 和 500 kHz 分别使用 1200 和 240 分频。单拍仍由 GPIO 输出。若 PARLIO 初始化失败，1 MHz 及以下可回退到 GPIO，此时频率可能降低。

C6 v0.1 与 ESP-IDF 6.1.1 实测，外部 TCK 输入下 RX_CLK_EDGE_SEL 为 0 时采到上升沿数据，对应 SDK 的 `PARLIO_SAMPLE_EDGE_NEG`。升级 SDK 后应复测。在两个半周期送出互补位，检查接收值与上升沿的位序一致。非整字节扫描在 TX 结束且 TCK 为低后，仅翻转 RX 时钟输入的反相位，使接收器完成最后一个字节。不要切换时钟源或在引脚上补拍。

用 DSLogic 在 1 GS/s 下核对了 13 档时钟、7 拍复位、17/31/46 拍原始向量、Arm 40 拍扫描和 2/4/8 帧 DMI。片内回环验证了接收位序。外部 TDO、目标 ACK 和实际 RAM 吞吐仍需接目标板验证。

### WCH SDI 与 RVSWD 时序

SDI 的 12 档参考频率都使用 RMT 收发。100 kHz、500 kHz、1–10 MHz 分别使用 8、40、80 MHz 计数时钟，使 512T 复位的两个连续低半段都能放进 15 位时长字段。驱动在初始化时取整累计的 12T 时隙边界，消除逐位截断导致的频率偏差。9 MHz 档每槽占 106 或 107 个计数，10 MHz 档为 96 个计数。RMT 不可用时返回 UNAVAILABLE。

GPIO7 使用开漏，TX 在 GPIO 矩阵中反相，使未启动时的低电平对应释放。接收器读取实际引脚，检查低脉冲数、已知请求头和 BYPASS 头的上升延迟，异常时不提交读数。用逻辑分析仪检查时，应分别观察发送时基和开漏上升延迟。C6 v0.1 只接 DSLogic、使用内部上拉时，100 kHz 至 3 MHz 空线回读稳定，4 MHz 起发现脉冲展宽或合并。实际可用速率取决于上拉、布线、电容和目标响应。

### cJTAG 和 RVSWD 硬件加速

默认启用 `CONFIG_PROBEX_TWOWIRE_SPI`。两个协议分时独占 SPI2，使用模式 3 和直连的 GPIO6、GPIO7。等 SPI2 时钟稳定在高电平后再接通引脚。速率表表示单笔事务内的时钟。档位从 100 kHz 到 10 MHz，事务间有空隙。原有三个低速档的整帧时间可能增加。关闭此选项可对比 GPIO 实现。启动失败或超时不会在另一条路径重放已经发出的传输。

cJTAG 每个 OScan1 逻辑位用一笔事务。命令送出 nTDI 和 TMS，MISO 阶段释放 TMSC，发送型扫描也保留第三拍。[目标可在上升沿释放 TMSC](https://kb.segger.com/J-Link_cJTAG_specifics)。C6 片内边沿测试发现 SPI 输入可能采到变化后的电平，因此使用 PCNT 在 TCKC 上升沿对 TMSC 为高的拍数计数。相邻读数之差按 16384 取模，减去两个已知输出位中的高电平个数，得到 TDO。Escape 保持 TCKC 高，用 GPIO 翻转 TMSC。零位扫描和激活包使用 SPI2。

RVSWD 短帧的 53 拍分为三段。第一段为 9 拍请求和 3 拍换向。第二段共 38 拍，写入时用 3 位命令和 32 位地址字段发送控制位、数据和奇偶位，再收 3 位。普通读取收 36 位，提前释放时收 37 位并丢掉首位。窄回复的第 12、13 槽（从零计）使用 GPIO，使主机能在上升沿立即释放数据，随后由 SPI2 采回 36 位。最后三拍为 110，时钟保持高时数据回到高电平。完整传输前不会发布读数。

cJTAG 在传输当前位时预写下一对 nTDI/TMS，仅在首次发送或输出改变时同步配置。只在 USR 清零后发出 UPDATE。读取 PCNT 并检查计数差后才启动下一位，随后保存上一位的 TDO。启动时按 GPIO 矩阵路由定位 PCNT 单元，匹配唯一时直接读取计数器，否则通过驱动句柄读取。两个协议每笔事务启动前都读取 TCP 的原子复位标志。该只读检查不访问会话数据，复位处理仍由持锁的传输层负责。

RVSWD 接收时可预写停止命令，必须等 USR 清零后再关闭 MISO，否则 C6 可能丢失回包。停止段只有命令，完成后仍可读取接收 FIFO。窄回复的两个控制时钟使用反相 GPIO 时钟，一次写入即可同时拉低 CLK、拉高 DATA。在第二个上升沿释放 DATA。观察到纯接收阶段的低时钟后将输出使能交回 SPI2，未观察到时等到接收完成再切换。

在 160 MHz C6 上从 RAM 运行测试，以 DSLogic 500 MS/s 采集。间隙取跨事务的相邻下降沿之差减去一个标称周期，整帧从首个下降沿量到末个上升沿。10 MHz 专项测试中，与 `1469d38` 相比，64 位混合 cJTAG 扫描的间隙中位数从 1.300 µs 降到 0.926 µs，整次扫描中位耗时从 97.450 µs 降到 76.650 µs。RVSWD 普通读帧的两处间隙中位数从 1.176、1.224 µs 降到 0.800、0.974 µs。10 MHz 各处间隙的 P95 均不超过 0.976 µs，最长观测值为 7.624 µs。8 MHz 部分间隙约为 1 µs，低速档的间隙更长。

运行 `python3 tests/test_c6_twowire_spi.py`、`python3 tests/test_c6_rvswd.py` 和 `python3 tests/test_c6_phy.py` 在主机上检查硬件及 GPIO 路径。片内回环覆盖了已知回包、奇偶校验和 ACK。真实目标的双向通信和 Wi-Fi 负载下的余量仍需单独验证。

### Arm SWD 请求与 ACK

Dedicated GPIO 路径要求 CPU 固定在 160 MHz、使用 GPIO6/7、开启 SPI2 快速路径并关闭诊断。SPI2 负责配置、普通单字操作、连续读取的首笔预读、RDBUFF 收尾和粘滞错误检查。多字 DRW 读写和固定地址采样会临时切换引脚，切换前若不满足条件则整段沿用 SPI2。读写汇编循环均位于 IRAM，每组最多 4 个字。组内关闭本地中断，组间恢复原 MIE 位，每组开始前检查取消请求。尾组按实际字数处理。

20 MHz 单地址 32 位采样时，单批和连续采样都关闭地址自增，每组流水读取只切换一次引脚。每个时间戳对应一次独立保护中断的 IRAM 汇编读取。探针丢弃首笔返回值，后续返回值写入前一个样本的记录，最后交回 SPI2 读取 RDBUFF。传输失败时终止该组，不重发。请求周期是最小间隔，实际抖动和 TCP 背压导致的间隙可从返回的时间戳计算。

读取时交错执行当前位采样和上一位组字，校验通过后才保存。写入时利用请求头的空闲指令槽计算奇偶校验，收到 OK ACK 并完成换向后才发送数据。每字按低位在先发送 32 位数据、1 位校验和 2 拍低电平空闲。发生错误时立即停止，已发出的写入可能已生效，禁止重发。写入数据阶段按每位 8 个指令槽设计，20 MHz 波形及 1 MB/s 写入吞吐仍需实测。

SPI2 三线模式下，探针用 [SPI 命令阶段](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/peripherals/spi_master.html#command-and-address-phases)按低位在先发送 8 位请求头。若有 1 拍前导空闲，则命令为 9 位。随后立即释放 SWDIO，读请求收 4 拍（换向 + 3 位 ACK），写请求再收 1 拍换向。中间不插入 dummy 时钟。固件判定 ACK 和 ORUNDETECT 后才决定数据阶段。SPI 事务失败时直接报错，避免重发已上总线的请求。

SWD 报文和原始序列的 13 个档位均优先使用 SPI2。80 MHz 时钟源按请求值向上取整分频，实际档位见[协议说明](PROTOCOL_zh.md)。静态 `SWJ_PINS` 单独申请 GPIO。若 SPI2 初始化失败，1 MHz 及以下保留 GPIO 回退，速度可能降低。

ESP-IDF 启动时将 SWD MEM-AP 批量读写循环、报文处理和 SPI2 收发函数加载到 IRAM。会话初始化和网络处理仍依赖 Flash。按默认配置编译 C6 固件后，可在 ESP-IDF 环境运行 `python3 tests/check_swd_iram.py build-c6/probex_esp.elf --dedicated --write` 核对链接段。

C6 默认启用 lwIP 的两项 IRAM 优化，TCP 接收窗口为 16,400 字节，可容纳四个最大请求帧（每帧 8 字节头和 4,092 字节正文）。连续 Arm MEM_WRITE 的正文跨接收缓冲区边界时，解析器按已保存的完整请求头识别后续片段，避免等待上一个响应的 TCP 确认。请求头不完整或操作发生变化时仍保留原有检查。复用旧的 sdkconfig 时，请核对 `CONFIG_LWIP_TCP_WND_DEFAULT`、`CONFIG_LWIP_IRAM_OPTIMIZATION` 和 `CONFIG_LWIP_EXTRA_IRAM_OPTIMIZATION`。

默认启用 `CONFIG_PROBEX_SWD_SPI_FAST`。ESP-IDF 负责申请 SPI2、配置时钟和引脚，SWD 在独占总线期间直接操作 FIFO。每个阶段等待 UPDATE 和 USR 完成，超时 10 ms 后禁止继续发起事务，直到重新申请总线。发送位数除以 8 余 1 时仍通过驱动发送首位命令和后续数据。读写逐笔判断 ACK，写操作不会提前提交数据阶段。可以分别关闭快速路径和请求合并来做对照。

C6 SPI2 接收的前三位是 ACK，读请求的第四位已经是 D0。报文适配层保存 D0，与下一段采样拼接后再校验奇偶位。GPIO 路径保留换向位，原始 SWJ 读取保留实际采样。申请引脚时，探针读取释放后的 SWCLK 电平，低电平选模式 0，高电平选模式 3，避免在独立命令之间多出上升沿。

`python3 tests/test_c6_arm_spi.py` 覆盖合并和分段传输、WAIT、FAULT 及奇偶校验错误。ACK 正常且尾部空闲 2 拍时，合并后每次读从 4 次 SPI 提交减至 3 次，写从 3 次减至 2 次。无前导空闲时两者仍各占 48 拍。此前已用 C6 v0.1 和 DSLogic U3Pro16 在 500 MS/s、1 GS/s 下核对 13 档时钟、请求头位序和换向拍数。

### ESP32-C6 SWD 诊断

使用 `CONFIG_PROBEX_SWD_DIAGNOSTICS` 编译诊断版。断开调试客户端后，测试前运行 `python3 tools/swd_diag.py HOST --clear`，测试后运行 `python3 tools/swd_diag.py HOST`。工具仅建立 V2 控制会话，不发送 SWD 指令。诊断版私有控制命令 0x72 接受 `SWD1` 和一个操作字节（0 读取，1 读取并清零）。返回值按 `swd_diag_report_t` 排列，共 27 个小端 32 位字。记录跨连接保留，直至清零或重启。计数按 32 位回绕，诊断会增加耗时。

每个采到的 ACK 值独立计数，区分 OK、WAIT、FAULT 和无效值。ACK 7 表示实际采到 111，采样前就失败则记 first_ack 8。奇偶校验失败也计入 ACK OK。首次异常跨帧保留。`first_kind` 取值为 0（无异常）、1（非 OK 应答）、2（奇偶校验错误）、3（请求阶段失败）、4（后续阶段失败）、5（内存操作完成时读到粘滞错误）。中途失败可能跳过状态读取，诊断本身不会额外发起 SWD 事务。

原生内存读取中，`address` 是帧起始地址，`span` 是当前 TAR 起点，`drw` 是该段内从 1 开始的 DRW 请求序号。AP 读取返回上次请求的结果，因此收到 FAULT 的请求可能报告前一次访问的错误。最后两个字段以 CPU 周期为单位，分别记录相邻两次请求起点的间隔、当前请求开始到首次检测出异常的耗时。不保存目标内存内容。

### RP2350 原生 SWD

仅在 DPIDR 探测无应答（ACK 7）时尝试一次 Dormant 唤醒。原生 SWD 内存命令核对 DPIDR、TARGETID 和 AP IDR 后，将 RP2350 的 AP 索引 0、1 分别映射到 `0x2000`、`0x4000` 的 APv2 组件。仅当 SDeviceEn 允许时，AHB5-AP 才使用安全访问。批次结束时恢复 CSW。其他 ADIv6 布局需通过 DAP 批次显式指定 APv2 地址。

`python3 tests/test_c6_arm_memory.py` 覆盖目标选择、寄存器组切换、CSW 恢复和 ADIv5 回归。RP2350 实板测试在全部 13 档读取两个 Cortex-M33 的 CPUID（`0x411FD210`），并通过另一核心的 AP 交叉验证写入。写测试前应预留一段 SRAM 并保存原值，结束时通过两个 AP 核对恢复结果。

**已知问题，暂缓排查（2026-12-24）。** Pico 2 的原生 SWD 连接和基本 RAM 读写已通过实板验证。Core 1（AP1）在 10 和 20 MHz 连续读取 SRAM 时偶发 `IO_FAULT`。现场反馈测试期间触发过复位，未同步记录复位时刻，无法确认与各次故障的因果关系。五次故障伴随 `ACK=FAULT` 和 `STICKYERR`，另一次只观察到 WAIT，均未发现读奇偶校验错误。若在无复位条件下复现，保留首次异常记录并对齐复位信号时间戳。

### RISC-V 连续 RAM 读取

在 `idf.py menuconfig` 中打开 **ProbeX ESP Configuration → Maximum PARLIO frames per RISC-V RAM read burst**。可选单帧、2 帧（默认）、4 帧或 8 帧。实板对比时，保持目标、时钟和 Wi-Fi 负载一致，以单帧为基线。

四线 JTAG 在 8–20 MHz 下可合并连续 32 位 RAM 读取中段的 SBDATA0 请求。每次读取只生成一次波形，后续各批复用。计入目标最小空闲周期和 BUSY 退避后，每帧占 48、56 或 64 拍。更长的等待和末尾单帧沿用原有扫描流程。20 MHz 下保留前至多三个响应的保护。每批完成后逐帧检查状态，再提交下一批。结尾排空待收响应、检查 SBCS、关闭读触发，最后取回已预读的末字。

运行 `python3 tests/test_c6_dmi_burst.py` 可覆盖四种配置。20 MHz、额外空闲 2 拍、读取 64 个字时，模型中数据扫描阶段分别需要 64、35、21、14 对 TX/RX。模型用单帧模拟保护响应，SBA 建立和收尾由桩函数模拟。实板需另测吞吐、BUSY 比例和取消延迟。取消时已提交的一批可能仍会发完。
