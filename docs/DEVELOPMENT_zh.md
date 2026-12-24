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
│       ├── esp_cjtag.c             # IEEE 1149.7 OScan1 cJTAG（直连 GPIO）
│       ├── esp_wch.c               # WCH SDI（RMT 80 MHz）+ RVSWD（直连 GPIO）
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
| `PROBEX_SWD_DIAGNOSTICS` | `n` | 台架诊断。在 RAM 保存 SWD 各种 ACK 的计数和首次异常。 |
| `PROBEX_SWD_COMBINE_REQUEST_ACK` | `y` | SPI2 在一次事务内发送 SWD 请求头并接收 ACK。关闭后分两次收发，便于对比 |
| `PROBEX_BLE_POP_CUSTOM` | `""` | 自定义 PoP（留空时由 MAC 派生 `px-xxxxxx`） |
| `PROBEX_FREE_BLE_AFTER_PROV` | `y` | 配网完成后释放 BLE 内存 |
| `PROBEX_PROV_RESET_GPIO` | `9` | 长按 3 秒清除 Wi-Fi 凭证的低有效按键引脚 |
| `PROBEX_PIN_*` | 见 [PINOUT_zh.md](PINOUT_zh.md) | 覆盖任意调试、SPI、复位或逻辑 GPIO 引脚 |

Wi-Fi 断线时采用 1/2/4/8/16/30 秒退避重试，不自动清除凭证；显式长按 BOOT 或输入 wifi-reset 才重新配网。

## 硬件加速与当前状态

1. **已实现（已通过交叉编译，待真机与示波器验证）：**
   - **PARLIO TX+RX DMA（最高 20 MHz）：** 4 线 JTAG（RV 与 Arm），配合精确 GPIO 控制序列。cJTAG OScan1 与 WCH RVSWD 采用直连 GPIO（最高请求频率 1 MHz）。
   - **SPI2 3 线半双工轮询（最高 20 MHz）：** 原生 IO_MUX（`GPIO 6` / `GPIO 7`）Arm SWD，会话期间持有总线锁并直接访问 FIFO。
   - **RMT TX+RX 80 MHz / 12.5 ns（最高 10 MHz）：** `GPIO 7` 开漏 WCH SDI。
   - **SPI2 + GDMA `x1`/`x2`（隧道 `0x11`）：** `≤64 B` 短帧自动走轮询模式。
   - **热路径优化：** 配网结束后关闭 Wi-Fi 省电（`WIFI_PS_NONE`）、直连 FreeRTOS 任务通知唤醒（`xTaskNotifyGive`）、`w1ts`/`w1tc` Bank-0 寄存器操作。
2. **下一步（真机联调与进一步优化）：**
   - 示波器核验 20 MHz / 10 MHz 边沿对齐与信号完整性，完成全协议真机连接测试。
   - 实板验证 SBA 多帧读取。专用 `rtt_read` 和 `periodic_batch` 回调尚未接入。

C6 的 PARLIO TX 使用 TDI/TMS/TCK 三个数据位，按每个 TCK 两个样本编码；RX 使用实际 TCK，完整 DMA 块之后使用 GPIO 精确完成尾部。短序列与尾部实际速度可能低于标称频率。C6 的 64 位协议时间戳按标称 CPU 频率缩放单调微秒时间（分辨率 1 µs），GPIO 热路径仍直接读取 32 位周期计数器。若使用 CLI BLE 配网，需激活 ESP-IDF 环境并安装其 test-specific Python 依赖（`install.sh --enable-test-specific`，随后重新 source export.sh）。

### Arm SWD 请求与 ACK

SPI2 三线模式下，探针用 [SPI 命令阶段](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/peripherals/spi_master.html#command-and-address-phases)按低位在先发送 8 位请求头。若有 1 拍前导空闲，则命令为 9 位。随后立即释放 SWDIO，读请求收 4 拍（换向 + 3 位 ACK），写请求再收 1 拍换向。中间不插入 dummy 时钟。固件判定 ACK 和 ORUNDETECT 后才决定数据阶段。SPI 事务失败时直接报错，避免重发已上总线的请求。

SWD 报文和原始序列的 13 个档位均优先使用 SPI2。80 MHz 时钟源按请求值向上取整分频，实际档位见[协议说明](PROTOCOL_zh.md)。静态 `SWJ_PINS` 单独申请 GPIO。若 SPI2 初始化失败，1 MHz 及以下保留 GPIO 回退，速度可能降低。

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
