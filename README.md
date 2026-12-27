# PILE-Link 项目简介

PILE-Link 是一款基于 **ESP32-S31** 的复合 USB 调试器 / 无线调试探针项目，使用 **ESP-IDF v6.1.1** 开发。项目集成了 CMSIS-DAP v2 调试、FT2232H MPSSE 模式模拟、USB 转 UART 串口、目标板电压调节与回读、目标复位控制，以及基于 ESP-NOW 的双板无线调试能力。

项目同时提供固件源码和 Windows 上位机配置工具 `PILE-LinK-HostComputer`。

---

## 一、核心特性

- **CMSIS-DAP v2 调试接口**：通过高速 USB Bulk 与 Keil、OpenOCD、pyOCD 等调试器通信，支持 SWD 和 JTAG。
- **SPI 硬件加速**：使用 ESP32-S31 的 SPI2/SPI3 外设产生 SWD/JTAG 时序，并通过 LL 寄存器级快速通道直接读写 FIFO，支持动态时钟频率调整。
- **FT2232H 模式**：模拟 FTDI FT2232H 的 MPSSE 通道，上位机可使用标准 FTDI 驱动 / libftdi 进行 JTAG 等操作。
- **USB 转 UART**：CDC-ACM 虚拟串口桥接硬件 UART1，可直接连接目标板串口。
- **目标板供电与复位控制**：支持 DAC 设置目标电压、ADC 回读电压、控制目标 RESET 引脚。
- **无线调试模式**：两块同固件设备分别作为桥接器和探针，通过 ESP-NOW 传输 CMSIS-DAP 数据包、UART 数据和配置命令，支持序号去重、重传、响应缓存与链路心跳。
- **配置接口与上位机工具**：提供 WinUSB vendor 配置接口，配合 Rust + Slint 上位机完成模式切换、电压设置、复位控制、无线连接配置和链路状态查看。

---

## 二、工作模式

固件通过配置接口切换并保存工作模式，两种模式共用一套硬件和调试内核。

### 1. DAP-LINK 模式

通过 USB 枚举为 CMSIS-DAP v2 设备，适合作为有线或无线桥接调试器使用。

| USB 接口 | 功能 |
|---|---|
| 接口 0 | CMSIS-DAP v2（WinUSB vendor bulk，IN `0x81` / OUT `0x02`） |
| 接口 1、2 | CDC-ACM 虚拟串口（桥接 UART1） |
| 接口 3 | 配置接口（WinUSB vendor bulk，IN `0x84` / OUT `0x03`） |

### 2. FT2232 模式

模拟 FTDI FT2232H，上位机可将其识别为标准 FTDI 设备，通过 D2XX / libftdi 访问 MPSSE 通道。

| USB 接口 | 功能 |
|---|---|
| 接口 0 | FT2232H 通道 A（MPSSE，IN `0x81` / OUT `0x02`） |
| 接口 1 | FT2232H 通道 B（仅用于枚举，IN `0x83` / OUT `0x04`） |
| 接口 2、3 | CDC-ACM 虚拟串口 |
| 接口 4 | 配置接口 |

### 3. 无线桥接 / 探针模式

两块运行同一份固件的 PILE-Link 可组成无线调试链路：

```text
电脑 ──USB──► 桥接器（接电脑） ──ESP-NOW──► 探针（接目标板） ──► 目标芯片
```

- 上电后 2 秒内 USB 被枚举：判定为**桥接器**，默认工作在有线模式，可由电脑通过配置接口开启无线模式。
- 上电后 2 秒内 USB 未被枚举：判定为**探针**，自动启动无线并连接桥接器。
- CMSIS-DAP 命令由**探针本地执行**，SWD/JTAG 时序完全由探针产生，不受无线链路抖动影响。
- 桥接器负责在 USB 与 ESP-NOW 之间转发 CMSIS-DAP 命令包、UART 数据和硬件控制命令。

无线链路层特性：

- 单帧最大 1470 字节（ESP-NOW v2.0），可一帧承载 512 字节的 DAP 包。
- 应用层序号去重、超时重传（最多 3 次）、探针端响应缓存，避免重复执行写操作。
- 连接握手、心跳维护、UART 信用额度流控，以及 UART 线路编码下发。

---

## 三、SWD / JTAG 硬件加速设计

### 1. 引脚分配

| 信号 | GPIO | 说明 |
|---|---:|---|
| SWCLK / TCK | 16 | SPI2 时钟输出 |
| SWDIO / TMS（发送） | 12 | SPI2 MOSI / TMS 输出 |
| SWDIO（接收） | 14 | SPI2 MISO / SWDIO 输入 |
| JTAG TDO | 15 | SPI2 MISO / TDO 输入 |
| JTAG TDI | 18 | SPI2 MOSI / TDI 输出 |
| 方向控制 / TMS 缓冲使能 | 11 | SWD 时控制 SWDIO 方向缓冲；JTAG 时使能 TMS 缓冲 |
| JTAG SPI 主机 CS | 20 | SPI2 主机片选 |
| JTAG SPI 从机时钟 | 17 | SPI3 从机时钟，与 GPIO16 外部回环同步 |
| JTAG SPI 从机 CS | 21 | SPI3 从机片选，与 GPIO20 外部连接 |

### 2. SWD 实现

- SWDIO 为半双工信号，使用 SPI2 的 TX 设备驱动 SWDIO，RX 设备通过 CS（GPIO11）自动切换方向缓冲，无需软件逐位切方向。
- SPI 采用 mode 3、LSB-first、CPU polling 模式；56 位以内的热点事务直接操作 FIFO，减少字节拆装和通用缓冲区开销。
- 实际时钟频率 ≥ 16MHz 时采用标准 mode-0 对齐（1 位 turnaround），< 16MHz 时采用延迟对齐。
- 读事务拆分为两段：先发送 8 位请求并读取 5 位 ACK 段，仅当 `ACK=OK` 时才继续读取 33 位数据和奇偶校验；`WAIT`/`FAULT` 原样返回，不补发数据阶段时钟，避免目标 SWD 状态机失步。
- 支持通过 `DAP_SWJ_Clock` 动态调整 SWD 时钟，当前代码上限为 40MHz，默认 1MHz。

### 3. JTAG 实现

- SPI2 主机负责产生 TCK、输出 TDI/TMS 并采样 TDO；SPI3 从机负责与主机等长移位 TMS。
- 主机 TCK 与从机时钟通过 GPIO16 → GPIO17 外部回环同步，主机 CS 与从机 CS 通过 GPIO20 → GPIO21 外部连接同步。
- 主从事务位长严格一致，按 LSB 先发，与 CMSIS-DAP 位打包格式对应。
- 支持 SPI 快速路径和 IDF 事务回退路径，JTAG 时钟上限为 10MHz。

---

## 四、其他硬件资源

| 功能 | GPIO | 说明 |
|---|---:|---|
| 目标电压输出 | 4 | DAC0 输出，经缓冲和 2 倍放大后作为目标电压 |
| 目标电压回读 | 42 | ADC 输入，测量缓冲后的目标电压 |
| 目标复位 | 8 | 0 拉低复位，1 释放复位 |
| 运行指示灯 | 10 | RUN LED |
| 预留指示灯 | 13 | 预留 |
| 串口 TX | 7 | UART1 TX，连接目标板 RX |
| 串口 RX | 6 | UART1 RX，连接目标板 TX |

目标电压设定值和无线配置保存在 NVS 中，掉电后可恢复。

---

## 五、代码结构

```text
PILE-Link/
├── main/                          # 固件应用层
│   ├── main.c                     # 应用入口与主循环调度
│   ├── modes.c/.h                 # DAP-LINK / FT2232 双模式管理
│   ├── usb_dap.c/.h               # CMSIS-DAP v2 USB 接口与无线转发
│   ├── usb_ftdi.c/.h              # FT2232H MPSSE USB 胶水层
│   ├── usb_cdc.c/.h               # CDC-ACM 与 UART1 桥接
│   ├── usb_config_intf.c/.h       # WinUSB 配置接口与命令解析
│   ├── dap_engine.c/.h            # 探针端 DAP 命令执行引擎
│   ├── wireless_link.c/.h         # Wi-Fi / ESP-NOW 驱动封装
│   ├── wireless_proto.c/.h        # 无线链路协议（重传/去重/心跳/流控）
│   └── hardware_configuration.c/.h# DAC/ADC/LED/复位控制
├── local_component/
│   ├── cmsis-dap/                 # CMSIS-DAP 核心与 SWD/JTAG 实现
│   ├── spi_acceleration/          # SPI2/SPI3 SWD/JTAG 加速及 LL 快速路径
│   ├── ftdi-mpsse/                # FT2232H MPSSE 命令实现
│   └── cherryrb/                  # 环形缓冲区组件
├── PILE-LinK-HostComputer/        # Windows 上位机配置工具（Rust + Slint）
├── docs/                          # 设计与调试文档
├── CMakeLists.txt                 # ESP-IDF 工程配置
├── sdkconfig / sdkconfig.defaults # 工程配置
└── README.md                      # 项目简介
```

### 主要本地组件

| 组件 | 作用 |
|---|---|
| `cmsis-dap` | CMSIS-DAP 协议实现、DAP 命令处理、SWD/JTAG 传输与 SPI 加速适配 |
| `spi_acceleration` | SWD/JTAG 的 SPI 主机/从机配置、LL 寄存器快速事务、时钟切换与引脚控制 |
| `ftdi-mpsse` | FT2232H MPSSE 命令解析与执行 |
| `cherryrb` | USB 与协议处理使用的环形缓冲区 |
| `CherryUSB`（managed component） | USB 设备协议栈，当前使用高速设备模式与 DWC2 驱动 |

---

## 六、上位机配置工具

`PILE-LinK-HostComputer` 是项目配套的 Windows 上位机工具，使用 **Rust + Slint GUI** 开发，通过 WinUSB 访问 PILE-Link 的配置接口。

主要功能包括：

- 查询设备信息与当前工作模式；
- 切换 DAP-LINK / FT2232H 模式；
- 设置目标电压并读取设定值、实测值；
- 控制目标板复位；
- 设置无线目标 MAC 地址、开关无线模式；
- 查询本机 MAC、无线链路状态与 RSSI。

上位机通信帧格式：

```text
请求：[CMD 1B][LEN 1B][PAYLOAD...]
响应：[STATUS 1B][LEN 1B][PAYLOAD...]
```

---

## 七、构建与烧录

### 固件

环境要求：ESP-IDF v6.1.1，目标芯片 `esp32s31`。

```bash
idf.py set-target esp32s31
idf.py build
idf.py -p COMx flash monitor
```

构建产物：`build/PILE-Link.bin`

### 上位机

在 Windows 下进入 `PILE-LinK-HostComputer` 目录：

```bash
cargo run --release
```

---

## 八、相关文档

- [ESP-NOW 无线传输方案](docs/ESP-NOW无线传输方案.md)
- [SPI_SWD 加速方案](docs/SPI_SWD加速方案.md)
- [SPI_JTAG 加速方案](docs/SPI_JTAG加速方案.md)
- [SPI_SWD 时序调试分析](docs/SPI_SWD时序调试分析.md)
- [swd-esp-master 参考总结](docs/swd-esp-master参考总结.md)
- [开发备忘录](docs/备忘录.md)

---

## 九、开源许可证

本项目采用 **Apache License 2.0** 开源许可证，详见 [LICENSE](LICENSE)。

第三方组件的版权和许可说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

## 十、当前版本

- 固件版本：`v1.0.0`
- 目标平台：ESP32-S31
- 开发框架：ESP-IDF v6.1.1
- USB 协议栈：CherryUSB
- 上位机：Rust + Slint（Windows WinUSB）
