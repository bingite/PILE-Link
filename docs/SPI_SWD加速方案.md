# SPI 加速 SWD 时序方案

## 一、要解决的问题

`local_component/cmsis-dap/SW_DP.c` 中三个函数目前用 GPIO 逐位翻转产生 SWD 时序：

| 函数 | 作用 | 现状瓶颈 |
|------|------|----------|
| `SWJ_Sequence` | 发送任意位数序列（切换/JTAG序列） | 每位 4 次 GPIO 操作 + 延迟，速度受 CPU 限 |
| `SWD_Sequence` | 发送/接收任意位数数据块 | 同上，读方向逐位采样 |
| `SWD_TransferFunction(Fast/Slow)` | 单次 SWD 传输（请求+ACK+数据+校验） | 热点函数，逐位操作开销最大 |

目标：改用 ESP32-S31 SPI2 硬件外设（`spi_device_transmit`）产生时钟和数据，CPU 只做组包/解包，大幅提高 SWD 时钟速率。

## 二、硬件连接（现有固定连线）

```
ESP32-S31 SPI2                目标板
GPIO16 (SCLK)  ──►  SWCLK
GPIO12 (MOSI)  ──►  SWDIO_T ──(单向缓冲,GPIO11使能)──► SWDIO
GPIO14 (MISO)  ◄──  SWDIO_R ◄──(单向缓冲)──────────── SWDIO
GPIO11 (CS/CTL)──►  输出缓冲器使能（高=主机驱动，低=目标驱动）
```

关键点：SWDIO 是半双工，方向由 GPIO11 控制；TX 设备（发数据+时钟）与 RX 设备（收数据）共用同一总线时钟。

## 三、关键技术点

1. **位序转换**：SWD 协议 LSB 先发；ESP32 SPI 默认 MSB 先发 → 使用**查表法**（256 项静态表）直接查出反转后的 8 位数据，无需拼装步骤，查表结果即可交给 SPI 发送。
2. **任意位数传输**：`transaction.length` 的含义是**位数而非字节数**，因此可以直接传输/读取任意位数（非 8 倍数也能传），最大 64 字节 = 512 位，无需额外补齐截断。
3. **方向切换自动化**：GPIO11（缓冲器使能）**不需要软件干预**，RX 设备的 CS 引脚（`SWD_TX_SWDIO_CTL_PIN`）在传输期间由硬件自动控制方向。
4. **分段传输流程**：`SWD_Transfer` 拆为三段——
   - 第一段：发送 8 位请求（含奇偶/停止/停留位）；
   - 第二段：读取 3 位 ACK（方向已由 CS 自动切换为输入）；
   - 第三段：根据 ACK 值判断——ACK==OK 才继续传输 33 位数据+奇偶；否则结束本次传输。
5. **时钟固定**：暂不支持 `clock_speed_hz` 设置，默认 1 MHz，不实现 `DAP_SWJ_Clock` 联动。

## 四、实现方案

### 1. `spi_acceleration.h/.c` 新增接口

```c
esp_err_t spi_acc_swd_write(uint32_t bits, const uint8_t *data);            // 只发
esp_err_t spi_acc_swd_read(uint32_t bits, uint8_t *data);                   // 只收（CS自动切方向）
esp_err_t spi_acc_swd_xfer(uint32_t bits, const uint8_t *tx, uint8_t *rx);  // 全双工
```

内部使用静态 DMA 缓冲区（≤64 字节），收发前后统一走查表法位反转。

### 2. `SW_DP.c` 改造

- `SWJ_Sequence`：count 位数据按字节拼装、查表反转后调 `spi_acc_swd_write`。
- `SWD_Sequence`：DIN 分支用 `spi_acc_swd_read`，否则 `spi_acc_swd_write`。
- `SWD_Transfer`（替换 SWD_TransferFunction 宏）：
  1. 组包 8 位请求（Start + APnDP + RnW + A[3:2] + 奇偶 + Stop + Park），调 `spi_acc_swd_xfer(8, ...)` 发送；
  2. 调 `spi_acc_swd_read(3, ...)` 读回 ACK（CS 硬件已自动切换为输入方向）；
  3. ACK==OK：读传输继续 xfer 33 位数据+奇偶并校验；写传输转输出方向再发 33 位+奇偶；
  4. 按 ACK 值返回 `DAP_TRANSFER_OK/WAIT/FAULT/ERROR`。

## 五、风险与注意

- 默认 1 MHz 保守速率，目标芯片兼容性最好；后续如需提速再加 `DAP_SWJ_Clock` 映射。
- WAIT/Fault 后不再走 GPIO 版的退避时钟，由软件直接返回状态（SPI 无法提前终止帧）。
- 一次 `spi_device_transmit` ≤ 64 字节（DMA 限制），`SWJ_Sequence`/`SWD_Sequence` 大块需分段循环调用。
