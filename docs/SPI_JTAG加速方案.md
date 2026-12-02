# SPI 加速 JTAG 时序方案（双 SPI 模拟 JTAG 数据帧）

## 一、要解决的问题

`local_component/cmsis-dap/JTAG_DP.c` 中 JTAG 模式全部函数目前用 GPIO 逐位翻转产生时序：

| 函数 | 作用 | 现状瓶颈 |
|------|------|----------|
| `JTAG_Sequence` | 发送任意位数 TDI/TMS 序列并采样 TDO | 每位 4~5 次 GPIO 操作 + 延迟，速度受 CPU 限制 |
| `JTAG_IR_Function` | 写目标 IR 寄存器 | 逐位 TMS/TDI 翻转 |
| `JTAG_TransferFunction` | DR 扫描传输（请求+ACK+数据+校验） | 热点函数，逐位操作开销最大 |

SWD 模式已完成 SPI2 加速（见《SPI_SWD加速方案.md》）。JTAG 的难点在于：**TAP 状态机控制（TMS）与数据移位（TDI）在每个 TCK 沿并行进行**，一条 SPI 只有根 TX 数据线。本方案用 **两个 SPI 外设**（SPI2 主机 + SPI3 从机）同时产生 TDI、TMS 两路数据流，共用同一 TCK 时钟。

## 二、硬件连接（现有固定连线）

| MCU 信号 | GPIO | 方向 | JTAG 信号 | 说明 |
|----------|------|------|-----------|------|
| SPI2 MOSI | 18 | 输出 | TDI | 主机数据输出，下降沿更新 |
| SPI2 SCLK | 16 | 输出 | TCK | 主机产生时钟，驱动目标 |
| SPI2 MISO | 15 | 输入 | TDO | 主机采样目标输出，上升沿采样 |
| SPI3 SCLK | 17 | 输入 | — | **外部与 GPIO16（TCK）短接**，从机看到同一物理时钟 |
| SPI3 MISO | 12 | 输出 | TMS | 从机数据输出，经单向缓冲器驱动目标 |
| GPIO11 | 11 | 输出 | — | TMS 缓冲器使能（`JTAG_TX_TMS_CTL_PIN`），**固定输出高电平**，缓冲器常开 |
| GPIO14 | 14 | 输入 | — | `JTAG_RX_TMS_PIN`，**设为输入但不使用**（SWD 模式复用为 SWDIO_R） |
| GPIO8 | 8 | 输出 | nRESET | 不变 |

```
ESP32-S31                                        目标板 JTAG 口
┌───────────────────────────────────────────┐
│  SPI2（主机，全双工）                      │
│    MOSI GPIO18 ──────────────────────────► TDI
│    SCLK GPIO16 ──────┬───────────────────► TCK
│    MISO GPIO15 ◄─────┼───────────────────── TDO
│                      │（TCK 外部回环）
│  SPI3（从机）        └───────────────────► SCLK GPIO17
│    MISO GPIO12 ──[单向缓冲器,GPIO11 使能]─► TMS
│    GPIO11（CTL）──► 常高（缓冲器常开）     │
│    GPIO14（RX_TMS）◄─ 输入，不使用         │
└───────────────────────────────────────────┘
```

## 三、双 SPI 模拟 JTAG 数据帧的原理

### 1. 帧结构映射

一段 N 位 JTAG 序列 = **一对等长 SPI 帧 + N 个 TCK 脉冲**：

- SPI2 主机帧：N 位 TDI 数据（`mosi`），同时 N 位 TDO 采样（`miso`）；
- SPI3 从机帧：N 位 TMS 数据（`miso`），事先入队；
- 主机事务产生 N 个 TCK 脉冲，TCK 物理回环到 SPI3 从机 SCLK 输入，从机按同一时钟移位输出 TMS。

```
TCK  : ─┐ ↑  ┌──↑  ┌──↑  ┌──↑  ...（N 个上升沿，目标在 ↑ 采样 TDI/TMS）
TDI :  b0   b1    b2    b3  ...（SPI2 MOSI，下降沿更新）
TMS :  m0   m1    m2    m3  ...（SPI3 MISO，同一下降沿更新）
TDO :  q0   q1    q2    q3  ...（目标下降沿更新，SPI2 MISO 在 ↑ 采样）
```

TAP 状态机在上升沿采样 TMS（m0, m1...）完成状态跳转，同时移位寄存器采样 TDI；二者由两个 SPI 外设硬件同步，软件只需保证**两帧位流一一对应**。

### 2. SPI 模式选择（主从必须一致，统一采用 mode 3）

JTAG 时序要求：TDI/TMS 在 **TCK 下降沿更新**、上升沿被目标采样；TDO 在下降沿由目标更新、主机上升沿采样。mode 0 与 mode 3 的采样/更新沿相同（仅空闲电平不同），实现上**统一采用 mode 3**（与 SWD 主机设备模式一致）：

| 信号 | JTAG 要求 | SPI mode 3 行为 | 结论 |
|------|-----------|-----------------|------|
| TDI（主机 MOSI） | 下降沿更新，上升沿被采样 | mode 3 在下降沿更新 MOSI | ✓ |
| TMS（从机 MISO） | 下降沿更新，上升沿被采样 | mode 3 从机在下降沿更新 MISO | ✓ |
| TDO（主机 MISO） | 主机上升沿采样 | mode 3 主机在上升沿采样 MISO | ✓ |
| TCK 空闲电平 | Run-Test/Idle 惯例为低 | mode 3 空闲高 | 仅电平差异，TAP 无沿不动作，安全 |

**mode 3 的关键收益（免握手）**：TCK 空闲为高电平，每个事务的**首个时钟沿是下降沿（输出沿）**，首个上升沿（采样沿）在半个周期之后。无论主机何时启动事务，从机只要在首个上升沿前完成武装，TMS bit0 就会在首个下降沿被移位输出（或武装时直接驱动 MISO），首个采样沿前必然有效——不存在"TMS 未就绪"竞争窗口，**无需从机武装握手**。

### 3. 回环同步与时序裕量

- 从机与目标采样**同一物理 TCK 沿**，GPIO 矩阵布线引入 ns 级偏斜，只影响从机 TMS 相对真实沿的建立时间（TMS 更新沿与目标采样沿间隔半个周期），低频下裕量充足；
- TDI（SPI2 MOSI）与 TMS（SPI3 MISO）在同一下降沿更新、同一上升沿被采样，与 IEEE 1149.1 行为一致；
- TDO 输入路径（GPIO15 → GPIO 矩阵 → SPI2 MISO）的输入延迟是频率上限的主要约束，与 SWD 方案一致取 **10 MHz 起步**，实测后再上调。

## 四、关键技术点

1. **主从事务严格对齐（本方案成败关键）**
   - 每次主机事务 N 位，从机必须**先入队** N 位 TMS 事务（`spi_slave_queue_trans`），位长严格相等；
   - 无 CS 从机（`spics_io_num = -1`）的事务由硬件**按预排位长计数自动结束**（收满 N 位触发 trans_done，见 IDF `spi_slave_hal_store_result` 的位计数说明）；
   - 任何路径不得出现"主机发 N 位、从机预排 M 位"的失配，否则 TMS 位流错位导致 TAP 失步；
   - 失步恢复：`spi_slave_disable/enable` 或重新初始化从机，再由 TAP 复位序列（5×TMS=1）复位目标状态机。

2. **mode 3 首沿机制（免武装握手）**
   - 主从均配 mode 3：TCK 空闲高电平，事务首个时钟沿为**下降沿（输出沿）**，首个上升沿（采样沿）在半个周期之后；
   - 从机事务入队后由其 ISR 异步武装（填 FIFO + `usr` 启动）；从机只需在首个上升沿前完成武装，TMS bit0 即被正确采样——组帧与调用开销远大于该半周期裕量；
   - 若从机在首个下降沿之后才武装，TMS bit0 已装载并直接驱动 MISO，首个上升沿采样值仍正确；
   - 综上**无需 `post_setup_cb` 武装握手**；主机事务结束后 `spi_slave_get_trans_result` 同步回收，从机队列与主机天然交替。

3. **位序免转换**
   - 主机设备与从机都开 `SPI_DEVICE_BIT_LSBFIRST` / `SPI_SLAVE_BIT_LSBFIRST`，SPI 按字节内低位先移；
   - 与 CMSIS-DAP `DAP_JTAG_Sequence` 的字节内 LSB 打包直接对应，**无需 SWD 方案的查表反转**；
   - 非整字节事务（如 5 位块）按低位对齐收发，与 DAP 包格式一致。

4. **任意位数与上限**
   - `transaction.length` 单位为位，任意位数直接传输；CPU 模式（`SPI_DMA_DISABLED`）上限 64 字节 = 512 位（`SOC_SPI_MAXIMUM_BUFFER_SIZE`）；
   - `DAP_JTAG_Sequence` 单块 ≤64 位，IR/DR 组合序列远小于上限，无需分段，缓冲区静态分配且无需 DMA 对齐。

5. **事务可拆分性（ACK 分支）**
   - 两个事务之间 TCK 空闲低、无时钟沿，TAP 状态保持；**TMS=0 的移位段中间可任意切分事务**；
   - `JTAG_Transfer` 可拆两段：先发到 ACK 位为止，ACK==OK 再续发数据+校验段；ACK!=OK 直接停止，与 CMSIS-DAP 语义一致。

6. **事务间隙 TMS 电平**
   - IDF 从机 MISO 在事务间隙仍持续输出电平（文档明确行为），TMS 保持最后一位或 0；间隙无 TCK 沿，TAP 不动作，安全；
   - 接连任何时刻可通过 5×TMS=1 事务强制 TAP 回 Test-Logic-Reset。

## 五、实现方案

### 1. `spi_acceleration` 接口设计

```c
/**
 * @brief SPI 方式执行任意位数的 JTAG 序列（TDI/TMS 同步移位，TDO 同步采样）
 *
 * 内部流程：组 TMS 帧 → 从机入队 → SPI2 主机全双工事务（N 个 TCK）→
 * 回收从机结果 → 回写 TDO。
 *
 * @param bits 位数据位数（1 ~ 512），单事务上限 64 字节
 * @param tms  TMS 位流，LSB 先发格式（非 8 倍数仅低 bits 位有效），NULL 等价全 0
 * @param tdi  TDI 位流，LSB 先发格式，NULL 发送全 0
 * @param tdo  TDO 采样输出，LSB 先发格式，NULL 不采样
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_jtag_xfer(uint32_t bits, const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo);
```

内部静态资源：`jtag_tms_buf[64]` / `jtag_tdi_buf[64]` / `jtag_tdo_buf[64]`、从机事务描述符、初始化/模式标志。

### 2. 初始化与资源管理

`spi_acc_jtag_init`（现有函数需补全）：

1. SPI2 总线初始化：`mosi=GPIO18(TDI)`、`miso=GPIO15(TDO)`、`sclk=GPIO16(TCK)`，`SPI_DMA_DISABLED`；
2. GPIO11 设输出并固定高电平（缓冲器常开）、GPIO14 设输入（已实现，保留）；
3. SPI3 从机初始化：`miso=GPIO12(TMS)`、`sclk=GPIO17(TCK 回环)`，`spics_io_num=-1`，mode 3，LSBFIRST，不注册 `post_setup_cb`（mode 3 首沿机制免握手）；
4. SPI2 挂载**单个全双工设备**：mode 3、LSBFIRST、`SPI_DEVICE_NO_DUMMY`、无 CS（JTAG 无方向切换，TDI 常驱动、TDO 常输入）；
5. 频率取 `spi_acc_set_clock_freq` 当前值（默认 1 MHz）。

`spi_acc_jtag_deinit`（现有空实现需补全）：从机 disable → 移除 SPI2 设备 → `spi_slave_free(SPI3_HOST)` → `spi_bus_free(SPI2_HOST)` → 清标志，配合 `PORT_OFF` 恢复引脚。

时钟联动：扩展 `spi_acc_set_clock_freq`，按当前激活模式（SWD/JTAG）重挂对应设备；从机无分频器（时钟由主机提供），无需任何配置。

### 3. `JTAG_DP.c` 改造

- `JTAG_Sequence(info, tdi, tdo)`：每块（n 位、TMS 常数、可选 TDO）→ TMS 常数填充（`0x00`/`0xFF` + 尾字节掩码）+ TDI 字节 → 一次 `spi_acc_jtag_xfer`；
- `JTAG_IR_Function`：整条 IR 扫描组包为一次事务，逐位 TMS 数组示例（ir_before=0、ir_length=4）：

```
TMS : 1  1  0  0  0 0 0 0  1  0  0   （Select-DR,Select-IR,Capture-IR,Shift-IR×4,Exit1-IR,Update-IR,Idle）
TDI : 0  0  x  x  b3 b2 b1 b0 1  0  0 （移位段发 IR 位，其余按 CMSIS-DAP 约定发 1）
```

- `JTAG_TransferFunction`：拆两段——第一段 TMS `[1,0,0,…]` + 请求位，读到 3 位 ACK；ACK==OK 第二段 TMS `[0,…,1]` + 数据/校验位并采样 TDO；ACK 异常直接返回 `WAIT/FAULT`；
- 位提取：TDO 字节 LSB 先发，ACK 即 `tdo[0] & 0x7`，数据+校验 33 位按位拼装后奇偶校验；
- `DAP_JTAG_Configure`、`DAP_SWJ_Pins`、`DAP_WriteAbort` 等命令路径不变。

### 4. 单块序列的帧示例

`DAP_JTAG_Sequence` 块：n=8、TMS=1（TAP 复位）、TDI=0x00：

```
SPI3 从机帧（先入队）: 0xFF（TMS 连续 8 个 1）
SPI2 主机帧（后执行）: TX=0x00（TDI 8 个 0），RX 采样 TDO（忽略）
效果: 8 个 TCK 脉冲，TMS=1，TAP 回到 Test-Logic-Reset
```

## 六、风险与注意事项

- **主从位数失配是唯一系统性风险**：所有调用路径必须经统一的 `spi_acc_jtag_xfer` 组帧，禁止绕过；
- 主从必须同为 mode 3：首个下降沿（输出沿）即移位输出 TMS bit0，早于首个上升沿（采样沿），无需武装握手；若误配 mode 0（首个沿为上升沿=采样沿），将出现首沿 TMS 未就绪竞争；
- 从机 ISR 与主机任务存在核间竞争，DAP 命令本身串行处理（同任务）即可规避；如拆任务需绑定同一核；
- SPI 帧无法中途终止，`DAP_Abort` 语义为：当前事务完成后软件直接返回，TAP 复位序列兜底恢复；
- TDO 输入延迟限制上限频率：起步 10 MHz，逻辑分析仪确认 TDO 建立时间后再上调；
- TMS 缓冲器常开（GPIO11 固定高）与 SWD 模式的 CS 方向控制互斥，由 `PORT_JTAG_SETUP`/`PORT_SWD_SETUP` 成对切换保证（已实现）。

## 七、验证要点

1. 逻辑分析仪检查首个事务：TCK 空闲高电平，首个沿为下降沿，首个上升沿前 TDI/TMS 已稳定，二者更新沿严格重合；
2. TAP 状态机遍历：复位 → IDCODE 读回 → IR/DR 扫描，比对 GPIO 逐位版本的输出；
3. 边界用例：1 位、7 位、63 位、64 位、非整字节 TDO 捕获、TMS 常数块与逐位块混合；
4. 失步注入：人为使主从位数不等，确认检测/恢复路径；
5. 频率爬坡：1 → 5 → 10 MHz，观察 TDO 建立裕量与从机 TMS 更新延迟。
