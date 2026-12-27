#ifndef __SPI_ACCELERATION_H__
#define __SPI_ACCELERATION_H__

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"


#define JTAG_TX_TDI_PIN 18
#define JTAG_TX_TCK_PIN 16
#define JTAG_RX_TCK_PIN 17
#define JTAG_RX_TDO_PIN 15
#define JTAG_RX_TMS_PIN 14
#define JTAG_TX_TMS_PIN 12
#define JTAG_TX_TMS_CTL_PIN 11
#define JTAG_SPI_MASTER_CS_PIN 20
#define JTAG_SPI_SLAVE_CS_PIN 21

#define SWD_TX_SWCLK_PIN JTAG_TX_TCK_PIN
#define SWD_TX_SWDIO_PIN JTAG_TX_TMS_PIN
#define SWD_TX_SWDIO_CTL_PIN JTAG_TX_TMS_CTL_PIN
#define SWD_RX_SWDIO_PIN JTAG_RX_TMS_PIN


/** SWD SPI 单次传输最大位数（单次事务 DMA 上限 64 字节 = 512 位） */
#define SWD_SPI_MAX_BITS 512U

/** JTAG SPI 单次传输最大位数（CPU 模式单事务 64 字节 = 512 位） */
#define JTAG_SPI_MAX_BITS 512U


// 启动SWD接口函数
void spi_acc_swd_init(void);
void spi_acc_swd_deinit(void);

/**
 * @brief 查询 SWD SPI 加速是否处于激活状态
 *
 * 激活时 SWCLK/SWDIO/方向控制引脚已由 SPI2 外设接管，
 * CMSIS-DAP 不得再通过 GPIO 直接读写这些引脚。
 *
 * @return true 已激活；false 未激活
 */
bool spi_acc_swd_is_active(void);

// 启动JTAG接口函数
void spi_acc_jtag_init(void);
void spi_acc_jtag_deinit(void);

/**
 * @brief 查询 JTAG SPI 加速是否处于激活状态
 *
 * 激活时 TCK/TMS/TDI/TDO 已由 SPI2 主机与 SPI3 从机接管，
 * CMSIS-DAP 不得再通过 GPIO 直接读写这些引脚。
 *
 * @return true 已激活；false 未激活
 */
bool spi_acc_jtag_is_active(void);

/**
 * @brief SPI 方式执行任意位数的 JTAG 序列（TDI/TMS 同步移位，TDO 同步采样）
 *
 * 内部流程：组 TMS 帧 → SPI3 从机入队等长事务 → SPI2 主机全双工事务
 * （产生 N 个 TCK，同时收发）→ 回收从机结果 → 回写 TDO。
 *
 * 主从事务位长严格相等，由 TCK 外部回环（GPIO16 → GPIO17）及
 * CS 外部连接（GPIO20 → GPIO21）同步；
 * 主从均为模式 3（空闲高电平），事务首个 TCK 沿为下降沿（输出沿），
 * TMS bit0 于该沿即被移位输出，早于首个上升沿（采样沿），无需额外
 * 握手。两侧均按 LSB 先发移位，与 CMSIS-DAP 字节内 LSB 打包直接对应，
 * 无需位序查表反转。
 *
 * @param bits 位数据位数（1 ~ JTAG_SPI_MAX_BITS），即本次产生的 TCK 脉冲数
 * @param tms  TMS 位流，LSB 先发格式（非 8 倍数仅低 bits 位有效），
 *             NULL 等价全 0（移位段常规用法）
 * @param tdi  TDI 位流，LSB 先发格式，NULL 发送全 0
 * @param tdo  TDO 采样输出，LSB 先发格式（第 k 个采样位落入 bit k），
 *             NULL 不采样
 * @return esp_err_t 传输结果；主从失步等错误时返回非 ESP_OK，
 *         调用方应通过 TAP 复位序列（5×TMS=1）恢复目标状态机
 */
esp_err_t spi_acc_jtag_xfer(uint32_t bits, const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo);

/**
 * @brief 获取 JTAG 事务完成位已置起但 SPI 命令仍未空闲的累计次数（调试用）
 *
 * @return 累计次数；正常情况下应为 0
 */
uint32_t spi_acc_jtag_get_post_done_busy_count(void);

/**
 * @brief 设置 SWD/JTAG SPI 时钟频率
 *
 * 由 CMSIS-DAP 的 DAP_SWJ_Clock 命令自动调用，实现主机侧动态调速。
 * 频率同时记录到两种模式（SWD 上限 20MHz，JTAG 上限 10MHz）；
 * SWD/JTAG 快速通道激活时均通过 LL 直接更新 SPI2 时钟分频寄存器，不再反复
 * 移除/重挂设备；JTAG 回退到 IDF 事务时由 override_freq_hz 在下次事务生效；
 * 未初始化时仅记录、待 init 时生效。
 *
 * @param hz 目标时钟频率（Hz），0 被忽略，超出各模式上限自动限幅
 */
void spi_acc_set_clock_freq(uint32_t hz);

/**
 * @brief 查询当前 SWD SPI 是否使用 >=16MHz 标准 mode-0 RX 对齐
 *
 * <16MHz 使用延迟采样对齐（等效 turnaround=0，ACK 位于第 0~2 位）；
 * >=16MHz 使用标准 mode-0 对齐（turnaround=1，ACK 位于第 1~3 位）。
 * 判断依据为 SPI 主机分频后的实际时钟频率。
 *
 * @return true 使用标准对齐；false 使用低于 16MHz 的延迟对齐
 */
bool spi_acc_swd_use_standard_alignment(void);

/**
 * @brief 获取事务完成位已置起但 SPI 命令仍未空闲的累计次数（调试用）
 *
 * @return 累计次数；正常情况下应为 0
 */
uint32_t spi_acc_swd_get_post_done_busy_count(void);

/**
 * @brief SPI 方式发送任意位数的 SWD 数据（主机驱动方向）
 *
 * @param bits 位数据位数（1 ~ SWD_SPI_MAX_BITS），SWD 协议 LSB 先发
 * @param data 位数据缓冲区，按 LSB 先发格式存放（非 8 倍数时仅低 bits 位有效）
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_swd_write(uint32_t bits, const uint8_t *data);


/**
 * @brief SPI 方式发送 1~64 位 SWD 数据（固定长度快速路径）
 *
 * 数据按 LSB 先发格式存放在 uint64_t 低 bits 位中，内部在快速通道可用时
 * 直接写入 SPI2 FIFO，避免通用字节缓冲区的拆装循环。
 *
 * @param bits 位数据位数（1 ~ 64）
 * @param data 位数据（bit0 为最早发送的位）
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_swd_write_bits(uint32_t bits, uint64_t data);


/**
 * @brief SPI 方式读取任意位数的 SWD 数据（目标驱动方向）
 *
 * 传输期间 RX 设备 CS 引脚自动拉低关闭输出缓冲器，方向切换由硬件完成。
 *
 * @param bits 位数据位数（1 ~ SWD_SPI_MAX_BITS）
 * @param data 位数据缓冲区，输出为 LSB 先发格式（非 8 倍数时最后一字节高位清零）
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_swd_read(uint32_t bits, uint8_t *data);


/**
 * @brief SPI 方式读取 1~64 位 SWD 数据（固定长度快速路径）
 *
 * 快速通道可用时直接读取 SPI2 FIFO，返回值的 bit0 为最早采样到的位，
 * 高于 bits 的高位清零。
 *
 * @param bits 位数据位数（1 ~ 64）
 * @param data 接收位数据输出
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_swd_read_bits(uint32_t bits, uint64_t *data);


/**
 * @brief SPI 全双工传输任意位数（发送同时接收）
 *
 * 使用 RX 设备（CS 自动控制 SWDIO 方向）。
 *
 * @param bits 位数据位数（1 ~ SWD_SPI_MAX_BITS）
 * @param tx_data 发送位数据（LSB 先发格式），可为 NULL（发送全 0）
 * @param rx_data 接收位数据（LSB 先发格式），可为 NULL（不接收）
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_swd_xfer(uint32_t bits, const uint8_t *tx_data, uint8_t *rx_data);




#endif
