#ifndef __SPI_ACCELERATION_H__
#define __SPI_ACCELERATION_H__

#include <stdint.h>
#include "esp_err.h"


#define JTAG_TX_TDI_PIN 18
#define JTAG_TX_TCK_PIN 16
#define JTAG_RX_TCK_PIN 17
#define JTAG_RX_TDO_PIN 15
#define JTAG_RX_TMS_PIN 14
#define JTAG_TX_TMS_PIN 12
#define JTAG_TX_TMS_CTL_PIN 11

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

// 启动JTAG接口函数
void spi_acc_jtag_init(void);
void spi_acc_jtag_deinit(void);

/**
 * @brief SPI 方式执行任意位数的 JTAG 序列（TDI/TMS 同步移位，TDO 同步采样）
 *
 * 内部流程：组 TMS 帧 → SPI3 从机入队等长事务 → SPI2 主机全双工事务
 * （产生 N 个 TCK，同时收发）→ 回收从机结果 → 回写 TDO。
 *
 * 主从事务位长严格相等，由 TCK 外部回环（GPIO16 → GPIO17）同步；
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
 * @brief 设置 SWD/JTAG SPI 时钟频率
 *
 * 由 CMSIS-DAP 的 DAP_SWJ_Clock 命令自动调用，实现主机侧动态调速。
 * 频率同时记录到两种模式；当前激活模式（SWD 或 JTAG）的总线已初始化
 * 时移除设备后按新频率重新挂载，未初始化时仅记录、待 init 时生效。
 *
 * @param hz 目标时钟频率（Hz），0 被忽略，超出上限自动限幅
 */
void spi_acc_set_clock_freq(uint32_t hz);

/**
 * @brief SPI 方式发送任意位数的 SWD 数据（主机驱动方向）
 *
 * @param bits 位数据位数（1 ~ SWD_SPI_MAX_BITS），SWD 协议 LSB 先发
 * @param data 位数据缓冲区，按 LSB 先发格式存放（非 8 倍数时仅低 bits 位有效）
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_swd_write(uint32_t bits, const uint8_t *data);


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
