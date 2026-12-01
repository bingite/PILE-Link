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


// 启动SWD接口函数
void spi_acc_swd_init(void);


// 启动JTAG接口函数
void spi_acc_jtag_init(void);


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
