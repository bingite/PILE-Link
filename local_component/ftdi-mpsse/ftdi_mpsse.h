/**
 * @file ftdi_mpsse.h
 * @brief FT2232H MPSSE 引擎（FTDI 协议核心，USB 传输无关）
 *
 * 实现 FTDI FT2232H MPSSE 通道的命令解析与 JTAG 位操作引擎，移植自开源
 * 工程 FT-LINK 的 MPSSE 解析器。库不直接访问 USB：接收方向由调用方把
 * USB OUT 数据写入接收缓冲，发送方向通过回调把响应缓冲内容交给调用方
 * 从 USB IN 端点发出，端点回调与 EP0 vendor 请求处理由 USB 胶水层实现。
 *
 * 数据通路：
 *   USB OUT -> ftdi_mpsse_out_write() 接收环形缓冲 -> ftdi_mpsse_handle()
 *   解析执行 -> 响应缓冲 -> 按缓冲满 / 延迟定时器 / 0x87 刷新 -> send 回调
 */
#ifndef _FTDI_MPSSE_H_
#define _FTDI_MPSSE_H_

#include <stdbool.h>
#include <stdint.h>

/** @brief FTDI 数据端点最大包大小（高速 USB bulk），响应按该块插入调制解调器状态头 */
#define FTDI_MPSSE_EP_MPS 512U

/**
 * @brief 响应数据发送回调（由 USB 胶水层实现）
 *
 * 库每次最多发送 @ref FTDI_MPSSE_EP_MPS 字节；回调内部完成 DMA 缓冲
 * 拷贝与 usbd_ep_start_write。发送完成后须调用 ftdi_mpsse_tx_done()。
 *
 * @param data_ptr 响应数据首地址（指向库内部响应缓冲，回调内需拷出）
 * @param data_len 数据长度
 */
typedef void (*ftdi_mpsse_send_fn_t)(const uint8_t *data_ptr, uint32_t data_len);

/**
 * @brief 初始化 MPSSE 引擎（接收环形缓冲、状态机与 JTAG 引脚）
 *
 * @param send_cb 响应数据发送回调
 */
void ftdi_mpsse_init(ftdi_mpsse_send_fn_t send_cb);

/**
 * @brief 写入 USB OUT 端点收到的命令流（内部写入接收环形缓冲）
 *
 * @param data_ptr 数据首地址
 * @param data_len 数据长度；缓冲不足时丢弃多余部分
 */
void ftdi_mpsse_out_write(const uint8_t *data_ptr, uint32_t data_len);

/**
 * @brief 获取接收环形缓冲剩余空间（胶水层据此恢复 OUT 端点读取）
 *
 * @return uint32_t 剩余空间字节数
 */
uint32_t ftdi_mpsse_out_free_get(void);

/**
 * @brief 清空接收环形缓冲（丢弃未解析的命令流）
 */
void ftdi_mpsse_out_reset(void);

/**
 * @brief 主循环轮询处理：解析执行命令流并按刷新规则回传响应
 *
 * 刷新触发条件：缓冲待发数据达到一个最大包、延迟定时器到期、
 * 或命令流中的 0x87 立即刷新。
 */
void ftdi_mpsse_handle(void);

/**
 * @brief IN 端点发送完成通知（USB 发送完成回调中调用）
 *
 * 置发送空闲并继续发送响应缓冲剩余数据。
 */
void ftdi_mpsse_tx_done(void);

/**
 * @brief 复位 MPSSE 引擎（状态机、JTAG 引脚、接收缓冲与响应缓冲）
 */
void ftdi_mpsse_reset(void);

/**
 * @brief 回传两字节调制解调器状态包（SIO_RESET 后调用，0x02 0x60）
 */
void ftdi_mpsse_status_prime(void);

/**
 * @brief 应用 SIO_SET_BITMODE 请求
 *
 * @param mode 位模式字节（wValue 高字节）：0x00 复位到普通 IO 模式；
 *             0x02/0x06/0x0A/0x0E 进入 MPSSE 模式，其余忽略
 */
void ftdi_mpsse_set_bitmode(uint8_t mode);

/**
 * @brief 获取延迟定时器（单位 ms，决定响应回传的超时刷新间隔）
 *
 * @return uint8_t 延迟定时器值
 */
uint8_t ftdi_mpsse_latency_get(void);

/**
 * @brief 设置延迟定时器（SIO_SET_LATENCY_TIMER）
 *
 * @param timer_ms 延迟定时器值，单位 ms
 */
void ftdi_mpsse_latency_set(uint8_t timer_ms);

/**
 * @brief 读取 JTAG 引脚当前电平（SIO_READ_PINS）
 *
 * @return uint8_t bit0=TCK bit1=TDI bit2=TDO bit3=TMS
 */
uint8_t ftdi_mpsse_pins_state_get(void);

/**
 * @brief 读取 FT2232H EEPROM 镜像字（SIO_READ_EEPROM）
 *
 * @param word_index 字地址（0..63）
 * @return uint16_t EEPROM 字内容；地址越界返回 0
 */
uint16_t ftdi_mpsse_eeprom_read(uint8_t word_index);

#endif /* _FTDI_MPSSE_H_ */
