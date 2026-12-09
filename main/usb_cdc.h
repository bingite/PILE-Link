/**
 * @file usb_cdc.h
 * @brief CDC-ACM 虚拟串口接口（桥接硬件 UART1）
 *
 * 两种模式下均作为 CDC-ACM 接口存在，与目标板 UART 相连：
 *  - GPIO7 : UART TX（连接目标板 RX）
 *  - GPIO6 : UART RX（连接目标板 TX）
 * 端点分配：
 *  - IN  0x82（bulk，512 字节）
 *  - OUT 0x01（bulk，512 字节）
 *  - IN  0x85（interrupt，CDC 通知，使用小 FIFO 端点）
 */
#ifndef _USB_CDC_H_
#define _USB_CDC_H_

#include <stdint.h>

#include "usbd_core.h"

/** @brief CDC 通知端点（interrupt，IN 方向，使用小 FIFO 端点） */
#define CDC_INT_EP 0x85
/** @brief CDC 数据 IN 端点（bulk） */
#define CDC_IN_EP 0x82
/** @brief CDC 数据 OUT 端点（bulk） */
#define CDC_OUT_EP 0x01

/** @brief CDC bulk 端点最大包大小（高速 USB） */
#define CDC_EP_MPS 512

/**
 * @brief 初始化 CDC-ACM 接口与 UART1 硬件串口
 *
 * @param busid USB 总线号
 * @param intf1 CDC 控制接口实例（调用者提供）
 * @param intf2 CDC 数据接口实例（调用者提供）
 */
void usb_cdc_init(uint8_t busid, struct usbd_interface *intf1,
                  struct usbd_interface *intf2);

/**
 * @brief 使能 CDC 第一次 OUT 读取（USB 配置完成事件后调用）
 *
 * @param busid USB 总线号
 */
void usb_cdc_start_read(uint8_t busid);

/**
 * @brief CDC-UART 数据搬运轮询处理（主循环中调用）
 *
 * 双向搬运：USB OUT 环形缓冲 -> UART；UART -> USB IN。
 */
void usb_cdc_handle(void);

/**
 * @brief 探针端串口轮询处理（探针的主循环中调用）
 *
 * UART 接收数据攒包后以 UART_UP 发给桥接器；定期以 CREDIT 上报发送缓冲区剩余空间。
 */
void usb_cdc_probe_handle(void);

/**
 * @brief 探针端把收到的 UART_DOWN 数据写入本机 UART
 *
 * @param data_ptr 数据首地址
 * @param data_len 数据长度
 */
void usb_cdc_wireless_tx(const uint8_t *data_ptr, uint16_t data_len);

/**
 * @brief 探针端应用桥接器下发的 UART 线路编码
 *
 * @param data_ptr 载荷首地址（波特率 4B 小端 + 停止位 + 校验 + 数据位）
 * @param data_len 载荷长度
 */
void usb_cdc_wireless_line_coding(const uint8_t *data_ptr, uint16_t data_len);

/**
 * @brief 桥接器交付探针返回的 UART_UP 数据（链路层分发器在主循环中调用）
 *
 * @param data_ptr 数据首地址
 * @param data_len 数据长度
 */
void usb_cdc_wireless_rx(const uint8_t *data_ptr, uint16_t data_len);

/**
 * @brief 链路状态变化处理
 *
 * 桥接器在链路建立后重新下发线路编码；探针在链路变化后清空攒包与信用额度状态。
 *
 * @param link_up true 链路建立；false 链路断开
 */
void usb_cdc_wireless_link_changed(bool link_up);

/**
 * @brief USB 复位事件时清理 CDC 接口状态
 */
void usb_cdc_reset(void);

#endif /* _USB_CDC_H_ */
