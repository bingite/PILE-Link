/**
 * @file usb_dap.h
 * @brief CMSIS-DAP v2 接口（WinUSB vendor bulk）
 *
 * DAP-LINK 模式下作为接口 0，承载 CMSIS-DAP v2 命令（bulk 传输）。
 * 端点分配：
 *  - IN  0x81（bulk，512 字节）
 *  - OUT 0x02（bulk，512 字节）
 */
#ifndef _USB_DAP_H_
#define _USB_DAP_H_

#include <stdint.h>

#include "usbd_core.h"

/** @brief CMSIS-DAP IN 端点（bulk） */
#define DAP_IN_EP 0x81
/** @brief CMSIS-DAP OUT 端点（bulk） */
#define DAP_OUT_EP 0x02

/** @brief CMSIS-DAP 包大小（高速 USB） */
#define DAP_PACKET_SIZE 512
/** @brief CMSIS-DAP 包缓冲数量 */
#define DAP_PACKET_COUNT 4

/**
 * @brief 初始化 CMSIS-DAP 接口（注册接口与端点，初始化 DAP 内核与环形缓冲）
 *
 * @param busid USB 总线号
 * @return struct usbd_interface* DAP vendor 接口实例
 */
struct usbd_interface *usb_dap_init(uint8_t busid);

/**
 * @brief 使能 CMSIS-DAP 请求第一次 OUT 读取（USB 配置完成事件后调用）
 *
 * @param busid USB 总线号
 */
void usb_dap_start_read(uint8_t busid);

/**
 * @brief DAP 命令轮询处理（主循环中调用）
 *
 * 从环形缓冲取出一条 DAP 命令，调用 DAP_ProcessCommand 并回传响应。
 */
void usb_dap_handle(void);

/**
 * @brief USB 复位事件时清理 DAP 接口状态
 */
void usb_dap_reset(void);

#endif /* _USB_DAP_H_ */
