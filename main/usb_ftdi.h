/**
 * @file usb_ftdi.h
 * @brief FT2232H JTAG 接口 USB 胶水层（MPSSE 核心在 ftdi-mpsse 组件）
 *
 * FT2232 模式下模拟 FTDI FT2232H 的 MPSSE 通道（接口 0，class 0xFF/0xFF/0xFF），
 * 上位机通过标准 FTDI D2XX/FTDI 驱动或 libftdi 进行 JTAG 操作。
 * 端点分配：
 *  - 通道 A：IN 0x81 / OUT 0x02（bulk，512 字节）
 *  - 通道 B：IN 0x83 / OUT 0x04（bulk，512 字节，仅供驱动枚举）
 * FTDI 驱动要求同一通道的 IN/OUT 端点号不能相同。
 *
 * JTAG 引脚（经单向缓冲）：
 *  - TCK = GPIO16，TDI = GPIO18，TMS = GPIO12（GPIO11 使能缓冲），TDO = GPIO15（输入）
 */
#ifndef _USB_FTDI_H_
#define _USB_FTDI_H_

#include <stdint.h>

#include "usbd_core.h"

/** @brief FTDI 通道 A IN 端点（bulk） */
#define FTDI_IN_EP 0x81
/** @brief FTDI 通道 A OUT 端点（bulk，不能与 IN 端点号相同） */
#define FTDI_OUT_EP 0x02
/** @brief FTDI 通道 B IN 端点（bulk，仅供驱动枚举） */
#define FTDI_B_IN_EP 0x83
/** @brief FTDI 通道 B OUT 端点（bulk，仅供驱动枚举） */
#define FTDI_B_OUT_EP 0x04

/**
 * @brief 初始化 FT2232 JTAG 接口（注册接口与端点）
 *
 * @param busid USB 总线号
 * @return struct usbd_interface* FTDI vendor 接口实例
 */
struct usbd_interface *usb_ftdi_init(uint8_t busid);

/**
 * @brief 使能 FTDI JTAG 第一次 OUT 读取（USB 配置完成事件后调用）
 *
 * @param busid USB 总线号
 */
void usb_ftdi_start_read(uint8_t busid);

/**
 * @brief FTDI JTAG 轮询处理（主循环中调用）
 *
 * 解析 MPSSE 命令流、执行位操作、按延迟定时器/缓冲区满/显式刷新回传数据。
 */
void usb_ftdi_handle(void);

/**
 * @brief USB 复位事件时清理 FTDI 接口状态
 */
void usb_ftdi_reset(void);

#endif /* _USB_FTDI_H_ */
