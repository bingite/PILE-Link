/**
 * @file usb_config_intf.h
 * @brief 配置接口（WinUSB vendor bulk，上位机配置工具专用）
 *
 * 两种模式下均作为最后一个接口存在，用于上位机切换模式、设置目标电压、
 * 控制目标复位等。端点分配：
 *  - IN  0x84（bulk，512 字节）
 *  - OUT 0x03（bulk，512 字节）
 *
 * 请求帧格式：[CMD 1B][LEN 1B][PAYLOAD...]
 * 响应帧格式：[STATUS 1B][LEN 1B][PAYLOAD...]
 */
#ifndef _USB_CONFIG_INTF_H_
#define _USB_CONFIG_INTF_H_

#include <stdint.h>

#include "usbd_core.h"

/** @brief 配置接口 IN 端点（bulk） */
#define CFG_IN_EP 0x84
/** @brief 配置接口 OUT 端点（bulk） */
#define CFG_OUT_EP 0x03

/** @brief 配置接口端点最大包大小（高速 Bulk 固定为 512 字节） */
#define CFG_EP_MPS 512

/** @brief 响应状态：成功 */
#define CFG_STATUS_OK 0x00
/** @brief 响应状态：错误 */
#define CFG_STATUS_ERR 0x01

/** @brief 获取设备信息 */
#define CFG_CMD_GET_INFO 0x01
/** @brief 设置工作模式（payload: mode 1B），设备自动重启生效 */
#define CFG_CMD_SET_MODE 0x02
/** @brief 获取当前工作模式 */
#define CFG_CMD_GET_MODE 0x03
/** @brief 设置目标电压（payload: mV 2B 小端） */
#define CFG_CMD_SET_VOLTAGE 0x04
/** @brief 获取目标电压（payload: 设定值 2B + 实测值 2B，单位 mV 小端） */
#define CFG_CMD_GET_VOLTAGE 0x05
/** @brief 控制目标复位（payload: level 1B，0 复位 / 1 释放） */
#define CFG_CMD_TARGET_RESET 0x06

/**
 * @brief 初始化配置接口（注册接口与端点）
 *
 * @param busid USB 总线号
 * @return struct usbd_interface* 配置接口实例
 */
struct usbd_interface *usb_config_intf_init(uint8_t busid);

/**
 * @brief 使能配置接口第一次 OUT 读取（USB 配置完成事件后调用）
 *
 * @param busid USB 总线号
 */
void usb_config_intf_start_read(uint8_t busid);

/**
 * @brief 配置命令轮询处理（主循环中调用）
 *
 * 解析上位机命令并回传响应；模式切换采用置标志后延迟重启。
 */
void usb_config_intf_handle(void);

/**
 * @brief USB 复位事件时清理配置接口状态
 */
void usb_config_intf_reset(void);

#endif /* _USB_CONFIG_INTF_H_ */
