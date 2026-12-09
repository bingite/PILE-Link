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
/** @brief 设置连接目标的 MAC 地址（payload: MAC 6B），写入 NVS，不发起连接；仅桥接器 */
#define CFG_CMD_SET_PEER_MAC 0x07
/** @brief 查询链路状态（响应 payload: 链路状态 1B + RSSI 1B，单位 dBm） */
#define CFG_CMD_LINK_STATUS 0x0A
/** @brief 开关无线模式（payload: 0 关闭 / 1 开启，不保存到 NVS）；仅桥接器 */
#define CFG_CMD_SET_WIRELESS 0x0B
/** @brief 获取本机 Wi-Fi MAC 地址（响应 payload: MAC 6B） */
#define CFG_CMD_GET_LOCAL_MAC 0x0C

/** @brief 链路状态：无线模式未开启 */
#define CFG_LINK_STATE_OFF 0x00
/** @brief 链路状态：未设置目标 MAC 地址 */
#define CFG_LINK_STATE_NO_PEER 0x01
/** @brief 链路状态：正在连接探针 */
#define CFG_LINK_STATE_CONNECTING 0x02
/** @brief 链路状态：已连接 */
#define CFG_LINK_STATE_CONNECTED 0x03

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

/**
 * @brief 探针端执行一条控制命令（由链路层分发器在主循环中调用）
 *
 * 请求帧格式与配置接口相同（[CMD 1B][LEN 1B][PAYLOAD...]），只处理由探针
 * 执行的命令（工作模式、目标电压、目标复位）。
 *
 * @param req 请求帧（CMD + LEN + PAYLOAD）
 * @param req_len 请求帧总长度
 * @param resp 输出响应帧缓冲（[STATUS 1B][LEN 1B][PAYLOAD...]）
 * @param resp_size 响应帧缓冲大小
 * @return uint32_t 响应帧总长度
 */
uint32_t usb_config_intf_wireless_exec(const uint8_t *req, uint32_t req_len,
                                       uint8_t *resp, uint32_t resp_size);

/**
 * @brief 桥接器交付探针返回的控制应答帧（链路层分发器在主循环中调用）
 *
 * @param data_ptr 应答帧首地址（[STATUS 1B][LEN 1B][PAYLOAD...]）
 * @param data_len 应答帧长度
 */
void usb_config_intf_wireless_ctrl_resp(const uint8_t *data_ptr, uint16_t data_len);

#endif /* _USB_CONFIG_INTF_H_ */
