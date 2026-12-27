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

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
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
 * 从环形缓冲取出一条 DAP 命令，调用 DAP_ExecuteCommand 并回传响应。
 */
void usb_dap_handle(void);

/**
 * @brief 无线模式下交付探针返回的 DAP 响应包（链路层分发器在主循环中调用）
 *
 * @param data_ptr 响应包首地址
 * @param data_len 响应包长度，不超过 DAP_PACKET_SIZE
 */
void usb_dap_wireless_resp(const uint8_t *data_ptr, uint16_t data_len);

/**
 * @brief 清除无线模式的在途请求状态（关闭无线模式时调用）
 */
void usb_dap_wireless_reset(void);

/**
 * @brief 设置 DAP OUT / IN 中断唤醒的任务
 *
 * 主循环通过任务通知等待 DAP 命令到达与响应发送完成，取代固定 1 tick 轮询；
 * 必须在 USB 开始接收前调用。
 *
 * @param task 需要唤醒的任务句柄（NULL 表示不唤醒）
 */
void usb_dap_set_wake_task(TaskHandle_t task);

/**
 * @brief USB 复位事件时清理 DAP 接口状态
 */
void usb_dap_reset(void);

#endif /* _USB_DAP_H_ */
