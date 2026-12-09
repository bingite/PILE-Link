/**
 * @file wireless_proto.h
 * @brief 链路层协议（帧编解码 / 序号去重 / 重传 / 响应缓存 / 连接与心跳 / UART 信用额度）
 *
 * 帧格式（ESP-NOW 载荷）：
 *   [type 1B][seq 1B][frag_idx 1B][frag_cnt 1B][len 2B 小端][payload...]
 * 帧头 6 字节，载荷最多 1464 字节；frag_idx / frag_cnt 为分片预留，当前固定 0 / 1。
 *
 * 可靠性分三类：
 *   - 请求类（连接请求、DAP_REQ、CTRL_REQ）：等待对端同 seq 的响应，超时后重发
 *   - 应答类及 UART 数据：依赖 MAC 层 ACK，发送回调报告失败时重发
 *   - 心跳、信用额度：不重传
 */
#ifndef _WIRELESS_PROTO_H_
#define _WIRELESS_PROTO_H_

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/** @brief 链路层帧头长度 */
#define WIRELESS_HDR_LEN 6U
/** @brief 单帧最大长度（ESP-NOW v2.0） */
#define WIRELESS_FRAME_MAX_LEN 1470U
/** @brief 单帧最大载荷长度 */
#define WIRELESS_PAYLOAD_MAX_LEN (WIRELESS_FRAME_MAX_LEN - WIRELESS_HDR_LEN)
/** @brief 应用层单个数据包的最大长度 */
#define WIRELESS_PKT_MAX_LEN 512U

/** @brief 帧类型：连接请求（桥接器 -> 探针） */
#define WIRELESS_FRAME_LINK_ASSOC_REQ 0x02
/** @brief 帧类型：连接应答（探针 -> 桥接器） */
#define WIRELESS_FRAME_LINK_ASSOC_RSP 0x03
/** @brief 帧类型：心跳（双向） */
#define WIRELESS_FRAME_LINK_HEARTBEAT 0x04
/** @brief 帧类型：DAP 命令包（桥接器 -> 探针） */
#define WIRELESS_FRAME_DAP_REQ 0x10
/** @brief 帧类型：DAP 响应包（探针 -> 桥接器） */
#define WIRELESS_FRAME_DAP_RESP 0x11
/** @brief 帧类型：电脑发往目标的数据（桥接器 -> 探针） */
#define WIRELESS_FRAME_UART_DOWN 0x20
/** @brief 帧类型：目标发往电脑的数据（探针 -> 桥接器） */
#define WIRELESS_FRAME_UART_UP 0x21
/** @brief 帧类型：控制命令（桥接器 -> 探针） */
#define WIRELESS_FRAME_CTRL_REQ 0x30
/** @brief 帧类型：控制应答（探针 -> 桥接器） */
#define WIRELESS_FRAME_CTRL_RESP 0x31
/** @brief 帧类型：UART 发送缓冲区剩余空间上报（探针 -> 桥接器） */
#define WIRELESS_FRAME_CREDIT 0x32

/** @brief 控制命令码：UART 线路编码（载荷 7 字节：波特率 4B 小端 + 停止位 + 校验 + 数据位） */
#define WIRELESS_CTRL_LINE_CODING 0x80

/** @brief 发送结果：仍在发送或等待响应 */
#define WIRELESS_TX_PENDING 0
/** @brief 发送结果：成功（请求类帧表示已收到响应） */
#define WIRELESS_TX_OK 1
/** @brief 发送结果：重传次数用尽或链路断开 */
#define WIRELESS_TX_FAIL 2

/**
 * @brief 链路状态变化回调
 *
 * @param link_up true 链路建立；false 链路断开
 */
typedef void (*wireless_link_event_cb_t)(bool link_up);

/**
 * @brief 初始化（或复位）链路层状态
 *
 * 关闭无线模式后再次调用可清除残留的发送与缓存状态。
 */
void wireless_proto_init(void);

/**
 * @brief 注册链路状态变化回调
 *
 * @param event_cb 回调函数；NULL 表示取消注册
 */
void wireless_proto_set_link_event_cb(wireless_link_event_cb_t event_cb);

/**
 * @brief 链路层轮询处理（主循环中调用，无线模式开启后每轮调用一次）
 *
 * 依次完成：解析接收缓冲并去重、连接与心跳维护、发送与重传状态机。
 */
void wireless_proto_handle(void);

/**
 * @brief 判断链路层是否空闲（没有帧正在发送或等待响应）
 *
 * @return true 空闲，可以调用 wireless_proto_send
 */
bool wireless_proto_is_idle(void);

/**
 * @brief 发送一个完整的链路层数据包（内部完成组帧与重传）
 *
 * 应答类帧（连接应答 / DAP_RESP / CTRL_RESP）自动携带最近一次接受的请求的 seq，
 * 并写入响应缓存。
 *
 * @param type_val 帧类型
 * @param data_ptr 载荷首地址（载荷为空时可为 NULL）
 * @param data_len 载荷长度（最大 @ref WIRELESS_PKT_MAX_LEN）
 * @return ESP_OK 已交给发送状态机；ESP_ERR_INVALID_ARG 载荷过长；
 *         ESP_ERR_INVALID_STATE 链路未就绪或上一帧尚未完成
 */
esp_err_t wireless_proto_send(uint8_t type_val, const uint8_t *data_ptr, uint16_t data_len);

/**
 * @brief 获取最近一次发送的结果
 *
 * @return uint8_t 发送结果（@ref WIRELESS_TX_PENDING / @ref WIRELESS_TX_OK / @ref WIRELESS_TX_FAIL）
 */
uint8_t wireless_proto_result_get(void);

/**
 * @brief 取出一个已重组完成的链路层数据包
 *
 * 需要交给上层处理的帧（DAP_REQ、UART_DOWN 等）按到达顺序排队，由本函数取出；
 * 心跳、信用额度、连接帧由链路层自己处理。
 *
 * @param type_val 输出帧类型
 * @param data_ptr 输出缓冲区（至少 @ref WIRELESS_PKT_MAX_LEN 字节）
 * @param data_len 输出载荷长度
 * @return true 取到数据包；false 当前没有数据包
 */
bool wireless_proto_recv(uint8_t *type_val, uint8_t *data_ptr, uint16_t *data_len);

/**
 * @brief 获取 UART 发送信用额度（电脑 -> 目标方向当前还可发送的字节数）
 *
 * @return uint16_t 信用额度；未连接时为 0
 */
uint16_t wireless_proto_credit_get(void);

/**
 * @brief 扣除已交给探针的 UART 数据长度（桥接器每发送一帧 UART_DOWN 后调用）
 *
 * 探针下一次上报信用额度时，本地扣减自动被新的上报值取代。
 *
 * @param data_len 已发送的字节数
 */
void wireless_proto_credit_consume(uint16_t data_len);

#endif /* _WIRELESS_PROTO_H_ */
