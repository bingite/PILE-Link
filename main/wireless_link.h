/**
 * @file wireless_link.h
 * @brief ESP-NOW 无线驱动封装（无线模式开关 / Wi-Fi 初始化 / peer 管理 / 收发缓冲）
 *
 * 两块板子运行同一份固件，角色由上电时 USB 是否被枚举决定：
 *  - 已被枚举：桥接器（@ref PILE_ROLE_BRIDGE），默认有线模式，由上位机开启无线模式
 *  - 未被枚举：探针（@ref PILE_ROLE_PROBE），上电后自动启动无线
 *
 * 本文件只负责驱动层：Wi-Fi 与 ESP-NOW 的初始化/关闭、peer 的增删、原始帧的收发。
 * 帧的编解码、去重、重传、连接与心跳由 wireless_proto 负责。
 *
 * ESP-NOW 的收发回调运行在 Wi-Fi 任务上下文：接收回调只把数据复制到环形缓冲，
 * 发送回调只记录结果，其余处理都在主循环中完成。
 */
#ifndef _WIRELESS_LINK_H_
#define _WIRELESS_LINK_H_

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** @brief 设备角色：桥接器（上电时 USB 已被枚举） */
#define PILE_ROLE_BRIDGE 0U
/** @brief 设备角色：探针（上电 2 s 内 USB 未被枚举） */
#define PILE_ROLE_PROBE 1U

/** @brief NVS 键名：连接目标的 MAC 地址（6 字节 blob） */
#define PILE_NVS_KEY_PEER_MAC "peer_mac"
/** @brief NVS 键名：无线信道号（u8） */
#define PILE_NVS_KEY_CHAN "chan"

/** @brief 链路状态：无线模式未开启 */
#define WIRELESS_STATE_OFF 0x00
/** @brief 链路状态：未设置目标 MAC 地址 */
#define WIRELESS_STATE_NO_PEER 0x01
/** @brief 链路状态：正在连接探针 */
#define WIRELESS_STATE_CONNECTING 0x02
/** @brief 链路状态：已连接 */
#define WIRELESS_STATE_CONNECTED 0x03

/**
 * @brief 设置无线收发事件唤醒的任务
 *
 * ESP-NOW 接收/发送回调在 Wi-Fi 任务上下文调用本接口记录的任务通知，
 * 使主循环在帧到达或发送完成时立即处理，无需等满 1 tick 轮询。
 *
 * @param task 需要唤醒的任务句柄（NULL 表示不唤醒）
 */
void wireless_link_set_wake_task(TaskHandle_t task);

/**
 * @brief 判断当前设备的角色是否为桥接器
 *
 * @return true 桥接器；false 探针或尚未判定
 */
bool wireless_link_is_bridge(void);

/**
 * @brief 判断设备角色是否已经判定
 *
 * @return true 已判定；false 仍在等待 USB 枚举结果
 */
bool wireless_link_role_is_decided(void);

/**
 * @brief 设置设备角色（上电时判定一次，之后不再变化）
 *
 * @param role 目标角色（@ref PILE_ROLE_BRIDGE 或 @ref PILE_ROLE_PROBE）
 */
void wireless_link_role_set(uint8_t role);

/**
 * @brief 判断无线模式是否已开启
 *
 * @return true 已开启（Wi-Fi 与 ESP-NOW 已初始化）
 */
bool wireless_link_is_enabled(void);

/**
 * @brief 判断链路是否已建立（双方已完成连接握手）
 *
 * @return true 链路就绪，可以收发业务数据
 */
bool wireless_link_is_ready(void);

/**
 * @brief 开启或关闭无线模式（仅桥接器角色有效）
 *
 * 探针角色的无线模式由上电判定自动开启，不允许关闭。
 *
 * @param enable true 开启并连接探针；false 关闭并回到有线模式
 * @return ESP_OK 成功；ESP_ERR_INVALID_ARG 当前角色不是桥接器；其余为 Wi-Fi 初始化错误
 */
esp_err_t wireless_link_set_enable(bool enable);

/**
 * @brief 获取当前的链路状态
 *
 * @return uint8_t 链路状态（@ref WIRELESS_STATE_OFF ~ @ref WIRELESS_STATE_CONNECTED）
 */
uint8_t wireless_link_state_get(void);

/**
 * @brief 设置链路的连接标志（由协议层在连接建立或超时断开时调用）
 *
 * @param connected true 链路已建立；false 链路已断开
 */
void wireless_link_connected_set(bool connected);

/**
 * @brief 获取最近一帧接收信号的 RSSI
 *
 * @return int8_t RSSI，单位 dBm；未收到过任何帧时为 0
 */
int8_t wireless_link_rssi_get(void);

/**
 * @brief 从 NVS 读取连接目标的 MAC 地址
 *
 * @param mac_addr 输出缓冲区（6 字节）
 * @return true 读取成功；false NVS 中没有记录
 */
bool wireless_link_peer_mac_load(uint8_t *mac_addr);

/**
 * @brief 把连接目标的 MAC 地址写入 NVS（不发起连接）
 *
 * @param mac_addr 目标 MAC 地址（6 字节）
 * @return ESP_OK 成功；其余为 NVS 错误
 */
esp_err_t wireless_link_peer_mac_store(const uint8_t *mac_addr);

/**
 * @brief 从 NVS 读取无线信道号
 *
 * @return uint8_t 信道号，默认 1
 */
uint8_t wireless_link_channel_load(void);

/**
 * @brief 设置当前唯一的通信对象（与上一地址不同则替换）
 *
 * 探针在收到桥接器的连接请求后调用，把桥接器的 MAC 添加为 peer。
 *
 * @param mac_addr 对端 MAC 地址（6 字节）
 * @return ESP_OK 成功；其余为 ESP-NOW 错误
 */
esp_err_t wireless_link_peer_set(const uint8_t *mac_addr);

/**
 * @brief 判断是否已设置通信对象
 *
 * @return true 已设置 peer
 */
bool wireless_link_peer_is_set(void);

/**
 * @brief 获取当前通信对象的 MAC 地址
 *
 * @param mac_addr 输出缓冲区（6 字节）
 * @return true 已设置 peer；false 未设置
 */
bool wireless_link_peer_mac_get(uint8_t *mac_addr);

/**
 * @brief 把一个完整的链路层帧交给 ESP-NOW 发送
 *
 * 同一时刻只允许 1 帧在途：上一帧的发送回调返回之前，本函数返回 false。
 * 本函数立即返回，发送结果由 @ref wireless_link_tx_is_busy 返回 false 后通过
 * @ref wireless_link_tx_result_get 读取。
 *
 * @param frame_ptr 帧首地址（帧头 + 载荷）
 * @param frame_len 帧长度，不超过 ESP_NOW_MAX_DATA_LEN_V2
 * @return true 已交给驱动；false 无线模式未开启、上一帧仍在途或驱动拒绝
 */
bool wireless_link_tx_frame(const uint8_t *frame_ptr, uint16_t frame_len);

/**
 * @brief 判断上一帧是否仍在发送中
 *
 * @return true 发送回调尚未返回
 */
bool wireless_link_tx_is_busy(void);

/**
 * @brief 获取最近一次发送的结果
 *
 * @return true 发送成功；false 发送失败
 */
bool wireless_link_tx_result_get(void);

/**
 * @brief 强制结束一次长时间没有回调的发送（按失败处理）
 */
void wireless_link_tx_abort(void);

/**
 * @brief 更新最近一次收到对端有效帧的时间和信号强度（由协议层在校验通过后调用）
 *
 * @param rssi 该帧的 RSSI，单位 dBm
 */
void wireless_link_rx_keepalive(int8_t rssi);

/**
 * @brief 判断距最近一次收到对端有效帧是否已超过指定时间
 *
 * @param timeout_us 超时时间，单位微秒
 * @return true 已超时；false 未超时
 */
bool wireless_link_rx_is_timed_out(int64_t timeout_us);

/**
 * @brief 从接收环形缓冲取出一帧
 *
 * 缓冲为空时返回 0。
 *
 * @param frame_ptr 输出缓冲区（至少 ESP_NOW_MAX_DATA_LEN_V2 字节）
 * @param frame_size 输出缓冲区大小
 * @param src_addr 输出源 MAC 地址（6 字节，可为 NULL）
 * @param rssi_ptr 输出该帧的 RSSI（可为 NULL）
 * @return uint16_t 帧长度；0 表示没有数据
 */
uint16_t wireless_link_rx_pop(uint8_t *frame_ptr, uint16_t frame_size,
                              uint8_t *src_addr, int8_t *rssi_ptr);

#endif /* _WIRELESS_LINK_H_ */
