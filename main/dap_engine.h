/**
 * @file dap_engine.h
 * @brief 探针端 DAP 引擎（从链路层取 DAP_REQ -> DAP_ProcessCommand -> 回 DAP_RESP）
 *
 * 桥接器不执行本模块。探针在本地执行 CMSIS-DAP 命令，SWD/JTAG 时序由探针
 * 直接产生，与无线链路的延迟和抖动无关。
 */
#ifndef _DAP_ENGINE_H_
#define _DAP_ENGINE_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 初始化探针端 DAP 引擎（配置 DAP 引脚）
 */
void dap_engine_init(void);

/**
 * @brief 提交一条 DAP 请求（由链路层分发器在主循环中调用）
 *
 * 请求先被缓存，链路层空闲时在 dap_engine_handle 中执行。
 *
 * @param req_ptr 一条完整的 CMSIS-DAP 命令包
 * @param req_len 命令包长度，不超过 512 字节
 */
void dap_engine_request(const uint8_t *req_ptr, uint16_t req_len);

/**
 * @brief 链路状态变化处理
 *
 * @param link_up true 链路建立（重新初始化 DAP 端口）；false 链路断开（丢弃未执行的请求）
 */
void dap_engine_link_changed(bool link_up);

/**
 * @brief DAP 引擎轮询处理（探针的主循环中调用）
 */
void dap_engine_handle(void);

#endif /* _DAP_ENGINE_H_ */
