/**
 * @file dap_engine.c
 * @brief 探针端 DAP 引擎实现
 */
#include "dap_engine.h"

#include <string.h>

#include "DAP.h"
#include "DAP_config.h"
#include "esp_log.h"

#include "wireless_link.h"
#include "wireless_proto.h"

static const char *TAG = "dap_engine";

/** @brief 待执行的 DAP 请求缓冲 */
static uint8_t s_req_buf[DAP_PACKET_SIZE];
/** @brief DAP 响应缓冲 */
static uint8_t s_resp_buf[DAP_PACKET_SIZE];
/** @brief 待执行的 DAP 请求长度 */
static uint16_t s_req_len;
/** @brief 是否有待执行的请求 */
static bool s_req_pending;

void dap_engine_init(void)
{
    DAP_Setup();
}

void dap_engine_request(const uint8_t *req_ptr, uint16_t req_len)
{
    if (req_len > sizeof(s_req_buf)) {
        ESP_LOGW(TAG, "request too long: %u", req_len);
        return;
    }
    /* 链路层同一时刻只转发一条在途请求，这里不会覆盖未执行的请求 */
    memcpy(s_req_buf, req_ptr, req_len);
    s_req_len = req_len;
    s_req_pending = true;
}

void dap_engine_link_changed(bool link_up)
{
    if (link_up) {
        DAP_Setup(); /* 重新初始化 DAP 端口 */
    }
    s_req_pending = false;
}

void dap_engine_handle(void)
{
    uint32_t resp_len;

    /* 等链路层空闲再执行，执行完可以立即回响应，缩短响应缓存的空窗 */
    if (!s_req_pending || !wireless_proto_is_idle()) {
        return;
    }
    s_req_pending = false;
    if (!wireless_link_is_ready()) {
        return;
    }
    /* 低 16 位为响应长度；使用 DAP_ExecuteCommand 以支持打包命令（0x7F） */
    resp_len = (uint32_t)DAP_ExecuteCommand(s_req_buf, s_resp_buf) & 0xFFFFU;
    if ((resp_len == 0U) || (resp_len > DAP_PACKET_SIZE)) {
        s_resp_buf[0] = DAP_ERROR;
        resp_len = 1U;
    }
    (void)wireless_proto_send(WIRELESS_FRAME_DAP_RESP, s_resp_buf, (uint16_t)resp_len);
}
