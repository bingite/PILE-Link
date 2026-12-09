/**
 * @file wireless_proto.c
 * @brief 链路层协议实现
 *
 * 所有函数都在主循环中调用；ESP-NOW 回调只负责把数据复制到 wireless_link 的
 * 接收缓冲。帧在 @ref proto_rx_frame 中校验、去重，业务数据包进入接收队列，
 * 由 @ref wireless_proto_recv 取出后分发给上层。
 */
#include "wireless_proto.h"

#include <string.h>

#include "chry_ringbuffer.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "wireless_link.h"

static const char *TAG = "wl_proto";

/** @brief 可靠帧重传间隔，单位微秒 */
#define WIRELESS_RETRY_GAP_US 5000LL
/** @brief 请求类帧等待响应的时间，单位微秒 */
#define WIRELESS_RESP_TIMEOUT_US 30000LL
/** @brief 单个帧的最大发送次数（首次发送 + 3 次重传） */
#define WIRELESS_MAX_ATTEMPTS 4U
/** @brief 交给驱动后等待发送回调的上限，单位微秒（超过按失败处理） */
#define WIRELESS_TX_STUCK_US 50000LL
/** @brief 未收到对端任何帧判定链路断开的时间，单位微秒 */
#define WIRELESS_LINK_TIMEOUT_US 3000000LL
/** @brief 空闲时发送心跳的间隔，单位微秒 */
#define WIRELESS_HEARTBEAT_US 500000LL
/** @brief 桥接器发起连接请求的间隔，单位微秒 */
#define WIRELESS_ASSOC_INTERVAL_US 200000LL
/** @brief 上层接收队列大小（2 的幂） */
#define WIRELESS_APP_QUEUE_SIZE 4096U
/** @brief 接收队列记录头长度：[type 1B][len 2B] */
#define WIRELESS_APP_REC_HDR_LEN 3U

/** @brief 可靠性：不重传 */
#define WIRELESS_REL_NONE 0U
/** @brief 可靠性：等待对端响应，超时重发 */
#define WIRELESS_REL_RESPONSE 1U
/** @brief 可靠性：依赖 MAC 层 ACK，发送失败重发 */
#define WIRELESS_REL_ACK 2U

/**
 * @brief 发送状态机上下文
 */
typedef struct {
    bool in_flight;                                                  /**< 帧已交给驱动，等待发送回调 */
    uint8_t frame[WIRELESS_PKT_MAX_LEN + WIRELESS_HDR_LEN];          /**< 组装好的完整帧 */
    uint16_t frame_len;                                              /**< 帧总长度 */
    uint8_t type_val;                                                /**< 帧类型 */
    uint8_t seq;                                                     /**< 帧序号 */
    uint8_t reliability;                                              /**< 可靠性类别 */
    uint8_t attempts;                                                /**< 已发送次数 */
    int64_t sent_us;                                                 /**< 最近一次交给驱动的时间 */
} wireless_tx_ctx_t;

/** @brief 上层接收队列（链路层写入，主循环读取） */
static chry_ringbuffer_t s_app_queue;
/** @brief 上层接收队列存储区 */
static uint8_t s_app_queue_pool[WIRELESS_APP_QUEUE_SIZE];

/** @brief 发送状态机上下文 */
static wireless_tx_ctx_t s_tx_ctx;
/** @brief 最近一次发送的结果 */
static uint8_t s_tx_result = WIRELESS_TX_OK;
/** @brief 本方向递增的帧序号 */
static uint8_t s_tx_seq;
/** @brief 最近一次发起发送的时间，单位微秒 */
static int64_t s_last_tx_us;

/** @brief 最近一次接受的请求的序号 */
static uint8_t s_req_seq;
/** @brief 是否已接受过请求 */
static bool s_req_seen;
/** @brief 响应缓存：是否有效 */
static bool s_cache_valid;
/** @brief 响应缓存：应答帧类型 */
static uint8_t s_cache_type;
/** @brief 响应缓存：应答载荷长度 */
static uint16_t s_cache_len;
/** @brief 响应缓存：应答载荷 */
static uint8_t s_cache_data[WIRELESS_PKT_MAX_LEN];

/** @brief 最近一次收到的非请求帧的序号 */
static uint8_t s_plain_seq;
/** @brief 是否收到过非请求帧 */
static bool s_plain_seen;

/** @brief UART 发送信用额度（仅桥接器使用） */
static volatile uint16_t s_credit;
/** @brief 链路状态变化回调 */
static wireless_link_event_cb_t s_link_event_cb;
/** @brief 链路层记录的链路状态 */
static bool s_link_up;
/** @brief 最近一次发起连接请求的时间，单位微秒 */
static int64_t s_assoc_us;

/** @brief 接收帧暂存区 */
static uint8_t s_rx_frame[WIRELESS_FRAME_MAX_LEN];
/** @brief 接收帧的源 MAC 地址 */
static uint8_t s_rx_src[6];

/**
 * @brief 发送与重传状态机（每个方向同时只有 1 帧在途）
 */
static void proto_tx_poll(void);

/**
 * @brief 获取帧类型对应的可靠性类别
 *
 * @param type_val 帧类型
 * @return uint8_t 可靠性类别（WIRELESS_REL_*）
 */
static uint8_t proto_reliability_get(uint8_t type_val)
{
    switch (type_val) {
        case WIRELESS_FRAME_LINK_ASSOC_REQ:
        case WIRELESS_FRAME_DAP_REQ:
        case WIRELESS_FRAME_CTRL_REQ:
            return WIRELESS_REL_RESPONSE;
        case WIRELESS_FRAME_LINK_ASSOC_RSP:
        case WIRELESS_FRAME_DAP_RESP:
        case WIRELESS_FRAME_CTRL_RESP:
        case WIRELESS_FRAME_UART_DOWN:
        case WIRELESS_FRAME_UART_UP:
            return WIRELESS_REL_ACK;
        default:
            return WIRELESS_REL_NONE;
    }
}

/**
 * @brief 获取应答帧对应的请求帧类型
 *
 * @param resp_type 应答帧类型
 * @return uint8_t 请求帧类型
 */
static uint8_t proto_request_type_get(uint8_t resp_type)
{
    return (uint8_t)(resp_type - 1U); /* 应答帧的帧类型 = 请求帧类型 + 1 */
}

/**
 * @brief 读取帧头中的载荷长度（小端 2 字节）
 *
 * @param frame_ptr 帧首地址
 * @return uint16_t 载荷长度
 */
static uint16_t proto_payload_len_get(const uint8_t *frame_ptr)
{
    return (uint16_t)((uint16_t)frame_ptr[4] | ((uint16_t)frame_ptr[5] << 8));
}

/**
 * @brief 把一个业务数据包放入上层接收队列
 *
 * 队列空间不足时丢弃该包。
 *
 * @param type_val 帧类型
 * @param data_ptr 载荷首地址
 * @param data_len 载荷长度
 */
static void proto_deliver(uint8_t type_val, const uint8_t *data_ptr, uint16_t data_len)
{
    uint8_t rec_hdr[WIRELESS_APP_REC_HDR_LEN];

    if (chry_ringbuffer_get_free(&s_app_queue) < (uint32_t)data_len + WIRELESS_APP_REC_HDR_LEN) {
        ESP_LOGW(TAG, "rx queue full, drop type 0x%02x", type_val);
        return;
    }
    rec_hdr[0] = type_val;
    rec_hdr[1] = (uint8_t)(data_len & 0xFFU);
    rec_hdr[2] = (uint8_t)((data_len >> 8) & 0xFFU);
    chry_ringbuffer_write(&s_app_queue, rec_hdr, sizeof(rec_hdr));
    chry_ringbuffer_write(&s_app_queue, (void *)data_ptr, data_len);
}

/**
 * @brief 启动一次发送（装入状态机，由 proto_tx_poll 实际发出）
 *
 * @param type_val 帧类型
 * @param seq 帧序号
 * @param data_ptr 载荷首地址（可为 NULL）
 * @param data_len 载荷长度
 */
static void proto_tx_start(uint8_t type_val, uint8_t seq, const uint8_t *data_ptr, uint16_t data_len)
{
    s_tx_ctx.type_val = type_val;
    s_tx_ctx.seq = seq;
    s_tx_ctx.reliability = proto_reliability_get(type_val);
    s_tx_ctx.frame[0] = type_val;
    s_tx_ctx.frame[1] = seq;
    s_tx_ctx.frame[2] = 0U; /* frag_idx：当前不分片 */
    s_tx_ctx.frame[3] = 1U; /* frag_cnt：当前不分片 */
    s_tx_ctx.frame[4] = (uint8_t)(data_len & 0xFFU);
    s_tx_ctx.frame[5] = (uint8_t)((data_len >> 8) & 0xFFU);
    if (data_len > 0U) {
        memcpy(&s_tx_ctx.frame[WIRELESS_HDR_LEN], data_ptr, data_len);
    }
    s_tx_ctx.frame_len = (uint16_t)(data_len + WIRELESS_HDR_LEN);
    s_tx_ctx.attempts = 0U;
    s_tx_ctx.in_flight = false;
    s_tx_ctx.sent_us = esp_timer_get_time() - WIRELESS_RETRY_GAP_US; /* 立即发送 */
    s_tx_result = WIRELESS_TX_PENDING;
}

/**
 * @brief 更新链路状态并通知上层
 *
 * @param link_up true 链路建立；false 链路断开
 */
static void proto_link_set(bool link_up)
{
    if (s_link_up == link_up) {
        return;
    }
    s_link_up = link_up;
    wireless_link_connected_set(link_up);
    if (!link_up) {
        s_credit = 0U;
    }
    if (s_link_event_cb != NULL) {
        s_link_event_cb(link_up);
    }
}

/**
 * @brief 处理应答帧：序号与在途请求一致时结束该次发送
 *
 * 重复或过期的应答直接丢弃。
 *
 * @param type_val 应答帧类型
 * @param seq 应答帧序号（即被应答的请求序号）
 * @param data_ptr 载荷首地址
 * @param data_len 载荷长度
 */
static void proto_on_response(uint8_t type_val, uint8_t seq, const uint8_t *data_ptr, uint16_t data_len)
{
    if ((s_tx_result != WIRELESS_TX_PENDING) || (s_tx_ctx.reliability != WIRELESS_REL_RESPONSE) ||
        (s_tx_ctx.type_val != proto_request_type_get(type_val)) || (s_tx_ctx.seq != seq)) {
        return;
    }
    s_tx_result = WIRELESS_TX_OK;
    if (type_val == WIRELESS_FRAME_LINK_ASSOC_RSP) {
        proto_link_set(true);
    } else {
        proto_deliver(type_val, data_ptr, data_len);
    }
}

/**
 * @brief 重发缓存的应答（请求重复到达时调用）
 */
static void proto_resend_cached(void)
{
    if (!s_cache_valid || (s_tx_result == WIRELESS_TX_PENDING)) {
        return;
    }
    proto_tx_start(s_cache_type, s_req_seq, s_cache_data, s_cache_len);
    proto_tx_poll();
}

/**
 * @brief 请求类帧的去重入口
 *
 * 序号与最近一次接受的请求相同时视为重复请求：不重新执行，只重发缓存的应答，
 * 避免对目标芯片的写操作被执行两次。
 *
 * @param seq 请求序号
 * @return true 新请求，应交给上层执行；false 重复请求
 */
static bool proto_request_filter(uint8_t seq)
{
    if (s_req_seen && (seq == s_req_seq)) {
        proto_resend_cached();
        return false;
    }
    s_req_seen = true;
    s_req_seq = seq;
    s_cache_valid = false;
    return true;
}

/**
 * @brief 非请求帧的去重
 *
 * @param seq 帧序号
 * @return true 新帧；false 重复帧
 */
static bool proto_plain_is_new(uint8_t seq)
{
    if (s_plain_seen && (seq == s_plain_seq)) {
        return false;
    }
    s_plain_seen = true;
    s_plain_seq = seq;
    return true;
}

/**
 * @brief 判断接收到的帧是否来自可信的对端
 *
 * 已有通信对象时只接受该地址发来的帧；探针尚未添加 peer 时只接受连接请求。
 *
 * @param type_val 帧类型
 * @return true 可信
 */
static bool proto_src_is_trusted(uint8_t type_val)
{
    uint8_t peer_mac[6];

    if (wireless_link_peer_mac_get(peer_mac)) {
        return memcmp(peer_mac, s_rx_src, sizeof(peer_mac)) == 0;
    }
    return (type_val == WIRELESS_FRAME_LINK_ASSOC_REQ);
}

/**
 * @brief 解析并处理一帧接收数据
 *
 * @param frame_len 帧总长度
 * @param rssi 该帧的 RSSI
 */
static void proto_rx_frame(uint16_t frame_len, int8_t rssi)
{
    bool is_bridge = wireless_link_is_bridge();
    uint16_t payload_len;
    uint8_t type_val;
    uint8_t seq;

    if (frame_len < WIRELESS_HDR_LEN) {
        return;
    }
    type_val = s_rx_frame[0];
    seq = s_rx_frame[1];
    payload_len = proto_payload_len_get(s_rx_frame);

    /* 分片字段预留：当前只接受未分片的完整帧 */
    if ((s_rx_frame[2] != 0U) || (s_rx_frame[3] != 1U) ||
        (payload_len != (uint16_t)(frame_len - WIRELESS_HDR_LEN))) {
        return;
    }
    if (!proto_src_is_trusted(type_val)) {
        return;
    }
    wireless_link_rx_keepalive(rssi);

    switch (type_val) {
        case WIRELESS_FRAME_LINK_ASSOC_REQ:
            /* 探针：从连接请求得到桥接器的 MAC，添加为 peer 后回复连接应答 */
            if (is_bridge || !proto_request_filter(seq)) {
                break;
            }
            if (wireless_link_peer_set(s_rx_src) != ESP_OK) {
                s_req_seen = false;
                break;
            }
            proto_link_set(true);
            (void)wireless_proto_send(WIRELESS_FRAME_LINK_ASSOC_RSP, NULL, 0U);
            break;

        case WIRELESS_FRAME_LINK_ASSOC_RSP:
        case WIRELESS_FRAME_DAP_RESP:
        case WIRELESS_FRAME_CTRL_RESP:
            if (!is_bridge) {
                break;
            }
            proto_on_response(type_val, seq, &s_rx_frame[WIRELESS_HDR_LEN], payload_len);
            break;

        case WIRELESS_FRAME_DAP_REQ:
        case WIRELESS_FRAME_CTRL_REQ:
            /* 探针执行的控制帧与 DAP 帧：按请求序号去重后交给上层 */
            if (is_bridge || !proto_request_filter(seq)) {
                break;
            }
            proto_deliver(type_val, &s_rx_frame[WIRELESS_HDR_LEN], payload_len);
            break;

        case WIRELESS_FRAME_UART_DOWN:
            /* 探针：电脑发往目标的串口数据，重传的重复帧按序号丢弃 */
            if (is_bridge || !proto_plain_is_new(seq)) {
                break;
            }
            proto_deliver(type_val, &s_rx_frame[WIRELESS_HDR_LEN], payload_len);
            break;

        case WIRELESS_FRAME_UART_UP:
            /* 桥接器：目标发往电脑的串口数据 */
            if (!is_bridge || !proto_plain_is_new(seq)) {
                break;
            }
            proto_deliver(type_val, &s_rx_frame[WIRELESS_HDR_LEN], payload_len);
            break;

        case WIRELESS_FRAME_CREDIT:
            /* 桥接器：探针上报的 UART 发送缓冲区剩余空间 */
            if (!is_bridge || !proto_plain_is_new(seq) || (payload_len < 2U)) {
                break;
            }
            s_credit = (uint16_t)((uint16_t)s_rx_frame[WIRELESS_HDR_LEN] |
                                  ((uint16_t)s_rx_frame[WIRELESS_HDR_LEN + 1U] << 8));
            break;

        case WIRELESS_FRAME_LINK_HEARTBEAT:
            /* 心跳只用于保活，收到即刷新链路超时计时 */
            break;

        default:
            break;
    }
}

/**
 * @brief 从接收缓冲取出全部帧并逐帧处理
 */
static void proto_rx_drain(void)
{
    int8_t rssi = 0;
    uint16_t frame_len;

    while ((frame_len = wireless_link_rx_pop(s_rx_frame, sizeof(s_rx_frame), s_rx_src, &rssi)) != 0U) {
        proto_rx_frame(frame_len, rssi);
    }
}

/**
 * @brief 连接与心跳维护
 *
 * 桥接器在链路未建立时周期性发送连接请求；双方在链路空闲时发送心跳，
 * 超过 3 s 未收到对方任何帧则判定链路断开。
 */
static void proto_link_poll(void)
{
    int64_t now_us = esp_timer_get_time();

    if (wireless_link_is_ready()) {
        if (wireless_link_rx_is_timed_out(WIRELESS_LINK_TIMEOUT_US)) {
            proto_link_set(false);
            s_assoc_us = now_us;
        } else if (wireless_proto_is_idle() && ((now_us - s_last_tx_us) >= WIRELESS_HEARTBEAT_US)) {
            (void)wireless_proto_send(WIRELESS_FRAME_LINK_HEARTBEAT, NULL, 0U);
            return;
        }
    } else if (wireless_link_is_bridge() && wireless_link_peer_is_set() &&
               wireless_proto_is_idle() && ((now_us - s_assoc_us) >= WIRELESS_ASSOC_INTERVAL_US)) {
        /* 没有设置目标 MAC 时不发送任何帧 */
        s_assoc_us = now_us;
        (void)wireless_proto_send(WIRELESS_FRAME_LINK_ASSOC_REQ, NULL, 0U);
    }
}

/**
 * @brief 发送与重传状态机（每个方向同时只有 1 帧在途）
 */
static void proto_tx_poll(void)
{
    int64_t now_us = esp_timer_get_time();

    if (s_tx_result != WIRELESS_TX_PENDING) {
        return;
    }

    if (s_tx_ctx.in_flight) {
        /* 阶段 1：等待驱动的发送回调 */
        if (wireless_link_tx_is_busy()) {
            if ((now_us - s_tx_ctx.sent_us) < WIRELESS_TX_STUCK_US) {
                return;
            }
            wireless_link_tx_abort(); /* 驱动长时间不回调，按发送失败处理 */
        }
        s_tx_ctx.in_flight = false;
        if (wireless_link_tx_result_get()) {
            if (s_tx_ctx.reliability == WIRELESS_REL_RESPONSE) {
                return; /* 请求已发出，继续等待对端响应 */
            }
            s_tx_result = WIRELESS_TX_OK;
            return;
        }
        /* 发送失败：间隔 5 ms 后重发 */
    } else if (s_tx_ctx.reliability == WIRELESS_REL_RESPONSE) {
        /* 阶段 2：请求已发出，等待响应超时后重发 */
        if ((now_us - s_tx_ctx.sent_us) < WIRELESS_RESP_TIMEOUT_US) {
            return;
        }
    }

    /* 阶段 3：（重）发当前帧 */
    if ((now_us - s_tx_ctx.sent_us) < WIRELESS_RETRY_GAP_US) {
        return;
    }
    if (s_tx_ctx.attempts >= WIRELESS_MAX_ATTEMPTS) {
        ESP_LOGW(TAG, "tx failed, type 0x%02x", s_tx_ctx.type_val);
        s_tx_result = WIRELESS_TX_FAIL;
        return;
    }
    s_tx_ctx.attempts++;
    s_tx_ctx.sent_us = now_us;
    s_tx_ctx.in_flight = wireless_link_tx_frame(s_tx_ctx.frame, s_tx_ctx.frame_len);
}

void wireless_proto_init(void)
{
    chry_ringbuffer_init(&s_app_queue, s_app_queue_pool, sizeof(s_app_queue_pool));
    memset(&s_tx_ctx, 0, sizeof(s_tx_ctx));
    s_tx_result = WIRELESS_TX_OK;
    s_req_seen = false;
    s_cache_valid = false;
    s_plain_seen = false;
    s_credit = 0U;
    s_link_up = false;
    s_assoc_us = 0;
    s_last_tx_us = 0;
}

void wireless_proto_set_link_event_cb(wireless_link_event_cb_t event_cb)
{
    s_link_event_cb = event_cb;
}

void wireless_proto_handle(void)
{
    proto_rx_drain();
    proto_link_poll();
    proto_tx_poll();
}

bool wireless_proto_is_idle(void)
{
    return s_tx_result != WIRELESS_TX_PENDING;
}

esp_err_t wireless_proto_send(uint8_t type_val, const uint8_t *data_ptr, uint16_t data_len)
{
    uint8_t reliability;
    uint8_t seq;

    if (data_len > WIRELESS_PKT_MAX_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!wireless_link_is_enabled() || (s_tx_result == WIRELESS_TX_PENDING)) {
        return ESP_ERR_INVALID_STATE;
    }
    reliability = proto_reliability_get(type_val);
    if ((reliability != WIRELESS_REL_NONE) && !wireless_link_is_ready()) {
        return ESP_ERR_INVALID_STATE;
    }

    if (reliability == WIRELESS_REL_ACK) {
        /* 应答帧携带被应答的请求序号，并写入响应缓存 */
        seq = s_req_seq;
        s_cache_type = type_val;
        s_cache_len = data_len;
        if (data_len > 0U) {
            memcpy(s_cache_data, data_ptr, data_len);
        }
        s_cache_valid = true;
    } else {
        /* 请求帧与心跳、UART 数据使用本方向递增的序号 */
        s_tx_seq++;
        seq = s_tx_seq;
        s_last_tx_us = esp_timer_get_time();
    }

    proto_tx_start(type_val, seq, data_ptr, data_len);
    proto_tx_poll();
    return ESP_OK;
}

uint8_t wireless_proto_result_get(void)
{
    return s_tx_result;
}

bool wireless_proto_recv(uint8_t *type_val, uint8_t *data_ptr, uint16_t *data_len)
{
    uint8_t rec_hdr[WIRELESS_APP_REC_HDR_LEN];
    uint16_t pkt_len;

    if (chry_ringbuffer_get_used(&s_app_queue) < WIRELESS_APP_REC_HDR_LEN) {
        return false;
    }
    (void)chry_ringbuffer_peek(&s_app_queue, rec_hdr, sizeof(rec_hdr));
    pkt_len = (uint16_t)((uint16_t)rec_hdr[1] | ((uint16_t)rec_hdr[2] << 8));
    (void)chry_ringbuffer_drop(&s_app_queue, WIRELESS_APP_REC_HDR_LEN);
    if (chry_ringbuffer_read(&s_app_queue, data_ptr, pkt_len) != pkt_len) {
        return false;
    }
    *type_val = rec_hdr[0];
    *data_len = pkt_len;
    return true;
}

uint16_t wireless_proto_credit_get(void)
{
    return s_credit;
}

void wireless_proto_credit_consume(uint16_t data_len)
{
    s_credit = (s_credit > data_len) ? (uint16_t)(s_credit - data_len) : 0U;
}
