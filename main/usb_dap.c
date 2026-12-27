/**
 * @file usb_dap.c
 * @brief CMSIS-DAP v2 接口实现（WinUSB vendor bulk，接口 0）
 *
 * 数据通路：
 *   USB OUT -> 环形缓冲 -> usb_dap_handle() 解析一条命令 -> DAP_ExecuteCommand
 *   -> 响应槽队列 -> USB IN 回传响应。
 */
#include "usb_dap.h"

#include <string.h>

#include "DAP.h"
#include "chry_ringbuffer.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usbd_core.h"

#include "wireless_link.h"
#include "wireless_proto.h"

/** @brief DAP 命令接收环形缓冲（USB OUT -> 处理循环） */
static chry_ringbuffer_t g_dap_rx;
/** @brief 环形缓冲存储区 */
static uint8_t g_dap_rx_pool[DAP_PACKET_SIZE * DAP_PACKET_COUNT];

/** @brief 响应发送槽数量：1 个在途 + 1 个待发，命令处理与 USB IN 发送可流水线并行 */
#define DAP_TX_SLOT_COUNT 2U
/** @brief 无在途响应时的槽位索引 */
#define DAP_TX_SLOT_NONE 0xFFU

/** @brief 响应发送缓冲槽组（DMA 读取，必须位于非缓存且对齐的 RAM） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_dap_tx_buf[DAP_TX_SLOT_COUNT][DAP_PACKET_SIZE];
/** @brief DAP OUT 接收缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_dap_out_buf[DAP_PACKET_SIZE];
/** @brief 命令解析缓冲（主循环单线程使用，避免在栈上占用 512 字节） */
static uint8_t s_dap_req_buf[DAP_PACKET_SIZE];

/** @brief IN 端点是否空闲（USB 中断置 true，发送启动前主循环置 false） */
static volatile bool s_dap_tx_idle = true;
/** @brief 待发送响应 FIFO 头/尾/数量（仅在主循环上下文访问） */
static uint8_t s_tx_q_head;
static uint8_t s_tx_q_tail;
static uint8_t s_tx_q_count;
/** @brief 各响应槽待发送长度 */
static uint16_t s_tx_slot_len[DAP_TX_SLOT_COUNT];
/** @brief 正在 DMA 发送的槽位索引，DAP_TX_SLOT_NONE 表示无 */
static uint8_t s_tx_inflight = DAP_TX_SLOT_NONE;
/** @brief OUT 端点是否空闲（等待重新挂载读传输） */
static volatile bool s_dap_rx_idle;
/** @brief DAP 接口实例 */
static struct usbd_interface s_dap_intf;
/** @brief USB 总线号 */
static uint8_t s_dap_busid;
/** @brief 等待 DAP 命令到达的任务句柄（主循环） */
static TaskHandle_t s_dap_wake_task;

/** @brief 命令包长度队列深度（环形缓冲最多容纳 DAP_PACKET_COUNT 个满包，留足余量） */
#define DAP_PKT_LEN_QUEUE_DEPTH 16U

/** @brief 命令包实际长度队列：CMSIS-DAP v2 bulk 命令包为变长 USB OUT 传输，
 *         必须记录每个传输的实际长度，否则多条命令在环形缓冲中排队后会错位 */
static volatile uint16_t s_dap_pkt_len[DAP_PKT_LEN_QUEUE_DEPTH];
/** @brief 长度队列消费指针（主循环侧） */
static volatile uint8_t s_dap_pkt_head;
/** @brief 长度队列生产指针（USB 中断侧） */
static volatile uint8_t s_dap_pkt_tail;

/* ============================= 响应发送流水线 ============================= */

/**
 * @brief 推进响应发送流水线：回收已完成发送的槽位并启动下一包 IN 发送
 *
 * 仅在主循环上下文调用。IN 完成由中断置 s_dap_tx_idle 并唤醒主循环。
 */
static void dap_tx_pump(void)
{
    /* 回收已完成发送的槽位 */
    if ((s_tx_inflight != DAP_TX_SLOT_NONE) && s_dap_tx_idle) {
        s_tx_inflight = DAP_TX_SLOT_NONE;
    }

    while ((s_tx_inflight == DAP_TX_SLOT_NONE) && (s_tx_q_count > 0U)) {
        uint8_t idx = s_tx_q_head;
        uint16_t len = s_tx_slot_len[idx];
        s_tx_q_head = (uint8_t)((idx + 1U) % DAP_TX_SLOT_COUNT);
        s_tx_q_count--;

        s_dap_tx_idle = false;
        if (usbd_ep_start_write(s_dap_busid, DAP_IN_EP, g_dap_tx_buf[idx], len) == 0) {
            s_tx_inflight = idx;
            break;
        }
        /* 启动失败：恢复空闲并丢弃该响应，继续尝试后续响应 */
        s_dap_tx_idle = true;
    }
}

/**
 * @brief 是否还有空闲响应槽（调用前应先 dap_tx_pump 回收已完成槽位）
 */
static bool dap_tx_slot_free(void)
{
    uint8_t used = (uint8_t)(s_tx_q_count + ((s_tx_inflight != DAP_TX_SLOT_NONE) ? 1U : 0U));
    return used < DAP_TX_SLOT_COUNT;
}

/**
 * @brief 把一块响应数据拷贝到空闲槽并入队（调用前需确认有空闲槽）
 */
static void dap_tx_enqueue_copy(const uint8_t *data, uint16_t len)
{
    uint8_t idx = s_tx_q_tail;
    memcpy(g_dap_tx_buf[idx], data, len);
    s_tx_slot_len[idx] = len;
    s_tx_q_tail = (uint8_t)((idx + 1U) % DAP_TX_SLOT_COUNT);
    s_tx_q_count++;
}

/**
 * @brief 入队单字节 DAP_ERROR 响应（调用前需确认有空闲槽）
 */
static void dap_tx_enqueue_error(void)
{
    uint8_t idx = s_tx_q_tail;
    g_dap_tx_buf[idx][0] = DAP_ERROR;
    s_tx_slot_len[idx] = 1U;
    s_tx_q_tail = (uint8_t)((idx + 1U) % DAP_TX_SLOT_COUNT);
    s_tx_q_count++;
}

/**
 * @brief 清空响应发送流水线状态
 */
static void dap_tx_reset(void)
{
    s_tx_q_head = 0;
    s_tx_q_tail = 0;
    s_tx_q_count = 0;
    s_tx_inflight = DAP_TX_SLOT_NONE;
    s_dap_tx_idle = true;
}

/* ============================= 无线模式 ============================= */

/** @brief 无线 DAP 状态：没有在途请求 */
#define DAP_WL_STATE_IDLE 0U
/** @brief 无线 DAP 状态：请求已取出，等待链路就绪或链路层空闲 */
#define DAP_WL_STATE_HELD 1U
/** @brief 无线 DAP 状态：请求已发出，等待探针的 DAP_RESP */
#define DAP_WL_STATE_WAIT 2U
/** @brief 链路未就绪时请求最长挂起时间，单位微秒 */
#define DAP_WL_HOLD_MAX_US 2000000LL

/** @brief 无线模式 DAP 状态机当前状态 */
static uint8_t s_dap_wl_state = DAP_WL_STATE_IDLE;
/** @brief 无线模式下暂存的请求包 */
static uint8_t s_dap_wl_req_buf[DAP_PACKET_SIZE];
/** @brief 暂存请求包的长度 */
static uint16_t s_dap_wl_req_len;
/** @brief 请求开始挂起的时间，单位微秒 */
static int64_t s_dap_wl_hold_us;
/** @brief 无线模式下收到的响应包（仅发送槽满时暂存） */
static uint8_t s_dap_wl_resp_buf[DAP_PACKET_SIZE];
/** @brief 响应包长度 */
static uint16_t s_dap_wl_resp_len;
/** @brief 是否有响应等待入队发送 */
static bool s_dap_wl_resp_pending;

/**
 * @brief 无线模式下的 DAP 状态机轮询处理
 *
 * 请求 -> DAP_REQ -> 空口 -> 探针执行；DAP_RESP -> USB IN。
 * 全程不阻塞等待：链路未就绪时请求最多挂起 2 s，超时或链路断开时回 DAP_ERROR，
 * 保证"一个请求对应一个响应"。
 */
static void dap_wireless_handle(void)
{
    int64_t now_us = esp_timer_get_time();
    uint8_t tx_result;

    dap_tx_pump();

    /* 发送槽满时暂存的响应：有空闲槽后入队发送 */
    if (s_dap_wl_resp_pending && dap_tx_slot_free()) {
        dap_tx_enqueue_copy(s_dap_wl_resp_buf, s_dap_wl_resp_len);
        s_dap_wl_resp_pending = false;
        s_dap_wl_state = DAP_WL_STATE_IDLE;
        dap_tx_pump();
    }

    switch (s_dap_wl_state) {
        case DAP_WL_STATE_HELD:
            if (!wireless_link_is_ready()) {
                if ((now_us - s_dap_wl_hold_us) >= DAP_WL_HOLD_MAX_US) {
                    goto error;
                }
                break;
            }
            if (!wireless_proto_is_idle()) {
                break;
            }
            if (wireless_proto_send(WIRELESS_FRAME_DAP_REQ, s_dap_wl_req_buf,
                                    s_dap_wl_req_len) == ESP_OK) {
                s_dap_wl_state = DAP_WL_STATE_WAIT;
            } else {
                goto error;
            }
            break;

        case DAP_WL_STATE_WAIT:
            if (s_dap_wl_resp_pending) {
                break; /* 响应已到达，等待发送槽空闲后入队 */
            }
            tx_result = wireless_proto_result_get();
            if ((tx_result == WIRELESS_TX_FAIL) || !wireless_link_is_ready()) {
                goto error;
            }
            break;

        default:
            break;
    }
    return;

error:
    /* 回一个 DAP_ERROR，避免上位机一直等待 */
    if (dap_tx_slot_free()) {
        dap_tx_enqueue_error();
        s_dap_wl_state = DAP_WL_STATE_IDLE;
        dap_tx_pump();
    } else {
        s_dap_wl_resp_buf[0] = DAP_ERROR;
        s_dap_wl_resp_len = 1U;
        s_dap_wl_resp_pending = true;
    }
}

/**
 * @brief 若处理前因缓冲满而挂起，则恢复 OUT 读传输
 */
static void dap_rx_resume(void)
{
    if (s_dap_rx_idle) {
        s_dap_rx_idle = false;
        if (chry_ringbuffer_get_free(&g_dap_rx) >= DAP_PACKET_SIZE) {
            usbd_ep_start_read(s_dap_busid, DAP_OUT_EP, g_dap_out_buf, DAP_PACKET_SIZE);
        } else {
            s_dap_rx_idle = true;
        }
    }
}

void usb_dap_wireless_resp(const uint8_t *data_ptr, uint16_t data_len)
{
    if ((s_dap_wl_state != DAP_WL_STATE_WAIT) || (data_len == 0U) ||
        (data_len > DAP_PACKET_SIZE)) {
        return;
    }

    dap_tx_pump();
    if (dap_tx_slot_free()) {
        /* 直接拷入空闲发送槽，省去中间缓存和一次拷贝 */
        dap_tx_enqueue_copy(data_ptr, data_len);
        s_dap_wl_state = DAP_WL_STATE_IDLE;
        dap_tx_pump();
        return;
    }

    /* 发送槽暂满：先暂存，等槽位空闲后再入队 */
    memcpy(s_dap_wl_resp_buf, data_ptr, data_len);
    s_dap_wl_resp_len = data_len;
    s_dap_wl_resp_pending = true;
}

void usb_dap_wireless_reset(void)
{
    s_dap_wl_state = DAP_WL_STATE_IDLE;
    s_dap_wl_resp_pending = false;
    s_dap_wl_resp_len = 0;
}

/**
 * @brief 在中断上下文中唤醒主循环
 */
static void dap_wake_main_from_isr(void)
{
    if (s_dap_wake_task != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(s_dap_wake_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/**
 * @brief DAP OUT 端点数据到达回调
 *
 * 将收到的数据写入环形缓冲并入队长度；
 * 若缓冲仍有空间则继续挂载读传输，否则挂起等待处理循环消费。
 * 0 长度包（如 ZLP）直接忽略，不入队。
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 本次接收字节数
 */
static void dap_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    uint8_t next = (uint8_t)((s_dap_pkt_tail + 1U) % DAP_PKT_LEN_QUEUE_DEPTH);

    if (nbytes > 0U) {
        if (nbytes > DAP_PACKET_SIZE) {
            nbytes = DAP_PACKET_SIZE;
        }
        /* 先写环形缓冲，再入队长度并推进尾指针，保证消费侧看到长度时数据已就绪 */
        chry_ringbuffer_write(&g_dap_rx, g_dap_out_buf, nbytes);
        s_dap_pkt_len[s_dap_pkt_tail] = (uint16_t)nbytes;
        s_dap_pkt_tail = next;

        /* 唤醒主循环立即处理，避免固定 1 tick 轮询带来的毫秒级延迟 */
        dap_wake_main_from_isr();
    }

    /* 缓冲余量不足一个满包或长度队列将满时挂起接收；
     * 由于挂载读传输要求缓冲剩余 >= DAP_PACKET_SIZE，在飞包数不超过
     * DAP_PACKET_COUNT，长度队列深度留有充分余量，正常不会触顶 */
    if (chry_ringbuffer_get_free(&g_dap_rx) >= DAP_PACKET_SIZE && next != s_dap_pkt_head) {
        usbd_ep_start_read(busid, DAP_OUT_EP, g_dap_out_buf, DAP_PACKET_SIZE);
    } else {
        s_dap_rx_idle = true;
    }
}

/**
 * @brief DAP IN 端点发送完成回调
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 已发送字节数
 */
static void dap_in_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
    s_dap_tx_idle = true;
    /* 唤醒主循环推进响应流水线/处理排队的命令，避免等满 1 tick */
    dap_wake_main_from_isr();
}

/** @brief DAP 端点注册表 */
static struct usbd_endpoint dap_out_ep = {
    .ep_addr = DAP_OUT_EP,
    .ep_cb = dap_out_callback,
};

static struct usbd_endpoint dap_in_ep = {
    .ep_addr = DAP_IN_EP,
    .ep_cb = dap_in_callback,
};

struct usbd_interface *usb_dap_init(uint8_t busid)
{
    s_dap_busid = busid;
    DAP_Setup();
    chry_ringbuffer_init(&g_dap_rx, g_dap_rx_pool, sizeof(g_dap_rx_pool));

    s_dap_intf.class_interface_handler = NULL;
    s_dap_intf.vendor_handler = NULL;
    usbd_add_interface(busid, &s_dap_intf);
    usbd_add_endpoint(busid, &dap_out_ep);
    usbd_add_endpoint(busid, &dap_in_ep);

    return &s_dap_intf;
}

void usb_dap_start_read(uint8_t busid)
{
    s_dap_rx_idle = false;
    dap_tx_reset();
    s_dap_pkt_head = 0;
    s_dap_pkt_tail = 0;
    chry_ringbuffer_reset(&g_dap_rx);
    usbd_ep_start_read(busid, DAP_OUT_EP, g_dap_out_buf, DAP_PACKET_SIZE);
}

void usb_dap_handle(void)
{
    uint16_t pkt_len;
    uint32_t resp_len;
    uint8_t slot;

    /* 回收已发送完成的响应槽并启动下一包发送 */
    dap_tx_pump();

    if (wireless_link_is_enabled()) {
        /* 无线模式：有在途请求时不再取新请求 */
        if ((s_dap_wl_state == DAP_WL_STATE_IDLE) &&
            (s_dap_pkt_head != s_dap_pkt_tail)) {
            pkt_len = s_dap_pkt_len[s_dap_pkt_head];
            s_dap_pkt_head = (uint8_t)((s_dap_pkt_head + 1U) % DAP_PKT_LEN_QUEUE_DEPTH);
            if (pkt_len > 0U) {
                if (pkt_len > sizeof(s_dap_wl_req_buf)) {
                    pkt_len = sizeof(s_dap_wl_req_buf);
                }
                (void)chry_ringbuffer_read(&g_dap_rx, s_dap_wl_req_buf, pkt_len);
                s_dap_wl_req_len = pkt_len;
                s_dap_wl_hold_us = esp_timer_get_time();
                s_dap_wl_state = DAP_WL_STATE_HELD;
            }
        }
        dap_wireless_handle();
        dap_rx_resume();
        return;
    }

    if (s_dap_pkt_head == s_dap_pkt_tail) {
        return;
    }
    /* 响应槽已满（1 包在途 + 1 包待发）时不取新命令，也不自旋等待；
     * IN 完成后由 dap_in_callback 唤醒主循环继续 */
    if (!dap_tx_slot_free()) {
        return;
    }

    /* 按本包实际长度读取：CMSIS-DAP v2 bulk 命令包为变长传输，
     * 定长读取会使多条排队命令在环形缓冲中错位 */
    pkt_len = s_dap_pkt_len[s_dap_pkt_head];
    s_dap_pkt_head = (uint8_t)((s_dap_pkt_head + 1U) % DAP_PKT_LEN_QUEUE_DEPTH);
    if (pkt_len == 0U) {
        return; /* 防御：0 长度包已在 OUT 回调中过滤 */
    }
    if (pkt_len > DAP_PACKET_SIZE) {
        pkt_len = DAP_PACKET_SIZE;
    }
    (void)chry_ringbuffer_read(&g_dap_rx, s_dap_req_buf, pkt_len);

    /* 立刻恢复 OUT 读传输，使接收下一包与命令执行并行 */
    dap_rx_resume();

    slot = s_tx_q_tail;
    resp_len = (uint32_t)DAP_ExecuteCommand(s_dap_req_buf, g_dap_tx_buf[slot]) & 0xFFFFU;
    if ((resp_len == 0U) || (resp_len > DAP_PACKET_SIZE)) {
        /* 响应长度非法：回单字节错误，防止越界读取发送缓冲 */
        g_dap_tx_buf[slot][0] = DAP_ERROR;
        resp_len = 1U;
    }
    s_tx_slot_len[slot] = (uint16_t)resp_len;
    s_tx_q_tail = (uint8_t)((slot + 1U) % DAP_TX_SLOT_COUNT);
    s_tx_q_count++;

    dap_tx_pump();
}

void usb_dap_reset(void)
{
    dap_tx_reset();
    s_dap_rx_idle = false;
    s_dap_pkt_head = 0;
    s_dap_pkt_tail = 0;
    chry_ringbuffer_reset(&g_dap_rx);
    usb_dap_wireless_reset();
}

void usb_dap_set_wake_task(TaskHandle_t task)
{
    s_dap_wake_task = task;
}
