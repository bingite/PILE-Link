/**
 * @file usb_dap.c
 * @brief CMSIS-DAP v2 接口实现（WinUSB vendor bulk，接口 0）
 *
 * 数据通路：
 *   USB OUT -> 环形缓冲 -> usb_dap_handle() 解析一条命令 -> DAP_ProcessCommand
 *   -> USB IN 回传响应。
 */
#include "usb_dap.h"

#include "DAP.h"
#include "chry_ringbuffer.h"
#include "usbd_core.h"

/** @brief DAP 命令接收环形缓冲（USB OUT -> 处理循环） */
static chry_ringbuffer_t g_dap_rx;
/** @brief 环形缓冲存储区 */
static uint8_t g_dap_rx_pool[DAP_PACKET_SIZE * DAP_PACKET_COUNT];

/** @brief 当前待发送的响应缓冲 */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_dap_tx_buf[DAP_PACKET_SIZE];
/** @brief DAP OUT 接收缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_dap_out_buf[DAP_PACKET_SIZE];

/** @brief 是否存在已完整的 DAP 命令包 */
static volatile bool s_dap_packet_ready;
/** @brief IN 端点是否空闲 */
static volatile bool s_dap_tx_idle = true;
/** @brief OUT 端点是否空闲（等待重新挂载读传输） */
static volatile bool s_dap_rx_idle;
/** @brief DAP 接口实例 */
static struct usbd_interface s_dap_intf;
/** @brief USB 总线号 */
static uint8_t s_dap_busid;

/** @brief 命令包长度队列深度（环形缓冲最多容纳 DAP_PACKET_COUNT 个满包，留足余量） */
#define DAP_PKT_LEN_QUEUE_DEPTH 16U

/** @brief 命令包实际长度队列：CMSIS-DAP v2 bulk 命令包为变长 USB OUT 传输，
 *         必须记录每个传输的实际长度，否则多条命令在环形缓冲中排队后会错位 */
static volatile uint16_t s_dap_pkt_len[DAP_PKT_LEN_QUEUE_DEPTH];
/** @brief 长度队列消费指针（主循环侧） */
static volatile uint8_t s_dap_pkt_head;
/** @brief 长度队列生产指针（USB 中断侧） */
static volatile uint8_t s_dap_pkt_tail;

/**
 * @brief DAP OUT 端点数据到达回调
 *
 * 将收到的数据写入环形缓冲，标记一个完整命令包就绪；
 * 若缓冲仍有空间则继续挂载读传输，否则挂起等待处理循环消费。
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 本次接收字节数
 */
static void dap_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    uint8_t next = (uint8_t)((s_dap_pkt_tail + 1U) % DAP_PKT_LEN_QUEUE_DEPTH);

    /* 先写环形缓冲，再入队长度并推进尾指针，保证消费侧看到长度时数据已就绪 */
    chry_ringbuffer_write(&g_dap_rx, g_dap_out_buf, nbytes);
    s_dap_pkt_len[s_dap_pkt_tail] = (uint16_t)nbytes;
    s_dap_pkt_tail = next;
    s_dap_packet_ready = true;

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
    s_dap_packet_ready = false;
    s_dap_rx_idle = false;
    s_dap_tx_idle = true;
    s_dap_pkt_head = 0;
    s_dap_pkt_tail = 0;
    chry_ringbuffer_reset(&g_dap_rx);
    usbd_ep_start_read(busid, DAP_OUT_EP, g_dap_out_buf, DAP_PACKET_SIZE);
}

void usb_dap_handle(void)
{
    uint8_t request[DAP_PACKET_SIZE];
    uint32_t resp_len;
    uint16_t pkt_len;

    if (!s_dap_packet_ready) {
        return;
    }
    if (s_dap_pkt_head == s_dap_pkt_tail) {
        return;
    }

    /* 按本包实际长度读取：CMSIS-DAP v2 bulk 命令包为变长传输，
     * 定长读取会使多条排队命令在环形缓冲中错位 */
    pkt_len = s_dap_pkt_len[s_dap_pkt_head];
    chry_ringbuffer_read(&g_dap_rx, request, pkt_len);
    s_dap_pkt_head = (uint8_t)((s_dap_pkt_head + 1U) % DAP_PKT_LEN_QUEUE_DEPTH);

    if (s_dap_pkt_head == s_dap_pkt_tail) {
        s_dap_packet_ready = false;
    }

    resp_len = DAP_ProcessCommand(request, g_dap_tx_buf) & 0xFFFFU; /* 低 16 位为响应长度 */

    /* 等待 IN 端点空闲后发送响应 */
    while (!s_dap_tx_idle) {
        ;
    }
    s_dap_tx_idle = false;
    usbd_ep_start_write(s_dap_busid, DAP_IN_EP, g_dap_tx_buf, resp_len);

    /* 若处理前因缓冲满而挂起，则恢复 OUT 读传输 */
    if (s_dap_rx_idle) {
        s_dap_rx_idle = false;
        if (chry_ringbuffer_get_free(&g_dap_rx) >= DAP_PACKET_SIZE) {
            usbd_ep_start_read(s_dap_busid, DAP_OUT_EP,
                               g_dap_out_buf, DAP_PACKET_SIZE);
        } else {
            s_dap_rx_idle = true;
        }
    }
}

void usb_dap_reset(void)
{
    s_dap_packet_ready = false;
    s_dap_tx_idle = true;
    s_dap_rx_idle = false;
    s_dap_pkt_head = 0;
    s_dap_pkt_tail = 0;
    chry_ringbuffer_reset(&g_dap_rx);
}
