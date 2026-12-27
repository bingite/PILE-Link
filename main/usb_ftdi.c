/**
 * @file usb_ftdi.c
 * @brief FT2232H JTAG 接口 USB 传输胶水层（MPSSE 核心见 ftdi-mpsse 组件）
 *
 * 负责 FTDI 通道 A/B 的 USB 接口注册、端点收发与 EP0 vendor 请求处理；
 * MPSSE 命令解析与 JTAG 位操作由 local_component/ftdi-mpsse 引擎完成。
 * 数据通路：
 *   USB OUT -> ftdi_mpsse_out_write() -> 引擎解析执行 -> send 回调
 *   -> DMA 缓冲 -> USB IN 端点。
 */
#include "usb_ftdi.h"

#include <string.h>

#include "usbd_core.h"

#include "ftdi_mpsse.h"

/** @brief FTDI 端点最大包大小（高速 USB） */
#define FTDI_EP_MPS FTDI_MPSSE_EP_MPS

/* ================ FTDI EP0 vendor 请求 ================ */

/** @brief FTDI vendor 请求：复位设备/清除缓冲 */
#define SIO_RESET 0x00
/** @brief FTDI vendor 请求：设置调制解调器控制 */
#define SIO_SET_MODEM_CTRL 0x01
/** @brief FTDI vendor 请求：设置流控 */
#define SIO_SET_FLOW_CTRL 0x02
/** @brief FTDI vendor 请求：设置波特率 */
#define SIO_SET_BAUD_RATE 0x03
/** @brief FTDI vendor 请求：设置数据格式 */
#define SIO_SET_DATA 0x04
/** @brief FTDI vendor 请求：读取调制解调器状态 */
#define SIO_POLL_MODEM_STATUS 0x05
/** @brief FTDI vendor 请求：设置事件字符 */
#define SIO_SET_EVENT_CHAR 0x06
/** @brief FTDI vendor 请求：设置错误字符 */
#define SIO_SET_ERROR_CHAR 0x07
/** @brief FTDI vendor 请求：设置延迟定时器 */
#define SIO_SET_LATENCY_TIMER 0x09
/** @brief FTDI vendor 请求：读取延迟定时器 */
#define SIO_GET_LATENCY_TIMER 0x0A
/** @brief FTDI vendor 请求：设置位模式 */
#define SIO_SET_BITMODE 0x0B
/** @brief FTDI vendor 请求：读引脚状态 */
#define SIO_READ_PINS 0x0C
/** @brief FTDI vendor 请求：读取 EEPROM 字 */
#define SIO_READ_EEPROM 0x90

/** @brief IN 端点发送缓冲（DMA，引擎响应数据经 send 回调拷入） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_out_buf[FTDI_EP_MPS];
/** @brief OUT 端点接收缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_in_buf[FTDI_EP_MPS];
/** @brief 通道 B OUT 数据丢弃缓冲（DMA，不实现通道功能） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_b_discard_buf[FTDI_EP_MPS];
/** @brief 通道 B 复位状态包（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_b_status_buf[2] = { 0x02, 0x60 };

/** @brief EP0 两字节读取请求响应缓冲 */
static uint16_t s_ftdi_ctrl_response;
/** @brief OUT 端点是否挂起（等待 MPSSE 接收缓冲腾出空间） */
static volatile bool s_ftdi_rx_idle;
/** @brief USB 总线号 */
static uint8_t s_ftdi_busid;
/** @brief FTDI 通道 A 接口实例 */
static struct usbd_interface s_ftdi_intf;
/** @brief FTDI 通道 B 接口实例（仅供驱动枚举） */
static struct usbd_interface s_ftdi_b_intf;

/* ================ USB 端点回调 ================ */

/**
 * @brief MPSSE 响应数据发送回调（ftdi-mpsse 引擎 -> USB IN 端点）
 *
 * @param data_ptr 响应数据首地址（指向引擎内部缓冲）
 * @param data_len 数据长度（不超过 @ref FTDI_EP_MPS）
 */
static void ftdi_send_callback(const uint8_t *data_ptr, uint32_t data_len)
{
    memcpy(g_ftdi_out_buf, data_ptr, data_len);
    usbd_ep_start_write(s_ftdi_busid, FTDI_IN_EP, g_ftdi_out_buf, data_len);
}

/**
 * @brief FTDI OUT 端点数据到达回调
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 本次接收字节数
 */
static void ftdi_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    ftdi_mpsse_out_write(g_ftdi_in_buf, nbytes);

    if (ftdi_mpsse_out_free_get() >= FTDI_EP_MPS) {
        usbd_ep_start_read(busid, FTDI_OUT_EP, g_ftdi_in_buf, FTDI_EP_MPS);
    } else {
        s_ftdi_rx_idle = true;
    }
}

/**
 * @brief FTDI IN 端点发送完成回调
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 已发送字节数
 */
static void ftdi_in_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
    ftdi_mpsse_tx_done();
}

/**
 * @brief 通道 B OUT 数据到达回调（丢弃数据并继续接收）
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 本次接收字节数
 */
static void ftdi_b_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    (void)nbytes;
    usbd_ep_start_read(busid, FTDI_B_OUT_EP, g_ftdi_b_discard_buf, FTDI_EP_MPS);
}

/**
 * @brief 通道 B IN 端点发送完成回调（通道无发送功能）
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 已发送字节数
 */
static void ftdi_b_in_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
}

/** @brief FTDI 通道 A 端点注册表 */
static struct usbd_endpoint ftdi_out_ep = {
    .ep_addr = FTDI_OUT_EP,
    .ep_cb = ftdi_out_callback,
};

static struct usbd_endpoint ftdi_in_ep = {
    .ep_addr = FTDI_IN_EP,
    .ep_cb = ftdi_in_callback,
};

/** @brief FTDI 通道 B 端点注册表 */
static struct usbd_endpoint ftdi_b_out_ep = {
    .ep_addr = FTDI_B_OUT_EP,
    .ep_cb = ftdi_b_out_callback,
};

static struct usbd_endpoint ftdi_b_in_ep = {
    .ep_addr = FTDI_B_IN_EP,
    .ep_cb = ftdi_b_in_callback,
};

/* ================ EP0 vendor 请求（FTDI 协议） ================ */

/**
 * @brief 处理两个 FTDI 通道共用的读取请求
 *
 * @param setup 请求包
 * @param data IN 请求数据指针
 * @param len IN 请求数据长度
 * @return int 已处理返回 1，不属于共用读取请求返回 0
 */
static int ftdi_common_read_handler(struct usb_setup_packet *setup,
                                    uint8_t **data, uint32_t *len)
{
    switch (setup->bRequest) {
        case SIO_READ_EEPROM:
            s_ftdi_ctrl_response = ftdi_mpsse_eeprom_read((uint8_t)setup->wIndex);
            break;
        case SIO_POLL_MODEM_STATUS:
            s_ftdi_ctrl_response = 0x6002;
            break;
        default:
            return 0;
    }

    *data = (uint8_t *)&s_ftdi_ctrl_response;
    *len = 2;
    return 1;
}

/**
 * @brief FTDI 接口 EP0 vendor 请求处理
 *
 * 处理 SIO_RESET / SIO_SET_LATENCY_TIMER / SIO_GET_LATENCY_TIMER /
 * SIO_SET_BITMODE / SIO_READ_PINS 等标准 FTDI 请求。
 *
 * @param busid USB 总线号
 * @param setup 请求包
 * @param data IN 请求数据指针
 * @param len IN 请求数据长度
 * @return int 处理成功返回 0，未处理返回 -1
 */
static int ftdi_vendor_handler(uint8_t busid, struct usb_setup_packet *setup,
                               uint8_t **data, uint32_t *len)
{
    static uint8_t pins_state;
    static uint8_t latency_timer;

    (void)busid;

    /* EEPROM 读取的 wIndex 是字地址，其余请求按通道号分发。
       FTDI 协议通道号 1-based（Windows FTDI 驱动/libftdi：A=1，B=2），
       兼容 0-based（Linux ftdi_sio：A=0）；wIndex=1 按先注册的通道 A 处理 */
    if ((setup->bRequest != SIO_READ_EEPROM) &&
        ((setup->wIndex & 0xFFU) != 1U) && ((setup->wIndex & 0xFFU) != 0U)) {
        return -1;
    }
    if (ftdi_common_read_handler(setup, data, len)) {
        return 0;
    }

    switch (setup->bRequest) {
        case SIO_RESET:
            /* wValueL: 0=同时清除收发, 1=清除接收, 2=清除发送 */
            ftdi_mpsse_reset();
            ftdi_mpsse_status_prime();
            *len = 0;
            return 0;

        case SIO_SET_MODEM_CTRL:
        case SIO_SET_FLOW_CTRL:
        case SIO_SET_BAUD_RATE:
        case SIO_SET_DATA:
        case SIO_SET_EVENT_CHAR:
        case SIO_SET_ERROR_CHAR:
            /* JTAG/MPSSE 通道不涉及 UART 参数 */
            *len = 0;
            return 0;

        case SIO_SET_LATENCY_TIMER:
            ftdi_mpsse_latency_set((uint8_t)(setup->wValue & 0xFFU));
            *len = 0;
            return 0;

        case SIO_GET_LATENCY_TIMER:
            latency_timer = ftdi_mpsse_latency_get();
            *data = &latency_timer;
            *len = 1;
            return 0;

        case SIO_SET_BITMODE:
            ftdi_mpsse_set_bitmode((uint8_t)(setup->wValue >> 8));
            *len = 0;
            return 0;

        case SIO_READ_PINS:
            pins_state = ftdi_mpsse_pins_state_get();
            *data = &pins_state;
            *len = 1;
            return 0;

        default:
            /* FTDI 驱动可能发送其他请求，全部接受但不响应数据 */
            *len = 0;
            return 0;
    }
}

/**
 * @brief 通道 B EP0 vendor 请求处理（仅满足驱动初始化，不执行通道操作）
 *
 * @param busid USB 总线号
 * @param setup 请求包
 * @param data IN 请求数据指针
 * @param len IN 请求数据长度
 * @return int 始终返回 0
 */
static int ftdi_b_vendor_handler(uint8_t busid, struct usb_setup_packet *setup,
                                 uint8_t **data, uint32_t *len)
{
    static uint8_t latency_timer = 16;
    static uint8_t pins_state = 0xFF;

    /* EEPROM 读取由通道 A 统一响应，其余请求仅处理 FTDI 1-based 通道号 2
       （Windows FTDI 驱动/libftdi 的通道 B） */
    if ((setup->bRequest == SIO_READ_EEPROM) || ((setup->wIndex & 0xFFU) != 2U)) {
        return -1;
    }
    if (ftdi_common_read_handler(setup, data, len)) {
        return 0;
    }

    switch (setup->bRequest) {
        case SIO_RESET:
            usbd_ep_start_write(busid, FTDI_B_IN_EP, g_ftdi_b_status_buf, sizeof(g_ftdi_b_status_buf));
            *len = 0;
            break;
        case SIO_SET_LATENCY_TIMER:
            latency_timer = (uint8_t)(setup->wValue & 0xFFU);
            *len = 0;
            break;
        case SIO_GET_LATENCY_TIMER:
            *data = &latency_timer;
            *len = 1;
            break;
        case SIO_READ_PINS:
            *data = &pins_state;
            *len = 1;
            break;
        default:
            *len = 0;
            break;
    }
    return 0;
}

/* ================ 接口初始化与轮询 ================ */

struct usbd_interface *usb_ftdi_init(uint8_t busid)
{
    s_ftdi_busid = busid;
    ftdi_mpsse_init(ftdi_send_callback);

    s_ftdi_intf.class_interface_handler = NULL;
    s_ftdi_intf.vendor_handler = ftdi_vendor_handler;
    usbd_add_interface(busid, &s_ftdi_intf);
    usbd_add_endpoint(busid, &ftdi_out_ep);
    usbd_add_endpoint(busid, &ftdi_in_ep);

    s_ftdi_b_intf.class_interface_handler = NULL;
    s_ftdi_b_intf.vendor_handler = ftdi_b_vendor_handler;
    usbd_add_interface(busid, &s_ftdi_b_intf);
    usbd_add_endpoint(busid, &ftdi_b_out_ep);
    usbd_add_endpoint(busid, &ftdi_b_in_ep);

    return &s_ftdi_intf;
}

void usb_ftdi_start_read(uint8_t busid)
{
    s_ftdi_rx_idle = false;
    ftdi_mpsse_out_reset();
    usbd_ep_start_read(busid, FTDI_OUT_EP, g_ftdi_in_buf, FTDI_EP_MPS);
    usbd_ep_start_read(busid, FTDI_B_OUT_EP, g_ftdi_b_discard_buf, FTDI_EP_MPS);
}

void usb_ftdi_handle(void)
{
    /* 接收缓冲腾出空间后恢复 OUT 端点读取 */
    if (s_ftdi_rx_idle && ftdi_mpsse_out_free_get() >= FTDI_EP_MPS) {
        s_ftdi_rx_idle = false;
        usbd_ep_start_read(s_ftdi_busid, FTDI_OUT_EP, g_ftdi_in_buf, FTDI_EP_MPS);
    }

    ftdi_mpsse_handle();
}

void usb_ftdi_reset(void)
{
    s_ftdi_rx_idle = false;
    ftdi_mpsse_reset();
}
