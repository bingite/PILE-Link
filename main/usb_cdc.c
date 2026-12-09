/**
 * @file usb_cdc.c
 * @brief CDC-ACM 虚拟串口实现（USB <-> 硬件 UART1 桥接）
 *
 * 数据通路：
 *   有线模式（桥接器，无线未开启）：
 *     USB OUT -> g_usbrx 环形缓冲 -> UART TX
 *     UART RX -> g_uartrx 环形缓冲 -> USB IN
 *   无线模式：
 *     桥接器：USB OUT -> UART_DOWN -> 空口；UART_UP -> g_uartrx -> USB IN
 *     探针：  UART_DOWN -> UART TX；UART RX -> UART_UP -> 空口
 */
#include "usb_cdc.h"

#include <string.h>

#include "chry_ringbuffer.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/gpio_num.h"
#include "usbd_cdc_acm.h"
#include "usbd_core.h"

#include "wireless_link.h"
#include "wireless_proto.h"

static const char *TAG = "usb_cdc";

/** @brief 桥接使用的 UART 端口号 */
#define CDC_UART_NUM UART_NUM_1
/** @brief UART TX 引脚（连接目标板 RX） */
#define CDC_UART_TX_PIN GPIO_NUM_7
/** @brief UART RX 引脚（连接目标板 TX） */
#define CDC_UART_RX_PIN GPIO_NUM_6
/** @brief UART 接收缓冲长度 */
#define CDC_UART_RX_BUF_SIZE 2048
/** @brief UART 发送环形缓冲长度（信用额度按其剩余空间计算） */
#define CDC_UART_TX_BUF_SIZE 2048
/** @brief 无线模式下 UART_UP 攒包的最大长度 */
#define CDC_UP_PKT_MAX CDC_EP_MPS
/** @brief UART_UP 攒包超时时间，单位微秒 */
#define CDC_UP_FLUSH_US 4000LL
/** @brief 信用额度检查间隔，单位微秒 */
#define CDC_CREDIT_INTERVAL_US 10000LL
/** @brief 信用额度强制上报间隔，单位微秒 */
#define CDC_CREDIT_FORCE_US 500000LL
/** @brief 线路编码控制帧长度：[CMD 1B][LEN 1B][7 字节载荷] */
#define CDC_LINE_CODING_FRAME_LEN 9U

/** @brief USB -> UART 环形缓冲 */
static chry_ringbuffer_t g_usbrx;
/** @brief UART -> USB 环形缓冲 */
static chry_ringbuffer_t g_uartrx;
/** @brief 环形缓冲存储区 */
static uint8_t g_usbrx_pool[8192];
static uint8_t g_uartrx_pool[8192];

/** @brief USB OUT 接收缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_cdc_out_buf[CDC_EP_MPS];
/** @brief USB IN 发送缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_cdc_in_buf[CDC_EP_MPS];
/** @brief USB -> UART 搬运暂存缓冲 */
static uint8_t g_uart_stage_buf[CDC_EP_MPS];

/** @brief IN 端点是否空闲 */
static volatile bool s_cdc_tx_idle = true;
/** @brief OUT 端点是否挂起（等待缓冲腾出空间） */
static volatile bool s_cdc_rx_idle;
/** @brief USB 总线号 */
static uint8_t s_cdc_busid;
/** @brief 当前波特率缓存（用于 get_line_coding） */
static struct cdc_line_coding s_line_coding = { 115200, 0x00, 0x00, 0x08 };

/** @brief 无线模式：线路编码是否需要重新下发给探针（每次链路建立后置位） */
static bool s_coding_dirty;
/** @brief 无线模式：探针端 UART_UP 攒包缓冲 */
static uint8_t s_up_buf[CDC_UP_PKT_MAX];
/** @brief 攒包缓冲中的字节数 */
static uint16_t s_up_len;
/** @brief 攒包缓冲中第一个字节的接收时间，单位微秒 */
static int64_t s_up_first_us;
/** @brief 最近一次上报的信用额度 */
static size_t s_credit_reported;
/** @brief 最近一次检查信用额度的时间，单位微秒 */
static int64_t s_credit_check_us;
/** @brief 最近一次上报信用额度的时间，单位微秒 */
static int64_t s_credit_sent_us;

/**
 * @brief 把线路编码应用到本机 UART
 *
 * @param line_coding 线路编码
 */
static void cdc_uart_config(const struct cdc_line_coding *line_coding)
{
    uart_param_config(CDC_UART_NUM, &(uart_config_t){
        .baud_rate = (int)line_coding->dwDTERate,
        .source_clk = UART_SCLK_DEFAULT,
        .data_bits = UART_DATA_8_BITS,
        .parity = (line_coding->bParityType == 1) ? UART_PARITY_ODD :
                  (line_coding->bParityType == 2) ? UART_PARITY_EVEN : UART_PARITY_DISABLE,
        .stop_bits = (line_coding->bCharFormat == 2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
    });
}

/**
 * @brief 判断是否可以恢复 CDC OUT 端点的读取
 *
 * 有线模式只看环形缓冲空间；无线模式还要求探针的 UART 发送信用额度足够，
 * 避免电脑发往目标的数据超过空口吞吐。
 *
 * @return true 可以恢复读取
 */
static bool cdc_rx_can_resume(void)
{
    if (chry_ringbuffer_get_free(&g_usbrx) < CDC_EP_MPS) {
        return false;
    }
    if (wireless_link_is_enabled()) {
        return wireless_proto_credit_get() >= CDC_EP_MPS;
    }
    return true;
}

/**
 * @brief CDC OUT 端点数据到达回调
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 本次接收字节数
 */
static void cdc_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    chry_ringbuffer_write(&g_usbrx, g_cdc_out_buf, nbytes);

    if (cdc_rx_can_resume()) {
        usbd_ep_start_read(busid, CDC_OUT_EP, g_cdc_out_buf, CDC_EP_MPS);
    } else {
        s_cdc_rx_idle = true;
    }
}

/**
 * @brief CDC IN 端点发送完成回调
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 已发送字节数
 */
static void cdc_in_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
    s_cdc_tx_idle = true;
}

/** @brief CDC 端点注册表 */
static struct usbd_endpoint cdc_out_ep = {
    .ep_addr = CDC_OUT_EP,
    .ep_cb = cdc_out_callback,
};

static struct usbd_endpoint cdc_in_ep = {
    .ep_addr = CDC_IN_EP,
    .ep_cb = cdc_in_callback,
};

/**
 * @brief CDC GET_LINE_CODING 请求处理（重写弱符号）
 *
 * @param busid USB 总线号
 * @param intf 接口号
 * @param line_coding 返回的线路编码
 */
void usbd_cdc_acm_get_line_coding(uint8_t busid, uint8_t intf,
                                  struct cdc_line_coding *line_coding)
{
    (void)busid;
    (void)intf;
    *line_coding = s_line_coding;
}

/**
 * @brief CDC SET_LINE_CODING 请求处理（重写弱符号），同步更新 UART 配置
 *
 * @param busid USB 总线号
 * @param intf 接口号
 * @param line_coding 上位机设置的线路编码
 */
void usbd_cdc_acm_set_line_coding(uint8_t busid, uint8_t intf,
                                  struct cdc_line_coding *line_coding)
{
    (void)busid;
    (void)intf;
    s_line_coding = *line_coding;
    if (wireless_link_is_enabled()) {
        /* 无线模式：UART 在探针端，由主循环封装成 CTRL_REQ 下发 */
        s_coding_dirty = true;
        return;
    }
    cdc_uart_config(line_coding);
}

void usb_cdc_init(uint8_t busid, struct usbd_interface *intf1,
                  struct usbd_interface *intf2)
{
    s_cdc_busid = busid;
    chry_ringbuffer_init(&g_usbrx, g_usbrx_pool, sizeof(g_usbrx_pool));
    chry_ringbuffer_init(&g_uartrx, g_uartrx_pool, sizeof(g_uartrx_pool));

    /* ---- UART1 初始化 ---- */
    uart_config_t uart_cfg = {
        .baud_rate = (int)s_line_coding.dwDTERate,
        .source_clk = UART_SCLK_DEFAULT,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
    };
    ESP_ERROR_CHECK(uart_param_config(CDC_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(CDC_UART_NUM, CDC_UART_TX_PIN, CDC_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    /* 探针通过 UART 发送环形缓冲的剩余空间计算信用额度 */
    ESP_ERROR_CHECK(uart_driver_install(CDC_UART_NUM, CDC_UART_RX_BUF_SIZE,
                                         CDC_UART_TX_BUF_SIZE, 0, NULL, 0));

    /* ---- CDC 接口与端点注册 ---- */
    usbd_add_interface(busid, usbd_cdc_acm_init_intf(busid, intf1));
    usbd_add_interface(busid, usbd_cdc_acm_init_intf(busid, intf2));
    usbd_add_endpoint(busid, &cdc_out_ep);
    usbd_add_endpoint(busid, &cdc_in_ep);
}

void usb_cdc_start_read(uint8_t busid)
{
    s_cdc_tx_idle = true;
    s_cdc_rx_idle = false;
    chry_ringbuffer_reset(&g_usbrx);
    usbd_ep_start_read(busid, CDC_OUT_EP, g_cdc_out_buf, CDC_EP_MPS);
}

/**
 * @brief 无线模式下桥接器一侧的串口数据处理
 *
 * 电脑 -> 目标：g_usbrx -> UART_DOWN，发送量受信用额度限制；
 * 目标 -> 电脑：g_uartrx -> USB IN。
 */
static void cdc_wireless_bridge_handle(void)
{
    uint8_t coding_frame[CDC_LINE_CODING_FRAME_LEN];
    bool link_ready = wireless_link_is_ready();
    uint16_t credit = wireless_proto_credit_get();
    uint32_t len;

    /* 链路建立后把线路编码下发给探针 */
    if (link_ready && s_coding_dirty && wireless_proto_is_idle()) {
        coding_frame[0] = WIRELESS_CTRL_LINE_CODING;
        coding_frame[1] = 7U;
        coding_frame[2] = (uint8_t)(s_line_coding.dwDTERate & 0xFFU);
        coding_frame[3] = (uint8_t)((s_line_coding.dwDTERate >> 8) & 0xFFU);
        coding_frame[4] = (uint8_t)((s_line_coding.dwDTERate >> 16) & 0xFFU);
        coding_frame[5] = (uint8_t)((s_line_coding.dwDTERate >> 24) & 0xFFU);
        coding_frame[6] = s_line_coding.bCharFormat;
        coding_frame[7] = s_line_coding.bParityType;
        coding_frame[8] = s_line_coding.bDataBits;
        if (wireless_proto_send(WIRELESS_FRAME_CTRL_REQ, coding_frame,
                                sizeof(coding_frame)) == ESP_OK) {
            s_coding_dirty = false;
        }
    }

    /* USB -> UART_DOWN */
    if (link_ready && wireless_proto_is_idle()) {
        len = chry_ringbuffer_get_used(&g_usbrx);
        if (len > CDC_EP_MPS) {
            len = CDC_EP_MPS;
        }
        if (len > credit) {
            len = credit;
        }
        if (len > 0U) {
            (void)chry_ringbuffer_read(&g_usbrx, g_uart_stage_buf, len);
            (void)wireless_proto_send(WIRELESS_FRAME_UART_DOWN, g_uart_stage_buf, (uint16_t)len);
            wireless_proto_credit_consume((uint16_t)len);
        }
    }

    /* g_uartrx -> USB IN */
    if (s_cdc_tx_idle && !chry_ringbuffer_check_empty(&g_uartrx)) {
        len = chry_ringbuffer_read(&g_uartrx, g_cdc_in_buf, CDC_EP_MPS);
        if (len > 0U) {
            s_cdc_tx_idle = false;
            usbd_ep_start_write(s_cdc_busid, CDC_IN_EP, g_cdc_in_buf, len);
        }
    }

    /* 若 OUT 端点因缓冲满或信用额度不足而挂起，则恢复读传输 */
    if (s_cdc_rx_idle && cdc_rx_can_resume()) {
        s_cdc_rx_idle = false;
        usbd_ep_start_read(s_cdc_busid, CDC_OUT_EP, g_cdc_out_buf, CDC_EP_MPS);
    }
}

void usb_cdc_probe_handle(void)
{
    int64_t now_us;
    size_t tx_free = 0;
    int rx;

    if (!wireless_link_is_ready()) {
        return;
    }
    now_us = esp_timer_get_time();

    /* UART RX -> UART_UP：攒满 512 字节或攒满 4 ms 就发送 */
    if (s_up_len < sizeof(s_up_buf)) {
        rx = uart_read_bytes(CDC_UART_NUM, &s_up_buf[s_up_len], sizeof(s_up_buf) - s_up_len, 0);
        if (rx > 0) {
            if (s_up_len == 0U) {
                s_up_first_us = now_us;
            }
            s_up_len = (uint16_t)(s_up_len + (uint16_t)rx);
        }
    }
    if ((s_up_len > 0U) && wireless_proto_is_idle() &&
        ((s_up_len >= sizeof(s_up_buf)) || ((now_us - s_up_first_us) >= CDC_UP_FLUSH_US))) {
        if (wireless_proto_send(WIRELESS_FRAME_UART_UP, s_up_buf, s_up_len) == ESP_OK) {
            s_up_len = 0U;
        }
    }

    /* CREDIT：数值变化时上报 UART 发送缓冲区剩余空间，至少每 500 ms 上报一次 */
    if (((now_us - s_credit_check_us) >= CDC_CREDIT_INTERVAL_US) && wireless_proto_is_idle()) {
        uint8_t credit_frame[2];
        s_credit_check_us = now_us;
        if (uart_get_tx_buffer_free_size(CDC_UART_NUM, &tx_free) == ESP_OK) {
            if ((tx_free != s_credit_reported) || ((now_us - s_credit_sent_us) >= CDC_CREDIT_FORCE_US)) {
                credit_frame[0] = (uint8_t)(tx_free & 0xFFU);
                credit_frame[1] = (uint8_t)((tx_free >> 8) & 0xFFU);
                if (wireless_proto_send(WIRELESS_FRAME_CREDIT, credit_frame, sizeof(credit_frame)) == ESP_OK) {
                    s_credit_reported = tx_free;
                    s_credit_sent_us = now_us;
                }
            }
        }
    }
}

void usb_cdc_wireless_tx(const uint8_t *data_ptr, uint16_t data_len)
{
    (void)uart_write_bytes(CDC_UART_NUM, data_ptr, data_len);
}

void usb_cdc_wireless_line_coding(const uint8_t *data_ptr, uint16_t data_len)
{
    struct cdc_line_coding line_coding;

    if (data_len < 7U) {
        return;
    }
    line_coding.dwDTERate = (uint32_t)data_ptr[0] | ((uint32_t)data_ptr[1] << 8) |
                            ((uint32_t)data_ptr[2] << 16) | ((uint32_t)data_ptr[3] << 24);
    line_coding.bCharFormat = data_ptr[4];
    line_coding.bParityType = data_ptr[5];
    line_coding.bDataBits = data_ptr[6];
    s_line_coding = line_coding;
    cdc_uart_config(&line_coding);
}

void usb_cdc_wireless_rx(const uint8_t *data_ptr, uint16_t data_len)
{
    /* 电脑不读取时数据在环形缓冲中积压，缓冲满则丢弃 */
    (void)chry_ringbuffer_write(&g_uartrx, (void *)data_ptr, data_len);
}

void usb_cdc_wireless_link_changed(bool link_up)
{
    if (wireless_link_is_bridge()) {
        /* 每次重新连接后重新下发线路编码 */
        s_coding_dirty = link_up;
        return;
    }
    s_up_len = 0U;
    s_credit_reported = 0;
    s_credit_check_us = 0;
    s_credit_sent_us = 0;
}

void usb_cdc_handle(void)
{
    uint32_t len;
    int sent;

    if (wireless_link_is_enabled()) {
        cdc_wireless_bridge_handle();
        return;
    }

    /* USB -> UART：将环形缓冲数据写入 UART */
    len = chry_ringbuffer_get_used(&g_usbrx);
    if (len > 0) {
        len = chry_ringbuffer_read(&g_usbrx, g_uart_stage_buf, CDC_EP_MPS);
        sent = uart_write_bytes(CDC_UART_NUM, g_uart_stage_buf, len);
        if (sent < 0) {
            ESP_LOGE(TAG, "uart write error");
        }
    }

    /* UART -> USB：读取 UART 数据并从 IN 端点发出 */
    if (s_cdc_tx_idle) {
        int rx = uart_read_bytes(CDC_UART_NUM, g_cdc_in_buf, CDC_EP_MPS, 0);
        if (rx > 0) {
            s_cdc_tx_idle = false;
            usbd_ep_start_write(s_cdc_busid, CDC_IN_EP, g_cdc_in_buf, (uint32_t)rx);
        }
    }

    /* 若 OUT 端点因缓冲满而挂起，则恢复读传输 */
    if (s_cdc_rx_idle && cdc_rx_can_resume()) {
        s_cdc_rx_idle = false;
        usbd_ep_start_read(s_cdc_busid, CDC_OUT_EP, g_cdc_out_buf, CDC_EP_MPS);
    }
}

void usb_cdc_reset(void)
{
    s_cdc_tx_idle = true;
    s_cdc_rx_idle = false;
    chry_ringbuffer_reset(&g_usbrx);
    chry_ringbuffer_reset(&g_uartrx);
}
