/**
 * @file usb_cdc.c
 * @brief CDC-ACM 虚拟串口实现（USB <-> 硬件 UART1 桥接）
 *
 * 数据通路：
 *   USB OUT -> g_usbrx 环形缓冲 -> UART TX
 *   UART RX -> g_uartrx 环形缓冲 -> USB IN
 */
#include "usb_cdc.h"

#include <string.h>

#include "chry_ringbuffer.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "soc/gpio_num.h"
#include "usbd_cdc_acm.h"
#include "usbd_core.h"

static const char *TAG = "usb_cdc";

/** @brief 桥接使用的 UART 端口号 */
#define CDC_UART_NUM UART_NUM_1
/** @brief UART TX 引脚（连接目标板 RX） */
#define CDC_UART_TX_PIN GPIO_NUM_7
/** @brief UART RX 引脚（连接目标板 TX） */
#define CDC_UART_RX_PIN GPIO_NUM_6
/** @brief UART 接收缓冲长度 */
#define CDC_UART_RX_BUF_SIZE 2048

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

    if (chry_ringbuffer_get_free(&g_usbrx) >= CDC_EP_MPS) {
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
    ESP_ERROR_CHECK(uart_driver_install(CDC_UART_NUM, CDC_UART_RX_BUF_SIZE, 0, 0, NULL, 0));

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

void usb_cdc_handle(void)
{
    uint32_t len;
    int sent;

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
    if (s_cdc_rx_idle && chry_ringbuffer_get_free(&g_usbrx) >= CDC_EP_MPS) {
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
