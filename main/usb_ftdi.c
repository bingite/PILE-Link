/**
 * @file usb_ftdi.c
 * @brief FT2232H JTAG 接口实现（FTDI 协议 + MPSSE 位操作）
 *
 * 移植自开源工程 FT-LINK 的 MPSSE 解析器，在 ESP32-S31 上以 GPIO 位操作实现。
 * 数据通路：
 *   USB OUT -> g_ftdirx 环形缓冲 -> jtag_execute() 状态机解析执行 -> 响应缓冲
 *   -> 按 FTDI 规则（0x87 刷新 / 缓冲满 / 延迟定时器）从 IN 端点发出。
 */
#include "usb_ftdi.h"

#include <string.h>

#include "chry_ringbuffer.h"
#include "esp_timer.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"
#include "usbd_core.h"

/* ================ JTAG 硬件引脚 ================ */

/** @brief JTAG TCK / SWCLK 引脚 */
#define JTAG_PIN_TCK GPIO_NUM_16
/** @brief JTAG TDI 引脚 */
#define JTAG_PIN_TDI GPIO_NUM_18
/** @brief JTAG TMS / SWDIO 输出引脚 */
#define JTAG_PIN_TMS GPIO_NUM_12
/** @brief TMS/SWDIO 输出缓冲使能引脚（高电平有效） */
#define JTAG_PIN_TMS_EN GPIO_NUM_11
/** @brief JTAG TDO / SWDIO 输入引脚 */
#define JTAG_PIN_TDO GPIO_NUM_15

/** @brief FTDI 端点最大包大小（高速 USB） */
#define FTDI_EP_MPS 512

/** @brief OUT 接收环形缓冲大小 */
#define FTDI_RX_RING_SIZE 8192
/** @brief MPSSE 响应缓冲大小（IN 端点发出） */
#define FTDI_RESP_BUF_SIZE 4096

/* ================ MPSSE 命令标志位 ================ */

/** @brief 写时钟负沿（数据在 TCK 下降沿输出） */
#define CF_WCLK_F 0x01
/** @brief 位模式（单字节计数为位数-1） */
#define CF_BIT 0x02
/** @brief 读时钟负沿（数据在 TCK 下降沿采样） */
#define CF_RCLK_F 0x04
/** @brief LSB 先行 */
#define CF_LSB 0x08
/** @brief 包含 TDI 输出数据 */
#define CF_WTDI 0x10
/** @brief 回传 TDO 采样数据 */
#define CF_RTDO 0x20
/** @brief 包含 TMS 操作 */
#define CF_WTMS 0x40

/** @brief MPSSE 控制位：内部回环（TDI -> TDO） */
#define CTRL_LOOPBACK 0x01
/** @brief MPSSE 控制位：60MHz 主时钟 5 分频（DIV5，分频后 12MHz） */
#define CTRL_DIV5 0x02

/* ================ MPSSE 状态机状态 ================ */

#define MPSSE_IDLE 0          /**< 空闲，等待命令字节 */
#define MPSSE_RCV_LENGTH_L 1  /**< 接收长度低字节 */
#define MPSSE_RCV_LENGTH_H 2  /**< 接收长度高字节 */
#define MPSSE_TRANSMIT 3      /**< 数据传输进行中 */
#define MPSSE_TMS_OUT 4       /**< TMS 位序列传输 */
#define MPSSE_TCK_OUT 5       /**< 时钟脉冲输出（0x8E/0x8F） */
#define MPSSE_RCV0 6          /**< 接收参数字节 0 */
#define MPSSE_RCV1 7          /**< 接收参数字节 1 */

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

/** @brief FT2232H EEPROM 镜像（64 个 16 位字，含校验值） */
static const uint16_t s_ftdi_eeprom[64] = {
    0x0800, 0x0403, 0x6010, 0x0700, 0x3280, 0x0000, 0x0200, 0x1096,
    0x1AA6, 0x0000, 0x0046, 0x0310, 0x004F, 0x0070, 0x0065, 0x006E,
    0x002D, 0x0045, 0x0043, 0x031A, 0x0055, 0x0053, 0x0042, 0x0020,
    0x0044, 0x0065, 0x0062, 0x0075, 0x0067, 0x0067, 0x0065, 0x0072,
    [63] = 0x8803,
};

/** @brief EP0 两字节读取请求响应缓冲 */
static uint16_t s_ftdi_ctrl_response;

/* ================ 位传输函数类型 ================ */

/**
 * @brief JTAG 位传输函数类型
 *
 * @param wdata 输出数据
 * @param bcnt 位数
 * @param delay 时钟延时（空转循环数）
 * @return uint8_t TDO 采样数据
 */
typedef uint8_t (*jtag_trans_fn_t)(uint8_t wdata, uint8_t bcnt, uint32_t delay);

/* ================ 模块状态 ================ */

/** @brief OUT 接收环形缓冲（USB -> 解析器） */
static chry_ringbuffer_t g_ftdirx;
/** @brief 环形缓冲存储区 */
static uint8_t g_ftdirx_pool[FTDI_RX_RING_SIZE];

/** @brief IN 端点发送缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_out_buf[FTDI_EP_MPS];
/** @brief OUT 端点接收缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_in_buf[FTDI_EP_MPS];
/** @brief 通道 B OUT 数据丢弃缓冲（DMA，不实现通道功能） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_b_discard_buf[FTDI_EP_MPS];
/** @brief 通道 B 复位状态包（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_ftdi_b_status_buf[2] = { 0x02, 0x60 };

/** @brief MPSSE 响应数据缓冲 */
static uint8_t g_res_buf[FTDI_RESP_BUF_SIZE];
/** @brief 响应缓冲已填充长度 */
static volatile uint16_t g_res_len;
/** @brief 响应缓冲已发送偏移 */
static uint16_t g_res_sended;

/** @brief MPSSE 状态机当前状态 */
static uint8_t s_m_state;
/** @brief MPSSE 状态机当前命令 */
static uint8_t s_m_cmd;
/** @brief MPSSE 状态机剩余长度 */
static int16_t s_m_len;
/** @brief MPSSE 参数暂存 */
static uint8_t s_m_buf[2];
/** @brief TCK 分频值（freq = base/(1+div)） */
static uint16_t s_m_div;
/** @brief MPSSE 控制标志（回环、DIV5） */
static uint8_t s_m_ctrl = CTRL_DIV5;

/** @brief 当前位传输函数 */
static jtag_trans_fn_t s_jtag_trans_func;
/** @brief 当前位传输延时（空转循环数） */
static uint32_t s_jtag_delay_value = 1;

/** @brief 延迟定时器，单位 ms */
static uint8_t s_latency_timer = 2;
/** @brief 上次响应缓冲写入时间，单位 us */
static int64_t s_last_write_us;

/** @brief OUT 端点是否挂起（等待环形缓冲腾出空间） */
static volatile bool s_ftdi_rx_idle;
/** @brief IN 端点是否空闲 */
static volatile bool s_ftdi_tx_idle = true;
/** @brief USB 总线号 */
static uint8_t s_ftdi_busid;
/** @brief FTDI 通道 A 接口实例 */
static struct usbd_interface s_ftdi_intf;
/** @brief FTDI 通道 B 接口实例（仅供驱动枚举） */
static struct usbd_interface s_ftdi_b_intf;

/* ================ GPIO 位操作 ================ */

/**
 * @brief 设置 TCK 电平
 *
 * @param level 电平（0/1）
 */
static inline void jtag_tck(int level)
{
    gpio_ll_set_level(&GPIO, JTAG_PIN_TCK, level);
}

/**
 * @brief 设置 TDI 电平
 *
 * @param level 电平（0/1）
 */
static inline void jtag_tdi(int level)
{
    gpio_ll_set_level(&GPIO, JTAG_PIN_TDI, level);
}

/**
 * @brief 设置 TMS 电平
 *
 * @param level 电平（0/1）
 */
static inline void jtag_tms(int level)
{
    gpio_ll_set_level(&GPIO, JTAG_PIN_TMS, level);
}

/**
 * @brief 读取 TDO 电平
 *
 * @return int 0/1
 */
static inline int jtag_tdo_read(void)
{
    return (int)gpio_ll_get_level(&GPIO, JTAG_PIN_TDO);
}

/**
 * @brief 位操作时钟延时（近似控制 JTAG 速度）
 *
 * @param cnt 空转循环次数
 */
static inline void jtag_delay_loop(uint32_t cnt)
{
    volatile uint32_t n = cnt;
    while (n--) {
        __asm__ volatile("nop");
    }
}

/**
 * @brief 根据 TCK 分频值计算位操作延时
 *
 * ESP32-S31 @240MHz 下 GPIO 写入与循环开销的经验公式：
 * 半周期 ~= 50ns + 13ns * delay。
 */
static void jtag_set_delay(uint16_t div)
{
    uint32_t base_hz = (s_m_ctrl & CTRL_DIV5) ? 12000000U : 60000000U;
    uint32_t half_ns = 500000000U / (base_hz / (1U + div));

    if (half_ns <= 50U) {
        s_jtag_delay_value = 0;
    } else {
        s_jtag_delay_value = (half_ns - 50U) / 13U;
    }
}

/**
 * @brief JTAG 引脚初始化（TCK/TDI/TMS 输出、TDO 输入，TMS 缓冲保持使能）
 */
static void jtag_pins_setup(void)
{
    gpio_ll_input_enable(&GPIO, JTAG_PIN_TDO);
    gpio_ll_output_enable(&GPIO, JTAG_PIN_TCK);
    gpio_ll_output_enable(&GPIO, JTAG_PIN_TDI);
    gpio_ll_output_enable(&GPIO, JTAG_PIN_TMS);
    gpio_ll_output_enable(&GPIO, JTAG_PIN_TMS_EN);

    jtag_tck(0);
    jtag_tdi(0);
    jtag_tms(0);
    gpio_ll_set_level(&GPIO, JTAG_PIN_TMS_EN, 1); /* 常态保持 TMS 输出缓冲使能 */
}

/* ================ 响应缓冲 ================ */

/**
 * @brief 向响应缓冲写入一个字节
 *
 * @param data 字节
 * @return int 成功返回 0，缓冲满返回 -1
 */
static int jtag_write(uint8_t data)
{
    /* 每个 512 字节 FTDI 数据块以两字节调制解调器状态开头 */
    if ((g_res_len % FTDI_EP_MPS) == 0U) {
        if ((uint32_t)g_res_len + 3U > FTDI_RESP_BUF_SIZE) {
            return -1;
        }
        g_res_buf[g_res_len++] = 0x02;
        g_res_buf[g_res_len++] = 0x60;
    }
    if (g_res_len >= FTDI_RESP_BUF_SIZE) {
        return -1;
    }
    g_res_buf[g_res_len++] = data;
    s_last_write_us = esp_timer_get_time();
    return 0;
}

/**
 * @brief 将响应缓冲内容从 IN 端点发出（每次最多一个最大包）
 */
static void jtag_flush_resp(void)
{
    uint32_t send_len;

    if (!s_ftdi_tx_idle || g_res_len == 0) {
        return;
    }

    send_len = g_res_len - g_res_sended;
    if (send_len > FTDI_EP_MPS) {
        send_len = FTDI_EP_MPS;
    }
    if (send_len == 0) {
        return;
    }

    memcpy(g_ftdi_out_buf, &g_res_buf[g_res_sended], send_len);
    g_res_sended += (uint16_t)send_len;
    if (g_res_sended >= g_res_len) {
        g_res_len = 0;
        g_res_sended = 0;
    }

    s_ftdi_tx_idle = false;
    usbd_ep_start_write(s_ftdi_busid, FTDI_IN_EP, g_ftdi_out_buf, send_len);
}

/* ================ JTAG 位传输 ================ */

/**
 * @brief 传输若干位：TCK 空闲/结束为低电平，MSB 先行
 *
 * TDI 在 TCK 上升沿前输出，TDO 在 TCK 上升沿前采样。
 *
 * @param wdata 输出数据
 * @param bcnt 位数
 * @param delay 时钟延时
 * @return uint8_t TDO 采样数据（MSB 对齐）
 */
static uint8_t jtag_trans_msb_0(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0;

    for (uint8_t i = 0; i < bcnt; i++) {
        jtag_tdi((wdata >> 7) & 0x01U);
        jtag_delay_loop(delay);
        uint8_t rdo;
        if (s_m_ctrl & CTRL_LOOPBACK) {
            rdo = (wdata >> 7) & 0x01U;
        } else {
            rdo = (uint8_t)jtag_tdo_read();
        }
        rdata <<= 1;
        rdata |= rdo;
        jtag_tck(1);
        jtag_delay_loop(delay);
        jtag_tck(0);
        wdata <<= 1;
    }
    return rdata;
}

/**
 * @brief 传输若干位：TCK 空闲/结束为高电平，MSB 先行（负沿输出）
 *
 * TDI 在 TCK 下降沿前输出，TDO 在 TCK 下降沿后采样。
 *
 * @param wdata 输出数据
 * @param bcnt 位数
 * @param delay 时钟延时
 * @return uint8_t TDO 采样数据（MSB 对齐）
 */
static uint8_t jtag_trans_msb_1(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0;

    for (uint8_t i = 0; i < bcnt; i++) {
        jtag_tdi((wdata >> 7) & 0x01U);
        jtag_delay_loop(delay);
        jtag_tck(0);
        jtag_delay_loop(delay);
        uint8_t rdo;
        if (s_m_ctrl & CTRL_LOOPBACK) {
            rdo = (wdata >> 7) & 0x01U;
        } else {
            rdo = (uint8_t)jtag_tdo_read();
        }
        rdata <<= 1;
        rdata |= rdo;
        jtag_tck(1);
        wdata <<= 1;
    }
    return rdata;
}

/**
 * @brief 传输若干位：TCK 空闲/结束为低电平，LSB 先行
 *
 * @param wdata 输出数据
 * @param bcnt 位数
 * @param delay 时钟延时
 * @return uint8_t TDO 采样数据（LSB 对齐）
 */
static uint8_t jtag_trans_lsb_0(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0;

    for (uint8_t i = 0; i < bcnt; i++) {
        jtag_tdi(wdata & 0x01U);
        jtag_delay_loop(delay);
        uint8_t rdo;
        if (s_m_ctrl & CTRL_LOOPBACK) {
            rdo = wdata & 0x01U;
        } else {
            rdo = (uint8_t)jtag_tdo_read();
        }
        rdata >>= 1;
        rdata |= (uint8_t)(rdo << 7);
        jtag_tck(1);
        jtag_delay_loop(delay);
        jtag_tck(0);
        wdata >>= 1;
    }
    return rdata;
}

/**
 * @brief 传输若干位：TCK 空闲/结束为高电平，LSB 先行（负沿输出）
 *
 * @param wdata 输出数据
 * @param bcnt 位数
 * @param delay 时钟延时
 * @return uint8_t TDO 采样数据（LSB 对齐）
 */
static uint8_t jtag_trans_lsb_1(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0;

    for (uint8_t i = 0; i < bcnt; i++) {
        jtag_tdi(wdata & 0x01U);
        jtag_delay_loop(delay);
        jtag_tck(0);
        jtag_delay_loop(delay);
        uint8_t rdo;
        if (s_m_ctrl & CTRL_LOOPBACK) {
            rdo = wdata & 0x01U;
        } else {
            rdo = (uint8_t)jtag_tdo_read();
        }
        rdata >>= 1;
        rdata |= (uint8_t)(rdo << 7);
        jtag_tck(1);
        wdata >>= 1;
    }
    return rdata;
}

/**
 * @brief 传输 TMS 位：TCK 空闲/结束为低电平
 *
 * @param wdata bit0 起为 TMS 位序列
 * @param bcnt 位数
 * @param delay 时钟延时
 * @return uint8_t TDO 采样数据（LSB 对齐）
 */
static uint8_t jtag_trans_tms_0(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0;

    for (uint8_t i = 0; i < bcnt; i++) {
        jtag_tms(wdata & 0x01U);
        jtag_delay_loop(delay);
        uint8_t rdo;
        if (s_m_ctrl & CTRL_LOOPBACK) {
            rdo = wdata & 0x01U;
        } else {
            rdo = (uint8_t)jtag_tdo_read();
        }
        rdata >>= 1;
        rdata |= (uint8_t)(rdo << 7);
        jtag_tck(1);
        jtag_delay_loop(delay);
        jtag_tck(0);
        wdata >>= 1;
    }
    return rdata;
}

/**
 * @brief 传输 TMS 位：TCK 空闲/结束为高电平（负沿输出）
 *
 * @param wdata bit0 起为 TMS 位序列
 * @param bcnt 位数
 * @param delay 时钟延时
 * @return uint8_t TDO 采样数据（LSB 对齐）
 */
static uint8_t jtag_trans_tms_1(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0;

    for (uint8_t i = 0; i < bcnt; i++) {
        jtag_tms(wdata & 0x01U);
        jtag_delay_loop(delay);
        jtag_tck(0);
        jtag_delay_loop(delay);
        uint8_t rdo;
        if (s_m_ctrl & CTRL_LOOPBACK) {
            rdo = wdata & 0x01U;
        } else {
            rdo = (uint8_t)jtag_tdo_read();
        }
        rdata >>= 1;
        rdata |= (uint8_t)(rdo << 7);
        jtag_tck(1);
        wdata >>= 1;
    }
    return rdata;
}

/* ================ MPSSE 状态机解析器（移植自 FT-LINK） ================ */

/**
 * @brief 复位 MPSSE 状态机与响应缓冲
 */
static void mpsse_reset(void)
{
    s_m_state = MPSSE_IDLE;
    s_m_ctrl = CTRL_DIV5;
    s_m_div = 0;
    g_res_len = 0;
    g_res_sended = 0;
    jtag_set_delay(s_m_div);
    jtag_pins_setup();
}

/**
 * @brief MPSSE 命令解析执行状态机
 *
 * 从环形缓冲按状态机逐字节解析命令并执行；缓冲数据不足时保持状态，
 * 等待下次调用继续。
 */
static void jtag_execute(void)
{
    uint8_t byte;

    while (true) {
        switch (s_m_state) {
            case MPSSE_IDLE:
                if (chry_ringbuffer_read(&g_ftdirx, &byte, 1) != 1) {
                    return;
                }
                s_m_cmd = byte;
                if (s_m_cmd & 0x80U) {
                    /* 控制命令 0x8x */
                    switch (s_m_cmd) {
                        case 0x80:
                        case 0x82:
                            s_m_state = MPSSE_RCV0;
                            break;
                        case 0x81:
                        case 0x83:
                            /* 读 GPIO：本设计无用户 GPIO，返回全 1 */
                            jtag_write(0xFF);
                            break;
                        case 0x84:
                            s_m_ctrl |= CTRL_LOOPBACK;
                            break;
                        case 0x85:
                            s_m_ctrl &= (uint8_t)~CTRL_LOOPBACK;
                            break;
                        case 0x86: /* 设置 TCK 分频 */
                            s_m_state = MPSSE_RCV0;
                            break;
                        case 0x87: /* 立即回传缓冲 */
                            jtag_flush_resp();
                            break;
                        case 0x88: /* 等待 GPIOL1 高（不支持，忽略） */
                        case 0x89: /* 等待 GPIOL1 低（不支持，忽略） */
                            break;
                        case 0x8A: /* 关闭 DIV5（基频 60MHz） */
                            s_m_ctrl &= (uint8_t)~CTRL_DIV5;
                            jtag_set_delay(s_m_div);
                            break;
                        case 0x8B: /* 打开 DIV5（基频 12MHz） */
                            s_m_ctrl |= CTRL_DIV5;
                            jtag_set_delay(s_m_div);
                            break;
                        case 0x8C:
                        case 0x8D:
                            break;
                        case 0x8E: /* 输出 N 个 TCK 低电平脉冲 */
                        case 0x8F: /* 输出 N 个 TCK 字节脉冲 */
                            s_m_state = MPSSE_RCV0;
                            break;
                        case 0x96:
                        case 0x97:
                            break;
                        default:
                            /* 未知命令：按 FTDI 协议回传 0xFA + 命令 */
                            jtag_write(0xFA);
                            jtag_write(s_m_cmd);
                            break;
                    }
                } else {
                    /* 数据传输命令：按命令位选择位传输函数 */
                    uint8_t type = s_m_cmd & 0x09U;

                    s_jtag_trans_func = NULL;
                    if (s_m_cmd & CF_WTMS) {
                        if (type == 0x08U) {
                            s_jtag_trans_func = jtag_trans_tms_1;
                        } else if (type == 0x09U) {
                            s_jtag_trans_func = jtag_trans_tms_0;
                        }
                    } else if (type == 0x00U) {
                        s_jtag_trans_func = jtag_trans_msb_1;
                    } else if (type == 0x01U) {
                        s_jtag_trans_func = jtag_trans_msb_0;
                    } else if (type == 0x08U) {
                        s_jtag_trans_func = jtag_trans_lsb_1;
                    } else if (type == 0x09U) {
                        s_jtag_trans_func = jtag_trans_lsb_0;
                    }

                    if (s_jtag_trans_func == NULL) {
                        jtag_write(0xFA);
                        jtag_write(s_m_cmd);
                    } else {
                        s_m_state = MPSSE_RCV_LENGTH_L;
                    }
                }
                break;

            case MPSSE_RCV0:
                if (chry_ringbuffer_read(&g_ftdirx, &byte, 1) != 1) {
                    return;
                }
                s_m_buf[0] = byte;
                s_m_buf[1] = 0;
                if (s_m_cmd == 0x8EU || s_m_cmd == 0x8FU) {
                    s_m_state = MPSSE_TCK_OUT;
                } else {
                    s_m_state = MPSSE_RCV1;
                }
                break;

            case MPSSE_RCV1:
                if (chry_ringbuffer_read(&g_ftdirx, &byte, 1) != 1) {
                    return;
                }
                s_m_buf[1] = byte;
                if (s_m_cmd == 0x86U) {
                    s_m_div = (uint16_t)(s_m_buf[0] | ((uint16_t)s_m_buf[1] << 8));
                    jtag_set_delay(s_m_div);
                    s_m_state = MPSSE_IDLE;
                } else {
                    /* 0x80/0x82 写 GPIO：本设计无用户 GPIO，忽略 */
                    s_m_state = MPSSE_IDLE;
                }
                break;

            case MPSSE_RCV_LENGTH_L:
                if (chry_ringbuffer_read(&g_ftdirx, &byte, 1) != 1) {
                    return;
                }
                s_m_len = byte;
                if (s_m_cmd & CF_BIT) {
                    if (s_m_cmd & CF_WTMS) {
                        s_m_state = MPSSE_TMS_OUT;
                    } else {
                        s_m_state = MPSSE_TRANSMIT;
                    }
                } else {
                    s_m_state = MPSSE_RCV_LENGTH_H;
                }
                break;

            case MPSSE_RCV_LENGTH_H:
                if (chry_ringbuffer_read(&g_ftdirx, &byte, 1) != 1) {
                    return;
                }
                s_m_len |= (int16_t)((uint16_t)byte << 8);
                if (s_m_cmd & CF_WTMS) {
                    s_m_state = MPSSE_TMS_OUT;
                } else {
                    s_m_state = MPSSE_TRANSMIT;
                }
                break;

            case MPSSE_TRANSMIT: {
                uint8_t bcnt = (s_m_cmd & CF_BIT) ? (uint8_t)(s_m_len + 1) : 8;
                uint8_t wdata = 0xFF;
                uint8_t rdata;

                if (s_m_cmd & CF_WTDI) {
                    /* 纯写/读写命令：每轮传输消耗一个数据字节 */
                    if (chry_ringbuffer_read(&g_ftdirx, &wdata, 1) != 1) {
                        return;
                    }
                }

                rdata = s_jtag_trans_func(wdata, bcnt, s_jtag_delay_value);

                if (s_m_cmd & CF_RTDO) {
                    jtag_write(rdata);
                }
                if ((s_m_cmd & CF_BIT) || (s_m_len == 0)) {
                    s_m_state = MPSSE_IDLE;
                }
                s_m_len--;
                break;
            }

            case MPSSE_TMS_OUT: {
                /* 位模式：长度字节 + TMS 位序列字节 */
                uint8_t bcnt = (uint8_t)(s_m_len + 1);
                uint8_t rdata;

                if (chry_ringbuffer_read(&g_ftdirx, &byte, 1) != 1) {
                    return;
                }

                jtag_tdi((byte & 0x80U) ? 1 : 0); /* bit7 表示 TMS 期间 TDI 电平 */
                rdata = s_jtag_trans_func(byte, bcnt, s_jtag_delay_value);

                if (s_m_cmd & CF_RTDO) {
                    jtag_write(rdata);
                }
                s_m_state = MPSSE_IDLE;
                break;
            }

            case MPSSE_TCK_OUT: {
                /* 0x8E：N 个时钟；0x8F：N 个字节的时钟 */
                uint16_t count = (uint16_t)(s_m_buf[0] | ((uint16_t)s_m_buf[1] << 8));
                count += 1;
                uint32_t bcnt = (s_m_cmd == 0x8EU) ? count : (uint32_t)count * 8U;

                for (uint32_t i = 0; i < bcnt; i++) {
                    jtag_tck(0);
                    jtag_delay_loop(s_jtag_delay_value);
                    jtag_tck(1);
                    jtag_delay_loop(s_jtag_delay_value);
                }
                jtag_tck(0);
                s_m_state = MPSSE_IDLE;
                break;
            }

            default:
                s_m_state = MPSSE_IDLE;
                break;
        }
    }
}

/* ================ USB 端点回调 ================ */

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
    chry_ringbuffer_write(&g_ftdirx, g_ftdi_in_buf, nbytes);

    if (chry_ringbuffer_get_free(&g_ftdirx) >= FTDI_EP_MPS) {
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
    s_ftdi_tx_idle = true;
    /* 缓冲中仍有剩余数据则继续发送 */
    jtag_flush_resp();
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
            s_ftdi_ctrl_response = (setup->wIndex < 64U) ? s_ftdi_eeprom[setup->wIndex] : 0U;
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
            mpsse_reset();
            chry_ringbuffer_reset(&g_ftdirx);
            g_res_buf[0] = 0x02;
            g_res_buf[1] = 0x60;
            g_res_len = 2;
            jtag_flush_resp();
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
            s_latency_timer = (uint8_t)(setup->wValue & 0xFFU);
            *len = 0;
            return 0;

        case SIO_GET_LATENCY_TIMER:
            *data = &s_latency_timer;
            *len = 1;
            return 0;

        case SIO_SET_BITMODE: {
            uint8_t mode = (uint8_t)(setup->wValue >> 8);
            if (mode == 0x00U) {
                mpsse_reset(); /* 复位到普通 IO 模式 */
            } else if (mode == 0x02U || mode == 0x06U || mode == 0x0AU ||
                       mode == 0x0EU) {
                s_m_state = MPSSE_IDLE; /* 进入 MPSSE 模式 */
            }
            *len = 0;
            return 0;
        }

        case SIO_READ_PINS: {
            /* bit0=TCK bit1=TDI bit2=TDO bit3=TMS */
            pins_state = (uint8_t)(gpio_ll_get_level(&GPIO, JTAG_PIN_TCK) |
                                   (gpio_ll_get_level(&GPIO, JTAG_PIN_TDI) << 1) |
                                   (jtag_tdo_read() << 2) |
                                   (gpio_ll_get_level(&GPIO, JTAG_PIN_TMS) << 3));
            *data = &pins_state;
            *len = 1;
            return 0;
        }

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

struct usbd_interface *usb_ftdi_init(uint8_t busid)
{
    s_ftdi_busid = busid;
    chry_ringbuffer_init(&g_ftdirx, g_ftdirx_pool, sizeof(g_ftdirx_pool));

    mpsse_reset();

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
    s_ftdi_tx_idle = true;
    s_ftdi_rx_idle = false;
    chry_ringbuffer_reset(&g_ftdirx);
    usbd_ep_start_read(busid, FTDI_OUT_EP, g_ftdi_in_buf, FTDI_EP_MPS);
    usbd_ep_start_read(busid, FTDI_B_OUT_EP, g_ftdi_b_discard_buf, FTDI_EP_MPS);
}

void usb_ftdi_handle(void)
{
    if (!chry_ringbuffer_check_empty(&g_ftdirx)) {
        jtag_execute();
    }

    /* 缓冲中待发送数据达到一个最大包则刷新 */
    if (g_res_len > 0 && s_ftdi_tx_idle &&
        (g_res_len - g_res_sended) >= FTDI_EP_MPS) {
        jtag_flush_resp();
    }

    /* 延迟定时器到期且缓冲有数据则刷新回传 */
    if (g_res_len > 0 && s_ftdi_tx_idle) {
        int64_t now = esp_timer_get_time();
        if ((now - s_last_write_us) > (int64_t)s_latency_timer * 1000LL) {
            jtag_flush_resp();
        }
    }
}

void usb_ftdi_reset(void)
{
    s_ftdi_tx_idle = true;
    s_ftdi_rx_idle = false;
    g_res_len = 0;
    g_res_sended = 0;
    chry_ringbuffer_reset(&g_ftdirx);
    mpsse_reset();
}
