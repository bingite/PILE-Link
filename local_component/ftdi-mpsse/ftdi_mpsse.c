/**
 * @file ftdi_mpsse.c
 * @brief FT2232H MPSSE 引擎实现（FTDI 协议 + JTAG 位操作）
 *
 * 移植自开源工程 FT-LINK 的 MPSSE 解析器。库内不访问 USB：命令流经
 * ftdi_mpsse_out_write() 进入接收环形缓冲，ftdi_mpsse_handle() 解析执行后
 * 将响应写入响应缓冲，再按 FTDI 规则（0x87 刷新 / 缓冲满 / 延迟定时器）
 * 通过 send 回调交给调用方发送。硬件引脚操作见 ftdi_mpsse_config.h。
 */
#include "ftdi_mpsse.h"

#include <string.h>

#include "esp_attr.h"
#include "esp_timer.h"
#include "chry_ringbuffer.h"

#include "ftdi_mpsse_config.h"

/* ================ 配置常量 ================ */

/** @brief OUT 接收环形缓冲大小 */
#define FTDI_RX_RING_SIZE 8192
/** @brief MPSSE 响应缓冲大小（经 send 回调发出） */
#define FTDI_RESP_BUF_SIZE 4096
/** @brief 单次 jtag_execute 最多处理的字节移位字节数（分片执行避免长命令阻塞主循环） */
#define MPSSE_EXEC_BUDGET_BYTES 128U
/** @brief 单次 jtag_execute 最多输出的 TCK 脉冲数（0x8E/0x8F 分片） */
#define MPSSE_EXEC_BUDGET_CLKS 256U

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

/** @brief FT2232H EEPROM 镜像（64 个 16 位字，含校验值） */
static const uint16_t s_ftdi_eeprom[64] = {
    0x0800, 0x0403, 0x6010, 0x0700, 0x3280, 0x0000, 0x0200, 0x1096,
    0x1AA6, 0x0000, 0x0046, 0x0310, 0x004F, 0x0070, 0x0065, 0x006E,
    0x002D, 0x0045, 0x0043, 0x031A, 0x0055, 0x0053, 0x0042, 0x0020,
    0x0044, 0x0065, 0x0062, 0x0075, 0x0067, 0x0067, 0x0065, 0x0072,
    [63] = 0x8803,
};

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
static chry_ringbuffer_t s_rx_ring;
/** @brief 环形缓冲存储区 */
static uint8_t s_rx_ring_pool[FTDI_RX_RING_SIZE];

/** @brief MPSSE 响应数据缓冲 */
static uint8_t s_res_buf[FTDI_RESP_BUF_SIZE];
/** @brief 响应缓冲已填充长度 */
static volatile uint16_t s_res_len;
/** @brief 响应缓冲已发送偏移 */
static uint16_t s_res_sended;

/** @brief MPSSE 状态机当前状态 */
static uint8_t s_m_state;
/** @brief MPSSE 状态机当前命令 */
static uint8_t s_m_cmd;
/** @brief MPSSE 状态机剩余长度（字节模式为剩余字节数-1，范围 0..65535） */
static uint32_t s_m_len;
/** @brief MPSSE 参数暂存 */
static uint8_t s_m_buf[2];
/** @brief 0x8E/0x8F 待输出 TCK 脉冲数（支持分片继续） */
static uint32_t s_tck_out_remaining;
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

/** @brief 响应发送是否空闲（IN 端点上一笔传输已完成） */
static volatile bool s_tx_idle = true;
/** @brief 响应数据发送回调 */
static ftdi_mpsse_send_fn_t s_send_cb;

/* ================ 接收环形缓冲快速访问 ================ */

/**
 * @brief 获取接收环形缓冲可读字节数
 *
 * 单生产者（USB OUT 回调只写 in）/单消费者（主循环只写 out）模型，
 * 直接读字段避免逐字节调用库函数的开销；in 用 volatile 保证每次重新读取。
 */
static inline uint32_t mpsse_rx_used(void)
{
    return (*(volatile uint32_t *)&s_rx_ring.in) - s_rx_ring.out;
}

/**
 * @brief 从接收环形缓冲弹出一个字节
 */
static inline bool mpsse_rx_pop(uint8_t *byte)
{
    uint32_t out = s_rx_ring.out;
    if (out == *(volatile uint32_t *)&s_rx_ring.in) {
        return false;
    }
    *byte = ((const uint8_t *)s_rx_ring.pool)[out & s_rx_ring.mask];
    s_rx_ring.out = out + 1U;
    return true;
}

/**
 * @brief 获取接收环形缓冲当前连续可读区间（不推进读指针）
 */
static inline const uint8_t *mpsse_rx_linear_read(uint32_t *size)
{
    uint32_t out = s_rx_ring.out;
    uint32_t used = (*(volatile uint32_t *)&s_rx_ring.in) - out;
    uint32_t offset = out & s_rx_ring.mask;
    uint32_t remain = (s_rx_ring.mask + 1U) - offset;
    if (remain > used) {
        remain = used;
    }
    *size = remain;
    return (const uint8_t *)s_rx_ring.pool + offset;
}

/**
 * @brief 丢弃接收环形缓冲头部 size 字节（配合线性读取使用）
 */
static inline void mpsse_rx_drop(uint32_t size)
{
    s_rx_ring.out += size;
}

/* ================ 响应缓冲 ================ */

/**
 * @brief 响应缓冲是否还能写入至少一个数据字节（按 512 字节包自动预留状态头）
 */
static inline bool jtag_res_has_space(void)
{
    if ((s_res_len & (FTDI_MPSSE_EP_MPS - 1U)) == 0U) {
        return ((uint32_t)s_res_len + 3U) <= FTDI_RESP_BUF_SIZE;
    }
    return (uint32_t)s_res_len < FTDI_RESP_BUF_SIZE;
}

/**
 * @brief 计算响应缓冲还可容纳的数据字节数（扣除各块 2 字节状态头）
 *
 * @return uint32_t 可写数据字节数
 */
static uint32_t jtag_res_data_capacity(void)
{
    uint32_t pos = s_res_len;
    uint32_t cap = 0U;

    while (pos < FTDI_RESP_BUF_SIZE) {
        uint32_t block_pos = pos & (FTDI_MPSSE_EP_MPS - 1U);
        if (block_pos == 0U) {
            if (pos + 3U > FTDI_RESP_BUF_SIZE) {
                break;
            }
            pos += 2U;
            block_pos = 2U;
        }
        uint32_t n = FTDI_MPSSE_EP_MPS - block_pos;
        if (pos + n > FTDI_RESP_BUF_SIZE) {
            n = FTDI_RESP_BUF_SIZE - pos;
        }
        cap += n;
        pos += n;
    }
    return cap;
}

/**
 * @brief 批量向响应缓冲写入数据（自动插入每个 512 字节块的状态头）
 *
 * 替代原逐字节 jtag_write：仅在一批数据完成后更新一次时间戳，
 * 块边界用位与判断（512 为 2 的幂），减少热路径开销。
 *
 * @param data 数据首地址
 * @param len  数据长度
 * @return uint32_t 实际写入字节数（缓冲空间不足时小于 len）
 */
static uint32_t jtag_write_block(const uint8_t *data, uint32_t len)
{
    uint32_t written = 0U;

    while (written < len && jtag_res_has_space()) {
        /* 每个 512 字节 FTDI 数据块以两字节调制解调器状态开头 */
        if ((s_res_len & (FTDI_MPSSE_EP_MPS - 1U)) == 0U) {
            s_res_buf[s_res_len++] = 0x02U;
            s_res_buf[s_res_len++] = 0x60U;
        }
        uint32_t block_pos = s_res_len & (FTDI_MPSSE_EP_MPS - 1U);
        uint32_t chunk = FTDI_MPSSE_EP_MPS - block_pos;
        uint32_t buf_remain = (uint32_t)(FTDI_RESP_BUF_SIZE - s_res_len);
        if (chunk > buf_remain) {
            chunk = buf_remain;
        }
        if (chunk > (len - written)) {
            chunk = len - written;
        }
        memcpy(&s_res_buf[s_res_len], data + written, chunk);
        s_res_len = (uint16_t)(s_res_len + chunk);
        written += chunk;
    }
    if (written != 0U) {
        s_last_write_us = esp_timer_get_time();
    }
    return written;
}

/**
 * @brief 向响应缓冲写入一个字节
 *
 * @param data 字节
 * @return int 成功返回 0，缓冲满返回 -1
 */
static int jtag_write(uint8_t data)
{
    return (jtag_write_block(&data, 1U) == 1U) ? 0 : -1;
}

/**
 * @brief 将响应缓冲内容通过 send 回调发出（每次最多一个最大包）
 */
static void mpsse_flush_resp(void)
{
    uint32_t send_len;

    if (!s_send_cb || !s_tx_idle || s_res_len == 0) {
        return;
    }

    send_len = s_res_len - s_res_sended;
    if (send_len > FTDI_MPSSE_EP_MPS) {
        send_len = FTDI_MPSSE_EP_MPS;
    }
    if (send_len == 0U) {
        return;
    }

    /* 先记录本次发送起点：最后一包发出前会复位 s_res_len/s_res_sended */
    const uint8_t *packet = &s_res_buf[s_res_sended];
    s_tx_idle = false;
    s_res_sended += (uint16_t)send_len;
    if (s_res_sended >= s_res_len) {
        s_res_len = 0;
        s_res_sended = 0;
    }
    s_send_cb(packet, send_len);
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
static uint8_t IRAM_ATTR jtag_trans_msb_0(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0U;
    const bool loopback = (s_m_ctrl & CTRL_LOOPBACK) != 0U;

    do {
        uint8_t tdi = (wdata >> 7) & 0x01U;
        mpsse_pin_tdi(tdi);
        mpsse_delay_cond(delay);
        uint8_t rdo = loopback ? tdi : (uint8_t)mpsse_pin_tdo_read();
        rdata = (uint8_t)((rdata << 1) | rdo);
        mpsse_pin_tck(1);
        mpsse_delay_cond(delay);
        mpsse_pin_tck(0);
        wdata <<= 1;
    } while (--bcnt != 0U);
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
static uint8_t IRAM_ATTR jtag_trans_msb_1(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0U;
    const bool loopback = (s_m_ctrl & CTRL_LOOPBACK) != 0U;

    do {
        uint8_t tdi = (wdata >> 7) & 0x01U;
        mpsse_pin_tdi(tdi);
        mpsse_delay_cond(delay);
        mpsse_pin_tck(0);
        mpsse_delay_cond(delay);
        uint8_t rdo = loopback ? tdi : (uint8_t)mpsse_pin_tdo_read();
        rdata = (uint8_t)((rdata << 1) | rdo);
        mpsse_pin_tck(1);
        wdata <<= 1;
    } while (--bcnt != 0U);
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
static uint8_t IRAM_ATTR jtag_trans_lsb_0(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0U;
    const bool loopback = (s_m_ctrl & CTRL_LOOPBACK) != 0U;

    do {
        uint8_t tdi = wdata & 0x01U;
        mpsse_pin_tdi(tdi);
        mpsse_delay_cond(delay);
        uint8_t rdo = loopback ? tdi : (uint8_t)mpsse_pin_tdo_read();
        rdata = (uint8_t)((rdata >> 1) | (rdo << 7));
        mpsse_pin_tck(1);
        mpsse_delay_cond(delay);
        mpsse_pin_tck(0);
        wdata >>= 1;
    } while (--bcnt != 0U);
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
static uint8_t IRAM_ATTR jtag_trans_lsb_1(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0U;
    const bool loopback = (s_m_ctrl & CTRL_LOOPBACK) != 0U;

    do {
        uint8_t tdi = wdata & 0x01U;
        mpsse_pin_tdi(tdi);
        mpsse_delay_cond(delay);
        mpsse_pin_tck(0);
        mpsse_delay_cond(delay);
        uint8_t rdo = loopback ? tdi : (uint8_t)mpsse_pin_tdo_read();
        rdata = (uint8_t)((rdata >> 1) | (rdo << 7));
        mpsse_pin_tck(1);
        wdata >>= 1;
    } while (--bcnt != 0U);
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
static uint8_t IRAM_ATTR jtag_trans_tms_0(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0U;
    const bool loopback = (s_m_ctrl & CTRL_LOOPBACK) != 0U;

    do {
        uint8_t tms = wdata & 0x01U;
        mpsse_pin_tms(tms);
        mpsse_delay_cond(delay);
        uint8_t rdo = loopback ? tms : (uint8_t)mpsse_pin_tdo_read();
        rdata = (uint8_t)((rdata >> 1) | (rdo << 7));
        mpsse_pin_tck(1);
        mpsse_delay_cond(delay);
        mpsse_pin_tck(0);
        wdata >>= 1;
    } while (--bcnt != 0U);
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
static uint8_t IRAM_ATTR jtag_trans_tms_1(uint8_t wdata, uint8_t bcnt, uint32_t delay)
{
    uint8_t rdata = 0U;
    const bool loopback = (s_m_ctrl & CTRL_LOOPBACK) != 0U;

    do {
        uint8_t tms = wdata & 0x01U;
        mpsse_pin_tms(tms);
        mpsse_delay_cond(delay);
        mpsse_pin_tck(0);
        mpsse_delay_cond(delay);
        uint8_t rdo = loopback ? tms : (uint8_t)mpsse_pin_tdo_read();
        rdata = (uint8_t)((rdata >> 1) | (rdo << 7));
        mpsse_pin_tck(1);
        wdata >>= 1;
    } while (--bcnt != 0U);
    return rdata;
}

/* ================ MPSSE 状态机解析器（移植自 FT-LINK） ================ */

/**
 * @brief 复位 MPSSE 状态机与响应缓冲
 */
static void mpsse_engine_reset(void)
{
    s_m_state = MPSSE_IDLE;
    s_m_ctrl = CTRL_DIV5;
    s_m_div = 0;
    s_m_len = 0U;
    s_tck_out_remaining = 0U;
    s_res_len = 0;
    s_res_sended = 0;
    s_jtag_delay_value = mpsse_delay_calc(s_m_div, (s_m_ctrl & CTRL_DIV5) != 0U);
    mpsse_pins_setup();
}

/**
 * @brief MPSSE 命令解析执行状态机
 *
 * 从接收环形缓冲按状态机逐字节解析命令并执行；缓冲数据不足时保持状态，
 * 等待下次调用继续。
 */
static void jtag_execute(void)
{
    uint8_t byte;

    while (true) {
        switch (s_m_state) {
            case MPSSE_IDLE:
                if (!mpsse_rx_pop(&byte)) {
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
                            mpsse_flush_resp();
                            break;
                        case 0x88: /* 等待 GPIOL1 高（不支持，忽略） */
                        case 0x89: /* 等待 GPIOL1 低（不支持，忽略） */
                            break;
                        case 0x8A: /* 关闭 DIV5（基频 60MHz） */
                            s_m_ctrl &= (uint8_t)~CTRL_DIV5;
                            s_jtag_delay_value = mpsse_delay_calc(s_m_div, false);
                            break;
                        case 0x8B: /* 打开 DIV5（基频 12MHz） */
                            s_m_ctrl |= CTRL_DIV5;
                            s_jtag_delay_value = mpsse_delay_calc(s_m_div, true);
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
                if (!mpsse_rx_pop(&byte)) {
                    return;
                }
                s_m_buf[0] = byte;
                s_m_buf[1] = 0;
                if (s_m_cmd == 0x8EU || s_m_cmd == 0x8FU) {
                    uint32_t count = (uint32_t)s_m_buf[0] + 1U;
                    s_tck_out_remaining = (s_m_cmd == 0x8EU) ? count : (count * 8U);
                    s_m_state = MPSSE_TCK_OUT;
                } else {
                    s_m_state = MPSSE_RCV1;
                }
                break;

            case MPSSE_RCV1:
                if (!mpsse_rx_pop(&byte)) {
                    return;
                }
                s_m_buf[1] = byte;
                if (s_m_cmd == 0x86U) {
                    s_m_div = (uint16_t)(s_m_buf[0] | ((uint16_t)s_m_buf[1] << 8));
                    s_jtag_delay_value = mpsse_delay_calc(s_m_div, (s_m_ctrl & CTRL_DIV5) != 0U);
                    s_m_state = MPSSE_IDLE;
                } else {
                    /* 0x80/0x82 写 GPIO：本设计无用户 GPIO，忽略 */
                    s_m_state = MPSSE_IDLE;
                }
                break;

            case MPSSE_RCV_LENGTH_L:
                if (!mpsse_rx_pop(&byte)) {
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
                if (!mpsse_rx_pop(&byte)) {
                    return;
                }
                s_m_len |= ((uint32_t)byte << 8);
                if (s_m_cmd & CF_WTMS) {
                    s_m_state = MPSSE_TMS_OUT;
                } else {
                    s_m_state = MPSSE_TRANSMIT;
                }
                break;

            case MPSSE_TRANSMIT: {
                if (s_m_cmd & CF_BIT) {
                    /* 位模式：单次移位 bcnt 位（bcnt = 长度字节 + 1） */
                    if ((s_m_cmd & CF_RTDO) && !jtag_res_has_space()) {
                        return; /* 响应缓冲满，等待发送腾空后继续 */
                    }
                    uint8_t bcnt = (uint8_t)(s_m_len + 1U);
                    uint8_t wdata = 0xFFU;
                    if ((s_m_cmd & CF_WTDI) && !mpsse_rx_pop(&wdata)) {
                        return;
                    }
                    uint8_t rdata = s_jtag_trans_func(wdata, bcnt, s_jtag_delay_value);
                    if (s_m_cmd & CF_RTDO) {
                        (void)jtag_write(rdata);
                    }
                    s_m_len = 0U;
                    s_m_state = MPSSE_IDLE;
                    break;
                }

                /* 字节模式：s_m_len = 剩余字节数 - 1（支持 1..65536 字节） */
                uint32_t todo = s_m_len + 1U;
                uint32_t count = todo;
                if (count > MPSSE_EXEC_BUDGET_BYTES) {
                    count = MPSSE_EXEC_BUDGET_BYTES;
                }
                if (s_m_cmd & CF_RTDO) {
                    uint32_t cap = jtag_res_data_capacity();
                    if (cap == 0U) {
                        return; /* 响应缓冲已满，分片暂停 */
                    }
                    if (count > cap) {
                        count = cap;
                    }
                }
                if (s_m_cmd & CF_WTDI) {
                    uint32_t avail = mpsse_rx_used();
                    if (avail == 0U) {
                        return; /* 等待主机后续 OUT 数据 */
                    }
                    if (count > avail) {
                        count = avail;
                    }
                }

                uint8_t outbuf[MPSSE_EXEC_BUDGET_BYTES];
                uint32_t done = 0U;
                while (done < count) {
                    const uint8_t *src = NULL;
                    uint32_t chunk = count - done;
                    if (s_m_cmd & CF_WTDI) {
                        uint32_t lin = 0U;
                        src = mpsse_rx_linear_read(&lin);
                        if (lin == 0U) {
                            break;
                        }
                        if (chunk > lin) {
                            chunk = lin;
                        }
                    }
                    for (uint32_t k = 0; k < chunk; k++) {
                        uint8_t wdata = (src != NULL) ? src[k] : 0xFFU;
                        uint8_t rdata = s_jtag_trans_func(wdata, 8U, s_jtag_delay_value);
                        if (s_m_cmd & CF_RTDO) {
                            outbuf[done + k] = rdata;
                        }
                    }
                    if (src != NULL) {
                        mpsse_rx_drop(chunk);
                    }
                    done += chunk;
                }
                if (done == 0U) {
                    return;
                }
                if (s_m_cmd & CF_RTDO) {
                    (void)jtag_write_block(outbuf, done);
                }
                if (done >= todo) {
                    s_m_len = 0U;
                    s_m_state = MPSSE_IDLE;
                } else {
                    s_m_len = todo - done - 1U;
                    return; /* 分片让出，主循环可刷新响应并保持其他接口响应 */
                }
                break;
            }

            case MPSSE_TMS_OUT: {
                /* 位模式：长度字节 + TMS 位序列字节 */
                if ((s_m_cmd & CF_RTDO) && !jtag_res_has_space()) {
                    return; /* 响应缓冲满，等待发送腾空后继续 */
                }
                uint8_t bcnt = (uint8_t)(s_m_len + 1U);
                if (!mpsse_rx_pop(&byte)) {
                    return;
                }
                mpsse_pin_tdi((byte & 0x80U) ? 1 : 0); /* bit7 表示 TMS 期间 TDI 电平 */
                uint8_t rdata = s_jtag_trans_func(byte, bcnt, s_jtag_delay_value);
                if (s_m_cmd & CF_RTDO) {
                    (void)jtag_write(rdata);
                }
                s_m_state = MPSSE_IDLE;
                break;
            }

            case MPSSE_TCK_OUT: {
                /* 0x8E/0x8F 时钟脉冲：按预算分片输出，剩余数量保存在
                 * s_tck_out_remaining，下次进入本状态继续 */
                uint32_t batch = (s_tck_out_remaining > MPSSE_EXEC_BUDGET_CLKS)
                                 ? MPSSE_EXEC_BUDGET_CLKS : s_tck_out_remaining;
                for (uint32_t i = 0; i < batch; i++) {
                    mpsse_pin_tck(0);
                    mpsse_delay_cond(s_jtag_delay_value);
                    mpsse_pin_tck(1);
                    mpsse_delay_cond(s_jtag_delay_value);
                }
                s_tck_out_remaining -= batch;
                if (s_tck_out_remaining != 0U) {
                    return; /* 分片让出 */
                }
                mpsse_pin_tck(0);
                s_m_state = MPSSE_IDLE;
                break;
            }

            default:
                s_m_state = MPSSE_IDLE;
                break;
        }
    }
}

/* ================ 公共 API ================ */

void ftdi_mpsse_init(ftdi_mpsse_send_fn_t send_cb)
{
    s_send_cb = send_cb;
    chry_ringbuffer_init(&s_rx_ring, s_rx_ring_pool, sizeof(s_rx_ring_pool));
    mpsse_engine_reset();
}

void ftdi_mpsse_out_write(const uint8_t *data_ptr, uint32_t data_len)
{
    /* cherryrb 的写接口未声明 const，这里显式去除，函数本身不修改数据 */
    (void)chry_ringbuffer_write(&s_rx_ring, (void *)data_ptr, data_len);
}

uint32_t ftdi_mpsse_out_free_get(void)
{
    return (uint32_t)chry_ringbuffer_get_free(&s_rx_ring);
}

void ftdi_mpsse_out_reset(void)
{
    chry_ringbuffer_reset(&s_rx_ring);
}

void ftdi_mpsse_handle(void)
{
    /* 除接收缓冲有命令外，分片执行中的传输/时钟命令在环形缓冲已读空时
     * 仍需继续推进，否则会永久停在中间状态；响应缓冲满时暂缓等待发送腾空 */
    bool pending = (mpsse_rx_used() != 0U) ||
                   (s_m_state == MPSSE_TRANSMIT) ||
                   (s_m_state == MPSSE_TMS_OUT) ||
                   (s_m_state == MPSSE_TCK_OUT);
    if (pending && jtag_res_data_capacity() != 0U) {
        jtag_execute();
    }

    /* 缓冲中待发送数据达到一个最大包则刷新 */
    if (s_res_len > 0 && s_tx_idle &&
        (s_res_len - s_res_sended) >= FTDI_MPSSE_EP_MPS) {
        mpsse_flush_resp();
    }

    /* 延迟定时器到期且缓冲有数据则刷新回传 */
    if (s_res_len > 0 && s_tx_idle) {
        int64_t now = esp_timer_get_time();
        if ((now - s_last_write_us) > (int64_t)s_latency_timer * 1000LL) {
            mpsse_flush_resp();
        }
    }
}

void ftdi_mpsse_tx_done(void)
{
    s_tx_idle = true;
    /* 缓冲中仍有剩余数据则继续发送 */
    mpsse_flush_resp();
}

void ftdi_mpsse_reset(void)
{
    s_tx_idle = true;
    chry_ringbuffer_reset(&s_rx_ring);
    mpsse_engine_reset();
}

void ftdi_mpsse_status_prime(void)
{
    if (s_res_len == 0U) {
        s_res_buf[s_res_len++] = 0x02;
        s_res_buf[s_res_len++] = 0x60;
    }
    mpsse_flush_resp();
}

void ftdi_mpsse_set_bitmode(uint8_t mode)
{
    if (mode == 0x00U) {
        mpsse_engine_reset(); /* 复位到普通 IO 模式 */
    } else if (mode == 0x02U || mode == 0x06U || mode == 0x0AU ||
               mode == 0x0EU) {
        s_m_state = MPSSE_IDLE; /* 进入 MPSSE 模式 */
    }
}

uint8_t ftdi_mpsse_latency_get(void)
{
    return s_latency_timer;
}

void ftdi_mpsse_latency_set(uint8_t timer_ms)
{
    s_latency_timer = timer_ms;
}

uint8_t ftdi_mpsse_pins_state_get(void)
{
    return mpsse_pins_state();
}

uint16_t ftdi_mpsse_eeprom_read(uint8_t word_index)
{
    return (word_index < 64U) ? s_ftdi_eeprom[word_index] : 0U;
}
