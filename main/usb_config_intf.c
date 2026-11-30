/**
 * @file usb_config_intf.c
 * @brief 配置接口实现（WinUSB vendor bulk）
 *
 * 处理上位机配置工具的命令帧：模式切换、目标电压设定/测量、目标复位。
 * 帧格式见 usb_config_intf.h。
 */
#include "usb_config_intf.h"

#include <string.h>

#include "esp_system.h"
#include "hardware_configuration.h"
#include "modes.h"
#include "usbd_core.h"

/** @brief 配置帧最大长度（协议帧固定不超过 64 字节） */
#define CFG_FRAME_MAX 64

/** @brief USB OUT 接收缓冲（DMA） */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_cfg_out_buf[CFG_FRAME_MAX];
/** @brief IN 发送缓冲 */
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX static uint8_t g_cfg_in_buf[CFG_FRAME_MAX];

/** @brief 是否有待处理的命令帧 */
static volatile bool s_cfg_frame_ready;
/** @brief OUT 端点是否挂起 */
static volatile bool s_cfg_rx_idle;
/** @brief IN 端点是否空闲 */
static volatile bool s_cfg_tx_idle = true;
/** @brief 是否需要重启（模式切换） */
static volatile bool s_cfg_restart_pending;
/** @brief USB 总线号 */
static uint8_t s_cfg_busid;
/** @brief 配置接口实例 */
static struct usbd_interface s_cfg_intf;
/** @brief 请求帧暂存缓冲 */
static uint8_t g_cfg_req_buf[CFG_FRAME_MAX];
/** @brief 请求帧实际长度 */
static uint32_t s_cfg_req_len;

/**
 * @brief 填充响应帧头
 *
 * @param status 状态码
 * @param len 负载长度
 * @return uint32_t 响应帧总长度（2 + len）
 */
static inline uint32_t resp_fill_header(uint8_t status, uint8_t len)
{
    g_cfg_in_buf[0] = status;
    g_cfg_in_buf[1] = len;
    return (uint32_t)len + 2U;
}

/**
 * @brief 处理一条配置命令并构造响应
 *
 * @param req 请求帧（CMD + LEN + PAYLOAD）
 * @param req_len 请求帧总长度
 * @return uint32_t 响应帧总长度
 */
static uint32_t config_cmd_process(const uint8_t *req, uint32_t req_len)
{
    uint8_t cmd;
    uint8_t len;
    uint32_t resp_len;

    if (req_len < 2U) {
        return resp_fill_header(CFG_STATUS_ERR, 0);
    }
    cmd = req[0];
    len = req[1];

    switch (cmd) {
        case CFG_CMD_GET_INFO: {
            /* 固件版本 4B + 当前模式 1B */
            resp_len = resp_fill_header(CFG_STATUS_OK, 5);
            g_cfg_in_buf[2] = (PILE_FW_VERSION >> 24) & 0xFFU;
            g_cfg_in_buf[3] = (PILE_FW_VERSION >> 16) & 0xFFU;
            g_cfg_in_buf[4] = (PILE_FW_VERSION >> 8) & 0xFFU;
            g_cfg_in_buf[5] = PILE_FW_VERSION & 0xFFU;
            g_cfg_in_buf[6] = mode_current_get();
            break;
        }

        case CFG_CMD_SET_MODE: {
            if (len < 1U || req_len < 3U) {
                resp_len = resp_fill_header(CFG_STATUS_ERR, 0);
                break;
            }
            if (!mode_valid(req[2])) {
                resp_len = resp_fill_header(CFG_STATUS_ERR, 0);
                break;
            }
            mode_save(req[2]);
            resp_len = resp_fill_header(CFG_STATUS_OK, 0);
            s_cfg_restart_pending = true; /* 延迟重启以切换 USB 描述符 */
            break;
        }

        case CFG_CMD_GET_MODE: {
            resp_len = resp_fill_header(CFG_STATUS_OK, 1);
            g_cfg_in_buf[2] = mode_current_get();
            break;
        }

        case CFG_CMD_SET_VOLTAGE: {
            if (len < 2U || req_len < 4U) {
                resp_len = resp_fill_header(CFG_STATUS_ERR, 0);
                break;
            }
            uint16_t mv = (uint16_t)(req[2] | (req[3] << 8));
            hw_target_voltage_set(mv);
            resp_len = resp_fill_header(CFG_STATUS_OK, 0);
            break;
        }

        case CFG_CMD_GET_VOLTAGE: {
            uint16_t set_mv = hw_target_voltage_get();
            uint16_t meas_mv = hw_target_voltage_measure();
            resp_len = resp_fill_header(CFG_STATUS_OK, 4);
            g_cfg_in_buf[2] = set_mv & 0xFFU;
            g_cfg_in_buf[3] = (set_mv >> 8) & 0xFFU;
            g_cfg_in_buf[4] = meas_mv & 0xFFU;
            g_cfg_in_buf[5] = (meas_mv >> 8) & 0xFFU;
            break;
        }

        case CFG_CMD_TARGET_RESET: {
            if (len < 1U || req_len < 3U) {
                resp_len = resp_fill_header(CFG_STATUS_ERR, 0);
                break;
            }
            hw_target_reset_set(req[2]);
            resp_len = resp_fill_header(CFG_STATUS_OK, 0);
            break;
        }

        default:
            resp_len = resp_fill_header(CFG_STATUS_ERR, 0);
            break;
    }

    return resp_len;
}

/**
 * @brief 配置接口 OUT 端点数据到达回调
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 本次接收字节数
 */
static void cfg_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    (void)busid;
    if (nbytes > CFG_FRAME_MAX) {
        nbytes = CFG_FRAME_MAX;
    }
    memcpy(g_cfg_req_buf, g_cfg_out_buf, nbytes);
    s_cfg_req_len = nbytes;
    s_cfg_frame_ready = true;
    s_cfg_rx_idle = true;
}

/**
 * @brief 配置接口 IN 端点发送完成回调
 *
 * @param busid USB 总线号
 * @param ep 端点地址
 * @param nbytes 已发送字节数
 */
static void cfg_in_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
    s_cfg_tx_idle = true;
}

/** @brief 配置接口端点注册表 */
static struct usbd_endpoint cfg_out_ep = {
    .ep_addr = CFG_OUT_EP,
    .ep_cb = cfg_out_callback,
};

static struct usbd_endpoint cfg_in_ep = {
    .ep_addr = CFG_IN_EP,
    .ep_cb = cfg_in_callback,
};

struct usbd_interface *usb_config_intf_init(uint8_t busid)
{
    s_cfg_busid = busid;
    s_cfg_intf.class_interface_handler = NULL;
    s_cfg_intf.vendor_handler = NULL;
    usbd_add_interface(busid, &s_cfg_intf);
    usbd_add_endpoint(busid, &cfg_out_ep);
    usbd_add_endpoint(busid, &cfg_in_ep);
    return &s_cfg_intf;
}

void usb_config_intf_start_read(uint8_t busid)
{
    s_cfg_frame_ready = false;
    s_cfg_rx_idle = false;
    s_cfg_tx_idle = true;
    usbd_ep_start_read(busid, CFG_OUT_EP, g_cfg_out_buf, CFG_FRAME_MAX);
}

void usb_config_intf_handle(void)
{
    uint32_t resp_len;

    if (s_cfg_frame_ready) {
        s_cfg_frame_ready = false;
        resp_len = config_cmd_process(g_cfg_req_buf, s_cfg_req_len);

        while (!s_cfg_tx_idle) {
            ;
        }
        s_cfg_tx_idle = false;
        usbd_ep_start_write(s_cfg_busid, CFG_IN_EP, g_cfg_in_buf, resp_len);
    }

    if (s_cfg_rx_idle) {
        s_cfg_rx_idle = false;
        usbd_ep_start_read(s_cfg_busid, CFG_OUT_EP, g_cfg_out_buf, CFG_FRAME_MAX);
    }

    if (s_cfg_restart_pending) {
        s_cfg_restart_pending = false;
        esp_restart();
    }
}

void usb_config_intf_reset(void)
{
    s_cfg_frame_ready = false;
    s_cfg_tx_idle = true;
    s_cfg_rx_idle = false;
}
