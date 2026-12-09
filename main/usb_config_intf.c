/**
 * @file usb_config_intf.c
 * @brief 配置接口实现（WinUSB vendor bulk）
 *
 * 处理上位机配置工具的命令帧：模式切换、目标电压设定/测量、目标复位、
 * 无线模式开关、目标 MAC 设置等。帧格式见 usb_config_intf.h。
 *
 * 作用范围只在无线模式下才区分：有线模式下所有命令只对本机生效；无线模式下，
 * 需要探针执行的命令封装成 CTRL_REQ 转发给探针，收到 CTRL_RESP 后再回 USB 响应。
 */
#include "usb_config_intf.h"

#include <string.h>

#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "hardware_configuration.h"
#include "modes.h"
#include "usbd_core.h"

#include "wireless_link.h"
#include "wireless_proto.h"

/** @brief 配置帧最大长度（协议帧固定不超过 64 字节） */
#define CFG_FRAME_MAX 64
/** @brief 等待探针控制应答的超时时间，单位微秒 */
#define CFG_CTRL_TIMEOUT_US 500000LL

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

/** @brief 命令已交给探针执行，正在等待 CTRL_RESP */
static bool s_cfg_ctrl_pending;
/** @brief CTRL_REQ 是否已成功交给链路层 */
static bool s_cfg_ctrl_sent;
/** @brief 转发给探针的命令码 */
static uint8_t s_cfg_ctrl_cmd;
/** @brief 转发开始时间，单位微秒 */
static int64_t s_cfg_ctrl_start_us;
/** @brief 探针返回的控制应答帧 */
static uint8_t s_cfg_ctrl_resp[CFG_FRAME_MAX];
/** @brief 控制应答帧长度 */
static uint16_t s_cfg_ctrl_resp_len;
/** @brief 是否已收到控制应答 */
static bool s_cfg_ctrl_resp_ready;

/**
 * @brief 填充响应帧头
 *
 * @param resp 响应帧缓冲
 * @param status 状态码
 * @param len 负载长度
 * @return uint32_t 响应帧总长度（2 + len）
 */
static inline uint32_t resp_fill(uint8_t *resp, uint8_t status, uint8_t len)
{
    resp[0] = status;
    resp[1] = len;
    return (uint32_t)len + 2U;
}

/**
 * @brief 判断命令在无线模式下是否需要探针执行
 *
 * @param cmd 命令码
 * @return true 需要探针执行；false 仅桥接器执行
 */
static bool cfg_cmd_needs_probe(uint8_t cmd)
{
    return (cmd == CFG_CMD_SET_MODE) || (cmd == CFG_CMD_GET_MODE) ||
           (cmd == CFG_CMD_SET_VOLTAGE) || (cmd == CFG_CMD_GET_VOLTAGE) ||
           (cmd == CFG_CMD_TARGET_RESET);
}

/**
 * @brief 在本机执行一条由探针执行的命令（0x02 ~ 0x06）并生成响应帧
 *
 * 有线模式下的全部设备、无线模式下的探针都通过本函数执行。
 *
 * @param cmd 命令码
 * @param payload_ptr 命令负载首地址（请求帧第 3 个字节起）
 * @param payload_len 命令负载长度
 * @param resp 响应帧缓冲
 * @return uint32_t 响应帧总长度
 */
static uint32_t config_cmd_probe_local(uint8_t cmd, const uint8_t *payload_ptr,
                                      uint32_t payload_len, uint8_t *resp)
{
    uint32_t resp_len;

    switch (cmd) {
        case CFG_CMD_SET_MODE: {
            if ((payload_len < 1U) || !mode_valid(payload_ptr[0])) {
                resp_len = resp_fill(resp, CFG_STATUS_ERR, 0);
                break;
            }
            mode_save(payload_ptr[0]);
            resp_len = resp_fill(resp, CFG_STATUS_OK, 0);
            break;
        }

        case CFG_CMD_GET_MODE: {
            resp_len = resp_fill(resp, CFG_STATUS_OK, 1);
            resp[2] = mode_current_get();
            break;
        }

        case CFG_CMD_SET_VOLTAGE: {
            uint16_t mv;

            if (payload_len < 2U) {
                resp_len = resp_fill(resp, CFG_STATUS_ERR, 0);
                break;
            }
            mv = (uint16_t)(payload_ptr[0] | (payload_ptr[1] << 8));
            hw_target_voltage_set(mv);
            resp_len = resp_fill(resp, CFG_STATUS_OK, 0);
            break;
        }

        case CFG_CMD_GET_VOLTAGE: {
            uint16_t set_mv = hw_target_voltage_get();
            uint16_t meas_mv = hw_target_voltage_measure();

            resp_len = resp_fill(resp, CFG_STATUS_OK, 4);
            resp[2] = set_mv & 0xFFU;
            resp[3] = (set_mv >> 8) & 0xFFU;
            resp[4] = meas_mv & 0xFFU;
            resp[5] = (meas_mv >> 8) & 0xFFU;
            break;
        }

        case CFG_CMD_TARGET_RESET: {
            if (payload_len < 1U) {
                resp_len = resp_fill(resp, CFG_STATUS_ERR, 0);
                break;
            }
            hw_target_reset_set(payload_ptr[0]);
            resp_len = resp_fill(resp, CFG_STATUS_OK, 0);
            break;
        }

        default:
            resp_len = resp_fill(resp, CFG_STATUS_ERR, 0);
            break;
    }

    return resp_len;
}

/**
 * @brief 处理一条配置命令并构造响应（USB 请求路径）
 *
 * @param req 请求帧（CMD + LEN + PAYLOAD）
 * @param req_len 请求帧总长度
 * @return uint32_t 响应帧总长度；0 表示响应被推迟（等待探针应答或链路层空闲）
 */
static uint32_t config_cmd_process(const uint8_t *req, uint32_t req_len)
{
    uint8_t cmd;
    uint8_t len;
    uint32_t resp_len;

    if (req_len < 2U) {
        return resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
    }
    cmd = req[0];
    len = req[1];

    /* 无线模式下需要探针执行的命令：转发给探针，收到应答后再生成响应 */
    if (cfg_cmd_needs_probe(cmd) && wireless_link_is_enabled()) {
        if (!wireless_link_is_ready()) {
            return resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
        }
        s_cfg_ctrl_cmd = cmd;
        s_cfg_ctrl_start_us = esp_timer_get_time();
        s_cfg_ctrl_resp_ready = false;
        s_cfg_ctrl_sent = false;
        s_cfg_ctrl_pending = true;
        return 0U;
    }

    switch (cmd) {
        case CFG_CMD_GET_INFO: {
            /* 固件版本 4B + 当前模式 1B */
            resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_OK, 5);
            g_cfg_in_buf[2] = (PILE_FW_VERSION >> 24) & 0xFFU;
            g_cfg_in_buf[3] = (PILE_FW_VERSION >> 16) & 0xFFU;
            g_cfg_in_buf[4] = (PILE_FW_VERSION >> 8) & 0xFFU;
            g_cfg_in_buf[5] = PILE_FW_VERSION & 0xFFU;
            g_cfg_in_buf[6] = mode_current_get();
            break;
        }

        case CFG_CMD_SET_MODE: {
            resp_len = config_cmd_probe_local(cmd, &req[2], req_len - 2U, g_cfg_in_buf);
            if (resp_len >= 2U && g_cfg_in_buf[0] == CFG_STATUS_OK) {
                s_cfg_restart_pending = true; /* 延迟重启以切换 USB 描述符 */
            }
            break;
        }

        case CFG_CMD_GET_MODE:
        case CFG_CMD_SET_VOLTAGE:
        case CFG_CMD_GET_VOLTAGE:
        case CFG_CMD_TARGET_RESET: {
            resp_len = config_cmd_probe_local(cmd, &req[2], req_len - 2U, g_cfg_in_buf);
            break;
        }

        case CFG_CMD_SET_PEER_MAC: {
            if ((len < 6U) || (req_len < 8U)) {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
                break;
            }
            /* 只写入 NVS，不发起连接 */
            if (wireless_link_peer_mac_store(&req[2]) == ESP_OK) {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_OK, 0);
            } else {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
            }
            break;
        }

        case CFG_CMD_LINK_STATUS: {
            /* 链路状态 1B + RSSI 1B */
            resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_OK, 2);
            g_cfg_in_buf[2] = wireless_link_state_get();
            g_cfg_in_buf[3] = (uint8_t)wireless_link_rssi_get();
            break;
        }

        case CFG_CMD_SET_WIRELESS: {
            esp_err_t ret;

            if ((len < 1U) || (req_len < 3U)) {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
                break;
            }
            ret = wireless_link_set_enable(req[2] != 0U);
            if (ret == ESP_OK) {
                if (req[2] == 0U) {
                    /* 关闭无线模式：清空链路层残留状态 */
                    wireless_proto_init();
                }
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_OK, 0);
            } else {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
            }
            break;
        }

        case CFG_CMD_GET_LOCAL_MAC: {
            uint8_t mac_addr[6];

            if (esp_read_mac(mac_addr, ESP_MAC_WIFI_STA) == ESP_OK) {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_OK, 6);
                memcpy(&g_cfg_in_buf[2], mac_addr, sizeof(mac_addr));
            } else {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
            }
            break;
        }

        default:
            resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
            break;
    }

    return resp_len;
}

/**
 * @brief 根据探针返回的控制应答生成 USB 响应帧
 *
 * @return uint32_t 响应帧总长度
 */
static uint32_t config_ctrl_resp_build(void)
{
    uint32_t resp_len;

    if (!s_cfg_ctrl_resp_ready || (s_cfg_ctrl_resp_len < 2U) ||
        (s_cfg_ctrl_resp[0] != CFG_STATUS_OK)) {
        return resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
    }

    switch (s_cfg_ctrl_cmd) {
        case CFG_CMD_SET_MODE: {
            /* 探针保存成功后桥接器再保存，任何一方失败时双方都不改动 */
            resp_len = config_cmd_probe_local(CFG_CMD_SET_MODE, &g_cfg_req_buf[2],
                                               s_cfg_req_len - 2U, g_cfg_in_buf);
            if (resp_len >= 2U && g_cfg_in_buf[0] == CFG_STATUS_OK) {
                s_cfg_restart_pending = true;
            }
            break;
        }

        case CFG_CMD_GET_MODE: {
            /* 响应负载变为 2 字节：桥接器模式 + 探针模式 */
            resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_OK, 2);
            g_cfg_in_buf[2] = mode_current_get();
            g_cfg_in_buf[3] = s_cfg_ctrl_resp[2];
            break;
        }

        default:
            /* 电压、复位命令：探针的应答原样返回 */
            resp_len = s_cfg_ctrl_resp_len;
            memcpy(g_cfg_in_buf, s_cfg_ctrl_resp, resp_len);
            break;
    }

    return resp_len;
}

/**
 * @brief 推进"等待探针执行"的命令
 *
 * @return uint32_t 响应帧总长度；0 表示继续等待
 */
static uint32_t config_ctrl_poll(void)
{
    uint8_t tx_result;

    if (!s_cfg_ctrl_sent) {
        if (wireless_proto_is_idle() &&
            (wireless_proto_send(WIRELESS_FRAME_CTRL_REQ, g_cfg_req_buf, (uint16_t)s_cfg_req_len) == ESP_OK)) {
            s_cfg_ctrl_sent = true;
        }
        return 0U;
    }

    tx_result = wireless_proto_result_get();
    if (tx_result == WIRELESS_TX_OK) {
        return config_ctrl_resp_build();
    }
    if (tx_result == WIRELESS_TX_FAIL) {
        return resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
    }
    return 0U;
}

uint32_t usb_config_intf_wireless_exec(const uint8_t *req, uint32_t req_len,
                                       uint8_t *resp, uint32_t resp_size)
{
    (void)resp_size;
    if (req_len < 2U) {
        return resp_fill(resp, CFG_STATUS_ERR, 0);
    }
    return config_cmd_probe_local(req[0], &req[2], req_len - 2U, resp);
}

void usb_config_intf_wireless_ctrl_resp(const uint8_t *data_ptr, uint16_t data_len)
{
    if (!s_cfg_ctrl_pending || (data_len > sizeof(s_cfg_ctrl_resp))) {
        return;
    }
    memcpy(s_cfg_ctrl_resp, data_ptr, data_len);
    s_cfg_ctrl_resp_len = data_len;
    s_cfg_ctrl_resp_ready = true;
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

    /* 新命令：没有在等待探针的命令时才处理 */
    if (s_cfg_frame_ready && !s_cfg_ctrl_pending) {
        resp_len = config_cmd_process(g_cfg_req_buf, s_cfg_req_len);
        if (!s_cfg_ctrl_pending) {
            s_cfg_frame_ready = false;
            while (!s_cfg_tx_idle) {
                ;
            }
            s_cfg_tx_idle = false;
            usbd_ep_start_write(s_cfg_busid, CFG_IN_EP, g_cfg_in_buf, resp_len);
        }
    }

    /* 等待探针执行的命令 */
    if (s_cfg_ctrl_pending) {
        resp_len = config_ctrl_poll();
        if (resp_len == 0U) {
            /* 链路断开或探针无应答：超时后返回错误 */
            if ((esp_timer_get_time() - s_cfg_ctrl_start_us) >= CFG_CTRL_TIMEOUT_US) {
                resp_len = resp_fill(g_cfg_in_buf, CFG_STATUS_ERR, 0);
            }
        }
        if (resp_len != 0U) {
            s_cfg_ctrl_pending = false;
            s_cfg_frame_ready = false;
            while (!s_cfg_tx_idle) {
                ;
            }
            s_cfg_tx_idle = false;
            usbd_ep_start_write(s_cfg_busid, CFG_IN_EP, g_cfg_in_buf, resp_len);
        }
    }

    /* 等待探针应答期间不读取下一条命令（g_cfg_req_buf 仍在使用） */
    if (s_cfg_rx_idle && !s_cfg_ctrl_pending) {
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
    s_cfg_ctrl_pending = false;
}
