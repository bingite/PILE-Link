/**
 * @file modes.c
 * @brief 工作模式管理实现（描述符注册 / USB 事件分发 / NVS 模式存取）
 *
 * 两种模式共用 CDC-ACM 与配置接口，接口 0 分别为 CMSIS-DAP v2 与
 * FT2232H 通道 A。FT2232H 模式额外提供通道 B，使 FTDI 驱动按双通道
 * 设备枚举；CDC 与配置接口相应后移，MSOS 2.0 仅绑定配置接口。
 */
#include "modes.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "usbd_core.h"
#include "usbd_cdc_acm.h"

#include "dap_engine.h"
#include "usb_config.h"
#include "usb_dap.h"
#include "usb_cdc.h"
#include "usb_config_intf.h"
#include "usb_ftdi.h"
#include "wireless_link.h"
#include "wireless_proto.h"

static const char *TAG = "modes";

/** @brief 上电后等待 USB 枚举结果的时间，单位微秒；超时未枚举则作为探针运行 */
#define ROLE_DECIDE_WAIT_US 2000000LL

/** @brief 当前工作模式 */
static uint8_t s_mode = PILE_MODE_DAPLINK;
/** @brief USB 总线号（mode_init 时记录） */
static uint8_t s_busid = 0;
/** @brief CDC 控制接口实例 */
static struct usbd_interface s_cdc_ctrl_intf;
/** @brief CDC 数据接口实例 */
static struct usbd_interface s_cdc_data_intf;

/* ============================= USB 描述符 ============================= */

/** @brief 模式 1 VID（CherryUSB 生态常用厂商号） */
#define USBD_VID_DAPLINK 0x34B5U
/** @brief 模式 1 PID */
#define USBD_PID_DAPLINK 0x1006U
/** @brief 模式 2 VID（FTDI） */
#define USBD_VID_FT2232 0x0403U
/** @brief 模式 2 PID（FT2232 双通道） */
#define USBD_PID_FT2232 0x6010U
/** @brief 设备最大电流（mA） */
#define USBD_MAX_POWER 500U
/** @brief MSOS 2.0 vendor 请求码（EP0） */
#define WINUSB_VENDOR_CODE 0x07U
/** @brief 字符串索引：CMSIS-DAP 接口名（模式 1 接口 0 引用） */
#define STR_IDX_CMSIS_DAP 4U
/** @brief 字符串索引：FTDI 接口名 "Dual RS232-HS"（模式 2 接口 0/1 引用） */
#define STR_IDX_DUAL_RS232_HS 4U

/** @brief DAP-LINK 模式接口总数 */
#define INTF_NUM_DAPLINK 4U
/** @brief FT2232H 模式接口总数（双 FTDI 通道 + CDC + 配置接口） */
#define INTF_NUM_FT2232H 5U
/** @brief DAP-LINK 配置描述符总长 */
#define USB_CONFIG_SIZE_DAPLINK (9 + 23 + CDC_ACM_DESCRIPTOR_LEN + 23)
/** @brief FT2232H 配置描述符总长（增加通道 B 的接口与两个端点描述符） */
#define USB_CONFIG_SIZE_FT2232H (9 + 23 + 23 + CDC_ACM_DESCRIPTOR_LEN + 23)

/** @brief 模式 1 设备描述符（IAD 复合设备：0xEF/0x02/0x01） */
static const uint8_t s_device_desc_daplink[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_1, 0xEF, 0x02, 0x01, USBD_VID_DAPLINK, USBD_PID_DAPLINK, 0x0100, 0x01)
};

/** @brief 模式 2 设备描述符（FT2232H 硬件版本 0x0700，IAD 复合设备） */
static const uint8_t s_device_desc_ft2232[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_1, 0xEF, 0x02, 0x01, USBD_VID_FT2232, USBD_PID_FT2232, 0x0700, 0x01)
};

/** @brief 设备限定描述符（高速模式供主机请求） */
static const uint8_t s_device_qualifier_desc[] = {
    0x0a,                                   /* bLength */
    USB_DESCRIPTOR_TYPE_DEVICE_QUALIFIER,   /* bDescriptorType */
    0x10, 0x02,                             /* bcdUSB: 2.10 */
    0xEF,                                   /* bDeviceClass */
    0x02,                                   /* bDeviceSubClass */
    0x01,                                   /* bDeviceProtocol */
    0x40,                                   /* bMaxPacketSize0 */
    0x01,                                   /* bNumConfigurations */
    0x00,                                   /* bReserved */
};

/** @brief 模式 1 配置描述符（接口 0 = CMSIS-DAP v2 vendor bulk） */
static const uint8_t s_config_desc_daplink[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE_DAPLINK, INTF_NUM_DAPLINK, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    /* 接口 0：CMSIS-DAP v2（class 0xFF / subclass 0x00 / protocol 0x02） */
    USB_INTERFACE_DESCRIPTOR_INIT(0x00, 0x00, 0x02, 0xFF, 0x00, 0x02, STR_IDX_CMSIS_DAP),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_OUT_EP, USB_ENDPOINT_TYPE_BULK, DAP_PACKET_SIZE, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_IN_EP, USB_ENDPOINT_TYPE_BULK, DAP_PACKET_SIZE, 0x00),
    /* 接口 1/2：CDC-ACM（IAD + 控制接口 + 数据接口） */
    CDC_ACM_DESCRIPTOR_INIT(0x01, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, CDC_EP_MPS, 0x00),
    /* 接口 3：配置接口（WinUSB vendor bulk） */
    USB_INTERFACE_DESCRIPTOR_INIT(0x03, 0x00, 0x02, 0xFF, 0x00, 0x00, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(CFG_OUT_EP, USB_ENDPOINT_TYPE_BULK, CFG_EP_MPS, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(CFG_IN_EP, USB_ENDPOINT_TYPE_BULK, CFG_EP_MPS, 0x00),
};

/** @brief 模式 2 配置描述符（接口 0/1 = FT2232H 通道 A/B） */
static const uint8_t s_config_desc_ft2232[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE_FT2232H, INTF_NUM_FT2232H, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    /* 接口 0：FT2232H 通道 A（MPSSE JTAG），iInterface 指向 "Dual RS232-HS"；
       bulk 端点 bInterval=0x01：高速下每微帧最多 1 次 NAK（约 125us），与真品一致 */
    USB_INTERFACE_DESCRIPTOR_INIT(0x00, 0x00, 0x02, 0xFF, 0xFF, 0xFF, STR_IDX_DUAL_RS232_HS),
    USB_ENDPOINT_DESCRIPTOR_INIT(FTDI_IN_EP, USB_ENDPOINT_TYPE_BULK, DAP_PACKET_SIZE, 0x01),
    USB_ENDPOINT_DESCRIPTOR_INIT(FTDI_OUT_EP, USB_ENDPOINT_TYPE_BULK, DAP_PACKET_SIZE, 0x01),
    /* 接口 1：FT2232H 通道 B（仅供 FTDI 驱动枚举，不实现 JTAG） */
    USB_INTERFACE_DESCRIPTOR_INIT(0x01, 0x00, 0x02, 0xFF, 0xFF, 0xFF, STR_IDX_DUAL_RS232_HS),
    USB_ENDPOINT_DESCRIPTOR_INIT(FTDI_B_IN_EP, USB_ENDPOINT_TYPE_BULK, DAP_PACKET_SIZE, 0x01),
    USB_ENDPOINT_DESCRIPTOR_INIT(FTDI_B_OUT_EP, USB_ENDPOINT_TYPE_BULK, DAP_PACKET_SIZE, 0x01),
    /* 接口 2/3：CDC-ACM（IAD + 控制接口 + 数据接口） */
    CDC_ACM_DESCRIPTOR_INIT(0x02, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, CDC_EP_MPS, 0x00),
    /* 接口 4：配置接口（WinUSB vendor bulk） */
    USB_INTERFACE_DESCRIPTOR_INIT(0x04, 0x00, 0x02, 0xFF, 0x00, 0x00, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(CFG_OUT_EP, USB_ENDPOINT_TYPE_BULK, CFG_EP_MPS, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(CFG_IN_EP, USB_ENDPOINT_TYPE_BULK, CFG_EP_MPS, 0x00),
};

/* MSOS 2.0 兼容 ID 描述符集：模式 1 覆盖接口 0（DAP）与接口 3（配置） */
static const uint8_t s_msosv2_daplink[] = {
    USB_MSOSV2_COMP_ID_SET_HEADER_DESCRIPTOR_INIT(10 + 2 * USB_MSOSV2_COMP_ID_FUNCTION_WINUSB_MULTI_DESCRIPTOR_LEN),
    USB_MSOSV2_COMP_ID_FUNCTION_WINUSB_MULTI_DESCRIPTOR_INIT(0x00),
    USB_MSOSV2_COMP_ID_FUNCTION_WINUSB_MULTI_DESCRIPTOR_INIT(0x03),
};

/* MSOS 2.0 兼容 ID 描述符集：模式 2 仅覆盖接口 4（配置） */
static const uint8_t s_msosv2_ft2232[] = {
    USB_MSOSV2_COMP_ID_SET_HEADER_DESCRIPTOR_INIT(10 + USB_MSOSV2_COMP_ID_FUNCTION_WINUSB_MULTI_DESCRIPTOR_LEN),
    USB_MSOSV2_COMP_ID_FUNCTION_WINUSB_MULTI_DESCRIPTOR_INIT(0x04),
};

/** @brief 模式 1 BOS 描述符（携带 WinUSB 平台能力，指向 MSOS 2.0 集） */
static const uint8_t s_bos_desc_daplink[] = {
    USB_BOS_HEADER_DESCRIPTOR_INIT(5 + USB_BOS_CAP_PLATFORM_WINUSB_DESCRIPTOR_LEN, 1),
    USB_BOS_CAP_PLATFORM_WINUSB_DESCRIPTOR_INIT(WINUSB_VENDOR_CODE, sizeof(s_msosv2_daplink)),
};

/** @brief 模式 2 BOS 描述符 */
static const uint8_t s_bos_desc_ft2232[] = {
    USB_BOS_HEADER_DESCRIPTOR_INIT(5 + USB_BOS_CAP_PLATFORM_WINUSB_DESCRIPTOR_LEN, 1),
    USB_BOS_CAP_PLATFORM_WINUSB_DESCRIPTOR_INIT(WINUSB_VENDOR_CODE, sizeof(s_msosv2_ft2232)),
};

/** @brief 模式 1 MSOS 2.0 描述符对象 */
static const struct usb_msosv2_descriptor s_msosv2_desc_daplink = {
    .vendor_code = WINUSB_VENDOR_CODE,
    .compat_id = s_msosv2_daplink,
    .compat_id_len = sizeof(s_msosv2_daplink),
};

/** @brief 模式 2 MSOS 2.0 描述符对象 */
static const struct usb_msosv2_descriptor s_msosv2_desc_ft2232 = {
    .vendor_code = WINUSB_VENDOR_CODE,
    .compat_id = s_msosv2_ft2232,
    .compat_id_len = sizeof(s_msosv2_ft2232),
};

/** @brief 模式 1 BOS 描述符对象 */
static const struct usb_bos_descriptor s_bos_obj_daplink = {
    .string = s_bos_desc_daplink,
    .string_len = sizeof(s_bos_desc_daplink),
};

/** @brief 模式 2 BOS 描述符对象 */
static const struct usb_bos_descriptor s_bos_obj_ft2232 = {
    .string = s_bos_desc_ft2232,
    .string_len = sizeof(s_bos_desc_ft2232),
};

/** @brief 模式 1 字符串描述符表（索引 2 产品串含 "CMSIS-DAP" 供 OpenOCD 识别） */
static const char *s_strings_daplink[] = {
    (const char[]){ 0x09, 0x04 }, /* LANGID */
    "PILE-Link",                  /* 1: 厂商 */
    "PILE-Link CMSIS-DAP",        /* 2: 产品 */
    "PILE-0001",                  /* 3: 序列号 */
    "CMSIS-DAP",                  /* 4: DAP 接口名 */
};

/**
 * @brief 模式 2 字符串描述符表（与真品 FT2232H 一致，供 FTDI 官方驱动识别）
 *
 * 厂商 "FTDI"（4 字符，bLength=0x0A）、产品 "Dual RS232-HS"（13 字符，
 * bLength=0x1C），CherryUSB 按字符数自动生成 UTF-16 描述符；设备描述符
 * 固定引用索引 1/2/3（iManufacturer/iProduct/iSerial）。
 */
static const char *s_strings_ft2232[] = {
    (const char[]){ 0x09, 0x04 }, /* LANGID */
    "FTDI",                       /* 1: 厂商（iManufacturer） */
    "Dual RS232-HS",              /* 2: 产品（iProduct） */
    "PILE-0001",                  /* 3: 序列号 */
    "Dual RS232-HS",              /* 4: 接口名（iInterface） */
};

/**
 * @brief 设备描述符回调（按当前模式返回）
 */
static const uint8_t *device_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return (s_mode == PILE_MODE_FT2232) ? s_device_desc_ft2232 : s_device_desc_daplink;
}

/**
 * @brief 配置描述符回调（按当前模式返回）
 */
static const uint8_t *config_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return (s_mode == PILE_MODE_FT2232) ? s_config_desc_ft2232 : s_config_desc_daplink;
}

/**
 * @brief 设备限定描述符回调（两模式共用）
 */
static const uint8_t *device_qualifier_callback(uint8_t speed)
{
    (void)speed;
    return s_device_qualifier_desc;
}

/**
 * @brief 其他速度配置描述符回调（返回当前模式的配置描述符）
 *
 * 设备限定描述符存在时，主机按规范会继续请求 OTHER_SPEED 配置
 * 描述符（type 0x07）；设备固定高速运行，返回当前配置描述符即可
 * 满足请求，避免 EP0 STALL（"descriptor type:7 not found" 报错）。
 */
static const uint8_t *other_speed_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return (s_mode == PILE_MODE_FT2232) ? s_config_desc_ft2232 : s_config_desc_daplink;
}

/**
 * @brief 字符串描述符回调（按当前模式返回对应表项，越界返回 NULL）
 */
static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    const char **table;
    uint32_t count;

    (void)speed;
    if (s_mode == PILE_MODE_FT2232) {
        table = s_strings_ft2232;
        count = sizeof(s_strings_ft2232) / sizeof(s_strings_ft2232[0]);
    } else {
        table = s_strings_daplink;
        count = sizeof(s_strings_daplink) / sizeof(s_strings_daplink[0]);
    }
    if (index >= count) {
        return NULL;
    }
    return table[index];
}

/** @brief 模式 1 描述符集合 */
static const struct usb_descriptor s_desc_daplink = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .device_quality_descriptor_callback = device_qualifier_callback,
    .other_speed_descriptor_callback = other_speed_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback,
    .msosv2_descriptor = &s_msosv2_desc_daplink,
    .bos_descriptor = &s_bos_obj_daplink,
};

/** @brief 模式 2 描述符集合 */
static const struct usb_descriptor s_desc_ft2232 = {
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
    .device_quality_descriptor_callback = device_qualifier_callback,
    .other_speed_descriptor_callback = other_speed_descriptor_callback,
    .string_descriptor_callback = string_descriptor_callback,
    .msosv2_descriptor = &s_msosv2_desc_ft2232,
    .bos_descriptor = &s_bos_obj_ft2232,
};

/* ============================= 模式存取 ============================= */

bool mode_valid(uint8_t mode)
{
    return (mode == PILE_MODE_DAPLINK) || (mode == PILE_MODE_FT2232);
}

uint8_t mode_current_get(void)
{
    return s_mode;
}

void mode_save(uint8_t mode)
{
    nvs_handle_t handle;

    if (nvs_open(PILE_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        USB_LOG_ERR("mode_save: nvs_open failed\r\n");
        return;
    }
    if (nvs_set_u8(handle, PILE_NVS_KEY_MODE, mode) != ESP_OK ||
        nvs_commit(handle) != ESP_OK) {
        USB_LOG_ERR("mode_save: write failed\r\n");
    }
    nvs_close(handle);
}

/**
 * @brief 从 NVS 读取工作模式（无记录或非法时回退为 DAP-LINK）
 */
static uint8_t mode_load(void)
{
    nvs_handle_t handle;
    uint8_t mode = PILE_MODE_DAPLINK;

    if (nvs_open(PILE_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        (void)nvs_get_u8(handle, PILE_NVS_KEY_MODE, &mode);
        nvs_close(handle);
    }
    if (!mode_valid(mode)) {
        mode = PILE_MODE_DAPLINK;
    }
    return mode;
}

/* ============================= 无线链路 ============================= */

/** @brief USB 是否已被枚举（USB 中断置位） */
static volatile bool s_usb_configured;
/** @brief 角色判定窗口的起始时间，单位微秒 */
static int64_t s_boot_us;
/** @brief 链路层数据包分发缓冲 */
static uint8_t s_wl_dispatch_buf[WIRELESS_PKT_MAX_LEN];

/**
 * @brief 链路状态变化回调（主循环上下文）
 *
 * @param link_up true 链路建立；false 链路断开
 */
static void wireless_link_event_handler(bool link_up)
{
    /* 只有探针执行 DAP 命令，桥接器不重新初始化 DAP 端口 */
    if (!wireless_link_is_bridge()) {
        dap_engine_link_changed(link_up);
    }
    usb_cdc_wireless_link_changed(link_up);
}

/**
 * @brief 判定设备角色
 *
 * 上电后先按有线模式启动：2 s 内 USB 被枚举则为桥接器，否则转为探针并启动无线。
 * 角色判定后不再变化，也不保存到 NVS。
 */
static void wireless_role_decide(void)
{
    esp_err_t ret;

    if (wireless_link_role_is_decided()) {
        return;
    }
    if (s_usb_configured) {
        wireless_link_role_set(PILE_ROLE_BRIDGE);
        ESP_LOGI(TAG, "USB enumerated, role: bridge");
        return;
    }
    if ((esp_timer_get_time() - s_boot_us) < ROLE_DECIDE_WAIT_US) {
        return;
    }
    wireless_link_role_set(PILE_ROLE_PROBE);
    ESP_LOGI(TAG, "USB not enumerated, role: probe");
    dap_engine_init();
    ret = wireless_link_set_enable(true);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "probe wireless start failed: %s", esp_err_to_name(ret));
    }
}

/**
 * @brief 把链路层取出的一个数据包分发给对应模块（主循环上下文）
 *
 * @param frame_type 帧类型
 * @param data_ptr 载荷首地址
 * @param data_len 载荷长度
 */
static void wireless_dispatch(uint8_t frame_type, const uint8_t *data_ptr, uint16_t data_len)
{
    uint8_t resp_buf[64]; /* 控制应答帧不超过 64 字节 */
    uint32_t resp_len;

    switch (frame_type) {
        /* 桥接器接收 */
        case WIRELESS_FRAME_DAP_RESP:
            usb_dap_wireless_resp(data_ptr, data_len);
            break;
        case WIRELESS_FRAME_UART_UP:
            usb_cdc_wireless_rx(data_ptr, data_len);
            break;
        case WIRELESS_FRAME_CTRL_RESP:
            usb_config_intf_wireless_ctrl_resp(data_ptr, data_len);
            break;

        /* 探针接收 */
        case WIRELESS_FRAME_DAP_REQ:
            dap_engine_request(data_ptr, data_len);
            break;
        case WIRELESS_FRAME_UART_DOWN:
            usb_cdc_wireless_tx(data_ptr, data_len);
            break;
        case WIRELESS_FRAME_CTRL_REQ:
            if ((data_len >= 2U) && (data_ptr[0] == WIRELESS_CTRL_LINE_CODING)) {
                /* UART 线路编码由串口模块处理，其余控制命令沿用配置命令的处理 */
                usb_cdc_wireless_line_coding(&data_ptr[2], (uint16_t)(data_len - 2U));
                resp_buf[0] = CFG_STATUS_OK;
                resp_buf[1] = 0U;
                resp_len = 2U;
            } else {
                resp_len = usb_config_intf_wireless_exec(data_ptr, data_len, resp_buf, sizeof(resp_buf));
            }
            (void)wireless_proto_send(WIRELESS_FRAME_CTRL_RESP, resp_buf, (uint16_t)resp_len);
            break;

        default:
            break;
    }
}

/* ============================= USB 事件与初始化 ============================= */

/**
 * @brief USB 事件回调：配置完成后启动各接口首包读取，复位时清理状态
 *
 * 已判定为探针的设备即使之后接入电脑也不处理 USB 数据，仍作为探针运行。
 */
static void mode_event_handler(uint8_t busid, uint8_t event)
{
    switch (event) {
    case USBD_EVENT_CONFIGURED:
        /* 2 s 内被枚举：角色为桥接器（角色已判定时该调用不起作用） */
        s_usb_configured = true;
        wireless_link_role_set(PILE_ROLE_BRIDGE);
        if (!wireless_link_is_bridge()) {
            break;
        }
        if (s_mode == PILE_MODE_FT2232) {
            usb_ftdi_start_read(busid);
        } else {
            usb_dap_start_read(busid);
        }
        usb_cdc_start_read(busid);
        usb_config_intf_start_read(busid);
        break;
    case USBD_EVENT_RESET:
        if (s_mode == PILE_MODE_FT2232) {
            usb_ftdi_reset();
        } else {
            usb_dap_reset();
        }
        usb_cdc_reset();
        usb_config_intf_reset();
        break;
    default:
        break;
    }
}

void mode_init(uint8_t busid)
{
    s_busid = busid;
    s_mode = mode_load();
    ESP_LOGI(TAG, "work mode: %s (%u)",
             (s_mode == PILE_MODE_FT2232) ? "FT2232H" : "DAP-LINK", s_mode);

    /* 链路层初始化；上电时不初始化 Wi-Fi，进入无线模式时再启动 */
    s_boot_us = esp_timer_get_time();
    wireless_proto_init();
    wireless_proto_set_link_event_cb(wireless_link_event_handler);

    /* 注册描述符（按模式选择集合） */
    if (s_mode == PILE_MODE_FT2232) {
        usbd_desc_register(busid, &s_desc_ft2232);
    } else {
        usbd_desc_register(busid, &s_desc_daplink);
    }

    /* 注册接口顺序必须与当前模式的配置描述符一致 */
    if (s_mode == PILE_MODE_FT2232) {
        (void)usb_ftdi_init(busid); /* 接口 0/1：FT2232H 通道 A/B */
    } else {
        (void)usb_dap_init(busid);  /* 接口 0：CMSIS-DAP v2 */
    }
    usb_cdc_init(busid, &s_cdc_ctrl_intf, &s_cdc_data_intf);
    (void)usb_config_intf_init(busid);

    /* 启动设备栈 */
    usbd_initialize(busid, ESP_USBD_BASE, mode_event_handler);
}

void mode_task(void)
{
    uint8_t frame_type;
    uint16_t data_len;

    wireless_role_decide();
    if (!wireless_link_role_is_decided()) {
        return;
    }

    /* 无线模式：先处理链路层，再把收到的数据包分发给各模块 */
    if (wireless_link_is_enabled()) {
        wireless_proto_handle();
        while (wireless_proto_recv(&frame_type, s_wl_dispatch_buf, &data_len)) {
            wireless_dispatch(frame_type, s_wl_dispatch_buf, data_len);
        }
    }

    if (!wireless_link_is_bridge()) {
        /* 探针：USB 接口不处理数据，只在本地执行 DAP 命令并搬运串口数据 */
        dap_engine_handle();
        usb_cdc_probe_handle();
        return;
    }

    if (s_mode == PILE_MODE_FT2232) {
        usb_ftdi_handle();
    } else {
        usb_dap_handle();
    }
    usb_cdc_handle();
    usb_config_intf_handle();
}
