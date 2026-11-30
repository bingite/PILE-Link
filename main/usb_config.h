/**
 * @file usb_config.h
 * @brief CherryUSB 设备栈配置（ESP32-S31 高速 USB2.0 OTG）
 *
 * 本文件被 CherryUSB 的 usb_common.h 包含，用于配置 USB 设备栈参数。
 * ESP32-S31 集成 DWC2 高速控制器（UTMI PHY，支持 USB2.0 高速 480Mbps）。
 */
#pragma once

#include "sdkconfig.h"
#include "esp_rom_sys.h"

/* ================ USB 公共配置 ================ */

/** @brief CherryUSB 日志打印接口 */
#define CONFIG_USB_PRINTF(...) esp_rom_printf(__VA_ARGS__)

/** @brief USB 调试日志等级（枚举失败排查期临时开启 DEBUG） */
#ifndef CONFIG_USB_DBG_LEVEL
#define CONFIG_USB_DBG_LEVEL USB_DBG_DEBUG
#endif

/* 数据对齐尺寸（DMA 使用） */
#ifndef CONFIG_USB_ALIGN_SIZE
#define CONFIG_USB_ALIGN_SIZE 4
#endif

/** @brief 本工程无需 dcache 管理，空宏 */
#define USB_NOCACHE_RAM_SECTION

/* ================ USB 设备栈配置 ================ */

/** @brief EP0 控制传输缓冲区长度 */
#ifndef CONFIG_USBDEV_REQUEST_BUFFER_LEN
#define CONFIG_USBDEV_REQUEST_BUFFER_LEN 512
#endif

/* ================ USB 设备端口配置 ================ */

/** @brief ESP32-S31 为高速 USB（UTMI PHY），必须使能高速模式 */
#define CONFIG_USB_HS

/** @brief ESP32-S31 USB OTG HS 控制器寄存器基地址 */
#define ESP_USBD_BASE 0x20300000UL

/** @brief 设备栈最大总线数 */
#define CONFIG_USBDEV_MAX_BUS 1

/*
 * ESP32-S31 DWC2 端点 FIFO 布局（来自 cherryusb esp glue param_hs）：
 *   IN EP1~EP4: 512 字节（TX FIFO 各 128 words）
 *   IN EP5~EP6: 64 字节（TX FIFO 各 16 words）
 *   OUT EP 共享 RX FIFO 896 words
 * 四个高速 Bulk IN 端点使用 EP1~EP4；CDC 中断通知使用小 FIFO 的 IN EP5。
 */
