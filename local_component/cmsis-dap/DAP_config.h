/*
 * Copyright (c) 2013-2021 ARM Limited. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.  You may
 * obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * ----------------------------------------------------------------------
 *
 * Project:      CMSIS-DAP Configuration
 * Title:        DAP_config.h CMSIS-DAP Configuration File (PILE-Link ESP32-S31)
 *
 *---------------------------------------------------------------------------*/

#ifndef __DAP_CONFIG_H__
#define __DAP_CONFIG_H__

#include <stdint.h>

#include "sdkconfig.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

#ifndef __STATIC_INLINE
#define __STATIC_INLINE static inline
#endif
#ifndef __STATIC_FORCEINLINE
#define __STATIC_FORCEINLINE static inline __attribute__((always_inline))
#endif
#ifndef __WEAK
#define __WEAK __attribute__((weak))
#endif

//**************************************************************************************************
/**
\defgroup DAP_Config_Debug_gr CMSIS-DAP Debug Unit Information
\ingroup DAP_ConfigIO_gr
@{
Provides definitions about the hardware and configuration of the Debug Unit.

This information includes:
 - Definition of Cortex-M processor parameters used in CMSIS-DAP Debug Unit.
 - Debug Unit Identification strings (Vendor, Product, Serial Number).
 - Debug Unit communication packet size.
 - Debug Access Port supported modes and settings (JTAG/SWD and SWO).
 - Optional information about a connected Target Device (for Evaluation Boards).
*/

/// Processor Clock of the ESP32-S31 used in the Debug Unit.
/// This value is used to calculate the SWD/JTAG clock speed.
#define CPU_CLOCK (CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000000U) ///< Specifies the CPU Clock in Hz.

/// Number of processor cycles for I/O Port write operations.
/// This value is used to calculate the SWD/JTAG clock speed that is generated with I/O
/// Port write operations in the Debug Unit. Most Cortex-M processors
/// require 2 processor cycles for a I/O Port Write operation.
#define IO_PORT_WRITE_CYCLES 2U ///< I/O Cycles: 2=default, 1=Cortex-M0+ fast I/0.

/// Indicate that Serial Wire Debug (SWD) communication mode is available at the Debug Access Port.
/// This information is returned by the command \ref DAP_Info as part of <b>Capabilities</b>.
#define DAP_SWD 1 ///< SWD Mode:  1 = available, 0 = not available.

/// Indicate that JTAG communication mode is available at the Debug Port.
/// This information is returned by the command \ref DAP_Info as part of <b>Capabilities</b>.
#define DAP_JTAG 1 ///< JTAG Mode: 1 = available, 0 = not available.

/// Configure maximum number of JTAG devices on the scan chain connected to the Debug Access Port.
/// This setting impacts the RAM requirements of the Debug Unit. Valid range is 1 .. 255.
#define DAP_JTAG_DEV_CNT 8U ///< Maximum number of JTAG devices on scan chain.

/// Default communication mode on the Debug Access Port.
/// Used for the command \ref DAP_Connect when Port Default mode is selected.
#define DAP_DEFAULT_PORT 1U ///< Default JTAG/SWJ Port Mode: 1 = SWD, 2 = JTAG.

/// Default communication speed on the Debug Access Port for SWD and JTAG mode.
/// Used to initialize the default SWD/JTAG clock frequency.
/// The command \ref DAP_SWJ_Clock can be used to overwrite this default setting.
#define DAP_DEFAULT_SWJ_CLOCK 1000000U ///< Default SWD/JTAG clock frequency in Hz.

/// Maximum Package Size for Command and Response data.
/// This configuration settings is used to optimize the communication performance with the
/// debugger and depends on the USB peripheral.
/// 与 main/usb_dap.h 中 DAP_PACKET_SIZE 保持一致（高速 USB bulk 512 字节）。
#define DAP_PACKET_SIZE 512U ///< Specifies Packet Size in bytes.

/// Maximum Package Buffers for Command and Response data.
/// This configuration settings is used to optimize the communication performance with the
/// debugger and depends on the USB peripheral. For devices with limited RAM or USB buffer the
/// setting can be reduced (valid range is 1 .. 255).
#define DAP_PACKET_COUNT 4U ///< Specifies number of packets buffered.

/// Indicate that UART Serial Wire Output (SWO) trace is available.
/// This information is returned by the command \ref DAP_Info as part of <b>Capabilities</b>.
#define SWO_UART 0 ///< SWO UART:  1 = available, 0 = not available.

/// USART Driver instance number for the UART SWO.
#define SWO_UART_DRIVER 0 ///< USART Driver instance number (Driver_USART#).

/// Maximum SWO UART Baudrate.
#define SWO_UART_MAX_BAUDRATE 10000000U ///< SWO UART Maximum Baudrate in Hz.

/// Indicate that Manchester Serial Wire Output (SWO) trace is available.
/// This information is returned by the command \ref DAP_Info as part of <b>Capabilities</b>.
#define SWO_MANCHESTER 0 ///< SWO Manchester:  1 = available, 0 = not available.

/// SWO Trace Buffer Size.
#define SWO_BUFFER_SIZE 4096U ///< SWO Trace Buffer Size in bytes (must be 2^n).

/// SWO Streaming Trace.
#define SWO_STREAM 0 ///< SWO Streaming Trace: 1 = available, 0 = not available.

/// Clock frequency of the Test Domain Timer. Timer value is returned with \ref TIMESTAMP_GET.
#define TIMESTAMP_CLOCK 1000000U ///< Timestamp clock in Hz (0 = timestamps not supported).

/// Indicate that UART Communication Port is available.
/// This information is returned by the command \ref DAP_Info as part of <b>Capabilities</b>.
#define DAP_UART 0 ///< DAP UART:  1 = available, 0 = not available.

/// USART Driver instance number for the UART Communication Port.
#define DAP_UART_DRIVER 0 ///< USART Driver instance number (Driver_USART#).

/// UART Receive Buffer Size.
#define DAP_UART_RX_BUFFER_SIZE 1024U ///< Uart Receive Buffer Size in bytes (must be 2^n).

/// UART Transmit Buffer Size.
#define DAP_UART_TX_BUFFER_SIZE 1024U ///< Uart Transmit Buffer Size in bytes (must be 2^n).

/// Indicate that UART Communication via USB COM Port is available.
/// This information is returned by the command \ref DAP_Info as part of <b>Capabilities</b>.
#define DAP_UART_USB_COM_PORT 0 ///< USB COM Port:  1 = available, 0 = not available.

/// Debug Unit is connected to fixed Target Device.
/// The Debug Unit may be part of an evaluation board and always connected to a fixed
/// known device. In this case a Device Vendor, Device Name, Board Vendor and Board Name strings
/// are stored and may be used by the debugger or IDE to configure device parameters.
#define TARGET_FIXED 0 ///< Target: 1 = known, 0 = unknown;

#define TARGET_DEVICE_VENDOR "Arm"       ///< String indicating the Silicon Vendor
#define TARGET_DEVICE_NAME "Cortex-M"    ///< String indicating the Target Device
#define TARGET_BOARD_VENDOR "PILE-Link"  ///< String indicating the Board Vendor
#define TARGET_BOARD_NAME "PILE-Link"    ///< String indicating the Board Name

#if TARGET_FIXED != 0
#include <string.h>
static const char TargetDeviceVendor[] = TARGET_DEVICE_VENDOR;
static const char TargetDeviceName[] = TARGET_DEVICE_NAME;
static const char TargetBoardVendor[] = TARGET_BOARD_VENDOR;
static const char TargetBoardName[] = TARGET_BOARD_NAME;
#endif

/** Get Vendor Name string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetVendorString(char *str)
{
    (void)str;
    return (0U);
}

/** Get Product Name string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetProductString(char *str)
{
    (void)str;
    return (0U);
}

/** Get Serial Number string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetSerNumString(char *str)
{
    (void)str;
    return (0U);
}

/** Get Target Device Vendor string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetTargetDeviceVendorString(char *str)
{
#if TARGET_FIXED != 0
    uint8_t len;

    strcpy(str, TargetDeviceVendor);
    len = (uint8_t)(strlen(TargetDeviceVendor) + 1U);
    return (len);
#else
    (void)str;
    return (0U);
#endif
}

/** Get Target Device Name string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetTargetDeviceNameString(char *str)
{
#if TARGET_FIXED != 0
    uint8_t len;

    strcpy(str, TargetDeviceName);
    len = (uint8_t)(strlen(TargetDeviceName) + 1U);
    return (len);
#else
    (void)str;
    return (0U);
#endif
}

/** Get Target Board Vendor string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetTargetBoardVendorString(char *str)
{
#if TARGET_FIXED != 0
    uint8_t len;

    strcpy(str, TargetBoardVendor);
    len = (uint8_t)(strlen(TargetBoardVendor) + 1U);
    return (len);
#else
    (void)str;
    return (0U);
#endif
}

/** Get Target Board Name string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetTargetBoardNameString(char *str)
{
#if TARGET_FIXED != 0
    uint8_t len;

    strcpy(str, TargetBoardName);
    len = (uint8_t)(strlen(TargetBoardName) + 1U);
    return (len);
#else
    (void)str;
    return (0U);
#endif
}

/** Get Product Firmware Version string.
\param str Pointer to buffer to store the string (max 60 characters).
\return String length (including terminating NULL character) or 0 (no string).
*/
__STATIC_INLINE uint8_t DAP_GetProductFirmwareVersionString(char *str)
{
    (void)str;
    return (0U);
}

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_PortIO_gr CMSIS-DAP Hardware I/O Pin Access
\ingroup DAP_ConfigIO_gr
@{

Standard I/O Pins of the CMSIS-DAP Hardware Debug Port support standard JTAG mode
and Serial Wire Debug (SWD) mode. In SWD mode only 2 pins are required to implement the debug
interface of a device. The following I/O Pins are provided:

JTAG I/O Pin                 | SWD I/O Pin          | CMSIS-DAP Hardware pin mode
---------------------------- | -------------------- | ---------------------------------------------
TCK: Test Clock              | SWCLK: Clock         | Output Push/Pull
TMS: Test Mode Select        | SWDIO: Data I/O      | Output Push/Pull; Input (for receiving data)
TDI: Test Data Input         |                      | Output Push/Pull
TDO: Test Data Output        |                      | Input
nTRST: Test Reset (optional) |                      | Output Open Drain with pull-up resistor
nRESET: Device Reset         | nRESET: Device Reset | Output Push/Pull

PILE-Link ESP32-S31 引脚分配（经外部单向缓冲器连接目标板）：
 - GPIO16 : TCK / SWCLK（输出）
 - GPIO12 : TMS / SWDIO_T（输出侧，经单向缓冲器驱动目标）
 - GPIO14 : TMS / SWDIO_R（输入侧，采样目标 SWDIO 回答电平）
 - GPIO18 : TDI（输出）
 - GPIO15 : TDO（输入）
 - GPIO11 : CTL_TMS/SWDIO_T（输出，高电平使能 TMS/SWDIO_T 缓冲器）
 - GPIO8  : nRESET 目标复位（输出）
 - GPIO13 : CONNECTED LED（输出）

SWD 模式下 SWDIO 方向切换通过 GPIO11 控制：主机驱动阶段使能缓冲（GPIO12
推出电平到目标），目标驱动阶段关闭缓冲（GPIO12 与目标侧隔离，电平经
GPIO14 采样），避免输出缓冲器与目标驱动冲突。
*/

/** @brief 引脚定义：TCK / SWCLK */
#define DAP_PIN_SWCLK_TCK 16
/** @brief 引脚定义：TMS / SWDIO_T（输出侧，经单向缓冲器驱动目标） */
#define DAP_PIN_SWDIO_TMS 12
/** @brief 引脚定义：TMS / SWDIO_R（输入侧，SWD 模式回读目标电平） */
#define DAP_PIN_SWDIO_R 14
/** @brief 引脚定义：TDI */
#define DAP_PIN_TDI 18
/** @brief 引脚定义：TDO */
#define DAP_PIN_TDO 15
/** @brief 引脚定义：CTL_TMS/SWDIO_T（输出缓冲器使能，高有效） */
#define DAP_PIN_BUF_EN 11
/** @brief 引脚定义：nRESET 目标复位 */
#define DAP_PIN_nRESET 8
/** @brief 引脚定义：CONNECTED LED */
#define DAP_PIN_LED_CONNECTED 13

// Configure DAP I/O pins ------------------------------

/**
 * @brief 将 DAP 引脚配置为推挽输出（禁用上下拉，使能输出、关闭输入缓冲）
 *
 * 使用 HAL 位操作而非 gpio_config()：调试器每次连接都会重跑端口初始化，
 * 重复调用 gpio_config 会因 GPIO 保留位冲突触发 IDF
 * "conflict found for GPIO[x]" 警告；且这些引脚由 DAP 模块独占，
 * 与 usb_ftdi.c 的 jtag_pins_setup() 一致走 HAL 通路。
 *
 * @param pin GPIO 编号
 */
__STATIC_INLINE void dap_pin_output_setup(uint32_t pin)
{
    gpio_ll_pulldown_dis(&GPIO, pin);
    gpio_ll_pullup_dis(&GPIO, pin);
    gpio_ll_input_disable(&GPIO, pin);
    gpio_ll_output_enable(&GPIO, pin);
}

/**
 * @brief 将 DAP 引脚配置为输入（禁用上下拉，使能输入、关闭输出缓冲）
 *
 * @param pin GPIO 编号
 */
__STATIC_INLINE void dap_pin_input_setup(uint32_t pin)
{
    gpio_ll_pulldown_dis(&GPIO, pin);
    gpio_ll_pullup_dis(&GPIO, pin);
    gpio_ll_output_disable(&GPIO, pin);
    gpio_ll_input_enable(&GPIO, pin);
}

/** Setup JTAG I/O pins: TCK, TMS, TDI, TDO, nTRST, and nRESET.
Configures the DAP Hardware I/O pins for JTAG mode:
 - TCK, TMS, TDI, nRESET to output mode and set to high level.
 - TDO to input mode.
*/
__STATIC_INLINE void PORT_JTAG_SETUP(void)
{
    /* nRESET(GPIO8) / CONNECTED LED(GPIO13) 已由 hardware_init 配置为输出并保留，
     * 此处仅配置 JTAG 专用引脚 */
    dap_pin_output_setup(DAP_PIN_SWCLK_TCK);
    dap_pin_output_setup(DAP_PIN_SWDIO_TMS);
    dap_pin_output_setup(DAP_PIN_TDI);
    dap_pin_output_setup(DAP_PIN_BUF_EN);
    /* TDO 输入 */
    dap_pin_input_setup(DAP_PIN_TDO);

    gpio_ll_set_level(&GPIO, DAP_PIN_SWCLK_TCK, 0); /* TCK 空闲低 */
    gpio_ll_set_level(&GPIO, DAP_PIN_SWDIO_TMS, 1);
    gpio_ll_set_level(&GPIO, DAP_PIN_TDI, 1);
    gpio_ll_set_level(&GPIO, DAP_PIN_nRESET, 1);    /* 释放复位 */
    gpio_ll_set_level(&GPIO, DAP_PIN_BUF_EN, 1);    /* 使能 SWDIO/TMS 缓冲 */
    gpio_ll_set_level(&GPIO, DAP_PIN_LED_CONNECTED, 0);
}

/** Setup SWD I/O pins: SWCLK, SWDIO, and nRESET.
Configures the DAP Hardware I/O pins for Serial Wire Debug (SWD) mode:
 - SWCLK, SWDIO, nRESET to output mode and set to default high level.
 - TDI, nTRST to HighZ mode (pins are unused in SWD mode).
*/
__STATIC_INLINE void PORT_SWD_SETUP(void)
{
    /* nRESET(GPIO8) / CONNECTED LED(GPIO13) 已由 hardware_init 配置为输出并保留，
     * 此处仅配置 SWD 专用引脚 */
    dap_pin_output_setup(DAP_PIN_SWCLK_TCK);
    dap_pin_output_setup(DAP_PIN_TDI);
    dap_pin_output_setup(DAP_PIN_BUF_EN);
    /* SWDIO：GPIO12 为输出侧、GPIO14 为输入侧，方向切换由 GPIO11 缓冲器使能控制 */
    dap_pin_output_setup(DAP_PIN_SWDIO_TMS);
    dap_pin_input_setup(DAP_PIN_SWDIO_R);
    /* TDO 输入 */
    dap_pin_input_setup(DAP_PIN_TDO);

    gpio_ll_set_level(&GPIO, DAP_PIN_SWCLK_TCK, 0); /* SWCLK 空闲低 */
    gpio_ll_set_level(&GPIO, DAP_PIN_SWDIO_TMS, 1);
    gpio_ll_set_level(&GPIO, DAP_PIN_TDI, 1);
    gpio_ll_set_level(&GPIO, DAP_PIN_nRESET, 1);    /* 释放复位 */
    gpio_ll_set_level(&GPIO, DAP_PIN_BUF_EN, 1);    /* 使能 SWDIO/TMS 缓冲 */
    gpio_ll_set_level(&GPIO, DAP_PIN_LED_CONNECTED, 0);
}

/** Disable JTAG/SWD I/O Pins.
Disables the DAP Hardware I/O pins which configures:
 - TCK/SWCLK, TMS/SWDIO, TDI, TDO, nTRST, nRESET to High-Z mode.
*/
__STATIC_INLINE void PORT_OFF(void)
{
    /* 先关闭 TMS/SWDIO_T 输出缓冲器，释放目标侧网络 */
    gpio_ll_set_level(&GPIO, DAP_PIN_BUF_EN, 0);
    gpio_ll_output_disable(&GPIO, DAP_PIN_SWCLK_TCK);
    gpio_ll_output_disable(&GPIO, DAP_PIN_SWDIO_TMS);
    gpio_ll_output_disable(&GPIO, DAP_PIN_TDI);
    gpio_ll_output_disable(&GPIO, DAP_PIN_nRESET);
}

// SWCLK/TCK I/O pin -------------------------------------

/** SWCLK/TCK I/O pin: Get Input.
\return Current status of the SWCLK/TCK DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE uint32_t PIN_SWCLK_TCK_IN(void)
{
    return (uint32_t)gpio_ll_get_level(&GPIO, DAP_PIN_SWCLK_TCK);
}

/** SWCLK/TCK I/O pin: Set Output to High.
Set the SWCLK/TCK DAP hardware I/O pin to high level.
*/
__STATIC_FORCEINLINE void PIN_SWCLK_TCK_SET(void)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_SWCLK_TCK, 1);
}

/** SWCLK/TCK I/O pin: Set Output to Low.
Set the SWCLK/TCK DAP hardware I/O pin to low level.
*/
__STATIC_FORCEINLINE void PIN_SWCLK_TCK_CLR(void)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_SWCLK_TCK, 0);
}

// SWDIO/TMS Pin I/O --------------------------------------

/** SWDIO/TMS I/O pin: Get Input.
\return Current status of the SWDIO/TMS DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE uint32_t PIN_SWDIO_TMS_IN(void)
{
    return (uint32_t)gpio_ll_get_level(&GPIO, DAP_PIN_SWDIO_TMS);
}

/** SWDIO/TMS I/O pin: Set Output to High.
Set the SWDIO/TMS DAP hardware I/O pin to high level.
*/
__STATIC_FORCEINLINE void PIN_SWDIO_TMS_SET(void)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_SWDIO_TMS, 1);
}

/** SWDIO/TMS I/O pin: Set Output to Low.
Set the SWDIO/TMS DAP hardware I/O pin to low level.
*/
__STATIC_FORCEINLINE void PIN_SWDIO_TMS_CLR(void)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_SWDIO_TMS, 0);
}

/** SWDIO I/O pin: Get Input (used in SWD mode only).
\return Current status of the SWDIO DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE uint32_t PIN_SWDIO_IN(void)
{
    /* SWDIO 读入走 GPIO14（SWDIO_R）：单向缓冲器目标侧 -> 本地侧，
     * GPIO12 仅是输出侧，读它只能得到本机驱动电平 */
    return (uint32_t)gpio_ll_get_level(&GPIO, DAP_PIN_SWDIO_R);
}

/** SWDIO I/O pin: Set Output (used in SWD mode only).
\param bit Output value for the SWDIO DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE void PIN_SWDIO_OUT(uint32_t bit)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_SWDIO_TMS, bit & 1U);
}

/** SWDIO I/O pin: Switch to Output mode (used in SWD mode only).
Configure the SWDIO DAP hardware I/O pin to output mode. This function is
called prior \ref PIN_SWDIO_OUT function calls.
*/
__STATIC_FORCEINLINE void PIN_SWDIO_OUT_ENABLE(void)
{
    /* 使能 TMS/SWDIO_T 输出缓冲器（GPIO11 高），电平从 GPIO12 推向目标板 */
    gpio_ll_set_level(&GPIO, DAP_PIN_BUF_EN, 1U);
    gpio_ll_output_enable(&GPIO, DAP_PIN_SWDIO_TMS);
}

/** SWDIO I/O pin: Switch to Input mode (used in SWD mode only).
Configure the SWDIO DAP hardware I/O pin to input mode. This function is
called prior \ref PIN_SWDIO_IN function calls.
*/
__STATIC_FORCEINLINE void PIN_SWDIO_OUT_DISABLE(void)
{
    /* 关闭输出缓冲器（GPIO11 低）：GPIO12 与目标侧隔离，目标可驱动 SWDIO，
     * 回读电平经 GPIO14（SWDIO_R）采样 */
    gpio_ll_set_level(&GPIO, DAP_PIN_BUF_EN, 0U);
}

// TDI Pin I/O ---------------------------------------------

/** TDI I/O pin: Get Input.
\return Current status of the TDI DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE uint32_t PIN_TDI_IN(void)
{
    return (uint32_t)gpio_ll_get_level(&GPIO, DAP_PIN_TDI);
}

/** TDI I/O pin: Set Output.
\param bit Output value for the TDI DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE void PIN_TDI_OUT(uint32_t bit)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_TDI, bit & 1U);
}

// TDO Pin I/O ---------------------------------------------

/** TDO I/O pin: Get Input.
\return Current status of the TDO DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE uint32_t PIN_TDO_IN(void)
{
    return (uint32_t)gpio_ll_get_level(&GPIO, DAP_PIN_TDO);
}

// nTRST Pin I/O -------------------------------------------

/** nTRST I/O pin: Get Input.
\return Current status of the nTRST DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE uint32_t PIN_nTRST_IN(void)
{
    return (0U);
}

/** nTRST I/O pin: Set Output.
\param bit JTAG TRST Test Reset pin status:
           - 0: issue a JTAG TRST Test Reset.
           - 1: release JTAG TRST Test Reset.
*/
__STATIC_FORCEINLINE void PIN_nTRST_OUT(uint32_t bit)
{
    (void)bit; /* 未连接 nTRST，无操作 */
}

// nRESET Pin I/O------------------------------------------

/** nRESET I/O pin: Get Input.
\return Current status of the nRESET DAP hardware I/O pin.
*/
__STATIC_FORCEINLINE uint32_t PIN_nRESET_IN(void)
{
    return (uint32_t)gpio_ll_get_level(&GPIO, DAP_PIN_nRESET);
}

/** nRESET I/O pin: Set Output.
\param bit target device hardware reset pin status:
           - 0: issue a device hardware reset.
           - 1: release device hardware reset.
*/
__STATIC_FORCEINLINE void PIN_nRESET_OUT(uint32_t bit)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_nRESET, bit & 1U);
}

// TCK Pin I/O (JTAG 模式别名) ------------------------------

#define PIN_TCK_SET PIN_SWCLK_TCK_SET /**< TCK 置高（复用 SWCLK 引脚） */
#define PIN_TCK_CLR PIN_SWCLK_TCK_CLR /**< TCK 置低（复用 SWCLK 引脚） */

// TMS Pin I/O (JTAG 模式别名) ------------------------------

#define PIN_TMS_SET PIN_SWDIO_TMS_SET /**< TMS 置高（复用 SWDIO 引脚） */
#define PIN_TMS_CLR PIN_SWDIO_TMS_CLR /**< TMS 置低（复用 SWDIO 引脚） */

// SWD/JTAG 时序延迟 ----------------------------------------
// 注意：PIN_DELAY_SLOW 已由 DAP.h 提供，此处仅定义其调用宏。

/** 延迟宏：使用 DAP_Data 中的时钟延迟参数（展开处 DAP.h 已包含） */
#define PIN_DELAY() PIN_DELAY_SLOW(DAP_Data.clock_delay)

// JTAG 时钟周期宏 ------------------------------------------

/** 单个 TCK 周期（TDI/TDO 保持） */
#define JTAG_CYCLE_TCK()          \
    PIN_TCK_CLR();                \
    PIN_DELAY();                  \
    PIN_TCK_SET();                \
    PIN_DELAY()

/** 单个 TCK 周期，同时输出 TDI */
#define JTAG_CYCLE_TDI(tdi)       \
    PIN_TDI_OUT(tdi);             \
    PIN_TCK_CLR();                \
    PIN_DELAY();                  \
    PIN_TCK_SET();                \
    PIN_DELAY()

/** 单个 TCK 周期，同时采样 TDO */
#define JTAG_CYCLE_TDO(tdo)       \
    PIN_TCK_CLR();                \
    PIN_DELAY();                  \
    tdo = PIN_TDO_IN();           \
    PIN_TCK_SET();                \
    PIN_DELAY()

/** 单个 TCK 周期，同时输出 TDI 并采样 TDO */
#define JTAG_CYCLE_TDIO(tdi, tdo) \
    PIN_TDI_OUT(tdi);             \
    PIN_TCK_CLR();                \
    PIN_DELAY();                  \
    tdo = PIN_TDO_IN();           \
    PIN_TCK_SET();                \
    PIN_DELAY()

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_LEDs_gr CMSIS-DAP Hardware Status LEDs
\ingroup DAP_ConfigIO_gr
@{

CMSIS-DAP Hardware may provide LEDs that indicate the status of the CMSIS-DAP Debug Unit.

It is recommended to provide the following LEDs for status indication:
 - Connect LED: is active when the DAP hardware is connected to a debugger.
 - Running LED: is active when the debugger has put the target device into running state.
*/

/** Debug Unit: Set status of Connected LED.
\param bit status of the Connect LED.
           - 1: Connect LED ON: debugger is connected to CMSIS-DAP Debug Unit.
           - 0: Connect LED OFF: debugger is not connected to CMSIS-DAP Debug Unit.
*/
__STATIC_INLINE void LED_CONNECTED_OUT(uint32_t bit)
{
    gpio_ll_set_level(&GPIO, DAP_PIN_LED_CONNECTED, bit & 1U);
}

/** Debug Unit: Set status Target Running LED.
\param bit status of the Target Running LED.
           - 1: Target Running LED ON: program execution in target started.
           - 0: Target Running LED OFF: program execution in target stopped.
*/
__STATIC_INLINE void LED_RUNNING_OUT(uint32_t bit)
{
    (void)bit; /* 无独立 RUNNING LED，由 RUN LED 心跳代替 */
}

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_Timestamp_gr CMSIS-DAP Timestamp
\ingroup DAP_ConfigIO_gr
@{
Access function for Test Domain Timer.

The value of the Test Domain Timer in the Debug Unit is returned by the function \ref TIMESTAMP_GET. By
default, the DWT timer is used.  The frequency of this timer is configured with \ref TIMESTAMP_CLOCK.

*/

/** Get timestamp of Test Domain Timer.
\return Current timestamp value.
*/
__STATIC_INLINE uint32_t TIMESTAMP_GET(void)
{
    return (uint32_t)esp_timer_get_time(); /* 微秒时间戳，TIMESTAMP_CLOCK = 1MHz */
}

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_Initialization_gr CMSIS-DAP Initialization
\ingroup DAP_ConfigIO_gr
@{

CMSIS-DAP Hardware I/O and LED Pins are initialized with the function \ref DAP_SETUP.
*/

/** Setup of the Debug Unit I/O pins and LEDs (called when Debug Unit is initialized).
This function performs the initialization of the CMSIS-DAP Hardware I/O Pins and the
Status LEDs. In detail the operation of Hardware I/O and LED pins are enabled and set:
 - I/O clock system enabled.
 - all I/O pins: input buffer enabled, output pins are set to HighZ mode.
 - for nTRST, nRESET a weak pull-up (if available) is enabled.
 - LED output pins are enabled and LEDs are turned off.
*/
__STATIC_INLINE void DAP_SETUP(void)
{
    /* 默认按 SWD 模式初始化引脚（DAP_Connect 可随后切换 JTAG） */
    PORT_SWD_SETUP();
}

/** Reset Target Device with custom specific I/O pin or command sequence.
This function allows the optional implementation of a device specific reset sequence.
It is called when the command \ref DAP_ResetTarget and is for example required
when a device needs a time-critical unlock sequence that enables the debug port.
\return 0 = no device specific reset sequence is implemented.\n
        1 = a device specific reset sequence is implemented.
*/
__STATIC_INLINE uint8_t RESET_TARGET(void)
{
    return (0U); /* 使用标准 nRESET 引脚复位即可 */
}

///@}

#endif /* __DAP_CONFIG_H__ */
