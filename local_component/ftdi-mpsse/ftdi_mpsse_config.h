/**
 * @file ftdi_mpsse_config.h
 * @brief FT2232H MPSSE 引擎板级配置（PILE-Link ESP32-S31）
 *
 * 类似 CMSIS-DAP 的 DAP_config.h：JTAG 引脚定义与 GPIO 位操作原语在
 * 此集中定义，ftdi_mpsse.c 仅通过本头文件访问硬件；移植到其他板卡时
 * 只需修改本文件。
 *
 * JTAG 引脚（经单向缓冲）：
 *  - TCK = GPIO16，TDI = GPIO18，TMS = GPIO12（GPIO11 使能缓冲），TDO = GPIO15（输入）
 */
#ifndef _FTDI_MPSSE_CONFIG_H_
#define _FTDI_MPSSE_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>

#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

/** @brief JTAG TCK / SWCLK 引脚 */
#define MPSSE_PIN_TCK GPIO_NUM_16
/** @brief JTAG TDI 引脚 */
#define MPSSE_PIN_TDI GPIO_NUM_18
/** @brief JTAG TMS / SWDIO 输出引脚 */
#define MPSSE_PIN_TMS GPIO_NUM_12
/** @brief TMS/SWDIO 输出缓冲使能引脚（高电平有效） */
#define MPSSE_PIN_TMS_EN GPIO_NUM_11
/** @brief JTAG TDO / SWDIO 输入引脚 */
#define MPSSE_PIN_TDO GPIO_NUM_15

/**
 * @brief 设置 TCK 电平
 *
 * @param level 电平（0/1）
 */
static inline void mpsse_pin_tck(int level)
{
    gpio_ll_set_level(&GPIO, MPSSE_PIN_TCK, level);
}

/**
 * @brief 设置 TDI 电平
 *
 * @param level 电平（0/1）
 */
static inline void mpsse_pin_tdi(int level)
{
    gpio_ll_set_level(&GPIO, MPSSE_PIN_TDI, level);
}

/**
 * @brief 设置 TMS 电平
 *
 * @param level 电平（0/1）
 */
static inline void mpsse_pin_tms(int level)
{
    gpio_ll_set_level(&GPIO, MPSSE_PIN_TMS, level);
}

/**
 * @brief 读取 TDO 电平
 *
 * @return int 0/1
 */
static inline int mpsse_pin_tdo_read(void)
{
    return (int)gpio_ll_get_level(&GPIO, MPSSE_PIN_TDO);
}

/**
 * @brief 位操作时钟延时（近似控制 JTAG 速度）
 *
 * 使用寄存器计数循环（非 volatile 内存计数），单次迭代约 2~3 个
 * CPU 周期；调用方在 delay==0 时可直接跳过。
 *
 * @param cnt 空转循环次数
 */
static inline void mpsse_delay_loop(uint32_t cnt)
{
    while (cnt-- != 0U) {
        __asm__ volatile("nop");
    }
}

/**
 * @brief 条件延时：delay 为 0 时跳过循环（避免高速档每次空转判断）
 *
 * @param delay 空转循环次数
 */
static inline void mpsse_delay_cond(uint32_t delay)
{
    if (delay != 0U) {
        mpsse_delay_loop(delay);
    }
}

/**
 * @brief 位操作单半周期固定开销（纳秒，含 GPIO 读写/循环/移位指令）
 *
 * 按 ESP32-S31 @320MHz、-O2 估算的标定值，可用编译宏覆写；
 * 与 MPSSE_DELAY_STEP_NS 一起决定分频值对应的实际 TCK 频率。
 */
#ifndef MPSSE_DELAY_OVERHEAD_NS
#define MPSSE_DELAY_OVERHEAD_NS 40U
#endif

/**
 * @brief mpsse_delay_loop 单次迭代耗时（纳秒）
 *
 * 320MHz 下 2~3 周期迭代约 9ns，可用编译宏覆写重新标定。
 */
#ifndef MPSSE_DELAY_STEP_NS
#define MPSSE_DELAY_STEP_NS 9U
#endif

/**
 * @brief 根据 TCK 分频值计算位操作延时
 *
 * 半周期 ~= MPSSE_DELAY_OVERHEAD_NS + MPSSE_DELAY_STEP_NS * delay。
 *
 * @param div TCK 分频值（freq = base/(1+div)）
 * @param div5 true 基频 12MHz（DIV5 开启），false 基频 60MHz
 * @return uint32_t 延时空转循环数
 */
static inline uint32_t mpsse_delay_calc(uint16_t div, bool div5)
{
    uint32_t base_hz = div5 ? 12000000U : 60000000U;
    uint32_t half_ns = 500000000U / (base_hz / (1U + div));

    if (half_ns <= MPSSE_DELAY_OVERHEAD_NS) {
        return 0U;
    }
    return (half_ns - MPSSE_DELAY_OVERHEAD_NS) / MPSSE_DELAY_STEP_NS;
}

/**
 * @brief JTAG 引脚初始化（TCK/TDI/TMS 输出、TDO 输入，TMS 缓冲保持使能）
 */
static inline void mpsse_pins_setup(void)
{
    gpio_ll_input_enable(&GPIO, MPSSE_PIN_TDO);
    gpio_ll_output_enable(&GPIO, MPSSE_PIN_TCK);
    gpio_ll_output_enable(&GPIO, MPSSE_PIN_TDI);
    gpio_ll_output_enable(&GPIO, MPSSE_PIN_TMS);
    gpio_ll_output_enable(&GPIO, MPSSE_PIN_TMS_EN);

    mpsse_pin_tck(0);
    mpsse_pin_tdi(0);
    mpsse_pin_tms(0);
    gpio_ll_set_level(&GPIO, MPSSE_PIN_TMS_EN, 1); /* 常态保持 TMS 输出缓冲使能 */
}

/**
 * @brief 读取 JTAG 引脚电平组合（SIO_READ_PINS）
 *
 * @return uint8_t bit0=TCK bit1=TDI bit2=TDO bit3=TMS
 */
static inline uint8_t mpsse_pins_state(void)
{
    return (uint8_t)(gpio_ll_get_level(&GPIO, MPSSE_PIN_TCK) |
                     (gpio_ll_get_level(&GPIO, MPSSE_PIN_TDI) << 1) |
                     (mpsse_pin_tdo_read() << 2) |
                     (gpio_ll_get_level(&GPIO, MPSSE_PIN_TMS) << 3));
}

#endif /* _FTDI_MPSSE_CONFIG_H_ */
