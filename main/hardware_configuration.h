/**
 * @file hardware_configuration.h
 * @brief 硬件配置接口（DAC 目标电压输出 / ADC 电压测量 / LED / 目标复位）
 *
 * 硬件连接约定：
 *  - GPIO4  : DAC0，经缓冲后 2 倍放大，缓冲器 B 侧电压 = 2 * DAC 输出电压
 *  - GPIO42 : ADC0-CH0，测量缓冲器 B 侧电压，测量值 = 缓冲器 B 电压 / 2
 *  - GPIO8  : RESET 输出，控制目标板复位引脚
 *  - GPIO10 : RUN LED（指示运行状态/连接状态）
 *  - GPIO13 : 预留 LED（暂无功能）
 */
#ifndef _HARDWARE_CONFIGURATION_H_
#define _HARDWARE_CONFIGURATION_H_

#include <stdint.h>

/**
 * @brief 初始化硬件外设（DAC 输出通道、ADC 采集通道、LED、目标复位引脚）
 *
 * 需在 NVS 初始化之后调用；上电恢复已保存的目标电压并输出。
 */
void hardware_init(void);

/**
 * @brief 设置目标板电压（缓冲器 B 侧电压）
 *
 * @param voltage_mv 目标电压，单位 mV（折算为 DAC 输出 voltage_mv / 2）
 * @note 电压会同步写入 NVS，掉电恢复。
 */
void hw_target_voltage_set(uint16_t voltage_mv);

/**
 * @brief 获取当前设置的目标电压设定值
 *
 * @return uint16_t 目标电压，单位 mV（缓冲器 B 侧）
 */
uint16_t hw_target_voltage_get(void);

/**
 * @brief 通过 ADC 实测缓冲器 B 侧电压
 *
 * GPIO42 为 ADC1_CH0_N（差分 N 侧单端模式），原始码值极性反转，
 * 输入范围 -2V..+2V（B 侧等效 0..8V，超出部分读数饱和为 8000mV）。
 *
 * @return uint16_t 实测电压，单位 mV（= ADC 测量值 * 4）
 */
uint16_t hw_target_voltage_measure(void);

/**
 * @brief 控制目标板 RESET 引脚
 *
 * @param level 引脚电平：0 拉低复位，1 释放复位
 */
void hw_target_reset_set(int level);

/**
 * @brief 翻转 RUN LED（在主循环中调用，指示程序正在运行）
 */
void hw_run_led_toggle(void);

/**
 * @brief 设置 RUN LED 状态（一般由 DAP 连接状态驱动）
 *
 * @param on 1 点亮，0 熄灭
 */
void hw_run_led_set(int on);

#endif /* _HARDWARE_CONFIGURATION_H_ */
