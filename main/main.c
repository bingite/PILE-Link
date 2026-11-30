/**
 * @file main.c
 * @brief PILE-Link 复合 USB 调试器入口
 *
 * 启动流程：
 *  1. 初始化 NVS（模式与目标电压存储）
 *  2. 初始化硬件外设（DAC 电压输出 / ADC 测量 / LED / 目标复位）
 *  3. 按保存的模式初始化 USB 设备栈并开始枚举
 *  4. 主循环：轮询各接口收发处理 + RUN LED 心跳
 */
#include <stdio.h>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "hardware_configuration.h"
#include "modes.h"

static const char *TAG = "main";

/**
 * @brief 初始化 NVS 分区（损坏时擦除重建）
 */
static void nvs_init_safe(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

/**
 * @brief 应用入口：初始化 NVS / 硬件 / USB 模式，随后进入轮询主循环
 */
void app_main(void)
{
    nvs_init_safe();
    ESP_LOGI(TAG, "PILE-Link firmware v%u.%u.%u",
             (PILE_FW_VERSION >> 24) & 0xFFU, (PILE_FW_VERSION >> 16) & 0xFFU,
             PILE_FW_VERSION & 0xFFFFU);

    hardware_init();
    mode_init(0);

    int heartbeat = 0;
    while (1) {
        mode_task();
        vTaskDelay(1); /* 让出 CPU；配合 CONFIG_FREERTOS_HZ=1000 提供约 1ms 轮询周期 */
        if (++heartbeat >= 1000) { /* 约 1s 翻转一次 RUN LED 心跳 */
            heartbeat = 0;
            hw_run_led_toggle();
        }
    }
}
