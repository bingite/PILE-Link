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
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "hardware_configuration.h"
#include "modes.h"
#include "usb_dap.h"
#include "wireless_link.h"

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
    usb_dap_set_wake_task(xTaskGetCurrentTaskHandle());
    wireless_link_set_wake_task(xTaskGetCurrentTaskHandle());
    mode_init(0);

    int64_t next_heartbeat_us = esp_timer_get_time() + 1000000;
    int64_t last_idle_us = esp_timer_get_time();
    while (1) {
        int64_t wait_start_us;
        int64_t now_us;
        uint32_t notified;

        mode_task();
        /* 等待 DAP OUT/IN 中断或无线事件唤醒；超时 1 tick 保底，
         * 保证 CDC、配置接口、无线协议轮询和心跳照常运行 */
        wait_start_us = esp_timer_get_time();
        notified = ulTaskNotifyTake(pdFALSE, 1);
        now_us = esp_timer_get_time();

        /* 高速连续收发时通知可能一直处于待处理状态，主循环会反复立即返回、
         * 长期占用 CPU0 导致 IDLE0 无法运行喂任务看门狗。若已连续约 100 ms
         * 没有发生有效阻塞，则主动让出 1 tick 给 IDLE0 复位看门狗 */
        if ((notified == 0U) || ((now_us - wait_start_us) >= 500LL)) {
            last_idle_us = now_us;
        } else if ((now_us - last_idle_us) >= 100000LL) {
            vTaskDelay(1);
            now_us = esp_timer_get_time();
            last_idle_us = now_us;
        }

        if (now_us >= next_heartbeat_us) { /* 约 1s 翻转一次 RUN LED 心跳 */
            next_heartbeat_us = now_us + 1000000;
            hw_run_led_toggle();
        }
    }
}
