/**
 * @file hardware_configuration.c
 * @brief 硬件配置实现（DAC 目标电压输出 / ADC 电压测量 / LED / 目标复位）
 *
 * ESP32-S31 无片上 DAC，GPIO4 的 "DAC0" 采用 LEDC PWM 输出（板载 RC 滤波）
 * 实现：缓冲器 B 侧电压 = 2 * GPIO4 平均电压。
 */
#include "hardware_configuration.h"

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
//#include "driver/dac_oneshot.h"
#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "hw_cfg";

/** @brief 目标电压输出引脚（DAC0） */
#define HW_PIN_DAC0 GPIO_NUM_4
/** @brief 目标电压测量引脚（ADC0-CH0） */
#define HW_PIN_ADC0 GPIO_NUM_42
/** @brief 目标板 RESET 控制引脚 */
#define HW_PIN_RESET GPIO_NUM_8
/** @brief RUN LED 引脚 */
#define HW_PIN_LED_RUN GPIO_NUM_10
/** @brief 预留 LED 引脚 */
#define HW_PIN_LED_SPARE GPIO_NUM_13

/** @brief LEDC 产生 DAC 输出的 PWM 频率（板载 RC 滤波平滑） */
#define HW_DAC_PWM_HZ 78125U
/** @brief LEDC 分辨率位数（80MHz / 78125Hz = 1024 = 2^10） */
#define HW_DAC_PWM_RESOLUTION LEDC_TIMER_10_BIT
/** @brief DAC 满量程输出电压，单位 mV */
#define HW_DAC_VREF_MV 3300U



/** @brief NVS 命名空间 */
#define HW_NVS_NAMESPACE "pilelink"
/** @brief NVS 中保存目标电压的键名 */
#define HW_NVS_KEY_VOLTAGE "voltage"

// /** @brief DAC 输出句柄 */
// static dac_oneshot_unit_handle_t s_dac_handle;
/** @brief ADC 采集句柄 */
static adc_oneshot_unit_handle_t s_adc_handle;
/** @brief GPIO42 对应的 ADC 单元 */
static adc_unit_t s_adc_unit;
/** @brief GPIO42 对应的 ADC 通道 */
static adc_channel_t s_adc_channel;
/** @brief ADC 校准句柄 */
static adc_cali_handle_t adc1_cali_chan0_handle;
/** @brief 当前设定的目标电压，单位 mV（缓冲器 B 侧） */
static uint16_t s_target_voltage_mv = 3300;

static bool example_adc_calibration_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten, adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is %s", "Curve Fitting");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .chan = channel,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is %s", "Line Fitting");
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

    *out_handle = handle;
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Calibration Success");
    } else if (ret == ESP_ERR_NOT_SUPPORTED || !calibrated) {
        ESP_LOGW(TAG, "eFuse not burnt, skip software calibration");
    } else {
        ESP_LOGE(TAG, "Invalid arg or no memory");
    }

    return calibrated;
}

/**
 * @brief 保存目标电压设定值到 NVS
 *
 * @param voltage_mv 目标电压，单位 mV
 */
static void voltage_nvs_save(uint16_t voltage_mv)
{
    nvs_handle_t handle;
    if (nvs_open(HW_NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u16(handle, HW_NVS_KEY_VOLTAGE, voltage_mv);
        nvs_commit(handle);
        nvs_close(handle);
    } else {
        ESP_LOGE(TAG, "open nvs failed");
    }
}

/**
 * @brief 从 NVS 读取目标电压设定值
 *
 * @return uint16_t 目标电压，单位 mV；无保存记录时返回 3300
 */
static uint16_t voltage_nvs_load(void)
{
    uint16_t voltage_mv = 3300;
    nvs_handle_t handle;
    if (nvs_open(HW_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        if (nvs_get_u16(handle, HW_NVS_KEY_VOLTAGE, &voltage_mv) != ESP_OK) {
            voltage_mv = 3300;
        }
        nvs_close(handle);
    }
    return voltage_mv;
}

/**
 * @brief 更新 DAC 输出电压（缓冲器 B 侧）
 *
 *
 * @param voltage_mv 目标电压（缓冲器 B 侧），单位 mV（当前未使用）
 */
static void dac_output_update(uint16_t voltage_mv)
{
    (void)voltage_mv;
    //dac_oneshot_output_code(s_dac_handle, (voltage_mv/2)*(255/HW_DAC_VREF_MV));
    // HW_PIN_DAC0设为输出模式，输出高电平
    gpio_set_direction(HW_PIN_DAC0, GPIO_MODE_OUTPUT);
    gpio_set_level(HW_PIN_DAC0, 1);

}

void hardware_init(void)
{
    /* ---- GPIO 初始化：RESET / LED ---- */
    gpio_config_t io_conf = { 0 };
    io_conf.pin_bit_mask = (1ULL << HW_PIN_RESET) | (1ULL << HW_PIN_LED_RUN) |
                           (1ULL << HW_PIN_LED_SPARE);
    /* INPUT_OUTPUT：使能输入回读，否则 gpio_get_level() 恒为 0，LED 无法翻转 */
    io_conf.mode = GPIO_MODE_INPUT_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);

    /* 默认释放目标复位、点亮 RUN LED */
    gpio_set_level(HW_PIN_RESET, 1);
    gpio_set_level(HW_PIN_LED_RUN, 1);
    gpio_set_level(HW_PIN_LED_SPARE, 0);

    // /* ---- DAC 初始化（输出 GPIO4 电压） ---- */
    // dac_oneshot_config_t dac_cfg = {
    //     .gpio_num = HW_PIN_DAC0,
    //     .atten = DAC_ATTEN_DB_0,
    //     .bitwidth = DAC_BITWIDTH_DEFAULT,
    // };
    // ESP_ERROR_CHECK(dac_oneshot_new_unit(&dac_cfg, &s_dac_handle));


    /* ---- ADC 初始化（测量 GPIO42 电压） ---- */
    adc_cali_handle_t adc1_cali_chan0_handle = NULL;
    adc_unit_t adc_unit = ADC_UNIT_1;
    adc_channel_t adc_channel = ADC_CHANNEL_0;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(HW_PIN_ADC0, &adc_unit, &adc_channel));
    s_adc_unit = adc_unit;
    s_adc_channel = adc_channel;

    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = (adc_unit_t)adc_unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        /* ESP32-S31 仅支持 0dB 衰减（SOC_ADC_ATTEN_NUM = 1） */
        .atten = ADC_ATTEN_DB_0,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, s_adc_channel, &chan_cfg));


    /* 校准为可选功能，失败时 hw_target_voltage_measure() 使用线性近似，不能 abort */
    // ESP_ERROR_CHECK(example_adc_calibration_init(ADC_UNIT_1, adc_channel ,ADC_ATTEN_DB_0,
    //                                                        &adc1_cali_chan0_handle));
    
    /* ---- 恢复已保存的目标电压 ---- */
    s_target_voltage_mv = voltage_nvs_load();
    dac_output_update(s_target_voltage_mv);

    ESP_LOGI(TAG, "hardware init done, target voltage=%umV", s_target_voltage_mv);
}

void hw_target_voltage_set(uint16_t voltage_mv)
{
    if (voltage_mv > 5000U) {
        voltage_mv = 5000U; /* DAC 满量程 3.3V，2 倍放大后最大 6.6V */
    }
    s_target_voltage_mv = voltage_mv;
    dac_output_update(voltage_mv);
    voltage_nvs_save(voltage_mv);
}

uint16_t hw_target_voltage_get(void)
{
    return s_target_voltage_mv;
}

uint16_t hw_target_voltage_measure(void)
{
    int raw = 0;
    int acc_mv = 0;

    adc_oneshot_read(s_adc_handle, s_adc_channel, &raw);

    if(adc1_cali_chan0_handle) {
        adc_cali_raw_to_voltage(adc1_cali_chan0_handle, raw, &acc_mv);
    }
    else {

        acc_mv = (2198-raw) * 1000 / 1024;
        ESP_LOGI(TAG, "raw=%d, acc_mv=%d", raw, acc_mv);
    }

    /* ADC 测量点电压 = 缓冲器 B 侧电压 / 4 */
    return (uint16_t)(acc_mv * 4U);
}

void hw_target_reset_set(int level)
{
    gpio_set_level(HW_PIN_RESET, level ? 1 : 0);
}

void hw_run_led_toggle(void)
{
    gpio_set_level(HW_PIN_LED_RUN, !gpio_get_level(HW_PIN_LED_RUN));
}

void hw_run_led_set(int on)
{
    gpio_set_level(HW_PIN_LED_RUN, on ? 1 : 0);
}
