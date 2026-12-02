#include "spi_acceleration.h"
#include "driver/spi_master.h"
#include <esp_err.h>
#include <esp_log.h>
#include <stdbool.h>
// 日志标签
#define TAG "spi_acceleration"

/**
 * @brief SWD SPI 初始化标志（懒加载：首次传输前自动初始化）
 */
static bool swd_spi_initialized = false;

/**
 * @brief SPI2设备句柄
 */
spi_device_handle_t spi2_tx_device = NULL;
spi_device_handle_t spi2_rx_device = NULL;

/**
 * @brief SPI 发送缓冲区（CPU 传输模式，非 DMA，无需对齐）
 */
static uint8_t swd_spi_tx_buf[64] = {0};

/**
 * @brief SPI 接收缓冲区（CPU 传输模式，非 DMA，无需对齐）
 */
static uint8_t swd_spi_rx_buf[64] = {0};



/**
 * @brief SWD SPI 懒加载初始化（首次传输前自动调用）
 */
static void swd_spi_ensure_init(void)
{
    if (!swd_spi_initialized) {
        spi_acc_swd_init();
        swd_spi_initialized = true;
    }
}


void spi_acc_swd_init(void)
{
    esp_err_t ret = ESP_OK;
    // 防止重复初始化导致总线占用错误
    if (swd_spi_initialized) {
        return;
    }
    // 配置SPI总线参数
    spi_bus_config_t bus_config = {
        .mosi_io_num = SWD_TX_SWDIO_PIN,
        .miso_io_num = SWD_RX_SWDIO_PIN,
        .sclk_io_num = SWD_TX_SWCLK_PIN,
        .quadwp_io_num = -1,  // 不使用
        .quadhd_io_num = -1,  // 不使用
        .max_transfer_sz = 64,
    };
    // 禁用 DMA（SPI_DMA_DISABLED）：CPU 模式支持非整字节位长度传输，缓冲区无 DMA 对齐限制
    ret = spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SWD总线初始化失败: %d", ret);
    }
    // 配置SPI2 TX设备参数
    spi_device_interface_config_t dev_tx_config = {
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = 1000 * 1000,  // 1MHz（固定时钟，暂不支持 DAP_SWJ_Clock 调速）
        .command_bits = 0,  // 无命令阶段
        .address_bits = 0,                   // 无地址位
        .mode = 3,                           // SPI模式0
        .spics_io_num = -1,                // 无CS引脚
        .queue_size = 7,                     // 队列大小
        .flags = SPI_DEVICE_BIT_LSBFIRST | SPI_DEVICE_NO_DUMMY,                          // 无特殊标志
        .pre_cb = NULL,                      // 无预回调
        .post_cb = NULL,                     // 无后回调
    };

    // 添加SPI2 TX设备
    ret = spi_bus_add_device(SPI2_HOST, &dev_tx_config, &spi2_tx_device);
    if (ret != ESP_OK) {
        printf("SPI2 TX设备添加失败: %d\n", ret);
    }
    // 配置SPI2 RX设备参数
    spi_device_interface_config_t dev_rx_config = {
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = 1000 * 1000,  // 1MHz（固定时钟，暂不支持 DAP_SWJ_Clock 调速）
        .command_bits = 0,  // 无命令阶段
        .address_bits = 0,                   // 无地址位
        .mode = 3,                           // SPI模式0
        .spics_io_num = SWD_TX_SWDIO_CTL_PIN,                // CS引脚（兼作SWDIO方向切换）
        .queue_size = 7,                     // 队列大小
        .flags = SPI_DEVICE_BIT_LSBFIRST | SPI_DEVICE_NO_DUMMY,                          // 无特殊标志
        .pre_cb = NULL,                      // 无预回调
        .post_cb = NULL,                     // 无后回调
    };

    // 添加SPI2 RX设备
    ret = spi_bus_add_device(SPI2_HOST, &dev_rx_config, &spi2_rx_device);
    if (ret != ESP_OK) {
        printf("SPI2 RX设备添加失败: %d\n", ret);
    }
    // 初始化完成标志置位并打印确认（成功后 GPIO11/12/16 由 SPI 外设接管）
    swd_spi_initialized = true;
    ESP_LOGI(TAG, "SWD SPI初始化完成 TX:%p RX:%p", spi2_tx_device, spi2_rx_device);
}


esp_err_t spi_acc_swd_write(uint32_t bits, const uint8_t *data)
{
    // 参数检查：位数合法性
    if ((bits == 0U) || (bits > SWD_SPI_MAX_BITS) || (data == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    // 首次调用时懒加载初始化 SPI 总线与设备
    swd_spi_ensure_init();
    // 组装事务：length 单位为位，可发送任意位数
    spi_transaction_t transaction = {
        .length = bits,
        .rxlength = 0,
        .tx_buffer = data,
        .rx_buffer = NULL,
    };
    esp_err_t ret;

    // TX 设备无 CS：缓冲器保持使能，主机驱动 SWDIO
    ret = spi_device_transmit(spi2_tx_device, &transaction);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SWD写入失败: %d (%u位)", ret, (unsigned)bits);
    }
    return ret;
}


esp_err_t spi_acc_swd_read(uint32_t bits, uint8_t *data)
{
    // 参数检查：位数合法性
    if ((bits == 0U) || (bits > SWD_SPI_MAX_BITS) || (data == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    // 首次调用时懒加载初始化 SPI 总线与设备
    swd_spi_ensure_init();
    // 组装事务：length 单位为位，可读取任意位数
    spi_transaction_t transaction = {
        .length = bits,
        .rxlength = bits,
        .tx_buffer = NULL,
        .rx_buffer = data,
    };

    // RX 设备 CS 引脚：传输期间自动拉低关闭输出缓冲器，结束后恢复使能
    esp_err_t ret = spi_device_transmit(spi2_rx_device, &transaction);
    if (ret != ESP_OK) {
        return ret;
    }

    return ESP_OK;
}