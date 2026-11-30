#include "spi_acceleration.h"
#include "driver/spi_master.h"

// 日志标签
#define TAG "spi_acceleration"

/**
 * @brief SPI2设备句柄
 */
spi_device_handle_t spi2_device_tx = NULL;



void spi_acc_swd_init(void)
{
    esp_err_t ret = ESP_OK;
    // 配置SPI总线参数
    spi_bus_config_t bus_config = {
        .mosi_io_num = SWD_TX_SWDIO_PIN,
        .miso_io_num = SWD_RX_SWDIO_PIN,
        .sclk_io_num = SWD_TX_SWCLK_PIN,
        .quadwp_io_num = -1,  // 不使用
        .quadhd_io_num = -1,  // 不使用
        .max_transfer_sz = SPI2_MAX_TRANSFER_SIZE,
    };
    ret = spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SWD总线初始化失败: %d", ret);
        return ret;
    }
    // 配置SPI设备参数
    spi_device_interface_config_t dev_config = {
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = 10 * 1000 * 1000,  // 20MHz
        .address_bits = 0,                   // 无地址位
        .mode = 0,                           // SPI模式0
        .spics_io_num = SPI2_CS_PIN,         // CS引脚
        .queue_size = 7,                     // 队列大小
        .flags = 0,                          // 无特殊标志
        .pre_cb = NULL,                      // 无预回调
        .post_cb = NULL,                     // 无后回调
    };
    
    // 添加SPI设备
    ret = spi_bus_add_device(SPI2_HOST, &dev_config, &spi2_device);
    if (ret != ESP_OK) {
        printf("SPI2设备添加失败: %d\n", ret);
        return ret;
    }

}




