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
 * @brief SWD 位序反转查表法静态表
 *
 * SWD 协议 LSB 先发，ESP32 SPI 硬件 MSB 先发，
 * 下表[索引]即为该字节按 LSB→MSB 反转后可直接交给 SPI 的 8 位数据。
 */
static const uint8_t swd_bit_reverse_table[256] = {
    0x00, 0x80, 0x40, 0xC0, 0x20, 0xA0, 0x60, 0xE0,
    0x10, 0x90, 0x50, 0xD0, 0x30, 0xB0, 0x70, 0xF0,
    0x08, 0x88, 0x48, 0xC8, 0x28, 0xA8, 0x68, 0xE8,
    0x18, 0x98, 0x58, 0xD8, 0x38, 0xB8, 0x78, 0xF8,
    0x04, 0x84, 0x44, 0xC4, 0x24, 0xA4, 0x64, 0xE4,
    0x14, 0x94, 0x54, 0xD4, 0x34, 0xB4, 0x74, 0xF4,
    0x0C, 0x8C, 0x4C, 0xCC, 0x2C, 0xAC, 0x6C, 0xEC,
    0x1C, 0x9C, 0x5C, 0xDC, 0x3C, 0xBC, 0x7C, 0xFC,
    0x02, 0x82, 0x42, 0xC2, 0x22, 0xA2, 0x62, 0xE2,
    0x12, 0x92, 0x52, 0xD2, 0x32, 0xB2, 0x72, 0xF2,
    0x0A, 0x8A, 0x4A, 0xCA, 0x2A, 0xAA, 0x6A, 0xEA,
    0x1A, 0x9A, 0x5A, 0xDA, 0x3A, 0xBA, 0x7A, 0xFA,
    0x06, 0x86, 0x46, 0xC6, 0x26, 0xA6, 0x66, 0xE6,
    0x16, 0x96, 0x56, 0xD6, 0x36, 0xB6, 0x76, 0xF6,
    0x0E, 0x8E, 0x4E, 0xCE, 0x2E, 0xAE, 0x6E, 0xEE,
    0x1E, 0x9E, 0x5E, 0xDE, 0x3E, 0xBE, 0x7E, 0xFE,
    0x01, 0x81, 0x41, 0xC1, 0x21, 0xA1, 0x61, 0xE1,
    0x11, 0x91, 0x51, 0xD1, 0x31, 0xB1, 0x71, 0xF1,
    0x09, 0x89, 0x49, 0xC9, 0x29, 0xA9, 0x69, 0xE9,
    0x19, 0x99, 0x59, 0xD9, 0x39, 0xB9, 0x79, 0xF9,
    0x05, 0x85, 0x45, 0xC5, 0x25, 0xA5, 0x65, 0xE5,
    0x15, 0x95, 0x55, 0xD5, 0x35, 0xB5, 0x75, 0xF5,
    0x0D, 0x8D, 0x4D, 0xCD, 0x2D, 0xAD, 0x6D, 0xED,
    0x1D, 0x9D, 0x5D, 0xDD, 0x3D, 0xBD, 0x7D, 0xFD,
    0x03, 0x83, 0x43, 0xC3, 0x23, 0xA3, 0x63, 0xE3,
    0x13, 0x93, 0x53, 0xD3, 0x33, 0xB3, 0x73, 0xF3,
    0x0B, 0x8B, 0x4B, 0xCB, 0x2B, 0xAB, 0x6B, 0xEB,
    0x1B, 0x9B, 0x5B, 0xDB, 0x3B, 0xBB, 0x7B, 0xFB,
    0x07, 0x87, 0x47, 0xC7, 0x27, 0xA7, 0x67, 0xE7,
    0x17, 0x97, 0x57, 0xD7, 0x37, 0xB7, 0x77, 0xF7,
    0x0F, 0x8F, 0x4F, 0xCF, 0x2F, 0xAF, 0x6F, 0xEF,
    0x1F, 0x9F, 0x5F, 0xDF, 0x3F, 0xBF, 0x7F, 0xFF,
};

/**
 * @brief SPI 发送缓冲区（CPU 传输模式，非 DMA，无需对齐）
 */
static uint8_t swd_spi_tx_buf[64] = {0};

/**
 * @brief SPI 接收缓冲区（CPU 传输模式，非 DMA，无需对齐）
 */
static uint8_t swd_spi_rx_buf[64] = {0};


/**
 * @brief 查表法字节位反转（LSB → MSB）
 *
 * @param byte 原始字节
 * @return uint8_t 位反转后的 8 位数据
 */
static inline uint8_t swd_bit_reverse(uint8_t byte)
{
    return swd_bit_reverse_table[byte];
}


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
        .clock_speed_hz = 1 * 1000 * 1000,  // 1MHz（固定时钟，暂不支持 DAP_SWJ_Clock 调速）
        .address_bits = 0,                   // 无地址位
        .mode = 3,                           // SPI模式0
        //.spics_io_num = NULL,                // 无CS引脚
        .queue_size = 7,                     // 队列大小
        .flags = 0,                          // 无特殊标志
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
        .clock_speed_hz = 1 * 1000 * 1000,  // 1MHz（固定时钟，暂不支持 DAP_SWJ_Clock 调速）
        .address_bits = 0,                   // 无地址位
        .mode = 3,                           // SPI模式0
        .spics_io_num = SWD_TX_SWDIO_CTL_PIN,                // CS引脚（兼作SWDIO方向切换）
        .queue_size = 7,                     // 队列大小
        .flags = 0,                          // 无特殊标志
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
    // 计算字节个数（向上取整）
    uint32_t byte_count = (bits + 7U) / 8U;
    // 逐字节查表反转后填入 DMA 发送缓冲区
    for (uint32_t i = 0U; i < byte_count; i++) {
        swd_spi_tx_buf[i] = swd_bit_reverse(data[i]);
    }
    // 组装事务：length 单位为位，可发送任意位数
    spi_transaction_t transaction = {
        .length = bits,
        .tx_buffer = swd_spi_tx_buf,
        //.rx_buffer = NULL,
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
    // 计算字节个数（向上取整）
    uint32_t byte_count = (bits + 7U) / 8U;
    // 发送方向填 0（目标驱动阶段 MOSI 电平被缓冲器隔离，无实际影响）
    for (uint32_t i = 0U; i < byte_count; i++) {
        swd_spi_tx_buf[i] = 0x00U;
    }
    // 组装事务：length 单位为位，可读取任意位数
    spi_transaction_t transaction = {
        .length = bits,
        //.tx_buffer = swd_spi_tx_buf,
        .rx_buffer = swd_spi_rx_buf,
    };

    // RX 设备 CS 引脚：传输期间自动拉低关闭输出缓冲器，结束后恢复使能
    esp_err_t ret = spi_device_transmit(spi2_rx_device, &transaction);
    if (ret != ESP_OK) {
        return ret;
    }
    // 反转回 LSB 先发格式写回目标缓冲区
    for (uint32_t i = 0U; i < byte_count; i++) {
        data[i] = swd_bit_reverse(swd_spi_rx_buf[i]);
    }
    // 非 8 倍数位数：清除最后一字节的多余高位，避免垃圾位进入上层应答
    uint32_t tail_bits = bits & 7U;
    if (tail_bits != 0U) {
        data[byte_count - 1U] &= (uint8_t)((1U << tail_bits) - 1U);
    }
    return ESP_OK;
}


esp_err_t spi_acc_swd_xfer(uint32_t bits, const uint8_t *tx_data, uint8_t *rx_data)
{
    // 参数检查：位数合法性
    if ((bits == 0U) || (bits > SWD_SPI_MAX_BITS)) {
        return ESP_ERR_INVALID_ARG;
    }
    // 首次调用时懒加载初始化 SPI 总线与设备
    swd_spi_ensure_init();
    // 计算字节个数（向上取整）
    uint32_t byte_count = (bits + 7U) / 8U;
    // 发送数据查表反转填入 DMA 缓冲区（NULL 时发送全 0）
    for (uint32_t i = 0U; i < byte_count; i++) {
        swd_spi_tx_buf[i] = (tx_data != NULL) ? swd_bit_reverse(tx_data[i]) : 0x00U;
    }
    // 组装事务：length 单位为位，全双工传输
    spi_transaction_t transaction = {
        .length = bits,
        .tx_buffer = swd_spi_tx_buf,
        .rx_buffer = (rx_data != NULL) ? swd_spi_rx_buf : NULL,
    };

    // RX 设备 CS 引脚自动控制 SWDIO 方向
    esp_err_t ret = spi_device_transmit(spi2_rx_device, &transaction);
    if ((ret != ESP_OK) || (rx_data == NULL)) {
        return ret;
    }
    // 反转回 LSB 先发格式写回目标缓冲区
    for (uint32_t i = 0U; i < byte_count; i++) {
        rx_data[i] = swd_bit_reverse(swd_spi_rx_buf[i]);
    }
    // 非 8 倍数位数：清除最后一字节的多余高位
    uint32_t tail_bits = bits & 7U;
    if (tail_bits != 0U) {
        rx_data[byte_count - 1U] &= (uint8_t)((1U << tail_bits) - 1U);
    }
    return ESP_OK;
}
