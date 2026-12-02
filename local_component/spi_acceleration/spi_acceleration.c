#include "spi_acceleration.h"
#include "driver/spi_master.h"
#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include <esp_err.h>
#include <esp_log.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
// 日志标签
#define TAG "spi_acceleration"

/** SWD SPI 默认时钟频率 */
#define SWD_SPI_DEFAULT_CLOCK_HZ (1000U * 1000U)

/** SWD SPI 时钟上限（受 RX 设备 CS 方向切换时序裕量限制，对齐 DAPLink 10MHz） */
#define SWD_SPI_MAX_CLOCK_HZ (10U * 1000U * 1000U)

/** JTAG SPI 默认时钟频率 */
#define JTAG_SPI_DEFAULT_CLOCK_HZ (1000U * 1000U)

/** JTAG SPI 单事务字节数（CPU 模式上限 64 字节 = JTAG_SPI_MAX_BITS 位） */
#define JTAG_SPI_MAX_BYTES (JTAG_SPI_MAX_BITS / 8U)

/**
 * @brief SPI2设备句柄
 */
spi_device_handle_t spi2_tx_device = NULL;
spi_device_handle_t spi2_rx_device = NULL;

/**
 * @brief SPI 初始化完成标志
 */
static bool swd_spi_initialized = false;

/**
 * @brief 当前 SWD SPI 时钟频率（Hz），DAP_SWJ_Clock 命令可动态调整
 */
static uint32_t swd_spi_clock_hz = SWD_SPI_DEFAULT_CLOCK_HZ;

/**
 * @brief SPI 发送缓冲区（CPU 传输模式，非 DMA，无需对齐）
 */
static uint8_t swd_spi_tx_buf[64] = {0};

/**
 * @brief SPI 接收缓冲区（CPU 传输模式，非 DMA，无需对齐）
 */
static uint8_t swd_spi_rx_buf[64] = {0};

/**
 * @brief JTAG SPI 初始化完成标志（true 表示当前处于 JTAG 加速模式）
 */
static bool jtag_spi_initialized = false;

/**
 * @brief 当前 JTAG SPI 时钟频率（Hz），DAP_SWJ_Clock 命令可动态调整
 */
static uint32_t jtag_spi_clock_hz = JTAG_SPI_DEFAULT_CLOCK_HZ;

/**
 * @brief SPI2 JTAG 全双工设备句柄（MOSI=TDI / MISO=TDO / SCLK=TCK，无 CS）
 */
static spi_device_handle_t spi2_jtag_device = NULL;

/**
 * @brief SPI3 从机事务描述符（静态复用，每次传输重新填充）
 */
static spi_slave_transaction_t jtag_slave_trans;

/**
 * @brief TMS 帧缓冲：SPI3 从机移位输出内容（LSB 先发）
 */
static uint8_t jtag_tms_buf[JTAG_SPI_MAX_BYTES];

/**
 * @brief TDI 帧缓冲：SPI2 主机 MOSI 输出内容（LSB 先发）
 */
static uint8_t jtag_tdi_buf[JTAG_SPI_MAX_BYTES];

/**
 * @brief TDO 采样缓冲：SPI2 主机 MISO 采样内容（LSB 先发）
 */
static uint8_t jtag_tdo_buf[JTAG_SPI_MAX_BYTES];

/**
 * @brief 按指定时钟频率挂载 SPI2 TX/RX 设备
 *
 * TX 设备无 CS 引脚（输出缓冲器保持使能，主机始终驱动 SWDIO）；
 * RX 设备以 SWDIO_CTL 引脚作为 CS，传输期间硬件自动拉低关闭输出缓冲器，
 * 实现 SWDIO 方向切换。
 *
 * @param clock_hz SPI 时钟频率（Hz）
 * @return esp_err_t 设备挂载结果
 */
static esp_err_t swd_spi_add_devices(uint32_t clock_hz)
{
    esp_err_t ret;
    // 配置SPI2 TX设备参数
    spi_device_interface_config_t dev_tx_config = {
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = (int)clock_hz,  // 由 DAP_SWJ_Clock 经 spi_acc_set_clock_freq 调整
        .command_bits = 0,  // 无命令阶段
        .address_bits = 0,                   // 无地址位
        .mode = 3,                           // SPI模式3（空闲高电平，匹配SWCLK空闲态）
        .spics_io_num = -1,                // 无CS引脚
        .queue_size = 7,                     // 队列大小
        .flags = SPI_DEVICE_BIT_LSBFIRST | SPI_DEVICE_NO_DUMMY,                          // 无特殊标志
        .pre_cb = NULL,                      // 无预回调
        .post_cb = NULL,                     // 无后回调
    };

    // 添加SPI2 TX设备
    ret = spi_bus_add_device(SPI2_HOST, &dev_tx_config, &spi2_tx_device);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI2 TX设备添加失败: %d", ret);
        return ret;
    }
    // 配置SPI2 RX设备参数
    spi_device_interface_config_t dev_rx_config = {
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = (int)clock_hz,  // 由 DAP_SWJ_Clock 经 spi_acc_set_clock_freq 调整
        .command_bits = 0,  // 无命令阶段
        .address_bits = 0,                   // 无地址位
        .mode = 3,                           // SPI模式3（空闲高电平，匹配SWCLK空闲态）
        .spics_io_num = SWD_TX_SWDIO_CTL_PIN,                // CS引脚（兼作SWDIO方向切换）
        .queue_size = 7,                     // 队列大小
        .flags = SPI_DEVICE_BIT_LSBFIRST | SPI_DEVICE_NO_DUMMY,                          // 无特殊标志
        .pre_cb = NULL,                      // 无预回调
        .post_cb = NULL,                     // 无后回调
    };

    // 添加SPI2 RX设备
    ret = spi_bus_add_device(SPI2_HOST, &dev_rx_config, &spi2_rx_device);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI2 RX设备添加失败: %d", ret);
        return ret;
    }
    return ESP_OK;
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
        return;
    }
    // 按当前配置频率挂载 TX/RX 设备（频率可由 DAP_SWJ_Clock 经 spi_acc_set_clock_freq 调整）
    ret = swd_spi_add_devices(swd_spi_clock_hz);
    if (ret != ESP_OK) {
        return;
    }
    // 初始化完成标志置位并打印确认（成功后 GPIO11/12/16 由 SPI 外设接管）
    swd_spi_initialized = true;
    ESP_LOGI(TAG, "SWD SPI初始化完成 TX:%p RX:%p @%uHz", spi2_tx_device, spi2_rx_device, (unsigned)swd_spi_clock_hz);
}

void spi_acc_swd_deinit(void)
{
    if (spi2_tx_device) {
        spi_bus_remove_device(spi2_tx_device);
        spi2_tx_device = NULL;
    }
    if (spi2_rx_device) {
        spi_bus_remove_device(spi2_rx_device);
        spi2_rx_device = NULL;
    }
    spi_bus_free(SPI2_HOST);
    // 清除初始化标志，允许切换端口模式后重新初始化
    swd_spi_initialized = false;
    ESP_LOGI(TAG, "SWD SPI资源释放完成");
}

/**
 * @brief 按指定时钟频率挂载 SPI2 JTAG 全双工设备
 *
 * JTAG 无方向切换：TDI 常驱动（无 CS 引脚）、TDO 常输入，单个
 * 全双工设备即可完成数据扫描；模式 3（空闲高电平）下事务首个 TCK
 * 沿为下降沿（输出沿），与 JTAG TDI/TMS 更新时序天然对齐，主从均
 * LSB 先发，免位序反转。
 *
 * @param clock_hz SPI 时钟频率（Hz）
 * @return esp_err_t 设备挂载结果
 */
static esp_err_t jtag_spi_add_device(uint32_t clock_hz)
{
    spi_device_interface_config_t dev_config = {
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = (int)clock_hz,     // 由 DAP_SWJ_Clock 经 spi_acc_set_clock_freq 调整
        .command_bits = 0,                   // 无命令阶段
        .address_bits = 0,                   // 无地址位
        .mode = 3,                           // 模式 3（空闲高电平，首个 TCK 沿为下降沿=输出沿），与 SWD 主机一致
        .spics_io_num = -1,                  // 无 CS：TDI 常驱动
        .queue_size = 1,                     // DAP 命令串行处理，单事务即可
        .flags = SPI_DEVICE_BIT_LSBFIRST | SPI_DEVICE_NO_DUMMY,  // LSB 先发 + 禁止 dummy 位
        .pre_cb = NULL,
        .post_cb = NULL,
    };
    return spi_bus_add_device(SPI2_HOST, &dev_config, &spi2_jtag_device);
}

void spi_acc_jtag_init(void)
{
    esp_err_t ret = ESP_OK;
    // 防止重复初始化导致总线占用错误
    if (jtag_spi_initialized) {
        return;
    }
    // GPIO14（RX_TMS）仅设输入不使用；GPIO11（TMS 缓冲器使能）固定输出高电平，缓冲器常开
    gpio_set_direction(JTAG_RX_TMS_PIN, GPIO_MODE_INPUT);
    gpio_set_direction(JTAG_TX_TMS_CTL_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(JTAG_TX_TMS_CTL_PIN, 1);
    // 配置 SPI2 主机总线参数：MOSI=TDI / MISO=TDO / SCLK=TCK
    spi_bus_config_t spi2_bus_config = {
        .mosi_io_num = JTAG_TX_TDI_PIN,
        .miso_io_num = JTAG_RX_TDO_PIN,
        .sclk_io_num = JTAG_TX_TCK_PIN,
        .quadwp_io_num = -1,  // 不使用
        .quadhd_io_num = -1,  // 不使用
        .max_transfer_sz = 64,
    };
    // 禁用 DMA（SPI_DMA_DISABLED）：CPU 模式支持非整字节位长度传输，缓冲区无 DMA 对齐限制
    ret = spi_bus_initialize(SPI2_HOST, &spi2_bus_config, SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "JTAG总线SPI2初始化失败: %d", ret);
        return;
    }
    // 按当前配置频率挂载全双工设备
    ret = jtag_spi_add_device(jtag_spi_clock_hz);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "JTAG SPI2设备挂载失败: %d", ret);
        spi_bus_free(SPI2_HOST);
        return;
    }
    // 配置 SPI3 从机总线参数：MISO=TMS / SCLK=TCK 外部回环输入（GPIO16 短接 GPIO17）
    spi_bus_config_t spi3_bus_config = {
        .mosi_io_num = -1,                  // 不使用
        .miso_io_num = JTAG_TX_TMS_PIN,
        .sclk_io_num = JTAG_RX_TCK_PIN,
        .quadwp_io_num = -1,                // 不使用
        .quadhd_io_num = -1,                // 不使用
        .max_transfer_sz = 64,
    };
    spi_slave_interface_config_t slvcfg = {
        .mode = 3,                          // 模式 3，与主机严格一致（空闲高，首个沿为下降沿输出 TMS）
        .spics_io_num = -1,                 // 无 CS：事务按预排位长由硬件位计数自动结束
        .queue_size = 1,                    // 单事务在途，主从严格交替
        .flags = SPI_SLAVE_BIT_LSBFIRST,    // LSB 先发，与主机及 CMSIS-DAP 打包一致
        .post_setup_cb = NULL,              // 模式 3 首个下降沿即移位输出 TMS bit0，无需武装握手
        .post_trans_cb = NULL,              // 无需完成回调（get_trans_result 同步回收）
    };
    // 禁用 DMA（SPI_DMA_DISABLED）：CPU 模式支持非整字节位长度传输，缓冲区无 DMA 对齐限制
    ret = spi_slave_initialize(SPI3_HOST, &spi3_bus_config, &slvcfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "JTAG总线SPI3初始化失败: %d", ret);
        spi_bus_remove_device(spi2_jtag_device);
        spi2_jtag_device = NULL;
        spi_bus_free(SPI2_HOST);
        return;
    }
    // 初始化完成标志置位并打印确认（成功后 GPIO16/18/15/12/17 由 SPI 外设接管）
    jtag_spi_initialized = true;
    ESP_LOGI(TAG, "JTAG SPI初始化完成 主机:%p 从机mode3 @%uHz", spi2_jtag_device, (unsigned)jtag_spi_clock_hz);
}

void spi_acc_jtag_deinit(void)
{
    // 未初始化直接返回（配合 PORT_OFF / 模式切换成对调用）
    if (!jtag_spi_initialized) {
        return;
    }
    // 每次传输均同步回收从机事务，此处队列为空，可直接释放
    if (spi2_jtag_device) {
        spi_bus_remove_device(spi2_jtag_device);
        spi2_jtag_device = NULL;
    }
    spi_slave_free(SPI3_HOST);
    spi_bus_free(SPI2_HOST);
    // 清除初始化标志，允许切换端口模式后重新初始化
    jtag_spi_initialized = false;
    ESP_LOGI(TAG, "JTAG SPI资源释放完成");
}

/**
 * @brief SPI 方式执行任意位数的 JTAG 序列（TDI/TMS 同步移位，TDO 同步采样）
 *
 * 主从事务位长严格相等（本方案成败关键）：从机先入队等长 TMS 事务，
 * 随后启动 SPI2 主机全双工事务产生 N 个 TCK 并回写 TDO。主从均为
 * 模式 3（空闲高电平），事务首个 TCK 沿为下降沿（输出沿）：TMS bit0
 * 于该沿即被移位输出，早于首个上升沿（采样沿），无需从机武装握手。
 *
 * @param bits 位数据位数（1 ~ JTAG_SPI_MAX_BITS）
 * @param tms  TMS 位流（LSB 先发），NULL 等价全 0
 * @param tdi  TDI 位流（LSB 先发），NULL 发送全 0
 * @param tdo  TDO 采样输出（LSB 先发），NULL 不采样
 * @return esp_err_t 传输结果
 */
esp_err_t spi_acc_jtag_xfer(uint32_t bits, const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo)
{
    // 参数与状态检查
    if (!jtag_spi_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (bits == 0U || bits > JTAG_SPI_MAX_BITS) {
        return ESP_ERR_INVALID_ARG;
    }
    uint32_t bytes = (bits + 7U) / 8U;

    // 组主机帧：TDI（NULL 发送全 0）
    if (tdi != NULL) {
        memcpy(jtag_tdi_buf, tdi, bytes);
    } else {
        memset(jtag_tdi_buf, 0, bytes);
    }
    // 组从机帧：TMS（NULL 等价全 0，移位段常规用法）
    if (tms != NULL) {
        memcpy(jtag_tms_buf, tms, bytes);
    } else {
        memset(jtag_tms_buf, 0, bytes);
    }

    // 从机先入队等长 TMS 事务（位长必须与主机事务严格相等）
    memset(&jtag_slave_trans, 0, sizeof(jtag_slave_trans));
    jtag_slave_trans.length = bits;              // 总位长（TX/RX 同长，即 TCK 脉冲数）
    jtag_slave_trans.tx_buffer = jtag_tms_buf;   // 从机移位输出 TMS
    jtag_slave_trans.rx_buffer = NULL;           // 从机不采样
    jtag_slave_trans.user = NULL;
    esp_err_t ret = spi_slave_queue_trans(SPI3_HOST, &jtag_slave_trans, portMAX_DELAY);
    if (ret != ESP_OK) {
        return ret;
    }

    // 主机全双工事务：产生 N 个 TCK，MOSI 发送 TDI，MISO 采样 TDO
    // （模式 3 下事务首个 TCK 沿为下降沿=输出沿：TMS bit0 于该沿移位输出，
    //   首个上升沿采样沿在半个周期之后，TMS 就绪无需额外握手）
    spi_transaction_t master_trans = {
        .length = bits,
        .rxlength = (tdo != NULL) ? bits : 0,
        .tx_buffer = jtag_tdi_buf,
        .rx_buffer = (tdo != NULL) ? jtag_tdo_buf : NULL,
        .user = NULL,
    };
    ret = spi_device_polling_transmit(spi2_jtag_device, &master_trans);
    if (ret != ESP_OK) {
        // 主机事务失败：从机事务已被时钟沿启动则已完成，超时兜底回收
        spi_slave_transaction_t *done = NULL;
        (void)spi_slave_get_trans_result(SPI3_HOST, &done, pdMS_TO_TICKS(100));
        return ret;
    }

    // 回收从机事务结果（无 CS 从机收满 N 位后自动结束）
    spi_slave_transaction_t *rtrans = NULL;
    ret = spi_slave_get_trans_result(SPI3_HOST, &rtrans, portMAX_DELAY);
    if (ret != ESP_OK) {
        return ret;
    }

    // 回写 TDO 采样（LSB 先发格式）
    if (tdo != NULL) {
        memcpy(tdo, jtag_tdo_buf, bytes);
    }
    return ESP_OK;
}

/**
 * @brief 设置 SWD/JTAG SPI 时钟频率
 *
 * 由 CMSIS-DAP 的 DAP_SWJ_Clock 命令（经 Set_Clock_Delay）自动调用：
 * - 频率同时记录到两种模式，各模式 init 时按记录值挂载设备生效；
 * - 当前激活模式（SWD 或 JTAG）总线已初始化时先移除设备再按新频率
 *   重新挂载（ESP-IDF 不支持运行中修改已挂载设备的时钟）；
 * - SPI3 从机无分频器（时钟由主机经 TCK 回环提供），无需任何配置。
 *
 * @param hz 目标时钟频率（Hz），0 为非法值将被忽略，超过上限会被限幅
 */
void spi_acc_set_clock_freq(uint32_t hz)
{
    // 非法频率直接忽略（DAP_SWJ_Clock 已过滤 0，此处兜底）
    if (hz == 0U) {
        ESP_LOGW(TAG, "忽略非法时钟频率 0Hz");
        return;
    }
    // 限幅：受 RX 设备 CS 方向切换 / TDO 输入路径时序裕量约束
    if (hz > SWD_SPI_MAX_CLOCK_HZ) {
        ESP_LOGW(TAG, "请求频率 %uHz 超出上限，限幅至 %uHz", (unsigned)hz, (unsigned)SWD_SPI_MAX_CLOCK_HZ);
        hz = SWD_SPI_MAX_CLOCK_HZ;
    }
    // 频率记录到两种模式，未激活模式在 init 时按此值挂载
    swd_spi_clock_hz = hz;
    jtag_spi_clock_hz = hz;
    // SWD 模式激活：移除设备后按新频率重新挂载（DAP 命令串行处理，无并发传输）
    if (swd_spi_initialized) {
        spi_bus_remove_device(spi2_tx_device);
        spi2_tx_device = NULL;
        spi_bus_remove_device(spi2_rx_device);
        spi2_rx_device = NULL;
        if (swd_spi_add_devices(hz) != ESP_OK) {
            ESP_LOGE(TAG, "SWD SPI时钟切换至 %uHz 失败", (unsigned)hz);
            return;
        }
    }
    // JTAG 模式激活：移除设备后按新频率重新挂载全双工设备
    if (jtag_spi_initialized) {
        spi_bus_remove_device(spi2_jtag_device);
        spi2_jtag_device = NULL;
        if (jtag_spi_add_device(hz) != ESP_OK) {
            ESP_LOGE(TAG, "JTAG SPI时钟切换至 %uHz 失败", (unsigned)hz);
            return;
        }
    }
    ESP_LOGI(TAG, "SPI时钟已切换至 %uHz", (unsigned)hz);
}

esp_err_t spi_acc_swd_write(uint32_t bits, const uint8_t *data)
{


    // 组装事务：length 单位为位，可发送任意位数
    spi_transaction_t transaction = {
        .length = bits,
        .rxlength = 0,
        .tx_buffer = data,
        .rx_buffer = NULL,
    };

    // TX 设备无 CS：缓冲器保持使能，主机驱动 SWDIO
    esp_err_t ret = spi_device_polling_transmit(spi2_tx_device, &transaction);
    return ret;
}


esp_err_t spi_acc_swd_read(uint32_t bits, uint8_t *data)
{

    // 组装事务：length 单位为位，可读取任意位数
    spi_transaction_t transaction = {
        .length = bits,
        .rxlength = bits,
        .tx_buffer = NULL,
        .rx_buffer = data,
    };

    // RX 设备 CS 引脚：传输期间自动拉低关闭输出缓冲器，结束后恢复使能
    esp_err_t ret = spi_device_polling_transmit(spi2_rx_device, &transaction);
    return ret;
}