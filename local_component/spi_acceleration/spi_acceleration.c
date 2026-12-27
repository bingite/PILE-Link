#include "spi_acceleration.h"
#include "driver/spi_master.h"
#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "hal/spi_ll.h"
#include "soc/spi_periph.h"
#include "esp_attr.h"
#include "esp_clk_tree.h"
#include "esp_private/esp_clk_tree_common.h"
#include "esp_private/periph_ctrl.h"
#include <esp_err.h>
#include <esp_log.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
// 日志标签
#define TAG "spi_acceleration"

/** SWD SPI 默认时钟频率 */
#define SWD_SPI_DEFAULT_CLOCK_HZ (1000U * 1000U)

/** SWD SPI 时钟上限（支持 16MHz 及以上标准 mode-0 对齐，最高 20MHz） */
#define SWD_SPI_MAX_CLOCK_HZ (40U * 1000U * 1000U)

/** SWD SPI 标准 mode-0 RX 对齐的最小实际时钟频率 */
#define SWD_SPI_STANDARD_ALIGNMENT_MIN_HZ (16U * 1000U * 1000U)

/** SWD SPI 外设功能时钟（ESP32-S31 BBPLL 480MHz / 6 = 80MHz） */
#define SWD_SPI_PERIPH_CLOCK_HZ (80U * 1000U * 1000U)

/** JTAG SPI 默认时钟频率 */
#define JTAG_SPI_DEFAULT_CLOCK_HZ (1000U * 1000U)

/** JTAG SPI 时钟上限（受 TDO 输入路径时序裕量限制） */
#define JTAG_SPI_MAX_CLOCK_HZ (10U * 1000U * 1000U)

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
 * @brief 当前 SWD SPI 实际时钟频率（Hz），由 SPI 主机驱动根据分频器计算
 */
static uint32_t swd_spi_actual_clock_hz = SWD_SPI_DEFAULT_CLOCK_HZ;

/**
 * @brief SWD 快速事务通道状态：为 true 时绕过 IDF 事务层直接操作 SPI2 寄存器
 */
static bool swd_spi_fast_ready = false;

/**
 * @brief LL 直接切频使用的时钟源频率与进入外设前的预分频值（首次切频时解析缓存）
 */
static uint32_t swd_spi_ll_source_hz = 0U;
static uint32_t swd_spi_ll_pre_div = 0U;

/**
 * @brief TX/RX 设备对应的硬件 CS 通道号（由设备配置阶段读取）
 */
static int swd_tx_cs_id = -1;
static int swd_rx_cs_id = -1;

/**
 * @brief 事务完成位已置起但命令仍未空闲的次数（调试用）
 */
static volatile uint32_t swd_spi_post_done_busy_count = 0U;


/**
 * @brief JTAG SPI 初始化完成标志（true 表示当前处于 JTAG 加速模式）
 */
static bool jtag_spi_initialized = false;

/**
 * @brief 当前 JTAG SPI 时钟频率（Hz），DAP_SWJ_Clock 命令可动态调整
 */
static uint32_t jtag_spi_clock_hz = JTAG_SPI_DEFAULT_CLOCK_HZ;

/**
 * @brief 当前 JTAG SPI 实际时钟频率（Hz）
 */
static uint32_t jtag_spi_actual_clock_hz = JTAG_SPI_DEFAULT_CLOCK_HZ;

/**
 * @brief JTAG 快速事务通道状态：为 true 时绕过 IDF 事务层直接操作 SPI2 寄存器
 */
static bool jtag_spi_fast_ready = false;

/**
 * @brief JTAG 主机设备对应的硬件 CS 通道号
 */
static int jtag_spi_cs_id = -1;

/**
 * @brief JTAG 事务完成位已置起但命令仍未空闲的次数（调试用）
 */
static volatile uint32_t jtag_spi_post_done_busy_count = 0U;

/**
 * @brief SPI2 JTAG 全双工设备句柄（MOSI=TDI / MISO=TDO / SCLK=TCK / CS=GPIO20）
 */
static spi_device_handle_t spi2_jtag_device = NULL;

/**
 * @brief SPI3 从机事务描述符（静态复用，每次传输重新填充）
 */
static spi_slave_transaction_t jtag_slave_trans;



/**
 * @brief 读取当前 SPI2 选中的硬件 CS 通道号
 */
static int swd_spi_current_cs_id(spi_dev_t *hw)
{
    if (!hw->misc.cs0_dis) {
        return 0;
    }
    if (!hw->misc.cs1_dis) {
        return 1;
    }
    if (!hw->misc.cs2_dis) {
        return 2;
    }
    if (!hw->misc.cs3_dis) {
        return 3;
    }
    if (!hw->misc.cs4_dis) {
        return 4;
    }
    if (!hw->misc.cs5_dis) {
        return 5;
    }
    return -1;
}

/**
 * @brief 直接访问 SPI2 硬件 FIFO（ESP32-S31 的 FIFO 寄存器为联合体字段）
 */
static __always_inline void swd_spi_fifo_write(spi_dev_t *hw, uint32_t index, uint32_t value)
{
#ifdef CONFIG_IDF_TARGET_ESP32S31
    hw->data_buf[index].buf = value;
#else
    hw->data_buf[index] = value;
#endif
}

static __always_inline uint32_t swd_spi_fifo_read(spi_dev_t *hw, uint32_t index)
{
#ifdef CONFIG_IDF_TARGET_ESP32S31
    return hw->data_buf[index].buf;
#else
    return hw->data_buf[index];
#endif
}

/**
 * @brief 解析并缓存 LL 直接切频所需的时钟源频率与预分频
 *
 * 参考项目与 ESP-IDF 在 S31 上均将 SPI 功能时钟设为 80MHz（BBPLL/6）；
 * PILE-Link 保持自身 IDF 外设初始化与 GPIO 路由配置，仅用 LL 更新分频。
 */
static esp_err_t swd_spi_prepare_clock_params(void)
{
    if (swd_spi_ll_pre_div != 0U) {
        return ESP_OK;
    }

    uint32_t source_hz = 0U;
    esp_err_t ret = esp_clk_tree_enable_src(SPI_CLK_SRC_DEFAULT, true);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = esp_clk_tree_src_get_freq_hz(SPI_CLK_SRC_DEFAULT,
                                      ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED,
                                      &source_hz);
    if (ret != ESP_OK) {
        return ret;
    }

    uint32_t pre_div = source_hz / SWD_SPI_PERIPH_CLOCK_HZ;
    if ((pre_div < 2U) || ((pre_div & 1U) != 0U) || ((source_hz % pre_div) != 0U)) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    swd_spi_ll_source_hz = source_hz;
    swd_spi_ll_pre_div = pre_div;
    return ESP_OK;
}

/**
 * @brief 通过 LL 直接更新 SPI2 主机时钟分频（不 remove/add 设备）
 *
 * SWD 与 JTAG 共用 SPI2 主机，同一时刻只有一个模式激活。
 *
 * @param hz         目标时钟频率（Hz）
 * @param actual_out 输出分频后的实际时钟频率
 * @return esp_err_t 配置结果；失败时调用方可回退到 IDF 事务/设备路径
 */
static esp_err_t spi2_apply_clock_ll(uint32_t hz, uint32_t *actual_out)
{
    esp_err_t ret = swd_spi_prepare_clock_params();
    if (ret != ESP_OK) {
        return ret;
    }

    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    spi_ll_clock_val_t clock_reg;
    int actual_hz = spi_ll_master_cal_clock((int)(swd_spi_ll_source_hz / swd_spi_ll_pre_div),
                                            (int)hz, 128, &clock_reg);
    if (actual_hz <= 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    PERIPH_RCC_ATOMIC() {
        spi_ll_clk_source_pre_div(hw, (uint8_t)(swd_spi_ll_pre_div / 2U), 2U);
        spi_ll_set_clk_source(hw, SPI_CLK_SRC_DEFAULT);
    }
    spi_ll_master_set_clock_by_reg(hw, &clock_reg);
    if (actual_out != NULL) {
        *actual_out = (uint32_t)actual_hz;
    }
    return ESP_OK;
}

/**
 * @brief 初始化 SWD 快速事务通道
 *
 * 先借用 IDF 的 spi_device_acquire_bus/release_bus 完成两个设备的设备级
 * 寄存器配置（时钟、模式、位序、CS 时序等），随后由本模块的快速通道
 * 直接配置每笔事务寄存器，避免每次传输重复走 IDF 的总线加锁、设备切换
 * 检查与任务级完成轮询流程。
 *
 * @return esp_err_t 初始化结果
 */
static esp_err_t swd_spi_fast_prepare(void)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    esp_err_t ret;

    swd_spi_fast_ready = false;

    /* 借用 IDF 应用 TX 设备级寄存器配置，并记录其 CS 通道号 */
    ret = spi_device_acquire_bus(spi2_tx_device, portMAX_DELAY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SWD TX设备配置失败: %d", ret);
        return ret;
    }
    swd_tx_cs_id = swd_spi_current_cs_id(hw);
    spi_device_release_bus(spi2_tx_device);

    /* 借用 IDF 应用 RX 设备级寄存器配置，并记录其 CS 通道号 */
    ret = spi_device_acquire_bus(spi2_rx_device, portMAX_DELAY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SWD RX设备配置失败: %d", ret);
        return ret;
    }
    swd_rx_cs_id = swd_spi_current_cs_id(hw);
    spi_device_release_bus(spi2_rx_device);

    if (swd_tx_cs_id < 0 || swd_rx_cs_id < 0) {
        ESP_LOGE(TAG, "获取SWD CS通道失败 TX:%d RX:%d", swd_tx_cs_id, swd_rx_cs_id);
        return ESP_ERR_INVALID_STATE;
    }

    /* 事务间保持不变的寄存器只配置一次（与 IDF 完整事务路径保持一致） */
    spi_line_mode_t line_mode = {
        .cmd_lines = 1,
        .addr_lines = 1,
        .data_lines = 1,
    };
    spi_ll_master_set_line_mode(hw, line_mode);
    spi_ll_set_dummy(hw, 0);
    spi_ll_set_addr_bitlen(hw, 0);
    spi_ll_set_command_bitlen(hw, 0);
    spi_ll_set_command(hw, 0, 0, true);   /* SPI_DEVICE_BIT_LSBFIRST */
    spi_ll_set_address(hw, 0, 0, true);
    spi_ll_master_keep_cs(hw, 0);

    /* 使用与参考项目一致的 80MHz 外设功能时钟直接配置分频 */
    if (spi2_apply_clock_ll(swd_spi_clock_hz, &swd_spi_actual_clock_hz) != ESP_OK) {
        ESP_LOGW(TAG, "SWD LL直接时钟配置失败，沿用IDF设备时钟 %uHz",
                 (unsigned)swd_spi_actual_clock_hz);
    }

    swd_spi_fast_ready = true;
    return ESP_OK;
}

/**
 * @brief 启动 SPI2 事务并等待命令彻底空闲
 *
 * 参考项目 swd_spi_start_and_wait() 流程：
 * 1. 清理中断状态并等待上一次 usr_is_done 清除；
 * 2. apply config 后启动用户事务；
 * 3. 等待 usr_is_done 置位；
 * 4. 若 running_cmd 仍非 0，则继续等待命令位清零并累计调试计数。
 *
 * SWD 与 JTAG 快速通道共用该函数，使用各自的 busy 计数。
 */
static __always_inline void spi2_start_and_wait(spi_dev_t *hw, volatile uint32_t *busy_count)
{
    spi_ll_clear_int_stat(hw);
    while (spi_ll_usr_is_done(hw)) {
    }
    spi_ll_apply_config(hw);
    spi_ll_user_start(hw);
    while (!spi_ll_usr_is_done(hw)) {
    }
    if (spi_ll_get_running_cmd(hw) != 0U) {
        (*busy_count)++;
        while (spi_ll_get_running_cmd(hw) != 0U) {
        }
    }
}

/**
 * @brief 直接操作 SPI2 寄存器执行一笔 SWD 事务（通用字节缓冲区路径）
 *
 * 用于超过 64 位的序列传输；<=64 位固定长度事务走 swd_spi_fast_xfer_u64
 * 直接访问 FIFO，避免字节拆装与通用缓冲区复制。
 *
 * @param cs_id   硬件 CS 通道号（TX 设备或 RX 设备）
 * @param bits    传输位数
 * @param tx_data 发送数据，NULL 表示不发送
 * @param rx_data 接收数据，NULL 表示不接收
 */
static void IRAM_ATTR swd_spi_fast_xfer(int cs_id, uint32_t bits, const uint8_t *tx_data, uint8_t *rx_data)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);

    spi_ll_master_select_cs(hw, cs_id);
    /* 全双工模式下 TX/RX 共用 ms_data_bitlen，长度一致只写一次 */
    spi_ll_set_mosi_bitlen(hw, bits);
    if (tx_data != NULL) {
        spi_ll_write_buffer(hw, tx_data, bits);
    }
    /* 与 IDF 路径一致：读方向仍使能 MOSI（外部方向由 RX 设备 CS 切换） */
    spi_ll_enable_mosi(hw, 1);
    spi_ll_enable_miso(hw, rx_data != NULL ? 1 : 0);
    spi2_start_and_wait(hw, &swd_spi_post_done_busy_count);
    if (rx_data != NULL) {
        spi_ll_read_buffer(hw, rx_data, bits);
    }
}

/**
 * @brief 直接读写 SPI2 FIFO 执行一笔 <=64 位 SWD 事务
 *
 * 位流以 uint64_t 表示（bit0 为最早发送/接收的位），直接操作
 * data_buf[0..1]，省去 spi_ll_write_buffer/read_buffer 的循环与 memcpy。
 *
 * @param cs_id   硬件 CS 通道号（TX 设备或 RX 设备）
 * @param bits    传输位数（1 ~ 64）
 * @param tx_bits 发送位流（rx_bits == NULL 时使用）
 * @param rx_bits 接收位流输出，NULL 表示只发送
 */
static __always_inline void swd_spi_fast_xfer_u64(int cs_id, uint32_t bits,
                                                 uint64_t tx_bits, uint64_t *rx_bits)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);

    spi_ll_master_select_cs(hw, cs_id);
    spi_ll_set_mosi_bitlen(hw, bits);
    if (rx_bits == NULL) {
        swd_spi_fifo_write(hw, 0U, (uint32_t)tx_bits);
        if (bits > 32U) {
            swd_spi_fifo_write(hw, 1U, (uint32_t)(tx_bits >> 32U));
        }
    }
    /* 与 IDF 路径一致：读方向仍使能 MOSI（外部方向由 RX 设备 CS 切换） */
    spi_ll_enable_mosi(hw, 1);
    spi_ll_enable_miso(hw, (rx_bits != NULL) ? 1 : 0);
    spi2_start_and_wait(hw, &swd_spi_post_done_busy_count);
    if (rx_bits != NULL) {
        uint64_t value = (uint64_t)swd_spi_fifo_read(hw, 0U);
        if (bits > 32U) {
            value |= (uint64_t)swd_spi_fifo_read(hw, 1U) << 32U;
        }
        if (bits < 64U) {
            value &= ((1ULL << bits) - 1ULL);
        }
        *rx_bits = value;
    }
}

/**
 * @brief 将 LSB 先发字节缓冲区加载为 <=64 位位流
 */
static __always_inline uint64_t swd_spi_load_bits_u64(const uint8_t *data, uint32_t bits)
{
    uint64_t value = 0U;
    uint32_t bytes = (bits + 7U) >> 3U;
    for (uint32_t i = 0U; i < bytes; i++) {
        value |= (uint64_t)data[i] << (8U * i);
    }
    return value;
}

/**
 * @brief 将 <=64 位位流写出为 LSB 先发字节缓冲区
 */
static __always_inline void swd_spi_store_bits_u64(uint64_t value, uint32_t bits, uint8_t *data)
{
    uint32_t bytes = (bits + 7U) >> 3U;
    for (uint32_t i = 0U; i < bytes; i++) {
        data[i] = (uint8_t)(value >> (8U * i));
    }
}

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

    // 设备重挂期间先关闭快速通道，避免配置失败后残留旧状态
    swd_spi_fast_ready = false;
    swd_tx_cs_id = -1;
    swd_rx_cs_id = -1;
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
    // 读取 SPI 主机实际时钟（分频后频率），用于选择 <16MHz 延迟对齐 / >=16MHz 标准 mode-0 对齐
    int actual_clock_khz = 0;
    if (spi_device_get_actual_freq(spi2_rx_device, &actual_clock_khz) == ESP_OK) {
        swd_spi_actual_clock_hz = (uint32_t)actual_clock_khz * 1000U;
    } else {
        swd_spi_actual_clock_hz = clock_hz;
    }
    // 完成设备级配置后启用快速事务通道（失败时调用方回退到 IDF 事务路径）
    ret = swd_spi_fast_prepare();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SWD快速事务通道初始化失败，回退IDF事务路径: %d", ret);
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
    ESP_LOGD(TAG, "SWD SPI初始化完成 TX:%p RX:%p @%uHz", spi2_tx_device, spi2_rx_device, (unsigned)swd_spi_clock_hz);
}

void spi_acc_swd_deinit(void)
{
    /* SWD 未占用 SPI2 时不得释放总线（JTAG 模式与重复切换场景） */
    if (!swd_spi_initialized && (spi2_tx_device == NULL) && (spi2_rx_device == NULL)) {
        return;
    }
    swd_spi_fast_ready = false;
    swd_tx_cs_id = -1;
    swd_rx_cs_id = -1;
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
    ESP_LOGD(TAG, "SWD SPI资源释放完成");
}

bool spi_acc_swd_is_active(void)
{
    return swd_spi_initialized;
}

/**
 * @brief 按指定时钟频率挂载 SPI2 JTAG 全双工设备
 *
 * JTAG 无方向切换：TDI 常驱动、TDO 常输入，单个全双工设备即可完成
 * 数据扫描；主机 CS（GPIO20）外部接从机 CS（GPIO21），用于同步主从
 * 事务边界；模式 3（空闲高电平）下事务首个 TCK 沿为下降沿（输出沿），
 * 与 JTAG TDI/TMS 更新时序天然对齐，主从均 LSB 先发，免位序反转。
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
        .spics_io_num = JTAG_SPI_MASTER_CS_PIN, // 主机 CS（GPIO20），外部接从机 CS（GPIO21）
        .queue_size = 1,                     // DAP 命令串行处理，单事务即可
        .flags = SPI_DEVICE_BIT_LSBFIRST | SPI_DEVICE_NO_DUMMY,  // LSB 先发 + 禁止 dummy 位
        .pre_cb = NULL,
        .post_cb = NULL,
    };
    return spi_bus_add_device(SPI2_HOST, &dev_config, &spi2_jtag_device);
}

/**
 * @brief 初始化 JTAG 快速事务通道
 *
 * 先借用 IDF 的 spi_device_acquire_bus/release_bus 应用主机设备级配置
 * （mode 3、LSB-first、硬件 CS、GPIO 路由等），随后由快速通道直接配置
 * 事务寄存器与时钟分频，避免每笔事务走 IDF 的加锁/设备切换/轮询流程。
 *
 * @return esp_err_t 初始化结果；失败时调用方保持 IDF 事务回退路径
 */
static esp_err_t jtag_spi_fast_prepare(void)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);
    esp_err_t ret;

    jtag_spi_fast_ready = false;
    jtag_spi_cs_id = -1;

    ret = spi_device_acquire_bus(spi2_jtag_device, portMAX_DELAY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "JTAG 设备配置失败: %d", ret);
        return ret;
    }
    jtag_spi_cs_id = swd_spi_current_cs_id(hw);
    spi_device_release_bus(spi2_jtag_device);

    if (jtag_spi_cs_id < 0) {
        ESP_LOGE(TAG, "获取JTAG CS通道失败");
        return ESP_ERR_INVALID_STATE;
    }

    /* 事务间保持不变的寄存器只配置一次（与 IDF 完整事务路径保持一致） */
    spi_line_mode_t line_mode = {
        .cmd_lines = 1,
        .addr_lines = 1,
        .data_lines = 1,
    };
    spi_ll_master_set_line_mode(hw, line_mode);
    spi_ll_set_dummy(hw, 0);
    spi_ll_set_addr_bitlen(hw, 0);
    spi_ll_set_command_bitlen(hw, 0);
    spi_ll_set_command(hw, 0, 0, true);
    spi_ll_set_address(hw, 0, 0, true);
    spi_ll_master_keep_cs(hw, 0);

    ret = spi2_apply_clock_ll(jtag_spi_clock_hz, &jtag_spi_actual_clock_hz);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "JTAG LL直接时钟配置失败，回退IDF事务路径");
        return ret;
    }

    jtag_spi_fast_ready = true;
    return ESP_OK;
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
    // 配置 SPI3 从机总线参数：MISO=TMS / SCLK=TCK 外部回环输入（GPIO16 短接 GPIO17），
    // CS 由主机 CS（GPIO20）外部直连到从机 CS（GPIO21）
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
        .spics_io_num = JTAG_SPI_SLAVE_CS_PIN, // 从机 CS（GPIO21），由主机 CS 外部驱动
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
    // 尝试启用 JTAG 快速事务通道；失败时保留 IDF 轮询事务作为回退
    if (jtag_spi_fast_prepare() != ESP_OK) {
        ESP_LOGW(TAG, "JTAG快速事务通道初始化失败，使用IDF事务路径");
    }
    // 初始化完成标志置位并打印确认（成功后 GPIO16/18/15/12/17/20/21 由 SPI 外设接管）
    jtag_spi_initialized = true;
    ESP_LOGD(TAG, "JTAG SPI初始化完成 主机:%p 从机mode3 @%uHz",
             spi2_jtag_device, (unsigned)jtag_spi_actual_clock_hz);
}

void spi_acc_jtag_deinit(void)
{
    // 未初始化直接返回（配合 PORT_OFF / 模式切换成对调用）
    if (!jtag_spi_initialized) {
        return;
    }
    jtag_spi_fast_ready = false;
    jtag_spi_cs_id = -1;
    // 每次传输均同步回收从机事务，此处队列为空，可直接释放
    if (spi2_jtag_device) {
        spi_bus_remove_device(spi2_jtag_device);
        spi2_jtag_device = NULL;
    }
    spi_slave_free(SPI3_HOST);
    spi_bus_free(SPI2_HOST);
    // 清除初始化标志，允许切换端口模式后重新初始化
    jtag_spi_initialized = false;
    ESP_LOGD(TAG, "JTAG SPI资源释放完成");
}

bool spi_acc_jtag_is_active(void)
{
    return jtag_spi_initialized;
}

uint32_t spi_acc_jtag_get_post_done_busy_count(void)
{
    return jtag_spi_post_done_busy_count;
}

/**
 * @brief 直接操作 SPI2 寄存器执行一笔 JTAG 全双工事务
 *
 * 主从事务位长严格一致，事务结束后等待 SPI2 命令位彻底空闲（含 CS hold）
 * 再返回，确保 SPI3 从机已完成本次事务，便于调用方同步回收结果。
 * <=64 位直接读写 FIFO，>64 位使用 IDF LL 缓冲区接口（最大 512 位）。
 */
static void IRAM_ATTR jtag_spi_fast_xfer(uint32_t bits, const uint8_t *tdi, uint8_t *tdo)
{
    spi_dev_t *hw = SPI_LL_GET_HW(SPI2_HOST);

    spi_ll_master_select_cs(hw, jtag_spi_cs_id);
    spi_ll_set_mosi_bitlen(hw, bits);
    spi_ll_set_miso_bitlen(hw, bits);

    if (tdi != NULL) {
        if (bits <= 64U) {
            uint64_t tx_bits = swd_spi_load_bits_u64(tdi, bits);
            swd_spi_fifo_write(hw, 0U, (uint32_t)tx_bits);
            if (bits > 32U) {
                swd_spi_fifo_write(hw, 1U, (uint32_t)(tx_bits >> 32U));
            }
        } else {
            spi_ll_write_buffer(hw, tdi, bits);
        }
    } else if (tdo != NULL) {
        /* TDI 为 NULL 且采样 TDO：主机 MOSI 仍使能，FIFO 显式填 0 保持 TDI=0 */
        uint32_t words = (bits + 31U) >> 5U;
        for (uint32_t i = 0U; i < words; i++) {
            swd_spi_fifo_write(hw, i, 0U);
        }
    }

    /* 与 IDF 全双工路径保持一致：任一线有效才使能 MOSI，仅采样 TDO 时使能 MISO */
    spi_ll_enable_mosi(hw, ((tdi != NULL) || (tdo != NULL)) ? 1 : 0);
    spi_ll_enable_miso(hw, (tdo != NULL) ? 1 : 0);
    spi2_start_and_wait(hw, &jtag_spi_post_done_busy_count);

    if (tdo != NULL) {
        if (bits <= 64U) {
            uint64_t value = (uint64_t)swd_spi_fifo_read(hw, 0U);
            if (bits > 32U) {
                value |= (uint64_t)swd_spi_fifo_read(hw, 1U) << 32U;
            }
            if (bits < 64U) {
                value &= ((1ULL << bits) - 1ULL);
            }
            swd_spi_store_bits_u64(value, bits, tdo);
        } else {
            spi_ll_read_buffer(hw, tdo, bits);
        }
    }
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
    if (!jtag_spi_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if ((bits == 0U) || (bits > JTAG_SPI_MAX_BITS)) {
        return ESP_ERR_INVALID_ARG;
    }

    // 从机先入队等长 TMS 事务（位长必须与主机事务严格相等）
    memset(&jtag_slave_trans, 0, sizeof(jtag_slave_trans));
    jtag_slave_trans.length = bits;              // 总位长（TX/RX 同长，即 TCK 脉冲数）
    jtag_slave_trans.tx_buffer = tms;   // 从机移位输出 TMS
    jtag_slave_trans.rx_buffer = NULL;           // 从机不采样
    jtag_slave_trans.user = NULL;
    esp_err_t ret = spi_slave_queue_trans(SPI3_HOST, &jtag_slave_trans, portMAX_DELAY);
    if (ret != ESP_OK) {
        return ret;
    }

    // 主机全双工事务：产生 N 个 TCK，MOSI 发送 TDI，MISO 采样 TDO
    // （模式 3 下事务首个 TCK 沿为下降沿=输出沿：TMS bit0 于该沿移位输出，
    //   首个上升沿采样沿在半个周期之后，TMS 就绪无需额外握手）
    if (jtag_spi_fast_ready) {
        jtag_spi_fast_xfer(bits, tdi, tdo);
        ret = ESP_OK;
    } else {
        /* 回退路径：IDF 轮询事务；切频通过 override_freq_hz 在下一次事务生效 */
        spi_transaction_t master_trans = {
            .length = bits,
            .rxlength = (tdo != NULL) ? bits : 0,
            .override_freq_hz = jtag_spi_clock_hz,
            .tx_buffer = (tdi != NULL) ? tdi : NULL,
            .rx_buffer = (tdo != NULL) ? tdo : NULL,
            .user = NULL,
        };
        ret = spi_device_polling_transmit(spi2_jtag_device, &master_trans);
    }
    if (ret != ESP_OK) {
        // 主机事务失败：从机事务已被时钟沿启动则已完成，超时兜底回收
        spi_slave_transaction_t *done = NULL;
        (void)spi_slave_get_trans_result(SPI3_HOST, &done, pdMS_TO_TICKS(100));
        return ret;
    }

    // 回收从机事务结果（主机事务结束释放 CS 后从机事务完成）
    spi_slave_transaction_t *rtrans = NULL;
    ret = spi_slave_get_trans_result(SPI3_HOST, &rtrans, portMAX_DELAY);
    if (ret != ESP_OK) {
        return ret;
    }


    return ESP_OK;
}

/**
 * @brief 设置 SWD/JTAG SPI 时钟频率
 *
 * 由 CMSIS-DAP 的 DAP_SWJ_Clock 命令（经 Set_Clock_Delay）自动调用：
 * - 频率同时记录到两种模式，各模式 init 时按记录值挂载设备生效；
 * - SWD/JTAG 快速通道激活时均通过 LL 直接更新 SPI2 分频寄存器，避免反复
 *   remove/add 设备；
 * - JTAG 快速通道初始化失败时走 IDF 回退路径，由 override_freq_hz 在下次事务生效；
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
    // 按模式分别限幅：SWD 支持到 20MHz，JTAG 保持 10MHz 上限
    uint32_t swd_hz = hz;
    uint32_t jtag_hz = hz;
    if (swd_hz > SWD_SPI_MAX_CLOCK_HZ) {
        ESP_LOGW(TAG, "SWD 请求频率 %uHz 超出上限，限幅至 %uHz", (unsigned)hz, (unsigned)SWD_SPI_MAX_CLOCK_HZ);
        swd_hz = SWD_SPI_MAX_CLOCK_HZ;
    }
    if (jtag_hz > JTAG_SPI_MAX_CLOCK_HZ) {
        ESP_LOGD(TAG, "JTAG 请求频率 %uHz 超出上限，限幅至 %uHz", (unsigned)hz, (unsigned)JTAG_SPI_MAX_CLOCK_HZ);
        jtag_hz = JTAG_SPI_MAX_CLOCK_HZ;
    }
    // 频率未变化时无需更新硬件并刷日志：Keil 连接阶段会重复设置相同时钟
    if ((swd_hz == swd_spi_clock_hz) && (jtag_hz == jtag_spi_clock_hz)) {
        return;
    }
    // 频率记录到两种模式，未激活模式在 init 时按此值挂载
    swd_spi_clock_hz = swd_hz;
    jtag_spi_clock_hz = jtag_hz;
    // SWD 模式激活：优先 LL 直接更新分频，仅失败时回退到设备重挂
    if (swd_spi_initialized) {
        if (swd_spi_fast_ready) {
            if (spi2_apply_clock_ll(swd_hz, &swd_spi_actual_clock_hz) == ESP_OK) {
                ESP_LOGD(TAG, "SWD时钟已直接切换至 %uHz（实际 %uHz）",
                         (unsigned)swd_hz, (unsigned)swd_spi_actual_clock_hz);
            } else {
                ESP_LOGW(TAG, "SWD LL直接切频失败，回退设备重挂");
                spi_bus_remove_device(spi2_tx_device);
                spi2_tx_device = NULL;
                spi_bus_remove_device(spi2_rx_device);
                spi2_rx_device = NULL;
                if (swd_spi_add_devices(swd_hz) != ESP_OK) {
                    ESP_LOGE(TAG, "SWD SPI时钟切换至 %uHz 失败", (unsigned)swd_hz);
                    return;
                }
            }
        } else {
            spi_bus_remove_device(spi2_tx_device);
            spi2_tx_device = NULL;
            spi_bus_remove_device(spi2_rx_device);
            spi2_rx_device = NULL;
            if (swd_spi_add_devices(swd_hz) != ESP_OK) {
                ESP_LOGE(TAG, "SWD SPI时钟切换至 %uHz 失败", (unsigned)swd_hz);
                return;
            }
        }
    }
    // JTAG 模式激活：优先 LL 直接更新分频；失败时回退 IDF 轮询事务（override_freq_hz 生效）
    if (jtag_spi_initialized && jtag_spi_fast_ready) {
        if (spi2_apply_clock_ll(jtag_hz, &jtag_spi_actual_clock_hz) == ESP_OK) {
            ESP_LOGD(TAG, "JTAG时钟已直接切换至 %uHz（实际 %uHz）",
                     (unsigned)jtag_hz, (unsigned)jtag_spi_actual_clock_hz);
        } else {
            jtag_spi_fast_ready = false;
            ESP_LOGW(TAG, "JTAG LL直接切频失败，回退IDF事务路径");
        }
    }
    ESP_LOGD(TAG, "SPI时钟配置已更新 SWD:%uHz JTAG:%uHz", (unsigned)swd_hz, (unsigned)jtag_hz);
}

bool IRAM_ATTR spi_acc_swd_use_standard_alignment(void)
{
    return swd_spi_actual_clock_hz >= SWD_SPI_STANDARD_ALIGNMENT_MIN_HZ;
}

uint32_t spi_acc_swd_get_post_done_busy_count(void)
{
    return swd_spi_post_done_busy_count;
}

static esp_err_t swd_spi_idf_write(uint32_t bits, const uint8_t *data)
{
    // 回退路径：组装事务，length 单位为位，可发送任意位数
    spi_transaction_t transaction = {
        .length = bits,
        .rxlength = 0,
        .tx_buffer = data,
        .rx_buffer = NULL,
    };

    // TX 设备无 CS：缓冲器保持使能，主机驱动 SWDIO
    return spi_device_polling_transmit(spi2_tx_device, &transaction);
}

static esp_err_t swd_spi_idf_read(uint32_t bits, uint8_t *data)
{
    // 回退路径：组装事务，length 单位为位，可读取任意位数
    spi_transaction_t transaction = {
        .length = bits,
        .rxlength = bits,
        .tx_buffer = NULL,
        .rx_buffer = data,
    };

    // RX 设备 CS 引脚：传输期间自动拉低关闭输出缓冲器，结束后恢复使能
    return spi_device_polling_transmit(spi2_rx_device, &transaction);
}

esp_err_t IRAM_ATTR spi_acc_swd_write_bits(uint32_t bits, uint64_t data)
{
    if ((bits == 0U) || (bits > 64U)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (swd_spi_fast_ready) {
        swd_spi_fast_xfer_u64(swd_tx_cs_id, bits, data, NULL);
        return ESP_OK;
    }
    uint8_t tx_buf[8] = {0};
    swd_spi_store_bits_u64(data, bits, tx_buf);
    return swd_spi_idf_write(bits, tx_buf);
}

esp_err_t IRAM_ATTR spi_acc_swd_read_bits(uint32_t bits, uint64_t *data)
{
    if ((bits == 0U) || (bits > 64U) || (data == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (swd_spi_fast_ready) {
        swd_spi_fast_xfer_u64(swd_rx_cs_id, bits, 0U, data);
        return ESP_OK;
    }
    uint8_t rx_buf[8] = {0};
    esp_err_t ret = swd_spi_idf_read(bits, rx_buf);
    if (ret == ESP_OK) {
        uint64_t value = swd_spi_load_bits_u64(rx_buf, bits);
        if (bits < 64U) {
            value &= ((1ULL << bits) - 1ULL);
        }
        *data = value;
    }
    return ret;
}

esp_err_t IRAM_ATTR spi_acc_swd_write(uint32_t bits, const uint8_t *data)
{
    // 快速事务通道：<=64 位直接读写 FIFO，>64 位走通用缓冲区路径
    if (swd_spi_fast_ready) {
        if (bits <= 64U) {
            swd_spi_fast_xfer_u64(swd_tx_cs_id, bits, swd_spi_load_bits_u64(data, bits), NULL);
        } else {
            swd_spi_fast_xfer(swd_tx_cs_id, bits, data, NULL);
        }
        return ESP_OK;
    }
    return swd_spi_idf_write(bits, data);
}


esp_err_t IRAM_ATTR spi_acc_swd_read(uint32_t bits, uint8_t *data)
{
    // 快速事务通道：<=64 位直接读取 FIFO，>64 位走通用缓冲区路径
    if (swd_spi_fast_ready) {
        if (bits <= 64U) {
            uint64_t value = 0U;
            swd_spi_fast_xfer_u64(swd_rx_cs_id, bits, 0U, &value);
            swd_spi_store_bits_u64(value, bits, data);
        } else {
            swd_spi_fast_xfer(swd_rx_cs_id, bits, NULL, data);
        }
        return ESP_OK;
    }
    return swd_spi_idf_read(bits, data);
}