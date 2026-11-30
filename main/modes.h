/**
 * @file modes.h
 * @brief 工作模式管理（DAP-LINK / FT2232H 双模式）
 *
 * 负责从 NVS 读取/保存当前工作模式，并按模式注册对应的 USB 描述符与
 * 接口，统一分发 USB 事件与主循环轮询调度。
 *
 * 模式布局：
 *  - 接口 0：模式 1 = CMSIS-DAP v2 / 模式 2 = FT2232H 通道 A（MPSSE）
 *  - 模式 2 接口 1：FT2232H 通道 B（仅供驱动枚举，不实现 JTAG）
 *  - CDC-ACM：模式 1 接口 1/2，模式 2 接口 2/3
 *  - 配置接口：模式 1 接口 3，模式 2 接口 4（WinUSB vendor bulk）
 */
#ifndef _MODES_H_
#define _MODES_H_

#include <stdbool.h>
#include <stdint.h>

/** @brief 固件版本号（格式 0x_MMmmpppp：主版本.次版本.修订号） */
#define PILE_FW_VERSION 0x01000000U

/** @brief 工作模式 1：DAP-LINK（CMSIS-DAP v2 + CDC-ACM + 配置接口） */
#define PILE_MODE_DAPLINK 1U
/** @brief 工作模式 2：FT2232H（FTDI JTAG/MPSSE + CDC-ACM + 配置接口） */
#define PILE_MODE_FT2232 2U

/** @brief NVS 命名空间（模式与目标电压共用） */
#define PILE_NVS_NAMESPACE "pilelink"
/** @brief NVS 键名：工作模式（u8） */
#define PILE_NVS_KEY_MODE "mode"

/**
 * @brief 判断工作模式号是否合法
 *
 * @param mode 待检查的模式号
 * @return true 合法
 * @return false 非法
 */
bool mode_valid(uint8_t mode);

/**
 * @brief 获取当前工作模式
 *
 * @return uint8_t 当前模式号（@ref PILE_MODE_DAPLINK 或 @ref PILE_MODE_FT2232）
 */
uint8_t mode_current_get(void);

/**
 * @brief 保存工作模式到 NVS（调用方随后重启使新模式生效）
 *
 * @param mode 目标模式号
 */
void mode_save(uint8_t mode);

/**
 * @brief 初始化当前模式（注册 USB 描述符、接口并启动 USB 设备栈）
 *
 * 从 NVS 读取模式号后，按模式注册描述符与全部接口，最后调用
 * usbd_initialize 使设备开始枚举。
 *
 * @param busid USB 总线号
 */
void mode_init(uint8_t busid);

/**
 * @brief 主循环轮询调度（按当前模式分发各接口的收发处理）
 */
void mode_task(void);

#endif /* _MODES_H_ */
