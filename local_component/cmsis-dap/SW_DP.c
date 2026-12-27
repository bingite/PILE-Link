/*
 * Copyright (c) 2013-2017 ARM Limited. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * ----------------------------------------------------------------------
 *
 * $Date:        1. December 2017
 * $Revision:    V2.0.0
 *
 * Project:      CMSIS-DAP Source
 * Title:        SW_DP.c CMSIS-DAP SW DP I/O
 *
 * PILE-Link 改造说明：
 * 原实现基于 GPIO 逐位翻转（SW_CLOCK_CYCLE 等宏），本版本改用
 * ESP32-S31 SPI2 硬件外设（spi_acc_swd_write/read/xfer）产生 SWCLK/SWDIO
 * 时序；SPI 配置为硬件 LSB-first，直接按 SWD 位序收发。
 * SWDIO 方向切换由 RX 设备 CS 引脚（GPIO11 缓冲器使能）在传输期间
 * 硬件自动控制，无需软件干预。
 *
 * RX 采样对齐按 SWD 实际时钟频率切换：
 *  - <16MHz：延迟采样对齐（等效 turnaround=0，ACK 位于第 0~2 位，数据从第 3 位开始）；
 *  - >=16MHz：标准 mode-0 对齐（turnaround=1，ACK 位于第 1~3 位，数据从第 4 位开始）。
 *
 *---------------------------------------------------------------------------*/

#include "DAP_config.h"
#include "DAP.h"
#include "spi_acceleration.h"
#include <esp_attr.h>
#include <esp_log.h>

/* 调试日志编译开关：热路径默认关闭 */
#define SWD_SPI_DEBUG 0
#if SWD_SPI_DEBUG
#define SWD_DBG(fmt, ...) ESP_LOGI("swd_dbg", fmt, ##__VA_ARGS__)
#else
#define SWD_DBG(fmt, ...)
#endif

/* 16 项 SWD 请求包查找表：索引为 APnDP | RnW | A2 | A3（request & 0x0F）
 * 已含 Start=1、Parity、Stop=0、Park=1，LSB 先发 */
static const DRAM_ATTR uint8_t swd_spi_request_packet[16] = {
  0x81, 0xA3, 0xA5, 0x87, 0xA9, 0x8B, 0x8D, 0xAF,
  0xB1, 0x93, 0x95, 0xB7, 0x99, 0xBB, 0xBD, 0x9F,
};


// Generate SWJ Sequence
//   count:  sequence bit count
//   data:   pointer to sequence bit data
//   return: none
#if ((DAP_SWD != 0) || (DAP_JTAG != 0))
void SWJ_Sequence (uint32_t count, const uint8_t *data) {
  if (DAP_Data.debug_port == DAP_PORT_JTAG) {
    /* JTAG 模式：序列位作用于 TMS（TCK 由 SPI2 主机产生，
     * TMS 由 SPI3 从机随 TCK 同步移位输出），TDI 保持 0 */
    while (count > 0U) {
      uint32_t n = (count > JTAG_SPI_MAX_BITS) ? JTAG_SPI_MAX_BITS : count;
      (void)spi_acc_jtag_xfer(n, data, NULL, NULL);
      data += (n + 7U) / 8U;
      count -= n;
    }
    return;
  }
  /* 按最大 512 位（64 字节 DMA 上限）分块，经 SPI 发送
   * 位序：SWD LSB 先发，SPI 硬件按 LSB-first 直接移位输出 */
  while (count > 0U) {
    uint32_t n = (count > SWD_SPI_MAX_BITS) ? SWD_SPI_MAX_BITS : count;
    spi_acc_swd_write(n, data);
    /* 步进：n 为整字节数（512 为字节对齐分块），指针按字节推进 */
    data += n / 8U;
    count -= n;
  }
}
#endif


// Generate SWD Sequence
//   info:   sequence information
//   swdo:   pointer to SWDIO generated data
//   swdi:   pointer to SWDIO captured data
//   return: none
#if (DAP_SWD != 0)
void SWD_Sequence (uint32_t info, const uint8_t *swdo, uint8_t *swdi) {
  uint32_t n;

  n = info & SWD_SEQUENCE_CLK;
  if (n == 0U) {
    n = 64U;
  }

  if (info & SWD_SEQUENCE_DIN) {
    /* 输入序列：RX 设备 CS 自动切换目标驱动方向，收完自动恢复主机驱动 */
    spi_acc_swd_read(n, swdi);
  } else {
    /* 输出序列：TX 设备主机驱动方向 */
    spi_acc_swd_write(n, swdo);
  }
}
#endif


#if (DAP_SWD != 0)


// SWD Transfer I/O
//   request: A[3:2] RnW APnDP
//   data:    DATA[31:0]
//   return:  ACK[2:0]
uint8_t IRAM_ATTR SWD_Transfer(uint32_t request, uint32_t *data) {
  uint32_t ack;                             /* ACK[2:0] 应答 */
  uint32_t val = 0U;                        /* 数据暂存 */
  uint32_t parity;                          /* 奇偶校验值 */
  uint64_t rx_bits = 0U;                    /* 接收位流（bit0 为最早采样位） */
  uint32_t ack_shift = spi_acc_swd_use_standard_alignment() ? 1U : 0U;

  /* ---- 阶段1：发送 8 位请求（查表，TX 设备主机驱动方向） ---- */
  spi_acc_swd_write_bits(8U, swd_spi_request_packet[request & 0x0FU]);

  if (request & DAP_TRANSFER_RnW) {
    /* 阶段2：先只读 ACK 段（5 拍 = turnaround + 3 位 ACK + 1~2 拍尾部/数据前缀）
     * 标准对齐：bit0 turnaround、bit1~3 ACK、bit4 为尾部或数据 bit0；
     * 延迟对齐：bit0~2 ACK、bit3~4 为尾部或数据 bit0~1。
     * WAIT/FAULT 时不能继续补数据阶段时钟，否则目标会把多余时钟当作新请求。 */
    spi_acc_swd_read_bits(5U, &rx_bits);
    ack = (uint32_t)((rx_bits >> ack_shift) & 0x07U);
    if (ack == DAP_TRANSFER_OK) {
      /* 阶段3：仅 ACK=OK 时读取剩余 33 拍（数据剩余位 + 奇偶 + 尾部） */
      uint64_t rx_tail = 0U;
      uint32_t prefix_bits = 2U - ack_shift;  /* 标准对齐 1 位，延迟对齐 2 位 */
      uint32_t prefix_mask = (1U << prefix_bits) - 1U;
      uint32_t prefix = (uint32_t)(rx_bits >> (ack_shift + 3U)) & prefix_mask;

      spi_acc_swd_read_bits(33U, &rx_tail);
      val = prefix | ((uint32_t)rx_tail << prefix_bits);
      parity = __builtin_popcount(val) & 1U;
      uint32_t rx_parity = (uint32_t)((rx_tail >> (32U - prefix_bits)) & 1U);
      if ((parity ^ rx_parity) & 1U) {
        ack = DAP_TRANSFER_ERROR;           /* 奇偶校验失败 */
      } else if (data) {
        *data = val;
      }
    } else if ((ack == DAP_TRANSFER_WAIT) || (ack == DAP_TRANSFER_FAULT)) {
      if (DAP_Data.swd_conf.data_phase) {
        uint64_t discard = 0U;
        spi_acc_swd_read_bits(33U, &discard);
      }
    }
  } else {
    /* 写请求：先读 3 位 ACK（含可能的 1 位 turnaround） */
    spi_acc_swd_read_bits(5U, &rx_bits);
    ack = (uint32_t)((rx_bits >> ack_shift) & 0x07U);
    if (ack == DAP_TRANSFER_OK) {
      /* OK 应答：按固定 33 位数据+奇偶帧发送（保留既有 3 拍尾部） */
      val = *data;
      parity = __builtin_popcount(val) & 1U;
      uint64_t frame = (uint64_t)val | ((uint64_t)parity << 32U);
      spi_acc_swd_write_bits((33U + 3U), frame);
    } else if ((ack == DAP_TRANSFER_WAIT) || (ack == DAP_TRANSFER_FAULT)) {
      if (DAP_Data.swd_conf.data_phase) {
        spi_acc_swd_write_bits(33U, 0U);
      }
    }
  }

  if (ack == DAP_TRANSFER_OK) {
    if (request & DAP_TRANSFER_TIMESTAMP) {
      DAP_Data.timestamp = TIMESTAMP_GET();
    }
  } else if (ack == 7U) {
    /* 协议错误：补 33 个目标时钟后返回错误 */
    uint64_t discard = 0U;
    spi_acc_swd_read_bits(33U, &discard);
  }
  return (uint8_t)ack;
}


#endif  /* (DAP_SWD != 0) */
