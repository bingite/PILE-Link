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
 * 时序，位序转换由 spi_acceleration 模块的查表法完成。
 * SWDIO 方向切换由 RX 设备 CS 引脚（GPIO11 缓冲器使能）在传输期间
 * 硬件自动控制，无需软件干预。
 *
 *---------------------------------------------------------------------------*/

#include "DAP_config.h"
#include "DAP.h"
#include "spi_acceleration.h"
#include <esp_log.h>

/* 临时诊断日志开关：定位连接失败后置 0 移除 */
#define SWD_SPI_DEBUG 1
#if SWD_SPI_DEBUG
#define SWD_DBG(fmt, ...) ESP_LOGI("swd_dbg", fmt, ##__VA_ARGS__)
#else
#define SWD_DBG(fmt, ...)
#endif


// Generate SWJ Sequence
//   count:  sequence bit count
//   data:   pointer to sequence bit data
//   return: none
#if ((DAP_SWD != 0) || (DAP_JTAG != 0))
void SWJ_Sequence (uint32_t count, const uint8_t *data) {
  /* 按最大 512 位（64 字节 DMA 上限）分块，经 SPI 发送
   * 位序：SWD LSB 先发，查表反转在 spi_acc_swd_write 内部完成 */
  SWD_DBG("SWJ_Sequence count=%u", count);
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
  SWD_DBG("SWD_turnaround=%u", n);
}
#endif


#if (DAP_SWD != 0)


// SWD Transfer I/O
//   request: A[3:2] RnW APnDP
//   data:    DATA[31:0]
//   return:  ACK[2:0]
uint8_t  SWD_Transfer(uint32_t request, uint32_t *data) {
  uint8_t  tx_buf[8];                       /* 发送组包缓冲区（LSB 先发格式） */
  uint8_t  rx_buf[8];                       /* 接收解包缓冲区（LSB 先发格式） */
  uint32_t ack;                             /* ACK[2:0] 应答 */
  uint32_t val;                             /* 数据暂存 */
  uint32_t parity;                          /* 奇偶校验值 */
  uint32_t cnt;                             /* 循环计数 */
  uint32_t stream;                          /* ACK 阶段接收位流 */
  uint64_t dstream;                         /* 数据阶段接收位流 */
  //SWD_DBG("turnaround=%u", DAP_Data.swd_conf.turnaround);
  /* ---- 组包 8 位请求：Start(1) + APnDP + RnW + A2 + A3 + Parity + Stop(0) + Park(1)
   *      LSB 先发，故 Start 位于 bit0 ---- */
  parity = ((request >> 0) + (request >> 1) + (request >> 2) + (request >> 3)) & 1U;
  tx_buf[0] = (uint8_t)(0x01U                            /* Start Bit */
              | ((request & 0x0FU) << 1)                 /* APnDP/RnW/A2/A3 */
              | (parity << 5)                            /* Parity Bit */
              | (1U << 7));                              /* Park Bit（Stop=0 隐含） */

  /* ---- 阶段1：发送 8 位请求（TX 设备，主机驱动方向，全局拍 0~7） ---- */
  spi_acc_swd_write(8U, tx_buf);

  /* ---- 阶段2：读取 ACK（RX 设备，CS 自动切换目标驱动方向） ---- */
  /* 读请求：已实测该目标 ACK 位于全局拍 8~10（等效 turnaround=0），
    * 固定读 3 拍，与观测时序逐拍对齐，无冗余拍 */
  spi_acc_swd_read(3U, rx_buf);
  stream = (uint32_t)rx_buf[0];
  ack = (stream) & 0x07U;
  // ack = (ack >>2) | (ack & (0x1<<1)) | ((ack<<2) & (0x1<<2));
  SWD_DBG("req=0x%02X ack=%u raw=%02X", (unsigned)tx_buf[0], (unsigned)ack,
          (unsigned)rx_buf[0]);


  if (ack == DAP_TRANSFER_OK) {
    /* OK 应答：继续数据相位 */
    if (request & DAP_TRANSFER_RnW) {
      /* ---- 读数据：RX 事务固定 33 拍（全局拍 11~43），
       *      目标 ACK 后无 turnaround 立即驱动 32 位数据 + 1 位奇偶 ---- */
      dstream = 0U;
      spi_acc_swd_read(34U, rx_buf);
      for (uint32_t i = 0U; i < 5U; i++) {
        dstream |= (uint64_t)rx_buf[i] << (8U * i);
      }
      val = (uint32_t)dstream;              /* 32 位数据 */
      parity = __builtin_popcount(val);     /* 数据位 1 的个数 */
      if ((parity ^ (uint32_t)((dstream >> 32U) & 1U)) & 1U) {
        ack = DAP_TRANSFER_ERROR;           /* 奇偶校验失败 */
      }
      if (data) {
        *data = val;
      }
      SWD_DBG("rd val=0x%08X ", (unsigned)val);
    } else {
      /* ---- 写数据：TX 设备主机驱动 33 位（32 数据 + 1 奇偶），
       *      ACK 事务结束于全局拍 10，主机数据从拍 11 起，
       *      恰好落进目标采样窗口（目标 ACK 后无 turnaround） ---- */
      val = *data;
      parity = __builtin_popcount(val) & 1U; /* 偶校验位 */
      uint64_t frame = (uint64_t)val | ((uint64_t)parity << 32);
      tx_buf[0] = (uint8_t)(frame & 0xFFU);  /* LSB 先发：低字节在前 */
      tx_buf[1] = (uint8_t)((frame >> 8) & 0xFFU);
      tx_buf[2] = (uint8_t)((frame >> 16) & 0xFFU);
      tx_buf[3] = (uint8_t)((frame >> 24) & 0xFFU);
      tx_buf[4] = (uint8_t)((frame >> 32) & 0xFFU);
      SWD_DBG("wr val=0x%08X ", (unsigned)val);
      spi_acc_swd_write(33U, tx_buf);
    }
    /* Capture Timestamp */
    if (request & DAP_TRANSFER_TIMESTAMP) {
      DAP_Data.timestamp = TIMESTAMP_GET();
    }
    /* Idle cycles：发送 idle_cycles 个 SWDIO=0 的时钟周期（按 64 位分片） */
    cnt = DAP_Data.transfer.idle_cycles;
    while (cnt > 0U) {
      uint32_t n = (cnt > 64U) ? 64U : cnt;
      tx_buf[0] = 0x00U;
      tx_buf[1] = 0x00U;
      tx_buf[2] = 0x00U;
      tx_buf[3] = 0x00U;
      tx_buf[4] = 0x00U;
      tx_buf[5] = 0x00U;
      tx_buf[6] = 0x00U;
      tx_buf[7] = 0x00U;
      spi_acc_swd_write(n, tx_buf);
      cnt -= n;
    }
    /* 说明：SPI MOSI 空闲时保持最后发送电平，SWD 目标仅在 SWCLK 边沿采样，
     * 事务间空闲电平不影响协议时序 */
    return ((uint8_t)ack);
  }

  /* ---- WAIT / FAULT / 协议错误：补齐数据相位时钟（33 拍）后返回，
   *      避免目标仍在驱动时主机缓冲器提前使能造成总线冲突 ---- */
  if ( ((ack == DAP_TRANSFER_WAIT) || (ack == DAP_TRANSFER_FAULT)) && (request & DAP_TRANSFER_RnW)) {
    /* 读方向：RX 设备补拍（缓冲器关闭，主机 HiZ） */
    spi_acc_swd_read(34U, rx_buf);
    return ((uint8_t)ack);
  } else {
    /* 写方向：TX 设备补发全 0 时钟（目标按数据采样后丢弃） */
    tx_buf[0] = 0x00U;
    tx_buf[1] = 0x00U;
    tx_buf[2] = 0x00U;
    tx_buf[3] = 0x00U;
    tx_buf[4] = 0x00U;
    spi_acc_swd_write(33U, tx_buf);
    return ((uint8_t)ack);
  }
    spi_acc_swd_read(34U, rx_buf);
    return ((uint8_t)ack);
}


#endif  /* (DAP_SWD != 0) */
