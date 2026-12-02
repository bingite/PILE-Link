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
  uint32_t val = 0U;                        /* 数据暂存 */
  uint32_t parity;                          /* 奇偶校验值 */
  uint32_t cnt;                             /* 循环计数 */
  uint64_t dstream=0;                         /* 数据阶段接收位流 */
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

  if (request & DAP_TRANSFER_RnW){
    spi_acc_swd_read((3+32+1+2), rx_buf);
    //SWD_DBG("rd = 0x%02X ; rx_buf=0x%02X 0x%02X 0x%02X 0x%02X 0x%02X",(unsigned)request, (unsigned)rx_buf[0],(unsigned)rx_buf[1],(unsigned)rx_buf[2],(unsigned)rx_buf[3],(unsigned)rx_buf[4]);
    ack = (rx_buf[0]) & 0x07U;
    //SWD_DBG("ack=%u", (unsigned)ack);
    dstream |= (uint64_t)rx_buf[0] >> 3;              /* 首字节:丢掉 ACK 3 位 */
    for (uint32_t i = 1U; i < 5U; i++) {
        dstream |= (uint64_t)rx_buf[i] << (8U * i - 3);
    }
      val = (uint32_t)dstream;              /* 32 位数据 */
      parity = __builtin_popcount(val);     /* 数据位 1 的个数 */
      if ((parity ^ (uint32_t)((dstream >> 32U) & 1U)) & 1U) {
        ack = DAP_TRANSFER_ERROR;           /* 奇偶校验失败 */
      }
      if (data) {
        *data = val;
      }
    //SWD_DBG("val=0x%08X ", (unsigned)val);
  }
  else{
    spi_acc_swd_read(5, rx_buf);
    //SWD_DBG("rd = 0x%02X ; rx_buf=0x%02X",(unsigned)request, (unsigned)rx_buf[0]);
    ack = (rx_buf[0]) & 0x07U;
    //SWD_DBG("ack=%u", (unsigned)ack);
    if (ack == DAP_TRANSFER_OK) {
      /* OK 应答：继续数据相位 */
      val = *data;
      parity = __builtin_popcount(val) & 1U; /* 偶校验位 */
      uint64_t frame = (uint64_t)val | ((uint64_t)parity << 32);
      tx_buf[0] = (uint8_t)(frame & 0xFFU);  /* LSB 先发：低字节在前 */
      tx_buf[1] = (uint8_t)((frame >> 8) & 0xFFU);
      tx_buf[2] = (uint8_t)((frame >> 16) & 0xFFU);
      tx_buf[3] = (uint8_t)((frame >> 24) & 0xFFU);
      tx_buf[4] = (uint8_t)((frame >> 32) & 0xFFU);
      //SWD_DBG("wr val=0x%08X ", (unsigned)val);
      spi_acc_swd_write(33, tx_buf);
    }
    else if ((ack == DAP_TRANSFER_WAIT) || (ack == DAP_TRANSFER_FAULT)){
      if (DAP_Data.swd_conf.data_phase) {
        tx_buf[0] = 0x00U;
        tx_buf[1] = 0x00U;
        tx_buf[2] = 0x00U;
        tx_buf[3] = 0x00U;
        tx_buf[4] = 0x00U;
        //SWD_DBG("wr val=0x%08X ", (unsigned)val);
        spi_acc_swd_write(33, tx_buf);
      }
    }


  }
  
  if (ack == DAP_TRANSFER_OK) {
    if (request & DAP_TRANSFER_TIMESTAMP) {                                     
      DAP_Data.timestamp = TIMESTAMP_GET();                                     
    }  
    /* Idle cycles：发送 idle_cycles 个 SWDIO=0 的时钟周期（按 64 位分片） */
    cnt = 2;//DAP_Data.transfer.idle_cycles;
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
  }
  else if (ack == 7 ){

    //SWD_DBG("err");
    spi_acc_swd_read(33, rx_buf);

  }
  return ((uint8_t)ack);
}


#endif  /* (DAP_SWD != 0) */
