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
 * Title:        JTAG_DP.c CMSIS-DAP JTAG DP I/O
 *
 *---------------------------------------------------------------------------*/

/*
 * 本文件已由 GPIO 逐位翻转改造为双 SPI 加速实现：
 * - SPI2 主机：MOSI=TDI / MISO=TDO / SCLK=TCK，产生 TCK 并收发数据；
 * - SPI3 从机：MISO=TMS，SCLK 由 TCK 外部回环驱动，与主机同步输出 TMS；
 * - 主从事务位长严格相等，经 spi_acc_jtag_xfer 统一组帧；
 * - 位序为字节内 LSB 先发（SPI 硬件 LSBFIRST），与 CMSIS-DAP 打包
 *   一致，无需位序反转；
 * - 时序语义与原 GPIO 实现逐位对齐（见 docs/SPI_JTAG加速方案.md）。
 */

#include "DAP_config.h"
#include "DAP.h"


#if (DAP_JTAG != 0)


/** JTAG SPI 单帧最大字节数（CPU 模式单事务 64 字节上限） */
#define JTAG_FRAME_BYTES (JTAG_SPI_MAX_BITS / 8U)

/**
 * @brief TMS 帧缓冲：SPI3 从机移位输出内容（LSB 先发打包）
 */
static uint8_t jtag_tms_buf[JTAG_FRAME_BYTES];

/**
 * @brief TDI 帧缓冲：SPI2 主机 MOSI 移位输出内容（LSB 先发打包）
 */
static uint8_t jtag_tdi_buf[JTAG_FRAME_BYTES];

/**
 * @brief TDO 采样缓冲：SPI2 主机 MISO 采样内容（LSB 先发打包，
 *        第 k 个采样位位于字节 k/8 的 bit k%8）
 */
static uint8_t jtag_tdo_buf[JTAG_FRAME_BYTES];

/**
 * @brief 当前帧已组位数（0 表示空帧）
 */
static uint32_t jtag_frame_bits;

/**
 * @brief TMS 全 1 常数帧（JTAG_Sequence 的 TMS 置位块使用，
 *        8 字节覆盖最长 64 位块，仅低 n 位有效）
 */
static const uint8_t jtag_tms_ones[8] = {
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU
};


/**
 * @brief 重置 JTAG 组帧上下文（清空当前帧位计数）
 */
static void jtag_frame_begin(void)
{
  jtag_frame_bits = 0U;
}


/**
 * @brief 经双 SPI 发出当前组帧（产生 jtag_frame_bits 个 TCK 脉冲）
 *
 * @param tdo_en 非 0 时采样 TDO 至 jtag_tdo_buf
 */
static void jtag_frame_flush(uint32_t tdo_en)
{
  if (jtag_frame_bits == 0U) {
    return;
  }
  /* 传输错误（如主从失步）交由上层 TAP 复位序列恢复，与 SWD 加速路径一致 */
  (void)spi_acc_jtag_xfer(jtag_frame_bits, jtag_tms_buf, jtag_tdi_buf,
                          (tdo_en != 0U) ? jtag_tdo_buf : NULL);
  jtag_frame_bits = 0U;
}


/**
 * @brief 向当前帧追加一个 JTAG 位，写满单帧上限后自动分帧发出
 *
 * 位按字节内 LSB 先发打包。TAP 仅在 TCK 上升沿采样 TMS/TDI，事务间隙
 * 无时钟沿、TAP 状态保持，故在任意位处切分事务均不影响时序语义
 * （TMS=0 的移位段尤其安全，TMS=1 的状态跳变位总是完整落入某帧）。
 *
 * 注意：带 TDO 采样的段（ACK/数据段）在 DAP_JTAG_DEV_CNT 上限内的
 * 链长下远小于 512 位，不会被自动分帧打断，采样位置提取精确。
 *
 * @param tms 该位 TMS 电平（TCK 上升沿被目标采样）
 * @param tdi 该位 TDI 电平
 */
static void jtag_put(uint32_t tms, uint32_t tdi)
{
  uint32_t i = jtag_frame_bits++;
  uint8_t mask = (uint8_t)(1U << (i & 7U));
  if ((i & 7U) == 0U) {
    jtag_tms_buf[i >> 3] = 0U;
    jtag_tdi_buf[i >> 3] = 0U;
  }
  if (tms != 0U) {
    jtag_tms_buf[i >> 3] |= mask;
  }
  if (tdi != 0U) {
    jtag_tdi_buf[i >> 3] |= mask;
  }
  if (jtag_frame_bits == JTAG_SPI_MAX_BITS) {
    jtag_frame_flush(false);
  }
}


/**
 * @brief 读取 TDO 采样流中的第 pos 位（LSB 先发格式）
 *
 * @param pos 采样位序号（0 起计，相对当前采样帧起始）
 * @return 该位电平（0 或 1）
 */
static uint32_t jtag_tdo_get(uint32_t pos)
{
  return (jtag_tdo_buf[pos >> 3] >> (pos & 7U)) & 1U;
}


/**
 * @brief 从 TDO 采样缓冲拼装 32 位字（LSB 先发字节序，小端拼装）
 *
 * @return 32 位采样值
 */
static uint32_t jtag_tdo_word(void)
{
  return (uint32_t)jtag_tdo_buf[0] |
         ((uint32_t)jtag_tdo_buf[1] << 8) |
         ((uint32_t)jtag_tdo_buf[2] << 16) |
         ((uint32_t)jtag_tdo_buf[3] << 24);
}



uint8_t jtag_tms_buf_f1[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
uint8_t jtag_tms_buf_f0[8] = {0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};

// Generate JTAG Sequence
//   info:   sequence information
//   tdi:    pointer to TDI generated data
//   tdo:    pointer to TDO captured data
//   return: none
//
// DAP_JTAG_Sequence 逐块调用，单块 n ≤ 64 位、TMS 为常数、字节内 LSB
// 先发打包，直接映射为一次等长双 SPI 事务（TMS 常数用全 1 / 全 0 帧填充）。
void JTAG_Sequence (uint32_t info, const uint8_t *tdi, uint8_t *tdo) {
  uint32_t n;

  n = info & JTAG_SEQUENCE_TCK;
  if (n == 0U) {
    n = 64U;
  }

  (void)spi_acc_jtag_xfer(n,
                          (info & JTAG_SEQUENCE_TMS) ? jtag_tms_buf_f1 : jtag_tms_buf_f0,  /* TMS 全 1 / 全 0 */
                          tdi,                                                                /* TDI 数据 */
                          (info & JTAG_SEQUENCE_TDO) ? tdo : NULL);                           /* 可选 TDO 采样 */
}


// JTAG Set IR
//   ir:     IR value
//   return: none
//
// 位流：Select-DR / Select-IR / Capture-IR / Shift-IR 前导 → 旁路前段
// （TDI=1，使链上其余器件 IR 加载全 1 = BYPASS 指令）→ 本器件 IR 位
// （LSB 先发，ir_after 为 0 时最后一位与 Exit1-IR 重合）→ 旁路后段 →
// Exit1-IR / Update-IR / Idle。
void JTAG_IR (uint32_t ir) {
  uint32_t n;
  uint32_t ir_before = DAP_Data.jtag_dev.ir_before[DAP_Data.jtag_dev.index];
  uint32_t ir_length = DAP_Data.jtag_dev.ir_length[DAP_Data.jtag_dev.index];
  uint32_t ir_after  = DAP_Data.jtag_dev.ir_after [DAP_Data.jtag_dev.index];

  jtag_frame_begin();
  jtag_put(1U, 1U);                           /* Select-DR-Scan */
  jtag_put(1U, 1U);                           /* Select-IR-Scan */
  jtag_put(0U, 1U);                           /* Capture-IR */
  jtag_put(0U, 1U);                           /* Shift-IR */

  for (n = ir_before; n; n--) {
    jtag_put(0U, 1U);                         /* Bypass before data */
  }
  for (n = ir_length; n; n--) {
    jtag_put((n == 1U) && (ir_after == 0U), ir & 1U);  /* Set IR bits，LSB 先发 */
    ir >>= 1;
  }
  if (ir_after) {
    for (n = ir_after - 1U; n; n--) {
      jtag_put(0U, 1U);                       /* Bypass after data */
    }
    jtag_put(1U, 1U);                         /* Exit1-IR */
  }

  jtag_put(1U, 1U);                           /* Update-IR */
  jtag_put(0U, 1U);                           /* Idle */
  jtag_frame_flush(false);
}


// JTAG Transfer I/O
//   request: A[3:2] RnW APnDP
//   data:    DATA[31:0]
//   return:  ACK[2:0]
//
// 拆段事务：段 1 为前导 + 旁路前 + 3 位请求（同时采样上一次传输返回的
// ACK，JTAG-DP 流水线语义）；ACK == OK 时段 2 移位 32 位数据并采样
// （读）或发送（写），ACK 异常时直接进入错误收尾（Exit1-DR）。
uint8_t JTAG_Transfer (uint32_t request, uint32_t *data) {
  uint32_t ack;
  uint32_t val;
  uint32_t n;
  uint32_t index = DAP_Data.jtag_dev.index;
  uint32_t bypass_after = DAP_Data.jtag_dev.count - index - 1U;
  uint32_t ack_pos;

  /* 段 1：Select-DR / Capture-DR / Shift-DR + 旁路前 + 请求位（采样 ACK） */
  jtag_frame_begin();
  jtag_put(1U, 1U);                           /* Select-DR-Scan */
  jtag_put(0U, 1U);                           /* Capture-DR */
  jtag_put(0U, 1U);                           /* Shift-DR */
  for (n = index; n; n--) {
    jtag_put(0U, 1U);                         /* Bypass before data */
  }
  jtag_put(0U, (request >> 1) & 1U);          /* Set RnW, Get ACK.0 */
  jtag_put(0U, (request >> 2) & 1U);          /* Set A2,  Get ACK.1 */
  jtag_put(0U, (request >> 3) & 1U);          /* Set A3,  Get ACK.2 */
  ack_pos = jtag_frame_bits - 3U;             /* RnW 周期在帧内的采样位置 */
  jtag_frame_flush(true);

  /* ACK 位映射：RnW 周期采样位 → ack.1，A2 周期采样位 → ack.0，A3 周期 → ack.2 */
  ack  = jtag_tdo_get(ack_pos) << 1;
  ack |= jtag_tdo_get(ack_pos + 1U) << 0;
  ack |= jtag_tdo_get(ack_pos + 2U) << 2;

  if (ack != DAP_TRANSFER_OK) {
    /* Exit on error */
    jtag_put(1U, 1U);                         /* Exit1-DR */
  } else if (request & DAP_TRANSFER_RnW) {
    /* Read transfer: 段 2a 采样 32 位数据（LSB 先发），TDI 保持 1 */
    for (n = 0U; n < 32U; n++) {
      /* 无 bypass after 时 D31 采样与 Exit1-DR 重合 */
      jtag_put((n == 31U) && (bypass_after == 0U), 1U);
    }
    for (n = bypass_after; n; n--) {
      jtag_put(0U, 1U);                       /* Bypass after data */
    }
    if (bypass_after) {
      jtag_put(1U, 1U);                       /* Exit1-DR */
    }
    jtag_frame_flush(true);
    val = jtag_tdo_word();
    if (data) {
      *data = val;
    }
  } else {
    /* Write transfer: 段 2b 发送 32 位数据（LSB 先发） */
    val = *data;
    for (n = 32U; n; n--) {
      /* 无 bypass after 时 D31 与 Exit1-DR 重合 */
      jtag_put((n == 1U) && (bypass_after == 0U), val & 1U);
      val >>= 1;
    }
    for (n = bypass_after; n; n--) {
      jtag_put(0U, 1U);                       /* Bypass after data */
    }
    if (bypass_after) {
      jtag_put(1U, 1U);                       /* Exit1-DR */
    }
  }

  jtag_put(1U, 1U);                           /* Update-DR */
  jtag_put(0U, 1U);                           /* Idle */
  if (request & DAP_TRANSFER_TIMESTAMP) {
    DAP_Data.timestamp = TIMESTAMP_GET();
  }
  for (n = DAP_Data.transfer.idle_cycles; n; n--) {
    jtag_put(0U, 1U);                         /* Idle cycles */
  }
  jtag_frame_flush(false);

  return (uint8_t)ack;
}


// JTAG Read IDCODE
//   return: IDCODE read from JTAG device
//
// 位流：Select-DR / Capture-DR / Shift-DR 前导 + 旁路前段 + 32 位
// IDCODE 采样（LSB 先发，最后一位与 Exit1-DR 重合）+ Update-DR / Idle。
uint32_t JTAG_ReadIDCode (void) {
  uint32_t n;
  uint32_t index = DAP_Data.jtag_dev.index;

  jtag_frame_begin();
  jtag_put(1U, 1U);                           /* Select-DR-Scan */
  jtag_put(0U, 1U);                           /* Capture-DR */
  jtag_put(0U, 1U);                           /* Shift-DR */
  for (n = index; n; n--) {
    jtag_put(0U, 1U);                         /* Bypass before data */
  }
  for (n = 31U; n; n--) {
    jtag_put(0U, 1U);                         /* Get D0..D30 */
  }
  jtag_put(1U, 1U);                           /* Get D31 & Exit1-DR */
  jtag_put(1U, 1U);                           /* Update-DR */
  jtag_put(0U, 1U);                           /* Idle */
  jtag_frame_flush(true);

  return jtag_tdo_word();
}


// JTAG Write ABORT register
//   data:   value to write
//   return: none
//
// 位流：Select-DR / Capture-DR / Shift-DR 前导 + 旁路前段 + 请求位
// （RnW=0，A[3:2]=0）+ 32 位数据（LSB 先发）+ 旁路后段 + Exit1-DR /
// Update-DR / Idle。
void JTAG_WriteAbort (uint32_t data) {
  uint32_t n;
  uint32_t index = DAP_Data.jtag_dev.index;
  uint32_t bypass_after = DAP_Data.jtag_dev.count - index - 1U;

  jtag_frame_begin();
  jtag_put(1U, 1U);                           /* Select-DR-Scan */
  jtag_put(0U, 1U);                           /* Capture-DR */
  jtag_put(0U, 1U);                           /* Shift-DR */
  for (n = index; n; n--) {
    jtag_put(0U, 1U);                         /* Bypass before data */
  }
  jtag_put(0U, 0U);                           /* Set RnW=0 (Write) */
  jtag_put(0U, 0U);                           /* Set A2=0 */
  jtag_put(0U, 0U);                           /* Set A3=0 */
  for (n = 32U; n; n--) {
    /* 无 bypass after 时 D31 与 Exit1-DR 重合 */
    jtag_put((n == 1U) && (bypass_after == 0U), data & 1U);
    data >>= 1;
  }
  for (n = bypass_after; n; n--) {
    jtag_put(0U, 1U);                         /* Bypass after data */
  }
  if (bypass_after) {
    jtag_put(1U, 1U);                         /* Exit1-DR */
  }
  jtag_put(1U, 1U);                           /* Update-DR */
  jtag_put(0U, 1U);                           /* Idle */
  jtag_frame_flush(false);
}


#endif
