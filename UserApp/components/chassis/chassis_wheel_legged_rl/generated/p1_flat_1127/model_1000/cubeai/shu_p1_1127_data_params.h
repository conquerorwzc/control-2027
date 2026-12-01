/**
  ******************************************************************************
  * @file    shu_p1_1127_data_params.h
  * @author  AST Embedded Analytics Research Platform
  * @date    2026-12-01T20:50:06+0800
  * @brief   AI Tool Automatic Code Generator for Embedded NN computing
  ******************************************************************************
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  ******************************************************************************
  */

#ifndef SHU_P1_1127_DATA_PARAMS_H
#define SHU_P1_1127_DATA_PARAMS_H

/*
 * 内存容量与地址表
 * 本模型仅有 1 段激活区 RAM 和 1 段只读权重。
 * 激活区需要 1140 字节，包含两路输入、输出和可复用中间结果。
 * 权重有效载荷为 158884 字节，即 39721 个 FP32 参数。
 * 容量宏以字节计，不能当作 float 元素个数分配。
 * 应用可静态分配 AI_ALIGNED(4) ai_u8 activations[AI_SHU_P1_1127_DATA_ACTIVATIONS_SIZE]，
 * 并把地址放进 ai_handle activations_map[1] 交给 create_and_init。
 * 本中文注释为阅读补充，重新生成时需重新补注释。
 */

#include "ai_platform.h"

/*
#define AI_SHU_P1_1127_DATA_WEIGHTS_PARAMS \
  (AI_HANDLE_PTR(&ai_shu_p1_1127_data_weights_params[1]))
*/

#define AI_SHU_P1_1127_DATA_CONFIG               (NULL)


#define AI_SHU_P1_1127_DATA_ACTIVATIONS_SIZES \
  { 1140, }
#define AI_SHU_P1_1127_DATA_ACTIVATIONS_SIZE     (1140)
#define AI_SHU_P1_1127_DATA_ACTIVATIONS_COUNT    (1)
#define AI_SHU_P1_1127_DATA_ACTIVATION_1_SIZE    (1140)



#define AI_SHU_P1_1127_DATA_WEIGHTS_SIZES \
  { 158884, }
#define AI_SHU_P1_1127_DATA_WEIGHTS_SIZE         (158884)
#define AI_SHU_P1_1127_DATA_WEIGHTS_COUNT        (1)
#define AI_SHU_P1_1127_DATA_WEIGHT_1_SIZE        (158884)



#define AI_SHU_P1_1127_DATA_ACTIVATIONS_TABLE_GET() \
  (&g_shu_p1_1127_activations_table[1])

extern ai_handle g_shu_p1_1127_activations_table[1 + 2];



#define AI_SHU_P1_1127_DATA_WEIGHTS_TABLE_GET() \
  (&g_shu_p1_1127_weights_table[1])

extern ai_handle g_shu_p1_1127_weights_table[1 + 2];


#endif    /* SHU_P1_1127_DATA_PARAMS_H */
