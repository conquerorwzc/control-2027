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
