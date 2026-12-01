/**
  ******************************************************************************
  * @file    shu_p1_1127_data.c
  * @author  AST Embedded Analytics Research Platform
  * @date    2026-12-01T20:50:06+0800
  * @brief   AI Tool Automatic Code Generator for Embedded NN computing
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  ******************************************************************************
  */
/*
 * 把生成的存储描述交给 Runtime
 * 激活区描述保存 RAM 的容量，实际 RAM 地址由应用在初始化时传入。
 * 权重区描述默认指向 data_params.c 中的 const 权重数组。
 * data_params_get 将这两份描述绑定到 ai_network_params；
 * 随后主文件中的 init 会据此为所有张量设置实际地址。
 * 这里使用 U8 描述内存块，所以 shape 中的 1140 和 158884 表示字节容量。
 * 真正的网络输入、输出和中间张量仍按 FP32 计算。
 * 本中文注释为阅读补充，重新生成时需重新补注释。
 */

#include "shu_p1_1127_data.h"
#include "ai_platform_interface.h"

AI_API_DECLARE_BEGIN
/*
 * 初始 data 地址为 NULL；应用传入激活区后才有可写的实际地址。
 */
ai_buffer g_shu_p1_1127_data_map_activations[AI_SHU_P1_1127_DATA_ACTIVATIONS_COUNT] = {
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 1140, 1, 1),
    1140, NULL, NULL),    /* heap_overlay_pool */
  };
ai_buffer g_shu_p1_1127_data_map_weights[AI_SHU_P1_1127_DATA_WEIGHTS_COUNT] = {
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 158884, 1, 1),
    158884, NULL, s_shu_p1_1127_weights_array_u64),   /* weights_array */
  };


/*!
 * @brief Get network activations buffer initialized struct.
 * @ingroup shu_p1_1127_data
 * @param[in] ptr a pointer to the activations array storage area
 * @return an ai_buffer initialized struct
 */
AI_DEPRECATED
AI_API_ENTRY
ai_buffer ai_shu_p1_1127_data_activations_buffer_get(const ai_handle ptr)
{
  ai_buffer buf = AI_BUFFER_INIT(
    AI_FLAG_NONE, AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, AI_SHU_P1_1127_DATA_ACTIVATIONS_SIZE, 1, AI_SHU_P1_1127_DATA_ACTIVATIONS_COUNT),
    AI_SHU_P1_1127_DATA_ACTIVATIONS_SIZE,
    NULL, ptr);
  return buf;
}

/*!
 * @brief Get network weights buffer initialized struct.
 * @ingroup shu_p1_1127_data
 * @param[in] ptr a pointer to the weights array storage area
 * @return an ai_buffer initialized struct
 */
AI_DEPRECATED
AI_API_ENTRY
ai_buffer ai_shu_p1_1127_data_weights_buffer_get(const ai_handle ptr)
{
  ai_buffer buf = AI_BUFFER_INIT(
    AI_FLAG_NONE, AI_BUFFER_FORMAT_U8|AI_BUFFER_FMT_FLAG_CONST,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, AI_SHU_P1_1127_DATA_WEIGHTS_SIZE, 1, AI_SHU_P1_1127_DATA_WEIGHTS_COUNT),
    AI_SHU_P1_1127_DATA_WEIGHTS_SIZE,
    NULL, ptr);
  return buf;
}


/*!
 * @brief Get network weights array pointer as a handle ptr.
 * @ingroup shu_p1_1127_data
 * @return a ai_handle pointer to the weights array
 */
AI_DEPRECATED
AI_API_ENTRY
ai_handle ai_shu_p1_1127_data_weights_get(void)
{
  return AI_HANDLE_PTR(g_shu_p1_1127_weights_table);

}


/*!
 * @brief Get network params configuration data structure.
 * @ingroup shu_p1_1127_data
 * @return true if a valid configuration is present, false otherwise
 */
AI_API_ENTRY
/*
 * 仅组装内存描述，不执行网络。检查 params 指针后，绑定只读权重和可写激活描述。
 */
ai_bool ai_shu_p1_1127_data_params_get(ai_network_params* params)
{
  if (!params) return false;
  
  const ai_buffer_array map_activations = 
    AI_BUFFER_ARRAY_OBJ_INIT(AI_FLAG_NONE, AI_SHU_P1_1127_DATA_ACTIVATIONS_COUNT, g_shu_p1_1127_data_map_activations);
  
  const ai_buffer_array map_weights = 
    AI_BUFFER_ARRAY_OBJ_INIT(AI_FLAG_NONE, AI_SHU_P1_1127_DATA_WEIGHTS_COUNT, g_shu_p1_1127_data_map_weights);

  return ai_platform_bind_network_params(params, &map_weights, &map_activations);
}


AI_API_DECLARE_END
