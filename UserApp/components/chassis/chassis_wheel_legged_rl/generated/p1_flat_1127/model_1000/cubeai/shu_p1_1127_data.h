/**
  ******************************************************************************
  * @file    shu_p1_1127_data.h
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

#ifndef SHU_P1_1127_DATA_H
#define SHU_P1_1127_DATA_H

/*
 * 网络数据配置接口
 * 包含激活区、权重区及 ai_network_params 的获取入口。
 * 应用通常通过 create_and_init 间接调用 data_params_get。
 * AI_DEPRECATED 标记的函数保留给旧接口，初次接入优先使用组合初始化。
 * 这个头文件包含 data_params.h，其中声明精确的字节容量和地址表。
 * 本中文注释为阅读补充，重新生成时需重新补注释。
 */

#include "shu_p1_1127_config.h"
#include "shu_p1_1127_data_params.h"

AI_DEPRECATED
#define AI_SHU_P1_1127_DATA_ACTIVATIONS(ptr_)  \
  ai_shu_p1_1127_data_activations_buffer_get(AI_HANDLE_PTR(ptr_))

AI_DEPRECATED
#define AI_SHU_P1_1127_DATA_WEIGHTS(ptr_)  \
  ai_shu_p1_1127_data_weights_buffer_get(AI_HANDLE_PTR(ptr_))


AI_API_DECLARE_BEGIN


extern const ai_u64 s_shu_p1_1127_weights_array_u64[19861];



/*!
 * @brief Get network activations buffer initialized struct.
 * @ingroup shu_p1_1127_data
 * @param[in] ptr a pointer to the activations array storage area
 * @return an ai_buffer initialized struct
 */
AI_DEPRECATED
AI_API_ENTRY
ai_buffer ai_shu_p1_1127_data_activations_buffer_get(const ai_handle ptr);

/*!
 * @brief Get network weights buffer initialized struct.
 * @ingroup shu_p1_1127_data
 * @param[in] ptr a pointer to the weights array storage area
 * @return an ai_buffer initialized struct
 */
AI_DEPRECATED
AI_API_ENTRY
ai_buffer ai_shu_p1_1127_data_weights_buffer_get(const ai_handle ptr);

/*!
 * @brief Get network weights array pointer as a handle ptr.
 * @ingroup shu_p1_1127_data
 * @return a ai_handle pointer to the weights array
 */
AI_DEPRECATED
AI_API_ENTRY
ai_handle ai_shu_p1_1127_data_weights_get(void);


/*!
 * @brief Get network params configuration data structure.
 * @ingroup shu_p1_1127_data
 * @return true if a valid configuration is present, false otherwise
 */
AI_API_ENTRY
ai_bool ai_shu_p1_1127_data_params_get(ai_network_params* params);


AI_API_DECLARE_END

#endif /* SHU_P1_1127_DATA_H */

