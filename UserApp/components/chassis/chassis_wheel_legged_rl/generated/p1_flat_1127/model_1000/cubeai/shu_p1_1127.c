/**
  ******************************************************************************
  * @file    shu_p1_1127.c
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
 * 计算图与运行入口
 * 这个文件用 ST 的宏建立张量、层以及它们的连接，再调用 Runtime 执行计算。
 * Encoder 的全连接宽度为 130 -> 128 -> 64 -> 3，前两层后接 ELU。
 * Encoder 输出为机体系 vx/vy/vz 估计，单位 m/s。
 * Slice 拆出 obs 的基础帧 26 项和跳高请求 1 项，Concat 按
 * [基础帧26, 估速3, 跳高请求1] 拼成 Actor 的 30 项输入。
 * Actor 为 30 -> 128 -> 64 -> 32 -> 6，前三层后接 ELU，末层为线性输出。
 * 层声明在文件中大体按逆序出现；执行起点是 encoder 第一层，
 * 顺序由各层的下一层指针连接，不能用源文件出现顺序推断执行顺序。
 * Gemm 是带权重和偏置的全连接运算，推理期间权重固定。
 * 本中文注释为阅读补充。ST 工具重新生成文件时会覆盖这些注释。
 */

#include "shu_p1_1127.h"
#include "shu_p1_1127_data.h"

#include "ai_platform.h"
#include "ai_platform_interface.h"
#include "ai_math_helpers.h"

#include "core_common.h"
#include "core_convert.h"

#include "layers.h"



#undef AI_NET_OBJ_INSTANCE
#define AI_NET_OBJ_INSTANCE g_shu_p1_1127
 
#undef AI_SHU_P1_1127_MODEL_SIGNATURE
#define AI_SHU_P1_1127_MODEL_SIGNATURE     "0xca1c0f9d00e8791b00785e22883e7175"

#ifndef AI_TOOLS_REVISION_ID
#define AI_TOOLS_REVISION_ID     ""
#endif

#undef AI_TOOLS_DATE_TIME
#define AI_TOOLS_DATE_TIME   "2026-12-01T20:50:06+0800"

#undef AI_TOOLS_COMPILE_TIME
#define AI_TOOLS_COMPILE_TIME    __DATE__ " " __TIME__

#undef AI_SHU_P1_1127_N_BATCHES
#define AI_SHU_P1_1127_N_BATCHES         (1)

/*
 * 这两张映射表在初始化时接收各段 RAM/权重基址，后面的张量地址由基址加字节偏移得到。
 */
static ai_ptr g_shu_p1_1127_activations_map[1] = AI_C_ARRAY_INIT;
static ai_ptr g_shu_p1_1127_weights_map[1] = AI_C_ARRAY_INIT;



/**  Array declarations section  **********************************************/
/* Array#0 */
/*
 * 数组描述记录底层数据格式、指针和元素个数。_weights/_bias 为常量参数，_output 为计算结果或输入。
 */
AI_ARRAY_OBJ_DECLARE(
  obs_history_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 130, AI_STATIC)

/* Array#1 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#2 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#3 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#4 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#5 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 3, AI_STATIC)

/* Array#6 */
AI_ARRAY_OBJ_DECLARE(
  obs_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 27, AI_STATIC)

/* Array#7 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#8 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 26, AI_STATIC)

/* Array#9 */
AI_ARRAY_OBJ_DECLARE(
  _Concat_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 30, AI_STATIC)

/* Array#10 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#11 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#12 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#13 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#14 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#15 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#16 */
AI_ARRAY_OBJ_DECLARE(
  actions_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 6, AI_STATIC)

/* Array#17 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 16640, AI_STATIC)

/* Array#18 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#19 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 8192, AI_STATIC)

/* Array#20 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#21 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 192, AI_STATIC)

/* Array#22 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 3, AI_STATIC)

/* Array#23 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 3840, AI_STATIC)

/* Array#24 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#25 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 8192, AI_STATIC)

/* Array#26 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#27 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 2048, AI_STATIC)

/* Array#28 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#29 */
AI_ARRAY_OBJ_DECLARE(
  actions_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 192, AI_STATIC)

/* Array#30 */
AI_ARRAY_OBJ_DECLARE(
  actions_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/**  Tensor declarations section  *********************************************/
/* Tensor #0 */
/*
 * 张量描述在数组之上增加形状与步长。维度元组依 ST 的 BCWH 布局，不能照抄成应用数组索引。
 */
AI_TENSOR_OBJ_DECLARE(
  _Concat_output_0_output, AI_STATIC,
  0, 0x0,
  AI_SHAPE_INIT(4, 1, 30, 1, 1), AI_STRIDE_INIT(4, 4, 4, 120, 120),
  1, &_Concat_output_0_output_array, NULL)

/* Tensor #1 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_1_output_0_output, AI_STATIC,
  1, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_1_output_0_output_array, NULL)

/* Tensor #2 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_output_0_output, AI_STATIC,
  2, 0x0,
  AI_SHAPE_INIT(4, 1, 26, 1, 1), AI_STRIDE_INIT(4, 4, 4, 104, 104),
  1, &_Slice_output_0_output_array, NULL)

/* Tensor #3 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_bias, AI_STATIC,
  3, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_actor_actor_0_Gemm_output_0_bias_array, NULL)

/* Tensor #4 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_output, AI_STATIC,
  4, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_actor_actor_0_Gemm_output_0_output_array, NULL)

/* Tensor #5 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_weights, AI_STATIC,
  5, 0x0,
  AI_SHAPE_INIT(4, 30, 128, 1, 1), AI_STRIDE_INIT(4, 4, 120, 15360, 15360),
  1, &_actor_actor_0_Gemm_output_0_weights_array, NULL)

/* Tensor #6 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_output, AI_STATIC,
  6, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_actor_actor_1_Elu_output_0_output_array, NULL)

/* Tensor #7 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_bias, AI_STATIC,
  7, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_actor_actor_2_Gemm_output_0_bias_array, NULL)

/* Tensor #8 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_output, AI_STATIC,
  8, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_actor_actor_2_Gemm_output_0_output_array, NULL)

/* Tensor #9 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_weights, AI_STATIC,
  9, 0x0,
  AI_SHAPE_INIT(4, 128, 64, 1, 1), AI_STRIDE_INIT(4, 4, 512, 32768, 32768),
  1, &_actor_actor_2_Gemm_output_0_weights_array, NULL)

/* Tensor #10 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_output, AI_STATIC,
  10, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_actor_actor_3_Elu_output_0_output_array, NULL)

/* Tensor #11 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_bias, AI_STATIC,
  11, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_actor_actor_4_Gemm_output_0_bias_array, NULL)

/* Tensor #12 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_output, AI_STATIC,
  12, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_actor_actor_4_Gemm_output_0_output_array, NULL)

/* Tensor #13 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_weights, AI_STATIC,
  13, 0x0,
  AI_SHAPE_INIT(4, 64, 32, 1, 1), AI_STRIDE_INIT(4, 4, 256, 8192, 8192),
  1, &_actor_actor_4_Gemm_output_0_weights_array, NULL)

/* Tensor #14 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_output, AI_STATIC,
  14, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_actor_actor_5_Elu_output_0_output_array, NULL)

/* Tensor #15 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_bias, AI_STATIC,
  15, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_encoder_encoder_0_Gemm_output_0_bias_array, NULL)

/* Tensor #16 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_output, AI_STATIC,
  16, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_encoder_encoder_0_Gemm_output_0_output_array, NULL)

/* Tensor #17 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_weights, AI_STATIC,
  17, 0x0,
  AI_SHAPE_INIT(4, 130, 128, 1, 1), AI_STRIDE_INIT(4, 4, 520, 66560, 66560),
  1, &_encoder_encoder_0_Gemm_output_0_weights_array, NULL)

/* Tensor #18 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_output, AI_STATIC,
  18, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_encoder_encoder_1_Elu_output_0_output_array, NULL)

/* Tensor #19 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_bias, AI_STATIC,
  19, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_encoder_encoder_2_Gemm_output_0_bias_array, NULL)

/* Tensor #20 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_output, AI_STATIC,
  20, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_encoder_encoder_2_Gemm_output_0_output_array, NULL)

/* Tensor #21 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_weights, AI_STATIC,
  21, 0x0,
  AI_SHAPE_INIT(4, 128, 64, 1, 1), AI_STRIDE_INIT(4, 4, 512, 32768, 32768),
  1, &_encoder_encoder_2_Gemm_output_0_weights_array, NULL)

/* Tensor #22 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_output, AI_STATIC,
  22, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_encoder_encoder_3_Elu_output_0_output_array, NULL)

/* Tensor #23 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_bias, AI_STATIC,
  23, 0x0,
  AI_SHAPE_INIT(4, 1, 3, 1, 1), AI_STRIDE_INIT(4, 4, 4, 12, 12),
  1, &_encoder_encoder_4_Gemm_output_0_bias_array, NULL)

/* Tensor #24 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_output, AI_STATIC,
  24, 0x0,
  AI_SHAPE_INIT(4, 1, 3, 1, 1), AI_STRIDE_INIT(4, 4, 4, 12, 12),
  1, &_encoder_encoder_4_Gemm_output_0_output_array, NULL)

/* Tensor #25 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_weights, AI_STATIC,
  25, 0x0,
  AI_SHAPE_INIT(4, 64, 3, 1, 1), AI_STRIDE_INIT(4, 4, 256, 768, 768),
  1, &_encoder_encoder_4_Gemm_output_0_weights_array, NULL)

/* Tensor #26 */
AI_TENSOR_OBJ_DECLARE(
  actions_bias, AI_STATIC,
  26, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &actions_bias_array, NULL)

/* Tensor #27 */
AI_TENSOR_OBJ_DECLARE(
  actions_output, AI_STATIC,
  27, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &actions_output_array, NULL)

/* Tensor #28 */
AI_TENSOR_OBJ_DECLARE(
  actions_weights, AI_STATIC,
  28, 0x0,
  AI_SHAPE_INIT(4, 32, 6, 1, 1), AI_STRIDE_INIT(4, 4, 128, 768, 768),
  1, &actions_weights_array, NULL)

/* Tensor #29 */
AI_TENSOR_OBJ_DECLARE(
  obs_history_output, AI_STATIC,
  29, 0x0,
  AI_SHAPE_INIT(4, 1, 130, 1, 1), AI_STRIDE_INIT(4, 4, 4, 520, 520),
  1, &obs_history_output_array, NULL)

/* Tensor #30 */
AI_TENSOR_OBJ_DECLARE(
  obs_output, AI_STATIC,
  30, 0x0,
  AI_SHAPE_INIT(4, 1, 27, 1, 1), AI_STRIDE_INIT(4, 4, 4, 108, 108),
  1, &obs_output_array, NULL)



/**  Layer declarations section  **********************************************/


/*
 * 每个 chain 将输入列表、输出列表、权重/偏置列表等交给一层。紧随其后的 layer 指定算子和下一层地址。
 */
AI_TENSOR_CHAIN_OBJ_DECLARE(
  actions_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_5_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &actions_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &actions_weights, &actions_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 六维动作分支。全连接 y=W*x+b。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  actions_layer, 23,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &actions_chain,
  NULL, &actions_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _actor_actor_5_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _actor_actor_5_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _actor_actor_5_Elu_output_0_nl_params_data, _actor_actor_5_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_5_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 六维动作分支。ELU 激活，alpha=1，正半轴为 x，负半轴为 exp(x)-1。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_layer, 22,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_actor_actor_5_Elu_output_0_chain,
  NULL, &actions_layer, AI_STATIC, 
  .nl_params = &_actor_actor_5_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_actor_actor_4_Gemm_output_0_weights, &_actor_actor_4_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 六维动作分支。全连接 y=W*x+b。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_layer, 21,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_actor_actor_4_Gemm_output_0_chain,
  NULL, &_actor_actor_5_Elu_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _actor_actor_3_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _actor_actor_3_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _actor_actor_3_Elu_output_0_nl_params_data, _actor_actor_3_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 六维动作分支。ELU 激活，alpha=1，正半轴为 x，负半轴为 exp(x)-1。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_layer, 20,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_actor_actor_3_Elu_output_0_chain,
  NULL, &_actor_actor_4_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_actor_actor_3_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_actor_actor_2_Gemm_output_0_weights, &_actor_actor_2_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 六维动作分支。全连接 y=W*x+b。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_layer, 19,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_actor_actor_2_Gemm_output_0_chain,
  NULL, &_actor_actor_3_Elu_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _actor_actor_1_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _actor_actor_1_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _actor_actor_1_Elu_output_0_nl_params_data, _actor_actor_1_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 六维动作分支。ELU 激活，alpha=1，正半轴为 x，负半轴为 exp(x)-1。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_layer, 18,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_actor_actor_1_Elu_output_0_chain,
  NULL, &_actor_actor_2_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_actor_actor_1_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_actor_actor_0_Gemm_output_0_weights, &_actor_actor_0_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 六维动作分支。全连接 y=W*x+b。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_layer, 17,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_actor_actor_0_Gemm_output_0_chain,
  NULL, &_actor_actor_1_Elu_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Concat_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 3, &_Slice_output_0_output, &_encoder_encoder_4_Gemm_output_0_output, &_Slice_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 拼接基础帧、估速和跳高请求。沿指定轴拼接张量。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _Concat_output_0_layer, 16,
  CONCAT_TYPE, 0x0, NULL,
  concat, forward_concat,
  &_Concat_output_0_chain,
  NULL, &_actor_actor_0_Gemm_output_0_layer, AI_STATIC, 
  .axis = AI_SHAPE_CHANNEL, 
)


AI_STATIC_CONST ai_u8 _Slice_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_output_0_axes_data, _Slice_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_output_0_starts_data[] = { 0 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_output_0_starts_data, _Slice_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_output_0_ends_data[] = { 26 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_output_0_ends_data, _Slice_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 从当前观测截取基础帧或跳高请求。按生成的起止下标截取张量。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _Slice_output_0_layer, 10,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_output_0_chain,
  NULL, &_Concat_output_0_layer, AI_STATIC, 
  .axes = &_Slice_output_0_axes, 
  .starts = &_Slice_output_0_starts, 
  .ends = &_Slice_output_0_ends, 
)


AI_STATIC_CONST ai_u8 _Slice_1_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_1_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_1_output_0_axes_data, _Slice_1_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_1_output_0_starts_data[] = { 26 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_1_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_1_output_0_starts_data, _Slice_1_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_1_output_0_ends_data[] = { 27 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_1_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_1_output_0_ends_data, _Slice_1_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 从当前观测截取基础帧或跳高请求。按生成的起止下标截取张量。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _Slice_1_output_0_layer, 15,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_1_output_0_chain,
  NULL, &_Slice_output_0_layer, AI_STATIC, 
  .axes = &_Slice_1_output_0_axes, 
  .starts = &_Slice_1_output_0_starts, 
  .ends = &_Slice_1_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_encoder_encoder_4_Gemm_output_0_weights, &_encoder_encoder_4_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 历史速度估计分支。全连接 y=W*x+b。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_layer, 5,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_encoder_encoder_4_Gemm_output_0_chain,
  NULL, &_Slice_1_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _encoder_encoder_3_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _encoder_encoder_3_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _encoder_encoder_3_Elu_output_0_nl_params_data, _encoder_encoder_3_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 历史速度估计分支。ELU 激活，alpha=1，正半轴为 x，负半轴为 exp(x)-1。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_layer, 4,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_encoder_encoder_3_Elu_output_0_chain,
  NULL, &_encoder_encoder_4_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_encoder_encoder_3_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_encoder_encoder_2_Gemm_output_0_weights, &_encoder_encoder_2_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 历史速度估计分支。全连接 y=W*x+b。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_layer, 3,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_encoder_encoder_2_Gemm_output_0_chain,
  NULL, &_encoder_encoder_3_Elu_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _encoder_encoder_1_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _encoder_encoder_1_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _encoder_encoder_1_Elu_output_0_nl_params_data, _encoder_encoder_1_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 历史速度估计分支。ELU 激活，alpha=1，正半轴为 x，负半轴为 exp(x)-1。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_layer, 2,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_encoder_encoder_1_Elu_output_0_chain,
  NULL, &_encoder_encoder_2_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_encoder_encoder_1_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_history_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_encoder_encoder_0_Gemm_output_0_weights, &_encoder_encoder_0_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

/*
 * 历史速度估计分支。全连接 y=W*x+b。
 * 下一层指针决定该节点执行后的去向。
 */
AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_layer, 1,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_encoder_encoder_0_Gemm_output_0_chain,
  NULL, &_encoder_encoder_1_Elu_output_0_layer, AI_STATIC, 
)


/*
 * 这里按工具接口版本选择网络对象的存储描述形式，两个分支表达同一模型。网络入口指向 encoder 第一层。
 */
#if (AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 158884, 1, 1),
    158884, NULL, NULL),
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 1140, 1, 1),
    1140, NULL, NULL),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_SHU_P1_1127_IN_NUM, &obs_output, &obs_history_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_SHU_P1_1127_OUT_NUM, &actions_output),
  &_encoder_encoder_0_Gemm_output_0_layer, 0xf242ae42, NULL)

#else

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 158884, 1, 1),
      158884, NULL, NULL)
  ),
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 1140, 1, 1),
      1140, NULL, NULL)
  ),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_SHU_P1_1127_IN_NUM, &obs_output, &obs_history_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_SHU_P1_1127_OUT_NUM, &actions_output),
  &_encoder_encoder_0_Gemm_output_0_layer, 0xf242ae42, NULL)

#endif	/*(AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)*/



/******************************************************************************/
AI_DECLARE_STATIC
/*
 * 绑定 1140 字节激活 RAM。所有 +数字 都是字节偏移。
 * obs 在 0，history 在 108，输出 actions 最终也在 0。
 * 不同生命周期的中间张量复用内存，因此不能跨 run 保存指向中间数据的指针。
 * 这种复用使得激活区小于所有层输出容量之和。
 */
ai_bool shu_p1_1127_configure_activations(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_activations_map(g_shu_p1_1127_activations_map, 1, params)) {
    /* Updating activations (byte) offsets */
    
    obs_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    obs_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    obs_history_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    obs_history_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    _encoder_encoder_0_Gemm_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 628);
    _encoder_encoder_0_Gemm_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 628);
    _encoder_encoder_1_Elu_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    _encoder_encoder_1_Elu_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    _encoder_encoder_2_Gemm_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 620);
    _encoder_encoder_2_Gemm_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 620);
    _encoder_encoder_3_Elu_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    _encoder_encoder_3_Elu_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    _encoder_encoder_4_Gemm_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 364);
    _encoder_encoder_4_Gemm_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 364);
    _Slice_1_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    _Slice_1_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 108);
    _Slice_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 112);
    _Slice_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 112);
    _Concat_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 216);
    _Concat_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 216);
    _actor_actor_0_Gemm_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 336);
    _actor_actor_0_Gemm_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 336);
    _actor_actor_1_Elu_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 336);
    _actor_actor_1_Elu_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 336);
    _actor_actor_2_Gemm_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    _actor_actor_2_Gemm_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    _actor_actor_3_Elu_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 256);
    _actor_actor_3_Elu_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 256);
    _actor_actor_4_Gemm_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    _actor_actor_4_Gemm_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    _actor_actor_5_Elu_output_0_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 128);
    _actor_actor_5_Elu_output_0_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 128);
    actions_output_array.data = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    actions_output_array.data_start = AI_PTR(g_shu_p1_1127_activations_map[0] + 0);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_ACTIVATIONS);
  return false;
}




/******************************************************************************/
AI_DECLARE_STATIC
/*
 * 按生成器布局把每个全连接层的矩阵和偏置绑定到只读权重基址。
 * 例如 encoder 首层矩阵 130*128*4=66560 字节，随后紧接 128 个偏置。
 * format 的 CONST 标记告诉 Runtime 这是只读存储。
 */
ai_bool shu_p1_1127_configure_weights(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_weights_map(g_shu_p1_1127_weights_map, 1, params)) {
    /* Updating weights (byte) offsets */
    
    _encoder_encoder_0_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_0_Gemm_output_0_weights_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 0);
    _encoder_encoder_0_Gemm_output_0_weights_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 0);
    _encoder_encoder_0_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_0_Gemm_output_0_bias_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 66560);
    _encoder_encoder_0_Gemm_output_0_bias_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 66560);
    _encoder_encoder_2_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_2_Gemm_output_0_weights_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 67072);
    _encoder_encoder_2_Gemm_output_0_weights_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 67072);
    _encoder_encoder_2_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_2_Gemm_output_0_bias_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 99840);
    _encoder_encoder_2_Gemm_output_0_bias_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 99840);
    _encoder_encoder_4_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_4_Gemm_output_0_weights_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 100096);
    _encoder_encoder_4_Gemm_output_0_weights_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 100096);
    _encoder_encoder_4_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_4_Gemm_output_0_bias_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 100864);
    _encoder_encoder_4_Gemm_output_0_bias_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 100864);
    _actor_actor_0_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_0_Gemm_output_0_weights_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 100876);
    _actor_actor_0_Gemm_output_0_weights_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 100876);
    _actor_actor_0_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_0_Gemm_output_0_bias_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 116236);
    _actor_actor_0_Gemm_output_0_bias_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 116236);
    _actor_actor_2_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_2_Gemm_output_0_weights_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 116748);
    _actor_actor_2_Gemm_output_0_weights_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 116748);
    _actor_actor_2_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_2_Gemm_output_0_bias_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 149516);
    _actor_actor_2_Gemm_output_0_bias_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 149516);
    _actor_actor_4_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_4_Gemm_output_0_weights_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 149772);
    _actor_actor_4_Gemm_output_0_weights_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 149772);
    _actor_actor_4_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_4_Gemm_output_0_bias_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 157964);
    _actor_actor_4_Gemm_output_0_bias_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 157964);
    actions_weights_array.format |= AI_FMT_FLAG_CONST;
    actions_weights_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 158092);
    actions_weights_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 158092);
    actions_bias_array.format |= AI_FMT_FLAG_CONST;
    actions_bias_array.data = AI_PTR(g_shu_p1_1127_weights_map[0] + 158860);
    actions_bias_array.data_start = AI_PTR(g_shu_p1_1127_weights_map[0] + 158860);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_WEIGHTS);
  return false;
}


/**  PUBLIC APIs SECTION  *****************************************************/



AI_DEPRECATED
AI_API_ENTRY
/*
 * 旧版网络报告接口，获取模型和 Runtime 信息。新接入优先使用 get_report。
 */
ai_bool ai_shu_p1_1127_get_info(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_SHU_P1_1127_MODEL_NAME,
      .model_signature   = AI_SHU_P1_1127_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 44297,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .params            = AI_STRUCT_INIT,
      .activations       = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0xf242ae42,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}



AI_API_ENTRY
/*
 * 填充网络报告，用于检查模型名称、输入输出及 Runtime 版本。network 为已创建句柄，report 指向调用者的报告结构。
 */
ai_bool ai_shu_p1_1127_get_report(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_SHU_P1_1127_MODEL_NAME,
      .model_signature   = AI_SHU_P1_1127_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 44297,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .map_signature     = AI_MAGIC_SIGNATURE,
      .map_weights       = AI_STRUCT_INIT,
      .map_activations   = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0xf242ae42,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}


AI_API_ENTRY
/*
 * 读取该网络记录的错误 type/code，供初始化或推理失败后定位。调用者应根据错误进入自己的安全处理。
 */
ai_error ai_shu_p1_1127_get_error(ai_handle network)
{
  return ai_platform_network_get_error(network);
}


AI_API_ENTRY
/*
 * 创建网络上下文并返回错误结构。network 是句柄变量的地址；这一步后还需 init 绑定存储区。
 */
ai_error ai_shu_p1_1127_create(
  ai_handle* network, const ai_buffer* network_config)
{
  return ai_platform_network_create(
    network, network_config, 
    AI_CONTEXT_OBJ(&AI_NET_OBJ_INSTANCE),
    AI_TOOLS_API_VERSION_MAJOR, AI_TOOLS_API_VERSION_MINOR, AI_TOOLS_API_VERSION_MICRO);
}


AI_API_ENTRY
/*
 * 组合初始化入口，应用通常只需调用一次。
 * network 传句柄变量地址，activations 传一段 RAM 指针组成的数组。
 * weights 传 NULL 时保留 data.c 的内置权重，传地址数组时覆盖默认权重地址。
 * 流程为 create -> data_params_get -> 覆盖各段地址 -> init。
 * 检查返回值的 type 是否为 AI_ERROR_NONE 后，才能进入正常推理。
 */
ai_error ai_shu_p1_1127_create_and_init(
  ai_handle* network, const ai_handle activations[], const ai_handle weights[])
{
  ai_error err;
  ai_network_params params;

  err = ai_shu_p1_1127_create(network, AI_SHU_P1_1127_DATA_CONFIG);
  if (err.type != AI_ERROR_NONE) {
    return err;
  }
  
  if (ai_shu_p1_1127_data_params_get(&params) != true) {
    err = ai_shu_p1_1127_get_error(*network);
    return err;
  }
#if defined(AI_SHU_P1_1127_DATA_ACTIVATIONS_COUNT)
  /* set the addresses of the activations buffers */
  for (ai_u16 idx=0; activations && idx<params.map_activations.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_activations, idx, activations[idx]);
  }
#endif
#if defined(AI_SHU_P1_1127_DATA_WEIGHTS_COUNT)
  /* set the addresses of the weight buffers */
  for (ai_u16 idx=0; weights && idx<params.map_weights.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_weights, idx, weights[idx]);
  }
#endif
  if (ai_shu_p1_1127_init(*network, &params) != true) {
    err = ai_shu_p1_1127_get_error(*network);
  }
  return err;
}


AI_API_ENTRY
/*
 * 取得输入 ai_buffer 描述数组及可选的数量。
 * 第 0 个为 obs，27 个 float；第 1 个为 obs_history，130 个 float。
 * 初始化后用 AI_BUFFER_DATA(&inputs[i], ai_float) 取得实际存储地址。
 * 这次生成的输入位于激活区；run 会复用该区，每次调用前都要重写两路完整数据。
 */
ai_buffer* ai_shu_p1_1127_inputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_inputs_get(network, n_buffer);
}


AI_API_ENTRY
/*
 * 取得输出 ai_buffer 描述数组及可选的数量，本模型输出数量为 1。
 * 第 0 个包含 actions[6]，通过 AI_BUFFER_DATA(&outputs[0], ai_float) 访问。
 * 输出位于激活区，下一次推理可能覆盖它，需在发布动作前复制到应用自己的数组。
 */
ai_buffer* ai_shu_p1_1127_outputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_outputs_get(network, n_buffer);
}


AI_API_ENTRY
/*
 * 交给 Runtime 销毁网络上下文；应用负责自己分配的激活缓冲区生命周期。
 */
ai_handle ai_shu_p1_1127_destroy(ai_handle network)
{
  return ai_platform_network_destroy(network);
}


AI_API_ENTRY
/*
 * 先初始化 Runtime 上下文，再分别绑定权重和激活地址，最后 post_init。返回 true 表示初始化各步骤成功。
 */
ai_bool ai_shu_p1_1127_init(
  ai_handle network, const ai_network_params* params)
{
  ai_network* net_ctx = AI_NETWORK_OBJ(ai_platform_network_init(network, params));
  ai_bool ok = true;

  if (!net_ctx) return false;
  ok &= shu_p1_1127_configure_weights(net_ctx, params);
  ok &= shu_p1_1127_configure_activations(net_ctx, params);

  ok &= ai_platform_network_post_init(network);

  return ok;
}


AI_API_ENTRY
/*
 * 执行一次完整 Encoder + Actor 前向计算，底层由 Runtime 遍历计算图。
 * input 指向两个 ai_buffer，output 指向一个 ai_buffer。
 * 返回已处理的 batch 数，本模型应为 1；还需在应用边界检查六维结果是否为有限数。
 * 调用方负责按 100 Hz 调度，函数内部没有控制周期、历史移位或电机下发逻辑。
 * 同一个句柄及其激活缓冲区应串行使用，避免任务并发覆盖中间结果。
 */
ai_i32 ai_shu_p1_1127_run(
  ai_handle network, const ai_buffer* input, ai_buffer* output)
{
  return ai_platform_network_process(network, input, output);
}


AI_API_ENTRY
/*
 * 调用同一个计算图处理接口，但输出描述传 NULL。初次集成优先用显式传输入输出描述的 run。
 */
ai_i32 ai_shu_p1_1127_forward(ai_handle network, const ai_buffer* input)
{
  return ai_platform_network_process(network, input, NULL);
}



#undef AI_SHU_P1_1127_MODEL_SIGNATURE
#undef AI_NET_OBJ_INSTANCE
#undef AI_TOOLS_DATE_TIME
#undef AI_TOOLS_COMPILE_TIME

