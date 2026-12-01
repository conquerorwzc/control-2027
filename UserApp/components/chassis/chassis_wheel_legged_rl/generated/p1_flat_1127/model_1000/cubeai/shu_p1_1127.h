/**
  ******************************************************************************
  * @file    shu_p1_1127.h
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
#ifndef AI_SHU_P1_1127_H
#define AI_SHU_P1_1127_H

/*
 * 阅读入口
 * 本文件声明应用层调用的推理 API，建议先读本文件，再读 .c 底部的实现。
 * 完整图含历史速度估计器和 Actor。应用输入 obs[27]、obs_history[130]，输出 actions[6]。
 * obs 前 26 项是已限幅和缩放的基础帧，第 27 项为 jump_request_m，P1 为 0。
 * 历史为 5 帧基础观测，旧到新排列，末帧等于 obs 前 26 项。
 * 基础帧依次为运动指令 3、站高指令 1、机体角速度 3、单位重力 3、
 * 四髋相对默认角 4、六轴速度 6、上一策略拍原始动作 6。
 * 六轴顺序为左前、左后、左轮、右前、右后、右轮。
 * 网络输出是无量纲原始动作。位置残差缩放、轮速缩放、PD 和电机方向映射在应用层执行。
 * 推荐调用顺序为 create_and_init -> inputs_get/outputs_get -> 写入两路数据 -> run -> 读取动作。
 * 本中文注释为阅读补充。ST 工具重新生成文件时会覆盖这些注释。
 */

#include "shu_p1_1127_config.h"
#include "ai_platform.h"

/******************************************************************************/
#define AI_SHU_P1_1127_MODEL_NAME          "shu_p1_1127"
#define AI_SHU_P1_1127_ORIGIN_MODEL_NAME   "p1_flat_1127_model_1000"

/******************************************************************************/
/*
 * 激活缓冲区至少按 4 字节对齐。输入输出共享激活区的事实由后两个宏表达，宏值不等于输入输出数量。
 */
#define AI_SHU_P1_1127_ACTIVATIONS_ALIGNMENT   (4)
#define AI_SHU_P1_1127_INPUTS_IN_ACTIVATIONS   (4)
#define AI_SHU_P1_1127_OUTPUTS_IN_ACTIVATIONS  (4)

/******************************************************************************/
/*
 * 两路外部输入，分别占 108 和 520 字节。SIZE 为元素个数，SIZE_BYTES 为 memcpy 的字节数。
 */
#define AI_SHU_P1_1127_IN_NUM        (2)

AI_DEPRECATED
#define AI_SHU_P1_1127_IN \
  ai_shu_p1_1127_inputs_get(AI_HANDLE_NULL, NULL)

#define AI_SHU_P1_1127_IN_SIZE { \
  AI_SHU_P1_1127_IN_1_SIZE, \
  AI_SHU_P1_1127_IN_2_SIZE, \
}
#define AI_SHU_P1_1127_IN_SIZE_BYTES { \
  AI_SHU_P1_1127_IN_1_SIZE_BYTES, \
  AI_SHU_P1_1127_IN_2_SIZE_BYTES, \
}
#define AI_SHU_P1_1127_IN_1_FORMAT      (AI_BUFFER_FORMAT_FLOAT)
#define AI_SHU_P1_1127_IN_1_CHANNEL     (27)
#define AI_SHU_P1_1127_IN_1_SIZE        (27)
#define AI_SHU_P1_1127_IN_1_SIZE_BYTES  (108)
#define AI_SHU_P1_1127_IN_2_FORMAT      (AI_BUFFER_FORMAT_FLOAT)
#define AI_SHU_P1_1127_IN_2_CHANNEL     (130)
#define AI_SHU_P1_1127_IN_2_SIZE        (130)
#define AI_SHU_P1_1127_IN_2_SIZE_BYTES  (520)

/******************************************************************************/
/*
 * 仅一路六维输出，24 字节。上一动作观测保存本轮原始输出，首次运行置零。
 */
#define AI_SHU_P1_1127_OUT_NUM       (1)

AI_DEPRECATED
#define AI_SHU_P1_1127_OUT \
  ai_shu_p1_1127_outputs_get(AI_HANDLE_NULL, NULL)

#define AI_SHU_P1_1127_OUT_SIZE { \
  AI_SHU_P1_1127_OUT_1_SIZE, \
}
#define AI_SHU_P1_1127_OUT_SIZE_BYTES { \
  AI_SHU_P1_1127_OUT_1_SIZE_BYTES, \
}
#define AI_SHU_P1_1127_OUT_1_FORMAT      (AI_BUFFER_FORMAT_FLOAT)
#define AI_SHU_P1_1127_OUT_1_CHANNEL     (6)
#define AI_SHU_P1_1127_OUT_1_SIZE        (6)
#define AI_SHU_P1_1127_OUT_1_SIZE_BYTES  (24)

/******************************************************************************/
/*
 * ST 转换后计算图的节点数，包含 Slice/Concat 等操作；不等于神经元个数。
 */
#define AI_SHU_P1_1127_N_NODES (15)


AI_API_DECLARE_BEGIN

/*!
 * @defgroup shu_p1_1127
 * @brief Public neural network APIs
 * @details This is the header for the network public APIs declarations
 * for interfacing a generated network model.
 * @details The public neural network APIs hide the structure of the network
 * and offer a set of interfaces to create, initialize, query, configure, 
 * run and destroy a network instance.
 * To handle this, an opaque handler to the network context is provided 
 * on creation.
 * The APIs are meant as stadard interfaces for the calling code; depending on
 * the supported platforms and the models, different implementations could be
 * available.
 */

/******************************************************************************/
/*! Public API Functions Declarations */

/*!
 * @brief Get network library info as a datastruct.
 * @ingroup shu_p1_1127
 * @param[in] network: the handler to the network context
 * @param[out] report a pointer to the report struct where to
 * store network info. See @ref ai_network_report struct for details
 * @return a boolean reporting the exit status of the API
 */
AI_DEPRECATED
AI_API_ENTRY
/*
 * 旧版网络报告接口，获取模型和 Runtime 信息。新接入优先使用 get_report。
 */
ai_bool ai_shu_p1_1127_get_info(
  ai_handle network, ai_network_report* report);



/*!
 * @brief Get network library report as a datastruct.
 * @ingroup shu_p1_1127
 * @param[in] network: the handler to the network context
 * @param[out] report a pointer to the report struct where to
 * store network info. See @ref ai_network_report struct for details
 * @return a boolean reporting the exit status of the API
 */
AI_API_ENTRY
/*
 * 填充网络报告，用于检查模型名称、输入输出及 Runtime 版本。network 为已创建句柄，report 指向调用者的报告结构。
 */
ai_bool ai_shu_p1_1127_get_report(
  ai_handle network, ai_network_report* report);


/*!
 * @brief Get first network error code.
 * @ingroup shu_p1_1127
 * @details Get an error code related to the 1st error generated during
 * network processing. The error code is structure containing an 
 * error type indicating the type of error with an associated error code
 * Note: after this call the error code is internally reset to AI_ERROR_NONE
 * @param network an opaque handle to the network context
 * @return an error type/code pair indicating both the error type and code
 * see @ref ai_error for struct definition
 */
AI_API_ENTRY
/*
 * 读取该网络记录的错误 type/code，供初始化或推理失败后定位。调用者应根据错误进入自己的安全处理。
 */
ai_error ai_shu_p1_1127_get_error(ai_handle network);


/*!
 * @brief Create a neural network.
 * @ingroup shu_p1_1127
 * @details Instantiate a network and returns an object to handle it;
 * @param network an opaque handle to the network context
 * @param network_config a pointer to the network configuration info coded as a 
 * buffer
 * @return an error code reporting the status of the API on exit
 */
AI_API_ENTRY
/*
 * 创建网络上下文并返回错误结构。network 是句柄变量的地址；这一步后还需 init 绑定存储区。
 */
ai_error ai_shu_p1_1127_create(
  ai_handle* network, const ai_buffer* network_config);


/*!
 * @brief Destroy a neural network and frees the allocated memory.
 * @ingroup shu_p1_1127
 * @details Destroys the network and frees its memory. The network handle is returned;
 * if the handle is not NULL, the unloading has not been successful.
 * @param network an opaque handle to the network context
 * @return an object handle : AI_HANDLE_NULL if network was destroyed
 * correctly. The same input network handle if destroy failed.
 */
AI_API_ENTRY
/*
 * 交给 Runtime 销毁网络上下文；应用负责自己分配的激活缓冲区生命周期。
 */
ai_handle ai_shu_p1_1127_destroy(ai_handle network);


/*!
 * @brief Initialize the data structures of the network.
 * @ingroup shu_p1_1127
 * @details This API initialized the network after a successfull
 * @ref ai_shu_p1_1127_create. Both the activations memory buffer 
 * and params (i.e. weights) need to be provided by caller application
 * 
 * @param network an opaque handle to the network context
 * @param params the parameters of the network (required). 
 * see @ref ai_network_params struct for details
 * @return true if the network was correctly initialized, false otherwise
 * in case of error the error type could be queried by 
 * using @ref ai_shu_p1_1127_get_error
 */
AI_API_ENTRY
/*
 * 先初始化 Runtime 上下文，再分别绑定权重和激活地址，最后 post_init。返回 true 表示初始化各步骤成功。
 */
ai_bool ai_shu_p1_1127_init(
  ai_handle network, const ai_network_params* params);


/*!
 * @brief Create and initialize a neural network (helper function)
 * @ingroup shu_p1_1127
 * @details Helper function to instantiate and to initialize a network. It returns an object to handle it;
 * @param network an opaque handle to the network context
 * @param activations array of addresses of the activations buffers
 * @param weights array of addresses of the weights buffers
 * @return an error code reporting the status of the API on exit
 */
AI_API_ENTRY
/*
 * 组合初始化入口，应用通常只需调用一次。
 * network 传句柄变量地址，activations 传一段 RAM 指针组成的数组。
 * weights 传 NULL 时保留 data.c 的内置权重，传地址数组时覆盖默认权重地址。
 * 流程为 create -> data_params_get -> 覆盖各段地址 -> init。
 * 检查返回值的 type 是否为 AI_ERROR_NONE 后，才能进入正常推理。
 */
ai_error ai_shu_p1_1127_create_and_init(
  ai_handle* network, const ai_handle activations[], const ai_handle weights[]);


/*!
 * @brief Get network inputs array pointer as a ai_buffer array pointer.
 * @ingroup shu_p1_1127
 * @param network an opaque handle to the network context
 * @param n_buffer optional parameter to return the number of outputs
 * @return a ai_buffer pointer to the inputs arrays
 */
AI_API_ENTRY
/*
 * 取得输入 ai_buffer 描述数组及可选的数量。
 * 第 0 个为 obs，27 个 float；第 1 个为 obs_history，130 个 float。
 * 初始化后用 AI_BUFFER_DATA(&inputs[i], ai_float) 取得实际存储地址。
 * 这次生成的输入位于激活区；run 会复用该区，每次调用前都要重写两路完整数据。
 */
ai_buffer* ai_shu_p1_1127_inputs_get(
  ai_handle network, ai_u16 *n_buffer);


/*!
 * @brief Get network outputs array pointer as a ai_buffer array pointer.
 * @ingroup shu_p1_1127
 * @param network an opaque handle to the network context
 * @param n_buffer optional parameter to return the number of outputs
 * @return a ai_buffer pointer to the outputs arrays
 */
AI_API_ENTRY
/*
 * 取得输出 ai_buffer 描述数组及可选的数量，本模型输出数量为 1。
 * 第 0 个包含 actions[6]，通过 AI_BUFFER_DATA(&outputs[0], ai_float) 访问。
 * 输出位于激活区，下一次推理可能覆盖它，需在发布动作前复制到应用自己的数组。
 */
ai_buffer* ai_shu_p1_1127_outputs_get(
  ai_handle network, ai_u16 *n_buffer);


/*!
 * @brief Run the network and return the output
 * @ingroup shu_p1_1127
 *
 * @details Runs the network on the inputs and returns the corresponding output.
 * The size of the input and output buffers is stored in this
 * header generated by the code generation tool. See AI_SHU_P1_1127_*
 * defines into file @ref shu_p1_1127.h for all network sizes defines
 *
 * @param network an opaque handle to the network context
 * @param[in] input buffer with the input data
 * @param[out] output buffer with the output data
 * @return the number of input batches processed (default 1) or <= 0 if it fails
 * in case of error the error type could be queried by 
 * using @ref ai_shu_p1_1127_get_error
 */
AI_API_ENTRY
/*
 * 执行一次完整 Encoder + Actor 前向计算，底层由 Runtime 遍历计算图。
 * input 指向两个 ai_buffer，output 指向一个 ai_buffer。
 * 返回已处理的 batch 数，本模型应为 1；还需在应用边界检查六维结果是否为有限数。
 * 调用方负责按 100 Hz 调度，函数内部没有控制周期、历史移位或电机下发逻辑。
 * 同一个句柄及其激活缓冲区应串行使用，避免任务并发覆盖中间结果。
 */
ai_i32 ai_shu_p1_1127_run(
  ai_handle network, const ai_buffer* input, ai_buffer* output);


/*!
 * @brief Runs the network on the inputs.
 * @ingroup shu_p1_1127
 *
 * @details Differently from @ref ai_network_run, no output is returned, e.g. for
 * temporal models with a fixed step size.
 *
 * @param network the network to be run
 * @param[in] input buffer with the input data
 * @return the number of input batches processed (usually 1) or <= 0 if it fails
 * in case of error the error type could be queried by 
 * using @ref ai_shu_p1_1127_get_error
 */
AI_API_ENTRY
/*
 * 调用同一个计算图处理接口，但输出描述传 NULL。初次集成优先用显式传输入输出描述的 run。
 */
ai_i32 ai_shu_p1_1127_forward(
  ai_handle network, const ai_buffer* input);

AI_API_DECLARE_END

#endif /* AI_SHU_P1_1127_H */
