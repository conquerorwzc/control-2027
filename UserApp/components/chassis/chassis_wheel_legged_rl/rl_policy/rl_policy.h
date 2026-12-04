#pragma once

#include <stdbool.h>
#include "shu_p1_1127_data.h"

#define DEFAULT_RAD (-0.12268558214f)

typedef enum
{
    POLICY_P1_LOCOMOTION = 0,
    POLICY_P2_SPIN,
    POLICY_P3_JUMP,
} PolicyType;

typedef struct
{
    float command[4];
    float gyro;
    float gravity;
    float hip_position;
    float joint_velocity;
    float previous_action;
    float action[6];  // 原始动作转为四髋位置残差和两轮速度目标
} PolicyScales;

typedef struct
{
    float command[4];       // vx、vy、wz、站高，单位 m/s、m/s、rad/s、m
    float gyro_rad_s[3];    // 车体系 x、y、z 角速度
    float gravity_b[3];     // 车体系单位重力，直立时 [0, 0, -1]
    float hip_delta_rad[4];// 四髋实际角减默认角，左前、左后、右前、右后
    float velocity_rad_s[6];// 左前、左后、左轮、右前、右后、右轮
    float action[6];        // 最近一次成功推理的原始动作，供下一策略拍组帧
} PolicyState;

typedef struct
{
    PolicyState state;
    const PolicyScales *scales;
    PolicyType type;
    uint32_t inference_cycles;   // latest successful ai_*_run, excludes I/O copies
    uint16_t inference_seq;
    bool history_ready;
    bool ready;
    float obs[27];
    float obs_history[130];
    ai_handle network;
    ai_buffer *inputs;
    ai_buffer *outputs;
    _Alignas(4) ai_u8 activations[AI_SHU_P1_1127_DATA_ACTIVATIONS_SIZE];
} PolicyInstance;

float PolicyHipDeltaRad(float offset_rad, float encoder_rad);
bool PolicyInit(PolicyInstance *policy);
bool PolicySelect(PolicyInstance *policy, PolicyType type);
bool PolicyRun(PolicyInstance *policy, float motor_ref[6]);
