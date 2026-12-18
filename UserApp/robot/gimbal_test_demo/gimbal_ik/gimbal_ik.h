//
// Created by 20211 on 2026/12/9.
//

#ifndef CONTROL_2026_GIMBAL_IK_H
#define CONTROL_2026_GIMBAL_IK_H
#pragma once

#include "dji_motor.h"
#include "gimbal.h"   /* 复用 Gimbal_Ctrl_Cmd_s / Gimbal_Init_Config_s / GIMBAL_ON */
#include "ins_task.h"

/**
 * @brief IK 云台实例
 * @note  前 4 个字段名与 gimbal.h 的 GimbalInstance 保持一致, ctrl.c 因此无需改动
 */
typedef struct {
    Gimbal_Ctrl_Cmd_s gimbal_ctrl_cmd;  /* .yaw/.pitch = 世界方位角/仰角(deg) */
    DJIMotorInstance *yaw_motor;
    DJIMotorInstance *pitch_motor;
    INS_t *gimbal_IMU_data;

    /* ---------------- IK 状态 (带单位与坐标系后缀) ---------------- */
    float yaw_joint_rad;        /* 当前 yaw 关节角, 由编码器换算 (rad) */
    float pitch_joint_rad;      /* 当前 pitch 关节角 (rad) */
    float yaw_joint_cmd_rad;    /* IK 解出的 yaw 目标关节角 (rad) */
    float pitch_joint_cmd_rad;  /* IK 解出的 pitch 目标关节角 (rad) */
    float los_target_world[3];  /* 世界系目标方向, 单位向量 (无量纲) */

    uint8_t last_mode;          /* 上一周期 gimbal_mode, 用于检测使能边沿 */
} GimbalIKInstance;

GimbalIKInstance *GimbalIKInit(Gimbal_Init_Config_s *config);
void GimbalIKTask(void);
#endif // CONTROL_2026_GIMBAL_IK_H
