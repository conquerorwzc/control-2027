#pragma once

#include "dji_motor.h"
#include "dmmotor.h"
#include "ins_task.h"

typedef enum {
  GIMBAL_POWER_OFF = 0,  // 电流零输入
  GIMBAL_ON,
  GIMBAL_VISION,
} Gimbal_Mode_e;

typedef struct {
  float yaw;
  float pitch;
  float chassis_rotate_wz;
  Gimbal_Mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

typedef struct {
  Motor_Init_Config_s yaw_motor_config;
  Motor_Init_Config_s pitch_motor_config;
  IMU_Init_Config_s imu_init_config;  // 用于修正IMU安装误差的参数（新增）
  float pitch_feedforward_scale;  // 重力补偿系数（pitch=0时的final_output）
} Gimbal_Init_Config_s;

typedef struct {
  Gimbal_Ctrl_Cmd_s gimbal_ctrl_cmd;
  DJIMotorInstance *yaw_motor;
  DJIMotorInstance *pitch_motor;      // DJI pitch(GM6020/3508/2006); 用达妙时为 NULL
  DMMotorInstance *pitch_dm_motor;    // 达妙 pitch; GIMBAL_PITCH_DM=0 时为 NULL
  INS_t* gimbal_IMU_data;  // 云台IMU数据
} GimbalInstance;

/**
 * @brief 初始化云台,会被RobotInit()调用
 */
GimbalInstance* GimbalInit(Gimbal_Init_Config_s* gimbal_init_config);

/**
 * @brief 云台任务
 */
void GimbalTask();

/* ---------------------------------------------------------------------------
 * 达妙 pitch 的前馈(弱符号, 由具体机器人实现)
 *   pitch_deg: 当前 pitch 角度(度)
 *   wref     : 速度环指令(rad/s), 用来判断运动方向
 *   返回     : 力矩前馈(N·m)
 * 默认实现返回 0, 即不加前馈.
 * ------------------------------------------------------------------------- */
float GimbalPitchFeedforward(float pitch_deg, float wref);
