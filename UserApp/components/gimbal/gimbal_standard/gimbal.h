#pragma once

#include "dji_motor.h"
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
  // 1 = 用电机编码器角度/转速闭环, 不拿 IMU 做反馈(台架/无 IMU 时用); 0 = 原 IMU 反馈
  uint8_t use_motor_feedback;
} Gimbal_Init_Config_s;

typedef struct {
  Gimbal_Ctrl_Cmd_s gimbal_ctrl_cmd;
  DJIMotorInstance *yaw_motor, *pitch_motor;
  INS_t* gimbal_IMU_data;  // 云台IMU数据
  uint8_t use_motor_feedback;  // 反馈源标志, 与初始化配置一致
} GimbalInstance;
/**
 * @brief 初始化云台,会被RobotInit()调用
 *
 */
GimbalInstance* GimbalInit(Gimbal_Init_Config_s* gimbal_init_config);

/**
 * @brief 云台任务
 *
 */
void GimbalTask();