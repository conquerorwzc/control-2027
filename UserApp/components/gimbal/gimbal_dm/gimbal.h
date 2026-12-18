/**
 ******************************************************************************
 * @file    gimbal.h
 * @brief   达妙 pitch 云台(yaw 暂为 GM6020, pitch 为达妙 DM 力矩电机)
 *
 *          与 gimbal_standard 接口一致(GimbalInit / GimbalTask /
 *          Gimbal_Ctrl_Cmd_s / Gimbal_Init_Config_s), 由 robot.cmake 的
 *          GIMBAL_TYPE=gimbal_dm 选择.
 *
 *          pitch: 达妙 DM(MIT 力矩模式), 带使能保活/行程夹紧/前馈弱符号.
 *          yaw  : 现在仍是 GM6020; 以后换双达妙时在 gimbal.c 里加 yaw 的 DM 分支.
 ******************************************************************************
 */
#pragma once

#include "dji_motor.h"
#include "dmmotor.h"
#include "ins_task.h"

typedef enum {
  GIMBAL_POWER_OFF = 0,  // 电流/力矩零输入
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
  IMU_Init_Config_s imu_init_config;
  float pitch_feedforward_scale;  /* 兼容通用配置; 达妙 pitch 不用它(用弱符号前馈) */
} Gimbal_Init_Config_s;

typedef struct {
  Gimbal_Ctrl_Cmd_s gimbal_ctrl_cmd;
  DJIMotorInstance *yaw_motor;    /* yaw: GM6020 */
  DMMotorInstance *pitch_motor;   /* pitch: 达妙 DM */
  INS_t* gimbal_IMU_data;         /* 云台 IMU 数据 */
} GimbalInstance;

GimbalInstance* GimbalInit(Gimbal_Init_Config_s* gimbal_init_config);
void GimbalTask();

/**
 * @brief 达妙 pitch 前馈(弱符号, 由具体机器人实现)
 * @param pitch_deg 当前 pitch 角度(度)
 * @param wref      速度环指令(rad/s)
 * @return 力矩前馈(N·m); 默认实现返回 0
 */
float GimbalPitchFeedforward(float pitch_deg, float wref);
