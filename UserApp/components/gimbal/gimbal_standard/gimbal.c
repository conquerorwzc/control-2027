/**
******************************************************************************
* @file    gimbal.h
* @author  NeoZeng
* @author  Annotation and Modification By Enhao Zhang
* @date    2025/10/10
* @copyright Copyright (c) SHU SRM 2025 all rights reserved
* @brief   Standard Gimbal Module
******************************************************************************
* @attention
******************************************************************************
*/

#include "gimbal.h"

#include "general_def.h"
#include "ins_task.h"
#include "user_lib.h"

static GimbalInstance* gimbal;
static Gimbal_Ctrl_Cmd_s* gimbal_ctrl_cmd;  // 声明但不初始化
static float pitch_feedforward_scale;
static float last_yaw_cmd = 0.0f;

/**
 * @brief pitch重力补偿前馈
 *        F = k * cos(pitch)
 *        pitch=0°水平时补偿最大，pitch=±90°时补偿为0
 *        注意: 单位跟 pitch 电机类型走 —— GM6020 是电流原始值(约 ±16384 满量程),
 *              DM-J4310 是力矩(N·m), 所以 pitch_feedforward_scale 要按电机分开填.
 */
static float GetPitchGravityFeedforward(void) {
  float pitch_rad = gimbal->gimbal_IMU_data->Pitch * DEGREE_2_RAD;
  return pitch_feedforward_scale * arm_cos_f32(pitch_rad);
}

GimbalInstance* GimbalInit(Gimbal_Init_Config_s* gimbal_init_config) {
  GimbalInstance* gimbal_instance = (GimbalInstance*)zmalloc(sizeof(GimbalInstance));
  gimbal_instance->gimbal_IMU_data =
      INS_Init(&gimbal_init_config->imu_init_config);  // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

  // pitch重力补偿前馈
  pitch_feedforward_scale = gimbal_init_config->pitch_feedforward_scale;

  // YAW控制器参数配置
  gimbal_init_config->yaw_motor_config.controller_param_init_config.other_angle_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->YawTotalAngle;
  gimbal_init_config->yaw_motor_config.controller_param_init_config.other_speed_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->Gyro[2];

  // YAW控制器设置配置
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.angle_feedback_source = OTHER_FEED;
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.speed_feedback_source = OTHER_FEED;
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.close_loop_type = SPEED_LOOP | ANGLE_LOOP;

  // PITCH控制器参数配置
  gimbal_init_config->pitch_motor_config.controller_param_init_config.other_angle_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->Pitch;
  // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
  gimbal_init_config->pitch_motor_config.controller_param_init_config.other_speed_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->Gyro[0];

  // PITCH控制器设置配置
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.angle_feedback_source = OTHER_FEED;
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.speed_feedback_source = OTHER_FEED;
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.close_loop_type = SPEED_LOOP | ANGLE_LOOP;

  gimbal = gimbal_instance;
  gimbal_ctrl_cmd = &gimbal->gimbal_ctrl_cmd;  // 在运行时初始化指针
  gimbal_init_config->yaw_motor_config.controller_param_init_config.speed_feedforward_ptr =
      &gimbal_ctrl_cmd->chassis_rotate_wz;
  gimbal_instance->yaw_motor = DJIMotorInit(&gimbal_init_config->yaw_motor_config);

  /* pitch 用哪套驱动由 motor_type 决定:
   *   GM6020  -> DJI 驱动(DJIMotorInstance, 输出电流原始值)
   *   J4310   -> 达妙驱动(DMMotorInstance, 输出力矩 N·m), 由 DMMotorTaskInit() 建发送任务 */
  if (gimbal_init_config->pitch_motor_config.motor_type == J4310 ||
      gimbal_init_config->pitch_motor_config.motor_type == J4340) {
    gimbal_instance->pitch_dm_motor = DMMotorInit(&gimbal_init_config->pitch_motor_config);
    gimbal_instance->pitch_motor = NULL;
  } else {
    gimbal_instance->pitch_motor = DJIMotorInit(&gimbal_init_config->pitch_motor_config);
    gimbal_instance->pitch_dm_motor = NULL;
  }
  return gimbal_instance;
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask() {
  uint8_t pitch_is_dm = (gimbal->pitch_dm_motor != NULL);

  /* 达妙电机比板子后上电会漏掉 init 时的使能帧: 只要还失能(state=0)就每 500ms 补发一次 0xFC,
   * 与云台是否使能无关, 这样上电顺序怎么变都能激活 */
  if (pitch_is_dm) {
    static uint32_t dm_enable_cnt = 0;
    if (gimbal->pitch_dm_motor->measure.state == 0u && (++dm_enable_cnt % 500u) == 0u) {
      DMMotorReEnable(gimbal->pitch_dm_motor);
    }
  }

  // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
  if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_POWER_OFF) {
    // 停止
    DJIMotorStop(gimbal->yaw_motor);
    if (pitch_is_dm) {
      DMMotorStop(gimbal->pitch_dm_motor);
    } else {
      DJIMotorStop(gimbal->pitch_motor);
    }
    // 重新使能时目标要对齐当前姿态, 否则会朝旧目标冲
    gimbal_ctrl_cmd->yaw = gimbal->gimbal_IMU_data->YawTotalAngle;
    last_yaw_cmd = gimbal_ctrl_cmd->yaw;
  } else {
    DJIMotorEnable(gimbal->yaw_motor);
    //pid调参测试用
    //gimbal_ctrl_cmd->yaw=40*sin(DWT_GetTimeline_s()*2.5f);
    // IMU 绝对角是 -180~180, 这里拼成连续多圈
    gimbal_ctrl_cmd->yaw = last_yaw_cmd + wrap180(gimbal_ctrl_cmd->yaw - last_yaw_cmd);
    DJIMotorSetPIDRef(gimbal->yaw_motor, gimbal_ctrl_cmd->yaw);  // yaw和pitch会在robot_cmd中处理好多圈和单圈

    if (pitch_is_dm) {
      DMMotorEnable(gimbal->pitch_dm_motor);
      DMMotorSetPIDRef(gimbal->pitch_dm_motor, gimbal_ctrl_cmd->pitch);
      // 达妙这一路 final_output 是 N·m, 前馈系数要按 N·m 填(见 robot_config.h)
      gimbal->pitch_dm_motor->motor_controller.final_output += GetPitchGravityFeedforward();
    } else {
      DJIMotorEnable(gimbal->pitch_motor);
      DJIMotorSetPIDRef(gimbal->pitch_motor, gimbal_ctrl_cmd->pitch);
      // GM6020 这一路 final_output 是电流原始值
      gimbal->pitch_motor->motor_controller.final_output += GetPitchGravityFeedforward();
    }
    last_yaw_cmd = gimbal_ctrl_cmd->yaw;
  }
}
