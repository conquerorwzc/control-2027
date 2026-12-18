/**
 ******************************************************************************
 * @file    gimbal.c
 * @brief   达妙 pitch 云台: yaw = GM6020(DJI), pitch = 达妙 DM 力矩电机
 *
 *          与 gimbal_standard 的差异:
 *            - pitch 用 DMMotorInit / DMMotorEnable / DMMotorSetPIDRef / DMMotorStop
 *            - pitch 增加达妙使能保活(失能时每 500ms 补发 0xFC)
 *            - pitch 目标夹在 GIMBAL_PITCH_MIN ~ GIMBAL_PITCH_MAX
 *            - pitch 前馈走弱符号 GimbalPitchFeedforward(pitch, wref)
 *          yaw 与 gimbal_standard 一致(IL 反馈 + wrap180).
 ******************************************************************************
 */

#include "gimbal.h"

#include "general_def.h"
#include "ins_task.h"
#include "user_lib.h"

/* pitch 行程(度), 可在 robot.cmake 里用 add_compile_definitions 覆盖 */
#ifndef GIMBAL_PITCH_MAX
#define GIMBAL_PITCH_MAX (0.0f)
#endif
#ifndef GIMBAL_PITCH_MIN
#define GIMBAL_PITCH_MIN (-31.0f)
#endif

static GimbalInstance* gimbal;
static Gimbal_Ctrl_Cmd_s* gimbal_ctrl_cmd;
static float last_yaw_cmd = 0.0f;

__attribute__((weak)) float GimbalPitchFeedforward(float pitch_deg, float wref) {
  (void)pitch_deg;
  (void)wref;
  return 0.0f;
}

GimbalInstance* GimbalInit(Gimbal_Init_Config_s* gimbal_init_config) {
  GimbalInstance* gimbal_instance = (GimbalInstance*)zmalloc(sizeof(GimbalInstance));
  gimbal_instance->gimbal_IMU_data = INS_Init(&gimbal_init_config->imu_init_config);

  /* ---- YAW: GM6020(DJI) ---- */
  gimbal_init_config->yaw_motor_config.controller_param_init_config.other_angle_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->YawTotalAngle;
  gimbal_init_config->yaw_motor_config.controller_param_init_config.other_speed_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->Gyro[2];
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.angle_feedback_source = OTHER_FEED;
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.speed_feedback_source = OTHER_FEED;
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
  gimbal_init_config->yaw_motor_config.controller_setting_init_config.close_loop_type = SPEED_LOOP | ANGLE_LOOP;

  /* ---- PITCH: 达妙 DM ---- */
  gimbal_init_config->pitch_motor_config.controller_param_init_config.other_angle_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->Pitch;
  gimbal_init_config->pitch_motor_config.controller_param_init_config.other_speed_feedback_ptr =
      &gimbal_instance->gimbal_IMU_data->Gyro[0];
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.angle_feedback_source = OTHER_FEED;
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.speed_feedback_source = OTHER_FEED;
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
  gimbal_init_config->pitch_motor_config.controller_setting_init_config.close_loop_type = SPEED_LOOP | ANGLE_LOOP;

  gimbal = gimbal_instance;
  gimbal_ctrl_cmd = &gimbal->gimbal_ctrl_cmd;

  gimbal_init_config->yaw_motor_config.controller_param_init_config.speed_feedforward_ptr =
      &gimbal_ctrl_cmd->chassis_rotate_wz;
  gimbal_instance->yaw_motor = DJIMotorInit(&gimbal_init_config->yaw_motor_config);
  gimbal_instance->pitch_motor = DMMotorInit(&gimbal_init_config->pitch_motor_config);
  return gimbal_instance;
}

void GimbalTask() {
  if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_POWER_OFF) {
    DJIMotorStop(gimbal->yaw_motor);
    if (gimbal->pitch_motor != NULL) DMMotorStop(gimbal->pitch_motor);
    gimbal_ctrl_cmd->yaw = gimbal->gimbal_IMU_data->YawTotalAngle;
    last_yaw_cmd = gimbal_ctrl_cmd->yaw;
    return;
  }

  DJIMotorEnable(gimbal->yaw_motor);
  gimbal_ctrl_cmd->yaw = last_yaw_cmd + wrap180(gimbal_ctrl_cmd->yaw - last_yaw_cmd);
  DJIMotorSetPIDRef(gimbal->yaw_motor, gimbal_ctrl_cmd->yaw);

  if (gimbal->pitch_motor != NULL) {
    /* 达妙比板子后上电会漏掉 init 时的使能帧: 失能就每 500ms 补发 0xFC */
    static uint32_t dm_enable_cnt = 0;
    if (gimbal->pitch_motor->measure.state == 0u &&
        gimbal->pitch_motor->stop_flag == MOTOR_ENALBED &&
        (++dm_enable_cnt % 500u) == 0u) {
      DMMotorReEnable(gimbal->pitch_motor);
    }

    /* 目标夹紧 */
    if (gimbal_ctrl_cmd->pitch > GIMBAL_PITCH_MAX) gimbal_ctrl_cmd->pitch = GIMBAL_PITCH_MAX;
    if (gimbal_ctrl_cmd->pitch < GIMBAL_PITCH_MIN) gimbal_ctrl_cmd->pitch = GIMBAL_PITCH_MIN;

    DMMotorEnable(gimbal->pitch_motor);
    DMMotorSetPIDRef(gimbal->pitch_motor, gimbal_ctrl_cmd->pitch);
    /* 达妙这一路 final_output 是 N·m, 前馈直接叠加 */
    gimbal->pitch_motor->motor_controller.final_output +=
        GimbalPitchFeedforward(gimbal->gimbal_IMU_data->Pitch,
                               gimbal->pitch_motor->motor_controller.speed_PID.Ref);
  }

  last_yaw_cmd = gimbal_ctrl_cmd->yaw;
}
