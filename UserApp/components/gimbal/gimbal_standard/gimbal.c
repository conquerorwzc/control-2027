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
/* 台架 pitch 轴实测拟合参数(扫掠识别, 2026-12-04): 重力项残差 <0.02 N·m, 摩擦约 1.0 N·m */
#if defined(BENCH_PITCH_FF)
#define DM_PITCH_FF_SIN_A       (-2.94f)  // tau = A*sin(theta)
#define DM_PITCH_FF_OFFSET      (0.662f)  // 常数偏置
#endif

/* 台架 pitch 硬限位: 目标夹紧 + 越界时强制回中, 保证机械角不越界 */
#if defined(BENCH_PITCH_LIMIT)
#define BENCH_PITCH_LIMIT_MAX   (-145.0f)  /* 新装法: 水平 -180, 最下 -145 */
#define BENCH_PITCH_LIMIT_MIN   (-180.0f)
#define BENCH_PITCH_LIMIT_TORQUE (8.0f)   // 越界回拉的最大力矩(N·m)
#define BENCH_PITCH_LIMIT_K      (1.5f)    // N·m per deg
#endif

static float GetPitchGravityFeedforward(void) {
#if defined(BENCH_PITCH_FF)
  /* 台架实测(扫掠识别): 上行/下行两条破静力矩曲线
   *   tau_up(theta) = -3.449*sin(theta) + 1.637   (rms 0.007 N·m)
   *   tau_dn(theta) = -2.424*sin(theta) - 0.314   (rms 0.014 N·m)
   * 等价写法: 重力项 g + 摩擦项 f, 用指令速度方向做连续混合(不用 sign, 避免过零抖动):
   *   tau_ff = g + f * sat(w_ref / 0.05)
   */
  float th = gimbal->gimbal_IMU_data->Pitch * DEGREE_2_RAD;
  float wref = gimbal->pitch_dm_motor->motor_controller.speed_PID.Ref;
  float g = -2.937f * arm_sin_f32(th) + 0.662f;
  float f = -0.513f * arm_sin_f32(th) + 0.976f;
  float k = wref / 0.05f;
  if (k > 1.0f) k = 1.0f;
  if (k < -1.0f) k = -1.0f;
  /* C 板换了安装方向: 新角 = -180 - 旧角, sin(旧)=sin(新), 所以重力项不变;
   * 只有摩擦项要反号(速度环输出的符号跟着坐标系翻了): tau = g - f*k */
  float ff = g - f * k;
  /* 上升段(k<0, 物理向上)前馈再多给 0.6 N·m, 补偿上行阻力 */
  if (k < 0.0f) ff += 0.6f;
  return ff;
#else
  float pitch_rad = gimbal->gimbal_IMU_data->Pitch * DEGREE_2_RAD;
  return pitch_feedforward_scale * arm_cos_f32(pitch_rad);
#endif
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

#if defined(BENCH_PITCH_LIMIT)
  /* 限位回拉放在模式判断之前: 未使能/遥控离线/上电瞬间只要越界, 也要能拉回来.
   * 之前这段只在 GIMBAL_ON 分支里, POWER_OFF 时电机零力矩, 越界就永远拉不回来 */
  if (pitch_is_dm) {
    float pnow = gimbal->gimbal_IMU_data->Pitch;
    if (pnow > BENCH_PITCH_LIMIT_MAX || pnow < BENCH_PITCH_LIMIT_MIN) {
      DMMotorEnable(gimbal->pitch_dm_motor);
      float tgt = (pnow > BENCH_PITCH_LIMIT_MAX) ? BENCH_PITCH_LIMIT_MAX : BENCH_PITCH_LIMIT_MIN;
      float tq = (tgt - pnow) * BENCH_PITCH_LIMIT_K;
      if (tq > BENCH_PITCH_LIMIT_TORQUE) tq = BENCH_PITCH_LIMIT_TORQUE;
      if (tq < -BENCH_PITCH_LIMIT_TORQUE) tq = -BENCH_PITCH_LIMIT_TORQUE;
      gimbal->pitch_dm_motor->motor_controller.final_output = tq;
      return;   /* 越界期间只做回拉, 不跑 PID */
    }
  }
#endif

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
      /* 硬限位: 目标先夹到 [-15, 0], 防止任何来源(遥控/测试)把目标设出界 */
#if defined(BENCH_PITCH_LIMIT)
      if (gimbal_ctrl_cmd->pitch > BENCH_PITCH_LIMIT_MAX) gimbal_ctrl_cmd->pitch = BENCH_PITCH_LIMIT_MAX;
      if (gimbal_ctrl_cmd->pitch < BENCH_PITCH_LIMIT_MIN) gimbal_ctrl_cmd->pitch = BENCH_PITCH_LIMIT_MIN;
#endif
      DMMotorSetPIDRef(gimbal->pitch_dm_motor, gimbal_ctrl_cmd->pitch);
      // 达妙这一路 final_output 是 N·m, 前馈系数要按 N·m 填(见 robot_config.h)
      gimbal->pitch_dm_motor->motor_controller.final_output += GetPitchGravityFeedforward();
#if defined(BENCH_PITCH_LIMIT)
      /* 实测角越界: 直接盖掉 PID 输出, 用回拉力矩把云台拉回 [-15, 0] */
      {
        float p = gimbal->gimbal_IMU_data->Pitch;
        if (p > BENCH_PITCH_LIMIT_MAX || p < BENCH_PITCH_LIMIT_MIN) {
          float target = (p > BENCH_PITCH_LIMIT_MAX) ? BENCH_PITCH_LIMIT_MAX : BENCH_PITCH_LIMIT_MIN;
          float tq = (target - p) * BENCH_PITCH_LIMIT_K;
          if (tq > BENCH_PITCH_LIMIT_TORQUE) tq = BENCH_PITCH_LIMIT_TORQUE;
          if (tq < -BENCH_PITCH_LIMIT_TORQUE) tq = -BENCH_PITCH_LIMIT_TORQUE;
          gimbal->pitch_dm_motor->motor_controller.final_output = tq;
        }
      }
#endif
    } else {
      DJIMotorEnable(gimbal->pitch_motor);
      DJIMotorSetPIDRef(gimbal->pitch_motor, gimbal_ctrl_cmd->pitch);
      // GM6020 这一路 final_output 是电流原始值
      gimbal->pitch_motor->motor_controller.final_output += GetPitchGravityFeedforward();
    }
    last_yaw_cmd = gimbal_ctrl_cmd->yaw;
  }
}
