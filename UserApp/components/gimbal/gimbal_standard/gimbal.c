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

/* ===== pitch(J4340) 波形遥测: J-Scope / Ozone 直接采样这个数组(采样率建议 1kHz) =====
 * 角度环: [3]Pout [4]Iout [5]Dout [6]Output(=速度目标 rad/s) [7]Measure(=实际角 deg)
 * 速度环: [8]Ref(rad/s) [9]Measure(rad/s) [10]Pout [11]Iout [12]Dout [13]Output(N·m)
 * 其它:   [0]目标角(deg) [1]实际角(deg) [2]误差(deg) [14]力矩输出(N·m) [15]前馈(N·m) */
#define PITCH_TELE_CH 16
volatile float bench_tele[PITCH_TELE_CH];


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
#define BENCH_PITCH_LIMIT_MAX   (0.0f)      /* IMU 坐标已改: 水平 = 0 */
#define BENCH_PITCH_LIMIT_MIN   (-31.0f)    /* 最下推到物理极限 -31, 避免卡在 -30.8 */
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
  float wref = gimbal->pitch_motor->motor_controller.speed_PID.Ref;
  float g = -2.037f * arm_sin_f32(th) + 0.652f;
  float f = -1.213f * arm_sin_f32(th) + 0.976f;
  float k = wref / 0.05f;
  if (k > 1.0f) k = 1.0f;
  if (k < -1.0f) k = -1.0f;
  /* 角度坐标再改: 新角 = -180 - 旧角 (水平 -180->0, 最低 -150->-30).
   * sin(旧)=sin(新) -> 重力项表达式不变; 但转子转 180° 后速度符号再次翻转,
   * 所以摩擦项要再反一次号: tau = g + f*k  (上一版是 g - f*k) */
  float ff = g - f * k;
  /* 上升段: 新坐标下物理向上 = k > 0, 额外补偿放这里 */
  if (k > 0.0f) ff += 0.01f;   /* 上行摩擦补偿: 0.01 -> 0.51 */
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
      &gimbal_instance->gimbal_IMU_data-> Gyro[2];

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

  /* pitch 轴固定用达妙 DM-J4340(输出力矩 N·m), 由 DMMotorTaskInit() 建发送任务 */
  gimbal_instance->pitch_motor = DMMotorInit(&gimbal_init_config->pitch_motor_config);
  return gimbal_instance;
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask() {
  /* 达妙电机比板子后上电会漏掉 init 时的使能帧: 只要还失能(state=0)就每 500ms 补发一次 0xFC,
   * 与云台是否使能无关, 这样上电顺序怎么变都能激活 */
  {
    static uint32_t dm_enable_cnt = 0;
    if (gimbal->pitch_motor->measure.state == 0u &&
        gimbal->pitch_motor->stop_flag == MOTOR_ENALBED &&
        (++dm_enable_cnt % 500u) == 0u) {
      DMMotorReEnable(gimbal->pitch_motor);
    }
  }

  uint8_t pitch_recovering = 0;   /* 1 = pitch 越界, 本帧只做回拉; yaw 不受影响 */

#if defined(BENCH_PITCH_LIMIT)
  /* 自动回拉已关闭: 上电/越界时它会给出最大 8 N·m 的向上冲击.
   * 现在越界只做"目标夹紧"(在下面的 ON 分支里), 不再主动出力拉回.
   * 需要恢复时把 BENCH_PITCH_RECOVER_ON 改成 1. */
#define BENCH_PITCH_RECOVER_ON 0
#if BENCH_PITCH_RECOVER_ON
  {
    float pnow = gimbal->gimbal_IMU_data->Pitch;
    if (pnow > BENCH_PITCH_LIMIT_MAX || pnow < BENCH_PITCH_LIMIT_MIN) {
      DMMotorEnable(gimbal->pitch_motor);
      float tgt = (pnow > BENCH_PITCH_LIMIT_MAX) ? BENCH_PITCH_LIMIT_MAX : BENCH_PITCH_LIMIT_MIN;
      float tq = (tgt - pnow) * BENCH_PITCH_LIMIT_K;
      if (tq > BENCH_PITCH_LIMIT_TORQUE) tq = BENCH_PITCH_LIMIT_TORQUE;
      if (tq < -BENCH_PITCH_LIMIT_TORQUE) tq = -BENCH_PITCH_LIMIT_TORQUE;
      gimbal->pitch_motor->motor_controller.final_output = tq;
      pitch_recovering = 1;
    }
  }
#endif
#endif

  // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
  if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_POWER_OFF) {
    // 停止
    DJIMotorStop(gimbal->yaw_motor);
    if (!pitch_recovering) DMMotorStop(gimbal->pitch_motor);   /* 越界时保住回拉力矩 */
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

    if (!pitch_recovering) {   /* 越界期间 pitch 由上面的回拉力矩接管, 不跑 PID */
      DMMotorEnable(gimbal->pitch_motor);
      /* 目标夹紧: 防止任何来源(遥控/测试)把目标设出界 */
#if defined(BENCH_PITCH_LIMIT)
      if (gimbal_ctrl_cmd->pitch > BENCH_PITCH_LIMIT_MAX) gimbal_ctrl_cmd->pitch = BENCH_PITCH_LIMIT_MAX;
      if (gimbal_ctrl_cmd->pitch < BENCH_PITCH_LIMIT_MIN) gimbal_ctrl_cmd->pitch = BENCH_PITCH_LIMIT_MIN;
#endif
      DMMotorSetPIDRef(gimbal->pitch_motor, gimbal_ctrl_cmd->pitch);
      // 达妙这一路 final_output 是 N·m, 前馈按 N·m 给
      gimbal->pitch_motor->motor_controller.final_output += GetPitchGravityFeedforward();
    }
    last_yaw_cmd = gimbal_ctrl_cmd->yaw;
  }

  /* ---- pitch(J4340) 波形遥测: 角度环 + 速度环全量 ---- */
  if (gimbal->pitch_motor != NULL) {
    DMMotorInstance *m = gimbal->pitch_motor;
    PIDInstance *ap = &m->motor_controller.angle_PID;
    PIDInstance *sp = &m->motor_controller.speed_PID;

    bench_tele[0] = gimbal_ctrl_cmd->pitch;              /* 目标角(deg) */
    bench_tele[1] = gimbal->gimbal_IMU_data->Pitch;      /* 实际角(deg) */
    bench_tele[2] = bench_tele[0] - bench_tele[1];       /* 误差(deg) */

    /* ---- 角度环 ---- */
    bench_tele[3] = ap->Pout;                            /* P */
    bench_tele[4] = ap->Iout;                            /* I */
    bench_tele[5] = ap->Dout;                            /* D */
    bench_tele[6] = ap->Output;                          /* 输出 = 速度目标(rad/s) */
    bench_tele[7] = ap->Measure;                         /* 反馈(实际角 deg) */

    /* ---- 速度环 ---- */
    bench_tele[8] = sp->Ref;                             /* 速度目标(rad/s) */
    bench_tele[9] = sp->Measure;                         /* 实测速度(rad/s) */
    bench_tele[10] = sp->Pout;                           /* P */
    bench_tele[11] = sp->Iout;                           /* I */
    bench_tele[12] = sp->Dout;                           /* D */
    bench_tele[13] = sp->Output;                         /* 输出(N·m, 未含前馈) */

    /* ---- 最终下发 ---- */
    bench_tele[14] = m->motor_controller.final_output;   /* 力矩(N·m, 含前馈与限幅) */
    bench_tele[15] = GetPitchGravityFeedforward();       /* 前馈(N·m) */
  }
}
