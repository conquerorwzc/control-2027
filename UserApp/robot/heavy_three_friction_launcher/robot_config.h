/**
******************************************************************************
* @file    robot_config.h
* @brief   重装三摩擦轮发射机构台架配置
*          只配置云台(yaw + pitch)与发射机构(3 摩擦轮 + 1 拨盘)
*          拨盘电机: 达妙 DM-J4310(2EC), 1:1 直连拨盘, CAN1 master 0x00 / slave 0x01
*          底盘、超级电容、裁判系统一律不配置
*          参数取自 hero_rabbit 的 robot_config.h，改动时请注意同步
******************************************************************************
*/
#pragma once

#include "robot.h"
#include "bench_friction.h"

#ifndef BENCH_ROBOT_CONFIG_PARAM_WARNING
#define BENCH_ROBOT_CONFIG_PARAM_WARNING
#pragma message \
    "check the parameters in bench robot_config.h, otherwise the bench may not behave as expected!"
#endif


// ============================ 云台（ pitch轴+yaw轴 ） ============================
static Gimbal_Init_Config_s gimbal_init_config = {
    .yaw_motor_config =
        {
            .controller_param_init_config =
                {
                    .angle_PID =
                        {
                            .Kp=  13.0f,
                            .Ki = 4.0f,
                            .Kd= 0.0f,//.Kd = 0.055f,
                            // dev 的 PID_Init_Config_s 已经没有 Kf 字段(前馈改由电机设置层处理),
                            // 旧分支这里填的 Kf = 2000 只能删掉
                            .DeadBand = 0.0f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 7.0f,
                            .MaxOut = 8.0f,
                        },
                    .speed_PID =
                        {
                            .Kp = -1000.0f,  // IMU 版参数: 陀螺 Gyro[2] 与电机正方向相反, 所以是负增益
                            .Ki = -20.0f,
                            .Kd = 0.0f,
                            .DeadBand = 0.02f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 2000.0f,
                            .MaxOut = 25000.0f,
                        },
                },
            .motor_type = GM6020,
            .can_init_config =
                {
                    .can_handle = &hcan1,
                    .tx_id = 5,
                },
            .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            // 只保留框架给 yaw 的陀螺补偿(chassis_rotate_wz); 台架的电流前馈已经去掉,
            // 打开 CURRENT_FEEDFORWARD 而没挂指针会解引用空指针
            .controller_setting_init_config.feedforward_flag = SPEED_FEEDFORWARD,
        },
    .pitch_motor_config =
        {
            /* pitch: 达妙 DM 力矩电机(输出 N·m), 由本目录的 pitch.c 直接驱动.
             * gimbal_standard 只在 motor_type 是 DJI 电机时才初始化 pitch, 所以这里
             * 填达妙类型, 云台层会自动跳过, 不会产生占位电机. */
            .controller_param_init_config =
                {
                    .angle_PID =
                        {
                            .Kp = 7.0f,
                            .Ki = 1.5f,
                            .Kd = 0.01f,
                            .DeadBand = 0.0f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 3.0f,
                            .MaxOut = 10.0f,  // rad/s
                        },
                    .speed_PID =
                        {
                            .Kp = 0.15f,
                            .Ki = 0.01f,
                            .Kd = 0.0f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                            .IntegralLimit = 1.0f,  // N·m
                            .MaxOut = 3.0f,
                        },
                },
            .motor_type = J4310,
            .can_init_config =
                {
                    .can_handle = &hcan1,   /* pitch 达妙挂 CAN1 */
                    .tx_id = 0x1,
                    .rx_id = 0x2,
                },
            .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
    // 注意: GyroOffset 是英雄原车的陀螺零偏标定值, 换板子或换 IMU 必须重标
    .imu_init_config = {
        .flag = 1,
        .scale = {1.0f, 1.0f, 1.0f},
        .offset_flag = 1,
        .GyroOffset = {0.00156922964f, -0.000417903706f, 0.00119031977f},
        .Yaw = 180.0f,
        .Pitch = 180.0f,
        .Roll = 0.0f,
    },
    /* 重力补偿
     * 前馈系数: gimbal.c 里按 pitch_feedforward_scale * cos(pitch) 加在 pitch 输出上.
     * 注意单位随电机变: GM6020 是电流原始值(7000 ≈ 1.28A), 达妙是 N·m.
     * 现在 pitch 是 J4310, 先置 0 关掉, 等方向/幅值确认后再从 0.1~0.3 N·m 试. */
    .pitch_feedforward_scale = 0.0f,
};

// ============================ 发射机构 ============================

//============三个摩擦轮===========
#define FRICTION_MOTOR_CONFIG(handle, id, direction) \
  ((Motor_Init_Config_s){                            \
      .controller_param_init_config =                \
          {                                          \
              .speed_PID =                           \
                  {                                  \
                      .Kp = 2.5f,                    \
                      .Ki = 0.0f,                    \
                      .Kd = 0.03f,                   \
                      .Improve = PID_Integral_Limit, \
                      .IntegralLimit = 10000.0f,     \
                      .MaxOut = BENCH_C620_CURRENT_LIMIT, \
                  },                                 \
          },                                         \
      .controller_setting_init_config =              \
          {                                          \
              .angle_feedback_source = MOTOR_FEED,   \
              .speed_feedback_source = MOTOR_FEED,   \
              .outer_loop_type = SPEED_LOOP,         \
              .close_loop_type = SPEED_LOOP,         \
              .motor_reverse_flag = direction,       \
              .feedback_reverse_flag = direction,    \
          },                                         \
      .motor_type = M3508,                           \
      .can_init_config =                             \
          {                                          \
              .can_handle = handle,                  \
              .tx_id = id,                           \
          },                                         \
  })

/* 拨盘电机选择: 1 = 达妙 DM(台架调试用, robot.c 的 BenchLoaderTask 驱动)
 *               0 = 原 DJI M3508 + C620, 由 shoot_standard 组件正常控制 */
#define USE_DM_LOADER 0

// ===============拨盘===============
#define LOADER_MOTOR_CONFIG(handle, id, direction)                     \
  ((Motor_Init_Config_s){                                              \
      .controller_param_init_config =                                  \
          {                                                            \
              .angle_PID =                                             \
                  {                                                    \
                      .Kp = 35.0f,                                     \
                      .Ki = 0.0f,                                      \
                      .Kd = 0.008f,                                    \
                      .MaxOut = 40000.0f,                              \
                  },                                                   \
              .speed_PID =                                             \
                  {                                                    \
                      .Kp = 2.2f,                                      \
                      .Ki = 0.0f,                                      \
                      .Kd = 0.0f,                                      \
                      .Improve = PID_Integral_Limit | PID_ErrorHandle, \
                      .IntegralLimit = 7000.0f,                        \
                      .MaxOut = 15000.0f,                              \
                  },                                                   \
          },                                                           \
      .controller_setting_init_config =                                \
          {                                                            \
              .angle_feedback_source = MOTOR_FEED,                     \
              .speed_feedback_source = MOTOR_FEED,                     \
              .outer_loop_type = ANGLE_LOOP,                           \
              .close_loop_type = SPEED_LOOP | ANGLE_LOOP,              \
              .motor_reverse_flag = direction,                         \
              .feedback_reverse_flag = direction,                      \
          },                                                           \
      .motor_type = M3508,                                             \
      .can_init_config =                                               \
          {                                                            \
              .can_handle = handle,                                    \
              .tx_id = id,                                             \
          },                                                           \
  })

// ===============拨盘: 达妙 DM-J4310 ===============
// 由 robot.c 的 BenchLoaderTask() 直接驱动(角度环 + 速度环 -> 力矩), 不再经过 shoot 组件.
// 单位: 角度 rad, 转速 rad/s, 力矩 N·m; 与 sentry_gimbal 一致: master 0x04(反馈) / slave 0x03(控制).
static Motor_Init_Config_s dm_loader_motor_config = {
    .controller_param_init_config =
        {
            .angle_PID =
                {
                    .Kp = 18.0f,  // 位置误差(rad) -> 转速目标(rad/s)
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .DeadBand = 0.0f,
                    .MaxOut = 6.0f,    /* 速度环限幅 rad/s, 约 344°/s */
                },
            .speed_PID =
                {
                    .Kp = 0.6f,  // 转速误差(rad/s) -> 力矩(N·m)
                    .Ki = 0.1f,
                    .Kd = 0.0f,
                    .DeadBand = 0.0f,
                    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                    .IntegralLimit = 1.5f,  // N·m
                    .MaxOut = 4.0f,    /* 力矩限幅 N·m, 卡弹时不至于压碎弹丸 */
                },
        },
    .controller_setting_init_config =
        {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            // 实机发现拨盘转向反了就把下面两行都改成 REVERSE
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
    .motor_type = J4310,
    .can_init_config =
        {
            .can_handle = &hcan1,     /* 拨盘挂 CAN1 */
            .tx_id = 0x03u,           /* 控制帧 ID */
            .rx_id = 0x04u,           /* 反馈帧 ID */
        },
};

static Shoot_Init_Config_s shoot_init_config = {
    .shoot_param =
        {
            .one_bullet_delta_angle = 60.0f,               // 一发弹丸拨盘转动的角度(度)
            .reduction_ratio_loader = 100.0f,           // 拨盘减速比 100:1
            .num_per_circle = 6,                           // 拨盘一圈装载量
            .loader_direction = 1,                        // 拨盘旋转方向
            .friction_num = 3,                             // 摩擦轮数量
            .friction_speed = 31100.0f,                    // 摩擦轮目标转速(速度环量纲是°/s: 25000°/s ≈ 4167rpm)
            // 摩擦轮转速限幅: shoot.c 的 LimitFrictionSpeedAbs 会把目标夹在 [min, max] 之间,
            .friction_speed_min = 20000.0f,                // 下限(°/s)
            .friction_speed_max = 40000.0f,                // 上限(°/s), 别超过电调能到的最高转速
            .friction_coefficients = {1.2f, -1.0f, 0.8f}, // 三个摩擦轮的速度比例系数
            .deadtime_burstfire = 500,                     // 连发间隔(ms)
            .deadtime_onebullet = 700,                     // 单发间隔(ms), 台架调快一点好试手感
            .target_speed = 11.6f,                         // 目标弹速(m/s)
            .bullet_speed_deadband = 0.3f,                 // 弹速死区
            .bullet_speed_adjustment = 300.0f,             // 弹速误差修正系数
            .one_barrel_heat_value = 100,                  // 每发42mm +100 (2027规则5.1.3, 与初速无关)
            .shooter_barrel_cooling_value = 100,           // 每秒冷却100 (2027表5-16 完成三级装配/装好发射机构后)
            .shooter_barrel_heat_limit = 300,              // 热量上限300 (2027表5-16 同上)    ====目前热量系统已关闭=====
        },
    .friction_motor_config[0] = FRICTION_MOTOR_CONFIG(&hcan1, 1, MOTOR_DIRECTION_NORMAL),
    .friction_motor_config[1] = FRICTION_MOTOR_CONFIG(&hcan1, 2, MOTOR_DIRECTION_NORMAL),
    .friction_motor_config[2] = FRICTION_MOTOR_CONFIG(&hcan1, 3, MOTOR_DIRECTION_NORMAL),
    /* 拨盘已经换成 DM-J4310(见上面 dm_loader_motor_config), 这台 3508 只是占位:
     * shoot_standard 的 ShootInit()/ShootTask() 一定会初始化并每帧操作它的 loader_motor,
     * 结构体里不给配置就编不过, 所以留一份"合法但物理上不存在"的 M3508 配置.
     * 占位项挂 CAN1 id 4(0x200 组帧第 4 字节), 台架上没有这只电机, 收不到反馈 -> 守护进程
     * 判离线, 输出恒为 0, 对总线和另外三只摩擦轮没有影响.
     * robot.c 每帧都把 load_mode 拉回 LOAD_STOP, 保证不会给占位电机下发角度目标. */
    .loader_motor_config = LOADER_MOTOR_CONFIG(&hcan1, 4, MOTOR_DIRECTION_NORMAL),   // 3508 拨盘, CAN id 4
};
