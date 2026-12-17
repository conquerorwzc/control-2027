/**
******************************************************************************
* @file    robot_config.h
* @brief   robot配置模块实现文件，用于集中管理机器人配置与参数
******************************************************************************
*/
#pragma once

#include "robot.h"

// 编译warning,提醒开发者修改机器人参数
#ifndef ROBOT_CONFIG_PARAM_WARNING
#define ROBOT_CONFIG_PARAM_WARNING
#pragma message \
    "check if you have configured the parameters in robot_config.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define CHASSIS_BOARD  // 底盘板

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) || \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据

// 云台参数
#define YAW_ALIGN_DEG 347.0f
#define PITCH_HORIZON_ECD 5748  // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 11.0f   // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE -15.0f  // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)

// 私有宏,自动将编码器转换成角度值
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI)  // pitch水平时电机的角度,0-360
#define GYRO2GIMBAL_DIR_YAW 1    // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1  // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1   // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反


// 轮电机参数模板，追求响应一致，所以参数一样的，只有id有所区别
#define WHEEL_MAX_SLEW_RATE 100.0f
//  轮电机参数模板，追求响应一致，所以参数一样的，只有id有所区别
#define WHEEL_MOTOR_CONFIG(handle, id, reverse_flag, speed_kp, speed_ki)                                        \
  ((Motor_Init_Config_s){                                                                                      \
      .can_init_config =                                                                                       \
          {                                                                                                    \
              .can_handle = handle,                                                                            \
              .tx_id = id,                                                                                     \
          },                                                                                                   \
      .controller_param_init_config =                                                                          \
          {                                                                                                    \
              .speed_PID =                                                                                     \
                  {                                                                                            \
                      .Kp = speed_kp,                                                                        \
                      .Ki = speed_ki,                                                                        \
                      .Kd = 0,                                                                                 \
                      .IntegralLimit = 6000,                                                                   \
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement, \
                      .MaxOut = 15000,                                                                         \
                  },                                                                                           \
              .current_PID =                                                                                   \
                  {                                                                                            \
                      .Kp = 0,                                                                                 \
                      .Ki = 0,                                                                                 \
                      .Kd = 0,                                                                                 \
                      .IntegralLimit = 3000,                                                                   \
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement, \
                      .MaxOut = 15000,                                                                         \
                  },                                                                                           \
          },                                                                                                   \
      .controller_setting_init_config =                                                                        \
          {                                                                                                    \
              .angle_feedback_source = MOTOR_FEED,                                                             \
              .speed_feedback_source = MOTOR_FEED,                                                             \
              .outer_loop_type = SPEED_LOOP,                                                                   \
              .close_loop_type = SPEED_LOOP,                                                                   \
              .motor_reverse_flag = reverse_flag,                                                              \
              .feedback_reverse_flag = reverse_flag,                                                           \
          },                                                                                                   \
      .motor_type = M3508,                                                                                     \
  })
#define RUDDER_MOTOR_CONFIG(handle, id, reverse_flag, angle_kp, angle_kd, speed_kp, speed_ki)                    \
  ((Motor_Init_Config_s){                                                                                      \
      .can_init_config =                                                                                       \
          {                                                                                                    \
              .can_handle = handle,                                                                            \
              .tx_id = id,                                                                                     \
          },                                                                                                   \
      .controller_param_init_config =                                                                          \
          {                                                                                                    \
              .angle_PID =                                                                                     \
                  {                                                                                            \
                      .Kp = angle_kp,                                                                         \
                      .Ki = 0,                                                                                 \
                      .Kd = angle_kd,                                                                         \
                      .IntegralLimit = 960,                                                                  \
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement, \
                      .MaxOut = 1920,                                                                          \
                  },                                                                                           \
              .speed_PID =                                                                                     \
                  {                                                                                            \
                      .Kp = speed_kp,                                                                         \
                      .Ki = speed_ki,                                                                         \
                      .Kd = 0,                                                                                 \
                      .IntegralLimit = 12500,                                                                   \
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement, \
                      .MaxOut = 25000,                                                                         \
                  },                                                                                           \
              .current_PID =                                                                                   \
                  {                                                                                            \
                      .Kp = 0,                                                                                 \
                      .Ki = 0,                                                                                 \
                      .Kd = 0,                                                                                 \
                      .IntegralLimit = 3000,                                                                   \
                      .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement, \
                      .MaxOut = 15000,                                                                         \
                  },                                                                                           \
          },                                                                                                   \
      .controller_setting_init_config =                                                                        \
          {                                                                                                    \
              .angle_feedback_source = MOTOR_FEED,                                                             \
              .speed_feedback_source = MOTOR_FEED,                                                             \
              .outer_loop_type = SPEED_LOOP,                                                                   \
              .close_loop_type = SPEED_LOOP,                                                                   \
              .motor_reverse_flag = reverse_flag,                                                              \
              .feedback_reverse_flag = (Feedback_Reverse_Flag_e)(reverse_flag),                               \
          },                                                                                                   \
      .motor_type = GM6020,                                                                                    \
  })

// 舵轮零偏标定：置 1 后舵电机保持失能并回传编码器。
// 本地遥控器右拨杆中/上位时，前推左摇杆给四轮正向速度，用于确认舵轮朝向。
// 把机械正前方对应的 RTT ecd 填入 rudder_motor_offset，再置回 0。
#ifndef RUDDER_CALIB_MODE
#define RUDDER_CALIB_MODE 0
#endif

static Chassis_Init_Config_s chassis_init_config = {
    // 裁判系统未提供有效上限时的兜底功率
    .power_limit = 100U,
    .chassis_param =
        {
            // 底盘机械参数，长度单位为 mm
            .wheel_base = 350.0f,            // 纵向轴距
            .track_width = 300.0f,           // 横向轮距
            .center_gimbal_offset_x = 0.0f,  // 云台中心相对底盘中心的 x 轴偏移
            .center_gimbal_offset_y = 0.0f,  // 云台中心相对底盘中心的 y 轴偏移
            .wheel_radius = 60.0f,           // 轮子半径
            .wheel_reduction_ratio = 19.0f,  // 3508 减速比

            // 3508 功率模型参数
            .power_param.k0 = 0.7441993412640775f,
            .power_param.k1 = 0.006444284468539646f,
            .power_param.k2 = 0.0001423857226262331f,
            .power_param.k3 = 0.015644430204543864f,
            .power_param.k4 = 0.1580143850678086f,
            .power_param.k5 = 2.896721772539512e-05f,

            // 舵轮朝机械正前方时的原始编码器读数，按原 6020 ID 对应到实车轮位
            .rudder_motor_offset =
                {
                    [LF] = 3687,
                    [LB] = 3070,
                    [RB] = 5069,
                    [RF] = 5870,
                },
        },
    .super_cap_config = {
        .can_config = {
            .can_handle = &hcan1,  // 待确认实车接线
#ifdef CHASSIS_STEERING_HKUST
            .tx_id = 0x61,
            .rx_id = 0x51,
#else
            // 旧协议收发 ID 待实车确认
            .tx_id = 0x302,
            .rx_id = 0x301,
#endif
        },
    },

    // 四轮速度环按台架正反向阶跃分别匹配响应。
    .wheel_motor_config[LF] = WHEEL_MOTOR_CONFIG(&hcan1, 1, MOTOR_DIRECTION_REVERSE, 0.78f, 11.0f),
    .wheel_motor_config[LB] = WHEEL_MOTOR_CONFIG(&hcan1, 4, MOTOR_DIRECTION_REVERSE, 0.80f, 7.0f),
    .wheel_motor_config[RB] = WHEEL_MOTOR_CONFIG(&hcan1, 2, MOTOR_DIRECTION_NORMAL, 1.06f, 10.0f),
    .wheel_motor_config[RF] = WHEEL_MOTOR_CONFIG(&hcan1, 3, MOTOR_DIRECTION_NORMAL, 0.78f, 8.0f),

    // 按原始编码器顺时针增大的约定配置舵电机，输出与反馈同号。
    // 四个舵电机采用接地阶跃测试的增益和正常运行的输出限幅。
    // 参数顺序为角度环 Kp、Kd，速度环 Kp、Ki。
    .rudder_motor_config[LF] = RUDDER_MOTOR_CONFIG(&hcan2, 4, MOTOR_DIRECTION_NORMAL,51.0f, 0.23f, 17.5f, 205.0f ),
    .rudder_motor_config[LB] = RUDDER_MOTOR_CONFIG(&hcan2, 3, MOTOR_DIRECTION_NORMAL, 49.0f, 0.20f, 15.7f, 175.0f),
    .rudder_motor_config[RB] = RUDDER_MOTOR_CONFIG(&hcan2, 2, MOTOR_DIRECTION_NORMAL, 52.0f, 0.21f, 17.0f, 195.0f),
    .rudder_motor_config[RF] = RUDDER_MOTOR_CONFIG(&hcan2, 1, MOTOR_DIRECTION_NORMAL, 52.0f, 0.16f, 18.0f, 185.0f),
    .yaw_motor_config = RUDDER_MOTOR_CONFIG(&hcan1, 1, MOTOR_DIRECTION_REVERSE, 30.0f, 0.10f, 8.0f, 20.0f),

    .follow_pid =
        {
            // 跟随反馈 = 大 Yaw 关节角 + 小 Yaw 相对中位的偏角 δ（0.1°，云台板经报文 [14..15]
            // 下发），即"头部相对底盘"的真实朝向。原先只送大 Yaw 关节角且基本不变，误差恒定
            // 会让底盘持续自转，所以 Kp 一度被挂 0；合成角接上后再按"能跟住且不抖"整定。
            .Kp = 150.0f,
            .Ki = 10.0f,
            .Kd = 0.0f,
            .IntegralLimit = 1000.0f,
            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
            .MaxOut = 12000.0f,
            .DeadBand = 0.0f,
        },
};

// static Gimbal_Init_Config_s gimbal_init_config = {
//     .yaw_motor_config =
//         {
//             .controller_param_init_config =
//                 {
//                     .angle_PID =
//                     {
//                       .Kp = -1.5f,
//                       .Ki = 0.0f,
//                       .Kd = -0.08f,
//                       .DeadBand = 0.1f,
//                       .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                       .IntegralLimit = 5.0f,
//                       .MaxOut = 22.0f,
//                   },
//                     .speed_PID =
//                     {
//                       .Kp = 5500.0f,
//                       .Ki = 70.0f,
//                       .Kd = 0.0f,
//                       .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                       .IntegralLimit = 12000.0f,
//                       .MaxOut = 26000.0f,
//                   },
//
//                 },
//             .motor_type = GM6020,
//             .can_init_config =
//                 {
//                     .can_handle = &hcan1,
//                     .tx_id = 2,
//                 },
//             .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
//         },
//     .pitch_motor_config =
//         {
//             .controller_param_init_config =
//                 {
//                     .angle_PID =
//                     {
//                       .Kp = 0.8f,
//                       .Ki = 0.0f,
//                       .Kd = 0.0f,
//                       .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                       .IntegralLimit = 5.0f,
//                       .MaxOut = 25.0f,
//                   },
//               .speed_PID = {
//                       .Kp = 20000.0f,
//                       .Ki = 120.0f,
//                       .Kd = 0.0f,
//                       .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                       .IntegralLimit = 12000.0f,
//                       .MaxOut = 26000.0f,
//                   },
//                 },
//             .motor_type = GM6020,
//             .can_init_config =
//                 {
//                     .can_handle = &hcan2,
//                     .tx_id = 1,
//                 },
//             .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
//         },
// };

// #define FRICTION_MOTOR_CONFIG(handle, id, direction) \
// ((Motor_Init_Config_s) { \
// .controller_param_init_config = { \
// .speed_PID = { \
// .Kp = 0.5f, \
// .Ki = 0.0f, \
// .Kd = 0.0f, \
// .Improve = PID_Integral_Limit, \
// .IntegralLimit = 10000.0f, \
// .MaxOut = 15000.0f, \
// }, \
// }, \
// .controller_setting_init_config ={\
//   .angle_feedback_source = MOTOR_FEED,\
//   .speed_feedback_source = MOTOR_FEED,\
//   .outer_loop_type = SPEED_LOOP,\
//   .close_loop_type = SPEED_LOOP,\
//   .motor_reverse_flag = direction,\
// },\
// .motor_type = M3508, \
// .can_init_config = { \
// .can_handle = handle, \
// .tx_id = id, \
// }, \
// })

// static Shoot_Init_Config_s shoot_init_config = {
//     .shoot_param =
//         {
//             .one_bullet_delta_angle = 60.0f,          // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
//             .reduction_ratio_loader = 100.0f,         // 3508拨盘电机的减速比,英雄
//             .num_per_circle = 6,                      // 拨盘一圈的装载量
//             .loader_direction = -1,                    // 拨盘旋转方向,1为正向，-1为反向
//             .friction_num = 3,                        //摩擦轮数量
//         },
//     .friction_motor_config[0] = FRICTION_MOTOR_CONFIG(&hcan2, 1, MOTOR_DIRECTION_NORMAL),
//     .friction_motor_config[1] = FRICTION_MOTOR_CONFIG(&hcan2, 2, MOTOR_DIRECTION_REVERSE),
//     //.friction_motor_config[2] = FRICTION_MOTOR_CONFIG(&hcan2, 4, MOTOR_DIRECTION_NORMAL),
//
//     .loader_motor_config =
//         {
//             .controller_param_init_config =
//                 {
//                     .angle_PID =
//                         {
//                             .Kp = 30.0f,
//                             .Ki = 0.0f,
//                             .Kd = 0.0f,
//                             .MaxOut = 50000.0f,
//                         },
//                     .speed_PID =
//                         {
//                             .Kp = 2.0f,
//                             .Ki = 0.4f,
//                             .Kd = 0.0f,
//                             .Improve = PID_Integral_Limit | PID_ErrorHandle,
//                             .IntegralLimit = 7000.0f,
//                             .MaxOut = 16000.0f,
//                         },
//                 },
//             .motor_type = M3508,
//             .can_init_config =
//                 {
//                     .can_handle = &hcan2,
//                     .tx_id = 3,
//                 },
//             .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
//             .controller_setting_init_config.angle_feedback_source = MOTOR_FEED,
//             .controller_setting_init_config.speed_feedback_source = MOTOR_FEED,
//             .controller_setting_init_config.outer_loop_type = ANGLE_LOOP,
//             .controller_setting_init_config.close_loop_type = SPEED_LOOP | ANGLE_LOOP,
//         },
// };

// static SuperCap_Init_Config_s super_cap_config = {
//     .can_config = {
//         .can_handle = &hcan2,
//         .tx_id = 0x302,  // 超级电容默认接收id
//         .rx_id = 0x301,  // 超级电容默认发送id,注意tx和rx在其他人看来是反的
//     }}
#ifndef CONTROL_2026_ROBOT_CONFIG_H
#define CONTROL_2026_ROBOT_CONFIG_H

#pragma once

#include "robot.h"

#if DEVICE_ROLE_TX
// 发送板配置
#define BOARD_TX_ID 0x218
#define BOARD_RX_ID 0x219
#else
// 接收板配置
#define BOARD_TX_ID 0x211
#define BOARD_RX_ID 0x210
#endif

static CANComm_Init_Config_s comm_config = {
  .recv_data_len = sizeof(SentryGimbalToChassis_s), // 哨兵遥控及导航数据
  .send_data_len = 24,        // 发送数据长度，根据实际需求调整
  .daemon_count = 10,      // 100ms 无双板数据时停止底盘
  .can_config = {
    .can_handle = &hcan3,  // 双板通信改到CAN3
    .tx_id = BOARD_TX_ID,        // 发送ID，根据实际需求调整
    .rx_id = BOARD_RX_ID,        // 接收ID，根据实际需求调整
    .id = NULL                   // 将在CANCommInit中设置
  }
};

/* 角度高速报文（云台 -> 底盘，500 Hz）：只收 4 字节的大 Yaw 角 + 小 Yaw 偏角，
 * 用来降低 offset_angle 的延时。ID 与云台板 BOARD_ANGLE_TX_ID / RX_ID 对应。
 * 该链路掉线时 CalcOffsetAngle() 自动退回主报文的对应字段。 */
static CANComm_Init_Config_s angle_comm_config = {
  .recv_data_len = sizeof(GimbalAngleFast_s),
  .send_data_len = sizeof(GimbalAngleFast_s),
  .daemon_count = 100,   // 100 * 10ms = 1s
  .can_config = {
    .can_handle = &hcan3,
    .tx_id = 0x213,
    .rx_id = 0x212,
    .id = NULL
  }
};

#endif  // CONTROL_2026_ROBOT_CONFIG_H
