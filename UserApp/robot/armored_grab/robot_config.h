/**
 ******************************************************************************
* @file    robot_config.h
* @brief   robot配置模块实现文件，用于集中管理机器人配置与参数
 ******************************************************************************
 */
#pragma once

#include "grab.h"
#include "robot.h"

/* ===== 数量与映射参数 ===== */
#define MOTOR_NUM 7u  // 7台全部握手/锚定;
#define MOTOR_MAX 7u

#if MOTOR_NUM > GRAB_MOTOR_NUM
#error "MOTOR_NUM 超过组件上限 GRAB_MOTOR_NUM (grab.h)"
#endif

#define ROCKER_DEADZONE 10  // 摇杆死区(满量程±660)

/* ===== 摇杆增量映射:目标以 CMD_RATE_x rad/s 移动(满速率),
   左sw上档驱动0~3号, 中档驱动4~6号(DOWN 不映射) ===== */
#define CMD_RATE_0 1.5f       // 左摇杆上下 → 0号(J4340P) 满推杆目标速度 rad/s
#define CMD_RATE_1 1.5f       // 左摇杆左右 → 1号(J8009P)
#define CMD_RATE_2 1.5f       // 右摇杆上下 → 2号(J4340)
#define CMD_RATE_3 1.5f       // 右摇杆左右 → 3号(J4310)
#define CMD_RATE_4 3.0f       // 中档: 左摇杆上下 → 4号(J4310)
#define CMD_RATE_5 3.0f       // 中档: 左摇杆左右 → 5号(J4310)
#define CMD_RATE_6 1.0f       // 中档: 右摇杆上下 → 6号(J4310)


static Grab_Init_Config_s grab_init_config = {
    .grab_param =
        {
            .motor_num = 7,
        },
    .joint =
        {
    /* ID 规划: 控制帧 tx_id = 0x01~0x07, 反馈帧 rx_id(master) = 0x11~0x17
       电机侧须在上位机同步配置 CAN_ID / MASTER_ID, 与本表槽位一一对应 */

    [0] =
        {
            .reduction = 1.0f,
            .q_min = 0.0f,
            .q_max = 0.0f,
            .grav_q_offset = 0.0f,
            .grav_ff_scale = 1.0f,
            .motor_config = {
                .motor_type = J4340,
                .can_init_config =
                    {
                        .can_handle = &hfdcan1,
                        .tx_id = 0x01,
                        .rx_id = 0x11,
                    },
                .controller_setting_init_config =
                    {
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .outer_loop_type = ANGLE_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 装反方向时改 MOTOR_DIRECTION_REVERSE
                    },
                .controller_param_init_config =
                    {
                        .speed_PID = {.Kp = 5.0f,
                                      .Ki = 10.0f,
                                      .Kd = 0.0f,
                                      .MaxOut = DM_T_MAX_J4340,
                                      .Improve = PID_Integral_Limit,
                                      .IntegralLimit = 5.0f},
                        .angle_PID =
                            {
                                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                .Kp = 40,
                                .Ki = 0,
                                .Kd = 0,
                                .DeadBand = 0,
                                .IntegralLimit = 150,
                                .MaxOut = 5.0f,
                            },
                    },
            },
        },
    [1] =
        {
            .reduction = 1.0f,  // 1号(J8009P): J2反装(转子在回转座)
            .q_min = -1.536f,
            .q_max = 1.536f,
            .grav_q_offset = 0.0f,
            .grav_ff_scale = 1.17f,
            .fric_tc = 0.45f,  // 暖机巡航拟合(12-04/05 三次扫描; 冷机约 0.9 勿回用)
            .motor_config = {
                .motor_type = J8009P,
                .can_init_config =
                    {
                        .can_handle = &hfdcan1,
                        .tx_id = 0x02,
                        .rx_id = 0x12,
                    },
                .controller_setting_init_config =
                    {
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .outer_loop_type = ANGLE_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 装反方向时改 MOTOR_DIRECTION_REVERSE
                    },
                .controller_param_init_config =
                    {
                        .speed_PID =
                            {.Kp = 4.4f,
                                .Ki = 3.0f,
                                .Kd = 0.0f,
                                .DeadBand = 0.0f,
                                .MaxOut = DM_T_MAX_J8009P,
                                .Improve = PID_Integral_Limit,
                                .IntegralLimit = 0.55f},  // ≈1.2×暖τc, 摩擦前馈扛大头后积分只补零头
                        .angle_PID =
                            {
                                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_DerivativeFilter,
                                .Kp = 30.0f,
                                .Ki = 0,
                                .Kd = 0.4,
                                .DeadBand = 0,  // 死区钉边沿 0.42°→清零(sweep⑤); Kd=0.4 保留: 155414 A/B 证明拆掉它巡航纹波×2.5
                                .IntegralLimit = 5.0f,
                                .Derivative_LPF_RC = 0.0032f,
                                .MaxOut = 15.0f,
                            },
                    },
            },
        },
    [2] =
        {
            .reduction = -1.5f,  // 2号(J4340): J3同步带 HTD3M 20T→30T = 1.5
            .q_min = -1.34f,
            .q_max = 1.34f,
            .grav_q_offset = 0.0f,
            .grav_ff_scale = 1.12f,
            .fric_tc = 0.65f,  // 暖机巡航拟合
            .motor_config = {
                .motor_type = J4340,
                .can_init_config =
                    {
                        .can_handle = &hfdcan1,
                        .tx_id = 0x03,
                        .rx_id = 0x13,
                    },
                .controller_setting_init_config =
                    {
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .outer_loop_type = ANGLE_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 装反方向时改 MOTOR_DIRECTION_REVERSE
                    },
                .controller_param_init_config =
                    {
                        .speed_PID =
                            {
                                .Kp = 2.5f,
                                .Ki = 10.0f,
                                .Kd = 0.0f,
                                .DeadBand = 0.0f,  // sweep①: 未清时保持段 82% 输出恒零+bang-bang
                                .MaxOut = DM_T_MAX_J4340,
                                .Improve = PID_Integral_Limit,
                                .IntegralLimit = 0.78f},  // ≈1.2×暖τc
                        .angle_PID =
                            {
                                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                .Kp = 35,
                                .Ki = 0,
                                .Kd = 0,
                                .DeadBand = 0,  // 死区钉边沿 0.30°→清零(sweep⑤)
                                .IntegralLimit = 150,
                                .MaxOut = 5.0f,
                            },
                    },
            },
        },
    [3] =
        {
            .reduction = -1.0f,  // 3号(J4310): J4直连(预测+1), 符号含方向
            .q_min = -2.758f,
            .q_max = 2.758f,
            .grav_q_offset = 0.0f,
            .grav_ff_scale = 1.45f,
            .fric_tc = 0.07f,  // 暖机巡航拟合
            .motor_config = {
                .motor_type = J4310,
                .can_init_config =
                    {
                        .can_handle = &hfdcan1,
                        .tx_id = 0x04,
                        .rx_id = 0x14,
                    },
                .controller_setting_init_config =
                    {
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .outer_loop_type = ANGLE_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 装反方向时改 MOTOR_DIRECTION_REVERSE
                    },
                .controller_param_init_config =
                    {
                        .speed_PID = {.Kp = 0.2f,
                                      .Ki = 0.4f,
                                      .Kd = 0.0f,
                                      .MaxOut = DM_T_MAX_J4310,
                                      .Improve = PID_Integral_Limit,
                                      .IntegralLimit = 0.08f},  // ≈1.2×暖τc(无死区对照关节, 最干净拟合)
                        .angle_PID =
                            {
                                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                .Kp = 50,
                                .Ki = 0,
                                .Kd = 0,
                                .DeadBand = 0,
                                .IntegralLimit = 5.0f,
                                .MaxOut = 15.0f,
                            },
                    },
            },
        },
    [4] =
        {
            .reduction = -1.0f,  // 4号(J4310): J5腕pitch直连
            .q_min = -1.770f,
            .q_max = 1.770f,
            .grav_q_offset = 0.0f,
            .grav_ff_scale = 1.12f,
            .fric_tc = 0.05f,  // 暖机巡航拟合
            .motor_config = {
                .motor_type = J4310,
                .can_init_config =
                    {
                        .can_handle = &hfdcan1,
                        .tx_id = 0x05,
                        .rx_id = 0x15,
                    },
                .controller_setting_init_config =
                    {
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .outer_loop_type = ANGLE_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 装反方向时改 MOTOR_DIRECTION_REVERSE
                    },
                .controller_param_init_config =
                    {
                        .speed_PID = {.Kp = 0.2f,
                                      .Ki = 0.1f,
                                      .Kd = 0.0f,
                                      //.DeadBand = 0.05f,
                                      .MaxOut = DM_T_MAX_J4310,
                                      .Improve = PID_Integral_Limit,
                                      .IntegralLimit = 0.06f},  // ≈1.2×暖τc; 配合摩擦前馈治 stick-slip
                        .angle_PID =
                            {
                                .Improve = PID_DerivativeFilter,
                                .Kp = 50,
                                .Ki = 0,
                                .Kd = 0,        // sweep⑤: Kd=1.2 等效速度增益 0.44 ↔ 13.5Hz 张弛; RC 留着可回抬
                                .DeadBand = 0,  // 死区钉边沿 0.46°→清零(sweep⑤)
                                .IntegralLimit = 5.0f,
                                .Derivative_LPF_RC = 0.0032f,
                                .MaxOut = 15.0f,
                            },
                    },
            },
        },
    [5] =
        {
            .reduction = 1.0f,  // 5号(J4310): J6工具roll直连
            .q_min = 0.0f,
            .q_max = 0.0f,
            .grav_q_offset = 0.0f,
            .grav_ff_scale = 1.0f,
            .fric_tc = 0.0f,  // J6 未实测: 建议按 J5 量级(~0.05)标定后补
            .motor_config = {
                .motor_type = J4310,
                .can_init_config =
                    {
                        .can_handle = &hfdcan1,
                        .tx_id = 0x06,
                        .rx_id = 0x16,
                    },
                .controller_setting_init_config =
                    {
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .outer_loop_type = ANGLE_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 装反方向时改 MOTOR_DIRECTION_REVERSE
                    },
                .controller_param_init_config =
                    {
                        .speed_PID = {.Kp = 0.2f,
                                      .Ki = 0.1f,
                                      .Kd = 0.0f,
                                      //.DeadBand = 0.05f,
                                      .MaxOut = DM_T_MAX_J4310,
                                      .Improve = PID_Integral_Limit,
                                      .IntegralLimit = 5.0f},
                        .angle_PID =
                            {
                                .Improve = PID_DerivativeFilter |PID_Integral_Limit,
                                .Kp = 50,
                                .Ki = 0,
                                .Kd = 0,        // sweep⑤: 保持段力矩尖峰(未滤波+Kd=0.4), 归零
                                .DeadBand = 0,
                                .IntegralLimit = 5.0f,
                                .MaxOut = 15.0f,
                            },
                    },
            },
        },
    [6] =
        {
            .reduction = 1.0f,  // 6号(J4310)
            .q_min = 0.0f,
            .q_max = 0.0f,  // 夹爪行程 TBD
            .grav_q_offset = 0.0f,
            .grav_ff_scale = 0.0f,
            .fric_tc = 0.0f,
            .motor_config = {
                .motor_type = J4310,
                .can_init_config =
                    {
                        .can_handle = &hfdcan1,
                        .tx_id = 0x07,
                        .rx_id = 0x17,
                    },
                .controller_setting_init_config =
                    {
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .outer_loop_type = ANGLE_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 装反方向时改 MOTOR_DIRECTION_REVERSE
                    },
                .controller_param_init_config =
                    {
                        .speed_PID = {.Kp = 0.2f,
                                      .Ki = 0.8f,
                                      .Kd = 0.0f,
                                      //.DeadBand = 0.05f,
                                      .MaxOut = DM_T_MAX_J4310,
                                      .Improve = PID_Integral_Limit,
                                      .IntegralLimit = 5.0f},
                        .angle_PID =
                            {
                                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                .Kp = 50,
                                .Ki = 0,
                                .Kd = 0,
                                .DeadBand = 0,
                                .IntegralLimit = 5.0f,
                                .MaxOut = 15.0f,
                            },
                    },
            },
        },
    },
};
