/**
 ******************************************************************************
 * @file    robot_config.h
 * @brief   2027 自定义控制器(主臂)配置: 6 关节混合驱动表 + 遥控参数
 ******************************************************************************
 */
#pragma once

#include "custom_controller.h"
#include "robot.h"

/* ===== 数量与映射 ===== */
#define CC_NUM 6u

#define ROCKER_DEADZONE 10  // 摇杆死区(满量程±660)

/* ===== 遥控位控(CC_RCPOS): 左sw上档=J1~J3, 中档=J4~J6, 满推杆目标以 CMD_RATE_x rad/s 移动 =====
 * UP 档:  左摇杆上下→J1, 左摇杆左右→J2, 右摇杆上下→J3 (右摇杆左右空闲)
 * MID 档: 左摇杆上下→J4, 左摇杆左右→J5, 右摇杆上下→J6 (右摇杆左右空闲) */
#define CMD_RATE_0 1.5f  // J1 (DM)
#define CMD_RATE_1 1.5f  // J2 (DM)
#define CMD_RATE_2 1.5f  // J3 (DM)
#define CMD_RATE_3 2.0f  // J4 (DJI)
#define CMD_RATE_4 2.0f  // J5 (DJI)
#define CMD_RATE_5 2.0f  // J6 (DJI)
#define CC_RC_LIMIT 3.14f /* TODO 临时台架行程 rad(未标零, 对称限位与方向符号无关), 标定后回填真实行程 */

/* ===== J5 堵转标零(CC_INIT 步0): 上电首次解锁自动执行, 零点=双挡块行程中点 =====
 * M3508 total_angle 掉电清零且 C620 无零点保存指令 → 每次上电解锁都重标, 结果只存本次会话 RAM.
 * 阈值/超时等共享参数在 custom_controller.h CC_HOME_*; 方向台架两点定: A向推向的挡块若不是
 * 预期端, 翻 CC_HOME_DIR_J5 符号. */
#define CC_HOME_DIR_J5    (-1.0f) /* TODO 台架两点定: A向电机域推进方向(指向挡块) */
#define CC_HOME_SPEED_J5  0.1f    /* 电机域斜坡速度 deg/tick(1kHz→100deg/s), 台架整定 */

/* ===== 初始位姿(CC_INIT 步1): 标零后全轴逼近 init_q, 到位交棒工作态 ===== */
#define INIT_Q_J1  0.0f  /* TODO 台架定初始位姿后回填 */
#define INIT_Q_J2  0.0f
#define INIT_Q_J3  0.0f
#define INIT_Q_J4  0.0f
#define INIT_Q_J5  0.0f  /* 0=行程中点(标定后零点即中点), 可直接用 */
#define INIT_Q_J6  0.0f

/* ===== 关节配置 =====
 * 分配(2026-12-11 定案: 6 台全上 hcan1 单总线):
 *   [0] J1 yaw     DM-J4310     tx 0x01 / rx 0x11
 *   [1] J2 肩pitch  DM-J4340P   tx 0x02 / rx 0x12
 *   [2] J3 肘pitch  DM-J4310    tx 0x03 / rx 0x13
 *   [3] J4         M3508 (C620 ID1)   反馈 0x201
 *   [4] J5         M3508 (C620 ID2)   反馈 0x202  ← 唯一堵转标零轴
 *   [5] J6         M3508 (C620 ID3)   反馈 0x203

 * 交互参数【rad 域】, 力反馈组全零起步.
 * DM PID 仅 FOLLOW/RCPOS 用(RUN/TEACH 直写力矩); DJI PID 为 deg 域(反馈 total_angle=deg).
 * follow_rate=组件侧速率限幅, 取同档 CMD_RATE(纯透传); 若改小可再平滑目标阶跃. */

static CustomController_Init_Config_s cc_init_config = {
    .motor_num = CC_NUM,
    .joint =
        {
            /* ====== [0] J1 yaw: DM-J4310 (10:1) ====== */
            [0] =
                {
                    .reduction = 1.0f,
                    .q_min = -CC_RC_LIMIT,
                    .q_max = CC_RC_LIMIT,
                    .q_zero = 0.0f,
                    .grav_q_offset = 0.0f,
                    .grav_ff_scale = 0.0f, /* 模型未接入, 恒不补 */
                    .k_spring = 0.0f,
                    .k_damp = 0.0f,
                    .deadband = 0.0f,
                    .tau_max = 0.0f,
                    .tau_step = 0.0f,
                    .follow_rate = CMD_RATE_0,
                    .teach_damp = 0.0f,
                    .init_q = INIT_Q_J1,
                    .motor_config = {
                        .motor_type = J4310,
                        .can_init_config = {.can_handle = &hcan1, .tx_id = 0x01, .rx_id = 0x11},
                        .controller_setting_init_config =
                            {
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .outer_loop_type = ANGLE_LOOP,
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID = {.Kp = 0.2f,
                                              .Ki = 0.4f,
                                              .Kd = 0.0f,
                                              .MaxOut = DM_T_MAX_J4310,
                                              .Improve = PID_Integral_Limit,
                                              .IntegralLimit = 5.0f},
                                .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                              .Kp = 50.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .DeadBand = 0.0f,
                                              .IntegralLimit = 5.0f,
                                              .MaxOut = 15.0f},
                            },
                    },
                },
            /* ====== [1] J2 肩pitch: DM-J4340P (40:1) ====== */
            [1] =
                {
                    .reduction = -1.0f,
                    .q_min = -CC_RC_LIMIT,
                    .q_max = CC_RC_LIMIT,
                    .q_zero = 0.0f,
                    .grav_q_offset = 0.0f, /* DM 0xFE 标零后 q=模型零, offset=0 (标零前勿开本轴前馈) */
                    .grav_ff_scale = 1.194f, /* 首开轴: J2 力矩最大最好验证; 其余轴 0=不补, 台架逐轴放 */
                    .k_spring = 0.0f,
                    .k_damp = 0.0f,
                    .deadband = 0.0f,
                    .tau_max = 0.0f,
                    .tau_step = 0.0f,
                    .follow_rate = CMD_RATE_1,
                    .teach_damp = 0.0f,
                    .init_q = INIT_Q_J2,
                    .motor_config = {
                        .motor_type = J4340,
                        .can_init_config = {.can_handle = &hcan1, .tx_id = 0x02, .rx_id = 0x12},
                        .controller_setting_init_config =
                            {
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .outer_loop_type = ANGLE_LOOP,
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID = {.Kp = 0.2f,
                                              .Ki = 0.4f,
                                              .Kd = 0.0f,
                                              .MaxOut = DM_T_MAX_J4340,
                                              .Improve = PID_Integral_Limit,
                                              .IntegralLimit = 5.0f},
                                .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                              .Kp = 50.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .DeadBand = 0.0f,
                                              .IntegralLimit = 5.0f,
                                              .MaxOut = 15.0f},
                            },
                    },
                },
            /* ====== [2] J3 肘pitch: DM-J4310 (10:1) ====== */
            [2] =
                {
                    .reduction = -1.0f,
                    .q_min = -CC_RC_LIMIT,
                    .q_max = CC_RC_LIMIT,
                    .q_zero = 0.0f,
                    .grav_q_offset = 0.0f,
                    .grav_ff_scale = 1.273f,
                    .k_spring = 0.0f,
                    .k_damp = 0.0f,
                    .deadband = 0.0f,
                    .tau_max = 0.0f,
                    .tau_step = 0.0f,
                    .follow_rate = CMD_RATE_2,
                    .teach_damp = 0.0f,
                    .init_q = INIT_Q_J3,
                    .motor_config = {
                        .motor_type = J4310,
                        .can_init_config = {.can_handle = &hcan1, .tx_id = 0x03, .rx_id = 0x13},
                        .controller_setting_init_config =
                            {
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .outer_loop_type = ANGLE_LOOP,
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID = {.Kp = 0.2f,
                                              .Ki = 0.4f,
                                              .Kd = 0.0f,
                                              .MaxOut = DM_T_MAX_J4310,
                                              .Improve = PID_Integral_Limit,
                                              .IntegralLimit = 5.0f},
                                .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                              .Kp = 50.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .DeadBand = 0.0f,
                                              .IntegralLimit = 5.0f,
                                              .MaxOut = 15.0f},
                            },
                    },
                },
            /* ====== [3] J4 前臂roll: M3508 直驱 (C620 ID1) ====== */
            [3] =
                {
                    .reduction = 1.0f, /* TODO 符号经两点标定 (3508 无减速箱直驱) */
                    .q_min = -CC_RC_LIMIT,
                    .q_max = CC_RC_LIMIT,
                    .q_zero = 0.0f,
                    .grav_q_offset = 0.0f,
                    .grav_ff_scale = 0.925f,
                    .k_spring = 0.0f,
                    .k_damp = 0.0f,
                    .deadband = 0.0f,
                    .tau_max = 0.0f,
                    .tau_step = 0.0f,
                    .follow_rate = CMD_RATE_3,
                    .teach_damp = 0.008f,
                    .init_q = INIT_Q_J4,
                    /* dir=±1 且 speed>0 才标零, 0 = 不标零 (J4 无硬挡块: 工装块参考位姿走标零固件快照) */
                    .homing = {.dir = 0.0f, .speed = 0.0f},
                    .motor_config = {
                        .motor_type = M3508,
                        .can_init_config = {.can_handle = &hcan1, .tx_id = 1},
                        .controller_setting_init_config =
                            {
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .outer_loop_type = ANGLE_LOOP,
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID = {.Kp = 2.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .MaxOut = 16384.0f,
                                              .Improve = PID_Integral_Limit,
                                              .IntegralLimit = 8000.0f},
                                .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                              .Kp = 60.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .DeadBand = 0.0f,
                                              .IntegralLimit = 300.0f,
                                              .MaxOut = 8000.0f},
                            },
                    },
                },
            /* ====== [4] J5 腕pitch: M3508 直驱 (C620 ID2), 唯一堵转标零轴 ====== */
            [4] =
                {
                    .reduction = 1.0f, /* TODO 符号经两点标定 (3508 无减速箱直驱) */
                    .q_min = -CC_RC_LIMIT,
                    .q_max = CC_RC_LIMIT,
                    .q_zero = 0.0f,
                    .grav_q_offset = 0.0f,
                    .grav_ff_scale = 0.913f,
                    .k_spring = 0.0f,
                    .k_damp = 0.0f,
                    .deadband = 0.0f,
                    .tau_max = 0.0f,
                    .tau_step = 0.0f,
                    .follow_rate = CMD_RATE_4,
                    .teach_damp = 0.01f,
                    .init_q = INIT_Q_J5,
                    .homing = {.dir = CC_HOME_DIR_J5, .speed = CC_HOME_SPEED_J5},
                    .motor_config = {
                        .motor_type = M3508,
                        .can_init_config = {.can_handle = &hcan1, .tx_id = 2},
                        .controller_setting_init_config =
                            {
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .outer_loop_type = ANGLE_LOOP,
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID = {.Kp = 2.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .MaxOut = 16384.0f,
                                              .Improve = PID_Integral_Limit,
                                              .IntegralLimit = 8000.0f},
                                .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                              .Kp = 60.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .DeadBand = 0.0f,
                                              .IntegralLimit = 300.0f,
                                              .MaxOut = 8000.0f},
                            },
                    },
                },
            /* ====== [5] J6 末端roll: M3508 直驱 (C620 ID3) ====== */
            [5] =
                {
                    .reduction = 1.0f, /* TODO 符号经两点标定 (3508 无减速箱直驱) */
                    .q_min = -CC_RC_LIMIT,
                    .q_max = CC_RC_LIMIT,
                    .q_zero = 0.0f,
                    .grav_q_offset = 0.0f,
                    .grav_ff_scale = 0.0f,
                    .k_spring = 0.0f,
                    .k_damp = 0.0f,
                    .deadband = 0.0f,
                    .tau_max = 0.0f,
                    .tau_step = 0.0f,
                    .follow_rate = CMD_RATE_5,
                    .teach_damp = 0.0f,
                    .init_q = INIT_Q_J6,
                    .homing = {.dir = 0.0f, .speed = 0.0f},
                    .motor_config = {
                        .motor_type = M3508,
                        .can_init_config = {.can_handle = &hcan1, .tx_id = 3},
                        .controller_setting_init_config =
                            {
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .outer_loop_type = ANGLE_LOOP,
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID = {.Kp = 2.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .MaxOut = 16384.0f,
                                              .Improve = PID_Integral_Limit,
                                              .IntegralLimit = 8000.0f},
                                .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                                              .Kp = 60.0f,
                                              .Ki = 0.0f,
                                              .Kd = 0.0f,
                                              .DeadBand = 0.0f,
                                              .IntegralLimit = 300.0f,
                                              .MaxOut = 8000.0f},
                            },
                    },
                },
        },
};
