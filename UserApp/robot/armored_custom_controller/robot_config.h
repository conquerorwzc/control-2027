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

/* ===== 关节配置 =====
 * 分配: [0~2]=DM-J4310 (hfdcan1, tx 0x01~0x03 / rx 0x11~0x13)
 *       [3~5]=M3508无减速箱 (hfdcan2, C620 电机ID 1~3, 反馈自动 0x201~0x203)
 * reduction=θ电机/θ关节, 符号含方向, 两点标定后回填; q_max<=q_min=未标零不限幅.
 * 交互参数【rad 域】全零起步(=无力感/自由拖动).
 * DM PID 仅 FOLLOW 模式使用(RUN/TEACH 直写力矩); DJI PID 为 deg 域(反馈 total_angle=deg). */
#define DM_JOINT(_tx, _rx)                                                             \
    {                                                                                  \
        .reduction = 1.0f,  /* TODO 直连占位, 符号经两点标定 */                          \
        .q_min = 0.0f,                                                                 \
        .q_max = 0.0f,                                                                 \
        .q_zero = 0.0f,                                                                \
        .grav_q_offset = 0.0f,                                                         \
        .grav_ff_scale = 0.0f,  /* 模型未接入, 恒不补 */                                \
        .k_spring = 0.0f,                                                              \
        .k_damp = 0.0f,                                                                \
        .deadband = 0.0f,                                                              \
        .tau_max = 0.0f,                                                               \
        .tau_step = 0.0f,                                                              \
        .follow_rate = 0.0f,                                                           \
        .teach_damp = 0.0f,                                                            \
        .motor_config = {                                                              \
            .motor_type = J4310,                                                       \
            .can_init_config = {.can_handle = &hfdcan1, .tx_id = _tx, .rx_id = _rx},    \
            .controller_setting_init_config =                                          \
                {                                                                      \
                    .close_loop_type = SPEED_LOOP | ANGLE_LOOP,                        \
                    .outer_loop_type = ANGLE_LOOP,                                     \
                    .angle_feedback_source = MOTOR_FEED,                               \
                    .speed_feedback_source = MOTOR_FEED,                               \
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,                      \
                },                                                                     \
            .controller_param_init_config =                                            \
                {                                                                      \
                    .speed_PID = {.Kp = 0.2f,                                      \
                                  .Ki = 0.4f,                                      \
                                  .Kd = 0.0f,                                      \
                                  .MaxOut = DM_T_MAX_J4310,                        \
                                  .Improve = PID_Integral_Limit,                   \
                                  .IntegralLimit = 5.0f},                          \
                    .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit, \
                                  .Kp = 50.0f,                                     \
                                  .Ki = 0.0f,                                      \
                                  .Kd = 0.0f,                                      \
                                  .DeadBand = 0.0f,                                \
                                  .IntegralLimit = 5.0f,                           \
                                  .MaxOut = 15.0f},                                \
                },                                                                     \
        },                                                                             \
    }

#define DJI_JOINT(_id)                                                                 \
    {                                                                                  \
        .reduction = 1.0f,  /* TODO 直连占位, 符号经两点标定 */                          \
        .q_min = 0.0f,                                                                 \
        .q_max = 0.0f,                                                                 \
        .q_zero = 0.0f,                                                                \
        .grav_q_offset = 0.0f,                                                         \
        .grav_ff_scale = 0.0f,                                                         \
        .k_spring = 0.0f,                                                              \
        .k_damp = 0.0f,                                                                \
        .deadband = 0.0f,                                                              \
        .tau_max = 0.0f,                                                               \
        .tau_step = 0.0f,                                                              \
        .follow_rate = 0.0f,                                                           \
        .teach_damp = 0.0f,                                                            \
        .motor_config = {                                                              \
            .motor_type = M3508,                                                       \
            .can_init_config = {.can_handle = &hfdcan2, .tx_id = _id},                  \
            .controller_setting_init_config =                                          \
                {                                                                      \
                    .close_loop_type = SPEED_LOOP | ANGLE_LOOP,                        \
                    .outer_loop_type = ANGLE_LOOP,                                     \
                    .angle_feedback_source = MOTOR_FEED,                               \
                    .speed_feedback_source = MOTOR_FEED,                               \
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,                      \
                },                                                                     \
            .controller_param_init_config =                                            \
                {                                                                      \
                    .speed_PID = {.Kp = 6.0f,                                      \
                                  .Ki = 0.5f,                                      \
                                  .Kd = 0.0f,                                      \
                                  .MaxOut = 16384.0f,                              \
                                  .Improve = PID_Integral_Limit,                   \
                                  .IntegralLimit = 8000.0f},                       \
                    .angle_PID = {.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit, \
                                  .Kp = 2.0f,                                      \
                                  .Ki = 0.0f,                                      \
                                  .Kd = 0.0f,                                      \
                                  .DeadBand = 0.0f,                                \
                                  .IntegralLimit = 300.0f,                         \
                                  .MaxOut = 300.0f},                               \
                },                                                                     \
        },                                                                             \
    }

static CustomController_Init_Config_s cc_init_config = {
    .motor_num = CC_NUM,
    .joint =
        {
            [0] = DM_JOINT(0x01, 0x11),
            [1] = DM_JOINT(0x02, 0x12),
            [2] = DM_JOINT(0x03, 0x13),
            [3] = DJI_JOINT(1),
            [4] = DJI_JOINT(2),
            [5] = DJI_JOINT(3),
        },
};
