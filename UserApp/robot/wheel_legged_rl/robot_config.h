#pragma once

#include "chassis.h"

static Chassis_Init_Config_s chassis_init_config = {
    .imu_config = {
        .flag = 1,
        .offset_flag = 1,  // 启动时静止，离线标定陀螺仪零偏。
        .scale = {1.0f, 1.0f, 1.0f},
        // TODO：核对安装角，使修正后的坐标为 x前、y左、z上。
        .Yaw = -90.0f,
        .Pitch = 180.0f,
        .Roll = 0.0f,
        .GyroOffset = {0.00100411696f, -0.00261861901f, -0.000968750101f},
    },
    .leg_param = {
        .first_m = 0.210f,
        .second_m = 0.248f,
        .virtual_second_m = 0.135f,
        .center_delta_rad = -1.657190125f,
        .min_leg_length_m = 0.16008f - 0.02f,
        .max_leg_length_m = 0.36486f + 0.02f,
        .wheel_reduction_ratio = 268.0f / 17.0f,
    },
    // 髋：位置环 Kp/Kd × 角差，速度环 Kd × (速度参考 - CAN 实测角速度)。
    // 位置环 MaxOut 取 100 rad/s，大于最短角差 π rad 对应的最大速度参考。
    // 2026-12-25：SolidWorks 前杆 -29.43°、后杆 +65.52°；扫频原始反馈按前、后排列（rad）。
    // offset = 归一化反馈 - 标定杆角 + 策略默认杆角（前 0.12268558214，后 3.018907071）。
    // 左侧驱动反向，原始值 -1.308651920、-0.271419525；右侧同向，-1.853017810、0.213816643。
    // 右侧按同一机械姿态换算，首次使能前需核对两腿杆角和实际姿态。
    .leg_init_config = {
        [LEFT] = {
            .offset_rad = {[FRONT] = 1.944987901f, [REAR] = 2.146786870f},
            .joint_motor_config = {
                [FRONT] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x03u, .rx_id = 0x13u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 20.8f, .MaxOut = 100.0f},  // 52 / 2.5
                        .speed_PID = {.Kp = 2.5f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                        .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                    },
                },
                [REAR] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x04u, .rx_id = 0x14u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 20.8f, .MaxOut = 100.0f},  // 52 / 2.5
                        .speed_PID = {.Kp = 2.5f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                        .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                    },
                },
            },
            .wheel_motor_config = {
                .motor_type = M3508,
                .can_init_config = {.can_handle = &hcan1, .tx_id = 1u},
                .controller_setting_init_config = {
                    .outer_loop_type = SPEED_LOOP,
                    .close_loop_type = SPEED_LOOP,
                    .speed_feedback_source = MOTOR_FEED,
                    .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                    .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                },
                .controller_param_init_config.speed_PID = {
                    .Kp = 0.7255568f,  // 0.80 × (16384 / 20) ÷ ((268 / 17) × 180/π)
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .MaxOut = 16384.0f,
                },
            },
        },
        [RIGHT] = {
            .offset_rad = {[FRONT] = -1.216681829f, [REAR] = 2.089183988f},
            .joint_motor_config = {
                [FRONT] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x03u, .rx_id = 0x13u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 16.0f, .MaxOut = 100.0f},  // 48 / 3
                        .speed_PID = {.Kp = 3.0f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                    },
                },
                [REAR] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x04u, .rx_id = 0x14u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 16.0f, .MaxOut = 100.0f},  // 48 / 3
                        .speed_PID = {.Kp = 3.0f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                    },
                },
            },
            .wheel_motor_config = {
                .motor_type = M3508,
                .can_init_config = {.can_handle = &hcan2, .tx_id = 2u},
                .controller_setting_init_config = {
                    .outer_loop_type = SPEED_LOOP,
                    .close_loop_type = SPEED_LOOP,
                    .speed_feedback_source = MOTOR_FEED,
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                    .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
                },
                .controller_param_init_config.speed_PID = {
                    .Kp = 0.7255568f,  // 0.80 × (16384 / 20) ÷ ((268 / 17) × 180/π)
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .MaxOut = 16384.0f,
                },
            },
        },
    },
};
