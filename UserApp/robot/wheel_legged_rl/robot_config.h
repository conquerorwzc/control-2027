#pragma once

#include "chassis.h"

#define CHASSIS_IMU_INIT_CONFIG                                      \
{                                                               \
.flag = 1,                                                  \
.offset_flag = 0, /* 启动时静止，在线标定陀螺仪零偏。 */       \
.scale = {1.0f, 1.0f, 1.0f},                                 \
/* TODO：核对安装角，使修正后的坐标为 x前、y左、z上。 */      \
.Yaw = 0.0f,                                                \
.Pitch = 0.0f,                                              \
.Roll = 0.0f,                                               \
/* 暂不做杆臂补偿；TODO：测量后填写，单位 m。 */              \
.CenterOffset = {0.0f, 0.0f, 0.0f},                          \
}

static const float kWheelMotorDegSPerRadS = (268.0f / 17.0f) * 57.2957795f;

static Chassis_Init_Config_s chassis_init_config = {
    .imu_config = CHASSIS_IMU_INIT_CONFIG,
    .wheel_target_limit_rad_s = 68.0f,
    .wheel_motor_deg_s_per_rad_s = kWheelMotorDegSPerRadS,
    .leg_param = {
        .first_m = 0.210f,
        .second_m = 0.248f,
        .virtual_second_m = 0.135f,
        .center_delta_rad = -1.4397221f,
        .min_leg_length_m = 0.16008f - 0.02f,
        .max_leg_length_m = 0.36486f + 0.02f,
    },
    // 髋：位置环 Kp/Kd × 角差，速度环 Kd × (速度参考 - CAN 实测角速度)。
    // 位置环 MaxOut 取 100 rad/s，大于最短角差 π rad 对应的最大速度参考。
    // 零点采用驱动反馈坐标，左髋反馈反向，右髋反馈同向。
    .leg_init_config = {
        [LEFT] = {
            .joint_motor_config = {
                [FRONT] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x01u, .rx_id = 0x11u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 52.0f / 2.5f, .MaxOut = 100.0f},
                        .speed_PID = {.Kp = 2.5f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = OTHER_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                        .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                    },
                },
                [REAR] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x02u, .rx_id = 0x12u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 52.0f / 2.5f, .MaxOut = 100.0f},
                        .speed_PID = {.Kp = 2.5f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = OTHER_FEED,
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
                    .Kp = 0.80f * (16384.0f / 20.0f) / kWheelMotorDegSPerRadS,
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .MaxOut = 16384.0f,
                },
            },
            .joint_zero_rad = {[FRONT] = 1.818558794f, [REAR] = -0.859433112f},
        },
        [RIGHT] = {
            .joint_motor_config = {
                [FRONT] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x03u, .rx_id = 0x13u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 48.0f / 3.0f, .MaxOut = 100.0f},
                        .speed_PID = {.Kp = 3.0f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = OTHER_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                    },
                },
                [REAR] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x04u, .rx_id = 0x14u},
                    .controller_param_init_config = {
                        .angle_PID = {.Kp = 48.0f / 3.0f, .MaxOut = 100.0f},
                        .speed_PID = {.Kp = 3.0f, .MaxOut = 40.0f},
                    },
                    .controller_setting_init_config = {
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = ANGLE_AND_SPEED_LOOP,
                        .angle_feedback_source = OTHER_FEED,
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
                    .Kp = 0.80f * (16384.0f / 20.0f) / kWheelMotorDegSPerRadS,
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .MaxOut = 16384.0f,
                },
            },
            .joint_zero_rad = {[FRONT] = 0.957186800f, [REAR] = 2.202671114f},
        },
    },
};
