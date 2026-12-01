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
#include "dji_motor.h"
#include "dmmotor.h"
enum {
    WHEEL_LEFT = 0,
    WHEEL_RIGHT,
    WHEEL_COUNT,
};

#define WHEEL_REDUCTION_RATIO          (268.0f / 17.0f)
#define WHEEL_TARGET_LIMIT_RAD_S       68.0f
#define C620_MAX_COMMAND_COUNTS        16384.0f
#define C620_COUNTS_PER_AMP            (C620_MAX_COMMAND_COUNTS / 20.0f)
#define WHEEL_SPEED_KP_COUNTS          (0.80f * C620_COUNTS_PER_AMP)

static float wheel_speed_rad_s[WHEEL_COUNT];

#define WHEEL_MOTOR_CONFIG(side_, can_, id_, reverse_)                       \
    {                                                                       \
        .motor_type = M3508,                                                \
        .can_init_config = {.can_handle = (can_), .tx_id = (id_)},            \
        .controller_setting_init_config = {                                  \
            .outer_loop_type = SPEED_LOOP,                                   \
            .close_loop_type = SPEED_LOOP,                                   \
            .speed_feedback_source = OTHER_FEED,                             \
            .motor_reverse_flag = (reverse_),                                \
        },                                                                   \
        .controller_param_init_config = {                                    \
            .other_speed_feedback_ptr = &wheel_speed_rad_s[(side_)],          \
            .speed_PID = {                                                   \
                .Kp = WHEEL_SPEED_KP_COUNTS,                                  \
                .Ki = 0.0f,                                                 \
                .Kd = 0.0f,                                                 \
                .MaxOut = C620_MAX_COMMAND_COUNTS,                            \
                .DeadBand = 0.0f,                                            \
            },                                                               \
        },                                                                   \
    }

static Motor_Init_Config_s wheel_motor_config[WHEEL_COUNT] = {
    [WHEEL_LEFT] = WHEEL_MOTOR_CONFIG(WHEEL_LEFT, &hcan1, 1u, MOTOR_DIRECTION_REVERSE),
    [WHEEL_RIGHT] = WHEEL_MOTOR_CONFIG(WHEEL_RIGHT, &hcan2, 2u, MOTOR_DIRECTION_NORMAL),
};

#undef WHEEL_MOTOR_CONFIG
