#pragma once

#include "chassis.h"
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
static Chassis_Init_Config_s chassis_init_config = {
    .leg_param = {
        .first_m = 0.210f,
        .second_m = 0.248f,
        .virtual_second_m = 0.135f,
        .center_delta_rad = -1.4397221f,
        .min_leg_length_m = 0.16008f - 0.02f,
        .max_leg_length_m = 0.36486f + 0.02f,
    },
    // 零点采用驱动反馈坐标，左髋反馈反向，右髋反馈同向。
    .leg_init_config = {
        [LEFT] = {
            .joint_motor_config = {
                [FRONT] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x01u, .rx_id = 0x11u},
                    .controller_setting_init_config = {
                        .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                        .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                    },
                },
                [REAR] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x02u, .rx_id = 0x12u},
                    .controller_setting_init_config = {
                        .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                        .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                    },
                },
            },
            .joint_zero_rad = {[FRONT] = 1.818558794f, [REAR] = -0.859433112f},
        },
        [RIGHT] = {
            .joint_motor_config = {
                [FRONT] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x03u, .rx_id = 0x13u},
                },
                [REAR] = {
                    .motor_type = J8009P,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x04u, .rx_id = 0x14u},
                },
            },
            .joint_zero_rad = {[FRONT] = 0.957186800f, [REAR] = 2.202671114f},
        },
    },
};
#undef WHEEL_MOTOR_CONFIG
