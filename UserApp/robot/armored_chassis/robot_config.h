/**
 * @file robot_config.h
 * @brief 重装底盘的电机型号、CAN 配置、反馈方向、PID 参数与机构控制参数。
 */

#pragma once

#include "dji_motor.h"
#include "dmmotor.h"

// 四个麦轮在 CAN1 上使用 M3508。速度环的目标和反馈为转子角速度，输出为 C620 电流指令。
// 左侧两个麦轮的输出与反馈都反向，使正速度目标统一对应车体前进。
/// 左前麦轮配置。
static Motor_Init_Config_s wheel_lf_config = {
    .motor_type = M3508,
    .can_init_config = {.can_handle = &hfdcan1, .tx_id = 1},
    .controller_setting_init_config =
        {
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .speed_feedback_source = MOTOR_FEED,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 1.5f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .MaxOut = 16384.0f,
        },
};

/// 右前麦轮配置。
static Motor_Init_Config_s wheel_rf_config = {
    .motor_type = M3508,
    .can_init_config = {.can_handle = &hfdcan1, .tx_id = 2},
    .controller_setting_init_config =
        {
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .speed_feedback_source = MOTOR_FEED,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 1.5f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .MaxOut = 16384.0f,
        },
};

/// 满杆时引导轮转子角度目标的变化率，单位 °/s。按输出轴空载 500 rpm 和 36:1 减速比换算。
static const float kGuideTargetRateDegS = 108000.0f;

/// 左后麦轮配置。
static Motor_Init_Config_s wheel_lr_config = {
    .motor_type = M3508,
    .can_init_config = {.can_handle = &hfdcan1, .tx_id = 3},
    .controller_setting_init_config =
        {
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .speed_feedback_source = MOTOR_FEED,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 1.4f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .MaxOut = 16384.0f,
        },
};

/// 右后麦轮配置。
static Motor_Init_Config_s wheel_rr_config = {
    .motor_type = M3508,
    .can_init_config = {.can_handle = &hfdcan1, .tx_id = 4},
    .controller_setting_init_config =
        {
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .speed_feedback_source = MOTOR_FEED,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 1.5f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .MaxOut = 16384.0f,
        },
};

// 左右引导机构在 CAN2 上使用 M2006。位置外环输出速度目标，速度内环输出 C610 电流指令。
/// 左引导电机配置，C610 电调 ID 为 1。
static Motor_Init_Config_s guide_left_config = {
    .motor_type = M2006,
    .can_init_config = {.can_handle = &hfdcan2, .tx_id = 1},
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
        },
    .controller_param_init_config.angle_PID =
        {
            .Kp = 15.0f,
            .Ki = 1.0f,
            .MaxOut = 108000.0f, // 位置环输出的是转子角速度，单位 °/s
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 1.0f,
            .MaxOut = 10000.0f, // C610 电流指令的幅值上限
        },
};

/// 右引导电机配置，C610 电调 ID 为 2，输出和反馈同时反向以统一角度方向。
static Motor_Init_Config_s guide_right_config = {
    .motor_type = M2006,
    .can_init_config = {.can_handle = &hfdcan2, .tx_id = 2},
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    .controller_param_init_config.angle_PID =
        {
            .Kp = 15.0f,
            .Ki = 1.0f,
            .MaxOut = 108000.0f, // 位置环输出的是转子角速度，单位 °/s
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 1.0f,
            .MaxOut = 10000.0f, // C610 电流指令的幅值上限
        },
};

// CAN2 上的四路抬升统一使用 J4340 驱动配置。tx_id 为电机 ID，rx_id 为反馈帧的 Master ID。
// 位置外环输出角速度目标，单位 rad/s。速度内环输出力矩指令，单位 N·m。
// 右前和左后的输出与反馈同时反向，使四轴的正方向统一为齿条向上收回。
/// 左前抬升电机配置，对应 30 齿小齿轮。
static Motor_Init_Config_s lift_lf_config = {
    .motor_type = J4340,
    .can_init_config =
        {
            .can_handle = &hfdcan2,
            .tx_id = 0x03,
            .rx_id = 0x13,
        },
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
        },
    .controller_param_init_config.angle_PID =
        {
            .Kp = 15.0f,
            .MaxOut = 5.864306f,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 5.0f,
            .MaxOut = 28.0f,
        },
};

/// 右前抬升电机配置，对应 30 齿小齿轮。
static Motor_Init_Config_s lift_rf_config = {
    .motor_type = J4340,
    .can_init_config =
        {
            .can_handle = &hfdcan2,
            .tx_id = 0x04,
            .rx_id = 0x14,

        },
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    .controller_param_init_config.angle_PID =
        {
            .Kp = 15.0f,
            .MaxOut = 5.864306f,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 5.0f,
            .MaxOut = 28.0f,
        },
};

/// 左后抬升电机配置，对应 50 齿大齿轮。
static Motor_Init_Config_s lift_lr_config = {
    .motor_type = J4340,
    .can_init_config =
        {
            .can_handle = &hfdcan2,
            .tx_id = 0x05,
            .rx_id = 0x15,
        },
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    .controller_param_init_config.angle_PID =
        {
            .Kp = 17.0f,
            .MaxOut = 5.864306f,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 3.0f,
            .MaxOut = 28.0f,
        },
};

/// 右后抬升电机配置，对应 50 齿大齿轮。
static Motor_Init_Config_s lift_rr_config = {
    .motor_type = J4340,
    .can_init_config =
        {
            .can_handle = &hfdcan2,
            .tx_id = 0x06,
            .rx_id = 0x16,
        },
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
        },
    .controller_param_init_config.angle_PID =
        {
            .Kp = 19.0f,
            .MaxOut = 5.864306f,
        },
    .controller_param_init_config.speed_PID =
        {
            .Kp = 3.0f,
            .MaxOut = 28.0f,
        },
};

// 正常升降以上挡块为 0 mm，齿条向下伸出时位置为负。前后组各自限制位置参考。
// 共用轨迹按后侧下限规划，后侧下限应小于或等于前侧下限，才能覆盖两组行程。
/// 前侧两根齿条的伸出目标下限，单位 mm。
static const float kLiftFrontMinTargetMm = -260.0f;
/// 后侧两根齿条的伸出目标下限，同时是共用轨迹的伸出端点，单位 mm。
static const float kLiftRearMinTargetMm = -280.0f;

// 回零力矩数组按左前、右前、左后、右后排列，单位 N·m。
// 每轴须满足 0 < 触顶阈值 < 回零力矩上限 ≤ 正常速度环输出上限。
/// 搜索上挡块时用于限制速度环输出的力矩上限。
static const float kLiftHomeTorqueLimitNm[4] = {2.0f, 2.0f, 2.0f, 2.0f};

/// 齿条接近静止时，用于判定该轴触顶的正向反馈力矩阈值。
static const float kLiftHomeContactTorqueNm[4] = {0.50f, 0.50f, 0.80f, 0.80f};

// 四台牵引电机均连接 CAN3，使用转子角度位置外环和转子角速度内环。
// 位置环输出转子角速度目标（°/s），速度环输出对应 DJI 电调的电流指令。
// 左侧两台的电流输出和反馈成对取反，使同组电机使用统一的机构运动方向。
/// 左侧牵引 M2006，电调 ID 为 1。
static Motor_Init_Config_s side_left_2006_config = {
    .motor_type = M2006,
    .can_init_config = {.can_handle = &hfdcan3, .tx_id = 1},
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    .controller_param_init_config.angle_PID = {.Kp = 10.0f, .Ki = 1.0f, .MaxOut = 108000.0f},
    .controller_param_init_config.speed_PID = {.Kp = 2.0f, .MaxOut = 10000.0f},
};

/// 右侧牵引 M2006，电调 ID 为 2。
static Motor_Init_Config_s side_right_2006_config = {
    .motor_type = M2006,
    .can_init_config = {.can_handle = &hfdcan3, .tx_id = 2},
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
        },
    .controller_param_init_config.angle_PID = {.Kp = 10.0f, .Ki = 1.0f, .MaxOut = 108000.0f},
    .controller_param_init_config.speed_PID = {.Kp = 2.0f, .MaxOut = 10000.0f},
};

/// 左侧牵引 M3508，电调 ID 为 3。正常控制以机械后挡块为 0°。
static Motor_Init_Config_s side_left_3508_config = {
    .motor_type = M3508,
    .can_init_config = {.can_handle = &hfdcan3, .tx_id = 3},
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .speed_feedback_source = MOTOR_FEED,
            .angle_feedback_source = MOTOR_FEED,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    .controller_param_init_config =
        {
            .speed_PID =
                {
                    .Kp = 2.0f,
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .MaxOut = 16384.0f,
                },
            .angle_PID =
                {
                    .Kp = 10.0f,
                    .Ki = 2.0f,
                    .MaxOut = 55536.0f,
                },
        },
};

/// 右侧牵引 M3508，电调 ID 为 4。正常控制以机械后挡块为 0°。
static Motor_Init_Config_s side_right_3508_config = {
    .motor_type = M3508,
    .can_init_config = {.can_handle = &hfdcan3, .tx_id = 4},
    .controller_setting_init_config =
        {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .speed_feedback_source = MOTOR_FEED,
            .angle_feedback_source = MOTOR_FEED,
        },
    .controller_param_init_config =
        {
            .speed_PID =
                {
                    .Kp = 2.0f,
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .MaxOut = 16384.0f,
                },
            .angle_PID =
                {
                    .Kp = 10.0f,
                    .Ki = 2.0f,
                    .MaxOut = 55536.0f,
                },
        },
};
