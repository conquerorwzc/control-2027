#pragma once

#include "robot.h"
#include "bench_friction.h"

enum { GIMBAL_BOARD = 1 };
static const uint8_t kVisionRobotId = 0u;

static CANComm_Init_Config_s chassis_comm_config = {
    .can_config = {
        .can_handle = &hcan1,
        .tx_id = ARMORED_LAUNCHER_TO_CHASSIS_ID,
        .rx_id = ARMORED_CHASSIS_TO_LAUNCHER_ID,
    },
    .send_data_len = sizeof(ArmoredLauncherToChassis_s),
    .recv_data_len = sizeof(ArmoredChassisToLauncher_s),
    .daemon_count = 5,  // 100 Hz 守护任务，约 50 ms
};

static Gimbal_Init_Config_s gimbal_init_config = {
    .yaw_motor_config =
        {
            .controller_param_init_config =
                {
                    .angle_PID =
                        {
                            .Kp = 13.0f,
                            .Ki = 4.0f,
                            .Kd = 0.0f,
                            .DeadBand = 0.0f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 7.0f,
                            .MaxOut = 8.0f,
                        },
                    .speed_PID =
                        {
                            .Kp = -850.0f,  // IMU 版参数: 陀螺 Gyro[2] 与电机正方向相反, 所以是负增益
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
                    .can_handle = &hcan2,
                    .tx_id = 5,
                },
            .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            // H7 下行没有角速度，chassis_rotate_wz 维持零值。
            .controller_setting_init_config.feedforward_flag = SPEED_FEEDFORWARD,
        },
    .pitch_motor_config =
        {
            // gimbal_dm 以力矩模式驱动 J4310。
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
                            .Kp = 0.13f,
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
                    .can_handle = &hcan2,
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
        .GyroOffset = {-0.000108443972f, -0.000997724244f, 0.00128278893f},
        .Yaw = 180.0f,
        .Pitch = 180.0f,
        .Roll = 0.0f,
    },
    .pitch_feedforward_scale = 0.0f,
};

static void ConfigureFrictionMotors(Shoot_Init_Config_s *config) {
    for (uint16_t i = 0; i < FRICTION_NUM; ++i) {
        config->friction_motor_config[i] = (Motor_Init_Config_s){
            .motor_type = M3508,
            .can_init_config = {.can_handle = &hcan2, .tx_id = i + 1u},
            .controller_param_init_config.speed_PID = {
                .Kp = 2.5f, .Kd = 0.03f, .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000.0f, .MaxOut = kC620CurrentLimit,
            },
            .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = SPEED_LOOP,
                .close_loop_type = SPEED_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            },
        };
    }
}

static Shoot_Init_Config_s shoot_init_config = {
    .shoot_param = {
        .one_bullet_delta_angle = 60.0f,
        .reduction_ratio_loader = 100.0f,
        .num_per_circle = 6,
        .loader_direction = 1,
        .friction_num = FRICTION_NUM,
        .friction_speed = 31100.0f,  // 基准转速 (°/s)，各轮另乘比例系数
        .friction_speed_min = 20000.0f,
        .friction_speed_max = 40000.0f,
        .friction_coefficients = {1.2f, -1.0f, 0.8f},
        .deadtime_burstfire = 500,
        .deadtime_onebullet = 700,
        .target_speed = 11.6f,
        .bullet_speed_deadband = 0.3f,
        .bullet_speed_adjustment = 300.0f,
        .one_barrel_heat_value = 100,
        .shooter_barrel_cooling_value = 100,
        .shooter_barrel_heat_limit = 300,
    },
    // M3508 拨盘与三只摩擦轮共用 CAN2 的 0x200 指令帧，拨盘占第 4 路。
    .loader_motor_config = {
        .motor_type = M3508,
        .can_init_config = {.can_handle = &hcan2, .tx_id = 4},
        .controller_param_init_config = {
            .angle_PID = {.Kp = 35.0f, .Kd = 0.008f, .MaxOut = 40000.0f},
            .speed_PID = {
                .Kp = 2.2f, .Improve = PID_Integral_Limit | PID_ErrorHandle,
                .IntegralLimit = 7000.0f, .MaxOut = 15000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
    },
};
