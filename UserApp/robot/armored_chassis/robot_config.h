#pragma once

#include "armored_board_protocol.h"
#include "can_comm.h"
#include "chassis.h"
#include "ins_task.h"

#define CHASSIS_BOARD

// MC02 主控芯片面朝上，供电口朝车右。安装修正后 X 朝右、Y 朝前、Z 朝上。
static IMU_Init_Config_s imu_config = {
    .flag = 1,
    .offset_flag = 1, // 使用下方离线零偏，启动时不再自动标定。
    .scale = {1.0f, 1.0f, 1.0f},
    .Yaw = 90.0f,
    .GyroOffset = {-0.000351111143f,-0.00120118866f,0.00256194524f}
};

// 两条链路与麦轮共用 CAN1。daemon 每 10 ms 计数一次，反馈超时取约 100 ms。
static CANComm_Init_Config_s launcher_comm_config = {
    .can_config = {.can_handle = &hfdcan1,
                   .tx_id = ARMORED_CHASSIS_TO_LAUNCHER_ID,
                   .rx_id = ARMORED_LAUNCHER_TO_CHASSIS_ID},
    .send_data_len = sizeof(ArmoredChassisToLauncher_s),
    .recv_data_len = sizeof(ArmoredLauncherToChassis_s),
    .daemon_count = 10,
};

static CANComm_Init_Config_s arm_comm_config = {
    .can_config = {.can_handle = &hfdcan1,
                   .tx_id = ARMORED_CHASSIS_TO_ARM_ID,
                   .rx_id = ARMORED_ARM_TO_CHASSIS_ID},
    .send_data_len = sizeof(ArmoredChassisToArm_s),
    .recv_data_len = sizeof(ArmoredArmToChassis_s),
    .daemon_count = 10,
};

// 运行参数按机构分组。抬升以 mm 表示齿条位移，引导和牵引以转子多圈角 ° 表示位置。
static const Chassis_Param_s kChassisParam = {
    .wheel_speed_deg_s = 55536.0f,
    .turn_scale = 0.50f,
    .turn_filter = 0.10f,
    .guide_rate_deg_s = 108000.0f, // M2006 转子角速度（36:1，输出轴 500 rpm）
    .lift =
        {
            .radius_mm = {30.0f, 30.0f, 50.0f, 50.0f}, // 模数 2，前 30 齿、后 50 齿
            .front_min_mm = -270.0f,
            .rear_min_mm = -280.0f,
            .speed_mm_s = 110.0f,
            .sync_gain = 2.0f,
            .max_sync_mm_s = 1.0f,
            // 每轴触顶阈值必须小于回零力矩上限；回零上限不得超过该轴速度环的正常 MaxOut。
            .home_limit_nm = {2.0f, 2.0f, 2.0f, 2.0f},
            .contact_nm = {0.50f, 0.50f, 0.80f, 0.80f},
            .contact_speed_mm_s = 0.5f,
            .contact_time_s = 0.10f,
            .search_limit_mm = 310.0f,
        },
    .side =
        {
            // 勾取阶段每秒增加 2700° 转子目标角。两侧独立计时，先堵转的一侧先失能。
            // 转速绝对值低于 60 °/s 且电流绝对值达到 500 计数，连续满足 40 ms 即锁定该轴。
            .rate_2006_deg_s = 2700.0f,
            .hook_stall_speed_deg_s = 60.0f,
            .hook_stall_current = 500.0f,
            .hook_stall_time_s = 0.04f,
            // 当前只采信右勾取 C610 的故障码。左勾取仅使用上面的速度、电流和时间判据。
            .hook_has_error_code = {[RIGHT_2006] = true},

            // 左右前端读数约 10695°、10664°，共用上限按较短行程预留约一圈转子余量。
            .max_3508_deg = 10300.0f,
            // 手动接头完成时，左右相对后挡块的实测角约为 437°、391°，两侧统一回收到 390°。
            .retract_3508_deg = 390.0f,
            // 伸出和回收共用目标角变化速率（转子 °/s），向后找零单独使用 home_rate_deg_s。
            .rate_3508_deg_s = 4500.0f,
            // 两侧目标均走到终点后，实测角需同时进入各自终点 ±50° 并保持 50 ms。
            // 容差和确认时间是初始调试值，伸出、回收共用，需结合带载跟踪误差验证。
            .arrive_error_deg = 50.0f,
            .arrive_time_s = 0.05f,

            // 牵引向后搜索时单独限流。20 s 限制整次搜索，80 ms 用于确认连续触挡。
            .home_rate_deg_s = 900.0f,
            .home_output_limit = 1500.0f,
            .home_timeout_s = 20.0f,
            .contact_speed_deg_s = 60.0f,
            .contact_current = 300.0f,
            .contact_time_s = 0.08f,
        },
};

// 驱动在注册时回填 CAN 回调和实例指针，各轴保留独立的可写配置。
static Chassis_Init_Config_s
    chassis_config =
        {
            .param = &kChassisParam,
            .lift_tx_period_ms = 4,

            // CAN1 四个麦轮；左侧输出与反馈反向，速度目标为转子 °/s。
            .wheel[CORNER_LF] =
                {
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
                    .controller_param_init_config.speed_PID = {.Kp = 1.5f, .MaxOut = 16384.0f},
                },
            .wheel[CORNER_RF] =
                {
                    .motor_type = M3508,
                    .can_init_config = {.can_handle = &hfdcan1, .tx_id = 2},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = SPEED_LOOP,
                            .close_loop_type = SPEED_LOOP,
                            .speed_feedback_source = MOTOR_FEED,
                        },
                    .controller_param_init_config.speed_PID = {.Kp = 1.5f, .MaxOut = 16384.0f},
                },
            .wheel[CORNER_LR] =
                {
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
                    .controller_param_init_config.speed_PID = {.Kp = 1.4f, .MaxOut = 16384.0f},
                },
            .wheel[CORNER_RR] =
                {
                    .motor_type = M3508,
                    .can_init_config = {.can_handle = &hfdcan1, .tx_id = 4},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = SPEED_LOOP,
                            .close_loop_type = SPEED_LOOP,
                            .speed_feedback_source = MOTOR_FEED,
                        },
                    .controller_param_init_config.speed_PID = {.Kp = 1.5f, .MaxOut = 16384.0f},
                },

            // CAN2 两路引导，以各轴上电零位加同一转子角偏移。
            .guide[GUIDE_LEFT] =
                {
                    .motor_type = M2006,
                    .can_init_config = {.can_handle = &hfdcan2, .tx_id = 1},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                        },
                    .controller_param_init_config.angle_PID = {.Kp = 15.0f, .Ki = 1.0f, .MaxOut = 108000.0f},
                    .controller_param_init_config.speed_PID = {.Kp = 1.0f, .MaxOut = 10000.0f},
                },
            .guide[GUIDE_RIGHT] =
                {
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
                    .controller_param_init_config.angle_PID = {.Kp = 15.0f, .Ki = 1.0f, .MaxOut = 108000.0f},
                    .controller_param_init_config.speed_PID = {.Kp = 1.0f, .MaxOut = 10000.0f},
                },

            // CAN2 四路抬升；tx_id 为电机 ID，rx_id 为反馈 Master ID。速度环输出单位 N·m。
            .lift[CORNER_LF] =
                {
                    .motor_type = J4340,
                    .can_init_config = {.can_handle = &hfdcan2, .tx_id = 0x03, .rx_id = 0x13},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                        },
                    .controller_param_init_config.angle_PID = {.Kp = 15.0f, .MaxOut = 5.864306f},
                    .controller_param_init_config.speed_PID = {.Kp = 5.0f, .MaxOut = 28.0f},
                },
            .lift[CORNER_RF] =
                {
                    .motor_type = J4340,
                    .can_init_config = {.can_handle = &hfdcan2, .tx_id = 0x04, .rx_id = 0x14},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                        },
                    .controller_param_init_config.angle_PID = {.Kp = 15.0f, .MaxOut = 5.864306f},
                    .controller_param_init_config.speed_PID = {.Kp = 5.0f, .MaxOut = 28.0f},
                },
            .lift[CORNER_LR] =
                {
                    .motor_type = J4340,
                    .can_init_config = {.can_handle = &hfdcan2, .tx_id = 0x05, .rx_id = 0x15},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                        },
                    .controller_param_init_config.angle_PID = {.Kp = 17.0f, .MaxOut = 5.864306f},
                    .controller_param_init_config.speed_PID = {.Kp = 3.0f, .MaxOut = 28.0f},
                },
            .lift[CORNER_RR] =
                {
                    .motor_type = J4340,
                    .can_init_config = {.can_handle = &hfdcan2, .tx_id = 0x06, .rx_id = 0x16},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                        },
                    .controller_param_init_config.angle_PID = {.Kp = 19.0f, .MaxOut = 5.864306f},
                    .controller_param_init_config.speed_PID = {.Kp = 3.0f, .MaxOut = 28.0f},
                },

            // CAN3 四轴共用 0x200 指令帧，反馈 ID 依次为 0x201 至 0x204。
            // 勾取位置环输出转子角速度（°/s），速度环输出 C610 电流指令。左侧安装方向相反，输出与反馈同时反向。
            .side[LEFT_2006] =
                {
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
                    .controller_param_init_config.speed_PID = {.Kp = 0.5f, .MaxOut = 10000.0f},
                },
            .side[RIGHT_2006] =
                {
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
                    .controller_param_init_config.speed_PID = {.Kp = 0.5f, .MaxOut = 10000.0f},
                },
            // 两台牵引独立找后挡块。下方速度环 MaxOut 用于正常运行，搜索期间由 home_output_limit 限制。
            .side[LEFT_3508] =
                {
                    .motor_type = M3508,
                    .can_init_config = {.can_handle = &hfdcan3, .tx_id = 3},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
                        },
                    .controller_param_init_config.angle_PID = {.Kp = 10.0f, .Ki = 2.0f, .MaxOut = 55536.0f},
                    .controller_param_init_config.speed_PID = {.Kp = 2.0f, .MaxOut = 16384.0f},
                },
            .side[RIGHT_3508] =
                {
                    .motor_type = M3508,
                    .can_init_config = {.can_handle = &hfdcan3, .tx_id = 4},
                    .controller_setting_init_config =
                        {
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                        },
                    .controller_param_init_config.angle_PID = {.Kp = 10.0f, .Ki = 2.0f, .MaxOut = 55536.0f},
                    .controller_param_init_config.speed_PID = {.Kp = 2.0f, .MaxOut = 16384.0f},
                },
};
