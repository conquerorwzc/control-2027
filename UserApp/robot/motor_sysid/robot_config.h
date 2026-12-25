#pragma once

#include <math.h>

#include "length_control.h"
#include "robot.h"
#include "usart.h"

#define SYSID_RC_PORT (&huart5)
// 每条总线同时收发两髋和一轮，全初始化时将髋指令周期对齐到 500 Hz。
#define SYSID_HIP_TX_PERIOD_MS (SYSID_INIT_ALL ? 2u : 0u)

#ifndef SYSID_REAL_HARDWARE
#define SYSID_REAL_HARDWARE 1
#endif
#ifndef SYSID_EXPERIMENT
#define SYSID_EXPERIMENT SYSID_HIP_BATCH // 左腿无簧、保留轮组。SYSID_HIP 可单独试扫。
#endif
#ifndef SYSID_MULTIPOSE
#define SYSID_MULTIPOSE 1 // 0 restores the original single-workpoint batch with the static grid.
#endif
#ifndef SYSID_REPEAT_MISSING_1818
#define SYSID_REPEAT_MISSING_1818 0 // Set to 1 only to repeat the missing left-leg segments.
#endif
#ifndef SYSID_RESUME_RIGHT_PART3
#define SYSID_RESUME_RIGHT_PART3 2 // 0: full, 1: remaining 41 trials, 2: five incomplete workpoint-4 triangles.
#endif
#ifndef SYSID_BATCH_PART
#define SYSID_BATCH_PART 0 // 0 为连续无簧辨识。1..3 为旧配对采集。
#endif
#ifndef SYSID_LEFT_BASELINE_FIRST
#define SYSID_LEFT_BASELINE_FIRST 1 // Start the left-leg batch with the grid recorded in 1739.csv.
#endif
#ifndef SYSID_RIGHT_BASELINE_FIRST
#define SYSID_RIGHT_BASELINE_FIRST 1 // Start right-leg multipose capture with its spring-off baseline batch.
#endif
#ifndef SYSID_REPEAT_RIGHT_1939
#define SYSID_REPEAT_RIGHT_1939 1 // Repeat the spring-off right-leg grid at its recorded body-frame angle.
#endif
#define HIP_LEFT_1739_SWING_DEG 14.23391f
#define HIP_RIGHT_1939_SWING_DEG 27.54124f
#ifndef SYSID_HIP_PATTERN
#define SYSID_HIP_PATTERN (SYSID_EXPERIMENT == SYSID_HIP ? SYSID_HIP_BOTH_ANTI_PHASE : SYSID_HIP_FRONT)
#endif
#ifndef SYSID_TEST_SIDES
#define SYSID_TEST_SIDES ((SYSID_EXPERIMENT == SYSID_WHEEL_SWEEP || SYSID_EXPERIMENT == SYSID_WHEEL_IDENT) ? 3u : \
                          ((SYSID_EXPERIMENT == SYSID_HIP || SYSID_EXPERIMENT == SYSID_HIP_BATCH) ? 1u : 2u))
#endif
#ifndef SYSID_TRIAL_DIRECTION
#define SYSID_TRIAL_DIRECTION 1
#endif

#define SYSID_JOINT_MASK                                                                                               \
    (SYSID_IS_HIP(SYSID_EXPERIMENT) ? (((SYSID_TEST_SIDES & 1u) ? 0x3u : 0u) | ((SYSID_TEST_SIDES & 2u) ? 0xCu : 0u))  \
                                    : 0u)
#define SYSID_WHEEL_MASK (SYSID_IS_HIP(SYSID_EXPERIMENT) ? 0u : SYSID_TEST_SIDES)

#define SYSID_LEFT_NO_SPRING (SYSID_TEST_SIDES == 1u && (SYSID_EXPERIMENT == SYSID_HIP || \
                              (SYSID_EXPERIMENT == SYSID_HIP_BATCH && SYSID_BATCH_PART == 0)))
// 新长止挡 335.72 mm，辨识时给跟踪误差、回传延迟和制动留余量。
#define HIP_SHORT_POSE_M (SYSID_LEFT_NO_SPRING ? 0.210f : 0.200f)
#define HIP_LONG_POSE_M (SYSID_LEFT_NO_SPRING ? 0.290f : 0.300f)
#define HIP_LEFT_LIMIT_NM (SYSID_LEFT_NO_SPRING ? 10.0f : 40.0f)
#define HIP_BATCH_ANTI_RAD (SYSID_LEFT_NO_SPRING ? 0.060f : 0.040f)
#define HIP_BATCH_SINGLE_RAD (SYSID_LEFT_NO_SPRING ? 0.060f : 0.050f)
#ifndef HIP_SWEEP_AMPLITUDE_RAD
#define HIP_SWEEP_AMPLITUDE_RAD (SYSID_HIP_PATTERN == SYSID_HIP_BOTH_ANTI_PHASE ? 0.04f : 0.05f)
#endif
#define HIP_SWEEP_BOOST_START_HZ 3.0f
#define HIP_SWEEP_HIGH_GAIN (SYSID_HIP_PATTERN == SYSID_HIP_BOTH_ANTI_PHASE ? 1.25f : 2.0f)
#define HIP_SWEEP_STOP_MARGIN_M (SYSID_LEFT_NO_SPRING ? 0.010f : 0.005f)
// 无簧单腿启动：先用有限差动力矩脱离长止挡，进入正常行程后才允许位置控制。
#define HIP_RETRACT_CLEARANCE_M (SYSID_LEFT_NO_SPRING ? 0.016f : 0.008f)
#define HIP_RETRACT_TOLERANCE_M 0.001f  // 长端标定及测量容差，不作为位置目标
#define HIP_RETRACT_BACKSLIDE_M 0.0005f
#define HIP_RETRACT_RAMP_NM_S 2.0f
#define HIP_RETRACT_MAX_NM (SYSID_LEFT_NO_SPRING ? 4.5f : 3.0f)
// 含轮组 CAD 长端的差动重力约 1.1～1.3 N·m/轴，速度卸载只作用在额外内收量上。
#define HIP_GRAVITY_BIAS_NM (SYSID_LEFT_NO_SPRING ? 1.2f : 0.0f)
#define HIP_RETRACT_UNLOAD_RAD_S 0.2f // 两髋相对收腿速度达到此值时卸力
#define HIP_RETRACT_MAX_RAD_S 0.5f    // 任一髋超速撤输出
#define HIP_RETRACT_TIMEOUT_US (SYSID_LEFT_NO_SPRING ? 6000000u : 3000000u)
#define HIP_SWEEP_HOLD_S 1.0f
#define HIP_SWEEP_WORK_LENGTH_M (SYSID_LEFT_NO_SPRING ? 0.270f : 0.300f)
#define HIP_SWEEP_POSITIONING_S 3.0f
#define HIP_SWEEP_POSITION_TIMEOUT_US 20000000u
#define HIP_SWEEP_BIAS_GAIN 16.0f // N m / (rad s)，就位和带簧网格配平
#define HIP_POSITION_KP_NM_PER_RAD (SYSID_LEFT_NO_SPRING ? 35.0f : 40.0f)
#define HIP_POSITION_KD_NM_PER_RAD_S (SYSID_LEFT_NO_SPRING ? 1.0f : 2.0f)
#define HIP_STEP_RAD 0.1f
#define SWEEP_START_HZ 0.5f
#define SWEEP_END_HZ 5.0f
#define SWEEP_DURATION_S ((SYSID_EXPERIMENT == SYSID_HIP || SYSID_EXPERIMENT == SYSID_HIP_BATCH) ? 24.0f : 20.0f)
#define SWEEP_EDGE_S 1.0f
#define STEP_BASELINE_S 1.0f
#define STEP_HOLD_S 3.0f
#define STEP_RECOVERY_S 1.0f
#define WHEEL_STEADY_S 5.0f
#define WHEEL_COAST_S 5.0f
#define HIP_HOLD_AVERAGE_S 0.25f
#define MOTION_CONFIRMATION_S 0.1f
#define TRIANGLE_CYCLES 3u

// 台架激励参数。
#define HIP_TRIANGLE_RAD 0.10f
#define HIP_RAMP_NM_S 0.10f
#define HIP_BATCH_RAMP_NM_S 0.5f
#define HIP_MOTION_RAD_S 0.08f // 初测阈值，约 3.6 个反馈速度量化步。
#define HIP_GRID_SHORT_M (SYSID_LEFT_NO_SPRING ? 0.200f : 0.190f)
#define HIP_GRID_LONG_M (SYSID_LEFT_NO_SPRING ? 0.300f : 0.310f)
#define HIP_GRID_SWING_RAD 0.18f
#define WHEEL_SWEEP_RAD_S 10.0f       // 轮端速度参考峰值，对应策略速度动作 ±1。
#define WHEEL_SPEED_KP_A_PER_RAD_S (SYSID_EXPERIMENT == SYSID_WHEEL_IDENT ? 0.80f : 0.50f)
#define WHEEL_MAX_SPEED_RAD_S (SYSID_EXPERIMENT == SYSID_WHEEL_IDENT ? INFINITY : 20.0f) // 试验 15 以实测确定最高轮速。
#define WHEEL_MAX_REFERENCE_RAD_S (SYSID_EXPERIMENT == SYSID_WHEEL_IDENT ? 83.0f : WHEEL_MAX_SPEED_RAD_S)
#define WHEEL_MAX_CURRENT_A CHASSIS_C620_MAX_CURRENT_A // 每轮使用 C620 CAN 转矩电流的完整量程。
#define WHEEL_REDUCTION (268.0f / 17.0f)
#define WHEEL_RAMP_A_S (SYSID_REAL_HARDWARE ? 0.0f : 0.2f)
#define WHEEL_RAMP_MAX_A (SYSID_REAL_HARDWARE ? 0.0f : 1.0f)
#define WHEEL_MOTION_RAD_S 0.0f // TODO(待确认): 轮起转速度阈值。

static const float kWheelStepRadS[] = {10.0f, 30.0f, 60.0f};
static const float kTriangleSpeedRadS[] = {0.2f, 0.5f, 1.0f};
static const float kRemoteDialFullScale = 660.0f;

// 两侧共用名义行程：短端仍为 160.08 mm，长端由新限位杆角 -29.43° / +65.52° 解算。
static LegLengthConfig length_pid_config = {
    .minimum_m = 0.16008f,
    .maximum_m = 0.33572f,
    .damping = 5.0f,
    .torque_limit_nm = DM_T_MAX_J8009P, // 最终限幅使用各髋电机的 max_torque_nm。
    .pid = {.Kp = 800.0f,
            .Ki = 0.0f,
            .Kd = 0.0f,
            .MaxOut = 40.0f,
            .DeadBand = 0.0f,
            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 0.0f},
};

// 髋电机反馈以输出轴为基准。位置 PD 和轮速比例环在底盘计算，驱动收纯力矩/电流指令。
static Chassis_Init_Config_s chassis_init_config = {
    .init_all = SYSID_INIT_ALL,
    .joint_mask = SYSID_JOINT_MASK,
    .wheel_mask = SYSID_WHEEL_MASK,
    .feedback_timeout_ms = SYSID_LEFT_NO_SPRING ? 10u : 20u,
    // 2026-12-25：SolidWorks 前杆 OK -29.43°、后杆 OA +65.52°；q = (total_angle - zero_rad) * direction。
    // 四个 total_angle 分别采自左右腿各自的最长限位；两侧结构名义相同，编码器零偏独立。
    .hip[CHASSIS_LEFT_FRONT] =
        {
            .motor_config =
                {
                    .motor_type = J8009P,
                    .tx_period_ms = SYSID_HIP_TX_PERIOD_MS,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x03u, .rx_id = 0x13u},
                },
            .zero_rad = -1.822302319f, // 原始 total_angle = -1.308651920 rad。
            .direction = -1.0f,
            .center_rad = -0.513650399f,
            .kp_nm_per_rad = HIP_POSITION_KP_NM_PER_RAD,
            .kd_nm_per_rad_s = HIP_POSITION_KD_NM_PER_RAD_S,
            .max_torque_nm = HIP_LEFT_LIMIT_NM,
        },
    .hip[CHASSIS_LEFT_REAR] =
        {
            .motor_config =
                {
                    .motor_type = J8009P,
                    .tx_period_ms = SYSID_HIP_TX_PERIOD_MS,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 0x04u, .rx_id = 0x14u},
                },
            .zero_rad = 0.872120201f, // 原始 total_angle = -0.271419525 rad。
            .direction = -1.0f,
            .center_rad = 1.143539726f,
            .kp_nm_per_rad = HIP_POSITION_KP_NM_PER_RAD,
            .kd_nm_per_rad_s = HIP_POSITION_KD_NM_PER_RAD_S,
            .max_torque_nm = HIP_LEFT_LIMIT_NM,
        },
    .hip[CHASSIS_RIGHT_FRONT] =
        {
            .motor_config =
                {
                    .motor_type = J8009P,
                    .tx_period_ms = SYSID_HIP_TX_PERIOD_MS,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x03u, .rx_id = 0x13u},
                },
            .zero_rad = -1.809344791f, // 原始 total_angle = -2.322995190 rad。
            .direction = 1.0f, // 实测向车头转动时，编码器角度增大。
            .center_rad = -0.513650399f,
            .kp_nm_per_rad = HIP_POSITION_KP_NM_PER_RAD,
            .kd_nm_per_rad_s = HIP_POSITION_KD_NM_PER_RAD_S,
            .max_torque_nm = 40.0f,
        },
    .hip[CHASSIS_RIGHT_REAR] =
        {
            .motor_config =
                {
                    .motor_type = J8009P,
                    .tx_period_ms = SYSID_HIP_TX_PERIOD_MS,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 0x04u, .rx_id = 0x14u},
                },
            .zero_rad = -0.926671325f, // 原始 total_angle = 0.216868401 rad。
            .direction = 1.0f, // 实测向车头转动时，编码器角度增大。
            .center_rad = 1.143539726f,
            .kp_nm_per_rad = HIP_POSITION_KP_NM_PER_RAD,
            .kd_nm_per_rad_s = HIP_POSITION_KD_NM_PER_RAD_S,
            .max_torque_nm = 40.0f,
        },
    .wheel[CHASSIS_LEFT] =
        {
            .motor_config =
                {
                    .motor_type = M3508,
                    .can_init_config = {.can_handle = &hcan1, .tx_id = 1u},
                },
            .direction = -1.0f, // 车体前进为正；前进时左轮 C620 原始转速为负。
            .reduction = WHEEL_REDUCTION,
            .kp_a_per_rad_s = WHEEL_SPEED_KP_A_PER_RAD_S,
            .max_speed_rad_s = WHEEL_MAX_SPEED_RAD_S,
            .max_reference_rad_s = WHEEL_MAX_REFERENCE_RAD_S,
            .max_current_a = WHEEL_MAX_CURRENT_A,
        },
    .wheel[CHASSIS_RIGHT] =
        {
            .motor_config =
                {
                    .motor_type = M3508,
                    .can_init_config = {.can_handle = &hcan2, .tx_id = 2u},
                },
            .direction = 1.0f, // 车体前进时右轮 C620 原始转速为正。
            .reduction = WHEEL_REDUCTION,
            .kp_a_per_rad_s = WHEEL_SPEED_KP_A_PER_RAD_S,
            .max_speed_rad_s = WHEEL_MAX_SPEED_RAD_S,
            .max_reference_rad_s = WHEEL_MAX_REFERENCE_RAD_S,
            .max_current_a = WHEEL_MAX_CURRENT_A,
        },
    .geometry =
        {
            .first_m = 0.210f,
            .second_m = 0.248f,
            .virtual_second_m = 0.135f, // OK、KW、CD。
            .singular_epsilon_m = 1.0e-6f,
        },
};
