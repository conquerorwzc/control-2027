#pragma once

#include "can_comm.h"
#include "gimbal.h"
#include "shoot.h"
#include "general_def.h"

// 云台板统一控制四轴云台、J4310 拨弹盘和三只 M2006 摩擦轮。
#define GIMBAL_BOARD

#if (defined(ONE_BOARD) + defined(CHASSIS_BOARD) + defined(GIMBAL_BOARD)) != 1
#error "Select exactly one board type."
#endif

// 双 Yaw 联动：大 Yaw 跟随小 Yaw 编码器值。
// ALIGN_DEG：大 Yaw 位于中位时的小 Yaw 编码器角，单位 deg，坐标系与 Delta_Yaw() 中
//   small_yaw_motor->measure.total_angle / DEGREE_2_RAD 一致。
#define ALIGN_DEG (-31.2664f)
// 回中方向标定值，只取 +1 / -1：δ 为正时大 Yaw 应朝 +1（同号）方向转。
#define YAW_FOLLOW_SIGN (+1.0f)
// 摇杆主动跟随量，单位 deg/次/摇杆计数；demo 原值 0.0008f，先置 0，follow 跑通后再试。
// #define YAW_FOLLOW_ROCKER_GAIN 0.0002f

/* 大 Yaw 摩擦前馈（CURRENT_FEEDFORWARD，N*m，速度 PID 之后叠加）：
 * 固定幅值，方向由跟随目标的运动方向给出（robot.c 按 δ 的符号 + 滞回计算）。
 * 不再用 tanh(v) / tanh(ref) 连续补偿：零速附近 Tc/eps 的斜率会给速度环叠加额外增益，
 * 实测会把噪声放大成低速抖动；固定方向、固定大小没有这个问题。
 * 日志粗估低速摩擦 0.45~0.68 N*m，速度环自身已提供一部分，先从 0.15 起。
 * 所有运行参数在 GimbalInstance 里是 volatile，Ozone 可在线改写做 A/B。 */
#define BIG_YAW_FRICTION_FF_ENABLE 0
#define BIG_YAW_FRICTION_NM 0.25f
#define BIG_YAW_FRICTION_SLEW_NM_S 2.0f
// 方向滞回：|δ| 超过 ON 才置方向，低于 OFF 才撤销，避免零附近来回切换。
#define BIG_YAW_FRICTION_DIR_ON_DEG 0.12f
#define BIG_YAW_FRICTION_DIR_OFF_DEG 0.04f

/* 小 Pitch 的 IMU 反馈限位：把小 Pitch 的反馈（IMU PitchTotalAngle）限制在 ±limit。
 * 与 gimbal.c 里的编码器窗口 small_pitch_limit 串联，两者取交集，谁先到谁生效：
 *   软限位 —— 目标夹到 ±limit_deg；
 *   硬故障 —— 实测 IMU 角超过 limit_deg + margin_deg 时零力矩锁存，回到 ±limit_deg 内自动恢复。
 * 置 SMALL_PITCH_IMU_LIMIT_ENABLE = 0 可整段关闭。
 * 注意：这是枪口的绝对俯仰（相对 IMU 零位），不是小 Pitch 的关节角。大 Pitch 竖直档
 *       会把枪口抬高，如果竖直档需要超过 limit_deg，把限位放宽或关闭本项。 */
#define SMALL_PITCH_IMU_LIMIT_ENABLE 1
#define SMALL_PITCH_IMU_LIMIT_DEG 45.0f
#define SMALL_PITCH_IMU_LIMIT_MARGIN_DEG 5.0f

// 双板通信：云台板发送 0x10，底盘板发送 0x11，走 CAN1。
#define BOARD_TX_ID 0x10
#define BOARD_RX_ID 0x11
// 发送周期（ms）。遥控源本身约 70Hz，100Hz 已足够；24B 载荷拼成 28B 帧、拆 4 个 CAN 帧。
#define BOARD_COMM_PERIOD_MS 10.0f

// DJI 驱动把反馈 rpm 转为 °/s，速度目标也必须乘以 6。
#define FRICTION_SPEED_MIN_RPM 0.0f
#define FRICTION_SPEED_MAX_RPM 16000.0f

// 初版 PI：误差单位 °/s，输出为 C610 电流指令，1000 对应约 1A。
// 三个轮子使用相同增益；8A 输出上限和 1.5A 积分上限均为初调值。
// 电流前馈按单发/连发选择，三轮共用，参数见 shoot_init_config；指令单位同上。
// 由驱动叠加在速度环输出之后（dji_motor.c，不占 PID 限幅），指针在 ShootInit 中绑定。
// 数值取 vofa 通道 7-9 的稳态 Iout；注意与 MaxOut 之和别超过 C610 的 ±10000。
// 电机停止时发送缓冲被驱动清零，前馈不会漏出；置 0 等价关闭。
#define FRICTION_MOTOR_CONFIG(id)                                      \
    {                                                                \
        .controller_param_init_config = {                            \
            .speed_PID = {                                           \
                .Kp = 1.7f,                                         \
                .Ki = 0.08f,                                         \
                .Kd = 0.0f,                                          \
                .MaxOut = 8000.0f,                                   \
                .IntegralLimit = 1500.0f,                            \
                .Improve = PID_Integral_Limit,                       \
            },                                                       \
        },                                                           \
        .controller_setting_init_config = {                          \
            .outer_loop_type = SPEED_LOOP,                           \
            .close_loop_type = SPEED_LOOP,                           \
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,            \
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,      \
            .angle_feedback_source = MOTOR_FEED,                     \
            .speed_feedback_source = MOTOR_FEED,                     \
            .feedforward_flag = CURRENT_FEEDFORWARD,                 \
        },                                                           \
        .motor_type = M2006,                                         \
        .can_init_config = {                                        \
            .can_handle = &hcan2,                                    \
            .tx_id = (id),                                          \
        },                                                           \
    }

// 保留当前遥控速度，单位为转子侧 °/s，不是 rpm。
#define FRICTION_SPEED_MID_APS 55000.0f         //55000
#define FRICTION_SPEED_UP_APS 15000.0f
#define LOADER_STEP_PERIOD_MID_MS 1000U
#define LOADER_STEP_PERIOD_UP_MS 50U // 20 Hz；改为 40U 即 25 Hz，无需增加遥控档位。
//遥控器方向
#define REMOTE_YAW_DIRECTION (-1.0f)
#define REMOTE_PITCH_DIRECTION (+1.0f)


static Shoot_Init_Config_s shoot_init_config = {
    .friction_motor_config = {
        FRICTION_MOTOR_CONFIG(5),
        FRICTION_MOTOR_CONFIG(8),
        FRICTION_MOTOR_CONFIG(7),
    },
    // 暂不区分轮序，同速同向；实际装配需要反转时修改对应系数的符号。
    .friction_coefficients = {1.0f, 1.0f, 1.0f},
    // 仅作为摩擦轮限幅，实际目标由遥控命令指定。
    .friction_speed_min = FRICTION_SPEED_MIN_RPM * 6.0f,
    .friction_speed_max = FRICTION_SPEED_MAX_RPM * 6.0f,
    .friction_single_current_ff = 350.0f, // 单发及仅开摩擦轮；置 0 关闭对应前馈。
    .friction_burst_current_ff = 1100.0f,  // 连发；先沿用原值，实机分别调参。
    .loader_step_angle = 30.0f * DEGREE_2_RAD,
    // 261201 标定只更新了连发相位曲线（见 LoaderFeedforward）：负载峰值位于 φ=+6.3°，
    // 仍以本接触角为相位零点，故两值保持；到位容差属单发位置环，需另采完整 30° 台阶重标。
    .loader_angle_tolerance = 0.03f, // 同时决定到位判定、力矩前馈门控与卡弹检测的“推进中”；放宽会让前馈提前退出、假到位并漂移齿相位。
    .loader_contact_angle = 7.7139f, // 连发折叠相位基准；若改锚点会同时旋转单发 13~24° 落座区曲线。
    .loader_burst_pid = {
        .Kp = 0.16f,
        .Ki = 0.3f,
        .Kd = 0.0f,
        // N*m，同时用作 PI 输出限幅和 PI + 阻力前馈的总输出限幅。
        .MaxOut = 7.0f,
        .DeadBand = 0.0f, // 禁用死区；PID 库已修复零误差时丢失积分输出的问题。
#ifdef SHOOT_LOADER_CALIB_RAW
        // 标定：前馈关闭后 PI 需独自承担平均负载（历史辨识约 2.9 N*m），
        // 2.0 限幅会使积分卡死、实际转速到不了 600°/s，只能用大误差的 P 项顶住。
        // 首轮数据 Iout 已顶到 4.0，说明峰值负载处仍可能被削，标定期间放宽到 6.0。
        .IntegralLimit = 6.0f,
#else
        .IntegralLimit = 2.0f, // N*m，较原方案 ±1 放宽；复用现有库，不增加抗饱和包装。
#endif
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
    },
    // 沿用 loader_test 已配置的 J4310 总线、ID、方向和串级 PID；角度单位 rad。
    .loader_motor_config = {
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 18.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .MaxOut = 6.0f, // 位置环分量限幅；推进段另有相位力矩前馈不经此限幅。
                .DeadBand = 0.0f,
            },
            .speed_PID = {
                .Kp = 0.6f,
                .Ki = 0.1f,
                .Kd = 0.0f,
                .MaxOut = 7.0f,
                .DeadBand = 0.0f,
                .IntegralLimit = 5.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
            },
        },
        .controller_setting_init_config = {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
        },
        .motor_type = J4310,
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 0x01,
            .rx_id = 0x00,
        },
        .tx_period_ms = 2,  // CAN1 负载高，拨弹盘降到 500 Hz
    },
};

// C610 ID 5/8/7：控制帧 0x1FF，反馈分别为 0x205/0x208/0x207（均在 CAN2）。
// 请勿与同一 CAN2 上使用这些反馈 ID 的设备重复注册。

/*
| 对象 | 角度反馈 | 速度反馈 | 速度环输出 |
| 大 Yaw：DM-J4310 | 电机累计角度，rad | 电机速度，rad/s | DM 力矩指令 |
| 大 Pitch：DM-J4310 | 电机累计角度，rad | 电机速度，rad/s | DM 力矩指令 |
| 小 Yaw：DM-J4310 | IMU 累计 Yaw，° | `Gyro[2]`，rad/s | DM 力矩指令，N*m |
| 小 Pitch：DM-J4310 | IMU Pitch，° | `Gyro[0]`，rad/s | DM 力矩指令 |
 *
 */
/*todo:现在四轴云台发射后低头可能诊断原因
1.后坐力太大导致加速度计超量程，导致imu的速度和角度一定程度回传不准
2.结构强度问题（这个等加工件出来会好很多）
todo：1.四轴云台在上了实际负载之后可以重新调参（速位双环都要调，用vofa接无线烧录器回传数据，让ai去分析数据调参，尽量贴近真实工况调参，不懂的来问dqc）
todo：考虑不用imu作为回传值，而是通过标定水平点，根据大小pitch的编码器组合值来判断枪口朝向作为小pitch位置环，速度也可以用电机速度（4310应该还算准），不保证一定有用但是可以试试
todo: 2.大小pitch可以做前馈，根据单发连发给不同的值（注意做一下限幅，现在驱动层好像没限幅住速度环前馈）
todo：3.发射也要重新调参+前馈逻辑（单发连发两套参数+逻辑，可以试试辨识一下单发从拨弹盘到位到摩擦轮掉速的相位差之类的然后精准补偿或者其他思路）
todo：！！！！！！多和ai对话探讨思路
*/
#if 1 // 启用云台初始化配置。
static Gimbal_Init_Config_s gimbal_init_config = {
    .big_pitch_motor_config =
        {
            .motor_type = J4310,
            .can_init_config =
                {
                    .can_handle = &hcan1,
                    .tx_id = 0x02,
                    .rx_id = 0x12,
                },
            .tx_period_ms = 2,  // CAN1 负载高，大 Pitch 降到 500 Hz
            .controller_param_init_config =
                {
                    .speed_PID =
                        {
                            .Kp = 0.7f,              // N*m/(rad/s)，速度误差到力矩的比例增益
                            .Ki = 3.2f,              // N*m/rad，速度误差积分增益
                            .Kd = 0.0f,              // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅,4310额定3，峰值7
                            .IntegralLimit = 3.0f,  // N*m，积分输出限幅
                            .Output_LPF_RC = 0.0005f, // s，输出低通(约53Hz@1kHz)，压编码器速度噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            .Kp = 50.0f,            // (rad/s)/rad = 1/s，角度误差到目标速度的比例增益
                            .Ki = 0.1f,             // (rad/s)/(rad*s) = 1/s^2，角度误差积分增益
                            .Kd = 0.005f,             // (rad/s)/(rad/s)，无量纲，角度误差微分增益；启用微分先行
                            .DeadBand = 0.001f,      // rad，约 0.573 deg，角度误差死区
                            .MaxOut = 25.0f,         // rad/s，目标速度限幅；可减小以抑制目标切换时的速度尖峰
                            .IntegralLimit = 5.0f,  // rad/s，积分输出限幅
                            .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                        },
                },
        },
    .small_pitch_motor_config =
        {
            .controller_setting_init_config =
                {.motor_reverse_flag = MOTOR_DIRECTION_REVERSE},
            .motor_type = J4310,
            .can_init_config =
                {
                    .can_handle = &hcan1,
                    // 拨弹盘也移到了 CAN1 且占用 CAN ID 0x01，大 Pitch 的命令 ID 又是 0x02，
                    // 与小 Pitch 原反馈 ID 0x02 冲突；小 Pitch 改为 0x03 / Master 0x13。
                    .tx_id = 0x03,
                    .rx_id = 0x13,
                },
            .tx_period_ms = 2,  // CAN1 负载高，小 Pitch 降到 500 Hz
            .controller_param_init_config =
                {
                    .speed_PID =
                        {
                            .Kp = 0.3f,              // N*m/(rad/s)，速度误差到力矩的比例增益
                            .Ki = 1.8f,              // N*m/rad，速度误差积分增益
                            .Kd = 0.0f,              // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅
                            .IntegralLimit = 0.65f,  // N*m，积分输出限幅
                            .Output_LPF_RC = 0.002f, // s，输出低通(约53Hz@1kHz)，压 IMU 陀螺噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            .Kp = 0.2f,        // (rad/s)/deg，IMU 角度误差到目标速度的比例增益//0.8
                            .Ki = 0.0f,         // (rad/s)/(deg*s)，角度误差积分增益
                            .Kd = 0.007f,         // (rad/s)/(deg/s)，角度误差微分增益
                            .DeadBand = 0.01f,  // deg，IMU 角度误差死区
                            .MaxOut = 25.0f,     // rad/s，目标速度限幅；0.05 rad、2.5 Hz 的理想速度峰值为 0.785 rad/s
                            .IntegralLimit = 0.0f,        // rad/s，积分输出限幅
                            .Improve = PID_IMPROVE_NONE,  // 无量纲，优化功能位标志
                        },
                },
        },
    .big_yaw_motor_config =
        {

            .motor_type = J4310,
            .can_init_config =
                {
                    .can_handle = &hcan1,
                    .tx_id = 0x04, // 联合运行保留原硬件 CAN ID，避免反馈与拨弹盘重叠。
                    .rx_id = 0x14,
                },
            .controller_param_init_config =
                {

                    .speed_PID =
                        {
                            .Kp = 0.6f,             // N*m/(rad/s)，速度误差到力矩的比例增益
                            .Ki = 10.0f,             // N*m/rad，速度误差积分增益
                            .Kd = 0.00f,             // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅
                            .IntegralLimit = 0.1f,  // N*m，积分输出限幅
                            .Output_LPF_RC = 0.002f, // s，输出低通(约53Hz@1kHz)，压编码器速度噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            .Kp = 20.0f,                    // (rad/s)/rad = 1/s，角度误差到目标速度的比例增益
                            .Kd = 0.0f,                     // (rad/s)/(rad/s)，无量纲，角度误差微分增益
                            .Ki = 0.0f,                     // (rad/s)/(rad*s) = 1/s^2，角度误差积分增益
                            // .Kp = 0.0f,                    // (rad/s)/rad = 1/s，角度误差到目标速度的比例增益
                            // .Kd = 0.0f,                     // (rad/s)/(rad/s)，无量纲，角度误差微分增益
                            // .Ki = 0.0f,                     // (rad/s)/(rad*s) = 1/s^2，角度误差积分增益
                            .DeadBand = 0.0f,              // rad，角度误差死区
                            .MaxOut = 25.0f,                // rad/s，目标速度限幅
                            .IntegralLimit = 0.15f,         // rad/s，积分输出限幅
                            .Improve = PID_Integral_Limit,  // 无量纲，优化功能位标志
                        },
                },
        },
    .small_yaw_motor_config =
        {
            .controller_setting_init_config =
                {.motor_reverse_flag = MOTOR_DIRECTION_REVERSE},
            .motor_type = J4310,
            .can_init_config =
                {
                    .can_handle = &hcan2,
                    .tx_id = 0X0D,
                    .rx_id = 0X0C
                },
            .controller_param_init_config =
                {
                    .speed_PID =
                        {
                            .Kp = 0.6f,                // N*m/(rad/s)，数值复用大 Pitch 速度环
                            .Ki = 3.5f,                // N*m/rad，数值复用大 Pitch 速度环
                            .Kd = 0.0f,                // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,          // rad/s，速度误差死区
                            .MaxOut = 10.0f,           // N*m，数值复用大 Pitch 速度环
                            .IntegralLimit = 3.5f,   // N*m，数值复用大 Pitch 速度环
                            .Output_LPF_RC = 0.002f,  // s，输出低通(约53Hz@1kHz)，压 IMU 陀螺噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            .Kp = 0.7f,                   // (rad/s)/deg，保留原小 Yaw IMU 角度环参数
                            .Ki = 0.0f,                   // (rad/s)/(deg*s)
                            .Kd = 0.0f,                   // (rad/s)/(deg/s)
                            .DeadBand = 0.1f,            // deg，IMU 角度误差死区
                            .MaxOut = 6.0f,               // rad/s，目标速度限幅
                            .IntegralLimit = 0.0f,        // rad/s，积分输出限幅
                            .Improve = PID_IMPROVE_NONE,
                        },
                },
        },
    // 连发期间独立抬升力矩首轮试验值；经方向映射后叠加到速度PID输出。
    .burst_config = {.big_pitch_nm = 0.5f, .small_pitch_nm = 0.15f},
    .big_yaw_friction_config =
        {
            .enable = BIG_YAW_FRICTION_FF_ENABLE,
            .magnitude_nm = BIG_YAW_FRICTION_NM,
            .slew_nm_s = BIG_YAW_FRICTION_SLEW_NM_S,
        },
    .small_pitch_imu_limit =
        {
            .enable = SMALL_PITCH_IMU_LIMIT_ENABLE,
            .limit_deg = SMALL_PITCH_IMU_LIMIT_DEG,
            .margin_deg = SMALL_PITCH_IMU_LIMIT_MARGIN_DEG,
        },
    .gravity_config =
        {
            .big_pitch_scale_nm = 1.46f,    // N*m，大轴近端重力矩系数，不含小轴末端偏心项
            .small_pitch_scale_nm = -0.40f,   //0.3f,  // N*m，末端偏心重力矩系数，同时计入大 Pitch
            .big_pitch_zero_rad = -1.67f,     // rad，两轴连线水平时的大轴反馈角
            .small_pitch_zero_rad = 0.03f,   // rad，大轴处于上述零位时末端重心方向水平的小轴反馈角
            .big_pitch_direction = 1.0f,   // 无量纲，正向直连为 1，反向直连为 -1
            .small_pitch_direction = -1.0f,  // 无量纲，正向直连为 1，反向直连为 -1
        },
    .imu_init_config =
        {

            .flag = 1,
            .offset_flag = 1,
            .scale = {1.0f, 1.0f, 1.0f},
            .Yaw = -90.0f,
            .Pitch = 180.0f,
            .Roll = 0.0f,
            .GyroOffset = {-0.00168012653f, -0.00310884789f, 0.000464242417f},
        },
    // Follow 输出直接累加到大 Yaw 目标，单位 deg/次，当前实现未在累加处乘 dt。
    .Yaw_Follow_PID =
        {
            .Kp = 0.002f,          // (deg/次)/deg，偏角到每次目标角度增量的比例增益
            .Ki = 0.0001f,           // (deg/次)/(deg*s)，偏角积分增益
            .Kd = 0.0,           // (deg/次)/(deg/s)，偏角微分增益；启用微分先行
            // .Kp = 0.00f,          // (deg/次)/deg，偏角到每次目标角度增量的比例增益
            // .Ki = 0.000f,           // (deg/次)/(deg*s)，偏角积分增益
            // .Kd = 0.000f,           // (deg/次)/(deg/s)，偏角微分增益；启用微分先行
            .DeadBand = 0.05f,     // deg，小 Yaw 相对偏角死区
            //todo：陀螺仪零飘有点大没擦好导致follow环死区不开大大yaw会1hz左右来回0.几度动，建议重新擦一下零飘或者在线擦？
            .MaxOut = 10.0f,        // deg/次，每次目标角度增量限幅
            .IntegralLimit = 1.0f,  // deg/次，积分输出限幅
            .Improve =
                PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,  // 无量纲，优化功能位标志
        },
    // 锁大 Yaw 专用 PID；仅 BIG_YAW_LOCK_ENABLE = 1 时使用，不影响正常联动参数。
    // 初值与原大 Yaw 串级环一致，锁定硬度与阻尼在此单独整定。
    .big_yaw_lock_angle_PID =
        {
            .Kp = 20.0f,                    // 1/s，角度误差(rad)到目标速度(rad/s)
            .Ki = 0.0f,                     // 1/s^2，角度误差积分增益
            .Kd = 0.0f,                     // 无量纲，角度误差微分增益
            .DeadBand = 0.0f,               // rad，角度误差死区
            .MaxOut = 25.0f,                // rad/s，目标速度限幅
            .IntegralLimit = 0.15f,         // rad/s，积分输出限幅
            .Improve = PID_Integral_Limit,
        },
    .big_yaw_lock_speed_PID =
        {
            .Kp = 0.6f,                     // N*m/(rad/s)，速度误差到力矩的比例增益
            .Ki = 10.0f,                    // N*m/rad，速度误差积分增益
            .Kd = 0.0f,                     // N*m/(rad/s^2)，速度误差微分增益
            .DeadBand = 0.0f,               // rad/s，速度误差死区
            .MaxOut = 7.0f,                 // N*m，输出力矩限幅
            .IntegralLimit = 0.1f,          // N*m，积分输出限幅
            .Output_LPF_RC = 0.002f,        // s，输出低通滤波时间常数
            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
        },
};
#endif

// 双板通信配置：24 字节遥控/云台数据，CAN1 发送。
static CANComm_Init_Config_s comm_config = {
    .recv_data_len = 24,
    .send_data_len = 24,
    .daemon_count = 1000, // 1000 * 10ms = 10s 无数据判定离线
    .can_config = {
        .can_handle = &hcan1,
        .tx_id = BOARD_TX_ID,
        .rx_id = BOARD_RX_ID,
        .id = NULL,  // 将在 CANCommInit 中设置为实例指针
    },
};

// 仅作为 24 字节发送缓冲使用，不做 CAN 注册。
static CANInstance board_can_comm_data = {
    .can_handle = &hcan1,
    .tx_id = BOARD_TX_ID,
    .rx_id = BOARD_RX_ID,
    .txconf = {
        .StdId = BOARD_TX_ID,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = 0x08,
    },
};
