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

// 双板通信：云台板发送 0x210，底盘板发送 0x211，走 CAN1。
// 双板报文统一放在 0x210~0x213，避开 0x00~0x1F 的 DM 电机指令/反馈 ID
// （0x12 是大 Pitch 的 Master 反馈 ID，原来的角度高速报文正好撞上它）。
#define BOARD_TX_ID 0x210
#define BOARD_RX_ID 0x211
// 发送周期（ms）。遥控源本身约 70Hz，100Hz 已足够；45B 载荷拼成 49B 帧、拆 7 个 CAN 帧。
#define BOARD_COMM_PERIOD_MS 10.0f
// 仅大 Yaw 自转补偿使用的反馈新鲜度；不改原双板通信 10s 离线判定。
#define CHASSIS_SPIN_FEEDBACK_TIMEOUT_MS 100U

/* 角度高速报文（独立 ID，走同一条 CAN1）：只带大 Yaw 关节角 + 小 Yaw 偏角，
 * 500 Hz（2 ms）单独发送，用来压低底盘算 offset_angle 的延时。
 * 4B 净荷 + 4B 帧头尾 = 8B，一帧 CAN 发完；主报文保持 100 Hz 不变。 */
#define BOARD_ANGLE_TX_ID 0x212
#define BOARD_ANGLE_RX_ID 0x213
#define BOARD_ANGLE_PERIOD_MS 2.0f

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
#define LOADER_STEP_PERIOD_MID_MS 1000U
#ifdef SHOOT_LOADER_CALIB_SLOW
#define LOADER_STEP_PERIOD_UP_MS 1001U // 慢速扫相位约 0.523 rad/s；只决定连发速度，模式由左拨杆短按/长按决定
#else
#define LOADER_STEP_PERIOD_UP_MS 100U // 10 Hz（1000/10=100）；改 50U 为 20 Hz。
#endif

//遥控器方向
#define REMOTE_YAW_DIRECTION (-1.0f)
#define REMOTE_PITCH_DIRECTION (+1.0f)
#define REMOTE_YAW_DEADBAND 50.0f     // 右摇杆左右死区，原始通道值。
#define REMOTE_PITCH_DEADBAND 50.0f   // 右摇杆上下死区，原始通道值。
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
    .friction_fire_interlock_enable = 1,
    .friction_ready_hold_ms = 200U,
    .friction_ready_tol_ratio = 0.05f,
    .friction_ready_exit_ratio = 0.10f,
    .friction_ready_min_tol_aps = 1000.0f,
    .friction_single_current_ff = 350.0f, // 单发及仅开摩擦轮；置 0 关闭对应前馈。
#ifdef SHOOT_LOADER_CALIB_SLOW
    // 慢速扫相位与单发一致，避免摩擦轮夹持力不同影响拨弹盘负载。
    .friction_burst_current_ff = 350.0f,
#else
    .friction_burst_current_ff = 1100.0f,  // 连发；先沿用原值，实机分别调参。
#endif
    .loader_step_angle = 30.0f * DEGREE_2_RAD,
    // 261213 手转实测：正向推到弹丸抵住限位后稳定在 7.9139 rad（保持 58 s；瞬时 8.085 为链节滑移后回弹）。
    // 原 7.7139 比实测早 0.200 rad（11.46°），阶段一第三次数据按 7.9139 折叠后峰位在 φ≈+12~16°、
    // 泄力点在 18~20°；旧连发曲线（峰 +6.3°）和单发曲线均按旧锚点拟合，需按新数据重拟。
    .loader_angle_tolerance = 0.03f, // 同时决定到位判定、力矩前馈门控与卡弹检测的“推进中”；放宽会让前馈提前退出、假到位并漂移齿相位。
    // 2026-12-23 手转三次接触角：7.31612873 / 7.31612873 / 7.31612873 rad；
    // 三次一致，mod 30° 约 29.183°；相位零点。
    .loader_contact_angle = 738.36554f,
    .loader_burst_pid = {
#ifdef SHOOT_LOADER_CALIB_SLOW
        // 慢速扫相位：分段 FF 已把工作点拉到负载附近，PI 只补余量；
        // 2.0/5.0 在固定 FF 下会形成极限环，降增益阻尼。
        .Kp = 0.5f,
        .Ki = 2.0f,
#else
        .Kp = 0.16f,
        .Ki = 0.3f,
#endif
        .Kd = 0.0f,
        // N*m，同时用作 PI 输出限幅和 PI + 阻力前馈的总输出限幅。
        .MaxOut = 7.0f,
        .DeadBand = 0.0f, // 禁用死区；PID 库已修复零误差时丢失积分输出的问题。
#if defined(SHOOT_LOADER_CALIB_BURST) || defined(SHOOT_LOADER_CALIB_SLOW)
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
| 大 Yaw：DM-J4310M | 虚拟 IMU 累计航向，deg | 电机速度，rad/s | DM 力矩指令 |
| 大 Pitch：DM-J4310 | 电机累计角度，rad | 电机速度，rad/s | DM 力矩指令 |
| 小 Yaw：DM-J4310 | IMU 累计 Yaw，° | `Gyro[2]`，rad/s | DM 力矩指令，N*m |
| 小 Pitch：DM-J4310 | IMU Pitch，° | `Gyro[0]`，rad/s | DM 力矩指令 |
 *
 */

#if 1 // 启用云台初始化配置。
static Gimbal_Init_Config_s gimbal_init_config = {
    .big_yaw_chassis_spin_ff = {
        .use_robot_config = 1,
        .enable = 1,             // 现场低速确认方向后再开启；不影响其他前馈
        .gain = 0.85f,            // 输入已经是 rad/s，不再使用舵轮的 0.0005 换算
        .direction = 1.0f,       // 按当前大 Yaw 方向的初值，仍需实车确认
        .max_speed_rad_s = 6.0f, // 本路前馈上限；首次测试建议在线调低
    },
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
                            .Ki = 8.0f,              // N*m/rad，速度误差积分增益
                            .Kd = 0.0f,              // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅,4310额定3，峰值7
                            .IntegralLimit = 3.0f,  // N*m，积分输出限幅
                            .Output_LPF_RC = 0.0005f, // s，输出低通(约318Hz@1kHz)，压编码器速度噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            .Kp = 40.0f,            // (rad/s)/rad = 1/s，角度误差到目标速度的比例增益
                            .Ki = 0.0f,             // (rad/s)/(rad*s) = 1/s^2，角度误差积分增益
                            .Kd = 0.002f,             // (rad/s)/(rad/s)，无量纲，角度误差微分增益；启用微分先行
                            .DeadBand = 0.001f,      // rad，约 0.573 deg，角度误差死区
                            .MaxOut = 15.0f,         // rad/s，目标速度限幅；可减小以抑制目标切换时的速度尖峰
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
                    .can_handle = &hcan2,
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
                            .Kp = 0.55f,             // N*m/(rad/s)，速度误差到力矩的比例增益
                            .Ki = 1.0f,              // N*m/rad，速度误差积分增益
                            .Kd = 0.0f,              // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅
                            .IntegralLimit = 3.0f,   // N*m，积分输出限幅；新前馈残差 <0.12，留一点余量
                            .Output_LPF_RC = 0.002f, // s，输出低通(约80Hz@1kHz)，压 IMU 陀螺噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            .Kp = 0.7f,        // (rad/s)/deg，IMU 角度误差到目标速度的比例增益//0.8
                            .Ki = 0.0f,         // (rad/s)/(deg*s)，角度误差积分增益
                            .Kd = 0.003f,         // (rad/s)/(deg/s)，角度误差微分增益
                            .DeadBand = 0.01f,  // deg，IMU 角度误差死区
                            .MaxOut = 25.0f,     // rad/s，目标速度限幅；0.05 rad、2.5 Hz 的理想速度峰值为 0.785 rad/s
                            .IntegralLimit = 0.0f,        // rad/s，积分输出限幅
                            .Improve = PID_IMPROVE_NONE,  // 无量纲，优化功能位标志
                        },
                },
        },
    .big_yaw_motor_config =
        {

            .motor_type = J4310M,
            .can_init_config =
                {
                    .can_handle = &hcan1,
                    .tx_id = 0x04, // 联合运行保留原硬件 CAN ID，避免反馈与拨弹盘重叠。
                    .rx_id = 0x14,
                },
            .tx_period_ms = 2,  // 大 Yaw 500 Hz（原为给 CAN1 让带宽降到 200 Hz，见 2f0009b）
            .controller_param_init_config =
                {
                    .speed_PID =
                        {
                            .Kp = 0.6f,             // N*m/(rad/s)，速度误差到力矩的比例增益
                            .Ki = 25.0f,             // N*m/rad，速度误差积分增益
                            .Kd = 0.00f,             // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅
                            .IntegralLimit = 0.1f,  // N*m，积分输出限幅
                            .Output_LPF_RC = 0.002f, // s，输出低通(约80Hz@1kHz)，压编码器速度噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            // 虚拟 IMU 用 deg，按 π/180 缩放增益，保持同一物理误差的速度输出。
                            .Kp = 0.4f,        //0.8
                            .Ki = 0.0f,                     // (rad/s)/(deg*s)，编码器模式分母改为 rad*s
                            .Kd = 0.001f,                     // (rad/s)/(deg/s)，编码器模式分母改为 rad/s
                            .DeadBand = 0.0f,              // 与角度反馈同单位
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
                            .Output_LPF_RC = 0.002f,  // s，输出低通(约80Hz@1kHz)，压 IMU 陀螺噪声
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
    // 大 Pitch 竖直/连发纯力矩模式共用的顶靠位力矩（正值=力矩大小，方向由
    // UP_ANGLE→BIG_PITCH_STOP_ANGLE 自动决定）。竖直稳定态和连发态都走纯力矩：
    // big_total_nm = 重力前馈 + 顶靠位力矩，用来把枪管顶在竖直限位上。
    // small_pitch_nm 仍只在连发（发弹）期间作为小 Pitch 前馈。
    .burst_config = {.big_pitch_nm = 1.5f, .small_pitch_nm = 0.025f},
    .vision_ff_config = {
        .vel_ff_yaw = 0.0f,
        .vel_ff_pitch = 0.0f,
        .acc_ff_yaw = 0.0f,
        .acc_ff_pitch = 0.0f,
    },
    .big_yaw_virtual_imu = {
        .enable = 1,
        // 小 Yaw 机械中位的编码器角，坐标系与 Delta_Yaw() 中 total_angle 一致；唯一来源，勿在别处重复定义。
        .small_yaw_center_rad = (-2.21084118f),
        .motor_yaw_direction = (-1.0f),
    },
    .small_pitch_imu_limit =
        {
            .enable = 1,
            .min_deg = -10.0f,
            .max_deg = 40.0f,
        },
    // 双 Pitch 的"软" PID：折叠/让位切换过程和水平稳定状态（及死区回退）使用；
    // 竖直、连发稳定状态使用正常（硬）PID。见上面 motor_config。
    .pitch_soft_pid_enable = 1,
    .pitch_soft_speed_PID =
        {
            .Kp = 0.3f,              // N*m/(rad/s)
            .Ki = 2.0f,              // N*m/rad
            .Kd = 0.0f,
            .DeadBand = 0.0f,
            .MaxOut = 7.0f,
            .IntegralLimit = 1.0f,   // N*m，同正常小 Pitch 速度环，给新前馈留余量
            .Output_LPF_RC = 0.002f,
            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
        },
    .pitch_soft_angle_PID =
        {
            .Kp = 0.6f,        // (rad/s)/deg
            .Ki = 0.0f,
            .Kd = 0.003f,
            .DeadBand = 0.01f,  // deg
            .MaxOut = 25.0f,    // rad/s
            .IntegralLimit = 0.0f,
            .Improve = PID_IMPROVE_NONE,
        },
    // 大 Pitch 软速度环与正常完全一致，只把位置环 40 -> 30（其余同正常那套）。
    .big_pitch_soft_speed_PID =
        {
            .Kp = 0.7f,
            .Ki = 3.2f,
            .Kd = 0.0f,
            .DeadBand = 0.0f,
            .MaxOut = 7.0f,
            .IntegralLimit = 3.0f,
            .Output_LPF_RC = 0.0005f,
            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
        },
    .big_pitch_soft_angle_PID =
        {
            .Kp = 30.0f,            // (rad/s)/rad，正常 50，软 30
            .Ki = 0.1f,
            .Kd = 0.005f,
            .DeadBand = 0.001f,
            .MaxOut = 25.0f,
            .IntegralLimit = 5.0f,
            .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
        },
    .gravity_config =
        {
            // sin/cos 模型（GRAVITY_FF_MODEL=1）：2026-12-14 用 .myref/调参csv/2026-12-14/重力补偿3.csv 拟合。
            // 每个点位到达目标后整段取均值（覆盖粘滑循环），物理力矩 tauB=+final_output、
            // tauS=-final_output（大轴 NORMAL / 小轴 REVERSE），pe = big_enc - small_enc。
            // 拟合残差：大轴 RMS 0.047 / max 0.091 N*m；小轴 RMS 0.062 / max 0.120 N*m。
            // 模型只用编码器，不依赖 IMU。小轴的 small_rel 项吸收线束随大小轴夹角的力矩：
            // 同一 pe 下大轴角不同，保持力矩最多差约 0.3N*m，纯 pe 的 sin/cos 拟合不出来。
            .big_const_nm = 1.249570854f,
            .big_cos_big_nm = -1.281835653f,
            .big_sin_big_nm = -2.069818430f,
            .big_cos_end_nm = -0.177172372f,
            .big_sin_end_nm = -0.372359464f,
            .small_const_nm = -0.030581437f,
            .small_cos_end_nm = -0.452183592f,
            .small_sin_end_nm = 0.943004301f,
            .small_rel_nm_per_rad = 0.161086616f,

            // 旧模型（GRAVITY_FF_MODEL=0）参数，保留用于 A/B 回归。
            // 按新机械重新测量的零位更新，scale 暂沿用旧模型系数。
            .big_pitch_scale_nm = 1.46f,    // N*m，大轴近端重力矩系数，不含小轴末端偏心项
            .small_pitch_scale_nm = -0.43f, // N*m，末端偏心重力矩系数，同时计入大 Pitch
            .big_pitch_zero_rad = -0.70f,   // rad，两轴连线水平时的大轴反馈角
            .small_pitch_zero_rad = 0.11f,  // rad，大轴处于上述零位时末端重心方向水平的小轴反馈角
            .big_pitch_direction = 1.0f,   // 无量纲，正向直连为 1，反向直连为 -1
            .small_pitch_direction = -1.0f,  // 无量纲，正向直连为 1，反向直连为 -1
        },
    .imu_init_config =
        {

            .flag = 1,
            .offset_flag = 1, // 0 = 上电静止标定；1 = 使用下面保存的零偏。
            .gyro_calibration_ms = 60000U, // 累计有效采样 60 秒，温度越界暂停；仅 offset_flag = 0 时生效。
            .scale = {1.0f, 1.0f, 1.0f},
            .Yaw = 0.0f,
            .Pitch = 180.0f,
            .Roll = 0.0f,
            .GyroOffset = {0.00283245253f, -0.00407282868f, 0.00320577482f},
        },
#if GRAVITY_CALIB_ENABLE
    // 重力扫频点位示例（确认台架行程后再取消注释）。
    // big_rad 用大 Pitch 编码器坐标，须落在 [UP_ANGLE-0.70, DOWN_ANGLE+0.2] 内；
    // small_deg 是枪口 IMU 累计 Pitch 目标，受 SMALL_PITCH_IMU_LIMIT 和机械窗口共同约束。
    // 每个点停留 settle_ms，VOFA 记录 5/6/9/12/13/14/18 通道后离线拟合。
    // 小轴有静摩擦粘滑/积分慢摆（约 4~5s 一个循环），停留时间必须覆盖多个循环，
    // 拟合时对本点整段取均值，不能用最后 0.3s 的单点。
    .gravity_calib_config =
        {
            .rate_deg_s = 2.0f,
            .settle_ms = 20000.0f,
            .pose_count = 9,
            .poses =
                {
                    {.big_rad = UP_ANGLE,      .small_deg = 0.0f},
                    {.big_rad = UP_ANGLE,      .small_deg = 15.0f},
                    {.big_rad = UP_ANGLE,      .small_deg = 30.0f},
                    {.big_rad = 0.60f,         .small_deg = 0.0f},
                    {.big_rad = 0.60f,         .small_deg = 15.0f},
                    {.big_rad = 0.60f,         .small_deg = 30.0f},
                    {.big_rad = DOWN_ANGLE-0.1f,    .small_deg = 0.0f},
                    {.big_rad = DOWN_ANGLE-0.1f,    .small_deg = 15.0f},
                    {.big_rad = DOWN_ANGLE-0.1f,    .small_deg = 30.0f},
                },
        },
#endif
};
#endif

// 双板通信配置：CAN1 接收 24B 底盘反馈，发送 sizeof(SentryGimbalToChassis_s)=45B 数据。
static CANComm_Init_Config_s comm_config = {
    .recv_data_len = 24,
    .send_data_len = sizeof(SentryGimbalToChassis_s),
    .daemon_count = 1000, // 1000 * 10ms = 10s 无数据判定离线
    .can_config = {
        .can_handle = &hcan1,
        .tx_id = BOARD_TX_ID,
        .rx_id = BOARD_RX_ID,
        .id = NULL,  // 将在 CANCommInit 中设置为实例指针
    },
};

// 仅作为 24 字节遥控数据缓冲使用，不包含导航扩展，不做 CAN 注册（H7/F4 通用，不依赖 CANInstance 的 txconf 类型）。
typedef struct {
    uint8_t tx_buff[sizeof(GimbalToChassis_s)];
} BoardCommBuffer_s;

static BoardCommBuffer_s board_can_comm_data;

// 角度高速报文：4 字节净荷，独立 ID，500 Hz 发送；接收方向暂不使用。
static CANComm_Init_Config_s angle_comm_config = {
    .recv_data_len = sizeof(GimbalAngleFast_s),
    .send_data_len = sizeof(GimbalAngleFast_s),
    .daemon_count = 100,  // 100 * 10ms = 1s 无数据判定离线
    .can_config = {
        .can_handle = &hcan1,
        .tx_id = BOARD_ANGLE_TX_ID,
        .rx_id = BOARD_ANGLE_RX_ID,
        .id = NULL,
    },
};
