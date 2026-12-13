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

/* ---- 扫头 ----
 * 右[上] = 直立档，折叠到位且视觉连续 SWEEP_LOST_TIMEOUT_MS 没有目标就立刻扫头
 * （没有额外延时）：
 *   大 Yaw 单向匀速转、小 Pitch 正弦点头；扫头期间摩擦轮与拨弹盘强制关闭。
 * 有视觉时：有目标优先跟踪，目标消失 SWEEP_LOST_TIMEOUT_MS 后回到扫头
 * （这个计时只为防单帧丢目标抖动，不是"到位后等多久"）。
 * 左[下]/左[中]/左[上] 只决定摩擦轮与开火；右拨杆三个位置分别是
 *   上 = 直立 + 扫头、中 = 直立不扫、下 = 云台/底盘失能。
 * 注：水平档（大 Pitch 折下）暂时没有入口，云台固定保持竖直。
 * 按需求不加大 Yaw 堵转保护。 */
#define SWEEP_LOST_TIMEOUT_MS  500.0f   // 视觉丢目标多久后回到扫头（防单帧抖动）
#define SWEEP_YAW_RATE_DPS     150.0f   // 大 Yaw 搜索角速度，deg/s（约 2.4 s 一圈）
#define SWEEP_YAW_DIRECTION    1.0f     // 搜索方向，-1 反向
#define SWEEP_YAW_RESYNC_DEG   15.0f    // 指令被外部改写超过它时，参考跟着重同步
#define SWEEP_PITCH_CENTER_DEG 12.5f    // 小 Pitch 正弦中心（IMU Pitch，0 = 平视）
#define SWEEP_PITCH_AMP_DEG    17.5f    // 小 Pitch 正弦幅值：中心 12.5° ± 17.5° = -5° ~ +30°
#define SWEEP_PITCH_FREQ_HZ    2.0f     // 小 Pitch 正弦频率，Hz（0.5 s 一个周期）
/* 靠拢限速必须 ≥ 正弦峰值角速度，否则正弦会被削成三角波、幅值也到不了：
 *   峰值 = AMP × 2π × FREQ = 17.5 × 2π × 2 ≈ 220 °/s，留余量取 300。 */
#define SWEEP_PITCH_SLEW_DPS   300.0f   // 目标靠拢速度，deg/s；进入与限位处不跳变

/* 视觉前馈增益（沿用 infantry_mecanum f66d0ca 的语义：直接乘增益后叠加，符号自己吸收）：
 *   速度前馈：视觉给的角速度（度/秒）乘增益后转 rad/s，叠进速度环目标（参考侧，
 *             不受电机正反转影响）；1.0 = 原样。
 *   加速度前馈：视觉给的角加速度（度/秒²）乘增益后作为力矩（N*m）叠加（PID 坐标，
 *             受 motor_reverse_flag 影响）。
 * ★ 四项当前全为 0 = 整段关闭，等实车标定后再逐项放开。放开时注意：
 *   - 加速度增益不能照抄步兵的 2.0：那是 DJI 电流单位，四轴是 DM 力矩，量级差 3 个数量级
 *     （粗估 0.0005 N*m/(度/秒²) 起步）。
 *   - 小 Pitch 电机是 MOTOR_DIRECTION_REVERSE，加速度增益取负值才等于"抬枪口"；
 *     大 Yaw 是 NORMAL，取正值与 PID 同向。
 *   - 速度前馈与电机方向无关，符号只取决于视觉角速度约定与 IMU 俯仰正方向是否一致。 */
#define VISION_VEL_FF_YAW   0.0f
#define VISION_VEL_FF_PITCH 0.0f
#define VISION_ACC_FF_YAW   0.0f
#define VISION_ACC_FF_PITCH 0.0f

// ALIGN_DEG：小 Yaw 机械中位的编码器角，单位 deg，坐标系与 Delta_Yaw() 中
//   small_yaw_motor->measure.total_angle / DEGREE_2_RAD 一致。
//   2026-12-11 重新实测 total_angle = -0.1520176 rad，换算 -8.7100°。
#define ALIGN_DEG (-8.7100f)
#define BIG_YAW_VIRTUAL_IMU_ENABLE 1
#define BIG_YAW_MOTOR_YAW_DIRECTION (-1.0f)  // 沿用原速度前馈的方向，需实车核验

/* 大 Yaw 摩擦前馈（CURRENT_FEEDFORWARD，N*m，速度 PID 之后叠加）：
 * 仅用于旧控制路径，虚拟 IMU 模式不叠加这项前馈。
 * 不再用 tanh(v) / tanh(ref) 连续补偿：零速附近 Tc/eps 的斜率会给速度环叠加额外增益，
 * 实测会把噪声放大成低速抖动；固定方向、固定大小没有这个问题。
 * 日志粗估低速摩擦 0.45~0.68 N*m，速度环自身已提供一部分，先从 0.15 起。
 * 所有运行参数在 GimbalInstance 里是 volatile，Ozone 可在线改写做 A/B。 */
#define BIG_YAW_FRICTION_FF_ENABLE 0
#define BIG_YAW_FRICTION_NM 0.25f
#define BIG_YAW_FRICTION_SLEW_NM_S 2.0f

/* 小 Pitch 的 IMU 反馈限位：把小 Pitch 的反馈（IMU PitchTotalAngle）限制在 [MIN, MAX]。
 * 与 gimbal.c 里的编码器窗口 small_pitch_limit 串联，两者取交集，谁先到谁生效：
 *   软限位 —— 目标夹到 [MIN, MAX]；越界时目标按 2 rad/s 从实测位置移回窗口内，
 *             电机保持使能，自动回位（不再越界即停机）。
 *   堵转   —— 越界后 800 ms 仍没有向窗口内靠近才停机；停机 1.5 s 后自动重试，
 *             失能/重新使能也会清掉锁存重新尝试。
 * 置 SMALL_PITCH_IMU_LIMIT_ENABLE = 0 可整段关闭。
 * 注意：这是枪口的绝对俯仰（相对 IMU 零位），不是小 Pitch 的关节角。大 Pitch 竖直档
 *       会把枪口抬高，如果竖直档需要超过上限，把限位放宽或关闭本项。 */
#define SMALL_PITCH_IMU_LIMIT_ENABLE 1
#define SMALL_PITCH_IMU_LIMIT_MIN_DEG (-10.0f)
#define SMALL_PITCH_IMU_LIMIT_MAX_DEG (40.0f)
#define SMALL_PITCH_IMU_LIMIT_MARGIN_DEG 5.0f  // 保留配置项，当前堵转判据不再使用

// 双板通信：云台板发送 0x210，底盘板发送 0x211，走 CAN1。
// 双板报文统一放在 0x210~0x213，避开 0x00~0x1F 的 DM 电机指令/反馈 ID
// （0x12 是大 Pitch 的 Master 反馈 ID，原来的角度高速报文正好撞上它）。
#define BOARD_TX_ID 0x210
#define BOARD_RX_ID 0x211
// 发送周期（ms）。遥控源本身约 70Hz，100Hz 已足够；24B 载荷拼成 28B 帧、拆 4 个 CAN 帧。
#define BOARD_COMM_PERIOD_MS 10.0f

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
#define FRICTION_SPEED_UP_APS 500.0f
#define LOADER_STEP_PERIOD_MID_MS 1000U
#ifdef SHOOT_LOADER_CALIB_SLOW
#define LOADER_STEP_PERIOD_UP_MS 1001U // 慢速扫相位约 0.523 rad/s；不能取 1000，否则模式选择会判成单发
#else
#define LOADER_STEP_PERIOD_UP_MS 50U // 20 Hz；改为 40U 即 25 Hz，无需增加遥控档位。
#endif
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
    .loader_contact_angle = 7.9139f, // 手转实测接触角，相位零点；改锚点会整体旋转前馈曲线。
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
| 大 Yaw：DM-J4310 | 虚拟 IMU 累计航向，deg | 电机速度，rad/s | DM 力矩指令 |
| 大 Pitch：DM-J4310 | 电机累计角度，rad | 电机速度，rad/s | DM 力矩指令 |
| 小 Yaw：DM-J4310 | IMU 累计 Yaw，° | `Gyro[2]`，rad/s | DM 力矩指令，N*m |
| 小 Pitch：DM-J4310 | IMU Pitch，° | `Gyro[0]`，rad/s | DM 力矩指令 |
 *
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
                            .Kp = 0.5f,              // N*m/(rad/s)，速度误差到力矩的比例增益
                            .Ki = 5.0f,              // N*m/rad，速度误差积分增益
                            .Kd = 0.0f,              // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅
                            .IntegralLimit = 0.65f,  // N*m，积分输出限幅
                            .Output_LPF_RC = 0.002f, // s，输出低通(约53Hz@1kHz)，压 IMU 陀螺噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            .Kp = 0.6f,        // (rad/s)/deg，IMU 角度误差到目标速度的比例增益//0.8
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
            .tx_period_ms = 2,  // 大 Yaw 500 Hz（原为给 CAN1 让带宽降到 200 Hz，见 2f0009b）
            .controller_param_init_config =
                {
//TODO：大YAW参数目前无法确认这是12/11极限版本
                    .speed_PID =
                        {
                            .Kp = 0.6f,             // N*m/(rad/s)，速度误差到力矩的比例增益
                            .Ki = 30.0f,             // N*m/rad，速度误差积分增益
                            .Kd = 0.00f,             // N*m/(rad/s^2)，速度误差微分增益
                            .DeadBand = 0.0f,        // rad/s，速度误差死区
                            .MaxOut = 7.0f,          // N*m，速度环输出力矩限幅
                            .IntegralLimit = 0.1f,  // N*m，积分输出限幅
                            .Output_LPF_RC = 0.002f, // s，输出低通(约53Hz@1kHz)，压编码器速度噪声
                            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
                        },
                    .angle_PID =
                        {
                            // 虚拟 IMU 用 deg，按 π/180 缩放增益，保持同一物理误差的速度输出。
                            .Kp = 0.45f,        //0.8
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
    .big_yaw_virtual_imu = {
        .enable = BIG_YAW_VIRTUAL_IMU_ENABLE,
        .small_yaw_center_rad = ALIGN_DEG * DEGREE_2_RAD,
        .motor_yaw_direction = BIG_YAW_MOTOR_YAW_DIRECTION,
    },
    .big_yaw_friction_config =
        {
            .enable = BIG_YAW_FRICTION_FF_ENABLE,
            .magnitude_nm = BIG_YAW_FRICTION_NM,
            .slew_nm_s = BIG_YAW_FRICTION_SLEW_NM_S,
        },
    .small_pitch_imu_limit =
        {
            .enable = SMALL_PITCH_IMU_LIMIT_ENABLE,
            .min_deg = SMALL_PITCH_IMU_LIMIT_MIN_DEG,
            .max_deg = SMALL_PITCH_IMU_LIMIT_MAX_DEG,
            .margin_deg = SMALL_PITCH_IMU_LIMIT_MARGIN_DEG,
        },
    // 双 Pitch 的"软" PID：大 Pitch 不在竖直位（水平档 / 折叠过程中）时自动换上。
    // 正常 PID 见上面 small_pitch_motor_config / big_pitch_motor_config。
    .pitch_soft_pid_enable = 1,
    .pitch_soft_speed_PID =
        {
            .Kp = 0.3f,              // N*m/(rad/s)
            .Ki = 1.8f,              // N*m/rad
            .Kd = 0.0f,
            .DeadBand = 0.0f,
            .MaxOut = 7.0f,
            .IntegralLimit = 0.65f,
            .Output_LPF_RC = 0.002f,
            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
        },
    .pitch_soft_angle_PID =
        {
            .Kp = 0.4f,        // (rad/s)/deg
            .Ki = 0.0f,
            .Kd = 0.007f,
            .DeadBand = 0.01f,  // deg
            .MaxOut = 25.0f,    // rad/s
            .IntegralLimit = 0.0f,
            .Improve = PID_IMPROVE_NONE,
        },
    // 大 Pitch 软速度环与正常完全一致，只把位置环 50 -> 30（其余同正常那套）。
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
    // 锁大 Yaw 专用 PID；仅 BIG_YAW_LOCK_ENABLE = 1 时使用。
    .big_yaw_lock_angle_PID =
        {
            .Kp = 20.0f,                    // 1/s，角度误差(rad)到目标速度(rad/s)
            .Ki = 0.0f,
            .Kd = 0.0f,
            .DeadBand = 0.0f,
            .MaxOut = 25.0f,
            .IntegralLimit = 0.15f,
            .Improve = PID_Integral_Limit,
        },
    .big_yaw_lock_speed_PID =
        {
            .Kp = 0.6f,
            .Ki = 10.0f,
            .Kd = 0.0f,
            .DeadBand = 0.0f,
            .MaxOut = 7.0f,
            .IntegralLimit = 0.1f,
            .Output_LPF_RC = 0.002f,
            .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter,
        },
};
#endif

// 双板通信配置：24 字节遥控/云台数据，CAN1 发送。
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
