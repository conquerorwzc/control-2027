/**
******************************************************************************
* @file    robot_config.h
* @brief   重装三摩擦轮发射机构台架配置
*          只配置云台(yaw + pitch)与发射机构(3 摩擦轮 + 1 拨盘)
*          拨盘电机: 达妙 DM-J4310(2EC), 1:1 直连拨盘, CAN1 master 0x00 / slave 0x01
*          底盘、超级电容、裁判系统一律不配置
*          参数取自 hero_rabbit 的 robot_config.h，改动时请注意同步
******************************************************************************
*/
#pragma once

#include "robot.h"

#ifndef BENCH_ROBOT_CONFIG_PARAM_WARNING
#define BENCH_ROBOT_CONFIG_PARAM_WARNING
#pragma message \
    "check the parameters in bench robot_config.h, otherwise the bench may not behave as expected!"
#endif

// 云台 pitch 软限位，单位: 度（IMU 反馈值），按台架实际机械结构改
#define PITCH_MAX_ANGLE 14.0f
#define PITCH_MIN_ANGLE -35.0f
/* yaw 软限位, 按台架实际走线/机械范围调整 */
#define YAW_SOFT_LIMIT 150.0f

/* ==================== 云台: 电机角度反馈 ====================
 * 1) 反馈源改成电机编码器, 不用 C 板 IMU;
 * 2) 绝对零点 = 上电瞬间电机所在角度, 不会朝"绝对 0 度"冲;
 * 3) 台架挂着负载, 行程和速度都先给保守值, 确认不干涉再放大。 */
#define GIMBAL_MAX_RATE_DPS     60.0f   // 目标最大角速度(°/s): 摇杆满杆和自动回零都受它限速
#define GIMBAL_YAW_LIMIT_DEG    30.0f   // 相对上电零点的 yaw 行程(±°)
#define GIMBAL_PITCH_LIMIT_DEG  60.0f   // 相对上电零点的 pitch 行程(±°)

/* pitch 重力补偿前馈(走 DJI 电机的 CURRENT_FEEDFORWARD 通道, 不占 PID 积分)
 * 单位是 GM6020 的原始电流值: ±16384 对应 ±3A, 所以 7000 ≈ 1.28A.
 * 输出 = GIMBAL_PITCH_GRAVITY_FF * cos(俯仰角), 俯仰角取"相对上电零点的电机角".
 *  - 装完先给小值(比如 3000)试方向: 松手 pitch 往下掉就加大, 往上窜就把值改成负数;
 *  - 如果上电时机械不是水平, 用 GIMBAL_PITCH_LEVEL_OFFSET 把"水平"标出来 */
#define GIMBAL_PITCH_GRAVITY_FF     0.0f
#define GIMBAL_PITCH_LEVEL_OFFSET   0.0f    // 机械水平时对应的(相对上电零点)角度, 度

/* yaw 摩擦前馈(也走 CURRENT_FEEDFORWARD 通道, 和上面的 pitch 互不影响)
 * 物理上 yaw 轴是竖直的, 负载重力与轴平行, 不产生绕轴力矩, 所以 yaw 没有"重力补偿"这一项;
 * 这里能补的是轴承摩擦、滑环/线缆拖拽这类阻力, 它的特点是"方向跟着转向走",
 * 所以 robot.c 里按实测转速取符号, 而不是给一个恒值(恒值会让云台停不下来、自己慢慢爬).
 *  |转速| < GIMBAL_YAW_FF_DEADBAND_DPS 时强制给 0, 静止绝不发力.
 * 单位同 GM6020 原始电流值, 每 1000 ≈ 0.136 N·m.
 * 调法: 从 300 试起, 匀速转时看 yaw_speed 跟不跟得上; 如果转起来更抖/来回摆, 说明符号反了, 改成负值 */
#define GIMBAL_YAW_FRICTION_FF      500.0f
#define GIMBAL_YAW_FF_DEADBAND_DPS  1.5f

/* 上电到"允许标零"的最长等待(ms)。
 * 两个电机都在几毫秒内回帧, 一到齐就立刻标零;
 * 台架上只接了部分电机时(比如只测 pitch), 等满这个时间就照常标零放行,
 * 否则云台会一直卡在停机态 —— 表现就是拨杆怎么打都没反应、力矩一直是 0。 */
#define GIMBAL_ZERO_WAIT_MS         300

/* ==================== 裁判系统 ====================
 * 只用来读 0x0207 弹速。C 板一般是 USART6(115200 8N1, 见 Hardware/stm32-f4/Src/usart.c),
 * 换线或换板子改这里 */
#define BENCH_REFEREE_UART (&huart6)

/* 摩擦轮半径(米)与传动比, 只为把 speed_aps 换算成轮面线速度 v = ω * R / i.
 * 直连转子时 i = 1; 若摩擦轮装在 19:1 齿箱输出上, i 改成 19 */
#define FRICTION_WHEEL_RADIUS_M 0.030f
#define FRICTION_GEAR_RATIO     1.0f
#define BENCH_DEG2RAD           0.0174533f

/* ==================== 拨盘: 达妙 DM-J4310 ====================
 * 拨盘电机已从 M3508 + C620 换成达妙 DM-J4310(2EC), MIT 力矩模式, 接 CAN1.
 * 驱动层直接给力矩(N·m), 角度/转速/力矩全部用达妙自己的量纲:
 *   measure.total_angle: rad(多圈累计)   measure.velocity: rad/s   measure.torque: N·m
 * 所以原来那套"电流原始值 -> 安培 -> 3508 输出轴力矩 -> 再乘外级减速比"的换算整段作废.
 *
 * ID 与 sentry_gimbal 的 J4310 保持一致: master 0x00(反馈帧), slave 0x01(控制帧).
 * 总线上如果再挂第二台 4310, 需要改成 0x01/0x02 这类组合, 并同步下面两个宏 */
#define DM_LOADER_CAN          (&hcan1)
#define DM_LOADER_MASTER_ID    0x00u
#define DM_LOADER_SLAVE_ID     0x01u

/* 电机角 / 拨盘角 传动比: 4310 输出轴与拨盘 1:1 直连 -> 1.0f
 * 一发拨盘转 360/6 = 60°(六齿盘), 电机角 = 60° × 本比值.
 * 以后如果 4310 装到原减速箱输入端, 或者拨盘齿数变了, 只改这一个比值即可,
 * 下面 STEP/TRIM 的角度都跟着变. 实机标定方法: 手转拨盘一整圈, 看
 * bench_dbg.loader_angle 变了多少 rad, 比值 = 2π / 该角度 */
#define DM_LOADER_REDUCTION    1.0f
#define DM_LOADER_STEP_DEG     (60.0f * DM_LOADER_REDUCTION)  // 一发对应的电机角(度)
#define DM_LOADER_STEP_RAD     (DM_LOADER_STEP_DEG * BENCH_DEG2RAD)  // 同上, rad(驱动层量纲)
#define DM_LOADER_ARRIVE_RAD   0.04f  // 到位判定(rad, 约 2.3°): 上一发走到这个误差内才放行下一发

/* 拨盘串级环: 位置环输出 rad/s, 速度环输出 N·m.
 * 4310 额定 3 N·m / 峰值 7 N·m, 拨盘先限 4 N·m, 卡弹时不至于把弹丸直接压碎;
 * 6 rad/s 对应拨盘 344°/s, 一发 60° 约 0.17s 走完, 比原来 3508 的 6000° 走 500ms 快不少.
 * 调到"走一发不冲、松手不抖"就先动这两个限幅, 再动 PID. */
#define DM_LOADER_MAX_SPEED_RPS  6.0f
#define DM_LOADER_MAX_TORQUE_NM  4.0f

/* 连发节拍(ms): 每 DM_LOADER_BURST_MS 走一发, 还要等上一发真正到位.
 * 单发和退一发靠左摇杆回中锁, 不吃这个节拍 */
#define DM_LOADER_BURST_MS       500u

/* 云台力矩换算(GM6020 反馈的 real_current 是原始值: ±16384 对应 ±3A).
 * 官方转矩常数 741 mN·m/A = 0.741 N·m/A, GM6020 无减速箱, 直驱输出轴, 不用再乘比值.
 * 满量程(3A) = 2.22 N·m; 额定 1.2 N·m 对应 1.62A */
#define GM6020_CURRENT_2_AMP    (3.0f / 16384.0f)
#define GM6020_TORQUE_CONST     0.741f

/* 左摇杆(y 通道, rocker_l1)发弹判定: 低于 DOWN 算"拨下", 回到 RELEASE 以上才允许下一次触发 */
#define STICK_DOWN_THRESHOLD    (-300)
#define STICK_RELEASE_THRESHOLD (-150)

/*================右摇杆( yaw轴 + pitch轴 ):死区+步幅=============*/
#define YAW_STICK_DEADBAND 20.0f
#define PITCH_STICK_DEADBAND 30.0f
#define YAW_STICK_STEP_DEG 0.003f
#define PITCH_STICK_STEP_DEG 0.0006f

/*==================== 摇杆归一化 ====================
 * DBUS 摇杆原始量程 ±660, 上面几个死区宏也是原始量纲。
 * BenchStickNorm() 归一化后输出 -1~1: 死区内为 0, 死区外把
 * [deadband, 660] 重新线性映射到 (0, 1], 保证推到底正好 ±1 */
#define BENCH_STICK_FULL_SCALE 660.0f

/*==================== 左摇杆向上: 退一发 ====================
 * 与发弹阈值对称: 上推 +300 触发, 回落 |x| < 150 才允许下一次 */
#define STICK_UP_THRESHOLD 300
#define STICK_UP_RELEASE_THRESHOLD 150

/*==================== 左摇杆左右: 拨盘角度微调 ====================
 * 位置式: 摇杆偏转量映射成角度偏移, 按住时拨盘按比例挪, 松手停在当前偏移。
 * 每推一次都以当前实际角重新取起点, 所以反复推不会越积越远。
 * 单位统一用"拨盘输出轴角度", robot.c 里再乘 DM_LOADER_REDUCTION 和 DEGREE_2_RAD 换成电机角。
 * 行程与发弹的 60° 无关, 只是微调这一轴自己的行程上限。 */
#define LOADER_TRIM_DEADBAND       60.0f   // 左摇杆水平原始死区(±660 量纲)
#define LOADER_TRIM_MAX_OFFSET_DEG 60.0f   // 满杆行程(拨盘 度), 嫌范围大就调小, 如 12° = 1/5 发
#define LOADER_TRIM_SLEW_DPS       60.0f   // 目标角爬升率(拨盘 度/秒), 越小越慢越柔

/*==================== 右拨杆: 云台模式 ====================
 * 上   = 回零位: 目标以 GIMBAL_MAX_RATE_DPS 限速回到 0 点, 摇杆无效
 * 中   = 摇杆控制: 右摇杆横轴 yaw、纵轴 pitch, 满杆即最大角速度
 * 下   = 手动标零: 切进来的瞬间把当前电机角度记成 0 点, 之后原地保持, 摇杆无效
 * 行程都相对"上电时的电机角度"算, 夹在 ±GIMBAL_*_LIMIT_DEG 里 */
#define GIMBAL_STATE_OFF 0   // 内部状态: 停机(上电保护/遥控掉线)
#define GIMBAL_STATE_ON  1   // 内部状态: 已使能

// ============================ 云台（ pitch轴+yaw轴 ） ============================
static Gimbal_Init_Config_s gimbal_init_config = {
    .yaw_motor_config =
        {
            .controller_param_init_config =
                {
                    .angle_PID =
                        {
                            .Kp=  2.3f,
                            .Ki = 0.0f,
                            .Kd = 0.055f,
                            // dev 的 PID_Init_Config_s 已经没有 Kf 字段(前馈改由电机设置层处理),
                            // 旧分支这里填的 Kf = 2000 只能删掉
                            .DeadBand = 0.1f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 5.0f,
                            .MaxOut = 22.0f,
                        },
                    .speed_PID =
                        {
                            .Kp= 30.0f,    //.Kp = -5500.0f,
                            .Ki= 2000.0f,   //.Ki = -70.0f,
                            .Kd = 0.0f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 12000.0f,
                            .MaxOut = 25000.0f,
                        },
                },
            .motor_type = GM6020,
            .can_init_config =
                {
                    .can_handle = &hcan1,
                    .tx_id = 5,
                },
            .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            // SPEED_FEEDFORWARD 是框架给 yaw 预留的小陀螺补偿(chassis_rotate_wz),
            // CURRENT_FEEDFORWARD 是我们加的摩擦前馈, 两个都要, 用 | 组合
            .controller_setting_init_config.feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD,
        },
    .pitch_motor_config =
        {
            .controller_param_init_config =
                {
                    .angle_PID =
                        {
                            .Kp = 2.0f,
                            .Ki = 0.0f,
                            .Kd = 0.03f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 5.0f,
                            .MaxOut = 25.0f,
                        },
                    .speed_PID =
                        {
                            .Ki=1000.0f,//.Ki = 120.0f,
                            .Kd = 0.0f,
                            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                            .IntegralLimit = 25000.0f,
                            .MaxOut = 25000.0f,
                        },
                },
            .motor_type = GM6020,
            .can_init_config =
                {
                    .can_handle = &hcan1,
                    .tx_id = 6,
                },
            .controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            // pitch 重力补偿: 用电流前馈通道, 值由 robot.c 的 BenchPitchGravityFeedforward() 每帧算
            .controller_setting_init_config.feedforward_flag = CURRENT_FEEDFORWARD,
        },
    // 注意: GyroOffset 是英雄原车的陀螺零偏标定值, 换板子或换 IMU 必须重标
    .imu_init_config = {
        .flag = 1,
        .scale = {1.0f, 1.0f, 1.0f},
        .offset_flag = 1,
        .GyroOffset = {0.00337256957f, -0.00220403657f, -0.00249944231f},
        .Yaw = 0.0f,
        .Pitch = 0.0f,
        .Roll = 0.0f,
    },
    // 重力补偿前馈系数: gimbal.c 里按 pitch_feedforward_scale * cos(pitch) 输出补偿电流.
    // 7000 是 six_wheel / sjtu 同型标准云台的起始值, 台架配重不同要重调; 填 0 = 完全没有重力补偿
    .pitch_feedforward_scale = 7000.0f,
    // 1 = 云台用电机角度闭环(不用 IMU), 台架必须置 1
    .use_motor_feedback = 1,
};

// ============================ 发射机构 ============================

//============三个摩擦轮===========
#define FRICTION_MOTOR_CONFIG(handle, id, direction) \
  ((Motor_Init_Config_s){                            \
      .controller_param_init_config =                \
          {                                          \
              .speed_PID =                           \
                  {                                  \
                      .Kp = 2.0f,                    \
                      .Ki = 0.0f,                    \
                      .Kd = 0.03f,                   \
                      .Improve = PID_Integral_Limit, \
                      .IntegralLimit = 10000.0f,     \
                      .MaxOut = 25000.0f,            \
                  },                                 \
          },                                         \
      .controller_setting_init_config =              \
          {                                          \
              .angle_feedback_source = MOTOR_FEED,   \
              .speed_feedback_source = MOTOR_FEED,   \
              .outer_loop_type = SPEED_LOOP,         \
              .close_loop_type = SPEED_LOOP,         \
              .motor_reverse_flag = direction,       \
              .feedback_reverse_flag = direction,    \
          },                                         \
      .motor_type = M3508,                           \
      .can_init_config =                             \
          {                                          \
              .can_handle = handle,                  \
              .tx_id = id,                           \
          },                                         \
  })

// ===============拨盘===============
#define LOADER_MOTOR_CONFIG(handle, id, direction)                     \
  ((Motor_Init_Config_s){                                              \
      .controller_param_init_config =                                  \
          {                                                            \
              .angle_PID =                                             \
                  {                                                    \
                      .Kp = 30.0f,                                     \
                      .Ki = 0.0f,                                      \
                      .Kd = 0.008f,                                    \
                      .MaxOut = 40000.0f,                              \
                  },                                                   \
              .speed_PID =                                             \
                  {                                                    \
                      .Kp = 2.5f,                                      \
                      .Ki = 0.0f,                                      \
                      .Kd = 0.0f,                                      \
                      .Improve = PID_Integral_Limit | PID_ErrorHandle, \
                      .IntegralLimit = 7000.0f,                        \
                      .MaxOut = 15000.0f,                              \
                  },                                                   \
          },                                                           \
      .controller_setting_init_config =                                \
          {                                                            \
              .angle_feedback_source = MOTOR_FEED,                     \
              .speed_feedback_source = MOTOR_FEED,                     \
              .outer_loop_type = ANGLE_LOOP,                           \
              .close_loop_type = SPEED_LOOP | ANGLE_LOOP,              \
              .motor_reverse_flag = direction,                         \
              .feedback_reverse_flag = direction,                      \
          },                                                           \
      .motor_type = M3508,                                             \
      .can_init_config =                                               \
          {                                                            \
              .can_handle = handle,                                    \
              .tx_id = id,                                             \
          },                                                           \
  })

// ===============拨盘: 达妙 DM-J4310 ===============
// 由 robot.c 的 BenchLoaderTask() 直接驱动(角度环 + 速度环 -> 力矩), 不再经过 shoot 组件.
// 单位: 角度 rad, 转速 rad/s, 力矩 N·m.
static Motor_Init_Config_s dm_loader_motor_config = {
    .controller_param_init_config =
        {
            .angle_PID =
                {
                    .Kp = 18.0f,  // 位置误差(rad) -> 转速目标(rad/s)
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .DeadBand = 0.0f,
                    .MaxOut = DM_LOADER_MAX_SPEED_RPS,
                },
            .speed_PID =
                {
                    .Kp = 0.6f,  // 转速误差(rad/s) -> 力矩(N·m)
                    .Ki = 0.1f,
                    .Kd = 0.0f,
                    .DeadBand = 0.0f,
                    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                    .IntegralLimit = 1.5f,  // N·m
                    .MaxOut = DM_LOADER_MAX_TORQUE_NM,
                },
        },
    .controller_setting_init_config =
        {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            // 实机发现拨盘转向反了就把下面两行都改成 REVERSE
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
    .motor_type = J4310,
    .can_init_config =
        {
            .can_handle = DM_LOADER_CAN,
            .tx_id = DM_LOADER_SLAVE_ID,
            .rx_id = DM_LOADER_MASTER_ID,
        },
};

static Shoot_Init_Config_s shoot_init_config = {
    .shoot_param =
        {
            .one_bullet_delta_angle = 60.0f,               // 一发弹丸拨盘转动的角度(度)
            .reduction_ratio_loader = 100.0f,              // 已不参与实际控制(拨盘换 4310 后由 robot.c 直接驱动), 占位电机沿用原值
            .num_per_circle = 6,                           // 拨盘一圈装载量
            .loader_direction = 1,                        // 拨盘旋转方向
            .friction_num = 3,                             // 摩擦轮数量
            .friction_speed = 25000.0f,                    // 摩擦轮目标转速(速度环量纲是°/s: 25000°/s ≈ 4167rpm)
            // 摩擦轮转速限幅: shoot.c 的 LimitFrictionSpeedAbs 会把目标夹在 [min, max] 之间,
            .friction_speed_min = 20000.0f,                // 下限(°/s)
            .friction_speed_max = 40000.0f,                // 上限(°/s), 别超过电调能到的最高转速
            .friction_coefficients = {1.0f, -1.0f, 1.10f}, // 三个摩擦轮的速度比例系数
            .deadtime_burstfire = 500,                     // 连发间隔(ms)
            .deadtime_onebullet = 700,                     // 单发间隔(ms), 台架调快一点好试手感
            .target_speed = 11.6f,                         // 目标弹速(m/s)
            .bullet_speed_deadband = 0.3f,                 // 弹速死区
            .bullet_speed_adjustment = 300.0f,             // 弹速误差修正系数
            .one_barrel_heat_value = 100,                  // 每发42mm +100 (2027规则5.1.3, 与初速无关)
            .shooter_barrel_cooling_value = 100,           // 每秒冷却100 (2027表5-16 完成三级装配/装好发射机构后)
            .shooter_barrel_heat_limit = 300,              // 热量上限300 (2027表5-16 同上)    ====目前热量系统已关闭=====
        },
    .friction_motor_config[0] = FRICTION_MOTOR_CONFIG(&hcan1, 1, MOTOR_DIRECTION_NORMAL),
    .friction_motor_config[1] = FRICTION_MOTOR_CONFIG(&hcan1, 2, MOTOR_DIRECTION_NORMAL),
    .friction_motor_config[2] = FRICTION_MOTOR_CONFIG(&hcan1, 3, MOTOR_DIRECTION_NORMAL),
    /* 拨盘已经换成 DM-J4310(见上面 dm_loader_motor_config), 这台 3508 只是占位:
     * shoot_standard 的 ShootInit()/ShootTask() 一定会初始化并每帧操作它的 loader_motor,
     * 结构体里不给配置就编不过, 所以留一份"合法但物理上不存在"的 M3508 配置.
     * 占位项挂 CAN1 id 4(0x200 组帧第 4 字节), 台架上没有这只电机, 收不到反馈 -> 守护进程
     * 判离线, 输出恒为 0, 对总线和另外三只摩擦轮没有影响.
     * robot.c 每帧都把 load_mode 拉回 LOAD_STOP, 保证不会给占位电机下发角度目标. */
    .loader_motor_config = LOADER_MOTOR_CONFIG(&hcan1, 4, MOTOR_DIRECTION_NORMAL),
};
