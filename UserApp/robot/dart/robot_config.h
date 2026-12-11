/**
 * @file robot_config.h
 * @brief dart 发射架全部硬件接线、机械参数与控制参数
 *
 * 本文件是**唯一的参数来源**: 所有数值在这里填进 DartRobot_Init_Config_s,
 * 由 robot.c 传给三个执行层组件(gimbal_dart / shoot_dart / loader_dart)。
 * 组件不认识本文件, 只认各自的 *_Init_Config_s —— 依赖方向永远是 组件 <- 机器人。
 *
 * 执行器(CAN 电机默认全部挂 hcan1; 舵机为 PWM 通道):
 *   - yaw:   M2006 x1, 角度环串级 PID(components/gimbal/gimbal_dart)
 *   - belt:  M3508 x2, 对置驱动同步带挡块, 共模/差模解耦 + 速度前馈(shoot_dart)
 *   - screw: M3508 x1, 扳机丝杆位置(决定拉簧拉伸量 = 射力, 可调)
 *   - servo: PWM 舵机 x1, 扳机发射动作(卡位角扣住 / 释放角放开), 50Hz 占空比 -> 角度
 *   - loader: PWM 舵机 x3, 装填机构(TIM1 CH2/3/4, 与扳机舵机共用 50Hz 时基), 开环角度控制
 *
 * 坐标约定(均为转子侧, 编码器在减速箱前):
 *   - 同步带: 0 = 释放方向硬限位(校准得到), 正方向 = 储能方向;
 *     行程换算: 带轮周长 ~105.62mm, 减速比 19 -> 转子角度 ≈ 行程(mm) * 64.76
 *   - 丝杆:   0 = 零位(射力最小端硬限位, 上电校准顶到), 数值越大射力越大
 *   - yaw:    0 = 开机位置
 *
 * @warning 上电使能会自动执行零位校准: 同步带顶释放方向硬限位 -> 丝杆顶射力最小端硬限位 -> 丝杆回中位。
 *          丝杆校准会移动整个扳机: 上电前务必确认已卸压(已发射完/平台未被扳机锁住、拉簧放松),
 *          否则带载顶扳机可能误释放平台。
 *          DART_LOADER_ONLY=1 时其他机构不初始化, 不会自动校准, 只有装填舵机输出默认角。
 */
#pragma once

#include "main.h"
#include "robot.h"

/* ================= 板型: 单板控制发射架 ================= */
#define ONE_BOARD
// #define CHASSIS_BOARD
// #define GIMBAL_BOARD

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) || \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error "只能定义一个板型宏: ONE_BOARD / CHASSIS_BOARD / GIMBAL_BOARD"
#endif

/* ================= 当前装配阶段: 只调试装填舵机 =================
 * 1 = 只初始化并输出装填舵机(TIM1 CH2/3/4), 同步带/丝杆/扳机舵机/yaw 全部不初始化、不运行:
 *     上电不会自动校准、电机不出力矩, 适合装舵盘/校准装填机构位置;
 * 0 = 恢复全功能(装填舵机与原有机构一起工作)。
 * 也可在编译命令里临时覆盖: -DDART_LOADER_ONLY=0 */
#ifndef DART_LOADER_ONLY
#define DART_LOADER_ONLY 1
#endif
#if DART_LOADER_ONLY
#pragma message("[dart] DART_LOADER_ONLY=1: only 3 loading servos (TIM1 CH2/3/4) are enabled")
#endif

/* ---- robot.c 调试钩子 ----
 * 1 = 保留 x/y 两个调试变量, 每周期直接给剪叉两舵机设角度(手动接管, 冻结镜像斜坡, 平台可能倾斜);
 * 0 = 关闭, 升降交回镜像控制。标定完镜像关系后请改成 0。 */
#ifndef DART_LOADER_DEBUG_JOG
#define DART_LOADER_DEBUG_JOG 1
#endif

/* ================= 本文件内取值宏(仅本文件使用, 组件看不到) =================
 * 任务周期被 4 处配置字段引用(gimbal/shoot/loader/robot), 用同一个宏填充,
 * 避免同一个常量在多处字面量漂移。 */
#define DART_TASK_DT_S 0.001f

/* ================= 唯一的参数来源 =================
 * 只读常量: 编译进 flash, 不占 RAM; 运行期不会被改写, 看参数直接看这里。 */
static const DartRobot_Init_Config_s dart_robot_init_config = {
    /* ================= 发射架 yaw(M2006) ================= */
    .gimbal = {
        .yaw_motor_config =
            {
                .motor_type = M2006,
                .can_init_config =
                    {
                        .can_handle = &hcan1,
                        .tx_id = 1,
                    },
                .controller_setting_init_config =
                    {
                        .angle_feedback_source = MOTOR_FEED,
                        .speed_feedback_source = MOTOR_FEED,
                        .outer_loop_type = ANGLE_LOOP,
                        .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                        .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                        .feedback_reverse_flag = MOTOR_DIRECTION_NORMAL,
                    },
                .controller_param_init_config =
                    {
                        .speed_PID =
                            {
                                .Kp = 2.6f,
                                .Ki = 0.9f,
                                .Kd = 0.0f,
                                .MaxOut = 10000.0f,       // M2006/C610 满量程 10000
                                .IntegralLimit = 5500.0f,
                                .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
                            },
                        .angle_PID =
                            {
                                .Kp = 12.0f,
                                .Ki = 0.0f,
                                .Kd = 0.0f,
                                .MaxOut = 400000.0f,  // = 满杆角速度 100000 dps × 4
                                .DeadBand = 0.2f,
                            },
                    },
            },
        .lead_limit_deg = 100000.0f,  // 目标角超前反馈的限幅, 防目标跑飞
        .soft_limit_deg = 400000.0f,  // 相对开机位置的软限位
        .task_dt_s = DART_TASK_DT_S,
    },

    /* ================= 发射机构(同步带 + 扳机丝杆 + 扳机舵机) ================= */
    .shoot = {
        /* ---- 同步带零位校准 ---- */
        .belt_cali = {
            .motor_config =
                {
                    {
                        .motor_type = M3508,
                        .can_init_config =
                            {
                                .can_handle = &hcan1,
                                .tx_id = 4,  // 左侧
                            },
                        .controller_setting_init_config =
                            {
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .outer_loop_type = ANGLE_LOOP,
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
                                .feedback_reverse_flag = MOTOR_DIRECTION_REVERSE,
                                .feedforward_flag = CURRENT_FEEDFORWARD,
                                /* current_feedforward_ptr 由 shoot 组件注入(指向实例内的差模偏置) */
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID =
                                    {
                                        .Kp = 1.0f,
                                        .Ki = 0.5f,
                                        .Kd = 0.0f,
                                        .MaxOut = 15000.0f,
                                        .IntegralLimit = 8000.0f,
                                        .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
                                    },
                                .angle_PID =
                                    {
                                        .Kp = 20.0f,
                                        .Ki = 0.0f,
                                        .Kd = 0.0f,
                                        .MaxOut = 54000.0f,
                                        .DeadBand = 0.5f,
                                    },
                            },
                    },
                    {
                        .motor_type = M3508,
                        .can_init_config =
                            {
                                .can_handle = &hcan1,
                                .tx_id = 2,  // 右侧
                            },
                        .controller_setting_init_config =
                            {
                                .angle_feedback_source = MOTOR_FEED,
                                .speed_feedback_source = MOTOR_FEED,
                                .outer_loop_type = ANGLE_LOOP,
                                .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                                .feedback_reverse_flag = MOTOR_DIRECTION_NORMAL,
                                .feedforward_flag = CURRENT_FEEDFORWARD,
                                /* current_feedforward_ptr 由 shoot 组件注入 */
                            },
                        .controller_param_init_config =
                            {
                                .speed_PID =
                                    {
                                        .Kp = 1.0f,
                                        .Ki = 0.5f,
                                        .Kd = 0.0f,
                                        .MaxOut = 15000.0f,
                                        .IntegralLimit = 8000.0f,
                                        .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
                                    },
                                .angle_PID =
                                    {
                                        .Kp = 20.0f,
                                        .Ki = 0.0f,
                                        .Kd = 0.0f,
                                        .MaxOut = 54000.0f,
                                        .DeadBand = 0.5f,
                                    },
                            },
                    },
                },
            .cali_speed_dps = 1500.0f,      // 顶硬限位速度 (deg/s)
            .cali_direction = (-1.0f),      // 释放方向符号(零点取这一端); 实机相反改 +1.0f
            .cali_max_out = 3000.0f,        // 校准严格限流 (M3508 满量程 16384)
            .cali_integral_limit = 2000.0f, // 校准积分限幅
            .cali_timeout_ms = 75000,       // 顶限位步超时 (ms): 最坏 ~49000°/1000°/s≈49s, ×1.5
            .backoff_deg = 320.0f,          // 顶到限位后回撤距离 = 释放位(挡块退离平台活动范围)
            .backoff_speed_dps = 1000.0f,   // 回撤限速 (deg/s, 顶死后必须慢速退开)
            .stall_speed_dps = 80.0f,       // 堵转判据: 实测速度阈值 (deg/s)
            .stall_ms = 1000,               // 堵转判据: 持续时间 (ms)
            .start_grace_ms = 500,          // 起步宽限: 进入步骤后先忽略堵转判定
        },

        /* ---- 同步带行程/限速/限流/完成判据 ---- */
        .belt_travel = {
            .charge_deg = 44000.0f,        // 储能拉拽行程(相对零点, 正=储能方向);
                                           // 实测全程 ≈49000°, 留 ~1000° 余量防顶死误报
            .pos_tol_deg = 30.0f,          // 到位容差(按两侧平均位置判) ≈0.46mm;
                                           // 校准限流下位置环稳态残差 ≈4°, 容差必须更大
            .end_tol_deg = 5000.0f,        // "拉到底"容差: 两侧顶死且离目标 < 此值 = 拉到机械末端
            .max_out = 15000.0f,           // 正常工作电流限幅
            .integral_limit = 8000.0f,     // 正常工作积分限幅(速度给定 0 时的保持力矩来源)
            .max_speed_dps = 54000.0f,     // 速度给定硬上限(共模/差模合成后再钳一次)
            .home_speed_dps = 14000.0f,    // 复位/回撤到释放位限速 (deg/s)
            .charge_speed_dps = 14000.0f,  // 储能拉拽限速 (deg/s)
            .charge_tol_deg = 150.0f,      // 储能到位容差 (deg, ≈2.3mm): 平台已被扳机锁住
            .charge_stall_speed_dps = 150.0f,  // 储能"拉到底"堵转速度阈值 (deg/s)
            .charge_stall_ms = 150,            // 储能"拉到底"堵转确认时间 (ms)
            .charge_timeout_ms = 100000,       // 储能拉到位超时 (ms) -> 故障
            .retract_timeout_ms = 100000,      // 回撤到释放位超时 (ms) -> 故障
        },

        /* ---- 同步带控制增益(实车调出来的, 不要为"静止不抖"收紧) ---- */
        .belt_control = {
            .pos_kp = 40.0f,                     // 共模位置修正 P (速度/(°))
            .sync_kp = 40.0f,                    // 差模 P (电流/°): 管位置差(张力差)偏差
            .sync_ki = 3.0f,                     // 差模 I (电流/(°·s)): 稳态张力差记忆
            .sync_ki_limit = 2000.0f,            // 差模积分限幅 (电流)
            .sync_kd_vel = 1.0f,                 // 差模阻尼 (电流/(°/s))
            .sync_torque_max = 6000.0f,           // 差模电流偏置总限幅 (电流)
            .sync_diff_lpf_tau_s = 0.008f,        // 位置差低通 (s): 抑制两机 CAN 帧不同时到达的假误差
            .sync_deadband_deg = 5.0f,            // 位置差死区 (转子度): 跨过减速箱回差/齿隙
            .integral_blend = 0.05f,              // 速度环积分互融系数(0~1/周期): 只做纯均值慢互融
            .balance_kp = 0.015f,                 // 快速均流增益 (deg/电流单位)
            .balance_lpf_tau_s = 0.02f,           // 快速均流电流差低通 (s)
            .balance_max_deg = 1000.0f,           // 快速均流项对差模误差的最大贡献 (deg)
            .tension_trim_kp = 0.3f,              // 慢外环修正速率 ((deg/s)/电流单位)
            .tension_trim_lpf_tau_s = 0.1f,       // 慢外环电流差低通时间常数 (s)
            .tension_trim_deadband = 100.0f,      // 电流差死区 (raw)
            .tension_trim_limit_deg = 2000.0f,    // trim 限幅 (deg, ≈31mm)
            .track_acc_dps2 = 200000.0f,          // 自动动作前馈加速度限幅 (°/s², ≈772mm/s²)
            .track_p_corr_dps = 800.0f,           // 自动动作位置修正 P 上限 (°/s)
            .track_ff_v0_dps = 200.0f,            // 减速曲线近端线性化速度 (°/s)
            /* ---- 储能拉拽"推块咬住滑台"关键区限速 ----
             * 推块在 8000°(相对零点)附近咬住滑台: 咬合瞬间接近撞击, 有损坏风险。
             * 该区间(±half_deg)限速到 engage_speed, 并提前 margin_deg 按减速度曲线减速。 */
            .engage_pos_deg = 8000.0f,       // 咬合位置 (deg, 相对零点)
            .engage_half_deg = 500.0f,       // 关键区半宽 (deg): 7500~8500 限速
            .engage_speed_dps = 10000.0f,    // 关键区速度上限 (deg/s, ≈154mm/s)
            .engage_margin_deg = 1000.0f,    // 提前减速余量 (deg, ≈15mm)
            /* ---- 回撤到释放位(靠近行程极限)的末段斜坡规划 ----
             * 释放位离行程硬限位只有 backoff_deg(当前 320° ≈ 4.6mm): 从储能端高速回撤时,
             * 机构/控制链滞后会让滑台冲过释放位 -> 末段提前减速 + 低速爬行。 */
            .home_approach_dist_deg = 12000.0f,    // 进入回撤末段的距离 (deg, ≈185mm)
            .home_approach_speed_dps = 12000.0f,   // 回撤末段巡航限速 (deg/s, ≈124mm/s)
            .home_approach_decel_dps2 = 800000.0f, // 回撤末段减速曲线减速度 (deg/s², ≈185mm/s²)
            .home_creep_dist_deg = 700.0f,         // 末段爬行距离 (deg, ≈6.2mm)
            .home_creep_speed_dps = 250.0f,        // 末段爬行速度 (deg/s, ≈12mm/s)
            .home_creep_taper_deg = 100.0f,        // 爬行速度线性收敛参考距离 (deg, ≈1.5mm)
            .sync_warn_deg = 200.0f,               // 两侧位置差告警阈值 (deg, 只提示不停机)
            .sync_log_min_speed_dps = 1000.0f,     // 同步状态日志速度门限 (°/s): 静止不刷屏
        },

        /* ---- 扳机丝杆(射力) ---- */
        .screw = {
            .motor_config =
                {
                    .motor_type = M3508,
                    .can_init_config =
                        {
                            .can_handle = &hcan1,
                            .tx_id = 3,
                        },
                    .controller_setting_init_config =
                        {
                            .angle_feedback_source = MOTOR_FEED,
                            .speed_feedback_source = MOTOR_FEED,
                            .outer_loop_type = ANGLE_LOOP,
                            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
                            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                            .feedback_reverse_flag = MOTOR_DIRECTION_NORMAL,
                        },
                    .controller_param_init_config =
                        {
                            .speed_PID =
                                {
                                    .Kp = 2.0f,
                                    .Ki = 0.5f,
                                    .Kd = 0.0f,
                                    .MaxOut = 6000.0f,
                                    .IntegralLimit = 2000.0f,
                                    .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
                                },
                            .angle_PID =
                                {
                                    .Kp = 80.0f,
                                    .Ki = 0.0f,
                                    .Kd = 0.0f,
                                    .MaxOut = 30000.0f,
                                    .DeadBand = 0.2f,
                                },
                        },
                },
            .pos_min_deg = 10.0f,   // 射力位置下限 (deg, 相对零位; 必须 >0, 不压在零位限位上)
            .pos_max_deg = 90.0f,   // 射力位置上限 (deg, 相对零位)
                                   // ★占位值: 用调试档点动测出可用行程后填实测值
            .pos_tol_deg = 20.0f,   // 到位容差 (deg)
            .max_out = 6000.0f,     // 正常工作电流限幅
            .integral_limit = 2000.0f,  // 正常工作积分限幅
            .max_speed_dps = 30000.0f,  // 序列内位置环输出限幅 = 最大速度
            .adj_dps = 30000.0f,    // 正常档右摇杆竖直满杆射力微调速度 (deg/s)
            .settle_timeout_ms = 2000,  // 储能前丝杆就位超时 (ms)
            /* ---- 丝杆上电零位校准(接在同步带校准之后) ---- */
            .cali_direction = (-1.0f),     // 顶零位的方向符号(零点取这一端); 实机相反改 +1.0f
            .cali_speed_dps = 20000.0f,    // 顶零位给进速度 (deg/s, 高速; 实际速度被低限流钳制)
            .cali_max_out = 2000.0f,       // 校准限流 (M3508 满量程 16384): 低限流撞限位不伤机构
            .cali_integral_limit = 800.0f,  // 校准积分限幅
            .cali_stall_speed_dps = 300.0f,  // 堵转判据: 实测速度阈值 (deg/s)
            .cali_stall_ms = 200,             // 堵转判据: 持续时间 (ms)
            .cali_move_speed_dps = 800.0f,   // 运动确认(速度判据): 先见到这个速度才允许判堵转
            .cali_move_dist_deg = 30.0f,     // 运动确认(位移判据): 累计给进超过它也算确认运动
            .cali_nomove_timeout_ms = 800,   // 起步后一直不动 -> 视为"本来就在限位上"
            .cali_verify_backoff_deg = 200.0f,  // 二次确认: 从候选零点回退的距离 (deg)
            .cali_verify_tol_deg = 50.0f,       // 二次确认: 两次堵转位置差容差 (deg)
            .cali_verify_retry_max = 2,         // 候选零点被推翻(假堵转)时最多再确认几次
            .cali_backoff_speed_dps = 3000.0f,  // 回退确认时的位置环限速 (deg/s)
            .cali_mid_speed_dps = 6000.0f,      // 回到射力中位的限速 (deg/s)
            .cali_timeout_ms = 8000,            // 校准单步超时 (ms)
            .cali_max_travel_deg = 0.0f,        // 给进行程上限 (deg); 0=不限制
        },

        /* ---- 扳机舵机(PWM 50Hz, 开环) ---- */
        .servo = {
            .htim = &htim1,
            .channel = TIM_CHANNEL_1,
            .period_s = 0.02f,
            .pulse_min_us = 500.0f,
            .pulse_max_us = 2500.0f,
            .angle_min_deg = 0.0f,
            .angle_max_deg = 270.0f,  // 实车 270° 舵机; 180° 舵机改 180
            .catch_deg = 145.0f,      // 卡位角: 扣住发射平台(待发/上电默认)
            .release_deg = 70.0f,     // 释放角: 放开发射平台
            .adj_dps = 60.0f,         // 调试档舵机角度增量速度 (deg/s)
            .settle_ms = 1000,        // 舵机动作等待时间 (ms, 开环无反馈)
            .fire_dwell_ms = 300,     // 发射时释放角额外保持时间 (ms)
        },

        /* ---- 调试档点动 ---- */
        .jog = {
            .belt_max_speed_dps = 54000.0f,    // 同步带点动满杆速率 = 电机速度上限
            .screw_max_speed_dps = 50000.0f,  // 丝杆点动满杆速度 (deg/s)
            .screw_kp = 30.0f,                 // 丝杆点动跟踪 P(速度前馈 + P)
            .belt_sync_speed_dps = 300.0f,     // 摇杆回中后的两侧偏差收敛限速 (deg/s)
            .belt_sync_warn_deg = 200.0f,      // 点动偏差告警阈值(相对进入点动时的基准)
            .belt_max_err_deg = 500.0f,        // 同步带目标超前实测上限: 超过暂停积分(不跑飞)
            .screw_max_err_deg = 200.0f,       // 丝杆目标超前实测上限: 超过暂停积分
            .screw_hold_speed_dps = 500.0f,    // 丝杆松手后收敛到虚拟目标的限速 (deg/s)
            .log_period_ms = 500,              // 调试档状态日志周期 (ms)
        },

        .task_dt_s = DART_TASK_DT_S,
        .sync_warn_period_ms = 1000,  // 同步偏差/同步状态日志的最小打印间隔 (ms)
    },

    /* ================= 装填机构(剪叉升降 + 储存轨道挡块) ================= */
    .loader = {
        .pwm = {
            .htim = &htim1,
            .channels = {TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4},  // 顺序即 DartLoaderServo_e
            .period_s = 0.02f,  // 50Hz (s), 与扳机舵机一致(同 TIM 需 PSC/ARR 完全一致)
            .pulse_min_us = 500.0f,
            .pulse_max_us = 2500.0f,
            .angle_min_deg = 0.0f,
            .angle_max_deg = 270.0f,
            .init_deg = 135.0f,  // 装配对位角(对舵盘用, deg)
        },
        /* ---- 剪叉升降(水平对置): 唯一状态量是"相对水平位的偏移量 delta" ---- */
        .lift = {
            .center_deg = 135.0f,    // 平台水平位(两侧同角, 舵盘安装位)
            .dir = {+1.0f, -1.0f},   // ★待标定: delta 增大时 CH2/CH3 的转向(对置另一侧)
            .trim_deg = {0.0f, 0.0f},  // ★待标定: 不对称修正(等量镜像仍不水平时填)
            .up_delta_deg = 0.0f,    // ★待标定: 储存轨道高度对应的 delta
            .down_delta_deg = 0.0f,  // ★待标定: 发射轨道高度对应的 delta
            .delta_max_deg = 0.0f,   // ★待标定: |delta| 机械上限; 0 = 未标定(只按舵机 0~270° 兜底)
            .rate_dps = 60.0f,       // delta 斜坡速率 (deg/s): 斜坡必须作用在 delta 上两侧才同步
            .settle_ms = 300,        // 升降到位稳定时间 (ms, 开环舵机自身滞后)
            .eps_deg = 0.5f,         // delta 到位判据 (deg)
        },
        /* ---- 储存轨道挡块(TIM1_CH4, 与升降相互独立) ---- */
        .stopper = {
            .lock_deg = 135.0f,   // ★待标定: 锁止角(挡住再下一发)
            .open_deg = 135.0f,   // ★待标定: 放行角(只放一发)
            .rate_dps = 300.0f,   // 挡块斜坡速率 (deg/s, 放行后要迅速回锁)
            .settle_ms = 150,     // 挡块到位稳定时间 (ms)
            .eps_deg = 0.5f,      // 挡块到位判据 (deg)
        },
        /* ---- 上电姿态 ----
         * true = 安全姿态(过渡台在储存轨道高度 UP + 挡块锁止 LOCK);
         * false = 装配对位(三路同一角度 pwm.init_deg, 升降/挡块斜坡都不走)。
         * 占位参数下(UP_DELTA=0, LOCK=135°)两者输出完全一致, 都是 135°。 */
        .safe_pose_enable = true,
        .task_dt_s = DART_TASK_DT_S,
    },

    /* ================= 遥控器与输入映射 =================
     * DR16 操作映射(侧边拨轮已弃用):
     *   左摇杆水平 = yaw; 左摇杆竖直 = 调试档同步带点动(上推=储能方向)
     *   右摇杆竖直 = 扳机丝杆(正常档=射力微调, 调试档=点动); 右摇杆水平 = 调试档舵机角度增量
     *   右开关: 下=安全停机, 中=使能(首次自动校准), 上=使能+调试点动(不自动校准)
     *   左开关: 下=待机, 中(上升沿)=储能(故障/未校准=重新校准), 上(上升沿)=发射(须经中档) */
#ifdef STM32H723XX
    .rc_uart = &huart5,
#else
    .rc_uart = &huart3,
#endif
    .rc_deadzone = 20,     // 摇杆死区
    .rc_stick_full = 660,  // 摇杆满行程
    .yaw_rate_full_scale_dps = 100000.0f,  // 满杆 yaw 角速度 (deg/s)

    .task_dt_s = DART_TASK_DT_S,
};
