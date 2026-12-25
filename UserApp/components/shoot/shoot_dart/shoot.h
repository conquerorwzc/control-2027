/**
 * @file shoot.h
 * @brief dart 发射机构(shoot_dart): 2xM3508 同步带 + 1xM3508 扳机丝杆 + 1xPWM 舵机
 *
 * 执行器(发射架 yaw 在 components/gimbal/gimbal_dart, 本模块不涉及):
 *   - 同步带(M3508 x2): 对置驱动挡块, 把发射平台向后拉(储能)/复位(释放), 两侧严格同步;
 *   - 扳机丝杆(M3508): 扳机整体位置, 决定卡住平台时拉簧的拉伸量(射力, 可调);
 *   - 扳机舵机(PWM 50Hz, 开环): 卡位角扣住发射平台 / 释放角放开发射。
 *
 * 流程: 上电使能 -> 自动校准(同步带顶释放方向硬限位记零点 -> 回撤到释放位
 *                       -> 丝杆低限流高速顶射力最小端硬限位记零点 -> 丝杆回射力中位)
 *       -> 储能(丝杆到射力位 -> 双带拉平台 -> 回撤到释放位) -> 发射(舵机释放 -> 回卡位)。
 *
 * 丝杆零点(zero_offset)由校准得到, 之后 screw.pos_deg 是"相对零位的射力位置"(越大射力越大),
 * 跨上电绝对可重复; 零点无效时丝杆只做速度环抱死, 禁止位置闭环(目标无意义)。
 *
 * 蜂鸣器提示由本模块直接调用 dart_buzzer; 遥控失联/调试档/使能沿等机器人级提示由 robot.c 调用。
 *
 * 实例字段按子组件分层: belt(同步带) / screw(丝杆) / servo(舵机) / cali / charge / fire / debug(调试档点动),
 * 顶层的 state/enabled/is_calibrated 等是整机状态机字段。
 *
 * 分层约定(与 components/gimbal/gimbal_standard 同一写法):
 *   - 本组件**不认识** robot_config.h, 所有数值由机器人层通过 ShootDart_Init_Config_s 传入;
 *   - **配置只在初始化时用一次**: Init 把需要的参数分发到各子机构(belt/screw/servo/debug)的字段,
 *     电机/PWM/PID 配置用完即弃, 实例里不留任何配置副本 —— 避免多一层"中转"结构, 看参数直接去 robot_config.h;
 *   - 派生量(同步带释放位 home_deg / 丝杆射力中位 pos_mid_deg)由组件在 Init 时算出并存入实例。
 */
#pragma once

#include "bsp_pwm.h"
#include "dji_motor.h"
#include <stdbool.h>
#include <stdint.h>

/* ================= 初始化配置(由机器人层填写) ================= */

/**
 * @brief 同步带零位校准参数(顶释放方向硬限位 -> 记零点 -> 回撤到释放位)
 */
typedef struct {
  Motor_Init_Config_s motor_config[2];  // [0]左 [1]右: 电机配置(电流前馈指针由组件注入)
  float cali_speed_dps;                 // 顶硬限位给进速度 (deg/s)
  float cali_direction;                 // 释放方向符号(零点取这一端): -1.0 / +1.0
  float cali_max_out;                   // 校准严格限流 (raw, M3508 满量程 16384)
  float cali_integral_limit;            // 校准积分限幅(给定 0 时保持力矩只来自积分)
  uint32_t cali_timeout_ms;             // 顶限位步超时 (ms)
  float backoff_deg;                    // 顶到限位后回撤距离 (deg) —— 释放位由此定义
  float backoff_speed_dps;              // 回撤限速 (deg/s): 顶死后必须慢速退开
  float stall_speed_dps;                // 堵转判据: 实测速度阈值 (deg/s)
  uint32_t stall_ms;                    // 堵转判据: 持续时间 (ms)
  uint32_t start_grace_ms;              // 起步宽限 (ms): 进入步骤后先忽略堵转判定
} DartBelt_Calibration_Init_Config_s;

/**
 * @brief 同步带行程/限速/限流/完成判据
 */
typedef struct {
  float charge_deg;              // 储能拉拽行程 (deg, 相对零点)
  float pos_tol_deg;             // 到位容差 (deg, 按两侧平均位置判)
  float end_tol_deg;             // "拉到底"容差 (deg): 顶死且离目标小于它 = 正常完成
  float max_out;                 // 正常工作电流限幅 (raw)
  float integral_limit;          // 正常工作积分限幅
  float max_speed_dps;           // 速度给定硬上限 (deg/s)
  float home_speed_dps;          // 复位/回撤到释放位限速 (deg/s)
  float charge_speed_dps;        // 储能拉拽限速 (deg/s)
  float charge_tol_deg;          // 储能到位容差 (deg)
  float charge_stall_speed_dps;  // 储能"拉到底"堵转速度阈值 (deg/s)
  uint32_t charge_stall_ms;      // 储能"拉到底"堵转确认时间 (ms)
  uint32_t charge_timeout_ms;    // 储能超时 (ms) -> 故障
  uint32_t retract_timeout_ms;   // 回撤到释放位超时 (ms) -> 故障
} DartBelt_Travel_Init_Config_s;

/**
 * @brief 同步带控制参数: 共模/差模/均流/均张力 + 速度规划 + 咬合区限速 + 回撤末段斜坡
 */
typedef struct {
  /* 共模位置修正 */
  float pos_kp;  // 共模位置修正 P (速度/(°))
  /* 差模(张力差)环 */
  float sync_kp;              // 差模 P (电流/°)
  float sync_ki;              // 差模 I (电流/(°·s))
  float sync_ki_limit;        // 差模积分限幅 (电流)
  float sync_kd_vel;          // 差模阻尼 (电流/(°/s))
  float sync_torque_max;      // 差模电流偏置总限幅 (电流)
  float sync_diff_lpf_tau_s;  // 位置差低通时间常数 (s)
  float sync_deadband_deg;    // 位置差死区 (转子度)
  float integral_blend;       // 速度环积分互融系数(0~1/周期)
  /* 快速均流 + 慢外环均张力 */
  float balance_kp;              // 快速均流增益 (deg/电流单位)
  float balance_lpf_tau_s;       // 快速均流电流差低通 (s)
  float balance_max_deg;         // 快速均流项对差模误差的最大贡献 (deg)
  float tension_trim_kp;         // 慢外环修正速率 ((deg/s)/电流单位)
  float tension_trim_lpf_tau_s;  // 慢外环电流差低通 (s)
  float tension_trim_deadband;   // 电流差死区 (raw)
  float tension_trim_limit_deg;  // trim 限幅 (deg)
  /* 速度规划(前馈) */
  float track_acc_dps2;    // 自动动作前馈加速度限幅 (deg/s²)
  float track_p_corr_dps;  // 自动动作位置修正 P 上限 (deg/s)
  float track_ff_v0_dps;   // 减速曲线近端线性化速度 (deg/s)
  /* 咬合区限速(推块咬住滑台的区间) */
  float engage_pos_deg;     // 咬合位置 (deg, 相对零点)
  float engage_half_deg;    // 关键区半宽 (deg)
  float engage_speed_dps;   // 关键区速度上限 (deg/s)
  float engage_margin_deg;  // 提前减速余量 (deg)
  /* 储能拉拽末段限速 */
  float charge_end_speed_dps;      // 拉拽末段限速 (deg/s)
  float charge_end_dist_deg;       // 拉拽末段长度 (deg): 距 charge_deg 前这么远内限速
  /* 回撤起始段限速 + 末段斜坡 */
  float home_start_speed_dps;      // 回撤起始段限速 (deg/s): 刚从储能端回撤时
  float home_start_dist_deg;       // 回撤起始段长度 (deg): 距 charge_deg 前这么远内限速
  float home_approach_dist_deg;    // 进入回撤末段的距离 (deg)
  float home_approach_speed_dps;   // 回撤末段巡航限速 (deg/s)
  float home_approach_decel_dps2;  // 回撤末段减速曲线减速度 (deg/s²)
  float home_creep_dist_deg;       // 末段爬行距离 (deg)
  float home_creep_speed_dps;      // 末段爬行速度 (deg/s)
  float home_creep_taper_deg;      // 爬行速度线性收敛参考距离 (deg)
  /* 监控 */
  float sync_warn_deg;           // 两侧位置差告警阈值 (deg)
  float sync_log_min_speed_dps;  // 同步状态日志速度门限 (deg/s)
} DartBelt_Control_Init_Config_s;

/**
 * @brief 扳机丝杆: 位置(射力) + 零位校准
 */
typedef struct {
  Motor_Init_Config_s motor_config;  // M3508 电机配置
  float pos_min_deg;                 // 射力位置下限 (deg, 相对零位)
  float pos_max_deg;                 // 射力位置上限 (deg, 相对零位)
  float pos_tol_deg;                 // 到位容差 (deg)
  float max_out;                     // 正常工作电流限幅
  float integral_limit;              // 正常工作积分限幅
  float max_speed_dps;               // 序列内位置环输出限幅 = 最大速度
  float adj_dps;                     // 射力微调速度 (deg/s)
  uint32_t settle_timeout_ms;        // 储能前丝杆就位超时 (ms)
  /* 零位校准 */
  float cali_direction;             // 顶零位方向符号(零点取这一端)
  float cali_speed_dps;             // 顶零位给进速度 (deg/s, 高速; 实际被低限流钳制)
  float cali_max_out;               // 校准限流 (raw)
  float cali_integral_limit;        // 校准积分限幅
  float cali_stall_speed_dps;       // 堵转速度阈值 (deg/s)
  uint32_t cali_stall_ms;           // 堵转持续时间 (ms)
  float cali_move_speed_dps;        // 运动确认(速度判据) (deg/s)
  float cali_move_dist_deg;         // 运动确认(位移判据) (deg)
  uint32_t cali_nomove_timeout_ms;  // 起步后一直不动 -> 视为本来就在限位上 (ms)
  float cali_verify_backoff_deg;    // 二次确认回退距离 (deg)
  float cali_verify_tol_deg;        // 两次堵转位置差容差 (deg)
  uint32_t cali_verify_retry_max;   // 候选零点被推翻时最多再确认几次
  float cali_backoff_speed_dps;     // 回退确认时的位置环限速 (deg/s)
  float cali_mid_speed_dps;         // 回到射力中位的限速 (deg/s)
  uint32_t cali_timeout_ms;         // 校准单步超时 (ms)
  float cali_max_travel_deg;        // 给进行程上限 (deg); 0 = 不限制
} DartScrew_Init_Config_s;

/**
 * @brief 扳机舵机(PWM, 开环): 卡位角扣住平台 / 释放角放开
 */
typedef struct {
  TIM_HandleTypeDef* htim;  // PWM 定时器
  uint32_t channel;         // PWM 通道
  float period_s;           // PWM 周期 (s): 50Hz
  float pulse_min_us;       // 角度下限对应脉宽 (us)
  float pulse_max_us;       // 角度上限对应脉宽 (us)
  float angle_min_deg;      // 舵机机械角度下限 (deg)
  float angle_max_deg;      // 舵机机械角度上限 (deg)
  float catch_deg;          // 卡位角: 扣住发射平台(待发/上电默认)
  float release_deg;        // 释放角: 放开发射平台
  float adj_dps;            // 调试档舵机角度增量速度 (deg/s)
  uint32_t settle_ms;       // 舵机动作等待时间 (ms, 开环无反馈)
  uint32_t fire_dwell_ms;   // 发射时释放角额外保持时间 (ms)
} DartServo_Init_Config_s;

/**
 * @brief 调试档点动(摇杆给速率 -> 虚拟位置目标)
 */
typedef struct {
  float belt_max_speed_dps;    // 同步带点动满杆速率 (deg/s)
  float screw_max_speed_dps;   // 丝杆点动满杆速度 (deg/s)
  float screw_kp;              // 丝杆点动跟踪 P
  float belt_sync_speed_dps;   // 摇杆回中后的两侧偏差收敛限速 (deg/s)
  float belt_sync_warn_deg;    // 点动偏差告警阈值 (deg)
  float belt_max_err_deg;      // 同步带目标超前实测上限 (deg)
  float screw_max_err_deg;     // 丝杆目标超前实测上限 (deg)
  float screw_hold_speed_dps;  // 丝杆松手后收敛到虚拟目标的限速 (deg/s)
  uint32_t log_period_ms;      // 调试档状态日志周期 (ms)
} DartJog_Init_Config_s;

/**
 * @brief shoot_dart 初始化配置(由机器人层填写)
 */
typedef struct {
  DartBelt_Calibration_Init_Config_s belt_cali;  // 同步带零位校准
  DartBelt_Travel_Init_Config_s belt_travel;     // 同步带行程/限速/判据
  DartBelt_Control_Init_Config_s belt_control;   // 同步带控制增益
  DartScrew_Init_Config_s screw;                 // 扳机丝杆
  DartServo_Init_Config_s servo;                 // 扳机舵机
  DartJog_Init_Config_s jog;                     // 调试档点动
  float task_dt_s;                               // 标称任务周期 (s)
  uint32_t sync_warn_period_ms;                  // 同步偏差日志最小打印间隔 (ms)
} ShootDart_Init_Config_s;

/* 发射机构状态 */
typedef enum {
  DART_STATE_IDLE = 0,     // 待机: 挡块在释放位, 扳机在卡位, 未储能(或刚发射完)
  DART_STATE_CALIBRATING,  // 释放方向零位校准中
  DART_STATE_CHARGING,     // 储能序列中
  DART_STATE_READY,        // 储能完成, 等待发射
  DART_STATE_FIRING,       // 发射序列中
  DART_STATE_FAULT,        // 故障(超时/异常), 保持位置等重新校准
} Dart_State_e;

/* 上层命令 */
typedef enum {
  DART_CMD_NONE = 0,
  DART_CMD_CALIBRATE,  // 重新执行零位校准(故障恢复/手动重校)
  DART_CMD_CHARGE,     // 储能
  DART_CMD_FIRE,       // 发射
} Dart_Cmd_e;

/* 校准子步骤: 同步带(顶限位记零点 -> 回撤到释放位) -> 丝杆(顶零位 -> 回退确认 -> 再顶确认 -> 回中位) */
typedef enum {
  CALI_STEP_BELT_DRIVE_TO_STOP = 0,
  CALI_STEP_BELT_BACKOFF,
  CALI_STEP_SCREW_DRIVE_TO_STOP,   // 低限流高速顶零位(射力最小端硬限位), 记候选零点
  CALI_STEP_SCREW_VERIFY_BACKOFF,  // 从候选零点回退一小段(准备二次确认)
  CALI_STEP_SCREW_VERIFY_DRIVE,    // 再顶一次: 两次堵转位置一致才认零点
  CALI_STEP_SCREW_TO_MID,          // 位置环回到射力中位, 到位即校准完成
} Dart_Cali_Step_e;

/* 丝杆校准"顶零位"给进步的结果(只判状态, 状态机由调用方推进) */
typedef enum {
  SCREW_DRIVE_MOVING = 0,   // 还在给进
  SCREW_DRIVE_STALLED,      // 堵转(可作为候选零点)
  SCREW_DRIVE_NO_MOTION,    // 起步后一直不动(可能本来就在限位上, 也可能卡死)
  SCREW_DRIVE_OVER_TRAVEL,  // 给进行程超出行程上限
  SCREW_DRIVE_TIMEOUT,      // 单步超时
} Screw_Drive_Result_e;

/* 储能子步骤 */
typedef enum {
  CHARGE_STEP_PREP_SCREW = 0,  // 丝杆先到射力位置(拉伸量决定射力)
  CHARGE_STEP_DRIVE,           // 双带把平台向后拉指定行程(扳机单向通道, 不堵转)
  CHARGE_STEP_RETRACT,         // 回撤到释放位(挡块脱离平台活动范围)
} Dart_Charge_Step_e;

/* 发射子步骤(舵机开环, 按时间推进) */
typedef enum {
  FIRE_STEP_RELEASE = 0,  // 舵机到释放角
  FIRE_STEP_DWELL,        // 释放角保持
  FIRE_STEP_RESET,        // 舵机回卡位角
} Dart_Fire_Step_e;

/* 堵转检测器: 实测角速度持续低于阈值即判定堵转(调用侧负责起步宽限)
 * @note 不用 PID 的 PI_ErrorHandle 堵转标志位: 它置位后需手动清, 会把已过去的堵转带进后续阶段 */
typedef struct {
  bool tracking;
  uint32_t start_ms;
} StallDetector_s;

/* ================= 子组件 ================= */

/* 同步带(2xM3508): 共模/差模解耦 + 速度前馈; 两侧位置差 θ0−θ1 ∝ 两侧皮带张力差 */
typedef struct {
  DJIMotorInstance* motor[2];  // [0]左 [1]右
  PIDInstance common_pid;      // 共模位置环: 两侧平均位置 -> 速度给定(纯 P)
  float zero_offset[2];        // 释放方向硬限位处的 total_angle(校准得到)
  float home_deg;              // 释放位 (deg, 相对零点): 由 cfg 的 backoff_deg 派生, Init 时算出
  float pos_rel[2];            // 两侧相对零点的位置(deg): 0=释放方向硬限位, 校准后每周期更新
  bool zero_valid;             // 零点是否有效(有效才允许位置闭环)
  float common_ref;            // 共模目标(两侧平均位置, total_angle 坐标)
  float diff_base;             // 位置差标定基准 = 两零点之差(校准得到的"两侧应有位置差")
  float diff_ref;              // 位置差实际目标 = diff_base + tension_trim
  float tension_trim;          // 均张力慢外环修正(deg): 用两侧电流差微调位置差目标, 让出力一致
  float i_diff_filt;           // 两侧电流差低通值(raw): 均张力外环的输入
  float i_diff_fast;           // 两侧电流差快速低通(raw): 快速均流项(毫秒级)的输入
  float balance_deg;           // 快速均流项折合的等效位置差误差(deg), 日志用
  float pos_diff;              // 两侧位置差(低通后, ∝ 两侧张力差)
  float sync_i;                // 差模积分(独立记忆, 不受速度环积分限幅影响)
  float sync_u;                // 差模输出(电流偏置): 机0 前馈 −u / 机1 +u
  float add_current[2];        // 电流前馈(电机配置的 current_feedforward_ptr 指向这里)
  float ff_dps;                // 自动动作速度规划状态(加速度限幅后的前馈速度)
  float v_ff_dps;              // 本周期前馈(点动=摇杆速率, 自动动作=规划器输出)
  float v_common_dps;          // 本周期共模速度给定(前馈+P, 已限幅), 供日志用
  float hold_pos;              // 故障保持目标(逻辑坐标)
  StallDetector_s stall[2];    // 堵转检测器(速度阈值判据)
  bool stalled[2];             // 顶限位记录(两侧都置位才算找到零点)
  uint32_t sync_warn_ms;       // 同步偏差告警限频
  uint32_t sync_log_ms;        // 同步状态日志限频

  /* ---- 运行期参数(Init 时从配置分发到本结构, 不留配置副本) ---- */
  /* 行程/限速/限流/判据 */
  float charge_deg;              // 储能拉拽行程 (deg, 相对零点)
  float pos_tol_deg;             // 到位容差 (deg)
  float end_tol_deg;             // "拉到底"容差 (deg)
  float charge_tol_deg;          // 储能到位容差 (deg)
  float max_out;                 // 正常工作电流限幅 (raw)
  float integral_limit;          // 正常工作积分限幅
  float max_speed_dps;           // 速度给定硬上限 (deg/s)
  float home_speed_dps;          // 复位/回撤到释放位限速 (deg/s)
  float charge_speed_dps;        // 储能拉拽限速 (deg/s)
  float charge_stall_speed_dps;  // 储能"拉到底"堵转速度阈值 (deg/s)
  uint32_t charge_stall_ms;      // 储能"拉到底"堵转确认时间 (ms)
  uint32_t charge_timeout_ms;    // 储能超时 (ms) -> 故障
  uint32_t retract_timeout_ms;   // 回撤到释放位超时 (ms) -> 故障
  /* 控制增益 */
  float pos_kp;                  // 共模位置修正 P (速度/(°))
  float sync_kp;                 // 差模 P (电流/°)
  float sync_ki;                 // 差模 I (电流/(°·s))
  float sync_ki_limit;           // 差模积分限幅 (电流)
  float sync_kd_vel;             // 差模阻尼 (电流/(°/s))
  float sync_torque_max;         // 差模电流偏置总限幅 (电流)
  float sync_diff_lpf_tau_s;     // 位置差低通时间常数 (s)
  float sync_deadband_deg;       // 位置差死区 (转子度)
  float integral_blend;          // 速度环积分互融系数(0~1/周期)
  float balance_kp;              // 快速均流增益 (deg/电流单位)
  float balance_lpf_tau_s;       // 快速均流电流差低通 (s)
  float balance_max_deg;         // 快速均流项对差模误差的最大贡献 (deg)
  float tension_trim_kp;         // 慢外环修正速率 ((deg/s)/电流单位)
  float tension_trim_lpf_tau_s;  // 慢外环电流差低通 (s)
  float tension_trim_deadband;   // 电流差死区 (raw)
  float tension_trim_limit_deg;  // trim 限幅 (deg)
  float track_acc_dps2;          // 自动动作前馈加速度限幅 (deg/s²)
  float track_p_corr_dps;        // 自动动作位置修正 P 上限 (deg/s)
  float track_ff_v0_dps;         // 减速曲线近端线性化速度 (deg/s)
  /* 咬合区限速 */
  float engage_pos_deg;     // 咬合位置 (deg, 相对零点)
  float engage_half_deg;    // 关键区半宽 (deg)
  float engage_speed_dps;   // 关键区速度上限 (deg/s)
  float engage_margin_deg;  // 提前减速余量 (deg)
  /* 储能拉拽末段限速 */
  float charge_end_speed_dps;      // 拉拽末段限速 (deg/s)
  float charge_end_dist_deg;       // 拉拽末段长度 (deg): 距 charge_deg 前这么远内限速
  /* 回撤起始段限速 + 末段斜坡 */
  float home_start_speed_dps;      // 回撤起始段限速 (deg/s): 刚从储能端回撤时
  float home_start_dist_deg;       // 回撤起始段长度 (deg): 距 charge_deg 前这么远内限速
  float home_approach_dist_deg;    // 进入回撤末段的距离 (deg)
  float home_approach_speed_dps;   // 回撤末段巡航限速 (deg/s)
  float home_approach_decel_dps2;  // 回撤末段减速曲线减速度 (deg/s²)
  float home_creep_dist_deg;       // 末段爬行距离 (deg)
  float home_creep_speed_dps;      // 末段爬行速度 (deg/s)
  float home_creep_taper_deg;      // 爬行速度线性收敛参考距离 (deg)
  /* 零位校准 */
  float cali_speed_dps;       // 顶硬限位给进速度 (deg/s)
  float cali_direction;       // 释放方向符号(零点取这一端)
  float cali_max_out;         // 校准严格限流 (raw)
  float cali_integral_limit;  // 校准积分限幅
  uint32_t cali_timeout_ms;   // 顶限位步超时 (ms)
  float backoff_deg;          // 顶到限位后回撤距离 (deg)
  float backoff_speed_dps;    // 回撤限速 (deg/s)
  float stall_speed_dps;      // 堵转判据: 实测速度阈值 (deg/s)
  uint32_t stall_ms;          // 堵转判据: 持续时间 (ms)
  uint32_t start_grace_ms;    // 起步宽限 (ms)
  /* 监控 */
  float sync_warn_deg;           // 两侧位置差告警阈值 (deg)
  float sync_log_min_speed_dps;  // 同步状态日志速度门限 (deg/s)
} DartBelt_t;

/* 扳机丝杆(M3508): 扳机整体位置 -> 拉簧拉伸量 = 射力
 * 坐标: pos_deg = 距零位(射力最小端硬限位)的距离, 数值越大射力越大;
 *       零位由上电校准顶限位得到(zero_offset), 校准后 pos_deg 跨上电绝对可重复。 */
typedef struct {
  DJIMotorInstance* motor;  // M3508
  float pos_deg;            // 射力位置(相对零位, 越大射力越大)
  float pos_mid_deg;        // 射力中位 (deg, 相对零位): 由 cfg 的 (pos_min+pos_max)/2 派生, Init 时算出
  float zero_offset;        // 零位(射力最小端硬限位)处的 total_angle
  bool zero_valid;          // 零点是否有效(无效时只允许速度环抱死, 禁止位置闭环)
  StallDetector_s stall;    // 校准堵转检测器(速度阈值判据)
  bool moved;               // 给进"运动确认": 见过足够速度/位移才允许判堵转
  float travel_start;       // 本步给进起点 total_angle(算行程与超程保护)
  float cand_zero;          // 第一次堵转记录的候选零点(二次确认用)
  uint32_t warn_ms;         // 告警日志限频

  /* ---- 运行期参数(Init 时从配置分发到本结构) ---- */
  float pos_min_deg;           // 射力位置下限 (deg, 相对零位)
  float pos_max_deg;           // 射力位置上限 (deg, 相对零位)
  float pos_tol_deg;           // 到位容差 (deg)
  float max_out;               // 正常工作电流限幅
  float integral_limit;        // 正常工作积分限幅
  float max_speed_dps;         // 序列内位置环输出限幅 = 最大速度
  float adj_dps;               // 射力微调速度 (deg/s)
  uint32_t settle_timeout_ms;  // 储能前丝杆就位超时 (ms)
  /* 零位校准 */
  float cali_direction;             // 顶零位方向符号(零点取这一端)
  float cali_speed_dps;             // 顶零位给进速度 (deg/s)
  float cali_max_out;               // 校准限流 (raw)
  float cali_integral_limit;        // 校准积分限幅
  float cali_stall_speed_dps;       // 堵转速度阈值 (deg/s)
  uint32_t cali_stall_ms;           // 堵转持续时间 (ms)
  float cali_move_speed_dps;        // 运动确认(速度判据) (deg/s)
  float cali_move_dist_deg;         // 运动确认(位移判据) (deg)
  uint32_t cali_nomove_timeout_ms;  // 起步后一直不动 -> 视为本来就在限位上 (ms)
  float cali_verify_backoff_deg;    // 二次确认回退距离 (deg)
  float cali_verify_tol_deg;        // 两次堵转位置差容差 (deg)
  uint32_t cali_verify_retry_max;   // 候选零点被推翻时最多再确认几次
  float cali_backoff_speed_dps;     // 回退确认时的位置环限速 (deg/s)
  float cali_mid_speed_dps;         // 回到射力中位的限速 (deg/s)
  uint32_t cali_timeout_ms;         // 校准单步超时 (ms)
  float cali_max_travel_deg;        // 给进行程上限 (deg); 0 = 不限制
} DartScrew_t;

/* 扳机舵机(PWM, 开环): 卡位角扣住平台 / 释放角放开 */
typedef struct {
  PWMInstance* pwm;  // PWM 通道句柄
  float angle_deg;   // 当前目标角

  /* ---- 运行期参数(Init 时从配置分发到本结构) ---- */
  float pulse_min_us;      // 角度下限对应脉宽 (us)
  float pulse_max_us;      // 角度上限对应脉宽 (us)
  float angle_min_deg;     // 舵机机械角度下限 (deg)
  float angle_max_deg;     // 舵机机械角度上限 (deg)
  float period_s;          // PWM 周期 (s)
  float catch_deg;         // 卡位角: 扣住发射平台(待发/上电默认)
  float release_deg;       // 释放角: 放开发射平台
  float adj_dps;           // 调试档舵机角度增量速度 (deg/s)
  uint32_t settle_ms;      // 舵机动作等待时间 (ms, 开环无反馈)
  uint32_t fire_dwell_ms;  // 发射时释放角额外保持时间 (ms)
} DartServo_t;

/* 同步带位置移动类型: 决定共模速度前馈用哪种规划 */
typedef enum {
  BELT_MOVE_NORMAL = 0,  // 普通移动: 正常梯形规划
  BELT_MOVE_HOME,        // 回撤到释放位: 末段提前减速 + 低速爬行
  BELT_MOVE_CHARGE,      // 储能方向拉拽: 经过咬合区时限速
} Dart_Belt_Move_e;

/* 校准流程(同步带 + 丝杆) */
typedef struct {
  Dart_Cali_Step_e step;  // 当前子步骤
  uint32_t start_ms;      // 顶限位步起始时刻(超时判据)
  uint32_t log_ms;        // 进度日志限频
  uint8_t verify_retry;   // 丝杆候选零点被推翻(假堵转)的重试次数
} DartCali_t;

/* 储能流程 */
typedef struct {
  Dart_Charge_Step_e step;  // 当前子步骤
} DartCharge_t;

/* 发射流程(舵机开环, 按时间推进) */
typedef struct {
  Dart_Fire_Step_e step;  // 当前子步骤
} DartFire_t;

/* 调试档点动(右开关上档): 摇杆给速率 -> 虚拟位置目标, 同步带/丝杆各一套 */
typedef struct {
  bool enabled;           // 是否处于调试点动
  float belt_speed_dps;   // 同步带点动速率(摇杆缩放)
  float screw_speed_dps;  // 丝杆点动速率(摇杆缩放)
  float belt_target;      // 同步带虚拟位置目标(两侧共用)
  float screw_target;     // 丝杆虚拟位置目标
  float belt_diff_base;   // 进入点动时的两侧位置差基准
  bool belt_synced;       // 本次点动是否已把目标同步到实际位置
  bool screw_synced;      // 同上(丝杆)
  float belt_rate_last;   // 上周期速率(松手沿检测)
  float screw_rate_last;  // 同上(丝杆)
  uint32_t log_ms;        // 状态日志限频

  /* ---- 运行期参数(Init 时从配置分发到本结构) ---- */
  float belt_max_speed_dps;    // 同步带点动满杆速率 (deg/s)
  float screw_max_speed_dps;   // 丝杆点动满杆速度 (deg/s)
  float screw_kp;              // 丝杆点动跟踪 P
  float belt_sync_speed_dps;   // 摇杆回中后的两侧偏差收敛限速 (deg/s)
  float belt_sync_warn_deg;    // 点动偏差告警阈值 (deg)
  float belt_max_err_deg;      // 同步带目标超前实测上限 (deg)
  float screw_max_err_deg;     // 丝杆目标超前实测上限 (deg)
  float screw_hold_speed_dps;  // 丝杆松手后收敛到虚拟目标的限速 (deg/s)
  uint32_t log_period_ms;      // 调试档状态日志周期 (ms)
} DartDebug_t;

/* 外部接管控制(自动装填时序用): Task 直接按这里的字段驱动同步带/扳机, 丝杆保持射力位置 */
typedef struct {
  bool enabled;               // true=外部接管中, shoot 内部状态机不驱动执行器
  float belt_target_deg;      // 同步带位置目标 (相对零点, deg)
  float belt_speed_dps;       // 同步带限速 (deg/s)
  Dart_Belt_Move_e belt_move; // 同步带移动类型
  float trigger_deg;          // 扳机舵机目标角 (deg)
} DartExtControl_t;

/* ================= 发射机构实例 ================= */

typedef struct {
  float task_dt_nominal_s;       // 标称任务周期 (s): 实测周期异常时的回退值
  uint32_t sync_warn_period_ms;  // 同步偏差日志最小打印间隔 (ms)

  DartBelt_t belt;      // 同步带
  DartScrew_t screw;    // 扳机丝杆
  DartServo_t servo;    // 扳机舵机
  DartCali_t cali;      // 校准流程
  DartCharge_t charge;  // 储能流程
  DartFire_t fire;      // 发射流程
  DartDebug_t debug;    // 调试档点动
  DartExtControl_t ext;  // 自动装填外部接管控制

  // 整体状态机与任务
  Dart_State_e state;      // 当前状态
  Dart_Cmd_e pending_cmd;  // 待处理的一次性命令
  uint32_t step_start_ms;  // 当前序列子步骤起始时刻(序列共用)
  uint32_t last_ms;        // 上次任务时刻(用于计算 dt)
  float task_dt_s;         // 实测任务周期(所有滤波器用它)
  bool enabled;            // 遥控器使能(失能即全部停机)
  bool is_calibrated;      // 本次上电校准已完成(同步带零点 + 丝杆零点都有效; 校准前力矩被严格限制)
  bool recovery_retract;   // 储能被中止后, 重新使能须先回撤挡块
} ShootDartInstance;

/** @brief 初始化: 注册同步带/丝杆电机与 PWM 舵机, 复位状态机
 *  @param cfg 机器人层填好的初始化配置(函数内拷贝到实例) */
ShootDartInstance* ShootDartInit(const ShootDart_Init_Config_s* cfg);

/** @brief 使能/失能; 失能立即停机并中止序列; auto_cali 且未校准时自动开始零位校准 */
void ShootDartSetEnable(ShootDartInstance* inst, bool enable, bool auto_cali);

/** @brief 下发一次性命令(校准/储能/发射), 非法状态忽略 */
void ShootDartSetCommand(ShootDartInstance* inst, Dart_Cmd_e cmd);

/** @brief 射力(丝杆位置)微调, 自动限幅, 仅 IDLE 生效 */
void ShootDartAdjustScrewPos(ShootDartInstance* inst, float delta_deg);

/** @brief 舵机角度增量(调试档用, 松手即停), 自动限幅 */
void ShootDartAdjustServoAngle(ShootDartInstance* inst, float delta_deg);

/** @brief 设置调试档点动速率(IDLE/READY 生效): 同步带按摇杆速率点动 + 丝杆点动(READY 只动同步带) */
void ShootDartSetDebug(ShootDartInstance* inst, bool enable, float belt_speed_dps, float screw_speed_dps);

/** @brief 周期任务, 由 RobotTask 以 ~1kHz 调用 */
void ShootDartTask(ShootDartInstance* inst);

/* ================= 外部接管接口(自动装填时序使用) ================= */
/** @brief 进入/退出外部接管(仅 IDLE 且已校准可进入); 进入后清 pending 命令 */
void ShootDartExtTakeover(ShootDartInstance* inst, bool enable);

/** @brief 设置外部同步带位置目标/限速/移动类型 */
void ShootDartExtSetBelt(ShootDartInstance* inst, float pos_deg, float speed_dps, Dart_Belt_Move_e move);

/** @brief 设置外部扳机目标: true=卡位角, false=释放角 */
void ShootDartExtSetTrigger(ShootDartInstance* inst, bool catch_angle);

/** @brief 外部接管中: 同步带是否到达指定位置(容差 tol_deg) */
bool ShootDartExtBeltReached(const ShootDartInstance* inst, float pos_deg, float tol_deg);

/** @brief 外部接管中: 丝杆是否到达当前射力位置 */
bool ShootDartExtScrewReached(const ShootDartInstance* inst);

/** @brief 外部接管结束: ready=true 进入 READY(可发射), false 回 IDLE */
void ShootDartExtFinish(ShootDartInstance* inst, bool ready);

/** @brief 外部接管故障: 退出接管并进入 shoot FAULT(保持当前位置) */
void ShootDartExtFault(ShootDartInstance* inst);
