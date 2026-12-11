/**
 * @file loader.h
 * @brief dart 装填机构(loader_dart): 剪叉镜像升降 + 储存轨道挡块, 3x PWM 舵机开环控制
 *
 * 三个装填舵机分别挂在 TIM1_CH2 / TIM1_CH3 / TIM1_CH4, 与扳机舵机 TIM1_CH1
 * 共用 50Hz 时基(通道/脉宽等配置由机器人层通过 LoaderDart_Init_Config_s 传入)。
 * 舵机无位置反馈, 角度 -> 脉宽 -> 占空比 全程开环, 因此本模块只维护目标角与到位计时。
 *
 * 机构:
 *   - SERVO_1/2 (TIM1_CH2/CH3): 剪叉升降, 水平对置, 驱动过渡台水平升降;
 *   - SERVO_3   (TIM1_CH4):     储存轨道挡块, 锁止/放行(每次只放一发)。
 *
 * 剪叉升降的镜像模型(实机结构): 两侧同为 135° 时过渡台才水平, 其余高度必须一侧加、另一侧减
 * 同一角度。所以升降的唯一状态量是"相对水平位的偏移量 delta", 两侧角度由它镜像推出:
 *   CH2 = lift_center_deg + lift_trim_deg[0] + lift_dir[0] * delta
 *   CH3 = lift_center_deg + lift_trim_deg[1] + lift_dir[1] * delta   (对置: dir[1] = -dir[0])
 * 斜坡作用在 delta 上、同一周期同时写两侧 -> 指令层永远保持平台水平。
 *
 * 分层约定(与 components/gimbal/gimbal_standard 同一写法):
 *   - 本组件**不认识** robot_config.h, 所有数值由机器人层通过 LoaderDart_Init_Config_s 传入;
 *   - **配置只在初始化时用一次**: Init 把需要的参数分发到实例字段, 通道/定时器/上电姿态等
 *     只在初始化用到的配置用完即弃, 实例里不留任何配置副本。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bsp_pwm.h"

#define DART_LOADER_SERVO_CNT 3  // 装填舵机数量(TIM1 CH2/3/4)

/* 装填舵机编号: 顺序即 TIM1 通道顺序, 日志/调试按它索引 */
typedef enum {
  DART_LOADER_SERVO_1 = 0,  // TIM1_CH2: 剪叉升降(对置一侧)
  DART_LOADER_SERVO_2,      // TIM1_CH3: 剪叉升降(对置另一侧)
  DART_LOADER_SERVO_3,      // TIM1_CH4: 储存轨道挡块
} DartLoaderServo_e;

/* @warning 剪叉两舵机(SERVO_1/2)水平对置: 只有两侧同角时过渡台才是水平的, 其余高度必须
 *          一侧加、另一侧减同一角度。所以升降必须以"相对水平位的偏移量 delta"为唯一状态量,
 *          两侧角度由它镜像推出, 斜坡也必须作用在 delta 上。禁止给两侧同一角度做升降,
 *          否则平台倾斜、飞镖滑落/卡滞。设计见 UserApp/robot/dart/自动装填系统设计规划.md §1.3。 */

/**
 * @brief 装填舵机 PWM 与角度映射(三个通道共用一套映射)
 */
typedef struct {
  TIM_HandleTypeDef* htim;    // PWM 定时器
  uint32_t channels[3];       // 三个装填舵机通道(顺序即 DartLoaderServo_e)
  float period_s;             // PWM 周期 (s): 50Hz, 与扳机舵机同 TIM 须 PSC/ARR 一致
  float pulse_min_us;         // 角度下限对应脉宽 (us)
  float pulse_max_us;         // 角度上限对应脉宽 (us)
  float angle_min_deg;        // 舵机机械角度下限 (deg)
  float angle_max_deg;        // 舵机机械角度上限 (deg)
  float init_deg;             // 装配对位角 (deg)
} DartLoader_Pwm_Init_Config_s;

/**
 * @brief 剪叉镜像升降: 唯一状态量是相对水平位的偏移量 delta
 */
typedef struct {
  float center_deg;           // 平台水平位 (deg, 两侧同角, 舵盘安装位)
  float dir[2];               // [0]CH2 [1]CH3: delta 增大时的转向(对置: 一正一负)
  float trim_deg[2];          // [0]CH2 [1]CH3: 不对称修正(等量镜像仍不水平时填)
  float up_delta_deg;         // 储存轨道高度对应的 delta
  float down_delta_deg;       // 发射轨道高度对应的 delta
  float delta_max_deg;        // |delta| 机械上限; 0 = 未标定(只按舵机行程兜底)
  float rate_dps;             // delta 斜坡速率 (deg/s)
  uint32_t settle_ms;         // 升降到位稳定时间 (ms, 开环舵机自身滞后)
  float eps_deg;              // delta 到位判据 (deg)
} DartLoader_Lift_Init_Config_s;

/**
 * @brief 储存轨道挡块(与升降相互独立)
 */
typedef struct {
  float lock_deg;             // 锁止角 (deg): 挡住再下一发
  float open_deg;             // 放行角 (deg): 只放一发
  float rate_dps;             // 挡块斜坡速率 (deg/s, 放行后要迅速回锁)
  uint32_t settle_ms;         // 挡块到位稳定时间 (ms)
  float eps_deg;              // 挡块到位判据 (deg)
} DartLoader_Stopper_Init_Config_s;

/**
 * @brief loader_dart 初始化配置(由机器人层填写, 仅在 Init 时使用一次)
 */
typedef struct {
  DartLoader_Pwm_Init_Config_s pwm;
  DartLoader_Lift_Init_Config_s lift;
  DartLoader_Stopper_Init_Config_s stopper;
  bool safe_pose_enable;  // true = 上电安全姿态(储存轨道高 + 挡块锁止)
                          // false = 装配对位(三路同角 pwm.init_deg, 升降/挡块斜坡都不走)
  float task_dt_s;        // 标称任务周期 (s): 实测周期异常时的回退值
} LoaderDart_Init_Config_s;

/* 单个装填舵机 */
typedef struct {
  PWMInstance* pwm;  // PWM 通道句柄
  float angle_deg;   // 当前输出角(deg); 初始化为无效值, 保证首次必定写 PWM
} DartLoaderServo_t;

/* 装填机构实例 */
typedef struct {
  /* ---- 舵机脉宽-角度映射(三个舵机共用, Init 时从配置分发) ---- */
  float pulse_min_us;
  float pulse_max_us;
  float angle_min_deg;
  float angle_max_deg;
  float period_s;

  /* ---- 剪叉升降标定(Init 时从配置分发) ---- */
  float lift_center_deg;        // 平台水平位 (deg)
  float lift_dir[2];            // [0]CH2 [1]CH3: delta 增大时的转向
  float lift_trim_deg[2];       // [0]CH2 [1]CH3: 不对称修正
  float lift_up_delta_deg;      // 储存轨道高度对应的 delta
  float lift_down_delta_deg;    // 发射轨道高度对应的 delta
  float lift_rate_dps;          // delta 斜坡速率 (deg/s)
  float lift_settle_target_ms;  // 升降到位稳定时间 (ms)
  float lift_eps_deg;           // delta 到位判据 (deg)

  /* ---- 储存轨道挡块(Init 时从配置分发) ---- */
  float stopper_lock_deg;
  float stopper_open_deg;
  float stopper_rate_dps;
  float stopper_settle_target_ms;
  float stopper_eps_deg;

  /* ---- 任务 ---- */
  float task_dt_s;  // 标称任务周期 (s)

  DartLoaderServo_t servo[DART_LOADER_SERVO_CNT];

  /* ---- 剪叉升降: 唯一状态量是 delta(相对水平位的偏移量) ---- */
  float lift_delta_cur;     // 当前 delta(斜坡输出, deg)
  float lift_delta_target;  // 目标 delta(已钳位, deg)
  float lift_delta_min;     // delta 下限(两侧角度都在舵机机械范围内, 且不超过机械上限)
  float lift_delta_max;     // delta 上限
  bool lift_override;       // 手动接管: 单路直接给角度时置位, 斜坡不再写 CH2/CH3
  bool lift_settled;        // 到位判定(目标到位 + 稳定时间)
  float lift_settle_ms;     // 到位后已稳定的时间

  /* ---- 储存轨道挡块(CH4, 与升降相互独立) ---- */
  float stopper_angle_cur;     // 当前角度(斜坡输出, deg)
  float stopper_angle_target;  // 目标角度(LOCK / OPEN)
  bool stopper_override;       // 手动接管
  bool stopper_settled;        // 到位判定
  float stopper_settle_ms;     // 到位后已稳定的时间

  uint32_t last_ms;  // 上次任务时刻
  uint32_t warn_ms;  // 告警日志限频
  uint32_t log_ms;   // 运动状态日志限频
} LoaderDartInstance;

/** @brief 初始化: 注册三路 PWM, 按 safe_pose_enable 输出上电姿态
 *  @param cfg 机器人层填好的初始化配置(仅本次调用使用, 组件不留存) */
LoaderDartInstance* LoaderDartInit(const LoaderDart_Init_Config_s* cfg);

/** @brief 周期任务, 由 RobotTask 以 ~1kHz 调用: 推进 delta/挡块斜坡、写 PWM、更新到位判定
 *  @note 手动接管(lift_override / stopper_override)的那一路不会被本任务覆盖 */
void LoaderDartTask(LoaderDartInstance* inst);

/** @brief 设定剪叉升降目标偏移量 delta(deg, 相对水平位)
 *  @note 内部钳到 [lift_delta_min, lift_delta_max]; 退出手动接管时直接跳到镜像位姿(不斜坡) */
void LoaderDartSetLiftDelta(LoaderDartInstance* inst, float delta_deg);

/** @brief 语义化升降: up=true -> lift_up_delta_deg, 否则 lift_down_delta_deg */
void LoaderDartSetLift(LoaderDartInstance* inst, bool up);

/** @brief 挡块: open=true 放行(只放一发), false 锁止 */
void LoaderDartSetStopper(LoaderDartInstance* inst, bool open);

/** @brief 急停/故障安全保持: 升降就地冻结(目标=当前 delta), 挡块回锁止; PWM 保持输出不掉台 */
void LoaderDartSetSafeHold(LoaderDartInstance* inst);

/** @brief 升降是否到位(delta 到目标 + 稳定时间) */
bool LoaderDartLiftSettled(const LoaderDartInstance* inst);

/** @brief 挡块是否到位(角度到目标 + 稳定时间) */
bool LoaderDartStopperSettled(const LoaderDartInstance* inst);

/** @brief 当前升降 delta(deg), 供日志/调试 */
float LoaderDartGetLiftDelta(const LoaderDartInstance* inst);

/** @brief 设置单个装填舵机目标角(自动限幅到机械范围)
 *  @warning 这是手动接管: 会冻结对应斜坡。给剪叉两路分别设角度时平台可能倾斜, 仅用于标定/调试 */
void LoaderDartSetAngle(LoaderDartInstance* inst, DartLoaderServo_e servo, float angle_deg);

/** @brief 设置全部装填舵机目标角(自动限幅), 并冻结升降/挡块斜坡
 *  @warning 只用于装配对位; 剪叉升降不能用它(会给对置两侧同一角度 -> 平台倾斜) */
void LoaderDartSetAllAngle(LoaderDartInstance* inst, float angle_deg);
