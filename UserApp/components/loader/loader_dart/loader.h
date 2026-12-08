/**
 * @file loader.h
 * @brief dart 装填机构(loader_dart): 剪叉镜像升降 + 储存轨道挡块, 3x PWM 舵机开环控制
 *
 * 三个装填舵机分别挂在 TIM1_CH2 / TIM1_CH3 / TIM1_CH4, 与扳机舵机 TIM1_CH1
 * 共用 50Hz 时基(通道/脉宽等配置见 robot_config.h 的 DART_LOADER_*)。
 * 舵机无位置反馈, 角度 -> 脉宽 -> 占空比 全程开环, 因此本模块只维护目标角与到位计时。
 *
 * 机构:
 *   - SERVO_1/2 (TIM1_CH2/CH3): 剪叉升降, 水平对置, 驱动过渡台水平升降;
 *   - SERVO_3   (TIM1_CH4):     储存轨道挡块, 锁止/放行(每次只放一发)。
 *
 * 剪叉升降的镜像模型(实机结构): 两侧同为 135° 时过渡台才水平, 其余高度必须一侧加、另一侧减
 * 同一角度。所以升降的唯一状态量是"相对水平位的偏移量 delta", 两侧角度由它镜像推出:
 *   CH2 = LIFT_CENTER + TRIM_0 + DIR_0 * delta
 *   CH3 = LIFT_CENTER + TRIM_1 + DIR_1 * delta      (对置: DIR_1 = -DIR_0)
 * 斜坡作用在 delta 上、同一周期同时写两侧 -> 指令层永远保持平台水平。
 *
 * 上电姿态见 robot_config.h 的 DART_LOAD_SAFE_POSE_ENABLE。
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

/* @warning 剪叉两舵机(SERVO_1/2)水平对置: 只有两侧同为 135° 时过渡台才是水平的, 其余高度必须
 *          一侧加、另一侧减同一角度。所以升降必须以"相对 135° 的偏移量 delta"为唯一状态量,
 *          两侧角度由它镜像推出, 斜坡也必须作用在 delta 上。禁止给两侧同一角度做升降,
 *          否则平台倾斜、飞镖滑落/卡滞。设计见 UserApp/robot/dart/自动装填系统设计规划.md §1.3。 */

/* 单个装填舵机 */
typedef struct {
  PWMInstance* pwm;  // PWM 通道句柄
  float angle_deg;   // 当前输出角(deg); 初始化为无效值, 保证首次必定写 PWM
} DartLoaderServo_t;

/* 装填机构实例 */
typedef struct {
  DartLoaderServo_t servo[DART_LOADER_SERVO_CNT];

  /* ---- 剪叉升降: 唯一状态量是 delta(相对 135° 水平位的偏移量) ---- */
  float lift_delta_cur;     // 当前 delta(斜坡输出, deg)
  float lift_delta_target;  // 目标 delta(已钳位, deg)
  float lift_delta_min;     // delta 下限(两侧角度都在舵机机械范围内, 且不超过 DELTA_MAX)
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

/** @brief 初始化: 注册三路 PWM, 按 DART_LOAD_SAFE_POSE_ENABLE 输出上电姿态 */
LoaderDartInstance* LoaderDartInit(void);

/** @brief 周期任务, 由 RobotTask 以 ~1kHz 调用: 推进 delta/挡块斜坡、写 PWM、更新到位判定
 *  @note 手动接管(lift_override / stopper_override)的那一路不会被本任务覆盖 */
void LoaderDartTask(LoaderDartInstance* inst);

/** @brief 设定剪叉升降目标偏移量 delta(deg, 相对 135° 水平位)
 *  @note 内部钳到 [lift_delta_min, lift_delta_max]; 退出手动接管时直接跳到镜像位姿(不斜坡) */
void LoaderDartSetLiftDelta(LoaderDartInstance* inst, float delta_deg);

/** @brief 语义化升降: up=true -> DART_LOAD_LIFT_UP_DELTA_DEG, 否则 DART_LOAD_LIFT_DOWN_DELTA_DEG */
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
 *  @warning 只用于 135° 装配对位; 剪叉升降不能用它(会给对置两侧同一角度 -> 平台倾斜) */
void LoaderDartSetAllAngle(LoaderDartInstance* inst, float angle_deg);
