/**
 * @file dart_autoload.h
 * @brief 飞镖架自动装填/储能时序状态机(robot 层, 负责协调 shoot_dart 与 loader_dart)
 *
 * 控制逻辑:
 *   - 左开关进入中档(下->中 或 上->中): 触发储能; 第二发及以后还要先完成装填;
 *   - 左开关中->上: 发射(仅在 READY 状态有效);
 *   - 首发预装在发射滑台上: 进入中档直接走 shoot 内部 CHARGE 时序, 不装填剪叉/挡块;
 *   - 第二发预装在剪叉过渡台(已升高): 进入中档后由本状态机接管 shoot, 执行
 *     后拉+剪叉下降 -> 扳机释放 -> 勾镖 -> 剪叉上升 -> 扳机卡位 -> 储能后拉 -> 回撤到位;
 *   - 第三发及以后(平台空, 储存轨道有弹): 先由 stopper 放一发落到升高态过渡台,
 *     快速回锁挡住下一发, 再执行与第二发相同的下方装填/储能时序;
 *   - 失能/故障/调试档: 停止自动流程并释放/保持到安全状态(由 robot 层和 shoot/loader 完成)。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "loader.h"
#include "shoot.h"

/* 自动装填时序配置(数值由 robot_config.h 统一填写) */
typedef struct {
  float load_pull_deg;           // 装填时同步带快速后拉/装填位置 (相对零点, deg)
  float load_pull_speed_dps;     // 快速后拉限速 (deg/s)
  float load_hook_release_deg;   // 勾镖时向释放方向放出的行程 (deg)
  float load_hook_speed_dps;     // 勾镖受控释放速度 (deg/s)
  uint32_t load_hook_settle_ms;  // 勾镖到位稳定时间 (ms)
  uint32_t stopper_open_hold_ms; // 挡块放行保持时间(从到位开始计, 需细调保证只放一发)
  uint32_t dart_drop_settle_ms;  // 挡块回锁到位后, 等飞镖落到过渡台稳定的时间(之后才降低过渡台)
  uint32_t step_timeout_ms;      // 装填/储能单步超时 (ms)
  uint32_t feed_timeout_ms;      // 放弹/准备步超时 (ms)
  uint8_t storage_init_cnt;      // 储存轨道初始弹数(第三发起)
} DartAutoLoad_Init_Config_s;

/* 自动装填状态机状态 */
typedef enum {
  DART_AUTO_IDLE = 0,              // 待机: 等待中档触发
  DART_AUTO_FIRST_CHARGING,        // 首发: shoot 内部 CHARGE 进行中
  DART_AUTO_READY,                 // 已储能/装填完成, 等待中->上发射
  DART_AUTO_FIRING,                // shoot 内部 FIRE 进行中
  DART_AUTO_FEED_PREP,             // 放弹前准备: 过渡台升高 + 挡块锁止到位
  DART_AUTO_FEED_OPEN,             // 挡块放行, 等动作到位
  DART_AUTO_FEED_HOLD,             // 挡块放行保持(等飞镖自然落下, 时间可调)
  DART_AUTO_FEED_CLOSE,            // 挡块回锁, 等动作到位
  DART_AUTO_FEED_DROP,             // 挡块回锁后等飞镖滑落/稳定到过渡台
  DART_AUTO_LOAD_PREP,             // 接管 shoot; 等平台/挡块/丝杆就位
  DART_AUTO_LOAD_PULL_LOWER,       // 同步带快速后拉 + 剪叉同步下降
  DART_AUTO_LOAD_TRIGGER_RELEASE,  // 扳机释放并等待舵机稳定
  DART_AUTO_LOAD_HOOK,             // 同步带受控释放勾住飞镖并带离过渡台投影
  DART_AUTO_LOAD_HOOK_SETTLE,      // 勾镖后稳定
  DART_AUTO_LOAD_LIFT_UP,          // 过渡台升回储存高度
  DART_AUTO_LOAD_TRIGGER_CATCH,    // 扳机回卡位并等待舵机稳定
  DART_AUTO_LOAD_CHARGE_PULL,      // 同步带后拉到储能位置
  DART_AUTO_LOAD_RETRACT,          // 同步带回 home(滑台被扳机挡住完成储能)
  DART_AUTO_EMPTY,                 // 无弹
  DART_AUTO_FAULT,                 // 自动装填故障(已转 shoot FAULT 或安全保持)
} DartAuto_State_e;

typedef struct DartAutoInstance DartAutoInstance;

/** @brief 初始化自动装填状态机(组合 shoot / loader, 不保留 config 副本) */
DartAutoInstance* DartAutoInit(const DartAutoLoad_Init_Config_s* cfg, ShootDartInstance* shoot,
                              LoaderDartInstance* loader);

/** @brief 自动装填使能/失能(由 robot 层安全逻辑控制; 失能会中止外部接管并回 IDLE) */
void DartAutoSetEnabled(DartAutoInstance* inst, bool enabled);

/** @brief 复位弹位计数与状态机(用于重新校准/重新装弹) */
void DartAutoReset(DartAutoInstance* inst);

/** @brief 左开关进入中档: 触发储能/装填 */
void DartAutoCommandLoad(DartAutoInstance* inst);

/** @brief 左开关中->上: 触发发射 */
void DartAutoCommandFire(DartAutoInstance* inst);

/** @brief 周期任务, 由 RobotTask 以 ~1kHz 调用 */
void DartAutoTask(DartAutoInstance* inst);
