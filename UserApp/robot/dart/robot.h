/**
 * @file robot.h
 * @brief dart 发射架机器人入口: 实例定义与任务接口
 *
 * 执行层按机构拆分(见 UserApp/components):
 *   - shoot  (shoot/shoot_dart):   同步带 x2 + 扳机丝杆 + 扳机舵机的状态机;
 *   - gimbal (gimbal/gimbal_dart): 发射架 yaw;
 *   - loader (loader/loader_dart): 装填机构, 3x PWM 舵机(TIM1 CH2/3/4)。
 *
 * 分层约定:
 *   - 三个组件各自暴露 *_Init_Config_s, 本层用 DartRobot_Init_Config_s 聚合;
 *   - 所有数值集中在 robot_config.h(唯一的静态配置对象 dart_robot_init_config);
 *   - 组件不反向依赖本层, 本层也不依赖组件内部实现。
 */
#pragma once

#include "dart_autoload.h"
#include "gimbal.h"
#include "loader.h"
#include "remote_control.h"
#include "shoot.h"

/* 机器人模式 */
typedef enum {
  ROBOT_POWER_ON = 0,    // 使能运行
  ROBOT_EMERGENCY_STOP,  // 失能/急停(右开关下档或遥控器离线)
} Robot_Mode_e;

/**
 * @brief 飞镖架机器人级初始化配置: 聚合三个执行层组件的配置 + 遥控器等机器人自身参数
 */
typedef struct {
  /* ---- 执行层组件配置 ---- */
  GimbalDart_Init_Config_s gimbal;  // 发射架 yaw
  ShootDart_Init_Config_s shoot;    // 同步带 + 扳机丝杆 + 扳机舵机
  LoaderDart_Init_Config_s loader;  // 装填机构: 剪叉升降 + 储存轨道挡块
  DartAutoLoad_Init_Config_s auto_load;  // 自动装填/储能时序参数

  /* ---- 遥控器与输入映射(机器人层自有) ---- */
  UART_HandleTypeDef* rc_uart;    // DR16 串口: F407 huart3 / H7 huart5
  uint16_t rc_deadzone;           // 摇杆死区
  uint16_t rc_stick_full;         // 摇杆满行程
  float yaw_rate_full_scale_dps;  // 满杆 yaw 角速度 (deg/s)

  /* ---- 任务 ---- */
  float task_dt_s;  // RobotTask 标称周期 (s)
} DartRobot_Init_Config_s;

/* 机器人主实例 */
typedef struct {
  ShootDartInstance* shoot;    // 发射机构: 同步带/扳机丝杆/扳机舵机(DART_LOADER_ONLY 时为 NULL)
  GimbalDartInstance* gimbal;  // 云台: 发射架 yaw(DART_LOADER_ONLY 时为 NULL)
  LoaderDartInstance* loader;  // 装填机构: 3x PWM 舵机
  DartAutoInstance* auto_load; // 自动装填/储能时序状态机(DART_LOADER_ONLY 时为 NULL)
  RC_ctrl_t* rc_data;          // DR16 遥控器
  Robot_Mode_e robot_mode;
} RobotInstance;

/* 机器人系统初始化(由 os_task 调用) */
void RobotInit(void);

/* 机器人主任务, ~1kHz(由 os_task 调用) */
void RobotTask(void);
