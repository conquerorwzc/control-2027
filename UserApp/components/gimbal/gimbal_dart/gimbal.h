/**
 * @file gimbal.h
 * @brief dart 云台(gimbal_dart): 发射架 yaw 轴控制接口
 *
 * yaw 控制方式(与拆分前一致):
 *   - 上层只给**角速度指令**, 本模块按任务周期积分成角度目标;
 *   - 角度目标再做"超前限幅 + 软限位", 最后角度环串级速度环输出。
 *
 * 设计要点:
 *   - 失能即停机; 重新使能时把目标重同步到当前角度并清 PID, 防失能期间机构被手推动后输出跳变;
 *   - 故障(FAULT)时由 RobotTask 调用 GimbalDartStop() 断力矩: yaw 无弹簧负载, 不需要像同步带那样保持力矩。
 *
 * 分层约定(与 components/gimbal/gimbal_standard 同一写法):
 *   - 本组件**不认识** robot_config.h, 所有数值由机器人层通过 GimbalDart_Init_Config_s 传入;
 *   - **配置只在初始化时用一次**: Init 把需要的参数分发到实例字段, 电机/PID 配置用完即弃,
 *     实例里不留任何配置副本 —— 避免多一层"中转"结构, 看参数直接去 robot_config.h。
 */
#pragma once

#include "dji_motor.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief gimbal_dart 初始化配置(由机器人层填写, 仅在 Init 时使用一次)
 */
typedef struct {
  Motor_Init_Config_s yaw_motor_config;  // M2006 yaw 电机配置(CAN/方向/速度环+角度环 PID)
  float lead_limit_deg;                   // 目标角相对当前角的超前限幅 (deg): 防目标跑飞
  float soft_limit_deg;                   // 相对开机位置的软限位 (deg)
  float task_dt_s;                        // 标称任务周期 (s): 实测周期异常时的回退值
} GimbalDart_Init_Config_s;

/* 云台(yaw)实例 */
typedef struct {
  DJIMotorInstance* yaw_motor;  // M2006 发射架 yaw

  float yaw_boot_angle;    // yaw 开机角度(软限位基准)
  float yaw_angle_target;  // yaw 目标角 (deg, 相对开机)
  float yaw_rate_cmd_dps;  // yaw 角速度指令 (deg/s), 由任务积分成角度目标

  /* ---- 运行期参数(Init 时从配置分发到实例, 不留配置副本) ---- */
  float lead_limit_deg;    // 目标角超前限幅 (deg)
  float soft_limit_deg;    // 相对开机位置的软限位 (deg)
  float task_dt_s;         // 标称任务周期 (s)

  bool enabled;      // 遥控器使能标志(失能即停机)
  uint32_t last_ms;  // 上次任务时间戳, 用于角速度指令积分
} GimbalDartInstance;

/**
 * @brief 初始化云台: 注册 yaw 电机, 记录开机角度并复位目标
 * @param cfg 机器人层填好的初始化配置(仅本次调用使用, 组件不留存)
 */
GimbalDartInstance* GimbalDartInit(const GimbalDart_Init_Config_s* cfg);

/**
 * @brief 使能/失能云台; 失能立即停机, 重新使能时重同步 yaw 目标并清 PID
 */
void GimbalDartSetEnable(GimbalDartInstance* inst, bool enable);

/**
 * @brief 设置 yaw 角速度指令(deg/s), 由任务积分成角度目标
 */
void GimbalDartSetYawRate(GimbalDartInstance* inst, float rate_dps);

/**
 * @brief 立即断 yaw 输出并置失能(故障用), 不动其他执行器;
 *        恢复必须再调用 GimbalDartSetEnable(inst, true)(重新使能电机/重同步目标/清 PID)
 */
void GimbalDartStop(GimbalDartInstance* inst);

/**
 * @brief 云台周期任务, 由 RobotTask 以 ~1kHz 调用
 */
void GimbalDartTask(GimbalDartInstance* inst);
