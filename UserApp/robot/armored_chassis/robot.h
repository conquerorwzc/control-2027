#pragma once

#include "armored_board_protocol.h"
#include "can_comm.h"
#include "chassis.h"
#include "referee.h"
#include "remote_control.h"

/** 车型入口持有的整机状态，遥控解码数据由 remote 模块更新。 */
typedef struct {
    RC_ctrl_t *remote;
    const referee_info_t *referee;
    ChassisInstance chassis;
    ChassisMode chassis_mode; // 全停后须重新选中底盘，才能进入位置保持。
    Publisher_t *cmd_pub;
    CANCommInstance *launcher_comm;
    CANCommInstance *arm_comm;
    // 仅供调试，断链时保留最后一帧，在线状态由对应 CANComm 提供。
    ArmoredLauncherToChassis_s launcher_feedback;
    ArmoredArmToChassis_s arm_feedback;
} RobotInstance;

/** @brief 静止标定 IMU，再初始化底盘、UART5 遥控、UART7 裁判和两条 CAN1 链路。 */
void RobotInit(void);
/**
 * @brief 将当前遥控帧转换为底盘命令，并在同一任务周期调度 ChassisTask。
 * @details 左拨杆下档选中底盘，右拨杆中档控制抬升和引导，中档拨至上档触发一次牵引，回中继续执行。
 *          普通切出时保持位置，全停时失能。各档位均按 100 Hz 转发遥控量和全停状态。
 */
void RobotTask(void);
