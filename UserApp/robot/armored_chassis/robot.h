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
    ChassisMode chassis_mode; // 上一周期的有效模式，用于识别牵引触发和判断切出底盘后能否保持位置。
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
 * @details 左拨杆下档选中底盘。两侧牵引回零后，右拨杆从中档拨至上档启动一次半自动牵引。
 *          右拨杆回中后牵引继续执行，右摇杆恢复控制抬升和引导。左摇杆和拨轮仍控制行走。
 *          切出底盘时取消未完成的牵引并保持已记零轴的目标。右拨杆下档或遥控失联时全停失能。
 *          各档位均按 100 Hz 转发遥控量和全停状态。
 */
void RobotTask(void);
