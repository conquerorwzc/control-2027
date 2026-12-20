#pragma once

#include "chassis.h"
#include "remote_control.h"

/** 车型入口持有的整机状态，遥控解码数据由 remote 模块更新。 */
typedef struct {
    RC_ctrl_t *remote;
    ChassisInstance chassis;
    ChassisMode chassis_mode; // 全停后须重新选中底盘，才能进入位置保持。
    Publisher_t *cmd_pub;
} RobotInstance;

/** @brief 在机器人任务启动时注册底盘、UART5 DBUS 接收和命令发布者，电机初始停止输出。 */
void RobotInit(void);
/**
 * @brief 将当前遥控帧转换为底盘命令，并在同一任务周期调度 ChassisTask。
 * @details 左拨杆下档选中底盘，右拨杆中档控制抬升和引导，上档控制勾取和牵引。
 *          普通切出时保持位置，全停时失能。
 */
void RobotTask(void);
