#pragma once

#include "chassis.h"
#include "remote_control.h"

/** 车型入口持有的整机状态，遥控解码数据由 remote 模块更新。 */
typedef struct {
    RC_ctrl_t *remote;
    ChassisInstance chassis;
    Publisher_t *cmd_pub;
} RobotInstance;

/** @brief 在机器人任务启动时注册底盘、UART5 DBUS 接收和命令发布者，电机初始停止输出。 */
void RobotInit(void);
/**
 * @brief 将当前遥控帧转换为底盘命令，并在同一任务周期调度 ChassisTask。
 * @details 右拨杆中档控制抬升和引导，上档控制勾取和牵引。两个档位都允许手动行驶。
 *          右拨杆下档或遥控离线时发布失能命令。
 */
void RobotTask(void);
