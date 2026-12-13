#pragma once

#include "chassis.h"
#include "remote_control.h"

/** 车型入口持有的整机状态，遥控解码数据由 remote 模块更新。 */
typedef struct {
    RC_ctrl_t *remote;
    ChassisInstance chassis;
    Publisher_t *cmd_pub;
    bool first_step_armed; // 上周期在有效中档观察到左拨杆中／下档，允许下一次上拨触发。
} RobotInstance;

/** @brief 在机器人任务启动时注册底盘、UART5 DBUS 接收和命令发布者，电机初始停止输出。 */
void RobotInit(void);
/**
 * @brief 将当前遥控帧转换为底盘命令，并在同一任务周期调度 ChassisTask。
 * @details 中档控制升降和引导，上档控制侧边牵引。两个档位都允许手动行驶，
 *          中档还可通过左拨杆触发一级台阶。下档或遥控离线时发布失能命令。
 */
void RobotTask(void);
