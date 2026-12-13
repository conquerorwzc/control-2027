/**
 * @file robot.h
 * @brief 重装底盘提供给框架的初始化与周期运行接口。
 */

//
// Created by CX330y on 2026/11/23.
//

#ifndef CONTROL_2026_ROBOT_H
#define CONTROL_2026_ROBOT_H

/**
 * @brief 注册重装底盘电机并初始化 DBUS 遥控接收，电机控制输出初始为停止。
 * @note 由框架在周期调用 RobotTask() 之前执行一次。
 */
void RobotInit(void);

/**
 * @brief 处理遥控档位切换、手动控制和一级台阶半自动控制。
 * @details 手动时上档用右摇杆控制牵引，中档用右摇杆控制抬升和引导，左摇杆和拨轮控制麦轮。
 *          右拨杆中档时，左拨杆从中档或下档拨到上档可触发一次上台阶。动作完成后恢复手动。
 *          右拨杆下档或遥控离线时停止电机输出。
 * @note 由框架在 RobotInit() 完成后周期调用。
 */
void RobotTask(void);
#endif // CONTROL_2026_ROBOT_H
