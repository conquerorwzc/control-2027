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
 * @brief 按右拨杆挡位更新麦轮、抬升、引导和牵引控制。
 * @details 上档用右摇杆控制牵引，保持抬升和引导的位置参考。中档用右摇杆控制抬升和引导。
 *          麦轮在上档和中档均由左摇杆和拨轮控制。下档或遥控离线时停止电机输出。
 * @note 由框架在 RobotInit() 完成后周期调用。
 */
void RobotTask(void);
#endif // CONTROL_2026_ROBOT_H
