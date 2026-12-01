#pragma once

#include <stdint.h>

#include "dmmotor.h"
#include "general_def.h"
#include "super_cap.h"
#include "chassis.h"
// #include "gimbal.h"
// #include "shoot.h"
#include "remote_control.h"
// #include "rm_referee.h"
// #include "super_cap.h"

typedef enum {
    ROBOT_POWER_OFF = 0,
    ROBOT_POWER_ON ,
  } Robot_Mode_e;

typedef struct {
    Robot_Mode_e robot_mode;       // 机器人整体工作状态

    RC_ctrl_t *rc_data;               // 遥控器数据,初始化时返回
    // referee_info_t* referee_data;     // 用于获取裁判系统的数据

    // SuperCapInstance* super_cap;
    ChassisInstance* chassis;
    // GimbalInstance* gimbal;
    // ShootInstance* shoot;

} RobotInstance;

void RobotInit(void);
void RobotTask(void);
