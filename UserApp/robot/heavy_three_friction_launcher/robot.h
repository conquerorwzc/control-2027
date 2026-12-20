#pragma once

#include "can_comm.h"
#include "gimbal.h"
#include "launcher_control.h"
#include "launcher_layout.h"
#include "master_process.h"
#include "shoot.h"

typedef enum {
    ROBOT_POWER_OFF = 0,
    ROBOT_POWER_ON,
} Robot_Mode_e;

typedef struct {
    Robot_Mode_e robot_mode;
    CANCommInstance *chassis_comm;
    ArmoredChassisToLauncher_s chassis_input;  // 离线时保留最后一包供调试
    ArmoredLauncherToChassis_s launcher_feedback;
    LauncherControl control;
    bool vision_waiting;
    bool loader_reverse_pending;
    GimbalInstance *gimbal;
    ShootInstance *shoot;
    Vision_Receive_s *vision_recv_data;
} RobotInstance;

void RobotInit(void);
void RobotTask(void);
RobotInstance *getRobot(void);
