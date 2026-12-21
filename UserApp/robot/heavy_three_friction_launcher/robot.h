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
    float center_deg;          // C 板坐标下的 Yaw 软件限位中心，随车时更新，回发射档冻结
    float center_offset_deg;   // 限位中心与 H7 偏航角之差，停机时保留供恢复使用
    float relative_yaw_deg;    // 进入随车档时，云台相对限位中心的偏角
    bool offset_valid;         // 随车参考已建立且未发生下行角度异常
} YawFollow;

typedef struct {
    Robot_Mode_e robot_mode;
    CANCommInstance *chassis_comm;
    ArmoredChassisToLauncher_s chassis_input;  // 离线时保留最后一包供调试
    ArmoredLauncherToChassis_s launcher_feedback;
    LauncherControl control;
    YawFollow follow;
    bool vision_waiting;
    bool loader_reverse_pending;
    GimbalInstance *gimbal;
    ShootInstance *shoot;
    Vision_Receive_s *vision_recv_data;
} RobotInstance;

void RobotInit(void);
void RobotTask(void);
RobotInstance *getRobot(void);
