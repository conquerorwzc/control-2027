#pragma once

#include "can_comm.h"
#include "gimbal.h"
#include "navigator.h"
#include "sentry_board_protocol.h"
#include "shoot.h"
#include "master_process.h"
#include "remote_control.h"
#include "shoot.h"

//联合体定义，用于把 int16 拆成 CAN 字节
typedef union
{
    int16_t value;
    uint8_t bytes[2];
} Int16ToBytes;

typedef enum
{
    ROBOT_POWER_OFF = 0,
    ROBOT_POWER_ON
} Robot_Mode_e;

typedef struct
{
    Robot_Mode_e robot_mode;
    RC_ctrl_t *rc_data;
    GimbalInstance *gimbal;
    ShootInstance *shoot;
    navigator_recv_t *navigator_data;
    Vision_Receive_s *vision_recv_data;  // 视觉上位机下发的目标角（绝对角）与开火标志
} RobotInstance;

void RobotInit(void);
void RobotCMDTask(void);
void RobotTask(void);
RobotInstance *RobotGet(void);
