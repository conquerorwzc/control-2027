#pragma once

#include "dmmotor.h"

typedef enum {
  DEBUG_MOTOR_TORQUE = 0,
  DEBUG_MOTOR_SPEED = 1,
} DebugMotorMode;

typedef struct {
  Motor_Working_Type_e requested_state;  // MOTOR_STOP = 0，MOTOR_ENALBED = 1
  DebugMotorMode mode;
  float torque_ref_nm;
  float speed_ref_rad_s;

  DMMotorInstance* motor;  // 实际驱动实例，可展开查看反馈、控制器、守护和 CAN 缓冲区。
  uint8_t online;          // 驱动的通信守护状态
} DebugRobotInstance;

extern volatile DebugRobotInstance debug_robot;

void RobotInit(void);
void RobotTask(void);
