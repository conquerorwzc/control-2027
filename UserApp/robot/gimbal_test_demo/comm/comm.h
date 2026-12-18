#ifndef GIMBAL_TEST_DEMO_COMM_H
#define GIMBAL_TEST_DEMO_COMM_H

#include "buzzer.h"
#include "can_comm.h"
#include "chassis.h"
#include "shoot.h"
#include "super_cap.h"

typedef struct RobotInstance RobotInstance;

#ifndef ONE_BOARD
#define COMM_LOST_LOCAL_LINE_NUM 3
#define COMM_LOST_BEEP_NUM 3
#define COMM_LOST_BEEP_LOUDNESS 0.5f

typedef enum {
  COMM_LOST_UP_MAIN = 0,
  COMM_LOST_FETCH_MAIN,
  COMM_LOST_UP_MOTION,
  COMM_LOST_FETCH_MOTION,
  COMM_LOST_UP_GAMESTATE,
  COMM_LOST_FETCH_GAMESTATE,
  COMM_LOST_ID_NUM,
} CommLostId_e;

typedef struct {
  CANCommInstance* comm;
  CommLostId_e id;
} CommLostLineConfig_s;

typedef struct {
  CANCommInstance* comm;
  CommLostId_e id;
  Buzzer_Beep_Config_s beep;
  uint8_t armed;
  uint8_t last_online;
} CommLostLine_s;

typedef struct {
  CommLostLine_s lines[COMM_LOST_LOCAL_LINE_NUM];
} CommLostMonitor_s;

#pragma pack(1)
/* 底盘板 -> 云台板 */
typedef struct {
  struct {
    SuperCap_Ctrl_Cmd_e super_cap_ctrl_cmd;
  } main;

  struct {
    float Pitch;
    float YawTotalAngle;
    float yaw_speed;
    float max_theta;
  } motion;

  struct {
    float bullet_speed;
    uint8_t robot_id;
    int shooter_17mm_barrel_heat;
    int shoot_heat_limit;
  } gamestate;
} Chassis_Upload_Data_s;

typedef struct {
  uint8_t robot_mode;
  uint8_t gimbal_mode;
  uint8_t friction_mode;
  uint8_t loader_mode;
  uint8_t fire_flag;
  uint8_t fire_mode;
  int16_t ui_chassis_relative_angle_deg_x10;
} UI_Remote_Status_s;

/* 云台板 -> 底盘板 */
typedef struct {
  struct {
    SuperCap_Ctrl_Cmd_e super_cap_ctrl_cmd;
    uint8_t force_refresh_ui;
    uint8_t gimbal_aligned;
  } main;

  struct {
    Chassis_Ctrl_Cmd_s chassis_ctrl_cmd;
  } motion;

  struct {
    UI_Remote_Status_s ui_status;
  } gamestate;
} Chassis_Fetch_Data_s;

#pragma pack()
#endif

void RobotCommInit(RobotInstance* robot);
void RobotCommTask(RobotInstance* robot);

#endif  // GIMBAL_TEST_DEMO_COMM_H
