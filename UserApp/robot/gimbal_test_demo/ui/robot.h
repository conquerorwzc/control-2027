#pragma once

#include <stdint.h>
#include "can_comm.h"
#include "comm.h"
#include "chassis.h"
#include "gimbal_ik.h"
#include "remote_control.h"
#include "shoot.h"
#include "super_cap.h"
#include "ins_task.h"

typedef union {
    int16_t value;
    uint8_t bytes[2];
} Int16ToBytes;

typedef enum {
    ROBOT_POWER_OFF = 0,
    ROBOT_POWER_ON,
  } Robot_Mode_e;

typedef struct RobotInstance{
    Robot_Mode_e robot_mode;  // 机器人整体工作状态

    RC_ctrl_t *rc_data;  // 遥控器数据,初始化时返回

    SuperCapInstance *super_cap;
    ChassisInstance *chassis;
    GimbalIKInstance *gimbal;
    ShootInstance *shoot;
#if defined(CHASSIS_BOARD)
    INS_t *imu;   // H7 底盘板板载 BMI088 的姿态/角速度
#endif
#ifndef ONE_BOARD
    Chassis_Upload_Data_s *chassis_upload_data;  // 底盘板 -> 云台板
    Chassis_Fetch_Data_s *chassis_fetch_data;    // 云台板 -> 底盘板
    CANCommInstance *main_comm;
    CANCommInstance *motion_comm;
    CANCommInstance *gamestate_comm;
#endif

    float offset_angle;  // 云台相对底盘正前方的偏角 (demo 暂未算, 保留字段)

    struct {
        uint8_t is_gimbal_aligned : 1;  // 云台是否已对齐底盘正方向
    } update_flag;
    /*  新增: 时间基准 (与 infantry_wheel_legged_sjtu 一致) */
    float dt;          // 本周期时间间隔, 单位 s
    uint32_t DWT_CNT;  // DWT 周期计数, 供 DWT_GetDeltaT 使用
} RobotInstance;

extern float g_pitch_gravity_ff;

void RobotInit();
void RobotTask();