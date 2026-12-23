#pragma once

#include "chassis.h"
#include "gimbal.h"
#include "master_process.h"
#include "navigator.h"
#include "new_RC_VT13.h"
#include "referee.h"
#include "remote_control.h"
#include "sentry_board_protocol.h"
#include "shoot.h"
#include "super_cap.h"
// todo: add vision_module

typedef enum {
  ROBOT_POWER_OFF = 0,
  ROBOT_POWER_ON,
} Robot_Mode_e;

// 定义枚举体，包含自动模式和手动模式
typedef enum {
  MANUAL_MODE=0,   // 手动控制
  NAVIGATOR_MODE,    // 自动控制
} Control_Mode_e;

// 线上接收使用 SentryGimbalToChassis_s（45 字节），回传使用 ChassisToGimbal_s（24 字节）。
// 以下 Send_Data_* 仅作为 robot.c 内部控制输入的适配格式。
#pragma pack(1)

/* 云台板 -> 底盘板 */
#ifdef USE_DUAL_RC
typedef struct {
  int16_t Rc_vx;
  int16_t Rc_vy;
  float Rotate_speed;
  int16_t Spin_speed;
  float Yaw_motor_angle;
  uint8_t Switch_right;
  uint8_t Switch_left;
  // 导航速度指令, 由云台板 UART7 收包后转发; 底盘板在 NAVIGATOR_MODE 下使用
  float nav_vx;    // m/s
  float nav_vy;    // m/s
  float nav_wz;    // rad/s
  uint8_t nav_valid;  // 1: 500ms 看门狗内收到过有效帧; 0: 导航离线, 底盘按零速处理
  uint8_t passage_flag;  // 0=普通/释放，1=增量对齐，2=保持航向
  float passage_yaw_delta;  // flag=1 时的剩余有符号角差，rad
} Send_Data_RC;
#elifdef USE_DUAL_RC_NEW
typedef struct {
  int16_t Rc_vx;
  int16_t Rc_vy;
  float Rotate_speed;
  int16_t Spin_speed;
  float Yaw_motor_angle;
  uint8_t Mode_switch;
  uint8_t Control_mode;
  uint8_t Pause_flag;
  float nav_vx;
  float nav_vy;
  float nav_wz;
  uint8_t nav_valid;
  uint8_t passage_flag;
  float passage_yaw_delta;
} Send_Data_RC_NEW;
#endif
#pragma pack()

/* 内部适配格式长度检查；不作为 sentry_tunnel_gimbal 的线上载荷。 */
#ifdef USE_DUAL_RC
_Static_assert(sizeof(Send_Data_RC) == 34, "内部导航适配包必须为 34 字节");
#define Send_Data_Up                                    Send_Data_RC
#elifdef USE_DUAL_RC_NEW
_Static_assert(sizeof(Send_Data_RC_NEW) == 35, "内部导航适配包必须为 35 字节");
#define Send_Data_Up                                    Send_Data_RC_NEW
#endif

typedef struct {
  Robot_Mode_e robot_mode;       // 机器人工作状态
  Control_Mode_e control_mode;   // 控制模式
  Sentry_Mode_e sentry_mode;    //哨兵姿态

  #ifdef USE_DUAL_RC
    RC_ctrl_t *rc_data;               // 遥控器数据,初始化时返回
  #elifdef USE_DUAL_RC_NEW
    VT13_RC_t *vt13_rc_data;
  #endif
  referee_info_t* referee_data;     // 用于获取裁判系统的数据
  Vision_Receive_s* vision_recv_data;
  // 导航小电脑接在云台板 UART7, 底盘板不再直接持有导航串口实例;
  // 导航速度和过洞字段经 CAN1 0x210 转发获取。
  SuperCapInstance* super_cap;
  ChassisInstance* chassis;
  GimbalInstance* gimbal;
  ShootInstance* shoot;
} RobotInstance;


/**
 * @brief 机器人初始化,请在开启rtos之前调用.这也是唯一需要放入main函数的函数
 *
 */
void RobotInit();

/**
 * @brief 机器人任务,放入实时系统以一定频率运行,内部会调用各个应用的任务
 *
 */
void RobotTask();
