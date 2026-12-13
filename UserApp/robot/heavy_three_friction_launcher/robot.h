//
// heavy_three_friction_launcher —— 发射机构 + 云台台架测试机器人
// 只包含「云台 + 发射机构」，不含底盘、超级电容、裁判系统
//

#pragma once

#include "gimbal.h"
#include "shoot.h"
#include "referee.h"
#include "master_process.h"

#if defined(USE_DUAL_RC)
#include "remote_control.h"
#endif

typedef enum {
  ROBOT_POWER_OFF = 0,
  ROBOT_POWER_ON,
} Robot_Mode_e;



typedef struct {
  Robot_Mode_e robot_mode;  // 机器人整体工作状态

#if defined(USE_DUAL_RC)
  RC_ctrl_t *rc_data;  // 旧版 DJI 遥控(DBUS)数据指针, 是长度为 2 的数组, 用 rc_data[TEMP]
#else
  void *rc_data;  // 未定义宏时的缺省回退
#endif

  // 台架不接底盘/超电, 但接了裁判系统: 只取 0x0207 弹速(和 robot_id 判在线)
  referee_info_t *referee_data;

  GimbalInstance *gimbal;
  ShootInstance *shoot;
  Vision_Receive_s *vision_recv_data;
} RobotInstance;

/**
 * @brief 机器人初始化，会在 StartROBOTTASK 中调用
 */
void RobotInit();

/**
 * @brief 机器人任务，200Hz 运行
 */
void RobotTask();

RobotInstance *getRobot();
