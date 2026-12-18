#include "robot.h"

#include <string.h>

#include "comm.h"
#include "robot_config.h"

#include "bsp_dwt.h"
#include "user_lib.h"

#include "robot.h"

#include <string.h>

#include "comm.h"
#include "robot_config.h"

#include "bsp_dwt.h"
#include "user_lib.h"

#if !defined(ONE_BOARD)
#define COMM_PERIOD_100HZ_MS 10.0f
#define COMM_PERIOD_50HZ_MS 20.0f
#define COMM_PERIOD_20HZ_MS 50.0f

static CommLostMonitor_s comm_lost_monitor;

static Buzzer_Beep_Config_s LineMakeBeep(CommLostId_e id) {
  static const uint16_t freq[COMM_LOST_ID_NUM] = {
      [COMM_LOST_UP_MAIN] = DoFreq,
      [COMM_LOST_FETCH_MAIN] = ReFreq,
      [COMM_LOST_UP_MOTION] = MiFreq,
      [COMM_LOST_FETCH_MOTION] = FaFreq,
      [COMM_LOST_UP_GAMESTATE] = SoFreq,
      [COMM_LOST_FETCH_GAMESTATE] = LaFreq,
  };

  Buzzer_Beep_Config_s beep = {
      .frequency = SoFreq,
      .count = COMM_LOST_BEEP_NUM,
      .loudness = COMM_LOST_BEEP_LOUDNESS,
  };

  if (id < COMM_LOST_ID_NUM) {
    beep.frequency = freq[id];
  }
  return beep;
}

static void LineInit(CommLostLine_s* line, const CommLostLineConfig_s* config) {
  if (line == NULL || config == NULL) return;

  line->comm = config->comm;
  line->id = config->id;
  line->beep = LineMakeBeep(config->id);
  line->armed = 0;
  line->last_online = 0;
}

static void MonitorInit(CommLostMonitor_s* monitor, const CommLostLineConfig_s* configs) {
  if (monitor == NULL || configs == NULL) return;

  for (size_t i = 0; i < COMM_LOST_LOCAL_LINE_NUM; i++) {
    LineInit(&monitor->lines[i], &configs[i]);
  }
}

static uint8_t LineNotifyLost(CommLostLine_s* line) {
  if (line == NULL) return 0;
  return BuzzerBeepWithConfig(&line->beep);
}

static void LineTask(CommLostLine_s* line) {
  if (line == NULL || line->comm == NULL) return;

  if (!line->armed) {
    if (!CANCommHasReceived(line->comm)) return;

    line->armed = 1;
    line->last_online = 1;
  }

  uint8_t is_online = CANCommIsOnline(line->comm);
  if (is_online) {
    line->last_online = 1;
    return;
  }

  if (line->last_online && LineNotifyLost(line)) {
    line->last_online = 0;
  }
}

static void MonitorTask(CommLostMonitor_s* monitor) {
  if (monitor == NULL) return;

  for (size_t i = 0; i < sizeof(monitor->lines) / sizeof(monitor->lines[0]); i++) {
    LineTask(&monitor->lines[i]);
  }
}

static uint8_t CommPeriodElapsed(float now_ms, float* last_ms, float period_ms) {
  if (now_ms - *last_ms < period_ms) {
    return 0;
  }

  *last_ms = now_ms;
  return 1;
}

void RobotCommInit(RobotInstance* robot) {
  if (robot == NULL) return;

#if defined(GIMBAL_BOARD)
  robot->chassis_upload_data = (Chassis_Upload_Data_s*)zmalloc(sizeof(Chassis_Upload_Data_s));
  robot->chassis_fetch_data = (Chassis_Fetch_Data_s*)zmalloc(sizeof(Chassis_Fetch_Data_s));

  /* demo 没有真实底盘/超电: 分配占位对象, 供通讯结构体字段引用(与 sjtu 云台板做法一致) */
  robot->chassis = (ChassisInstance*)zmalloc(sizeof(ChassisInstance));
  robot->super_cap = (SuperCapInstance*)zmalloc(sizeof(SuperCapInstance));

  robot->main_comm = CANCommInit(&gimbal_main_comm_conf);
  robot->motion_comm = CANCommInit(&gimbal_motion_comm_conf);
  robot->gamestate_comm = CANCommInit(&gimbal_gamestate_comm_conf);
  const CommLostLineConfig_s gimbal_lost_configs[COMM_LOST_LOCAL_LINE_NUM] = {
      {robot->main_comm, COMM_LOST_UP_MAIN},
      {robot->motion_comm, COMM_LOST_UP_MOTION},
      {robot->gamestate_comm, COMM_LOST_UP_GAMESTATE},
  };
  MonitorInit(&comm_lost_monitor, gimbal_lost_configs);
#elif defined(CHASSIS_BOARD)
  robot->chassis_upload_data = (Chassis_Upload_Data_s*)zmalloc(sizeof(Chassis_Upload_Data_s));
  robot->chassis_fetch_data = (Chassis_Fetch_Data_s*)zmalloc(sizeof(Chassis_Fetch_Data_s));

  robot->main_comm = CANCommInit(&chassis_main_comm_conf);
  robot->motion_comm = CANCommInit(&chassis_motion_comm_conf);
  robot->gamestate_comm = CANCommInit(&chassis_gamestate_comm_conf);
  const CommLostLineConfig_s chassis_lost_configs[COMM_LOST_LOCAL_LINE_NUM] = {
      {robot->main_comm, COMM_LOST_FETCH_MAIN},
      {robot->motion_comm, COMM_LOST_FETCH_MOTION},
      {robot->gamestate_comm, COMM_LOST_FETCH_GAMESTATE},
  };
  MonitorInit(&comm_lost_monitor, chassis_lost_configs);
#endif
}

void RobotCommTask(RobotInstance* robot) {
  if (robot == NULL || robot->main_comm == NULL || robot->motion_comm == NULL || robot->gamestate_comm == NULL) return;

  Chassis_Upload_Data_s* chassis_upload_data = robot->chassis_upload_data;
  Chassis_Fetch_Data_s* chassis_fetch_data = robot->chassis_fetch_data;
  if (chassis_upload_data == NULL || chassis_fetch_data == NULL) return;

  float now_ms = DWT_GetTimeline_ms();
  MonitorTask(&comm_lost_monitor);

#if defined(GIMBAL_BOARD)
  static SuperCap_Ctrl_Cmd_e last_local_cmd = SUPER_CAP_NORMAL;
  static float last_change_time = 0;
  static float last_fetch_main_send_time = -COMM_PERIOD_50HZ_MS;
  static float last_fetch_motion_send_time = -COMM_PERIOD_20HZ_MS;
  static float last_fetch_gamestate_send_time = -COMM_PERIOD_20HZ_MS;

  Chassis_Ctrl_Cmd_s* chassis_ctrl_cmd = &robot->chassis->chassis_ctrl_cmd;
  Gimbal_Ctrl_Cmd_s* gimbal_ctrl_cmd = &robot->gimbal->gimbal_ctrl_cmd;
  Shoot_Ctrl_Cmd_s* shoot_ctrl_cmd = &robot->shoot->shoot_ctrl_cmd;

  if (robot->super_cap->super_cap_ctrl_cmd != last_local_cmd) {
    last_change_time = now_ms;
    last_local_cmd = robot->super_cap->super_cap_ctrl_cmd;
  }

  chassis_fetch_data->motion.chassis_ctrl_cmd = *chassis_ctrl_cmd;
  chassis_fetch_data->main.super_cap_ctrl_cmd = robot->super_cap->super_cap_ctrl_cmd;
  chassis_fetch_data->main.gimbal_aligned = robot->update_flag.is_gimbal_aligned;
  chassis_fetch_data->gamestate.ui_status.ui_chassis_relative_angle_deg_x10 =
      (int16_t)(robot->offset_angle * 10.0f);
  chassis_fetch_data->gamestate.ui_status.robot_mode = (uint8_t)robot->robot_mode;
  chassis_fetch_data->gamestate.ui_status.gimbal_mode = (uint8_t)gimbal_ctrl_cmd->gimbal_mode;
  chassis_fetch_data->gamestate.ui_status.friction_mode = (uint8_t)shoot_ctrl_cmd->friction_mode;
  chassis_fetch_data->gamestate.ui_status.loader_mode = (uint8_t)shoot_ctrl_cmd->load_mode;
  chassis_fetch_data->gamestate.ui_status.fire_flag = 0; /* demo 无视觉, 恒 0 */
  chassis_fetch_data->gamestate.ui_status.fire_mode = 0; /* demo 无发射模式解析, 恒 0 */

  memcpy(&chassis_upload_data->main, CANCommGet(robot->main_comm), sizeof(chassis_upload_data->main));
  memcpy(&chassis_upload_data->motion, CANCommGet(robot->motion_comm), sizeof(chassis_upload_data->motion));
  memcpy(&chassis_upload_data->gamestate, CANCommGet(robot->gamestate_comm), sizeof(chassis_upload_data->gamestate));

  shoot_ctrl_cmd->initial_speed = chassis_upload_data->gamestate.bullet_speed;
  shoot_ctrl_cmd->shooter_barrel_heat = (uint16_t)chassis_upload_data->gamestate.shooter_17mm_barrel_heat;
  shoot_ctrl_cmd->shooter_barrel_heat_limit = (uint16_t)chassis_upload_data->gamestate.shoot_heat_limit;

  if (now_ms - last_change_time > 500.0f) {
    robot->super_cap->super_cap_ctrl_cmd = chassis_upload_data->main.super_cap_ctrl_cmd;
    last_local_cmd = chassis_upload_data->main.super_cap_ctrl_cmd;
  }

  if (CommPeriodElapsed(now_ms, &last_fetch_main_send_time, COMM_PERIOD_50HZ_MS)) {
    CANCommSend(robot->main_comm, (uint8_t*)&chassis_fetch_data->main);
    chassis_fetch_data->main.force_refresh_ui = 0;
  }
  if (CommPeriodElapsed(now_ms, &last_fetch_motion_send_time, COMM_PERIOD_20HZ_MS)) {
    CANCommSend(robot->motion_comm, (uint8_t*)&chassis_fetch_data->motion);
  }
  if (CommPeriodElapsed(now_ms, &last_fetch_gamestate_send_time, COMM_PERIOD_20HZ_MS)) {
    CANCommSend(robot->gamestate_comm, (uint8_t*)&chassis_fetch_data->gamestate);
  }

#elif defined(CHASSIS_BOARD)
  static float last_upload_main_send_time = -COMM_PERIOD_20HZ_MS;
  static float last_upload_motion_send_time = -COMM_PERIOD_100HZ_MS;
  static float last_upload_gamestate_send_time = -COMM_PERIOD_20HZ_MS;

  /* 收云台板发来的 fetch 数据(先原样收下, 以后接真实底盘时再消费) */
  memcpy(&chassis_fetch_data->main, CANCommGet(robot->main_comm), sizeof(chassis_fetch_data->main));
  memcpy(&chassis_fetch_data->motion, CANCommGet(robot->motion_comm), sizeof(chassis_fetch_data->motion));
  memcpy(&chassis_fetch_data->gamestate, CANCommGet(robot->gamestate_comm), sizeof(chassis_fetch_data->gamestate));

  /* H7 板上目前没有真实底盘/裁判系统: 先填测试数据, 用来验证链路 */
  chassis_upload_data->main.super_cap_ctrl_cmd = SUPER_CAP_NORMAL;
    if (robot->imu != NULL) {
        chassis_upload_data->motion.Pitch        = robot->imu->Pitch;         /* 度 */
        chassis_upload_data->motion.YawTotalAngle = robot->imu->YawTotalAngle; /* 度 */
        chassis_upload_data->motion.yaw_speed    = robot->imu->Gyro[2];       /* rad/s */
        chassis_upload_data->motion.max_theta    = 0.0f; 
    }
  chassis_upload_data->gamestate.bullet_speed = 0.0f;
  chassis_upload_data->gamestate.robot_id = 7;
  chassis_upload_data->gamestate.shooter_17mm_barrel_heat = 0;
  chassis_upload_data->gamestate.shoot_heat_limit = 0;

  if (CommPeriodElapsed(now_ms, &last_upload_main_send_time, COMM_PERIOD_20HZ_MS)) {
    CANCommSend(robot->main_comm, (uint8_t*)&chassis_upload_data->main);
  }
  if (CommPeriodElapsed(now_ms, &last_upload_motion_send_time, COMM_PERIOD_100HZ_MS)) {
    CANCommSend(robot->motion_comm, (uint8_t*)&chassis_upload_data->motion);
  }
  if (CommPeriodElapsed(now_ms, &last_upload_gamestate_send_time, COMM_PERIOD_20HZ_MS)) {
    CANCommSend(robot->gamestate_comm, (uint8_t*)&chassis_upload_data->gamestate);
  }
#endif
}
#else
void RobotCommInit(RobotInstance* robot) { (void)robot; }
void RobotCommTask(RobotInstance* robot) { (void)robot; }
#endif