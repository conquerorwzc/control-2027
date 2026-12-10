#include "robot.h"

#include "board_protocol.h"
#include "can_comm.h"
#include "components/chassis/chassis_steering/chassis.h"
#include "general_def.h"
#include "referee.h"
#include "robot_config.h"
#include "user_lib.h"
#define USECANREMOTE 1  // 是否使用云台板的遥控数据
/* 拨轮死区：中位附近(±300/660)判为跟随，右拨超过死区才进小陀螺。 */
#define CHASSIS_MODE_DIAL_DEADBAND 300
/* 左摇杆死区与满量程：原始值超出 ±DEADBAND 才出力，超出部分线性拉伸回满量程。 */
#define CHASSIS_STICK_DEADBAND 50.0f
#define CHASSIS_STICK_FULL_SCALE 660.0f
/* 小陀螺自转速度：wz 指令单位与满杆一致(42×660)，拨到 ROTATE 档即按此值固定自转，
 * 平移仍由左摇杆决定。拨轮向左为反向同速。转得太慢/太快改这里。
 * 5000 → 15000：乘三（原值约半杆自转，现在接近满杆 54%）。 */
#define CHASSIS_ROTATE_WZ 15000.0f
/* 跟随前馈增益：wz 指令 / (云台头部角速度 rad/s)。
 * 标定方法见下方 CalcFollowFeedforwardGain() 注释；先置 0（关闭），标定后再填。 */
#define CHASSIS_FOLLOW_FF_GAIN 0.0f
static RobotInstance *robot;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static Chassis_Ctrl_Cmd_s *chassis_ctrl_cmd;

#if RUDDER_CALIB_MODE
static RC_ctrl_t *rc_data;  // 仅舵轮标定模式使用本地遥控器
#endif

/* Intermediate variables calculated by private functions */
static float angle = 0;
CANCommInstance *can_comm_instance = NULL;
static const GimbalToChassis_s *rx = NULL;
static ChassisToGimbal_s tx;
static float last_send = 0.0f;
// static  DJIMotorInstance* debug_motor;

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle() {
    //没有双板就不设置
  if (!CANCommIsOnline(can_comm_instance)) {
    chassis_ctrl_cmd->offset_angle = 0.0f;
    chassis_ctrl_cmd->big_yaw_lock_enable = 0U;
    return;
  }
  chassis_ctrl_cmd->big_yaw_lock_enable = rx->big_yaw_lock_enable;
  // 两种模式均以小 Yaw 当前枪口朝向为正向：大 Yaw 关节角 + 小 Yaw 相对中位偏角。
  // 锁大 Yaw 仅固定大 Yaw 电机，不把底盘的平移/跟随方向固定在小 Yaw 中位。
  angle = (float)rx->gimbal_yaw_angle + (float)rx->small_yaw_delta_x10 * 0.1f;
  float delta = angle - YAW_ALIGN_DEG ;
  if (delta > 180.0f) {
    delta -= 360.0f;
  } else if (delta <= -180.0f) {
    delta += 360.0f;
  }
  // 转换为底盘相对所选平移正向的偏角。
  chassis_ctrl_cmd->offset_angle = -delta;
  // 只由小 Yaw 偏角给出的平移正朝向（小陀螺时用）：δ 是小 Yaw 相对中位的偏角，
  // 正负号与 offset_angle 保持一致（顺时针为正）。
  chassis_ctrl_cmd->small_yaw_offset_angle = -(float)rx->small_yaw_delta_x10 * 0.1f;
}

/**
 * @brief 控制输入为遥控器(仅台架标定时)的模式和控制量设置
 *
 */
#if RUDDER_CALIB_MODE
static void RemoteControlSet() {
  // 台架阶段无云台:右拨杆中/上 -> FREE(直通底盘系), 下 -> 失能
  // 不用 ROTATE:其 offset_angle 补偿依赖云台数据,无云台时会让平移方向歪
  if (switch_is_mid(rc_data[TEMP].rc.switch_right) ||
      switch_is_up(rc_data[TEMP].rc.switch_right)) {
    chassis_ctrl_cmd->chassis_mode = CHASSIS_FREE;
  } else {
    chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
  }
  chassis_ctrl_cmd->vx = 60.0f * (float)rc_data[TEMP].rc.rocker_l_;
  chassis_ctrl_cmd->vy = 60.0f * (float)rc_data[TEMP].rc.rocker_l1;
  chassis_ctrl_cmd->wz = 42.0f * (float)rc_data[TEMP].rc.rocker_r_;
}
#endif  // RUDDER_CALIB_MODE

/**
 * @brief 给摇杆原始值(±660)加死区：中位附近输出 0，超出部分线性拉伸回满量程。
 *        直接截断会在越过死区时产生阶跃，拉伸可保持满速不变且不跳变。
 */
static float StickDeadband(int16_t raw) {
  const float deadband = CHASSIS_STICK_DEADBAND;
  float value = (float)raw;
  if (value > -deadband && value < deadband) {
    return 0.0f;
  }
  value -= (value > 0.0f) ? deadband : -deadband;
  return value * (CHASSIS_STICK_FULL_SCALE / (CHASSIS_STICK_FULL_SCALE - deadband));
}

// 解析底盘板收到的遥控数据
static void DualBoardCtrlSet() {
  if (!CANCommIsOnline(can_comm_instance)) {
    return;
  }
  CANCommGet(can_comm_instance);
  chassis_ctrl_cmd->vx = 60.0f * StickDeadband(rx->vx_stick);
  chassis_ctrl_cmd->vy = 60.0f * StickDeadband(rx->vy_stick);
  chassis_ctrl_cmd->wz = 42.0f * (float)rx->wz_stick;
  // 云台板右拨杆中/上位均使能底盘，拨轮左右两侧对称：正向/反向小陀螺，中位跟随
  if (switch_is_mid(rx->switch_right) || switch_is_up(rx->switch_right)) {
    if (rx->dial > CHASSIS_MODE_DIAL_DEADBAND) {
      chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
      // 小陀螺：自转速度固定，平移仍由左摇杆决定（底盘侧会按剩余轮速能力削减平移）。
      chassis_ctrl_cmd->wz = CHASSIS_ROTATE_WZ;
    } else if (rx->dial < -CHASSIS_MODE_DIAL_DEADBAND) {
      // 反向小陀螺：与正向对称，只是自转方向取反。
      chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
      chassis_ctrl_cmd->wz = -CHASSIS_ROTATE_WZ;
    } else {
      chassis_ctrl_cmd->chassis_mode = CHASSIS_FOLLOW;
      // 跟随前馈：把云台头部的 Yaw 角速度直接叠加到底盘自转指令上，
      // 抵消跟随环对"云台正在转"这件事的滞后；P 环只修残差。
      chassis_ctrl_cmd->wz +=
          CHASSIS_FOLLOW_FF_GAIN * ((float)rx->gimbal_yaw_rate_x100 * 0.01f);
    }
  }
  chassis_ctrl_cmd->SuperCapBoost = rx->super_cap_boost;
}

#if 0
/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet() {
  chassis_ctrl_cmd->vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300;  // 系数待测
  chassis_ctrl_cmd->vy = rc_data[TEMP].key[KEY_PRESS].s * 300 - rc_data[TEMP].key[KEY_PRESS].d * 300;

  gimbal_ctrl_cmd->yaw += (float)rc_data[TEMP].mouse.x / 660 * 10;  // 系数待测
  gimbal_ctrl_cmd->pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

  switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3)  // Z键设置弹速
  {
    case 0:
      shoot_ctrl_cmd->bullet_speed = 15;
      break;
    case 1:
      shoot_ctrl_cmd->bullet_speed = 18;
      break;
    default:
      shoot_ctrl_cmd->bullet_speed = 30;
      break;
  }
  switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4)  // E键设置发射模式
  {
    case 0:
      shoot_ctrl_cmd->load_mode = LOAD_STOP;
      break;
    case 1:
      shoot_ctrl_cmd->load_mode = LOAD_1_BULLET;
      break;
    case 2:
      shoot_ctrl_cmd->load_mode = LOAD_3_BULLET;
      break;
    default:
      shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE;
      break;
  }
  switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2)  // F键开关摩擦轮
  {
    case 0:
      shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
      break;
    default:
      shoot_ctrl_cmd->friction_mode = FRICTION_ON;
      break;
  }
  switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4)  // C键设置底盘速度
  {
    case 0:
      chassis_ctrl_cmd->chassis_speed_buff = 40;
      break;
    case 1:
      chassis_ctrl_cmd->chassis_speed_buff = 60;
      break;
    case 2:
      chassis_ctrl_cmd->chassis_speed_buff = 80;
      break;
    default:
      chassis_ctrl_cmd->chassis_speed_buff = 100;
      break;
  }
  switch (rc_data[TEMP].key[KEY_PRESS].shift)  // 待添加 按shift允许超功率 消耗缓冲能量
  {
    case 1:

      break;

    default:

      break;
  }
}
#endif

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler() {
#if USECANREMOTE
  // 依赖云台板数据:双板通信离线则底盘失能
  if (!CANCommIsOnline(can_comm_instance)) {
    chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    LOGERROR("[CMD] Emergency Stop! DualBoardComm Lost");
  }
  // 云台板右拨杆向下 -> 底盘失能
  if (switch_is_down(rx->switch_right)) {
    chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
  }
#else
  // 台架阶段:本地遥控器右拨杆向下 -> 底盘失能
  static uint8_t last_down = 0;
  uint8_t down = switch_is_down(rc_data[TEMP].rc.switch_right);
  if (down) {
    chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    if (!last_down) LOGERROR("[CMD] emergency stop!");
  }
  last_down = down;
#endif
}

void RobotInit() {
  // 要在云台和底盘任务开始之前完成该任务的初始化
  vTaskDelay(CAN_COMM_TASK_INIT_TIME);
  // 初始化CAN接收
  can_comm_instance = CANCommInit(&comm_config);
  rx = (const GimbalToChassis_s *)CANCommGet(can_comm_instance);
  robot = (RobotInstance *)zmalloc(sizeof(RobotInstance));

#if RUDDER_CALIB_MODE
  // 仅舵轮标定模式需要本地遥控器；正常运行时底盘只接受云台板经 CAN3 下发的指令
#ifdef STM32F407xx
  robot->rc_data = RemoteControlInit(&huart3);  // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
#elifdef STM32H7
  robot->rc_data = RemoteControlInit(&huart5);  // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
#endif
#endif

  // robot->referee_data = RefereeInit(&huart7);  // 裁判系统初始化

  // robot->super_cap = SuperCapInit(&super_cap_config);

  // #if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
  //   robot->gimbal = GimbalInit(&gimbal_init_config);
  //   robot->shoot = ShootInit(&shoot_init_config);
  // #endif

#if RUDDER_CALIB_MODE
  LOGWARNING("[robot] RUDDER CALIB MODE: steering disabled, push the left stick forward to check wheel direction");
#endif

  robot->chassis = ChassisInit(&chassis_init_config);
  if (robot->chassis == NULL) {
    LOGERROR("[robot] steering chassis initialization failed");
    return;
  }

  // 初始化控制命令指针
  chassis_ctrl_cmd = &robot->chassis->chassis_ctrl_cmd;
#if RUDDER_CALIB_MODE
  rc_data = robot->rc_data;
#endif
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask() {
#if RUDDER_CALIB_MODE
  // 标定模式使用本地遥控器
  RemoteControlSet();
  const uint8_t enable = chassis_ctrl_cmd->chassis_mode == CHASSIS_FREE && RemoteControlIsOnline();
  chassis_ctrl_cmd->chassis_mode = enable ? CHASSIS_RUDDER_CALIB : CHASSIS_POWER_OFF;
  return;
#else
  // 底盘板不接遥控器,控制量全部来自云台板经 CAN3 下发的数据
  // 根据gimbal的反馈值计算云台和底盘正方向的夹角             ,不需要传参,通过static私有变量完成
  CalcOffsetAngle();
  DualBoardCtrlSet();
  // MouseKeySet();
  EmergencyHandler();  // 处理模块离线和遥控器急停等紧急情况
#endif
}

static void Chassis_CANCommSend() {
  referee_info_t *ref = GetReferee();
  tx.chassis_power_limit = ref->GameRobotState.chassis_power_limit;
  tx.buffer_energy = ref->PowerHeatData.buffer_energy;
  tx.shooter_heat = ref->PowerHeatData.shooter_17mm_barrel_heat;
  tx.heat_limit = ref->GameRobotState.shooter_barrel_heat_limit;
#ifdef CHASSIS_STEERING_HKUST
  tx.super_cap_voltage_x100 = 0U;  // HKUST 协议回传电容能量，未提供电压字段
#else
  tx.super_cap_voltage_x100 = robot->chassis->super_cap != NULL
                                 ? (uint16_t)(robot->chassis->super_cap->cap_msg.cap_v * 100.0f)
                                 : 0U;
#endif
  tx.robot_id = (uint8_t)ref->GameRobotState.robot_id;
  tx.super_cap_mode = (uint8_t)robot->chassis->super_cap_mode;
  // 实测自转速度（四轮正解），供云台大 Yaw 做小陀螺反向补偿；夹到 int16 防溢出。
  float wz_report = FK_Wz;
  if (wz_report > 32767.0f)
    wz_report = 32767.0f;
  else if (wz_report < -32767.0f)
    wz_report = -32767.0f;
  tx.chassis_yaw_rate = (int16_t)wz_report;
  CANCommSend(can_comm_instance, (uint8_t *)&tx);
}

void RobotTask() {
  if (chassis_ctrl_cmd == NULL) {
    return;
  }
  RobotCMDTask();
  ChassisTask();
    //进行了降频
  if (DWT_GetTimeline_s() - last_send >= 0.01f) {
    last_send = DWT_GetTimeline_s();
    Chassis_CANCommSend();
  }
}
