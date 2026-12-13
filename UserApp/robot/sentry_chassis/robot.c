#include "robot.h"

#include "board_protocol.h"
#include "buzzer.h"
#include <string.h>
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
/* 小陀螺侧漂前馈增益：只在小陀螺(ROTATE)模式生效。
 * 物理：底盘自转角速度 wz 与四轮滚动角动量耦合(陀螺进动)产生稳态侧倾，进而稳态漂移；
 *       漂移速度 drift = K·wz·(vy, -vx)，恒垂直于当前速度矢量：
 *         - 前进(vy) → 左右漂(vx)：逆时针→左漂、顺时针→右漂；
 *         - 左右(vx) → 前后漂(vy)：逆时针→向右前漂/向左后漂，顺时针相反。
 * 补偿：vx += -K·wz·vy，vy += +K·wz·vx（等大反向抵消，两方向共用一个 K）。
 * 标定：先置 0 关闭；确认漂移方向后 K 取正，逐步加到直行不偏；方向相反则 K 取负。
 * 垂直补偿占比 = K·wz；当前 K=8.5e-6、wz=15000 时约 12.75%。 */
#define CHASSIS_DRIFT_FF_GAIN 0.0000085f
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
// 角度高速报文（500 Hz，独立 ID）；掉线时退回用主报文的字段。
static CANCommInstance *angle_comm_instance = NULL;
static const GimbalAngleFast_s *rx_angle_fast = NULL;
static const SentryGimbalToChassis_s *sentry_rx;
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
  // 优先用 500 Hz 的角度高速报文（0.1° 量化，延时 2 ms）；该链路掉线时退回主报文。
  if (angle_comm_instance != NULL && CANCommIsOnline(angle_comm_instance)) {
    CANCommGet(angle_comm_instance);
    angle = (float)rx_angle_fast->gimbal_yaw_angle_x10 * 0.1f +
            (float)rx_angle_fast->small_yaw_delta_x10 * 0.1f;
  } else {
    angle = (float)rx->gimbal_yaw_angle + (float)rx->small_yaw_delta_x10 * 0.1f;
  }
  float delta = angle - YAW_ALIGN_DEG ;
  if (delta > 180.0f) {
    delta -= 360.0f;
  } else if (delta <= -180.0f) {
    delta += 360.0f;
  }
  // 转换为底盘相对所选平移正向的偏角。
  chassis_ctrl_cmd->offset_angle = -delta;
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

// 用导航速度替代遥控输入；只在 robot 层适配，保留原舵轮解算。
static float NavCommandLimit(float value) {
  if (value > MAX_WHEEL_SPEED) return MAX_WHEEL_SPEED;
  if (value < -MAX_WHEEL_SPEED) return -MAX_WHEEL_SPEED;
  return value;
}

static uint8_t NavValueValid(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000U) != 0x7f800000U;
}

static void NavigatorControlSet(float nav_vx, float nav_vy, float nav_wz, uint8_t nav_valid) {
  const Chassis_Param_s *param = &chassis_init_config.chassis_param;
  const float linear_gain = 1000.0f * param->wheel_reduction_ratio * RAD_2_DEGREE / param->wheel_radius;
  // 与原 ±1 轮组模型匹配的自转倍率，不改变 component 层几何模型。
  const float angular_gain = linear_gain * (param->wheel_base + param->track_width) * 0.00025f;
  const uint8_t valid = nav_valid && NavValueValid(nav_vx) && NavValueValid(nav_vy) && NavValueValid(nav_wz);
  // 导航：前/左/逆时针；现有组件：右/前/顺时针。offset_angle 继续负责云台系转换。
  chassis_ctrl_cmd->vx = valid ? NavCommandLimit(-nav_vy * linear_gain) : 0.0f;
  chassis_ctrl_cmd->vy = valid ? NavCommandLimit(nav_vx * linear_gain) : 0.0f;
  chassis_ctrl_cmd->wz = valid ? NavCommandLimit(-nav_wz * angular_gain) : 0.0f;
  chassis_ctrl_cmd->chassis_mode = CHASSIS_FREE;
}

// 解析底盘板收到的遥控数据
static void DualBoardCtrlSet() {
  if (!CANCommHasReceived(can_comm_instance) || !CANCommIsOnline(can_comm_instance)) {
    return;
  }
  CANCommGet(can_comm_instance);
  robot->control_mode = (switch_is_mid(sentry_rx->switch_left) || switch_is_up(sentry_rx->switch_left))
                            ? NAVIGATOR_MODE : MANUAL_MODE;
  chassis_ctrl_cmd->SuperCapBoost = rx->super_cap_boost;
  if (robot->control_mode == NAVIGATOR_MODE) {
    NavigatorControlSet(sentry_rx->nav_vx, sentry_rx->nav_vy, sentry_rx->nav_wz, sentry_rx->nav_valid);
    return;
  }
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
  // 小陀螺侧漂前馈：陀螺进动耦合出的漂移恒垂直于当前速度矢量(前进→左右、左右→前后)，
  // 只在小陀螺模式生效(其余模式 wz≈0)。K 见宏 CHASSIS_DRIFT_FF_GAIN。
  if (chassis_ctrl_cmd->chassis_mode == CHASSIS_ROTATE) {
    const float vx_ff = -CHASSIS_DRIFT_FF_GAIN * chassis_ctrl_cmd->wz * chassis_ctrl_cmd->vy;
    const float vy_ff = +CHASSIS_DRIFT_FF_GAIN * chassis_ctrl_cmd->wz * chassis_ctrl_cmd->vx;
    chassis_ctrl_cmd->vx += vx_ff;
    chassis_ctrl_cmd->vy += vy_ff;
  }
  chassis_ctrl_cmd->SuperCapBoost = rx->super_cap_boost;
}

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
  if (!CANCommHasReceived(can_comm_instance) || !CANCommIsOnline(can_comm_instance)) {
    chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    LOGERROR("[CMD] Emergency Stop! DualBoardComm Lost");
  }
  // 云台板右拨杆向下 -> 底盘失能
  if (!sentry_rx->rc_online ||
      !(switch_is_down(sentry_rx->switch_left) || switch_is_mid(sentry_rx->switch_left) ||
        switch_is_up(sentry_rx->switch_left)) ||
      !(switch_is_mid(rx->switch_right) || switch_is_up(rx->switch_right))) {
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

static void NotifyControlModeChange(void) {
  static uint8_t mode_seen;
  static SentryControlMode_e last_mode;
  if (chassis_ctrl_cmd->chassis_mode == CHASSIS_POWER_OFF) {
    mode_seen = 0U;
    return;
  }
  if (mode_seen && last_mode == MANUAL_MODE && robot->control_mode == NAVIGATOR_MODE)
    BuzzerBeep(1);
  last_mode = robot->control_mode;
  mode_seen = 1U;
}

void RobotInit() {
  // 要在云台和底盘任务开始之前完成该任务的初始化
  vTaskDelay(CAN_COMM_TASK_INIT_TIME);
  // 初始化CAN接收
  can_comm_instance = CANCommInit(&comm_config);
  sentry_rx = (const SentryGimbalToChassis_s *)CANCommGet(can_comm_instance);
  rx = &sentry_rx->remote;
  // 角度高速链路：4 字节、500 Hz，只用来算 offset_angle
  angle_comm_instance = CANCommInit(&angle_comm_config);
  rx_angle_fast = (const GimbalAngleFast_s *)CANCommGet(angle_comm_instance);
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
  EmergencyHandler();  // 处理模块离线和遥控器急停等紧急情况
  NotifyControlModeChange();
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
