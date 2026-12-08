/**
******************************************************************************
* @file    robot.c
* @brief   heavy_three_friction_launcher —— 云台 + 三摩擦轮发射机构台架
*          只初始化云台(yaw/pitch)与发射机构(3 摩擦轮 + 1 拨盘)
*          不初始化底盘、超级电容、也不依赖裁判系统数据
*
*          遥控: DBUS (C 板 USART3, 100kbps 9bit+偶校验)
*          无裁判系统: 不读裁判报文; 热量上限与当前热量直接写进
*          Shoot_Ctrl_Cmd_s, 由 shoot.c 的 SIMULLATE_CONTROL 模式本地模拟
*
*          云台: 反馈用 C 板 IMU(绝对角 + 陀螺), 悬停/限位见 robot_config.h;
*          右摇杆直接累加到目标角上, 目标角第一次由当前 IMU 角初始化, 并夹在软限位里.
*
*          左拨杆三档: 下=停火 / 中=单发 / 上=连发
*          发弹触发: 左摇杆向下拨动(rocker_l1, 单发档一次一发, 连发档按住连续发)
*
*          拨盘电机: 达妙 DM-J4310(2EC), 1:1 直连拨盘, CAN1 master 0x00 / slave 0x01,
*          MIT 力矩模式. 角度/转速/力矩全部是达妙量纲(rad, rad/s, N·m):
*            3 只摩擦轮仍然走 shoot_standard(3508 + C620), 拨盘由本文件直接驱动.
*            shoot 里那只 loader_motor 只是占位, load_mode 每帧都被拉回 LOAD_STOP.
*
*          安全/调试补丁(见文末说明):
*            1) 上电先全停, 首次收到遥控数据且在线后才放开
*            2) 拨盘"到位门限": 上一发没走完不放行下一发, 卡弹时目标不再叠加
*            3) 左摇杆上推 = 退一发, 卡弹时的人工脱困入口
*            4) 状态日志只在变化时打印(原来 200Hz 每帧都打)
*            5) 云台目标角: pitch 夹在 PITCH_MIN/MAX_ANGLE, yaw 夹在 ±YAW_SOFT_LIMIT
*            ******************************************************************************
*/

#include "robot.h"
#include "robot_config.h"

#include "bsp_log.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "user_lib.h"
#include "remote_control.h"
#include "controller.h"  // ErrorType_e / PID_MOTOR_BLOCKED_ERROR

#include <math.h>

/* 拨盘(4310)状态 —— 全部用达妙量纲: 角度 rad, 转速 rad/s, 力矩 N·m */
static uint8_t loader_busy;          // 1 = 上一发还没走到位
static float   loader_start_angle = 0.0f;   /* 触发瞬间的电机总角 */

/* 拨盘手动微调(停火档左摇杆左右)状态 */

#define LOADER_STEP_DONE_DEG   5000.0f   /* 走满这么多电机角视为这一发完成 */

static RobotInstance *robot;

static Gimbal_Ctrl_Cmd_s *gimbal_ctrl_cmd;
static Shoot_Ctrl_Cmd_s *shoot_ctrl_cmd;
static ShootInstance *shoot_inst;//云台，三摩擦，拨盘，发射指令

static RC_ctrl_t *rc_data;  // 遥控器数据，TEMP 为当前帧

/* 左摇杆回中锁: 1=允许触发, 0=已触发过一次, 回中后解锁 */
static uint8_t stick_armed = 1;

/* 上电保护: 0=还没收到过在线遥控, 保持全停 */
static uint8_t bench_rc_ready = 0;

static uint8_t gimbal_target_init = 0;  // 首次拿到在线遥控时, 用当前 IMU 角把目标初始化一次

//=======摇杆归一化=======
static float BenchStickNorm(int16_t raw, float deadband) {
  float v = (float)raw;
    
  if (fabsf(v) <= deadband)
      return 0.0f;

  float mag = (fabsf(v) - deadband) / (660.0f - deadband);
  if (mag > 1.0f) mag = 1.0f;

  return (v > 0.0f) ? mag : -mag;
}

/**
 * @brief 遥控映射: 云台 + 三只摩擦轮
 *        云台: 右摇杆 -> 目标角累加(IMU 绝对角反馈)
 *        发射: 左拨杆 上=停火, 中=单发, 下=连发
 *
 *        拨盘就是 shoot 内部那只 3508(CAN1 id 4), 由 shoot_standard 按 load_mode 驱动,
 *        停火档(上档)另外由 LoaderAngleTrimTask() 接管做角度微调。
 */
static void BenchMarkShot(void);
static void RemoteControlSet(void) {
  /* 上电后还没拿到过在线遥控: 一切保持停机, 不累加云台角、不动电机 */
  if (!bench_rc_ready) return;

  /* ---------------- 云台 ----------------
   * 反馈源: C 板 IMU(绝对角 + 陀螺).
   * 摇杆直接累加到目标角上(原来台架的写法):
   *   横轴 rocker_r_  -> yaw,  纵轴 rocker_r1 -> pitch;
   *   每单位杆量对应的角度在 robot_config.h 的 YAW/PITCH_STICK_STEP_DEG.
   * 第一次拿到在线遥控时用当前 IMU 角初始化目标, 否则上电会朝 0° 冲.
   * 目标夹在 PITCH_MIN/MAX_ANGLE 和 ±YAW_SOFT_LIMIT 里, 防止撞机械限位. */
  if (!gimbal_target_init) {
    gimbal_ctrl_cmd->yaw = robot->gimbal->gimbal_IMU_data->YawTotalAngle;
    gimbal_ctrl_cmd->pitch = robot->gimbal->gimbal_IMU_data->Pitch;
    gimbal_target_init = 1;
  }

  gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
  gimbal_ctrl_cmd->yaw += (-0.004f) * (float)rc_data[TEMP].rc.rocker_r_;
  gimbal_ctrl_cmd->pitch += (-0.00008f)   * (float)rc_data[TEMP].rc.rocker_r1;

  if (gimbal_ctrl_cmd->yaw > YAW_SOFT_LIMIT) {
    gimbal_ctrl_cmd->yaw = YAW_SOFT_LIMIT;
  } else if (gimbal_ctrl_cmd->yaw < -YAW_SOFT_LIMIT) {
    gimbal_ctrl_cmd->yaw = -YAW_SOFT_LIMIT;
  }

  if (gimbal_ctrl_cmd->pitch > PITCH_MAX_ANGLE) {
    gimbal_ctrl_cmd->pitch = PITCH_MAX_ANGLE;
  } else if (gimbal_ctrl_cmd->pitch < PITCH_MIN_ANGLE) {
    gimbal_ctrl_cmd->pitch = PITCH_MIN_ANGLE;
  }

  /* ---------------- 摩擦轮 ----------------
   * 上档 = 停火: 三只摩擦轮停(shoot.c 里 SHOOT_OFF 会直接 DJIMotorStop)
   * 中档(单发) / 下档(连发): 摩擦轮一直转, 转速由 robot_config.h 的
   * shoot_param.friction_speed 决定(shoot.c 不读 cmd 里的 friction_speed 字段) */
  /* 摩擦轮开关(上档停, 中/下档转) */
  if (switch_is_up(rc_data[TEMP].rc.switch_left)) {
    shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
    shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
    gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
  } else {
    shoot_ctrl_cmd->shoot_mode = SHOOT_ON;
    shoot_ctrl_cmd->friction_mode = FRICTION_ON;
  }

  /* ---------------- 拨盘: 每帧先置 LOAD_STOP, 再按档位放行 ----------------
   * 否则上一帧的单发指令会一直留在命令结构体里, 变成自动连发 */
  shoot_ctrl_cmd->load_mode = LOAD_STOP;

  int16_t stick = rc_data[TEMP].rc.rocker_l1;
  uint8_t stick_down = (stick <= -300);//左摇杆拨下以及回中的标准
  uint8_t stick_up   = (stick >= -150);

  /* 上一发只要走过 LOADER_STEP_DONE_DEG 就算完成, 没走完不放行新触发 */
  if (loader_busy) {
    float delta = fabsf(shoot_inst->loader_motor->measure.total_angle - loader_start_angle);
    if (delta >= LOADER_STEP_DONE_DEG) loader_busy = 0;
  }

  if (switch_is_up(rc_data[TEMP].rc.switch_left)) {
    /* 上档 = 停火: 保持 LOAD_STOP, 同时清掉到位阻塞(卡弹时人工复位) */
    loader_busy = 0;
  } else if (switch_is_mid(rc_data[TEMP].rc.switch_left)) {
    /* 中档 = 单发: 左摇杆下拨的一瞬间走一发, 回中前不重复触发 */
    if (stick_down && stick_armed && !loader_busy) {
      shoot_ctrl_cmd->load_mode = LOAD_1_BULLET;
      BenchMarkShot();
      stick_armed = 0;
    }
  } else {
    /* 下档 = 连发: 按住向下持续给连发, 节拍由 shoot.c 的 dead_time 控制 */
    if (stick_down && !loader_busy) {
      shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE;
      BenchMarkShot();
    }
  }

  /* 左摇杆上推 = 退一发(非停火档), 和单发共用回中锁 */
  if (!switch_is_up(rc_data[TEMP].rc.switch_left) && stick_up && stick_armed && !loader_busy) {
    shoot_ctrl_cmd->load_mode = LOAD_REVERSE;
    BenchMarkShot();
    stick_armed = 0;
  }

  /* 摇杆回中 -> 解锁下一次触发 */
  if (stick > STICK_RELEASE_THRESHOLD && stick < STICK_UP_RELEASE_THRESHOLD) {
    stick_armed = 1;
  }

}


/**
 * @brief 急停: 只在遥控器离线时触发
 *        (左拨杆下档已用于"停火", 不再兼作急停)
 *        日志只在状态切换时打印, 避免 200Hz 刷屏
 */
static void EmergencyHandler(void) {
  static uint8_t last_state = 0xFF;  // 0xFF=未知, 0=离线, 1=在线

  if (!RemoteControlIsOnline()) {
    robot->robot_mode = ROBOT_POWER_OFF;
    gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
    shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
    shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
    bench_rc_ready = 0;  // 掉线后又回到上电保护状态
    loader_busy = 0;
    /* 掉线期间可能有人手动掰过云台, 重新上线时用当前 IMU 角重新初始化目标角,
     * 避免恢复到旧目标时突然甩头 */
    gimbal_target_init = 0;
    if (last_state != 0) {
      LOGERROR("[CMD] bench emergency stop: RC offline!");
      last_state = 0;
    }
  } else {
    robot->robot_mode = ROBOT_POWER_ON;
    bench_rc_ready = 1;
    if (last_state != 1) {
      LOGINFO("[CMD] bench ready");
      last_state = 1;
    }
  }
}

/**
 * @brief 标记"已放行一发", 记录起始角度, 用于到位门限
 */
static void BenchMarkShot(void) {
  if (shoot_inst == NULL || shoot_inst->loader_motor == NULL) return;
  loader_start_angle = shoot_inst->loader_motor->measure.total_angle;
  loader_busy = 1;
}

/* ---------------- 拨盘: 堵转自动退一发 + 停火档角度微调 ---------------- */
#define LOADER_TRIM_REDUCTION   100.0f   /* 拨盘减速比 */
#define LOADER_TRIM_DONE_ERR    200.0f   /* 微调到位判定(电机角, 度) */

static uint8_t  lt_active = 0;      /* 1 = 正在接管拨盘角度环 */
static float    lt_target = 0.0f;   /* 接管期间下发的角度目标(电机角, 度) */
static float    lt_origin = 0.0f;   /* 本次推杆起点的角度 */
static uint32_t lt_last_ms = 0;     /* 上次更新时间戳 */
static uint8_t  lt_was_up = 0;      /* 上一帧左拨杆是否在停火档 */

/**
 * @brief 拨盘堵转处理: 速度环被置 BLOCKED 就倒转一发并清标志
 */
static void LoaderBlockedHandler(void) {
  if (shoot_inst == NULL || shoot_inst->loader_motor == NULL) return;
  PIDInstance *speed_pid = &shoot_inst->loader_motor->motor_controller.speed_PID;

  if (speed_pid->ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR) {
    shoot_ctrl_cmd->load_mode = LOAD_REVERSE;
    speed_pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
    speed_pid->ERRORHandler.ERRORCount = 0;
    BenchMarkShot();   /* 倒转后重新计一发 */
  }
}

/**
 * @brief 停火档: 左摇杆左右微调拨盘角度
 *        停火档 ShootTask 已经把拨盘 DJIMotorStop, 这里重新使能并覆盖成角度环绝对目标
 */
static void LoaderAngleTrimTask(void) {
  if (shoot_inst == NULL || shoot_inst->loader_motor == NULL) return;
  DJIMotorInstance *loader = shoot_inst->loader_motor;
  uint32_t now = DWT_GetTimeline_ms();

  uint8_t sw_up = switch_is_up(rc_data[TEMP].rc.switch_left);

  /* 上电保护 / 离线: 放手 */
  if (!bench_rc_ready) {
    lt_active = 0;
    lt_last_ms = now;
    lt_was_up = sw_up;
    return;
  }

  /* 停火档 -> 单发/连发档: 偏移清零, 当前实际角作为新基准 */
  if (lt_was_up && !sw_up) {
    lt_origin = loader->measure.total_angle;
    lt_target = lt_origin;
    lt_active = 0;
    lt_last_ms = now;
  }
  lt_was_up = sw_up;

  /* 不在停火档: 交给 shoot.c */
  if (!sw_up) {
    lt_active = 0;
    lt_last_ms = now;
    return;
  }

  float norm = BenchStickNorm(rc_data[TEMP].rc.rocker_l_, LOADER_TRIM_DEADBAND);

  /* 空闲(没推杆, 且上次偏移已走完): 不碰拨盘 */
  if (norm == 0.0f && !lt_active) {
    lt_last_ms = now;
    return;
  }

  /* 刚推杆: 以当前实际角度为起点 */
  if (norm != 0.0f && !lt_active) {
    lt_origin = loader->measure.total_angle;
    lt_target = lt_origin;
    lt_active = 1;
    lt_last_ms = now;
  }

  float dt = (float)(now - lt_last_ms) / 1000.0f;
  lt_last_ms = now;
  if (dt > 0.1f) dt = 0.1f;

  float limit = LOADER_TRIM_MAX_OFFSET_DEG * LOADER_TRIM_REDUCTION;
  float desired = (norm != 0.0f) ? (lt_origin + norm * limit) : lt_target;

  /* 目标变化率限幅 */
  float step = LOADER_TRIM_SLEW_DPS * LOADER_TRIM_REDUCTION * dt;
  float delta = desired - lt_target;
  if (delta > step) delta = step;
  if (delta < -step) delta = -step;
  lt_target += delta;

  if (lt_target > lt_origin + limit) lt_target = lt_origin + limit;
  if (lt_target < lt_origin - limit) lt_target = lt_origin - limit;

  /* 松手且偏移走完: 结束微调 */
  if (norm == 0.0f && fabsf(loader->measure.total_angle - lt_target) < LOADER_TRIM_DONE_ERR) {
    lt_active = 0;
    lt_last_ms = now;
    return;
  }

  DJIMotorEnable(loader);
  DJIMotorOuterLoop(loader, ANGLE_LOOP);
  DJIMotorSetPIDRef(loader, lt_target);
}

void RobotInit() {
  robot = (RobotInstance *)zmalloc(sizeof(RobotInstance));

  /* ---------------- 遥控器: DBUS ----------------
   * C 板(F407): USART3 = DBUS 口, 100kbps (9bit + 偶校验, 见 Hardware/stm32-f4/Src/usart.c) */
  robot->rc_data = (void *)RemoteControlInit(&huart3);
  rc_data = (RC_ctrl_t *)robot->rc_data;

  /* ---------------- 裁判系统: 已关闭 ----------------
   * 台架不需要热量/弹速/血量等数据, 原来的 0x0207 弹速读取也随调试快照一起删了,
   * 这里不再初始化 USART6, 省掉一个串口 + 守护进程 + 中断解析.
   * 需要恢复时把下面一行取消注释即可(串口宏仍在 robot_config.h 里) */
  robot->referee_data = NULL;
  // robot->referee_data = RefereeInit(BENCH_REFEREE_UART);

  /* ---------------- 云台 + 发射（初始化） ----------------
   * 云台反馈固定走 C 板 IMU(OTHER_FEED: 角度 Pitch/YawTotalAngle, 角速度 Gyro) */
  robot->gimbal = GimbalInit(&gimbal_init_config);
  robot->shoot = ShootInit(&shoot_init_config);


  gimbal_ctrl_cmd = &robot->gimbal->gimbal_ctrl_cmd;
  shoot_ctrl_cmd = &robot->shoot->shoot_ctrl_cmd;
  shoot_inst = robot->shoot;

  /* 台架: 不做弹速闭环, 热量用本地模拟控制.
   * 热量上限/当前热量由 cmd 直接给, 不经过裁判系统解析 */
  shoot_ctrl_cmd->bullet_speed_mode = DISABLE_BULLET_SPEED;
  shoot_ctrl_cmd->heat_mode = NO_CONTROL;//直接把热量控制关了，方便连发测试
  shoot_ctrl_cmd->shooter_barrel_heat_limit = 300;//已无效
  shoot_ctrl_cmd->shooter_barrel_heat = 0;//已无效
  shoot_ctrl_cmd->initial_speed = 0.0f;

  /* ---------------- 上电先全停 ----------------
   * 等第一次收到在线遥控(由 EmergencyHandler 置 bench_rc_ready)再放开,
   * 避免刚上电、DBUS 还没数据时就先给电机下指令 */
  shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
  shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
  gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;

  /* 云台目标角在第一次拿到在线遥控时用 IMU 当前角初始化(见 RemoteControlSet) */
  gimbal_target_init = 0;
}


/* 台架控制指令: 只处理遥控映射、急停, 不涉及底盘 */
static void RobotCMDTask(void) {
  RemoteControlSet();
  LoaderBlockedHandler();
  EmergencyHandler();

  /* 把裁判测到的弹速喂给发射模块. 现在 bullet_speed_mode = DISABLE_BULLET_SPEED,
   * 这个值只用于观察; 以后要做弹速闭环, 把它改成 ENABLE_BULLET_SPEED 即可,
   * 但注意裁判弹速要发弹之后才有数, 上电第一发之前是 0 */
  shoot_ctrl_cmd->initial_speed = 0.0f;   /* 弹速闭环未启用(调试快照已删除) */
}

void RobotTask() {
  /* pitch 达妙电机: 必经路径上的使能保活.
   * 放在最前面, 不受 bench_arm / 云台模式影响; 失能就每 500ms 补发 0xFC,
   * 保证上电顺序怎么变(板子先上电/电机后上电)都能激活 */
  if (robot != NULL && robot->gimbal != NULL && robot->gimbal->pitch_motor != NULL) {
    static uint32_t pitch_en_cnt = 0;
    if (robot->gimbal->pitch_motor->measure.state != 1u && (++pitch_en_cnt % 500u) == 0u) {
      DMMotorReEnable(robot->gimbal->pitch_motor);
    }
  }

  RobotCMDTask();
  GimbalTask();          // 云台: IMU 反馈, 目标角已经在 RemoteControlSet 里累加好
  ShootTask();           // 三只摩擦轮(拨盘由 shoot 内部已停, 占位电机)
  LoaderAngleTrimTask(); // 必须在 ShootTask 之后: 覆盖拨盘的 LOAD_STOP 目标
}

RobotInstance *getRobot() {
  return robot;
}
