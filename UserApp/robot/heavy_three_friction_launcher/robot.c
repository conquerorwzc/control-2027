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
*            6) bench_dbg 调试快照, 供 Ozone / watch 观察
******************************************************************************
*/

#include "robot.h"
#include "robot_config.h"

#include "bsp_log.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "user_lib.h"
#include "remote_control.h"
#include "controller.h"  // ErrorType_e / PID_MOTOR_BLOCKED_ERROR
#include "dmmotor.h"     // 拨盘: 达妙 DM-J4310

#include <math.h>

/* 拨盘(4310)状态 —— 全部用达妙量纲: 角度 rad, 转速 rad/s, 力矩 N·m */
static DMMotorInstance *loader;      // 拨盘电机实例
static float loader_target_rad;      // 角度环目标(电机累计角, rad)
static uint8_t loader_busy;          // 1 = 上一发还没走到位
static float   loader_start_angle = 0.0f;   /* 触发瞬间的电机总角 */
static uint32_t loader_step_ms;      // 上一次增加目标的时间戳(连发节拍 / 调试用)
static uint8_t loader_mode;          // Bench_Loader_Mode_e, 只给 bench_dbg 看

/* 拨盘手动微调(停火档左摇杆左右)状态 */
static uint8_t loader_trim_active;    // 1 = 正在接管拨盘角度目标
static float loader_trim_origin_rad;  // 本次推杆起点的角度(rad)
static float loader_trim_target_rad;  // 微调目标(rad)
static uint32_t loader_trim_last_ms;  // 上一次更新时间戳(算目标变化率)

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

/* ===调试数据都在里面==== */
volatile BenchDebug_s bench_dbg;

//=======摇杆归一化=======
static float BenchStickNorm(int16_t raw, float deadband) {
  float v = (float)raw;

  if (fabsf(v) <= deadband)
      return 0.0f;

  float mag = (fabsf(v) - deadband) / (BENCH_STICK_FULL_SCALE - deadband);
  if (mag > 1.0f) mag = 1.0f;

  return (v > 0.0f) ? mag : -mag;
}

/**
 * @brief 遥控映射: 云台 + 三只摩擦轮
 *        云台: 右摇杆 -> 目标角累加(IMU 绝对角反馈)
 *        发射: 左拨杆 上=停火, 中=单发, 下=连发
 *
 *        拨盘不在这里下发: 拨盘是达妙 4310, 由 BenchLoaderTask() 直接驱动,
 *        每帧把 shoot 的 load_mode 拉回 LOAD_STOP, 让 shoot_standard 只当摩擦轮控制器用
 *        (它内部那只 3508 loader_motor 是占位, 不能给它发角度目标)。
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
  gimbal_ctrl_cmd->yaw += -YAW_STICK_STEP_DEG * (float)rc_data[TEMP].rc.rocker_r_;
  gimbal_ctrl_cmd->pitch += PITCH_STICK_STEP_DEG * (float)rc_data[TEMP].rc.rocker_r1;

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
  uint8_t stick_down = (stick <= STICK_DOWN_THRESHOLD);
  uint8_t stick_up   = (stick >= STICK_UP_THRESHOLD);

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

  /* 拨盘交给下面的达妙 4310 控制, shoot 这一路永远停 */
#if USE_DM_LOADER
  shoot_ctrl_cmd->load_mode = LOAD_STOP;   /* DM 拨盘时由 BenchLoaderTask 接管 */
#endif
}

/**
 * @brief 拨盘微调(停火档, 左摇杆左右)
 *        推杆: 目标 = 推杆起点 + 归一化偏转 × 满杆行程, 按 LOADER_TRIM_SLEW_DPS 爬
 *        松手: 目标冻结, 走到位就交回"停在原地"
 *        偏移是相对量, 每次推杆都从当前实际角重新取起点, 所以反复推不会越积越远
 */
static void BenchLoaderTrim(uint32_t now, float angle) {
  if (loader == NULL) return;
  float norm = BenchStickNorm(rc_data[TEMP].rc.rocker_l_, LOADER_TRIM_DEADBAND);
  /* 微调行程/爬升率都以"拨盘角度"给, 乘传动比换成电机角(rad) */
  float limit = LOADER_TRIM_MAX_OFFSET_DEG * DM_LOADER_REDUCTION * DEGREE_2_RAD;
  float slew = LOADER_TRIM_SLEW_DPS * DM_LOADER_REDUCTION * DEGREE_2_RAD;

  float dt = (float)(now - loader_trim_last_ms) / 1000.0f;
  loader_trim_last_ms = now;
  if (dt > 0.1f) dt = 0.1f;  // 掉帧/断点后限幅

  if (norm == 0.0f) {
    if (!loader_trim_active) {  // 没推杆: 就停在当前角度(角度环误差 0, 相当于松开)
      loader_target_rad = angle;
      return;
    }
    /* 松手: 目标冻结, 这段偏移走完就结束 */
    if (fabsf(loader_target_rad - angle) <= DM_LOADER_ARRIVE_RAD) {
      loader_trim_active = 0;
      loader_target_rad = angle;
    }
    return;
  }

  if (!loader_trim_active) {  // 刚推杆: 以当前实际角为起点
    loader_trim_active = 1;
    loader_trim_origin_rad = angle;
    loader_trim_target_rad = angle;
  }

  float desired = loader_trim_origin_rad + norm * limit;
  LIMIT_MIN_MAX(desired, loader_trim_origin_rad - limit, loader_trim_origin_rad + limit);

  float step = slew * dt;
  float delta = desired - loader_trim_target_rad;
  LIMIT_MIN_MAX(delta, -step, step);
  loader_trim_target_rad += delta;
  loader_target_rad = loader_trim_target_rad;
}

/**
 * @brief 拨盘控制(达妙 DM-J4310): 目标角度 -> 位置环 -> 速度环 -> 力矩
 *
 *        左拨杆 上=停火: 拨盘停在原地, 左摇杆左右微调
 *                中=单发: 左摇杆下拨一次走一发(60°), 回中前不重复
 *                下=连发: 按住左摇杆向下, 每 DM_LOADER_BURST_MS 走一发
 *        左摇杆上推 = 退一发(走回一发), 卡弹时的人工脱困入口
 *
 *        到位门限: 上一发没走到 DM_LOADER_ARRIVE_RAD 以内, 单发/连发都不放行下一发,
 *                  这样卡弹时目标不会一发一发越叠越远, 脱卡瞬间就不会猛冲。
 *
 *        目标永远按"目标角 + 一发"累加, 不用实际角, 和 shoot_dm_single 的做法一致:
 *        实际角在容差内来回摆, 按实际角累加会让齿相位逐发漂移。
 *
 *        必须放在 ShootTask() 之后调用: shoot_standard 每帧都会操作它自己那只占位 3508,
 *        拨盘真正的输出由这里覆盖(占位电机和 4310 是两个完全不同的实例)。
 */
static void BenchLoaderTask(void) {
  if (loader == NULL) return;
  uint32_t now = DWT_GetTimeline_ms();
  float angle = loader->measure.total_angle;
  uint8_t sw = rc_data[TEMP].rc.switch_left;
  int16_t stick = rc_data[TEMP].rc.rocker_l1;

  /* 上电保护 / 遥控掉线: 直接卸力, 目标跟随实际角, 恢复后不会朝远处冲 */
  if (!bench_rc_ready) {
    DMMotorStop(loader);
    loader_target_rad = angle;
    loader_busy = 0;
    loader_trim_active = 0;
    loader_trim_last_ms = now;
    loader_mode = BENCH_LOADER_IDLE;
    return;
  }

  /* 到没到位: 只看角度误差 */
  if (loader_busy && fabsf(loader_target_rad - angle) <= DM_LOADER_ARRIVE_RAD) {
    loader_busy = 0;
  }
  if (!loader_busy) {
    loader_mode = BENCH_LOADER_IDLE;
  }

  if (switch_is_up(sw)) {
    /* ---------------- 停火档 ----------------
     * 拨盘停在原地(角度环误差 0), 左右推杆才微调。
     * 停火档同时当作卡弹的人工复位: 清掉到位阻塞, 切回单发/连发可以直接打。 */
    loader_busy = 0;
#if USE_DM_LOADER
    BenchLoaderTrim(now, angle);
#endif
    loader_mode = (loader_trim_active || BenchStickNorm(rc_data[TEMP].rc.rocker_l_, LOADER_TRIM_DEADBAND) != 0.0f)
                      ? BENCH_LOADER_TRIM
                      : BENCH_LOADER_IDLE;
  } else {
    loader_trim_active = 0;
    loader_trim_last_ms = now;

    if (switch_is_mid(sw)) {
      /* 单发档: 左摇杆下拨的一瞬间走一发, 回中前不重复触发 */
      if (stick <= STICK_DOWN_THRESHOLD && stick_armed && !loader_busy) {
        loader_target_rad += DM_LOADER_STEP_RAD;
        loader_busy = 1;
        loader_step_ms = now;
        stick_armed = 0;
        loader_mode = BENCH_LOADER_SINGLE;
      }
    } else {
      /* 连发档: 按住向下, 每 DM_LOADER_BURST_MS 走一发(还要等上一发到位) */
      if (stick <= STICK_DOWN_THRESHOLD && !loader_busy &&
          (uint32_t)(now - loader_step_ms) >= DM_LOADER_BURST_MS) {
        loader_target_rad += DM_LOADER_STEP_RAD;
        loader_busy = 1;
        loader_step_ms = now;
        loader_mode = BENCH_LOADER_BURST;
      }
    }

    /* 左摇杆上推 = 退一发: 不受到位门限限制, 就是给卡弹留的人为出口 */
    if (stick >= STICK_UP_THRESHOLD && stick_armed) {
      loader_target_rad -= DM_LOADER_STEP_RAD;
      loader_busy = 1;
      loader_step_ms = now;
      stick_armed = 0;
      loader_mode = BENCH_LOADER_REVERSE;
    }
  }

  /* 摇杆回中(上下都没推)解锁下一次触发 */
  if (stick > STICK_RELEASE_THRESHOLD && stick < STICK_UP_RELEASE_THRESHOLD) {
    stick_armed = 1;
  }

  /* 达妙报错(>=8: 过压/欠压/过流/过温/通讯丢失等): 卸力等人工检查, 不给力矩 */
  if (loader->measure.state >= 8u) {
    DMMotorStop(loader);
    loader_target_rad = angle;
    loader_busy = 0;
    return;
  }

  /* 位置环 + 速度环, 结果就是 N·m 力矩; 达妙驱动层负责发出去 */
  DMMotorOuterLoop(loader, ANGLE_LOOP);
  DMMotorEnable(loader);
  DMMotorSetPIDRef(loader, loader_target_rad);
  DMMotorSetRef(loader, loader->motor_controller.final_output);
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
  #if USE_DM_LOADER
  shoot_ctrl_cmd->load_mode = LOAD_STOP;   /* DM 拨盘时由 BenchLoaderTask 接管 */
#endif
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

  /* ---------------- 裁判系统: 只取 0x0207 弹速 ----------------
   * 串口见 robot_config.h 的 BENCH_REFEREE_UART, 默认 USART6(115200 8N1).
   * 注意: RefereeInit 内部注册串口回调 + 守护进程, 收不到数据不会阻塞主流程,
   * 只是 ShootData 一直是 0, 所以弹速要配合 bench_dbg.referee_online 一起看 */
  robot->referee_data = RefereeInit(BENCH_REFEREE_UART);

  /* ---------------- 云台 + 发射（初始化） ----------------
   * 云台反馈固定走 C 板 IMU(OTHER_FEED: 角度 Pitch/YawTotalAngle, 角速度 Gyro) */
  robot->gimbal = GimbalInit(&gimbal_init_config);
  robot->shoot = ShootInit(&shoot_init_config);

  /* ---------------- 拨盘: 达妙 DM-J4310 ----------------
   * 注册在这里, os_task.c 里紧接着 RobotInit() 调用的 DMMotorTaskInit() 才会给它建发送任务。
   * 初始化后目标 = 当前角度, 上电不会动; 遥控在线之前由 BenchLoaderTask() 卸力。 */
#if USE_DM_LOADER
  loader = DMMotorInit(&dm_loader_motor_config);
#endif
  loader_target_rad = loader->measure.total_angle;
  loader_trim_target_rad = loader_target_rad;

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
#if USE_DM_LOADER
  shoot_ctrl_cmd->load_mode = LOAD_STOP;   /* DM 拨盘时由 BenchLoaderTask 接管 */
#endif
  gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;

  /* 拨盘微调的计时基准, 避免上电瞬间就触发一次周期重设 */
  loader_trim_last_ms = DWT_GetTimeline_ms();
  loader_step_ms = loader_trim_last_ms;
  /* 云台目标角在第一次拿到在线遥控时用 IMU 当前角初始化(见 RemoteControlSet) */
  gimbal_target_init = 0;
}

/**
 * @brief 调试快照: 每帧刷新 bench_dbg, Ozone / watch 里看这一个结构就够
 */
static void BenchUpdateDebug(void) {
  DJIMotorInstance *yaw = robot->gimbal->yaw_motor;
  DJIMotorInstance *pitch = robot->gimbal->pitch_motor;

  bench_dbg.rc_online = RemoteControlIsOnline();
  bench_dbg.sw_left = rc_data[TEMP].rc.switch_left;
  bench_dbg.sw_right = rc_data[TEMP].rc.switch_right;
  bench_dbg.rocker_l1 = rc_data[TEMP].rc.rocker_l1;
  bench_dbg.rocker_l_ = rc_data[TEMP].rc.rocker_l_;
  bench_dbg.rocker_r_ = rc_data[TEMP].rc.rocker_r_;
  bench_dbg.rocker_r1 = rc_data[TEMP].rc.rocker_r1;
  bench_dbg.dial = rc_data[TEMP].rc.dial;
  bench_dbg.stick_armed = stick_armed;
  bench_dbg.loader_mode = loader_mode;
  bench_dbg.loader_busy = loader_busy;

  /* 云台: 反馈已经切回 IMU, 这里直接给 IMU 的绝对角和陀螺(°/s), 目标角也放出来好对比 */
  bench_dbg.yaw_angle = robot->gimbal->gimbal_IMU_data->YawTotalAngle;
  bench_dbg.pitch_angle = robot->gimbal->gimbal_IMU_data->Pitch;
  bench_dbg.yaw_speed = robot->gimbal->gimbal_IMU_data->Gyro[2] * RAD_2_DEGREE;
  bench_dbg.pitch_speed = robot->gimbal->gimbal_IMU_data->Gyro[0] * RAD_2_DEGREE;
  /* 云台输出: yaw 是 GM6020(电流原始值 -> N·m); pitch 可能是 GM6020 也可能是达妙 */
  bench_dbg.yaw_torque = (float)yaw->measure.real_current * GM6020_CURRENT_2_AMP * GM6020_TORQUE_CONST;
  if (robot->gimbal->pitch_dm_motor != NULL) {
    /* 达妙: 反馈力矩已经是 N·m, 输出也是 N·m */
    bench_dbg.pitch_torque = robot->gimbal->pitch_dm_motor->measure.torque;
    bench_dbg.pitch_out = robot->gimbal->pitch_dm_motor->motor_controller.final_output;
  } else if (pitch != NULL) {
    /* GM6020: 反馈电流 ±16384 ↔ ±3A, 再乘 0.741 N·m/A, 满量程 ±2.22 N·m */
    bench_dbg.pitch_torque = (float)pitch->measure.real_current * GM6020_CURRENT_2_AMP * GM6020_TORQUE_CONST;
    bench_dbg.pitch_out = pitch->motor_controller.final_output;
  } else {
    bench_dbg.pitch_torque = 0.0f;
    bench_dbg.pitch_out = 0.0f;
  }
  bench_dbg.yaw_target = gimbal_ctrl_cmd->yaw;
  bench_dbg.pitch_target = gimbal_ctrl_cmd->pitch;

  /* 拨盘调试: 按实际使用的电机取数 (USE_DM_LOADER=1 达妙, =0 3508), 未初始化时清零 */
#if USE_DM_LOADER
  if (loader != NULL) {
    bench_dbg.loader_angle = loader->measure.total_angle;
    bench_dbg.loader_target = loader_target_rad;
    bench_dbg.loader_err = loader_target_rad - loader->measure.total_angle;
    bench_dbg.loader_speed = loader->measure.velocity;
    bench_dbg.loader_torque = loader->measure.torque;
    bench_dbg.loader_out = loader->motor_controller.final_output;
    bench_dbg.loader_state = loader->measure.state;
    bench_dbg.loader_t_mos = (uint8_t)loader->measure.T_Mos;
    bench_dbg.loader_t_rotor = (uint8_t)loader->measure.T_Rotor;
    bench_dbg.loader_trim_norm = BenchStickNorm(rc_data[TEMP].rc.rocker_l_, LOADER_TRIM_DEADBAND);
    bench_dbg.loader_trim_target = loader_trim_target_rad;
    bench_dbg.loader_trim_active = loader_trim_active;
  } else
#endif
  {
    DJIMotorInstance *ld = (robot->shoot != NULL) ? robot->shoot->loader_motor : NULL;
    if (ld != NULL) {
      /* 3508: 角度/转速为 度、度/秒; 电流原始值 ±16384 ↔ ±3A, 再乘 Kt 约 0.18 N·m/A */
      bench_dbg.loader_angle = ld->measure.total_angle;
      bench_dbg.loader_target = ld->motor_controller.angle_PID.Ref;
      bench_dbg.loader_err = ld->motor_controller.angle_PID.Ref - ld->measure.total_angle;
      bench_dbg.loader_speed = ld->measure.speed_aps;
      bench_dbg.loader_torque = (float)ld->measure.real_current * (3.0f / 16384.0f) * 0.18f;
      bench_dbg.loader_out = ld->motor_controller.final_output;
      bench_dbg.loader_state = 1;
      bench_dbg.loader_t_mos = 0;
      bench_dbg.loader_t_rotor = ld->measure.temperature;
    } else {
      bench_dbg.loader_angle = 0.0f;
      bench_dbg.loader_target = 0.0f;
      bench_dbg.loader_err = 0.0f;
      bench_dbg.loader_speed = 0.0f;
      bench_dbg.loader_torque = 0.0f;
      bench_dbg.loader_out = 0.0f;
      bench_dbg.loader_state = 0;
      bench_dbg.loader_t_mos = 0;
      bench_dbg.loader_t_rotor = 0;
    }
    bench_dbg.loader_trim_norm = 0.0f;
    bench_dbg.loader_trim_target = 0.0f;
    bench_dbg.loader_trim_active = 0;
  }

  /* 裁判系统 0x0207: 原始弹速 + 在线标志
   * 用 CmdID 判断而不是 robot_id: 台架上主控可能没配机器人 ID(读出来是 0),
   * 但只要有帧进来 CmdID 就会被刷新, 这样不会误判成"离线" */
  bench_dbg.referee_online = (robot->referee_data->CmdID != 0) ? 1 : 0;
  bench_dbg.bullet_speed = robot->referee_data->ShootData.initial_speed;
  /* 裁判只在发弹后刷新弹速, 没发弹时是 0, 所以另外存一个"最近一次有效值" */
  if (bench_dbg.bullet_speed > 0.1f) {
    bench_dbg.bullet_speed_hold = bench_dbg.bullet_speed;
  }

  for (int i = 0; i < FRICTION_NUM; i++) {
    bench_dbg.fric_ref[i] = shoot_inst->friction_motor[i]->motor_controller.pid_ref;
    bench_dbg.fric_out[i] = shoot_inst->friction_motor[i]->motor_controller.final_output;
    bench_dbg.fric_stop[i] = (shoot_inst->friction_motor[i]->stop_flag == MOTOR_STOP) ? 1 : 0;
    bench_dbg.fric_speed[i] = shoot_inst->friction_motor[i]->measure.speed_aps;
    bench_dbg.fric_current[i] = shoot_inst->friction_motor[i]->measure.real_current;
    bench_dbg.fric_temp[i] = shoot_inst->friction_motor[i]->measure.temperature;

    /* 轮面线速度 = |°/s| * (π/180) * R / i, 目标侧用同样换算方便对比 */
    bench_dbg.fric_v[i] =
        fabsf(bench_dbg.fric_speed[i]) / FRICTION_GEAR_RATIO * BENCH_DEG2RAD * FRICTION_WHEEL_RADIUS_M;
    bench_dbg.fric_v_ref[i] =
        fabsf(bench_dbg.fric_ref[i]) / FRICTION_GEAR_RATIO * BENCH_DEG2RAD * FRICTION_WHEEL_RADIUS_M;
    /* 跟踪比: |实际| / |目标|, 目标为 0(停火)时置 0 避免除零 */
    bench_dbg.fric_track[i] =
        (fabsf(bench_dbg.fric_ref[i]) > 1.0f) ? fabsf(bench_dbg.fric_speed[i]) / fabsf(bench_dbg.fric_ref[i]) : 0.0f;
  }
}

/* 台架控制指令: 只处理遥控映射、急停, 不涉及底盘 */
static void RobotCMDTask(void) {
  RemoteControlSet();
  LoaderBlockedHandler();
  EmergencyHandler();

  /* 把裁判测到的弹速喂给发射模块. 现在 bullet_speed_mode = DISABLE_BULLET_SPEED,
   * 这个值只用于观察; 以后要做弹速闭环, 把它改成 ENABLE_BULLET_SPEED 即可,
   * 但注意裁判弹速要发弹之后才有数, 上电第一发之前是 0 */
  shoot_ctrl_cmd->initial_speed = bench_dbg.bullet_speed_hold;
}

void RobotTask() {
  /* pitch 达妙电机: 必经路径上的使能保活.
   * 放在最前面, 不受 bench_arm / 云台模式影响; 失能就每 500ms 补发 0xFC,
   * 保证上电顺序怎么变(板子先上电/电机后上电)都能激活 */
  if (robot != NULL && robot->gimbal != NULL && robot->gimbal->pitch_dm_motor != NULL) {
    static uint32_t pitch_en_cnt = 0;
    if (robot->gimbal->pitch_dm_motor->measure.state != 1u && (++pitch_en_cnt % 500u) == 0u) {
      DMMotorReEnable(robot->gimbal->pitch_dm_motor);
    }
  }

  RobotCMDTask();
  GimbalTask();          // 云台: IMU 反馈, 目标角已经在 RemoteControlSet 里累加好
  ShootTask();           // 三只摩擦轮(拨盘由 shoot 内部已停, 占位电机)
  LoaderAngleTrimTask(); // 必须在 ShootTask 之后: 覆盖拨盘的 LOAD_STOP 目标
#if USE_DM_LOADER
  BenchLoaderTask();     // 拨盘 4310: 必须在 ShootTask 之后, 覆盖拨盘输出
#endif
  BenchUpdateDebug();
}

RobotInstance *getRobot() {
  return robot;
}
