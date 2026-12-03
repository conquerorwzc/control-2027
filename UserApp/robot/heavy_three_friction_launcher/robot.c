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
*          左拨杆三档: 下=停火 / 中=单发 / 上=连发
*          发弹触发: 左摇杆向下拨动(rocker_l1, 单发档一次一发, 连发档按住连续发)
*
*          安全/调试补丁(见文末说明):
*            1) 上电先全停, 首次收到遥控数据且在线后才放开
*            2) 拨盘"到位门限": 上一发没走完不放行下一发, 卡弹时目标不再叠加
*            3) 拨盘堵转标志被置位时自动倒转一发并清标志
*            4) 状态日志只在变化时打印(原来 200Hz 每帧都打)
*            5) yaw 增加 ±150° 软限位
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
#include "controller.h"      // ErrorType_e / PID_MOTOR_BLOCKED_ERROR

#include <math.h>

/* 拨盘到位门限: 一发对应电机角 60*100*(-1) = -6000°,
 * 走过 5000° 视为这一发已经完成; 没走完之前不放行下一发 */
#define LOADER_STEP_ANGLE_DEG   6000.0f
#define LOADER_STEP_DONE_DEG    5000.0f

static RobotInstance *robot;

static Gimbal_Ctrl_Cmd_s *gimbal_ctrl_cmd;
static Shoot_Ctrl_Cmd_s *shoot_ctrl_cmd;
static ShootInstance *shoot_inst;//云台，三摩擦，拨盘，发射指令

static RC_ctrl_t *rc_data;  // 遥控器数据，TEMP 为当前帧

/* 左摇杆回中锁: 1=允许触发, 0=已触发过一次, 回中后解锁 */
static uint8_t stick_armed = 1;

/* 上电保护: 0=还没收到过在线遥控, 保持全停 */
static uint8_t bench_rc_ready = 0;

/* 拨盘到位门限状态 */
static uint8_t loader_busy = 0;          // 1 = 上一发还没走完
static float loader_start_angle = 0.0f;  // 上一发触发瞬间的电机总角度

/* 拨盘手动微调(左摇杆左右)状态 */
static uint8_t loader_trim_active = 0;    // 1 = 正在接管拨盘角度环
static float loader_trim_target = 0.0f;   // 接管期间下发的角度目标(电机角, 度)
static float loader_trim_origin = 0.0f;   // 本次推杆起点的角度, 位置偏移的基准
static uint32_t loader_trim_last_ms = 0;  // 上一次更新的时间戳(算目标变化率)
static uint8_t loader_trim_was_up = 0;    // 上一帧左拨杆是否在停火档, 用于切档清零

static uint8_t gimbal_state = GIMBAL_STATE_OFF;
static uint8_t gimbal_zero_hold = 0;   // 右拨杆下档: 本档已经标过零, 避免按住时反复重标
static uint32_t gimbal_boot_ms = 0;    // 上电时刻, 用来给"等反馈"设上限
static float gimbal_yaw_zero = 0.0f;    // 校准时刻的 IMU 绝对 yaw(YawTotalAngle)
static float gimbal_pitch_zero = 0.0f;  // 校准时刻的 IMU 绝对 pitch
static float gimbal_yaw_rel = 0.0f;     // 相对零位的 yaw 目标
static float gimbal_pitch_rel = 0.0f;   // 相对零位的 pitch 目标
static uint32_t gimbal_last_ms = 0;     // 上一次更新云台目标的时间戳(算 dt 用)
static float bench_pitch_gravity_ff = 0.0f;  // pitch 重力补偿前馈值(原始电流), 由电机前馈通道读取
static float bench_yaw_friction_ff = 0.0f;   // yaw 摩擦前馈值(原始电流), 符号跟随实测转速

/* ===调试数据都在里面==== */
volatile BenchDebug_s bench_dbg;

/**
 * @brief 标记"已经放行一发", 记录起始角度, 用于到位门限
 */
static void BenchMarkShot(void) {
  loader_start_angle = shoot_inst->loader_motor->measure.total_angle;
  loader_busy = 1;
}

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
 * @brief 把"当前电机角度"设成 0° 点
 *        云台反馈已经切成电机编码器(gimbal_config.use_motor_feedback = 1),
 *        控制器比较的就是 measure.total_angle, 所以零位直接取电机角。
 *        上电那一刻的角度就是绝对零点 —— 台架挂着负载, 这样上电不会朝任何
 *        远处目标冲, 最安全。
 */
static void BenchGimbalRecalibrate(void) {
  gimbal_yaw_zero = robot->gimbal->yaw_motor->measure.total_angle;
  gimbal_pitch_zero = robot->gimbal->pitch_motor->measure.total_angle;
  gimbal_yaw_rel = 0.0f;
  gimbal_pitch_rel = 0.0f;
}

/**
 * @brief pitch 重力补偿前馈
 *        走 DJI 电机的 CURRENT_FEEDFORWARD 通道: dji_motor.c 在速度环输出之后
 *        直接叠加这个值, 不参与 PID 计算, 所以不会把积分带偏。
 *        输出 = GIMBAL_PITCH_GRAVITY_FF * cos(俯仰角), 俯仰角相对上电零点。
 *        停机时清零, 避免给已停止的电机挂一个常值。
 */
static void BenchPitchGravityFeedforward(void) {
  if (!bench_rc_ready) {
    bench_pitch_gravity_ff = 0.0f;
    return;
  }

  float pitch_deg = robot->gimbal->pitch_motor->measure.total_angle - gimbal_pitch_zero +
                    GIMBAL_PITCH_LEVEL_OFFSET;

  bench_pitch_gravity_ff = GIMBAL_PITCH_GRAVITY_FF * cosf(pitch_deg * BENCH_DEG2RAD);
}

/**
 * @brief yaw 摩擦前馈
 *        yaw 轴竖直, 重力不产生绕轴力矩, 所以这里不做"重力补偿", 只补摩擦/线缆拖拽。
 *        这类阻力的方向永远和转向相反, 所以取实测转速的符号, 而不是恒值
 *        (恒值会让云台在零位附近一直往一边爬, 停不下来)。
 *        转速死区内强制给 0, 静止时绝不发力。
 */
static void BenchYawFrictionFeedforward(void) {
  if (!bench_rc_ready) {
    bench_yaw_friction_ff = 0.0f;
    return;
  }

  float speed = robot->gimbal->yaw_motor->measure.speed_aps;  // 度/秒

  if (fabsf(speed) < GIMBAL_YAW_FF_DEADBAND_DPS) {
    bench_yaw_friction_ff = 0.0f;
    return;
  }

  bench_yaw_friction_ff = (speed > 0.0f) ? GIMBAL_YAW_FRICTION_FF : -GIMBAL_YAW_FRICTION_FF;
}

/**
 * @brief 云台摇杆映射(电机角度反馈版)
 *        横轴 rocker_r_  -> yaw
 *        纵轴 rocker_r1  -> pitch
 *
 *        右拨杆:
 *          上   = 回零位: 目标以 GIMBAL_MAX_RATE_DPS 限速回到 0 点, 摇杆无效
 *          中   = 摇杆控制: 满杆按 GIMBAL_MAX_RATE_DPS 走, 半杆按比例
 *          下   = 手动标零: 切进这一档的瞬间, 把两个电机的当前角度记成 0 点,
 *                 之后目标锁在 0 点不动(相当于"就停在这里, 这里就是零"), 摇杆无效
 *
 *        所有目标每帧变化都夹在 GIMBAL_MAX_RATE_DPS * dt 以内, 再夹在
 *        ±GIMBAL_YAW/PITCH_LIMIT_DEG 里, 所以不会一步冲到限位、也不会撞负载。
 */
static void GimbalStickTask(void) {
  if (!bench_rc_ready) return;  // 上电/离线: 什么都不做

  uint8_t sw = rc_data[TEMP].rc.switch_right;
  uint32_t now = DWT_GetTimeline_ms();

  float dt = (float)(now - gimbal_last_ms) / 1000.0f;
  gimbal_last_ms = now;
  if (dt > 0.1f) dt = 0.1f;  // 断点/掉帧后限幅

  /* 从停机回到使能: 按当前电机角度定零位。
   * 优先等两个电机都回过帧(feed_cnt != 0), 避免上电最初几毫秒 total_angle 还是 0、
   * 把零点标到 0 度上去; 但最长只等 GIMBAL_ZERO_WAIT_MS ——
   * 台架上可能只接了部分电机, 不能因为另一个电机没数据就把整个云台锁死。
   * 没反馈的那一路零点会停在 0、目标也是 0, PID 误差为 0, 不会乱动。 */
  if (gimbal_state == GIMBAL_STATE_OFF) {
    uint8_t feed_ok =
        (robot->gimbal->yaw_motor->feed_cnt != 0) && (robot->gimbal->pitch_motor->feed_cnt != 0);
    if (!feed_ok && (now - gimbal_boot_ms) < GIMBAL_ZERO_WAIT_MS) {
      gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
      return;
    }
    BenchGimbalRecalibrate();
    gimbal_state = GIMBAL_STATE_ON;
  }

  float step = GIMBAL_MAX_RATE_DPS * dt;  // 本帧允许的最大角度变化(度)

  if (switch_is_up(sw)) {
    gimbal_zero_hold = 0;
    /* ---------------- 上档: 限速回零 ---------------- */
    if (gimbal_yaw_rel > step) {
      gimbal_yaw_rel -= step;
    } else if (gimbal_yaw_rel < -step) {
      gimbal_yaw_rel += step;
    } else {
      gimbal_yaw_rel = 0.0f;
    }

    if (gimbal_pitch_rel > step) {
      gimbal_pitch_rel -= step;
    } else if (gimbal_pitch_rel < -step) {
      gimbal_pitch_rel += step;
    } else {
      gimbal_pitch_rel = 0.0f;
    }
  } else if (switch_is_down(sw)) {
    /* ---------------- 下档: 手动标零 ----------------
     * 只在本档的第一帧标一次: 按住不放时不能反复重标, 否则零点会一直跟着漂。
     * 标完 rel 归 0(Recalibrate 里做的), 目标就等于当前位置, 云台原地保持 */
    if (!gimbal_zero_hold) {
      BenchGimbalRecalibrate();
      gimbal_zero_hold = 1;
    }
  } else {
    /* ---------------- 中档: 摇杆改目标 ---------------- */
    gimbal_zero_hold = 0;  // 离开下档, 允许下次再标零
    float yaw_norm = BenchStickNorm(rc_data[TEMP].rc.rocker_r_, YAW_STICK_DEADBAND);
    float pitch_norm = BenchStickNorm(rc_data[TEMP].rc.rocker_r1, PITCH_STICK_DEADBAND);

    gimbal_yaw_rel += -yaw_norm * step;
    gimbal_pitch_rel += pitch_norm * step;
  }

  /* 软限位: 相对上电零点的行程, 防止撞负载 */
  if (gimbal_yaw_rel > GIMBAL_YAW_LIMIT_DEG) {
    gimbal_yaw_rel = GIMBAL_YAW_LIMIT_DEG;
  } else if (gimbal_yaw_rel < -GIMBAL_YAW_LIMIT_DEG) {
    gimbal_yaw_rel = -GIMBAL_YAW_LIMIT_DEG;
  }

  if (gimbal_pitch_rel > GIMBAL_PITCH_LIMIT_DEG) {
    gimbal_pitch_rel = GIMBAL_PITCH_LIMIT_DEG;
  } else if (gimbal_pitch_rel < -GIMBAL_PITCH_LIMIT_DEG) {
    gimbal_pitch_rel = -GIMBAL_PITCH_LIMIT_DEG;
  }

  /* 绝对目标 = 零位 + 相对目标 */
  gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
  gimbal_ctrl_cmd->yaw = gimbal_yaw_zero + gimbal_yaw_rel;
  gimbal_ctrl_cmd->pitch = gimbal_pitch_zero + gimbal_pitch_rel;
}

/**
 * @brief 发射侧遥控映射
 *        左拨杆: 上=停火, 中=单发, 下=连发
 *        发弹:   左摇杆向下拨动(rocker_l1 <= -300)
 *        退弹:   左摇杆向上拨动(rocker_l1 >= +300), 拨盘反向转一发
 */
static void RemoteControlSet(void) {
  /* 上电后还没拿到过在线遥控: 一切保持停机, 不累加云台角、不动电机 */
  if (!bench_rc_ready) return;

  int16_t stick = rc_data[TEMP].rc.rocker_l1;  // 左摇杆竖直轴(向下为负)
  uint8_t stick_down = (stick <= STICK_DOWN_THRESHOLD) ? 1 : 0;
  uint8_t stick_up = (stick >= STICK_UP_THRESHOLD) ? 1 : 0;

  /* ---------------- 摩擦轮 ----------------
   * 上档 = 停火: 三只摩擦轮连同拨盘一起停(shoot.c 里 SHOOT_OFF 会直接 DJIMotorStop)
   * 中档(单发) / 下档(连发): 摩擦轮一直转, 转速由 robot_config.h 的
   * shoot_param.friction_speed 决定(shoot.c 不读 cmd 里的 friction_speed 字段,
   * 所以这里不再下发转速, 拨轮微调也一并去掉) */
  if (switch_is_up(rc_data[TEMP].rc.switch_left)) {
    shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
    shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
  } else {
    shoot_ctrl_cmd->shoot_mode = SHOOT_ON;
    shoot_ctrl_cmd->friction_mode = FRICTION_ON;
  }

  /* ---------------- 拨盘到位门限 ----------------
   * 上一发只要走过 LOADER_STEP_DONE_DEG 就算完成; 没走完之前不放行新触发,
   * 这样卡弹时目标角不会一发一发越叠越远, 脱卡瞬间就不会猛冲 */
  if (loader_busy) {
    float delta = fabsf(shoot_inst->loader_motor->measure.total_angle - loader_start_angle);
    if (delta >= LOADER_STEP_DONE_DEG) loader_busy = 0;
  }

  /* ---------------- 拨盘 ----------------
   * 每帧先置 LOAD_STOP, 再按档位放行:
   * 否则上一帧的单发指令会一直留在命令结构体里, 变成每 1s 自动一发 */
  shoot_ctrl_cmd->load_mode = LOAD_STOP;

  if (switch_is_up(rc_data[TEMP].rc.switch_left)) {
    /* 上档 = 停火: 保持 LOAD_STOP 不发弹; 同时清掉到位阻塞, 作为卡弹时的人工复位 */
    loader_busy = 0;
  } else if (switch_is_mid(rc_data[TEMP].rc.switch_left)) {
    /* 单发档: 左摇杆拨下的一瞬间 -> 一发(6000° 电机角), 回中前不重复触发 */
    if (stick_down && stick_armed && !loader_busy) {
      shoot_ctrl_cmd->load_mode = LOAD_1_BULLET;
      BenchMarkShot();
      stick_armed = 0;
    }
  } else {
    /* 下档 = 连发: 左摇杆按住向下 -> 持续给连发, 500ms 节拍由 shoot.c 的 dead_time 控制 */
    if (stick_down && !loader_busy) {
      shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE;
      BenchMarkShot();
    }
  }

  /* ---------------- 左摇杆向上 = 退一发 ----------------
   * 非停火档下, 上推超过 +300 触发一次 LOAD_REVERSE(拨盘反向 60° = 电机 -6000°),
   * 和单发共用回中锁: 必须回中(|x| < 150)才能再触发下一次 */
  if (!switch_is_up(rc_data[TEMP].rc.switch_left) && stick_up && stick_armed && !loader_busy) {
    shoot_ctrl_cmd->load_mode = LOAD_REVERSE;
    BenchMarkShot();
    stick_armed = 0;
  }

  if (stick > STICK_RELEASE_THRESHOLD && stick < STICK_UP_RELEASE_THRESHOLD) {
    stick_armed = 1;  // 摇杆回到中位(上下都没推), 解锁下一次触发
  }
}

/**
 * @brief 拨盘堵转处理
 *        shoot.c 只对拨盘速度环启用了 PID_ErrorHandle, 但整个工程里没人读这个标志,
 *        这里读一次: 被置位就倒转一发(LOAD_REVERSE)并清标志, 让它自己退出来
 */
static void LoaderBlockedHandler(void) {
  PIDInstance *speed_pid = &shoot_inst->loader_motor->motor_controller.speed_PID;

  if (speed_pid->ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR) {
    shoot_ctrl_cmd->load_mode = LOAD_REVERSE;
    speed_pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
    speed_pid->ERRORHandler.ERRORCount = 0;

    /* 倒转后重新计一发, 避免接着被判"没走完" */
    BenchMarkShot();
    LOGERROR("[bench] loader blocked, reverse one step");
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
    shoot_ctrl_cmd->load_mode = LOAD_STOP;
    bench_rc_ready = 0;  // 掉线后又回到上电保护状态
    loader_busy = 0;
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

/** 到位判定: 目标与实际相差小于这个电机角(度), 视为这段微调已经走完 */
#define LOADER_TRIM_DONE_ERR 200.0f

/**
 * @brief 拨盘角度微调: 左摇杆左右 -> 拨盘角度, 位置式
 *
 * 发射那边一发 60° 是"当前实际角 + 一发"的相对量, 发完就归零; 微调沿用同一套
 * 相对基准, 所以切档时也要归零:
 *   按住:   目标角 = 推杆起点 + 偏转量 × 满杆偏移(本轴独立行程, 与发弹的 60° 无关)
 *   松手:   目标冻结在松手这一刻的值, 拨盘把这段走完就停住(不回弹)
 *   左拨杆 上档(停火) -> 中档(单发): 微调偏移清零, 当前实际角成为新的起点
 * 偏移由 norm ∈ [-1,1] 界定, 加上切档清零, 反复推杆不会越积越远。
 *
 * 必须放在 ShootTask() 之后调用: shoot.c 在 LOAD_STOP 下会把拨盘切到速度环、
 * 目标清 0, 这里再覆盖成"角度环 + 自己的绝对角度目标", 才不会两边抢。
 * 只在「停火档(左拨杆上档) + 摇杆左右推出死区」时接管:
 * 这时摩擦轮是停的, 手动拨拨盘对位最安全; 中档/下档交给 shoot.c 的发弹逻辑。
 * 注意停火档 ShootTask 会 DJIMotorStop 拨盘, 所以接管时要重新 DJIMotorEnable,
 * 否则给了目标也不出力。
 */
static void LoaderAngleTrimTask(void) {
  DJIMotorInstance *loader = shoot_inst->loader_motor;
  uint32_t now = DWT_GetTimeline_ms();

  uint8_t sw = rc_data[TEMP].rc.switch_left;
  uint8_t sw_up = switch_is_up(sw) ;

  /* 上电保护 / 离线: 放手 */
  if (!bench_rc_ready) {
    loader_trim_active = 0;
    loader_trim_last_ms = now;
    loader_trim_was_up = sw_up;
    return;
  }

  /* 停火档 -> 单发/连发档: 微调偏移清零, 当前实际角作为 shoot.c 的新基准 */
  if (loader_trim_was_up && !sw_up) {
    loader_trim_origin = loader->measure.total_angle;
    loader_trim_target = loader_trim_origin;
    loader_trim_active = 0;
    loader_trim_last_ms = now;
  }
  loader_trim_was_up = sw_up;

  /* 不在停火档: 交给 shoot.c */
  if (!sw_up) {
    loader_trim_active = 0;
    loader_trim_last_ms = now;
    return;
  }

  float norm = BenchStickNorm(rc_data[TEMP].rc.rocker_l_, LOADER_TRIM_DEADBAND);

  /* 空闲(没推杆, 且上次的偏移已经走完): 不碰拨盘 */
  if (norm == 0.0f && !loader_trim_active) {
    loader_trim_last_ms = now;
    return;
  }

  /* 刚推杆: 以当前实际角度为起点, 之后的目标都由它加偏移得到 */
  if (norm != 0.0f && !loader_trim_active) {
    loader_trim_origin = loader->measure.total_angle;
    loader_trim_target = loader_trim_origin;
    loader_trim_active = 1;
    loader_trim_last_ms = now;
  }

  float dt = (float)(now - loader_trim_last_ms) / 1000.0f;
  loader_trim_last_ms = now;
  if (dt > 0.1f) dt = 0.1f;  // 掉帧/断点后限幅

  float limit = LOADER_TRIM_MAX_OFFSET_DEG * LOADER_TRIM_REDUCTION;

  /* 位置式: 偏转量直接映射成角度偏移; 松手则目标冻结, 走完就停 */
  float desired = (norm != 0.0f) ? (loader_trim_origin + norm * limit) : loader_trim_target;

  /* 目标变化率限幅: 让拨盘慢慢挪, 不满杆猛冲 */
  float step = LOADER_TRIM_SLEW_DPS * LOADER_TRIM_REDUCTION * dt;
  float delta = desired - loader_trim_target;
  if (delta > step) {
    delta = step;
  } else if (delta < -step) {
    delta = -step;
  }
  loader_trim_target += delta;

  /* 兜底限幅: 偏移永远不出满杆行程 */
  if (loader_trim_target > loader_trim_origin + limit) {
    loader_trim_target = loader_trim_origin + limit;
  } else if (loader_trim_target < loader_trim_origin - limit) {
    loader_trim_target = loader_trim_origin - limit;
  }

  /* 松手且这段偏移已经走完: 本次微调结束, 交回 shoot.c(速度环 0 稳住) */
  if (norm == 0.0f && fabsf(loader->measure.total_angle - loader_trim_target) < LOADER_TRIM_DONE_ERR) {
    loader_trim_active = 0;
    loader_trim_last_ms = now;
    return;
  }

  /* 接管: 停火档 ShootTask 刚把拨盘 DJIMotorStop 了, 这里重新使能,
   * 再覆盖成"角度环 + 绝对角度目标" */
  DJIMotorEnable(loader);
  DJIMotorOuterLoop(loader, ANGLE_LOOP);
  DJIMotorSetPIDRef(loader, loader_trim_target);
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
   * pitch 重力补偿的前馈指针必须在 GimbalInit 之前挂上:
   * 初始化时会把 motor_config 整个拷进电机实例, 之后再改 config 就没用了 */
  gimbal_init_config.pitch_motor_config.controller_param_init_config.current_feedforward_ptr =
      &bench_pitch_gravity_ff;
  gimbal_init_config.yaw_motor_config.controller_param_init_config.current_feedforward_ptr =
      &bench_yaw_friction_ff;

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
  shoot_ctrl_cmd->load_mode = LOAD_STOP;
  gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;

  loader_start_angle = shoot_inst->loader_motor->measure.total_angle;

  /* 校准/微调的计时基准, 避免上电瞬间就触发一次周期重设 */
  loader_trim_last_ms = DWT_GetTimeline_ms();
  gimbal_last_ms = DWT_GetTimeline_ms();
  gimbal_boot_ms = gimbal_last_ms;
  gimbal_state = GIMBAL_STATE_OFF;  // 首帧进入 ON 时会自动按当前电机角度校准一次
}

/**
 * @brief 调试快照: 每帧刷新 bench_dbg, Ozone / watch 里看这一个结构就够
 */
static void BenchUpdateDebug(void) {
  DJIMotorInstance *yaw = robot->gimbal->yaw_motor;
  DJIMotorInstance *pitch = robot->gimbal->pitch_motor;
  DJIMotorInstance *loader = shoot_inst->loader_motor;

  bench_dbg.rc_online = RemoteControlIsOnline();
  bench_dbg.sw_left = rc_data[TEMP].rc.switch_left;
  bench_dbg.sw_right = rc_data[TEMP].rc.switch_right;
  bench_dbg.rocker_l1 = rc_data[TEMP].rc.rocker_l1;
  bench_dbg.rocker_l_ = rc_data[TEMP].rc.rocker_l_;
  bench_dbg.rocker_r_ = rc_data[TEMP].rc.rocker_r_;
  bench_dbg.rocker_r1 = rc_data[TEMP].rc.rocker_r1;
  bench_dbg.dial = rc_data[TEMP].rc.dial;
  bench_dbg.stick_armed = stick_armed;
  bench_dbg.load_mode_now = (uint8_t)shoot_ctrl_cmd->load_mode;
  bench_dbg.loader_busy = loader_busy;

  bench_dbg.yaw_angle = yaw->measure.total_angle;
  bench_dbg.yaw_speed = yaw->measure.speed_aps;
  bench_dbg.pitch_angle = pitch->measure.total_angle;
  bench_dbg.pitch_speed = pitch->measure.speed_aps;
  /* 云台输出力矩: GM6020 反馈电流 ±16384 ↔ ±3A, 再乘官方转矩常数 0.741 N·m/A.
   * 满量程 ±2.22 N·m, 每 1000 个原始值 ≈ 0.136 N·m.
   * pitch 这一路含重力补偿前馈, 所以静止时的读数就是"顶住负载要多少力矩" */
  bench_dbg.yaw_torque = (float)yaw->measure.real_current * GM6020_CURRENT_2_AMP * GM6020_TORQUE_CONST;
  bench_dbg.pitch_torque = (float)pitch->measure.real_current * GM6020_CURRENT_2_AMP * GM6020_TORQUE_CONST;
  /* pitch 最终输出(已含前馈)与当前帧前馈值, 用来判断饱和和方向 */
  bench_dbg.pitch_out = pitch->motor_controller.final_output;
  bench_dbg.pitch_ff = bench_pitch_gravity_ff;
  /* 换成 DM-J4310 后, 把上面两行整体换成(反馈帧里的 torque 已经是 N·m, 不用乘常数):
   *   bench_dbg.yaw_torque   = dm_yaw->measure.torque;
   *   bench_dbg.pitch_torque = dm_pitch->measure.torque; */
  bench_dbg.yaw_zero = gimbal_yaw_zero;
  bench_dbg.pitch_zero = gimbal_pitch_zero;
  bench_dbg.yaw_rel = gimbal_yaw_rel;
  bench_dbg.pitch_rel = gimbal_pitch_rel;

  bench_dbg.loader_angle = loader->measure.total_angle;
  bench_dbg.loader_delta = loader->measure.total_angle - loader_start_angle;
  bench_dbg.loader_speed = loader->measure.speed_aps;
  bench_dbg.loader_trim_norm = BenchStickNorm(rc_data[TEMP].rc.rocker_l_, LOADER_TRIM_DEADBAND);
  bench_dbg.loader_trim_target = loader_trim_target;
  bench_dbg.loader_trim_active = loader_trim_active;
  bench_dbg.loader_current = loader->measure.real_current;
  bench_dbg.loader_temp = loader->measure.temperature;
  /* 拨盘输出力矩: 电流原始值 -> 安培 -> 3508 输出轴力矩 -> 再乘外级减速比 */
  bench_dbg.loader_torque = (float)loader->measure.real_current * BENCH_CURRENT_2_AMP *
                            M3508_TORQUE_CONST * (BENCH_LOADER_RATIO / M3508_GEAR_RATIO);
  bench_dbg.loader_err_type = (uint32_t)loader->motor_controller.speed_PID.ERRORHandler.ERRORType;
  bench_dbg.loader_err_cnt = (uint32_t)loader->motor_controller.speed_PID.ERRORHandler.ERRORCount;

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

/* 台架控制指令: 只处理遥控映射、堵转处理与急停, 不涉及底盘 */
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
  RobotCMDTask();
  GimbalStickTask();      // 右摇杆 -> yaw/pitch 目标角累加
  BenchPitchGravityFeedforward();  // 必须在 GimbalTask 之前: 前馈值在 SetPIDRef 时被取用
  BenchYawFrictionFeedforward();   // 同上, yaw 的摩擦前馈
  GimbalTask();
  ShootTask();
  LoaderAngleTrimTask();  // 必须在 ShootTask 之后: 覆盖拨盘的 LOAD_STOP 目标
  BenchUpdateDebug();
}

RobotInstance *getRobot() {
  return robot;
}
