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
*          左拨杆三档: 上=全部失能 / 中=只使能云台+拨盘微调 / 下=发弹
*          发弹触发: 左摇杆向下拨动(rocker_l1); 下档按住连发、点一下一发;
*                    左摇杆上推 = 退一发
*
*          拨盘电机: 由 robot_config.h 的 USE_DM_LOADER 选择.
*            当前 =0: 原 DJI M3508 + C620, 由 shoot_standard 的 load_mode 驱动;
*            =1: 达妙 DM-J4310 分支仍保留在 BenchLoaderTask 中.
*            3 只摩擦轮始终走 shoot_standard(3508 + C620).
*
*          安全/调试补丁(见文末说明):
*            1) 上电先全停, 首次收到遥控数据且在线后才放开
*            2) 拨盘发弹按 shoot 自己的不应期节拍, 退弹等 shoot 可接收时再下发
*            3) 左摇杆上推 = 退一发, 卡弹时的人工脱困入口
*            4) 状态日志只在变化时打印(原来 200Hz 每帧都打)
*            5) 云台目标角: pitch 夹在 -31~0°, yaw 夹在 ±60°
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
#include "dmmotor.h"     // 拨盘: 达妙 DM-J4310
#include "master_process.h"

#include <math.h>

/* 拨盘(4310)状态 —— 全部用达妙量纲: 角度 rad, 转速 rad/s, 力矩 N·m */
static DMMotorInstance *loader;      // 拨盘电机实例
static float loader_target_rad;      // 角度环目标(电机累计角, rad)
static uint8_t loader_busy;          // 1 = 上一发还没走到位(DM 分支用)
static uint8_t loader_reverse_pending;  // 1 = 退一发/堵转退弹等待 shoot 可接收
static uint32_t loader_step_ms;      // 上一次增加目标的时间戳(连发节拍 / 调试用)

/* 拨盘手动微调(停火档左摇杆左右)状态 */
static uint8_t loader_trim_active;    // 1 = 正在接管拨盘角度目标
static float loader_trim_target_rad;  // 微调目标(rad)
static uint32_t loader_trim_last_ms;  // 上一次更新时间戳(算目标变化率)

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

/* 视觉协议中的机器人 ID/颜色还没有台架专用配置，先按 0 发送。 */
#define BENCH_VISION_ROBOT_ID 0u

/**
 * @brief 判断应用层能够安全使用的视觉目标。
 *
 * 不改 module 层时无法取得视觉接收时间戳，所以这里只能检查数据本身。
 * 右拨杆松开、遥控离线或左拨杆停火仍会立即退出视觉模式。
 */
static uint8_t BenchVisionTargetUsable(void) {
  const Vision_Receive_s *vision = robot->vision_recv_data;
  if (vision == NULL) return 0;

  float yaw = vision->gimbal_receive.yaw;
  float pitch = vision->gimbal_receive.pitch;
  if (!isfinite(yaw) || !isfinite(pitch)) return 0;

  /* 当前协议没有 target_valid，三个值全零视为没有目标。 */
  if (yaw == 0.0f && pitch == 0.0f &&
      vision->shoot_receive.fire_flag == 0) {
    return 0;
  }

  return yaw >= -60.0f && yaw <= 60.0f &&          /* yaw 软限位 ±60°(只在这里夹, 下发前不再重复) */
         pitch >= -31.0f && pitch <= 0.0f;        /* pitch 行程 -31° ~ 0° */
}

/**
 * @brief 遥控映射: 云台 + 三只摩擦轮
 *        云台: 右摇杆 -> 目标角累加(IMU 绝对角反馈)
 *        发射: 左拨杆 上=全部失能, 中=只云台+拨盘微调, 下=发弹
 *
 *        拨盘: USE_DM_LOADER=0 时由 shoot_standard 的 load_mode 驱动;
 *              USE_DM_LOADER=1 时由 BenchLoaderTask() 直接驱动达妙 4310,
 *              这里把 shoot 的 load_mode 拉回 LOAD_STOP。
 */
static void RemoteControlSet(void) {
  /* 上电后还没拿到过在线遥控: 一切保持停机, 不累加云台角、不动电机 */
  if (!bench_rc_ready) return;

  /* ---------------- 云台 ----------------
   * 反馈源: C 板 IMU —— 角度用 IMU 绝对角(Pitch / YawTotalAngle, 度),
   *         角速度用陀螺 Gyro[0]/Gyro[2](rad/s), 见 gimbal.c 的 OTHER_FEED 分支.
   * 控制: 摇杆直接累加到目标角上(原来台架的写法), 右拨杆不参与云台控制;
   *   横轴 rocker_r_  -> yaw,  纵轴 rocker_r1 -> pitch;
   *   每单位杆量对应的角度直接写在下面对目标角的累加式里.
   * 第一次拿到在线遥控时用当前 IMU 角初始化目标, 否则上电会朝 0° 冲.
   * 目标夹在 pitch -31~0° 和 yaw ±60° 里, 防止撞机械限位. */
  if (!gimbal_target_init) {
    gimbal_ctrl_cmd->yaw = robot->gimbal->gimbal_IMU_data->YawTotalAngle;
    gimbal_ctrl_cmd->pitch = robot->gimbal->gimbal_IMU_data->Pitch;
    gimbal_target_init = 1;
  }

  /* ---------------- 摩擦轮 ----------------
   * 上档 = 停火: 三只摩擦轮停(shoot.c 里 SHOOT_OFF 会直接 DJIMotorStop)
   * 中档(单发) / 下档(连发): 摩擦轮一直转, 转速由 robot_config.h 的
   * shoot_param.friction_speed 决定(shoot.c 不读 cmd 里的 friction_speed 字段) */
  /* 摩擦轮开关: 只有明确在中档/下档才开火.
   * 断联时 switch_left 会变成 0(无效值), 之前写 else 会把它当成下档 -> 摩擦轮全速疯转 */
  uint8_t sw_left = rc_data[TEMP].rc.switch_left;

  /* ---------------- 云台 -----------------
   * 右拨杆上档请求自瞄；只有左侧不在停火档且视觉目标在机械范围内时
   * 才覆盖云台目标。右拨杆离开上档后下一帧立即恢复手动。 */
  uint8_t auto_aim_request =
      switch_is_up(rc_data[TEMP].rc.switch_right) &&
      !switch_is_up(sw_left) &&
      BenchVisionTargetUsable();

  if (auto_aim_request) {
    gimbal_ctrl_cmd->gimbal_mode = GIMBAL_VISION;
    gimbal_ctrl_cmd->yaw = robot->vision_recv_data->gimbal_receive.yaw;
    gimbal_ctrl_cmd->pitch = robot->vision_recv_data->gimbal_receive.pitch;
    VisionSetMode(1);
  } else {
    VisionSetMode(0);
    gimbal_ctrl_cmd->gimbal_mode =
        switch_is_up(sw_left) ? GIMBAL_POWER_OFF : GIMBAL_ON;

    if (!switch_is_up(sw_left)) {
      gimbal_ctrl_cmd->yaw +=
          (-0.0002f) * (float)rc_data[TEMP].rc.rocker_r_;
      gimbal_ctrl_cmd->pitch +=
          (0.00009f) * (float)rc_data[TEMP].rc.rocker_r1;

      /* yaw 软限位 ±60° */
      if (gimbal_ctrl_cmd->yaw > 60.0f) {
        gimbal_ctrl_cmd->yaw = 60.0f;
      } else if (gimbal_ctrl_cmd->yaw < -60.0f) {
        gimbal_ctrl_cmd->yaw = -60.0f;
      }

      /* pitch 行程: 水平 0°, 最下 -31°.
       * 这里夹的是"摇杆累加出来的目标角"; 下发前在 pitch.c 里还会再夹一次,
       * 两处数值必须一致(改这里记得同步 pitch.c). */
      if (gimbal_ctrl_cmd->pitch > 0.0f) {
        gimbal_ctrl_cmd->pitch = 0.0f;
      } else if (gimbal_ctrl_cmd->pitch < -31.0f) {
        gimbal_ctrl_cmd->pitch = -31.0f;
      }
    }
  }

  /* 左拨杆档位:
   *   上  = 全部失能(云台 POWER_OFF, 摩擦轮停, 拨盘停)
   *   中  = 只使能云台 + 拨盘左右微调
   *   下  = 发弹(摩擦轮转, 左摇杆下拨走一发) */
  if (switch_is_down(sw_left)) {
    shoot_ctrl_cmd->shoot_mode = SHOOT_ON;
    shoot_ctrl_cmd->friction_mode = FRICTION_ON;
  } else if (switch_is_mid(sw_left)) {
    shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;     /* 只使能云台: 摩擦轮/拨盘都不驱动 */
    shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
  } else {
    /* 上档 / 无效值(断联是全 0): 全部失能 */
    shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
    shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
    gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
  }

  /* ---------------- 拨盘: 下档发弹, 节拍交给 shoot_standard ----------------
   * 左摇杆按住就持续把 load_mode 保持为 LOAD_BURSTFIRE; 不应期由 shoot.c 自己
   * 的 hibernate_time/dead_time 控制。不要把命令做成一帧脉冲再用 loader_busy
   * 等角度: ShootTask 在不应期里会直接 return(shoot_standard/shoot.c:187),
   * 脉冲被吞掉、拨盘一步没走, loader_busy 就永远等不到 5000° -> 发弹锁死。 */
  shoot_ctrl_cmd->load_mode = LOAD_STOP;

  int16_t stick = rc_data[TEMP].rc.rocker_l1;
  uint8_t stick_down = (stick <= -300);   /* 下拨: 原始值 <= -300 触发发弹 */
  uint8_t stick_up   = (stick >= 300);    /* 上推: 原始值 >= +300 退一发 */

  if (switch_is_down(sw_left)) {
    if (stick_down) {
      shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE;
    }

    /* 挂起的退一发/堵转退弹: 等 ShootTask 可接收时再下发 */
    if (loader_reverse_pending && ShootLoaderReady()) {
      shoot_ctrl_cmd->load_mode = LOAD_REVERSE;
      loader_reverse_pending = 0;
    }

    /* 左摇杆上推 = 退一发(和发弹共用回中锁) */
    if (stick_up && stick_armed && !loader_reverse_pending) {
      loader_reverse_pending = 1;
      stick_armed = 0;
      if (ShootLoaderReady()) {
        shoot_ctrl_cmd->load_mode = LOAD_REVERSE;
        loader_reverse_pending = 0;
      }
    }
  } else {
    /* 中档(微调) / 上档 / 无效值: 不驱动拨盘, 并清掉挂起的退一发作为人工复位 */
    loader_reverse_pending = 0;
  }

  /* 摇杆回中 -> 解锁下一次触发 */
  if (stick > -150 && stick < 150) {   /* 回中(±150)才解锁下一次触发 */
    stick_armed = 1;
  }

  /* 拨盘交给下面的达妙 4310 控制, shoot 这一路永远停 */
#if USE_DM_LOADER
  shoot_ctrl_cmd->load_mode = LOAD_STOP;   /* DM 拨盘时由 BenchLoaderTask 接管 */
#endif
}

/**
 * @brief 拨盘控制(达妙 DM-J4310): 目标角度 -> 位置环 -> 速度环 -> 力矩
 *
 *        左拨杆 上=停火: 拨盘停在原地, 左摇杆左右微调
 *                中=单发: 左摇杆下拨一次走一发(60°), 回中前不重复
 *                下=连发: 按住左摇杆向下, 每 500ms 走一发
 *        左摇杆上推 = 退一发(走回一发), 卡弹时的人工脱困入口
 *
 *        到位门限: 上一发没走到 0.04 rad 以内, 单发/连发都不放行下一发,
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
    return;
  }

  /* 到没到位: 只看角度误差 */
  if (loader_busy && fabsf(loader_target_rad - angle) <= 0.04f) {   /* 到位判定 0.04 rad ≈ 2.3° */
    loader_busy = 0;
  }
  if (!loader_busy) {
  }

  if (switch_is_up(sw)) {
    /* ---------------- 停火档 ----------------
     * 拨盘停在原地(角度环误差 0), 左右推杆才微调。
     * 停火档同时当作卡弹的人工复位: 清掉到位阻塞, 切回单发/连发可以直接打。 */
    loader_busy = 0;
  } else {
    loader_trim_active = 0;
    loader_trim_last_ms = now;

    if (switch_is_mid(sw)) {
      /* 单发档: 左摇杆下拨的一瞬间走一发, 回中前不重复触发 */
      if (stick <= -300 && stick_armed && !loader_busy) {   /* 下拨阈值 -300 */
        loader_target_rad += 1.047f;   /* 一发 = 60° = 1.047 rad(减速比 1:1) */
        loader_busy = 1;
        loader_step_ms = now;
        stick_armed = 0;
      }
    } else {
      /* 连发档: 按住向下, 每 500ms 走一发(还要等上一发到位) */
      if (stick <= -300 && !loader_busy &&                  /* 下拨阈值 -300 */
          (uint32_t)(now - loader_step_ms) >= 500u) {   /* 连发节拍 500 ms */
        loader_target_rad += 1.047f;   /* 一发 = 60° = 1.047 rad(减速比 1:1) */
        loader_busy = 1;
        loader_step_ms = now;
      }
    }

    /* 左摇杆上推 = 退一发: 不受到位门限限制, 就是给卡弹留的人为出口 */
    if (stick >= 300 && stick_armed) {                    /* 上推阈值 +300 */
      loader_target_rad -= 1.047f;   /* 退一发 = 60° = 1.047 rad */
      loader_busy = 1;
      loader_step_ms = now;
      stick_armed = 0;
    }
  }

  /* 摇杆回中(上下都没推)解锁下一次触发 */
  if (stick > -150 && stick < 150) {   /* 回中(±150)才解锁下一次触发 */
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
 *        (左拨杆下档现在是"发弹"档, 不再兼作急停)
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
    loader_reverse_pending = 0;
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

/* ---------------- 拨盘: 堵转自动退一发 + 中档角度微调 ---------------- */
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
  if (speed_pid->ERRORHandler.ERRORType != PID_MOTOR_BLOCKED_ERROR) return;

  /* 先清标志, 防止 ShootTask 内部(189 行)再触发一次。
   * 如果此刻在不应期里, 不能把这次退弹直接丢掉, 记成挂起等 shoot 可接收再发。 */
  speed_pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
  speed_pid->ERRORHandler.ERRORCount = 0;

  if (!switch_is_down(rc_data[TEMP].rc.switch_left)) return;

  loader_reverse_pending = 1;
  if (ShootLoaderReady()) {
    shoot_ctrl_cmd->load_mode = LOAD_REVERSE;
    loader_reverse_pending = 0;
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

  /* 中档才做拨盘微调(上档全部失能, 下档发弹) */
  uint8_t sw_up = switch_is_mid(rc_data[TEMP].rc.switch_left);

  /* 上电保护 / 离线: 放手 */
  if (!bench_rc_ready) {
    lt_active = 0;
    lt_last_ms = now;
    lt_was_up = sw_up;
    return;
  }

  /* 进入中档: 偏移清零, 当前实际角作为新基准 */
  if (lt_was_up && !sw_up) {
    lt_origin = loader->measure.total_angle;
    lt_target = lt_origin;
    lt_active = 0;
    lt_last_ms = now;
  }
  lt_was_up = sw_up;

  /* 不在中档: 交给 shoot.c(下档发弹 / 上档失能) */
  if (!sw_up) {
    lt_active = 0;
    lt_last_ms = now;
    return;
  }

  float norm = BenchStickNorm(rc_data[TEMP].rc.rocker_l_, 60.0f);   /* 水平死区 ±60(原始量纲) */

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

  float limit = 60.0f * LOADER_TRIM_REDUCTION;   /* 满杆行程 60°(拨盘输出轴) × 减速比 */
  float desired = (norm != 0.0f) ? (lt_origin + norm * limit) : lt_target;

  /* 目标变化率限幅 */
  float step = 60.0f * LOADER_TRIM_REDUCTION * dt;   /* 爬升率 60°/s × 减速比 */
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

  /* ---------------- 云台 + 发射（初始化） ----------------
   * 云台反馈固定走 C 板 IMU(OTHER_FEED: 角度 Pitch/YawTotalAngle, 角速度 Gyro) */
  robot->gimbal = GimbalInit(&gimbal_init_config);
  robot->shoot = ShootInit(&shoot_init_config);

  /* 视觉模块会返回同一个 INS 单例；这里只初始化 USB VCP 和协议收发。 */
  robot->vision_recv_data =
      VisionInit(&gimbal_init_config.imu_init_config);
  VisionSetRefereeData(shoot_init_config.shoot_param.target_speed,
                       BENCH_VISION_ROBOT_ID);
  VisionSetMode(0);

  /* ---------------- 拨盘: 达妙 DM-J4310 ----------------
   * 注册在这里, os_task.c 里紧接着 RobotInit() 调用的 DMMotorTaskInit() 才会给它建发送任务。
   * 初始化后目标 = 当前角度, 上电不会动; 遥控在线之前由 BenchLoaderTask() 卸力。 */
#if USE_DM_LOADER
  loader = DMMotorInit(&dm_loader_motor_config);
  loader_target_rad = loader->measure.total_angle;
  loader_trim_target_rad = loader_target_rad;
#endif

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
  VisionSend();

  RobotCMDTask();
  GimbalTask();          // 云台: yaw + pitch(达妙, 由 gimbal 直接驱动)
  ShootTask();           // 三只摩擦轮(拨盘由 shoot 内部已停, 占位电机)

  /* shoot.c 的 SHOOT_OFF 只把摩擦轮目标设 0, 电机仍使能; 这里在停机档(中/上)
   * 真正把它们停住, 做到"中档只使能云台、上档全部失能" */
  if (shoot_ctrl_cmd->shoot_mode == SHOOT_OFF) {
    for (int i = 0; i < FRICTION_NUM; i++) {
      DJIMotorStop(shoot_inst->friction_motor[i]);
    }
  }
  LoaderAngleTrimTask(); // 必须在 ShootTask 之后: 覆盖拨盘的 LOAD_STOP 目标
#if USE_DM_LOADER
  BenchLoaderTask();     // 拨盘 4310: 必须在 ShootTask 之后, 覆盖拨盘输出
#endif
}

RobotInstance *getRobot() {
  return robot;
}
