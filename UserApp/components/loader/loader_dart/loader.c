/**
 * @file loader.c
 * @brief dart 装填机构(loader_dart)实现: 剪叉镜像升降(delta 斜坡) + 储存轨道挡块
 *
 * 参数来源: 机器人层 -> LoaderDart_Init_Config_s -> Init 时分发到实例字段。
 * 本文件不依赖 robot_config.h, 实例里也不留配置副本。
 */
#include "loader.h"

#include <math.h>
#include <stddef.h>

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "user_lib.h"

/* 舵机角度 -> 占空比: 角度线性映射到脉宽, 脉宽/周期即占空比
 * 与 shoot_dart 的扳机舵机同一套映射; 换舵机行程/脉宽只改机器人层配置 */
static float ServoAngleToDuty(const LoaderDartInstance* inst, float angle_deg) {
  float span = inst->angle_max_deg - inst->angle_min_deg;
  float pulse_us = inst->pulse_min_us +
                   (angle_deg - inst->angle_min_deg) * (inst->pulse_max_us - inst->pulse_min_us) / span;
  return (pulse_us * 1e-6f) / inst->period_s;
}

/* 写单个舵机角度(开环, 限幅到机械范围); 角度没变就不重复写 PWM */
static void WriteServo(LoaderDartInstance* inst, uint8_t index, float angle_deg) {
  if (inst == NULL || index >= DART_LOADER_SERVO_CNT || inst->servo[index].pwm == NULL) return;
  VAL_LIMIT(angle_deg, inst->angle_min_deg, inst->angle_max_deg);
  if (fabsf(angle_deg - inst->servo[index].angle_deg) < 1e-3f) return;
  inst->servo[index].angle_deg = angle_deg;
  PWMSetDutyRatio(inst->servo[index].pwm, ServoAngleToDuty(inst, angle_deg));
}

/* 镜像模型: delta -> 某一侧剪叉舵机角度(side 0 = CH2, 1 = CH3)
 * 对置机构下 lift_dir[0] / lift_dir[1] 一正一负, 两侧同 delta 时平台保持水平 */
static float LiftAngle(const LoaderDartInstance* inst, uint8_t side, float delta_deg) {
  return inst->lift_center_deg + inst->lift_trim_deg[side] + inst->lift_dir[side] * delta_deg;
}

/* 同一周期同时写两侧(由同一个 delta 推出) -> 指令层永远保持平台水平 */
static void ApplyLiftAngles(LoaderDartInstance* inst) {
  WriteServo(inst, DART_LOADER_SERVO_1, LiftAngle(inst, 0, inst->lift_delta_cur));
  WriteServo(inst, DART_LOADER_SERVO_2, LiftAngle(inst, 1, inst->lift_delta_cur));
}

/* 计算 delta 可用范围: 两侧推导出的角度都必须落在舵机机械范围内, 再与机械上限取交集
 * @param delta_max_deg |delta| 机械上限 (deg), 0 = 未标定(只按舵机行程兜底); 只在初始化时用到
 * @note 只在初始化时算一次, 运行期不重复计算 */
static void LiftComputeDeltaRange(LoaderDartInstance* inst, float delta_max_deg) {
  float lo = -1.0e6f;
  float hi = 1.0e6f;
  for (uint8_t side = 0; side < 2; side++) {
    float dir = inst->lift_dir[side];
    float base = inst->lift_center_deg + inst->lift_trim_deg[side];
    if (fabsf(dir) < 1e-3f) {
      LOGERROR("[dart] loader: lift dir[%d] is 0, lift range collapsed to 0 (check config)", (int)side);
      lo = 0.0f;
      hi = 0.0f;
      break;
    }
    float a = (inst->angle_min_deg - base) / dir;
    float b = (inst->angle_max_deg - base) / dir;
    float lo_side = fminf(a, b);
    float hi_side = fmaxf(a, b);
    if (lo_side > lo) lo = lo_side;
    if (hi_side < hi) hi = hi_side;
  }
  if (delta_max_deg > 0.0f) {
    if (lo < -delta_max_deg) lo = -delta_max_deg;
    if (hi > delta_max_deg) hi = delta_max_deg;
  } else {
    LOGWARNING("[dart] loader: lift delta_max_deg=0 (uncalibrated), delta limited only by servo %d~%d deg",
               (int)inst->angle_min_deg, (int)inst->angle_max_deg);
  }
  if (lo > hi) {  // 交集为空(配置自相矛盾): 锁死不动, 避免一侧顶死另一侧继续走
    LOGERROR("[dart] loader: lift delta range empty (lo %d > hi %d), lift locked", (int)lo, (int)hi);
    lo = 0.0f;
    hi = 0.0f;
  }
  inst->lift_delta_min = lo;
  inst->lift_delta_max = hi;
}

LoaderDartInstance* LoaderDartInit(const LoaderDart_Init_Config_s* cfg) {
  LoaderDartInstance* inst = (LoaderDartInstance*)zmalloc(sizeof(LoaderDartInstance));

  /* 参数一次性分发到实例字段: 配置用完即弃, 实例里不留副本 */
  inst->pulse_min_us = cfg->pwm.pulse_min_us;
  inst->pulse_max_us = cfg->pwm.pulse_max_us;
  inst->angle_min_deg = cfg->pwm.angle_min_deg;
  inst->angle_max_deg = cfg->pwm.angle_max_deg;
  inst->period_s = cfg->pwm.period_s;

  inst->lift_center_deg = cfg->lift.center_deg;
  inst->lift_dir[0] = cfg->lift.dir[0];
  inst->lift_dir[1] = cfg->lift.dir[1];
  inst->lift_trim_deg[0] = cfg->lift.trim_deg[0];
  inst->lift_trim_deg[1] = cfg->lift.trim_deg[1];
  inst->lift_up_delta_deg = cfg->lift.up_delta_deg;
  inst->lift_down_delta_deg = cfg->lift.down_delta_deg;
  inst->lift_rate_dps = cfg->lift.rate_dps;
  inst->lift_settle_target_ms = cfg->lift.settle_ms;
  inst->lift_eps_deg = cfg->lift.eps_deg;

  inst->stopper_lock_deg = cfg->stopper.lock_deg;
  inst->stopper_open_deg = cfg->stopper.open_deg;
  inst->stopper_rate_dps = cfg->stopper.rate_dps;
  inst->stopper_settle_target_ms = cfg->stopper.settle_ms;
  inst->stopper_eps_deg = cfg->stopper.eps_deg;

  inst->task_dt_s = cfg->task_dt_s;

  for (uint8_t i = 0; i < DART_LOADER_SERVO_CNT; i++) {
    /* 定时器/通道只在初始化时用一次 */
    PWM_Init_Config_s servo_conf = {
        .htim = cfg->pwm.htim,
        .channel = cfg->pwm.channels[i],
        .period = inst->period_s,
        .dutyratio = ServoAngleToDuty(inst, cfg->pwm.init_deg),
        .callback = NULL,
        .id = inst,
    };
    inst->servo[i].pwm = PWMRegister(&servo_conf);
    inst->servo[i].angle_deg = -1.0f;  // 无效值: 保证下面第一次 WriteServo 必定写 PWM
    if (inst->servo[i].pwm == NULL) {
      LOGERROR("[dart] loader servo %d PWM register failed (TIM1 CH%d)", (int)i + 1, (int)i + 2);
    }
  }

  LiftComputeDeltaRange(inst, cfg->lift.delta_max_deg);

  if (cfg->safe_pose_enable) {
    // 上电安全姿态: 过渡台在储存轨道高度(UP), 挡块锁止(LOCK)
    float delta = inst->lift_up_delta_deg;
    VAL_LIMIT(delta, inst->lift_delta_min, inst->lift_delta_max);
    inst->lift_delta_cur = delta;
    inst->lift_delta_target = delta;
    float stopper = inst->stopper_lock_deg;
    VAL_LIMIT(stopper, inst->angle_min_deg, inst->angle_max_deg);
    inst->stopper_angle_cur = stopper;
    inst->stopper_angle_target = stopper;
    ApplyLiftAngles(inst);
    WriteServo(inst, DART_LOADER_SERVO_3, inst->stopper_angle_cur);
    LOGINFO("[dart] loader init: safe pose, lift delta %d (CH2 %d / CH3 %d deg, range [%d, %d]), stopper LOCK %d deg",
            (int)inst->lift_delta_cur, (int)inst->servo[DART_LOADER_SERVO_1].angle_deg,
            (int)inst->servo[DART_LOADER_SERVO_2].angle_deg, (int)inst->lift_delta_min, (int)inst->lift_delta_max,
            (int)inst->stopper_angle_cur);
  } else {
    // 装配对位: 三路同一角度(默认 135°), 不走斜坡; 便于按 135° 装舵盘
    inst->lift_override = true;
    inst->stopper_override = true;
    for (uint8_t i = 0; i < DART_LOADER_SERVO_CNT; i++) WriteServo(inst, i, cfg->pwm.init_deg);
    LOGINFO("[dart] loader init: assembly pose, %d servos at %d deg (TIM1_CH2/3/4), ramps disabled",
            DART_LOADER_SERVO_CNT, (int)cfg->pwm.init_deg);
  }

  // 定时器为 50Hz, 舵机开环无反馈: 到位判定只能靠"目标到位 + 稳定时间"
  inst->last_ms = (uint32_t)DWT_GetTimeline_ms();
  return inst;
}

void LoaderDartTask(LoaderDartInstance* inst) {
  if (inst == NULL) return;

  uint32_t now = (uint32_t)DWT_GetTimeline_ms();
  float dt_s = (float)(now - inst->last_ms) * 0.001f;
  if (dt_s <= 0.0f || dt_s > 0.05f) dt_s = inst->task_dt_s;
  inst->last_ms = now;

  bool moving = false;

  /* ---- 剪叉升降: 单条 delta 斜坡, 同一周期同时写两侧 ---- */
  if (!inst->lift_override) {
    float err = inst->lift_delta_target - inst->lift_delta_cur;
    float step = inst->lift_rate_dps * dt_s;
    if (fabsf(err) <= step) {
      inst->lift_delta_cur = inst->lift_delta_target;
    } else {
      inst->lift_delta_cur += (err > 0.0f) ? step : -step;
      moving = true;
    }
    ApplyLiftAngles(inst);  // 两侧角度由同一个 delta 镜像推出 -> 平台不会因斜坡不同步而倾斜
    if (fabsf(inst->lift_delta_target - inst->lift_delta_cur) <= inst->lift_eps_deg) {
      inst->lift_settle_ms += dt_s * 1000.0f;
      inst->lift_settled = inst->lift_settle_ms >= inst->lift_settle_target_ms;
    } else {
      inst->lift_settle_ms = 0.0f;
      inst->lift_settled = false;
    }
  }

  /* ---- 储存轨道挡块: 独立角度斜坡(放行后要迅速回锁, 速率单独给) ---- */
  if (!inst->stopper_override) {
    float err = inst->stopper_angle_target - inst->stopper_angle_cur;
    float step = inst->stopper_rate_dps * dt_s;
    if (fabsf(err) <= step) {
      inst->stopper_angle_cur = inst->stopper_angle_target;
    } else {
      inst->stopper_angle_cur += (err > 0.0f) ? step : -step;
      moving = true;
    }
    WriteServo(inst, DART_LOADER_SERVO_3, inst->stopper_angle_cur);
    if (fabsf(inst->stopper_angle_target - inst->stopper_angle_cur) <= inst->stopper_eps_deg) {
      inst->stopper_settle_ms += dt_s * 1000.0f;
      inst->stopper_settled = inst->stopper_settle_ms >= inst->stopper_settle_target_ms;
    } else {
      inst->stopper_settle_ms = 0.0f;
      inst->stopper_settled = false;
    }
  }

  // 运动中 500ms 打一次状态(标定用): delta 与两侧实际输出角度
  if (moving && now - inst->log_ms >= 500u) {
    inst->log_ms = now;
    LOGINFO("[dart] loader moving: lift delta %d/%d deg (CH2 %d, CH3 %d), stopper %d/%d deg",
            (int)inst->lift_delta_cur, (int)inst->lift_delta_target, (int)inst->servo[DART_LOADER_SERVO_1].angle_deg,
            (int)inst->servo[DART_LOADER_SERVO_2].angle_deg, (int)inst->stopper_angle_cur,
            (int)inst->stopper_angle_target);
  }
}

void LoaderDartSetLiftDelta(LoaderDartInstance* inst, float delta_deg) {
  if (inst == NULL) return;

  float clamped = delta_deg;
  VAL_LIMIT(clamped, inst->lift_delta_min, inst->lift_delta_max);
  uint32_t now = (uint32_t)DWT_GetTimeline_ms();
  if (fabsf(clamped - delta_deg) > 1e-3f && now - inst->warn_ms > 1000u) {
    inst->warn_ms = now;
    LOGWARNING("[dart] loader lift delta %d clamped to %d (range [%d, %d], check lift calibration)",
               (int)delta_deg, (int)clamped, (int)inst->lift_delta_min, (int)inst->lift_delta_max);
  }

  if (inst->lift_override) {
    // 手动接管期间两侧角度互相独立, delta 轨迹已失效: 直接跳到镜像位姿, 不从任意角度斜坡(会倾斜)
    inst->lift_override = false;
    inst->lift_delta_cur = clamped;
    LOGWARNING("[dart] loader lift back to mirrored control: jump to delta %d (CH2 %d / CH3 %d deg)", (int)clamped,
               (int)LiftAngle(inst, 0, clamped), (int)LiftAngle(inst, 1, clamped));
  }
  if (fabsf(clamped - inst->lift_delta_target) > 1e-3f) {
    inst->lift_delta_target = clamped;
    inst->lift_settle_ms = 0.0f;
    inst->lift_settled = false;
    LOGINFO("[dart] loader lift target delta %d deg (CH2 %d / CH3 %d)", (int)clamped, (int)LiftAngle(inst, 0, clamped),
            (int)LiftAngle(inst, 1, clamped));
  }
}

void LoaderDartSetLift(LoaderDartInstance* inst, bool up) {
  LoaderDartSetLiftDelta(inst, up ? inst->lift_up_delta_deg : inst->lift_down_delta_deg);
}

void LoaderDartSetStopper(LoaderDartInstance* inst, bool open) {
  if (inst == NULL) return;

  float target = open ? inst->stopper_open_deg : inst->stopper_lock_deg;
  VAL_LIMIT(target, inst->angle_min_deg, inst->angle_max_deg);
  if (inst->stopper_override) {
    inst->stopper_override = false;
    inst->stopper_angle_cur = target;  // 同上: 手动接管后直接跳到目标
    LOGWARNING("[dart] loader stopper back to auto control: jump to %d deg", (int)target);
  }
  if (fabsf(target - inst->stopper_angle_target) > 1e-3f) {
    inst->stopper_angle_target = target;
    inst->stopper_settle_ms = 0.0f;
    inst->stopper_settled = false;
    LOGINFO("[dart] loader stopper -> %s (%d deg)", open ? "OPEN" : "LOCK", (int)target);
  }
}

void LoaderDartSetSafeHold(LoaderDartInstance* inst) {
  if (inst == NULL) return;
  // 急停/故障: 升降就地冻结(目标=当前 delta, 不再继续走), 挡块回锁止; PWM 保持输出 -> 过渡台不掉台
  if (!inst->lift_override) {
    inst->lift_delta_target = inst->lift_delta_cur;
    inst->lift_settle_ms = 0.0f;
    inst->lift_settled = false;
  }
  LoaderDartSetStopper(inst, false);
}

bool LoaderDartLiftSettled(const LoaderDartInstance* inst) { return inst != NULL && inst->lift_settled; }

bool LoaderDartStopperSettled(const LoaderDartInstance* inst) { return inst != NULL && inst->stopper_settled; }

float LoaderDartGetLiftDelta(const LoaderDartInstance* inst) { return inst != NULL ? inst->lift_delta_cur : 0.0f; }

void LoaderDartSetAngle(LoaderDartInstance* inst, DartLoaderServo_e servo, float angle_deg) {
  if (inst == NULL || (uint8_t)servo >= DART_LOADER_SERVO_CNT) return;

  // 单路直接给角度 = 标定/调试用的手动接管: 冻结对应斜坡, 否则会被 LoaderDartTask 覆盖
  if (servo == DART_LOADER_SERVO_1 || servo == DART_LOADER_SERVO_2) {
    if (!inst->lift_override) {
      inst->lift_override = true;
      LOGWARNING("[dart] loader lift manual override: CH2/CH3 driven independently, platform may tilt");
    }
    inst->lift_settled = false;
  } else {
    if (!inst->stopper_override) {
      inst->stopper_override = true;
      LOGWARNING("[dart] loader stopper manual override");
    }
    inst->stopper_settled = false;
  }
  WriteServo(inst, (uint8_t)servo, angle_deg);
}

void LoaderDartSetAllAngle(LoaderDartInstance* inst, float angle_deg) {
  if (inst == NULL) return;
  // 只用于装配对位: 三路同角, 并冻结升降/挡块斜坡
  inst->lift_override = true;
  inst->stopper_override = true;
  inst->lift_settled = false;
  inst->stopper_settled = false;
  for (uint8_t i = 0; i < DART_LOADER_SERVO_CNT; i++) WriteServo(inst, i, angle_deg);
}
