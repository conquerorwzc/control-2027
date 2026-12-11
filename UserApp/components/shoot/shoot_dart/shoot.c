/**
 * @file shoot.c
 * @brief dart 发射机构(shoot_dart)实现: 零位校准 / 储能 / 发射(舵机开环) / 射力调节
 */
#include "shoot.h"

#include "dart_buzzer.h"

#include <math.h>

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "user_lib.h"

/* ==================== 工具函数 ==================== */

/* 舵机角度 -> 占空比: 角度线性映射到脉宽, 脉宽/周期即占空比 */
static float ServoAngleToDuty(const ShootDartInstance* inst, float angle_deg) {
  float span = inst->servo.angle_max_deg - inst->servo.angle_min_deg;
  float pulse_us = inst->servo.pulse_min_us +
                   (angle_deg - inst->servo.angle_min_deg) *
                       (inst->servo.pulse_max_us - inst->servo.pulse_min_us) / span;
  return (pulse_us * 1e-6f) / inst->servo.period_s;
}

/* 设定舵机角度(开环, 限幅到机械范围) */
static void SetServoAngle(ShootDartInstance* inst, float angle_deg) {
  VAL_LIMIT(angle_deg, inst->servo.angle_min_deg, inst->servo.angle_max_deg);
  inst->servo.angle_deg = angle_deg;
  PWMSetDutyRatio(inst->servo.pwm, ServoAngleToDuty(inst, angle_deg));
}

/* 堵转判据: 实测角速度持续低于阈值(deg/s)达 stall_ms 即判堵转
 * @param speed_thr 速度阈值, @param stall_ms 持续时间; 校准与储能"拉到底"用不同参数
 * (校准要慢判防误判, 储能拉到底后要尽快确认以缩短等待) */
static bool CheckStall(StallDetector_s* det, DJIMotorInstance* motor, uint32_t now, float speed_thr,
                       uint32_t stall_ms) {
  if (fabsf(motor->measure.speed_aps) > speed_thr) {
    det->tracking = false;
    return false;
  }
  if (!det->tracking) {
    det->tracking = true;
    det->start_ms = now;
    return false;
  }
  return (now - det->start_ms) >= stall_ms;
}

/* 清同步带控制状态(校准/使能/零点重建后调用): 清 PID 与差模积分/偏置, 避免残留造成初始偏置 */
static void ClearBeltControl(ShootDartInstance* inst) {
  for (int i = 0; i < 2; i++) {
    PIDClear(&inst->belt.motor[i]->motor_controller.speed_PID);
    PIDClear(&inst->belt.motor[i]->motor_controller.angle_PID);
  }
  PIDClear(&inst->belt.common_pid);
  inst->belt.sync_i = 0.0f;
  inst->belt.sync_u = 0.0f;
  inst->belt.add_current[0] = 0.0f;
  inst->belt.add_current[1] = 0.0f;
  inst->belt.pos_diff = inst->belt.motor[0]->measure.total_angle - inst->belt.motor[1]->measure.total_angle;
  inst->belt.tension_trim = 0.0f;
  inst->belt.i_diff_filt = 0.0f;
  inst->belt.i_diff_fast = 0.0f;
  inst->belt.ff_dps = 0.0f;
  inst->belt.v_ff_dps = 0.0f;
  inst->belt.v_common_dps = 0.0f;
}

/* 进入新阶段/新步骤前清掉堵转记录 */
static void ResetStallState(ShootDartInstance* inst) {
  for (int i = 0; i < 2; i++) {
    inst->belt.stalled[i] = false;
    inst->belt.stall[i].tracking = false;
  }
}

/* 同步带位置移动的类型: 决定共模速度前馈用哪种规划 */
typedef enum {
  BELT_MOVE_NORMAL = 0, // 普通移动(故障保持等): 正常梯形规划
  BELT_MOVE_HOME,       // 回撤到释放位: 靠近行程极限, 末段提前减速 + 低速爬行
  BELT_MOVE_CHARGE,     // 储能拉拽: 经过"推块咬合区"时限速, 避免高速撞击
} Dart_Belt_Move_e;

/* 前馈目标速度 -> 按加速度限幅平滑输出(梯形规划的"斜坡"环节)
 * 规划状态跨周期保留: 起步不阶跃、换目标/换向时自然经过 0 过渡。 */
static float BeltRampSpeed(ShootDartInstance* inst, float v_target) {
  float dv = inst->belt.track_acc_dps2 * inst->task_dt_s;
  float v = inst->belt.ff_dps;
  if (v_target > v + dv) {
    v += dv;
  } else if (v_target < v - dv) {
    v -= dv;
  } else {
    v = v_target;
  }
  inst->belt.ff_dps = v;
  return v;
}

/* 正常自动动作的速度前馈(梯形): 剩余距离大 -> 巡航限速; 接近目标 -> sqrt 减速曲线;
 * 再按加速度限幅平滑成斜坡。
 * @note 减速曲线近端线性化: v = sqrt(2a|e| + v0²) - v0。纯 sqrt 在 e->0 处斜率无穷,
 *       离散下每周期 v*dt > e 会在 0 附近抖(~1 编码器计数); 线性化后近端速度 ∝ 误差, 静止保持不颤。 */
static float BeltTrackFeedforward(ShootDartInstance* inst, float pos_err, float v_lim) {
  float a = inst->belt.track_acc_dps2;
  float v_brake = sqrtf(2.0f * a * fabsf(pos_err) + inst->belt.track_ff_v0_dps * inst->belt.track_ff_v0_dps) -
                  inst->belt.track_ff_v0_dps;
  if (v_brake > v_lim) v_brake = v_lim;
  return BeltRampSpeed(inst, (pos_err >= 0.0f) ? v_brake : -v_brake);
}

/* 回撤到释放位的速度前馈(专用保守规划):
 * 释放位离行程硬限位只有 inst->belt.backoff_deg(≈4.6mm), 从储能端高速回撤时若按正常
 * 减速曲线走, 机构/控制链滞后会让滑台冲过释放位撞到同步带轮或硬限位, 所以末段单独规划:
 *   ① 距目标 inst->belt.home_approach_dist_deg 内, 巡航限速降到 inst->belt.home_approach_speed_dps;
 *   ② 减速曲线用更保守的 inst->belt.home_approach_decel_dps2(比正常 TRACK_ACC 小 -> 提前刹车);
 *   ③ 最后 inst->belt.home_creep_dist_deg 内以 inst->belt.home_creep_speed_dps 低速爬行到位,
 *      到点时动量足够小(滞后造成的冲过量只有几度, 远小于释放位到限位的 300° 余量)。
 * 三者叠加后再经 BeltRampSpeed 加速度限幅平滑, 不会出现速度阶跃。
 * @note 只用于"从储能端朝释放位方向"的运动; 从硬限位往外退(校准回撤)方向安全, 走正常曲线。 */
static float BeltHomeFeedforward(ShootDartInstance* inst, float pos_err, float v_lim) {
  float dist = fabsf(pos_err);
  float v = v_lim;
  if (dist < inst->belt.home_approach_dist_deg) {
    float v_curve;
    if (dist <= inst->belt.home_creep_dist_deg) {
      // 最后一段爬行: 速度随剩余距离线性收敛(到点速度为 0), 避免在释放位附近来回过冲
      v_curve = inst->belt.home_creep_speed_dps * dist / inst->belt.home_creep_taper_deg;
      if (v_curve > inst->belt.home_creep_speed_dps) v_curve = inst->belt.home_creep_speed_dps;
    } else {
      // 减速曲线: 比正常 TRACK_ACC 保守(提前刹车), 并限到末段巡航速度
      v_curve = sqrtf(2.0f * inst->belt.home_approach_decel_dps2 * (dist - inst->belt.home_creep_dist_deg) +
                      inst->belt.home_creep_speed_dps * inst->belt.home_creep_speed_dps);
      if (v_curve > inst->belt.home_approach_speed_dps) v_curve = inst->belt.home_approach_speed_dps;
    }
    if (v_curve < v) v = v_curve;
  }
  return BeltRampSpeed(inst, (pos_err >= 0.0f) ? v : -v);
}

/* 同步带共模/差模控制(每周期唯一出口)
 *   差模: 两侧位置差 θ0−θ1 ∝ 两侧皮带张力差(见 robot_config.h), 低通+死区后 PD+I,
 *         输出电流偏置 u -> 机0 前馈 −u / 机1 前馈 +u(叠加在速度环输出之后, 不写速度环积分,
 *         因此不会被积分限幅单边裁掉); 阻尼取实测相对速度, 不对位置求导。
 *   共模: v_common = 速度前馈 v_ff + 位置修正 P(只补小误差), 两台同一速度给定 -> 出力均担。
 *   均流: 两台速度环积分以 inst->belt.integral_blend 向均值互融, 摩擦差异不被积分固化成力矩差。
 * @param v_ff          本周期速度前馈(°/s)
 * @param v_total_limit 速度给定总限幅(°/s), 前馈叠加后也不许超过 */
static void BeltSyncUpdate(ShootDartInstance* inst, float v_ff, float v_total_limit) {
  DJIMotorInstance* belt_l = inst->belt.motor[0];
  DJIMotorInstance* belt_r = inst->belt.motor[1];
  float p0 = belt_l->measure.total_angle;
  float p1 = belt_r->measure.total_angle;
  float dt = inst->task_dt_s;

  // 1) 速度环积分互融(均流): Iout 向两机均值靠拢 -> 稳态出力均分
  PIDInstance* sp0 = &belt_l->motor_controller.speed_PID;
  PIDInstance* sp1 = &belt_r->motor_controller.speed_PID;
  float shared = 0.5f * (sp0->Iout + sp1->Iout);
  sp0->Iout += inst->belt.integral_blend * (shared - sp0->Iout);
  sp1->Iout += inst->belt.integral_blend * (shared - sp1->Iout);

  // 2) 均张力(出力均衡)两个环节, 一个快一个慢:
  //    ① 快速均流: 两侧电流差直接并入差模误差(毫秒级), 让电流差立刻被压下去;
  //    ② 慢外环: 用电流差慢调位置差目标(秒级), 消除稳态残差(机械不对称的等张力点偏移)。
  float i_diff = belt_l->measure.real_current - belt_r->measure.real_current;
  inst->belt.i_diff_fast += (i_diff - inst->belt.i_diff_fast) * (dt / (inst->belt.balance_lpf_tau_s + dt));
  inst->belt.i_diff_filt += (i_diff - inst->belt.i_diff_filt) * (dt / (inst->belt.tension_trim_lpf_tau_s + dt));
  if (inst->belt.i_diff_filt > inst->belt.tension_trim_deadband ||
      inst->belt.i_diff_filt < -inst->belt.tension_trim_deadband) {
    // 机0 电流大 -> 把位置差目标往下调, 差模环就会加机1减机0
    inst->belt.tension_trim -= inst->belt.tension_trim_kp * inst->belt.i_diff_filt * dt;
    VAL_LIMIT(inst->belt.tension_trim, -inst->belt.tension_trim_limit_deg, inst->belt.tension_trim_limit_deg);
  }
  inst->belt.diff_ref = inst->belt.diff_base + inst->belt.tension_trim;

  // 3) 差模(张力差)环: 目标是保持位置差在实际目标(标定基准 + 均张力修正)上;
  //    误差上再叠加快速均流项(机0电流大 -> 等效误差增大 -> 差模输出加机1减机0)。
  inst->belt.pos_diff += (p0 - p1 - inst->belt.pos_diff) * (dt / (inst->belt.sync_diff_lpf_tau_s + dt));
  float err = inst->belt.pos_diff - inst->belt.diff_ref;
  inst->belt.balance_deg = inst->belt.balance_kp * inst->belt.i_diff_fast;
  VAL_LIMIT(inst->belt.balance_deg, -inst->belt.balance_max_deg, inst->belt.balance_max_deg);
  err += inst->belt.balance_deg;
  if (fabsf(err) < inst->belt.sync_deadband_deg) err = 0.0f;  // 跨过减速箱回差/皮带齿隙造成的假误差
  float rel_speed = belt_l->measure.speed_aps - belt_r->measure.speed_aps;
  inst->belt.sync_i += inst->belt.sync_ki * err * dt;
  VAL_LIMIT(inst->belt.sync_i, -inst->belt.sync_ki_limit, inst->belt.sync_ki_limit);
  float u = inst->belt.sync_kp * err + inst->belt.sync_kd_vel * rel_speed + inst->belt.sync_i;
  VAL_LIMIT(u, -inst->belt.sync_torque_max, inst->belt.sync_torque_max);
  inst->belt.sync_u = u;
  inst->belt.add_current[0] = -u;  // u>0 = 机0 超前/更快 -> 减机0 电流、加机1 电流
  inst->belt.add_current[1] = u;

  // 3) 共模: 速度前馈 + 位置修正, 两台同一速度给定
  float v_common = PIDCalculate(&inst->belt.common_pid, 0.5f * (p0 + p1), inst->belt.common_ref) + v_ff;
  VAL_LIMIT(v_common, -inst->belt.max_speed_dps, inst->belt.max_speed_dps);
  VAL_LIMIT(v_common, -v_total_limit, v_total_limit);
  inst->belt.v_ff_dps = v_ff;
  inst->belt.v_common_dps = v_common;
  for (int i = 0; i < 2; i++) {
    DJIMotorOuterLoop(inst->belt.motor[i], SPEED_LOOP);
    DJIMotorSetPIDRef(inst->belt.motor[i], v_common);
    // 电流前馈叠加后仍对称钳在工作限幅(校准前=低限幅): 偏置只用剩余电流裕量
    float lim = inst->belt.motor[i]->motor_controller.speed_PID.MaxOut;
    VAL_LIMIT(inst->belt.motor[i]->motor_controller.final_output, -lim, lim);
  }
}

/* 双带纯速度控制(校准顶限位/零点无效): 清同步环状态后两机同速 */
static void SetBeltSpeed(ShootDartInstance* inst, float speed_dps) {
  inst->belt.sync_i = 0.0f;
  inst->belt.sync_u = 0.0f;
  inst->belt.add_current[0] = 0.0f;
  inst->belt.add_current[1] = 0.0f;
  inst->belt.ff_dps = 0.0f;
  inst->belt.v_ff_dps = 0.0f;
  inst->belt.v_common_dps = 0.0f;
  for (int i = 0; i < 2; i++) {
    DJIMotorOuterLoop(inst->belt.motor[i], SPEED_LOOP);
    DJIMotorSetPIDRef(inst->belt.motor[i], speed_dps);
  }
}

/* 储能拉拽"推块咬合区"的位置限速(返回该位置允许的最大速度, 同时用于前馈与总给定钳制)
 * 推块在 inst->belt.engage_pos_deg(当前 8000°)附近咬住滑台: 从释放位高速冲过来时,
 * 咬合瞬间接近撞击, 有损坏风险 -> 该区间(±HALF_DEG)限速到 ENGAGE_SPEED;
 * 并且提前 MARGIN_DEG 就开始按减速度曲线减速, 补偿控制链滞后, 保证到区间口时实际速度已降下来
 * (不能等进了区间才刹, 那样已经撞上了)。咬合完成(过了区间)后恢复正常储能速度。
 * @note 只作用于沿储能方向(正方向)运动; 回撤反向经过该区间不受影响(此时推块已脱离滑台)。 */
static float BeltChargeSpeedLimit(ShootDartInstance* inst, float v_lim) {
  float pos = 0.5f * (inst->belt.pos_rel[0] + inst->belt.pos_rel[1]);  // 两侧相对零点的平均位置
  float brake_start = inst->belt.engage_pos_deg - inst->belt.engage_half_deg -
                      inst->belt.engage_margin_deg;
  float zone_hi = inst->belt.engage_pos_deg + inst->belt.engage_half_deg;
  float cap;
  if (pos < brake_start) {
    // 区间之前: 按"能在 brake_start 处降到 ENGAGE_SPEED"的减速曲线提前限速
    cap = sqrtf(inst->belt.engage_speed_dps * inst->belt.engage_speed_dps +
                2.0f * inst->belt.track_acc_dps2 * (brake_start - pos));
  } else if (pos <= zone_hi) {
    cap = inst->belt.engage_speed_dps;  // 咬合区: 限速
  } else {
    cap = v_lim;  // 咬合完成: 恢复正常储能速度
  }
  return cap < v_lim ? cap : v_lim;
}

/* 同步带位置目标(逻辑坐标): 差模基准=两零点之差, 共模=平均零点+目标; 速度前馈按梯形规划
 * @param move 移动类型: HOME=回撤到释放位(末段提前减速+爬行, 靠近行程极限),
 *             CHARGE=储能拉拽(经过推块咬合区时限速), NORMAL=普通梯形规划 */
static void SetBeltPosition(ShootDartInstance* inst, float pos_deg, float speed_limit_dps, Dart_Belt_Move_e move) {
  if (!inst->belt.zero_valid) {
    SetBeltSpeed(inst, 0.0f);  // 零点无效: 只能速度环抱死, 禁止位置闭环
    return;
  }
  float limit = speed_limit_dps < inst->belt.max_speed_dps ? speed_limit_dps : inst->belt.max_speed_dps;
  inst->belt.common_ref = 0.5f * (inst->belt.zero_offset[0] + inst->belt.zero_offset[1]) + pos_deg;
  inst->belt.diff_base = inst->belt.zero_offset[0] - inst->belt.zero_offset[1];
  inst->belt.common_pid.MaxOut = inst->belt.track_p_corr_dps;  // P 只做小误差修正, 稳态速度由前馈给
  float pos_err = inst->belt.common_ref -
                  0.5f * (inst->belt.motor[0]->measure.total_angle + inst->belt.motor[1]->measure.total_angle);
  // 储能拉拽沿正方向经过"推块咬合区"时, 本段速度上限由位置决定(提前减速 + 区间限速)
  float v_limit = limit;
  if (move == BELT_MOVE_CHARGE && pos_err > 0.0f) v_limit = BeltChargeSpeedLimit(inst, limit);
  float v_ff;
  if (move == BELT_MOVE_HOME && pos_err < 0.0f) {
    v_ff = BeltHomeFeedforward(inst, pos_err, limit);  // 朝释放位方向(也是朝硬限位方向): 提前减速
  } else {
    v_ff = BeltTrackFeedforward(inst, pos_err, v_limit);
  }
  BeltSyncUpdate(inst, v_ff, v_limit);
}

/* 是否到达逻辑目标: 以两侧平均位置判(挡块位置); 单侧只留宽松健全性上限 END_TOL
 * @warning 不能按单侧各自容差判: 差模有意放行两侧变形差, 单侧误差可上千度, 按单侧判会永远"没到位" */
static bool BeltPositionReached(ShootDartInstance* inst, float pos_deg, float tol_deg) {
  if (!inst->belt.zero_valid) return false;
  float e0 = (inst->belt.zero_offset[0] + pos_deg) - inst->belt.motor[0]->measure.total_angle;
  float e1 = (inst->belt.zero_offset[1] + pos_deg) - inst->belt.motor[1]->measure.total_angle;
  if (fabsf(0.5f * (e0 + e1)) > tol_deg) return false;
  if (fabsf(e0) > inst->belt.end_tol_deg || fabsf(e1) > inst->belt.end_tol_deg) return false;
  return true;
}

/* 丝杆逻辑位置(距零位, 越大射力越大) -> 电机 total_angle 目标
 * 顶零位的方向是 inst->screw.cali_direction, 所以"远离零位(射力增大)"是它的反方向 */
static float ScrewTargetAngle(const ShootDartInstance* inst, float pos_deg) {
  return inst->screw.zero_offset - inst->screw.cali_direction * pos_deg;
}

/* 丝杆当前逻辑位置(距零位, 越大射力越大); 零点无效时无意义 */
static float ScrewPosDeg(const ShootDartInstance* inst) {
  return (inst->screw.zero_offset - inst->screw.motor->measure.total_angle) / inst->screw.cali_direction;
}

/* 丝杆是否到达逻辑位置(相对零位) */
static bool ScrewPositionReached(const ShootDartInstance* inst, float pos_deg) {
  if (!inst->screw.zero_valid) return false;
  return fabsf(ScrewTargetAngle(inst, pos_deg) - inst->screw.motor->measure.total_angle) < inst->screw.pos_tol_deg;
}

/* 扳机丝杆位置环输出: 目标 = 射力位置(相对零位)
 * @note 零点无效(未校准/校准中止)时位置目标没有意义, 只能速度环抱死当前位置 -> 丝杆不动 */
static void ApplyScrewPosition(ShootDartInstance* inst) {
  if (!inst->screw.zero_valid) {
    DJIMotorOuterLoop(inst->screw.motor, SPEED_LOOP);
    DJIMotorSetPIDRef(inst->screw.motor, 0.0f);
    return;
  }
  DJIMotorOuterLoop(inst->screw.motor, ANGLE_LOOP);
  DJIMotorSetPIDRef(inst->screw.motor, ScrewTargetAngle(inst, inst->screw.pos_deg));
}

/* 故障: 保持当前位置(不断力矩)
 * @warning 弹簧负载下断力矩 = 机构被拉簧带飞(失控加速 + 反拖发电过压), 只有失能才真正断输出 */
static void EnterFault(ShootDartInstance* inst) {
  inst->state = DART_STATE_FAULT;
  inst->cali.step = CALI_STEP_BELT_DRIVE_TO_STOP;
  inst->charge.step = CHARGE_STEP_PREP_SCREW;
  inst->fire.step = FIRE_STEP_RELEASE;
  SetServoAngle(inst, inst->servo.catch_deg);  // 回卡位角保持扣住
  if (inst->belt.zero_valid) {
    inst->belt.hold_pos = 0.5f * ((inst->belt.motor[0]->measure.total_angle - inst->belt.zero_offset[0]) +
                                   (inst->belt.motor[1]->measure.total_angle - inst->belt.zero_offset[1]));
  } else {
    inst->belt.hold_pos = 0.0f;
  }
  inst->belt.ff_dps = 0.0f;  // 清运动前馈, 否则故障后还会按 a*dt 衰减着"滑一段"
  DartBuzzerFault();
}

/* 开始一次零位校准(同步带 + 扳机丝杆) */
static void StartCalibration(ShootDartInstance* inst, uint32_t now) {
  bool from_fault = (inst->state == DART_STATE_FAULT);
  inst->is_calibrated = false;
  inst->belt.zero_valid = false;
  inst->screw.zero_valid = false;  // 丝杆零点一并作废: 校准完成前禁止位置闭环
  inst->recovery_retract = false;
  inst->cali.step = CALI_STEP_BELT_DRIVE_TO_STOP;
  inst->cali.start_ms = now;
  inst->cali.verify_retry = 0;
  ResetStallState(inst);
  ClearBeltControl(inst);
  PIDClear(&inst->screw.motor->motor_controller.speed_PID);
  PIDClear(&inst->screw.motor->motor_controller.angle_PID);
  for (int i = 0; i < 2; i++) DJIMotorEnable(inst->belt.motor[i]);  // 故障恢复路径上可能处于停机
  DJIMotorEnable(inst->screw.motor);
  inst->state = DART_STATE_CALIBRATING;
  DartBuzzerFaultCleared();
  DartBuzzerCaliStart();
  DartBuzzerCaliBgmStart();
  LOGINFO("[dart] start zero calibration (belt + screw)");
  if (from_fault) {
    // 故障后重新校准同样会移动整个扳机: 操作手必须先确认已卸压
    LOGWARNING("[dart] recalibrating from FAULT: ensure the platform is NOT locked by the trigger (spring unloaded) "
               "before proceeding - screw calibration moves the whole trigger");
  }
}

/* ==================== 状态处理 ==================== */

/* 进入丝杆校准的"顶零位"给进步: 复位运动确认/堵转记录/行程起点并清 PID */
static void ScrewCaliBeginDrive(ShootDartInstance* inst) {
  inst->screw.moved = false;
  inst->screw.stall.tracking = false;
  inst->screw.stall.start_ms = 0;
  inst->screw.travel_start = inst->screw.motor->measure.total_angle;
  PIDClear(&inst->screw.motor->motor_controller.speed_PID);
  PIDClear(&inst->screw.motor->motor_controller.angle_PID);
}

/* 丝杆低限流高速顶零位(首发与二次确认两个给进步共用): 只判状态, 不推进状态机
 * @note 运动确认: 低限流下电机可能根本转不起来(实测速度天然≈0), 若不先确认"确实动过"就判堵转,
 *       会把零点记在开机位置 -> 必须先见到足够速度/位移才允许判堵转。 */
static Screw_Drive_Result_e ScrewDriveToZero(ShootDartInstance* inst, uint32_t now) {
  DJIMotorInstance* motor = inst->screw.motor;
  DJIMotorOuterLoop(motor, SPEED_LOOP);
  DJIMotorSetPIDRef(motor, inst->screw.cali_direction * inst->screw.cali_speed_dps);

  float travel = fabsf(motor->measure.total_angle - inst->screw.travel_start);
  uint32_t elapsed_ms = now - inst->step_start_ms;

  if (!inst->screw.moved) {
    if (fabsf(motor->measure.speed_aps) > inst->screw.cali_move_speed_dps || travel > inst->screw.cali_move_dist_deg) {
      inst->screw.moved = true;  // 确认动过, 之后才允许判堵转
    } else if (elapsed_ms > inst->screw.cali_nomove_timeout_ms) {
      return SCREW_DRIVE_NO_MOTION;  // 一直没动: 可能本来就在限位上, 也可能卡死, 由调用方区分
    }
  }
  if (inst->screw.cali_max_travel_deg > 0.0f && travel > inst->screw.cali_max_travel_deg) return SCREW_DRIVE_OVER_TRAVEL;
  if (inst->screw.moved &&
      CheckStall(&inst->screw.stall, motor, now, inst->screw.cali_stall_speed_dps, inst->screw.cali_stall_ms)) {
    return SCREW_DRIVE_STALLED;
  }
  if (elapsed_ms > inst->screw.cali_timeout_ms) return SCREW_DRIVE_TIMEOUT;
  return SCREW_DRIVE_MOVING;
}

static void HandleCalibrating(ShootDartInstance* inst, uint32_t now) {
  switch (inst->cali.step) {
    case CALI_STEP_BELT_DRIVE_TO_STOP:
      ApplyScrewPosition(inst);  // 丝杆保持不动
      SetBeltSpeed(inst, inst->belt.cali_direction * inst->belt.cali_speed_dps);
      if (now - inst->step_start_ms > inst->belt.start_grace_ms) {  // 起步宽限, 防速度没上来就误判
        for (int i = 0; i < 2; i++) {
          if (CheckStall(&inst->belt.stall[i], inst->belt.motor[i], now, inst->belt.stall_speed_dps,
                        inst->belt.stall_ms))
            inst->belt.stalled[i] = true;
        }
      }
      if (inst->belt.stalled[0] && inst->belt.stalled[1]) {
        for (int i = 0; i < 2; i++) inst->belt.zero_offset[i] = inst->belt.motor[i]->measure.total_angle;
        inst->belt.zero_valid = true;  // 两侧零点同时建立(=两侧零点同步)
        ClearBeltControl(inst);
        inst->cali.step = CALI_STEP_BELT_BACKOFF;
        inst->step_start_ms = now;
        inst->cali.log_ms = now;
        LOGINFO("[dart] belt zero found (L %d, R %d, diff %d), back off %d deg at %d deg/s",
                (int)inst->belt.zero_offset[0], (int)inst->belt.zero_offset[1],
                (int)(inst->belt.zero_offset[0] - inst->belt.zero_offset[1]), (int)inst->belt.backoff_deg,
                (int)inst->belt.backoff_speed_dps);
      } else if (now - inst->cali.start_ms > inst->belt.cali_timeout_ms) {
        LOGERROR("[dart] fault: belt calibration stall timeout");
        EnterFault(inst);
      }
      break;

    case CALI_STEP_BELT_BACKOFF: {
      ApplyScrewPosition(inst);
      SetBeltPosition(inst, inst->belt.home_deg, inst->belt.backoff_speed_dps, BELT_MOVE_HOME);
      // 超时按"回撤距离/回撤限速 + 4s 余量"算(不能用顶限位步的超时, 否则必误报)
      uint32_t budget_ms = (uint32_t)(inst->belt.backoff_deg / inst->belt.backoff_speed_dps * 1000.0f) + 4000u;
      if (BeltPositionReached(inst, inst->belt.home_deg, inst->belt.pos_tol_deg)) {
        // 同步带零点完成(挡块已在释放位), 接着校准扳机丝杆零点
        ResetStallState(inst);
        ScrewCaliBeginDrive(inst);
        inst->cali.step = CALI_STEP_SCREW_DRIVE_TO_STOP;
        inst->step_start_ms = now;
        inst->cali.log_ms = now;
        LOGINFO("[dart] belt zero done, start screw zero calibration (dir %s, feed %d deg/s, limit %d)",
                inst->screw.cali_direction < 0.0f ? "-" : "+", (int)inst->screw.cali_speed_dps,
                (int)inst->screw.cali_max_out);
      } else {
        if (now - inst->cali.log_ms >= 1000u) {  // 1Hz 打印回撤进度
          inst->cali.log_ms = now;
          LOGINFO("[dart] backoff %d/%d ms, L err %d, R err %d, tol %d", (int)(now - inst->step_start_ms),
                  (int)budget_ms,
                  (int)((inst->belt.zero_offset[0] + inst->belt.home_deg) - inst->belt.motor[0]->measure.total_angle),
                  (int)((inst->belt.zero_offset[1] + inst->belt.home_deg) - inst->belt.motor[1]->measure.total_angle),
                  (int)inst->belt.pos_tol_deg);
        }
        if (now - inst->step_start_ms > budget_ms) {
          LOGERROR("[dart] fault: belt calibration backoff timeout");
          EnterFault(inst);
        }
      }
      break;
    }

    case CALI_STEP_SCREW_DRIVE_TO_STOP: {
      SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);  // 带保持释放位
      Screw_Drive_Result_e res = ScrewDriveToZero(inst, now);
      if (res == SCREW_DRIVE_MOVING) {
        if (now - inst->cali.log_ms >= 1000u) {  // 1Hz 打印给进状态: 用于标定"限流下的实际给进速度"与堵转阈值
          inst->cali.log_ms = now;
          LOGINFO("[dart] screw cali feed: travel %d deg, speed %d dps, cur %d, moved %d",
                  (int)fabsf(inst->screw.motor->measure.total_angle - inst->screw.travel_start),
                  (int)inst->screw.motor->measure.speed_aps, (int)inst->screw.motor->measure.real_current,
                  inst->screw.moved ? 1 : 0);
        }
        break;
      }
      if (res == SCREW_DRIVE_STALLED || res == SCREW_DRIVE_NO_MOTION) {
        // 候选零点: 堵转, 或起步后一直不动(可能本来就在零位限位上); 一律回退后二次确认, 不直接认零点
        inst->screw.cand_zero = inst->screw.motor->measure.total_angle;
        inst->cali.step = CALI_STEP_SCREW_VERIFY_BACKOFF;
        inst->step_start_ms = now;
        inst->cali.log_ms = now;
        LOGINFO("[dart] screw zero candidate %d (%s), back off %d deg to verify", (int)inst->screw.cand_zero,
                res == SCREW_DRIVE_STALLED ? "stalled" : "no motion, already at limit?",
                (int)inst->screw.cali_verify_backoff_deg);
        break;
      }
      LOGERROR("[dart] fault: screw calibration %s (travel %d deg, speed %d dps, check direction / travel / limit)",
               res == SCREW_DRIVE_OVER_TRAVEL ? "over travel" : "stall timeout",
               (int)fabsf(inst->screw.motor->measure.total_angle - inst->screw.travel_start),
               (int)inst->screw.motor->measure.speed_aps);
      EnterFault(inst);
      break;
    }

    case CALI_STEP_SCREW_VERIFY_BACKOFF: {
      SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
      // 从候选零点沿"远离零位"方向回退(位置环, 限速由任务按本步统一设置)
      float target = inst->screw.cand_zero - inst->screw.cali_direction * inst->screw.cali_verify_backoff_deg;
      DJIMotorOuterLoop(inst->screw.motor, ANGLE_LOOP);
      DJIMotorSetPIDRef(inst->screw.motor, target);
      if (fabsf(target - inst->screw.motor->measure.total_angle) < inst->screw.pos_tol_deg) {
        ScrewCaliBeginDrive(inst);
        inst->cali.step = CALI_STEP_SCREW_VERIFY_DRIVE;
        inst->step_start_ms = now;
        inst->cali.log_ms = now;
      } else if (now - inst->step_start_ms > inst->screw.cali_timeout_ms) {
        LOGERROR("[dart] fault: screw verify backoff timeout (cand %d, cur %d)", (int)inst->screw.cand_zero,
                 (int)inst->screw.motor->measure.total_angle);
        EnterFault(inst);
      }
      break;
    }

    case CALI_STEP_SCREW_VERIFY_DRIVE: {
      SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
      Screw_Drive_Result_e res = ScrewDriveToZero(inst, now);
      if (res == SCREW_DRIVE_MOVING) {
        if (now - inst->cali.log_ms >= 1000u) {
          inst->cali.log_ms = now;
          LOGINFO("[dart] screw verify feed: travel %d deg, speed %d dps, cur %d, moved %d",
                  (int)fabsf(inst->screw.motor->measure.total_angle - inst->screw.travel_start),
                  (int)inst->screw.motor->measure.speed_aps, (int)inst->screw.motor->measure.real_current,
                  inst->screw.moved ? 1 : 0);
        }
        break;
      }
      if (res != SCREW_DRIVE_STALLED) {
        // 刚回退成功却顶不动/超时/超行程: 机构卡死或方向/行程配置有问题, 不能把当前位置当零点
        LOGERROR("[dart] fault: screw verify feed failed (result %d), check inst->screw.cali_direction / travel / jam",
                 (int)res);
        EnterFault(inst);
        break;
      }
      float zero_now = inst->screw.motor->measure.total_angle;
      float diff = fabsf(zero_now - inst->screw.cand_zero);
      if (diff <= inst->screw.cali_verify_tol_deg) {
        // 两次堵转位置一致 -> 零点确认; 之后位置环回射力中位
        inst->screw.zero_offset = zero_now;
        inst->screw.zero_valid = true;
        inst->screw.pos_deg = inst->screw.pos_mid_deg;
        PIDClear(&inst->screw.motor->motor_controller.speed_PID);
        PIDClear(&inst->screw.motor->motor_controller.angle_PID);
        inst->cali.step = CALI_STEP_SCREW_TO_MID;
        inst->step_start_ms = now;
        LOGINFO("[dart] screw zero confirmed %d (cand %d, diff %d deg), move to mid %d deg", (int)zero_now,
                (int)inst->screw.cand_zero, (int)diff, (int)inst->screw.pos_deg);
      } else if (inst->cali.verify_retry < inst->screw.cali_verify_retry_max) {
        // 两次堵转位置不一致: 第一次是假堵转(卡滞/异物), 以这次为新候选再确认一次
        LOGWARNING("[dart] screw stall mismatch (cand %d vs %d, diff %d deg): first stall was false, re-verify %d/%d",
                   (int)inst->screw.cand_zero, (int)zero_now, (int)diff, (int)(inst->cali.verify_retry + 1),
                   (int)inst->screw.cali_verify_retry_max);
        inst->cali.verify_retry++;
        inst->screw.cand_zero = zero_now;
        inst->cali.step = CALI_STEP_SCREW_VERIFY_BACKOFF;
        inst->step_start_ms = now;
      } else {
        LOGERROR("[dart] fault: screw zero not reproducible after %d retries (cand %d vs %d)", (int)inst->cali.verify_retry,
                 (int)inst->screw.cand_zero, (int)zero_now);
        EnterFault(inst);
      }
      break;
    }

    case CALI_STEP_SCREW_TO_MID: {
      SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
      ApplyScrewPosition(inst);  // 位置环回射力中位(零点已有效)
      if (ScrewPositionReached(inst, inst->screw.pos_deg)) {
        inst->is_calibrated = true;  // 同步带零点 + 丝杆零点都有效
        inst->state = DART_STATE_IDLE;
        inst->cali.step = CALI_STEP_BELT_DRIVE_TO_STOP;
        inst->cali.verify_retry = 0;
        DartBuzzerCaliDone();
        LOGINFO("[dart] calibration done (belt + screw): screw zero %d, force pos %d/%d deg, is_calibrated=1",
                (int)inst->screw.zero_offset, (int)ScrewPosDeg(inst), (int)inst->screw.pos_deg);
      } else if (now - inst->step_start_ms > inst->screw.cali_timeout_ms) {
        LOGERROR("[dart] fault: screw not reaching mid position (tgt %d, cur %d deg), check inst->screw.cali_direction "
                 "/ inst->screw.pos_max_deg",
                 (int)inst->screw.pos_deg, (int)ScrewPosDeg(inst));
        EnterFault(inst);
      }
      break;
    }

    default:
      inst->cali.step = CALI_STEP_BELT_DRIVE_TO_STOP;
      break;
  }
}

static void HandleCharging(ShootDartInstance* inst, uint32_t now) {
  switch (inst->charge.step) {
    case CHARGE_STEP_PREP_SCREW: {
      // 拉伸量由丝杆位置(射力)决定, 必须先就位再拉拽
      SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
      if (ScrewPositionReached(inst, inst->screw.pos_deg)) {
        ResetStallState(inst);
        inst->charge.step = CHARGE_STEP_DRIVE;
        inst->step_start_ms = now;
      } else if (now - inst->step_start_ms > inst->screw.settle_timeout_ms) {
        LOGERROR("[dart] fault: screw not in position before charge (tgt %d, cur %d, tol %d)",
                 (int)inst->screw.pos_deg, (int)ScrewPosDeg(inst), (int)inst->screw.pos_tol_deg);
        EnterFault(inst);
      }
      break;
    }

    case CHARGE_STEP_DRIVE: {
      // 扳机锁定态是单向通道: 平台会滑过扳机继续被后拉, 储能不会堵转, 按行程判完成
      SetBeltPosition(inst, inst->belt.charge_deg, inst->belt.charge_speed_dps, BELT_MOVE_CHARGE);
      if (BeltPositionReached(inst, inst->belt.charge_deg, inst->belt.charge_tol_deg)) {
        uint32_t elapsed_ms = now - inst->step_start_ms;
        inst->charge.step = CHARGE_STEP_RETRACT;
        inst->step_start_ms = now;
        LOGINFO("[dart] charge stroke done in %d ms (moving), reset to release position", (int)elapsed_ms);
      } else {
        // 堵转看门狗: 两侧同时转不动才算顶死; 单侧慢由差模环自动纠偏(不停机不故障)
        bool stalled = false;
        if (now - inst->step_start_ms > inst->belt.start_grace_ms) {
          stalled = true;
          for (int i = 0; i < 2; i++) {
            if (!CheckStall(&inst->belt.stall[i], inst->belt.motor[i], now, inst->belt.charge_stall_speed_dps,
                            inst->belt.charge_stall_ms))
              stalled = false;
          }
        }
        if (stalled) {
          // 两侧同时顶死: 离目标近 = 拉到机械末端(正常完成); 离目标远 = 真卡滞/超行程(故障)
          float err0 = fabsf((inst->belt.zero_offset[0] + inst->belt.charge_deg) - inst->belt.motor[0]->measure.total_angle);
          float err1 = fabsf((inst->belt.zero_offset[1] + inst->belt.charge_deg) - inst->belt.motor[1]->measure.total_angle);
          float err_max = err0 > err1 ? err0 : err1;
          if (err_max < inst->belt.end_tol_deg) {
            uint32_t elapsed_ms = now - inst->step_start_ms;
            ResetStallState(inst);
            inst->charge.step = CHARGE_STEP_RETRACT;
            inst->step_start_ms = now;
            inst->belt.ff_dps = 0.0f;  // 同上: 顶死后立即开始回撤, 不从前馈高值慢慢降
            LOGINFO("[dart] charge stroke done at hard stop (err %d deg) in %d ms, reset to release position",
                    (int)err_max, (int)elapsed_ms);
          } else {
            LOGERROR("[dart] fault: belt stalled during charge far from target (err %d deg, check charge travel)",
                     (int)err_max);
            EnterFault(inst);
          }
        } else if (now - inst->step_start_ms > inst->belt.charge_timeout_ms) {
          LOGERROR("[dart] fault: charge timeout");
          EnterFault(inst);
        }
      }
      break;
    }

    case CHARGE_STEP_RETRACT:
      SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
      if (BeltPositionReached(inst, inst->belt.home_deg, inst->belt.pos_tol_deg)) {
        inst->state = DART_STATE_READY;
        DartBuzzerChargeDone();
        LOGINFO("[dart] charged, ready to fire");
      } else if (now - inst->step_start_ms > inst->belt.retract_timeout_ms) {
        LOGERROR("[dart] fault: retract timeout");
        EnterFault(inst);
      }
      break;

    default:
      inst->charge.step = CHARGE_STEP_PREP_SCREW;
      break;
  }
}

static void HandleFiring(ShootDartInstance* inst, uint32_t now) {
  // 发射只动舵机, 但同步带必须主动保持在释放位(不调 SetPIDRef 会冻结上一拍电流指令 -> 可能漂移)
  SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
  switch (inst->fire.step) {
    case FIRE_STEP_RELEASE:
      SetServoAngle(inst, inst->servo.release_deg);
      if (now - inst->step_start_ms >= inst->servo.settle_ms) {
        inst->fire.step = FIRE_STEP_DWELL;
        inst->step_start_ms = now;
      }
      break;

    case FIRE_STEP_DWELL:
      if (now - inst->step_start_ms >= inst->servo.fire_dwell_ms) {
        inst->fire.step = FIRE_STEP_RESET;
        inst->step_start_ms = now;
      }
      break;

    case FIRE_STEP_RESET:
      SetServoAngle(inst, inst->servo.catch_deg);
      if (now - inst->step_start_ms >= inst->servo.settle_ms) {
        inst->fire.step = FIRE_STEP_RELEASE;
        inst->state = DART_STATE_IDLE;
        DartBuzzerFireDone();
        LOGINFO("[dart] fire sequence done, back to idle");
      }
      break;

    default:
      inst->fire.step = FIRE_STEP_RELEASE;
      break;
  }
}

/* 消费一次性命令 */
static void HandleCommand(ShootDartInstance* inst, uint32_t now) {
  Dart_Cmd_e cmd = inst->pending_cmd;
  inst->pending_cmd = DART_CMD_NONE;
  if (cmd == DART_CMD_NONE) return;

  switch (cmd) {
    case DART_CMD_CALIBRATE:
      if (inst->debug.enabled) {
        LOGWARNING("[dart] calibrate command ignored in debug mode (switch to normal mode)");
        DartBuzzerCmdRejected();
      } else if (inst->state == DART_STATE_IDLE || inst->state == DART_STATE_FAULT) {
        StartCalibration(inst, now);
      } else {
        LOGWARNING("[dart] calibrate command ignored");
        DartBuzzerCmdRejected();
      }
      break;

    case DART_CMD_CHARGE:
      if (inst->debug.enabled) {
        LOGWARNING("[dart] charge command ignored in debug mode (switch to normal mode)");
        DartBuzzerCmdRejected();
      } else if (inst->state == DART_STATE_IDLE && inst->is_calibrated && !inst->recovery_retract) {
        inst->charge.step = CHARGE_STEP_PREP_SCREW;
        inst->step_start_ms = now;
        inst->state = DART_STATE_CHARGING;
        DartBuzzerChargeStart();
        LOGINFO("[dart] charge sequence start (belt target %d deg, screw pos %d deg)", (int)inst->belt.charge_deg,
                (int)inst->screw.pos_deg);
      } else if (inst->recovery_retract) {
        LOGWARNING("[dart] charge ignored: recovery retract in progress (block not at release position yet)");
        DartBuzzerCmdRejected();
      } else {
        LOGWARNING("[dart] charge ignored: state=%d (need IDLE=%d), is_calibrated=%d, recovery_retract=%d",
                   (int)inst->state, (int)DART_STATE_IDLE, inst->is_calibrated ? 1 : 0,
                   inst->recovery_retract ? 1 : 0);
        DartBuzzerCmdRejected();
      }
      break;

    case DART_CMD_FIRE:
      if (inst->debug.enabled) {
        LOGWARNING("[dart] fire command ignored in debug mode (switch to normal mode)");
        DartBuzzerCmdRejected();
      } else if (inst->state == DART_STATE_READY) {
        inst->fire.step = FIRE_STEP_RELEASE;
        inst->step_start_ms = now;
        inst->state = DART_STATE_FIRING;
        DartBuzzerFire();
        LOGINFO("[dart] fire sequence start");
      } else {
        LOGWARNING("[dart] fire command ignored");
        DartBuzzerCmdRejected();
      }
      break;

    default:
      break;
  }
}

/* 同步偏差监测与状态日志(只告警不停机: 偏差由差模环自动纠偏)
 * @note 校准中不检查(回撤时零点刚建立, 两侧起步有先后, 报偏差没有意义) */
static void MonitorBeltSync(ShootDartInstance* inst, uint32_t now) {
  if (!inst->belt.zero_valid || inst->state == DART_STATE_CALIBRATING) return;
  float pos0 = inst->belt.pos_rel[0];
  float pos1 = inst->belt.pos_rel[1];
  if (fabsf(pos0 - pos1) > inst->belt.sync_warn_deg && now - inst->belt.sync_warn_ms > inst->sync_warn_period_ms) {
    inst->belt.sync_warn_ms = now;
    LOGERROR("[dart] belt motors sync deviation exceeded: %d deg (L %d, R %d, thr %d)", (int)(pos0 - pos1),
             (int)pos0, (int)pos1, (int)inst->belt.sync_warn_deg);
  }
  // 运动时 1Hz 打同步状态: ff/v=前馈与共模给定, posdiff=扣零点位置差(∝张力差), err/u/si=差模环
  if (fabsf(inst->belt.v_common_dps) > inst->belt.sync_log_min_speed_dps &&
      now - inst->belt.sync_log_ms >= inst->sync_warn_period_ms) {
    inst->belt.sync_log_ms = now;
    LOGINFO("[dart] belt sync ff %d v %d posdiff %d err %d bal %d u %d si %d trim %d cur %d/%d spd %d/%d",
            (int)inst->belt.v_ff_dps, (int)inst->belt.v_common_dps, (int)(pos0 - pos1),
            (int)(inst->belt.pos_diff - inst->belt.diff_ref), (int)inst->belt.balance_deg, (int)inst->belt.sync_u,
            (int)inst->belt.sync_i, (int)inst->belt.tension_trim, (int)inst->belt.motor[0]->measure.real_current,
            (int)inst->belt.motor[1]->measure.real_current, (int)inst->belt.motor[0]->measure.speed_aps,
            (int)inst->belt.motor[1]->measure.speed_aps);
  }
}

/* 调试点动: 摇杆速率积分出两侧共用的虚拟位置目标, 共模给两侧同一速度给定, 差模自动纠偏
 * @note 反向打杆/松手时目标重同步到实际位置, 避免"先回绕误差"/"松手后飘一段";
 *       目标超前实测超过 MAX_ERR 时暂停积分, 顶到机械限位不跑飞 */
static void ApplyDebugMove(ShootDartInstance* inst, float dt_s, uint32_t now) {
  DJIMotorInstance* belt_l = inst->belt.motor[0];
  DJIMotorInstance* belt_r = inst->belt.motor[1];

  if (!inst->debug.belt_synced) {
    // 进入点动: 目标取两侧当前位置平均, 以当前位置差为张力差基准, 同步环状态就地重置
    inst->debug.belt_target = 0.5f * (belt_l->measure.total_angle + belt_r->measure.total_angle);
    inst->debug.belt_diff_base = belt_l->measure.total_angle - belt_r->measure.total_angle;
    inst->belt.diff_base = inst->debug.belt_diff_base;
    inst->belt.diff_ref = inst->debug.belt_diff_base;
    inst->belt.pos_diff = inst->debug.belt_diff_base;
    inst->belt.tension_trim = 0.0f;
    inst->belt.i_diff_filt = 0.0f;
    inst->belt.sync_i = 0.0f;
    inst->belt.sync_u = 0.0f;
    inst->belt.add_current[0] = 0.0f;
    inst->belt.add_current[1] = 0.0f;
    inst->belt.ff_dps = 0.0f;
    inst->debug.belt_synced = true;
  }
  if (!inst->debug.screw_synced) {
    inst->debug.screw_target = inst->screw.motor->measure.total_angle;
    inst->debug.screw_synced = true;
  }

  // ---- 同步带: 摇杆速率 -> 双侧共用虚拟位置目标 ----
  float actual = 0.5f * (belt_l->measure.total_angle + belt_r->measure.total_angle);
  float rate = inst->debug.belt_speed_dps;
  float follow_err = inst->debug.belt_target - actual;
  if (rate != 0.0f && follow_err != 0.0f && ((rate > 0.0f) != (follow_err > 0.0f))) {
    inst->debug.belt_target = actual;  // 反向: 先重同步目标, 否则要先"回绕"滞后误差
    follow_err = 0.0f;
  }
  if (rate == 0.0f && inst->debug.belt_rate_last != 0.0f) {
    inst->debug.belt_target = actual;  // 松手: 收回目标领跑量, 立即停住
    follow_err = 0.0f;
  }
  inst->debug.belt_rate_last = rate;
  if (fabsf(follow_err) < inst->debug.belt_max_err_deg) inst->debug.belt_target += rate * dt_s;
  float limit = fabsf(rate);
  if (limit < inst->debug.belt_sync_speed_dps) limit = inst->debug.belt_sync_speed_dps;
  inst->belt.common_pid.MaxOut = limit;
  inst->belt.common_ref = inst->debug.belt_target;
  BeltSyncUpdate(inst, rate, inst->belt.max_speed_dps);  // 点动速度前馈 = 摇杆速率

  // ---- 丝杆: 速度前馈 + P 跟踪虚拟位置目标; READY 时平台被扳机锁住, 禁止动丝杆 ----
  if (inst->state != DART_STATE_READY) {
    float s_actual = inst->screw.motor->measure.total_angle;
    float s_rate = inst->debug.screw_speed_dps;
    float s_follow_err = inst->debug.screw_target - s_actual;
    if (s_rate != 0.0f && s_follow_err != 0.0f && ((s_rate > 0.0f) != (s_follow_err > 0.0f))) {
      inst->debug.screw_target = s_actual;
      s_follow_err = 0.0f;
    }
    if (s_rate == 0.0f && inst->debug.screw_rate_last != 0.0f) {
      inst->debug.screw_target = s_actual;
      s_follow_err = 0.0f;
    }
    inst->debug.screw_rate_last = s_rate;
    if (fabsf(s_follow_err) < inst->debug.screw_max_err_deg) inst->debug.screw_target += s_rate * dt_s;
    float s_v_cmd = s_rate + inst->debug.screw_kp * s_follow_err;
    float s_cap = (s_rate == 0.0f) ? inst->debug.screw_hold_speed_dps : inst->screw.max_speed_dps;
    VAL_LIMIT(s_v_cmd, -s_cap, s_cap);
    DJIMotorOuterLoop(inst->screw.motor, SPEED_LOOP);
    DJIMotorSetPIDRef(inst->screw.motor, s_v_cmd);
  } else {
    ApplyScrewPosition(inst);  // 保持射力位置不动
  }

  // ---- 状态日志(500ms): 位置差偏差大时告警, 否则正常状态 ----
  float pos_diff = (belt_l->measure.total_angle - belt_r->measure.total_angle) - inst->debug.belt_diff_base;
  if (now - inst->debug.log_ms >= inst->debug.log_period_ms) {
    inst->debug.log_ms = now;
    if (fabsf(pos_diff) > inst->debug.belt_sync_warn_deg) {
      LOGERROR("[dart] debug belt sync posdiff %d deg (L %d, R %d, tgt %d)", (int)pos_diff,
               (int)belt_l->measure.total_angle, (int)belt_r->measure.total_angle, (int)inst->debug.belt_target);
    } else {
      // pos: 已校准时=相对零点的位置(0=释放方向硬限位); 未校准(调试档直接上电)=上电累计原始角
      int pos_l = (int)(inst->belt.zero_valid ? inst->belt.pos_rel[0] : belt_l->measure.total_angle);
      int pos_r = (int)(inst->belt.zero_valid ? inst->belt.pos_rel[1] : belt_r->measure.total_angle);
      LOGINFO("[dart] debug spd %d/%d pos %d/%d posdiff %d err %d cur %d/%d iout %d", (int)belt_l->measure.speed_aps,
              (int)belt_r->measure.speed_aps, pos_l, pos_r,
              (int)pos_diff, (int)follow_err, (int)belt_l->measure.real_current, (int)belt_r->measure.real_current,
              (int)belt_l->motor_controller.speed_PID.Iout);
      LOGINFO("[dart] debug sync ff %d v %d posdiff %d ref %d u %d si %d add %d/%d rel_speed %d", (int)inst->belt.v_ff_dps,
              (int)inst->belt.v_common_dps, (int)inst->belt.pos_diff, (int)inst->belt.diff_ref, (int)inst->belt.sync_u,
              (int)inst->belt.sync_i, (int)inst->belt.add_current[0], (int)inst->belt.add_current[1],
              (int)(belt_l->measure.speed_aps - belt_r->measure.speed_aps));
    }
  }
}

/* ==================== 对外接口 ==================== */

ShootDartInstance* ShootDartInit(const ShootDart_Init_Config_s* cfg) {
  ShootDartInstance* inst = (ShootDartInstance*)zmalloc(sizeof(ShootDartInstance));

  /* ================= 参数一次性分发到各子机构 =================
   * 配置用完即弃: 实例里不留配置副本, 电机/PWM/PID 配置只在初始化时用一次。 */

  /* ---- 同步带: 行程/限速/限流/判据 ---- */
  inst->belt.charge_deg = cfg->belt_travel.charge_deg;
  inst->belt.pos_tol_deg = cfg->belt_travel.pos_tol_deg;
  inst->belt.end_tol_deg = cfg->belt_travel.end_tol_deg;
  inst->belt.charge_tol_deg = cfg->belt_travel.charge_tol_deg;
  inst->belt.max_out = cfg->belt_travel.max_out;
  inst->belt.integral_limit = cfg->belt_travel.integral_limit;
  inst->belt.max_speed_dps = cfg->belt_travel.max_speed_dps;
  inst->belt.home_speed_dps = cfg->belt_travel.home_speed_dps;
  inst->belt.charge_speed_dps = cfg->belt_travel.charge_speed_dps;
  inst->belt.charge_stall_speed_dps = cfg->belt_travel.charge_stall_speed_dps;
  inst->belt.charge_stall_ms = cfg->belt_travel.charge_stall_ms;
  inst->belt.charge_timeout_ms = cfg->belt_travel.charge_timeout_ms;
  inst->belt.retract_timeout_ms = cfg->belt_travel.retract_timeout_ms;

  /* ---- 同步带: 控制增益 ---- */
  inst->belt.pos_kp = cfg->belt_control.pos_kp;
  inst->belt.sync_kp = cfg->belt_control.sync_kp;
  inst->belt.sync_ki = cfg->belt_control.sync_ki;
  inst->belt.sync_ki_limit = cfg->belt_control.sync_ki_limit;
  inst->belt.sync_kd_vel = cfg->belt_control.sync_kd_vel;
  inst->belt.sync_torque_max = cfg->belt_control.sync_torque_max;
  inst->belt.sync_diff_lpf_tau_s = cfg->belt_control.sync_diff_lpf_tau_s;
  inst->belt.sync_deadband_deg = cfg->belt_control.sync_deadband_deg;
  inst->belt.integral_blend = cfg->belt_control.integral_blend;
  inst->belt.balance_kp = cfg->belt_control.balance_kp;
  inst->belt.balance_lpf_tau_s = cfg->belt_control.balance_lpf_tau_s;
  inst->belt.balance_max_deg = cfg->belt_control.balance_max_deg;
  inst->belt.tension_trim_kp = cfg->belt_control.tension_trim_kp;
  inst->belt.tension_trim_lpf_tau_s = cfg->belt_control.tension_trim_lpf_tau_s;
  inst->belt.tension_trim_deadband = cfg->belt_control.tension_trim_deadband;
  inst->belt.tension_trim_limit_deg = cfg->belt_control.tension_trim_limit_deg;
  inst->belt.track_acc_dps2 = cfg->belt_control.track_acc_dps2;
  inst->belt.track_p_corr_dps = cfg->belt_control.track_p_corr_dps;
  inst->belt.track_ff_v0_dps = cfg->belt_control.track_ff_v0_dps;

  /* ---- 同步带: 咬合区限速 + 回撤末段斜坡 ---- */
  inst->belt.engage_pos_deg = cfg->belt_control.engage_pos_deg;
  inst->belt.engage_half_deg = cfg->belt_control.engage_half_deg;
  inst->belt.engage_speed_dps = cfg->belt_control.engage_speed_dps;
  inst->belt.engage_margin_deg = cfg->belt_control.engage_margin_deg;
  inst->belt.home_approach_dist_deg = cfg->belt_control.home_approach_dist_deg;
  inst->belt.home_approach_speed_dps = cfg->belt_control.home_approach_speed_dps;
  inst->belt.home_approach_decel_dps2 = cfg->belt_control.home_approach_decel_dps2;
  inst->belt.home_creep_dist_deg = cfg->belt_control.home_creep_dist_deg;
  inst->belt.home_creep_speed_dps = cfg->belt_control.home_creep_speed_dps;
  inst->belt.home_creep_taper_deg = cfg->belt_control.home_creep_taper_deg;

  /* ---- 同步带: 零位校准 ---- */
  inst->belt.cali_speed_dps = cfg->belt_cali.cali_speed_dps;
  inst->belt.cali_direction = cfg->belt_cali.cali_direction;
  inst->belt.cali_max_out = cfg->belt_cali.cali_max_out;
  inst->belt.cali_integral_limit = cfg->belt_cali.cali_integral_limit;
  inst->belt.cali_timeout_ms = cfg->belt_cali.cali_timeout_ms;
  inst->belt.backoff_deg = cfg->belt_cali.backoff_deg;
  inst->belt.backoff_speed_dps = cfg->belt_cali.backoff_speed_dps;
  inst->belt.stall_speed_dps = cfg->belt_cali.stall_speed_dps;
  inst->belt.stall_ms = cfg->belt_cali.stall_ms;
  inst->belt.start_grace_ms = cfg->belt_cali.start_grace_ms;
  inst->belt.sync_warn_deg = cfg->belt_control.sync_warn_deg;
  inst->belt.sync_log_min_speed_dps = cfg->belt_control.sync_log_min_speed_dps;
  // 派生量: 释放位 = 校准顶到限位后的回撤距离(唯一真值只填一处)
  inst->belt.home_deg = inst->belt.backoff_deg;

  /* ---- 扳机丝杆 ---- */
  inst->screw.pos_min_deg = cfg->screw.pos_min_deg;
  inst->screw.pos_max_deg = cfg->screw.pos_max_deg;
  inst->screw.pos_tol_deg = cfg->screw.pos_tol_deg;
  inst->screw.max_out = cfg->screw.max_out;
  inst->screw.integral_limit = cfg->screw.integral_limit;
  inst->screw.max_speed_dps = cfg->screw.max_speed_dps;
  inst->screw.adj_dps = cfg->screw.adj_dps;
  inst->screw.settle_timeout_ms = cfg->screw.settle_timeout_ms;
  inst->screw.cali_direction = cfg->screw.cali_direction;
  inst->screw.cali_speed_dps = cfg->screw.cali_speed_dps;
  inst->screw.cali_max_out = cfg->screw.cali_max_out;
  inst->screw.cali_integral_limit = cfg->screw.cali_integral_limit;
  inst->screw.cali_stall_speed_dps = cfg->screw.cali_stall_speed_dps;
  inst->screw.cali_stall_ms = cfg->screw.cali_stall_ms;
  inst->screw.cali_move_speed_dps = cfg->screw.cali_move_speed_dps;
  inst->screw.cali_move_dist_deg = cfg->screw.cali_move_dist_deg;
  inst->screw.cali_nomove_timeout_ms = cfg->screw.cali_nomove_timeout_ms;
  inst->screw.cali_verify_backoff_deg = cfg->screw.cali_verify_backoff_deg;
  inst->screw.cali_verify_tol_deg = cfg->screw.cali_verify_tol_deg;
  inst->screw.cali_verify_retry_max = cfg->screw.cali_verify_retry_max;
  inst->screw.cali_backoff_speed_dps = cfg->screw.cali_backoff_speed_dps;
  inst->screw.cali_mid_speed_dps = cfg->screw.cali_mid_speed_dps;
  inst->screw.cali_timeout_ms = cfg->screw.cali_timeout_ms;
  inst->screw.cali_max_travel_deg = cfg->screw.cali_max_travel_deg;
  // 派生量: 射力中位 = (下限+上限)/2(唯一真值只填一处)
  inst->screw.pos_mid_deg = 0.5f * (inst->screw.pos_min_deg + inst->screw.pos_max_deg);

  /* ---- 扳机舵机 ---- */
  inst->servo.pulse_min_us = cfg->servo.pulse_min_us;
  inst->servo.pulse_max_us = cfg->servo.pulse_max_us;
  inst->servo.angle_min_deg = cfg->servo.angle_min_deg;
  inst->servo.angle_max_deg = cfg->servo.angle_max_deg;
  inst->servo.period_s = cfg->servo.period_s;
  inst->servo.catch_deg = cfg->servo.catch_deg;
  inst->servo.release_deg = cfg->servo.release_deg;
  inst->servo.adj_dps = cfg->servo.adj_dps;
  inst->servo.settle_ms = cfg->servo.settle_ms;
  inst->servo.fire_dwell_ms = cfg->servo.fire_dwell_ms;

  /* ---- 调试档点动 ---- */
  inst->debug.belt_max_speed_dps = cfg->jog.belt_max_speed_dps;
  inst->debug.screw_max_speed_dps = cfg->jog.screw_max_speed_dps;
  inst->debug.screw_kp = cfg->jog.screw_kp;
  inst->debug.belt_sync_speed_dps = cfg->jog.belt_sync_speed_dps;
  inst->debug.belt_sync_warn_deg = cfg->jog.belt_sync_warn_deg;
  inst->debug.belt_max_err_deg = cfg->jog.belt_max_err_deg;
  inst->debug.screw_max_err_deg = cfg->jog.screw_max_err_deg;
  inst->debug.screw_hold_speed_dps = cfg->jog.screw_hold_speed_dps;
  inst->debug.log_period_ms = cfg->jog.log_period_ms;

  inst->task_dt_nominal_s = cfg->task_dt_s;
  inst->sync_warn_period_ms = cfg->sync_warn_period_ms;

  /* ================= 电机/PWM/PID 装配(配置只用这一次) ================= */
  // 同步带电机: 电流前馈指针指向实例内的 belt.add_current[] (差模偏置从这里叠加到速度环输出之后)。
  // 机器人层拿不到实例地址 -> 由组件自己注入。
  for (int i = 0; i < 2; i++) {
    Motor_Init_Config_s motor_conf = cfg->belt_cali.motor_config[i];
    motor_conf.controller_param_init_config.current_feedforward_ptr = &inst->belt.add_current[i];
    inst->belt.motor[i] = DJIMotorInit(&motor_conf);
  }

  Motor_Init_Config_s screw_conf = cfg->screw.motor_config;
  inst->screw.motor = DJIMotorInit(&screw_conf);

  // 扳机舵机: 上电即输出卡位角(保持扣住发射平台)
  PWM_Init_Config_s servo_conf = {
      .htim = cfg->servo.htim,
      .channel = cfg->servo.channel,
      .period = inst->servo.period_s,
      .dutyratio = ServoAngleToDuty(inst, inst->servo.catch_deg),
      .callback = NULL,
      .id = inst,
  };
  inst->servo.pwm = PWMRegister(&servo_conf);
  inst->servo.angle_deg = inst->servo.catch_deg;

  // 丝杆零点由上电校准顶限位得到: 校准前 zero_valid=false(速度环抱死, 丝杆不动),
  // 校准完成后自动回到射力中位, 之后 pos_deg 是"相对零位的射力位置"
  inst->screw.zero_offset = 0.0f;
  inst->screw.zero_valid = false;
  inst->screw.pos_deg = inst->screw.pos_mid_deg;

  // 共模位置环(pi 输出 = 速度给定)。Iout 不参与(纯 P), DeadBand = 0
  PID_Init_Config_s belt_common_cfg = {
      .Kp = inst->belt.pos_kp,
      .Ki = 0.0f,
      .Kd = 0.0f,
      .MaxOut = inst->belt.max_speed_dps,
      .IntegralLimit = 0.0f,
      .DeadBand = 0.0f,
      .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
  };
  PIDInit(&inst->belt.common_pid, &belt_common_cfg);

  inst->state = DART_STATE_IDLE;
  inst->last_ms = (uint32_t)DWT_GetTimeline_ms();
  return inst;
}

void ShootDartSetEnable(ShootDartInstance* inst, bool enable, bool auto_cali) {
  uint32_t now = (uint32_t)DWT_GetTimeline_ms();

  if (enable && !inst->enabled) {
    inst->enabled = true;
    inst->pending_cmd = DART_CMD_NONE;  // 清掉失能前潜伏的命令
    for (int i = 0; i < 2; i++) DJIMotorEnable(inst->belt.motor[i]);
    DJIMotorEnable(inst->screw.motor);
    DartBuzzerEnableOk();
    ClearBeltControl(inst);
    PIDClear(&inst->screw.motor->motor_controller.speed_PID);
    PIDClear(&inst->screw.motor->motor_controller.angle_PID);
    // 失能时被中止的序列统一回 IDLE 兜底
    if (inst->state == DART_STATE_CALIBRATING || inst->state == DART_STATE_CHARGING ||
        inst->state == DART_STATE_FIRING) {
      if (inst->state == DART_STATE_CHARGING && inst->is_calibrated) inst->recovery_retract = true;
      inst->state = DART_STATE_IDLE;
    }
    // 上电后必须先完成一次零位校准(调试档传 auto_cali=false: 先点动验方向)
    if (auto_cali && !inst->is_calibrated && inst->state == DART_STATE_IDLE && !inst->recovery_retract) {
      StartCalibration(inst, now);
    }
  } else if (!enable && inst->enabled) {
    switch (inst->state) {
      case DART_STATE_CALIBRATING:
        inst->state = DART_STATE_IDLE;
        inst->is_calibrated = false;
        inst->belt.zero_valid = false;
        inst->screw.zero_valid = false;  // 校准中途失能: 丝杆零点同样作废, 重新使能须重新校准
        break;
      case DART_STATE_CHARGING:
        inst->state = DART_STATE_IDLE;
        inst->charge.step = CHARGE_STEP_PREP_SCREW;
        if (inst->is_calibrated) inst->recovery_retract = true;
        break;
      case DART_STATE_FIRING:
        inst->state = DART_STATE_IDLE;
        inst->fire.step = FIRE_STEP_RELEASE;
        break;
      default:
        break;
    }
    inst->enabled = false;
    inst->pending_cmd = DART_CMD_NONE;  // 命令不允许潜伏到下次使能后才执行
    for (int i = 0; i < 2; i++) DJIMotorStop(inst->belt.motor[i]);
    DJIMotorStop(inst->screw.motor);
    DartBuzzerDisable();
  }
}

void ShootDartSetCommand(ShootDartInstance* inst, Dart_Cmd_e cmd) { inst->pending_cmd = cmd; }

void ShootDartAdjustScrewPos(ShootDartInstance* inst, float delta_deg) {
  // 仅 IDLE 生效: READY 时平台被扳机锁住、拉簧带载, 动丝杆=带载推棘爪, 有误释放/卡滞风险
  if (inst->state != DART_STATE_IDLE) return;
  // 零点无效(未校准/校准被中止)时射力位置没有意义, 拒绝调节
  uint32_t now = (uint32_t)DWT_GetTimeline_ms();
  if (!inst->screw.zero_valid) {
    if (now - inst->screw.warn_ms > 1000u) {
      inst->screw.warn_ms = now;
      LOGWARNING("[dart] screw force adjust ignored: screw zero not calibrated");
    }
    return;
  }
  inst->screw.pos_deg += delta_deg;
  VAL_LIMIT(inst->screw.pos_deg, inst->screw.pos_min_deg, inst->screw.pos_max_deg);
}

void ShootDartAdjustServoAngle(ShootDartInstance* inst, float delta_deg) {
  // 仅 IDLE 生效: 序列中舵机由状态机接管, 防止摇杆误改卡位/释放角
  if (inst->state != DART_STATE_IDLE) return;
  SetServoAngle(inst, inst->servo.angle_deg + delta_deg);
}

void ShootDartSetDebug(ShootDartInstance* inst, bool enable, float belt_speed_dps, float screw_speed_dps) {
  inst->debug.enabled = enable;
  inst->debug.belt_speed_dps = belt_speed_dps;
  inst->debug.screw_speed_dps = screw_speed_dps;
}

void ShootDartTask(ShootDartInstance* inst) {
  if (!inst->enabled) return;

  uint32_t now = (uint32_t)DWT_GetTimeline_ms();
  float dt_s = (float)(now - inst->last_ms) * 0.001f;
  if (dt_s <= 0.0f || dt_s > 0.05f) dt_s = inst->task_dt_nominal_s;
  inst->last_ms = now;
  inst->task_dt_s = dt_s;  // 实测周期(所有滤波器用它)
  // 两侧相对零点的位置(0=释放方向硬限位, 正=储能方向); 未校准时为 0
  for (int i = 0; i < 2; i++) {
    inst->belt.pos_rel[i] = inst->belt.zero_valid ? inst->belt.motor[i]->measure.total_angle - inst->belt.zero_offset[i]
                                                  : 0.0f;
  }

  // 校准完成前严格限制同步带/丝杆力矩(所有模式生效), 防止卡死损坏
  float belt_max = inst->is_calibrated ? inst->belt.max_out : inst->belt.cali_max_out;
  float belt_ilim = inst->is_calibrated ? inst->belt.integral_limit : inst->belt.cali_integral_limit;
  for (int i = 0; i < 2; i++) {
    inst->belt.motor[i]->motor_controller.speed_PID.MaxOut = belt_max;
    inst->belt.motor[i]->motor_controller.speed_PID.IntegralLimit = belt_ilim;
  }
  inst->screw.motor->motor_controller.speed_PID.MaxOut =
      inst->is_calibrated ? inst->screw.max_out : inst->screw.cali_max_out;
  inst->screw.motor->motor_controller.speed_PID.IntegralLimit =
      inst->is_calibrated ? inst->screw.integral_limit : inst->screw.cali_integral_limit;
  // 丝杆位置环输出限幅 = 最大速度; 丝杆校准的回退/回中位两步用各自更低的限速(每周期覆盖, 无需手动恢复)
  float screw_v_max = inst->screw.max_speed_dps;
  if (inst->state == DART_STATE_CALIBRATING) {
    if (inst->cali.step == CALI_STEP_SCREW_VERIFY_BACKOFF) {
      screw_v_max = inst->screw.cali_backoff_speed_dps;
    } else if (inst->cali.step == CALI_STEP_SCREW_TO_MID) {
      screw_v_max = inst->screw.cali_mid_speed_dps;
    }
  }
  inst->screw.motor->motor_controller.angle_PID.MaxOut = screw_v_max;

  HandleCommand(inst, now);

  if (inst->state == DART_STATE_FAULT) {
    // 故障保持(不断力矩): 双带保持故障位置, 丝杆保持; yaw 由 RobotTask 断力矩
    SetBeltPosition(inst, inst->belt.hold_pos, inst->belt.home_speed_dps, BELT_MOVE_NORMAL);
    ApplyScrewPosition(inst);
    return;
  }

  // 调试档 = 纯手动: 拨到调试档时正在进行的自动校准/储能立即中止, 机构交还手动点动
  if (inst->debug.enabled && (inst->state == DART_STATE_CALIBRATING || inst->state == DART_STATE_CHARGING)) {
    if (inst->state == DART_STATE_CALIBRATING) {
      inst->is_calibrated = false;
      inst->belt.zero_valid = false;
      inst->screw.zero_valid = false;  // 校准被调试档中止: 丝杆零点同样作废
      DartBuzzerCaliBgmStop();
      LOGWARNING("[dart] auto calibration aborted: debug mode (manual move only, commands rejected)");
    } else {
      if (inst->is_calibrated && inst->charge.step != CHARGE_STEP_PREP_SCREW) inst->recovery_retract = true;
      inst->charge.step = CHARGE_STEP_PREP_SCREW;
      LOGWARNING("[dart] charge sequence aborted: debug mode");
    }
    inst->state = DART_STATE_IDLE;
    inst->debug.belt_synced = false;
    inst->debug.screw_synced = false;
  }

  // 失能中止储能后的复位: 优先于点动和 IDLE 保持(调试档会跳过 HandleIdle, 否则标志永不清)
  if (inst->state == DART_STATE_IDLE && inst->recovery_retract) {
    SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
    if (BeltPositionReached(inst, inst->belt.home_deg, inst->belt.pos_tol_deg)) {
      inst->recovery_retract = false;
      LOGINFO("[dart] recovery retract done (block back at release position)");
    }
  } else if (inst->debug.enabled && (inst->state == DART_STATE_IDLE || inst->state == DART_STATE_READY)) {
    ApplyDebugMove(inst, dt_s, now);  // IDLE 全部可动; READY 只动同步带
  } else {
    inst->debug.belt_synced = false;  // 点动结束/状态机接管: 下次点动重新同步虚拟目标
    inst->debug.screw_synced = false;
    switch (inst->state) {
      case DART_STATE_IDLE:
      case DART_STATE_READY:
        SetBeltPosition(inst, inst->belt.home_deg, inst->belt.home_speed_dps, BELT_MOVE_HOME);
        break;
      case DART_STATE_CALIBRATING:
        HandleCalibrating(inst, now);
        break;
      case DART_STATE_CHARGING:
        HandleCharging(inst, now);
        break;
      case DART_STATE_FIRING:
        HandleFiring(inst, now);
        break;
      default:
        break;
    }
    if (inst->state != DART_STATE_FIRING) SetServoAngle(inst, inst->servo.catch_deg);  // 非发射时舵机保持卡位
    if (inst->state != DART_STATE_CALIBRATING) ApplyScrewPosition(inst);  // 校准中由状态机控制丝杆
  }

  MonitorBeltSync(inst, now);
}
