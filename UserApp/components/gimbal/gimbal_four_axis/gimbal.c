//
// Created by Dell on 2026/9/24.
//

#include "gimbal.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#include "general_def.h"
#include "ins_task.h"
#include "user_lib.h"
#include <math.h>
#include <stdlib.h>

static GimbalInstance *gimbal; //云台实例
static Gimbal_Ctrl_Cmd_s *gimbal_ctrl_cmd; // 声明但不初始化
static uint8_t gimbal_enabled;  //使能标志位，上电保持原有姿态有关
static float last_yaw_target_deg; // 失能前最后一个有效 Yaw 世界目标
static uint8_t last_yaw_target_valid;


/* ---- 大 Yaw 目标保护 ----
 * 前馈与跟随都是直接累加 big_yaw 目标，一旦电机被线束/机械挡住，目标会与实测越拉越开，
 * 位置环就会持续以最大力矩顶死（曾经烧过电机）。这里做两层保护：
 *   1) 领先量钳位：目标最多领先/落后实测 kBigYawTargetGapMaxDeg；
 *   2) 堵转判据：背离超过 kBigYawStallGapDeg 且持续 kBigYawStallTimeoutMs 即停机锁存，
 *      必须把云台重新失能再使能才会恢复。 */
// 调试开关：0 = 关闭整套大 Yaw 保护（目标不再钳位、不再判堵转）；1 = 启用。
// 关闭后目标会重新变成无界累加，被挡住就是满力矩堵转，测试请限时并守着电源。
#define BIG_YAW_GUARD_ENABLE 0
static const float kBigYawTargetGapMaxDeg = 90.0f;
static const float kBigYawStallGapDeg = 25.0f;
static const float kBigYawStallTimeoutMs = 300.0f;
static const float kBigYawJointFeedforwardMaxRadS = 6.0f;
static uint8_t big_yaw_guard_fault;              // 1 = 已判堵转并停机
static float big_yaw_stall_since_ms = -1.0f;     // <0 表示未开始计时
static uint8_t big_yaw_virtual_armed;

static const uint32_t kBigPitchTransitionDurationMs = 800U;  // 两个方向共用的姿态切换时间
static const uint32_t kBigPitchFoldTransitionDurationMs = BIG_PITCH_FOLD_TRANSITION_MS; // 折叠专用，放慢
static const uint32_t kBigPitchFoldUpTransitionDurationMs = BIG_PITCH_FOLD_UP_TRANSITION_MS;

static const float kBigPitchRecoveryInsetRad = 0.02f;  // 回位目标进入软限位，给位置环死区留余量
typedef enum {
    BIG_PITCH_IDLE = 0,
    BIG_PITCH_WAITING_FOR_SWITCH,
    BIG_PITCH_TRACKING,
    BIG_PITCH_RETURNING,
} BigPitchTransitionState;

static struct {
    float start_rad;
    float target_rad;
    uint32_t start_ms;
    Gimbal_Big_Pitch_Pose_e initial_pose;
    BigPitchTransitionState state;
} big_pitch_transition;

// 1 = 本次 IDLE 由失能（GIMBAL_POWER_OFF 的 StopGimbal）产生。
// 重新使能时直接跟随拨杆姿态（中=竖直、上=水平）；故障/掉线产生的 IDLE 仍保持
// “先不动、换档再动”的原行为。
static uint8_t big_pitch_track_on_enable;

// 重新使能时若小 Pitch 已经在正常 IMU 限位窗外，先允许它沿实测位置回到 0°；
// 进入正常窗口后立即恢复严格的配置限位，避免长期绕过机械保护。
static const float kSmallPitchRecoveryMarginDeg = 5.0f;
static const uint32_t kSmallPitchRecoveryTimeoutMs = 2000U;
static uint8_t small_pitch_startup_recovery_active;
static float small_pitch_startup_recovery_min_deg;
static float small_pitch_startup_recovery_max_deg;
static uint32_t small_pitch_startup_recovery_start_ms;

static float PitchTorqueToPID(const DMMotorInstance *motor, float direction, float torque_nm)
{
    float output = direction * torque_nm;
    return motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -output : output;
}

static void ClearPitchFeedforward(void)
{
    gimbal->gravity_feedforward.big_pitch_feedforward = 0.0f;
    gimbal->gravity_feedforward.small_pitch_feedforward = 0.0f;
    gimbal->pitch_feedforward.big_burst_nm = 0.0f;
    gimbal->pitch_feedforward.small_burst_nm = 0.0f;
    gimbal->pitch_feedforward.big_total_nm = 0.0f;
    gimbal->pitch_feedforward.small_total_nm = 0.0f;
}

#if GRAVITY_FF_MODEL
/*
 * sin/cos 线性模型：
 *   big   = C_b + A_b*cos(pe_b) + B_b*sin(pe_b) + A_e*cos(pe_e) + B_e*sin(pe_e)
 *   small = C_s + A_s*cos(pe_e) + B_s*sin(pe_e) + K_s*small_enc
 * 零位和方向已经吸收到系数里，pe_e 只用方向合成两轴编码器角。
 * K_s*small_enc 是相对关节角一次项，吸收线束力矩随大小轴夹角的变化。
 * 与旧模型在等价系数下输出逐点相同，便于先用编译开关做回归。
 */
static int UpdateGimbalGravity(void)
{
    DMMotorInstance *big_motor = gimbal->big_pitch_motor;
    DMMotorInstance *small_motor = gimbal->small_pitch_motor;
    GravityFeedforwardInstance *instance = &gimbal->gravity_feedforward;
    const GravityFeedforward_Init_Config_s *config = &instance->config;

    const float big_enc = big_motor->measure.total_angle;
    const float small_enc = small_motor->measure.total_angle;
    // 末端绝对角 = 大轴关节角 + 小轴相对角；方向只决定合成符号，零位由系数吸收。
    const float end_enc = config->big_pitch_direction * big_enc +
                          config->small_pitch_direction * small_enc;

    const float cos_big = cosf(big_enc);
    const float sin_big = sinf(big_enc);
    const float cos_end = cosf(end_enc);
    const float sin_end = sinf(end_enc);

    const float big_feedforward =
        config->big_const_nm +
        config->big_cos_big_nm * cos_big + config->big_sin_big_nm * sin_big +
        config->big_cos_end_nm * cos_end + config->big_sin_end_nm * sin_end;
    const float small_feedforward =
        config->small_const_nm +
        config->small_cos_end_nm * cos_end + config->small_sin_end_nm * sin_end +
        config->small_rel_nm_per_rad * small_enc;

    // 上述力矩按电机编码器方向计算，先转换到 PID 输出坐标。
    // DMMotorTask 发帧前会按 motor_reverse_flag 再次反向。
    float big_pid = big_feedforward;
    float small_pid = small_feedforward;
    if (big_motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        big_pid = -big_pid;
    if (small_motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        small_pid = -small_pid;

    // 统一安全检查，失败时清零两轴补偿。
    if (!DaemonIsOnline(big_motor->daemon) ||
        !DaemonIsOnline(small_motor->daemon) ||
        !(big_motor->dt > 0.0f) ||
        !(small_motor->dt > 0.0f) ||
        !isfinite(big_pid) ||
        !isfinite(small_pid)) {
        instance->big_pitch_feedforward = 0.0f;
        instance->small_pitch_feedforward = 0.0f;
        return 0;
    }

    instance->big_pitch_feedforward = big_pid;
    instance->small_pitch_feedforward = small_pid;
    return 1;
}
#else
/* 旧 scale/zero/direction 模型，保留用于 A/B 回归；GRAVITY_FF_MODEL=0 时启用。 */
static int UpdateGimbalGravityLegacy(void)
{
    DMMotorInstance *big_motor = gimbal->big_pitch_motor;
    DMMotorInstance *small_motor = gimbal->small_pitch_motor;
    GravityFeedforwardInstance *instance = &gimbal->gravity_feedforward;
    const GravityFeedforward_Init_Config_s *config = &instance->config;

    float big_angle = config->big_pitch_direction *
        (big_motor->measure.total_angle - config->big_pitch_zero_rad);

    float small_relative_angle = config->small_pitch_direction *
        (small_motor->measure.total_angle - config->small_pitch_zero_rad);

    float end_angle = big_angle + small_relative_angle;
    float end_gravity_nm =
        config->small_pitch_scale_nm * cosf(end_angle);

    float big_feedforward = config->big_pitch_direction *
        (config->big_pitch_scale_nm * cosf(big_angle) + end_gravity_nm);

    float small_feedforward =
        config->small_pitch_direction * end_gravity_nm;

    // 上述力矩按电机编码器方向计算，先转换到 PID 输出坐标。
    // DMMotorTask 发帧前会按 motor_reverse_flag 再次反向。
    if (big_motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        big_feedforward = -big_feedforward;
    if (small_motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        small_feedforward = -small_feedforward;

    // 统一安全检查，失败时清零两轴补偿。
    if (!DaemonIsOnline(big_motor->daemon) ||
        !DaemonIsOnline(small_motor->daemon) ||
        !(big_motor->dt > 0.0f) ||
        !(small_motor->dt > 0.0f) ||
        !isfinite(big_feedforward) ||
        !isfinite(small_feedforward)) {
        instance->big_pitch_feedforward = 0.0f;
        instance->small_pitch_feedforward = 0.0f;
        return 0;
    }

    instance->big_pitch_feedforward = big_feedforward;
    instance->small_pitch_feedforward = small_feedforward;
    return 1;
}
#define UpdateGimbalGravity UpdateGimbalGravityLegacy
#endif


#if GRAVITY_CALIB_ENABLE
/* 前向声明：标定状态机在本文件前部，反馈函数在文件后部实现。 */
static void UpdateSmallPitchFeedbackSource(uint8_t burst_mode);
static void UpdateSmallPitchFeedback(void);

static const float kGravityCalibPosTolRad = 0.01f;     // 大轴到位容差，约 0.57°
static const float kGravityCalibSmallTolDeg = 0.55f;   // 小轴到位容差，deg
static const float kGravityCalibVelTolRadS = 0.05f;    // 两轴静止判据，rad/s

/*
 * 标定期间两轴重力前馈被清零，保持力矩全部由 PID 承担。
 * 正常小 Pitch 速度环 IntegralLimit 只有 1.0N*m，扫频时前馈清零，余量不够，积分饱和后
 * 只能靠角度 P 留下 0.5~1° 的稳态误差，扫频会卡在到位判据上。
 * 标定期间临时放开积分限幅，让积分把重力矩顶住；退出时恢复限幅并清 PID 状态，
 * 避免恢复前馈后出现“前馈 + 标定积分”双倍力矩。
 */
static const float kGravityCalibBigSpeedIntegralLimitNm = 3.0f;
static const float kGravityCalibSmallSpeedIntegralLimitNm = 3.0f;
static float calib_saved_big_speed_integral_limit;
static float calib_saved_small_speed_integral_limit;
static uint8_t calib_speed_integral_limit_overridden;

static void GravityCalibSetPidAuthority(uint8_t enable)
{
    Motor_Controller_s *big = &gimbal->big_pitch_motor->motor_controller;
    Motor_Controller_s *small = &gimbal->small_pitch_motor->motor_controller;
    if (enable) {
        if (calib_speed_integral_limit_overridden)
            return;
        calib_saved_big_speed_integral_limit = big->speed_PID.IntegralLimit;
        calib_saved_small_speed_integral_limit = small->speed_PID.IntegralLimit;
        big->speed_PID.IntegralLimit = kGravityCalibBigSpeedIntegralLimitNm;
        small->speed_PID.IntegralLimit = kGravityCalibSmallSpeedIntegralLimitNm;
        calib_speed_integral_limit_overridden = 1U;
        return;
    }
    if (!calib_speed_integral_limit_overridden)
        return;
    big->speed_PID.IntegralLimit = calib_saved_big_speed_integral_limit;
    small->speed_PID.IntegralLimit = calib_saved_small_speed_integral_limit;
    // 恢复前馈后再保留标定期间的积分会出现前馈 + 积分双倍力矩，必须清状态。
    PIDClear(&big->angle_PID);
    PIDClear(&big->speed_PID);
    PIDClear(&small->angle_PID);
    PIDClear(&small->speed_PID);
    calib_speed_integral_limit_overridden = 0U;
}

static float MoveToward(float current, float target, float max_step)
{
    const float diff = target - current;
    if (diff > max_step)
        return current + max_step;
    if (diff < -max_step)
        return current - max_step;
    return target;
}

static void GravityCalibStop(void)
{
    GravityCalibInstance *calib = &gimbal->gravity_calib;
    GravityCalibSetPidAuthority(0);
    calib->active = 0;
    calib->state = GRAVITY_CALIB_IDLE;
    calib->pose_index = 0;
    calib->settle_since_ms = 0;
    // 退出标定后让 UpdateBigPitch() 从实测位置重新跟随档位，避免沿用标定前的旧轨迹。
    big_pitch_transition.state = BIG_PITCH_IDLE;
    big_pitch_track_on_enable = 1U;
}

/* 标定期间仍按编码器窗口做最后一道保护：任一轴超出软限位 + margin 就停机。 */
static int GravityCalibAxesOk(void)
{
    DMMotorInstance *big = gimbal->big_pitch_motor;
    DMMotorInstance *small = gimbal->small_pitch_motor;
    if (!DaemonIsOnline(big->daemon) || !DaemonIsOnline(small->daemon))
        return 0;
    if (!(big->dt > 0.0f) || !(small->dt > 0.0f))
        return 0;

    const float big_rad = big->measure.total_angle;
    const float small_rad = small->measure.total_angle;
    if (big_rad < gimbal->big_pitch_limit.min_rad - gimbal->big_pitch_limit.margin_rad ||
        big_rad > gimbal->big_pitch_limit.max_rad + gimbal->big_pitch_limit.margin_rad ||
        small_rad < gimbal->small_pitch_limit.min_rad - gimbal->small_pitch_limit.margin_rad ||
        small_rad > gimbal->small_pitch_limit.max_rad + gimbal->small_pitch_limit.margin_rad)
        return 0;
    return 1;
}

/*
 * 重力扫频标定状态机：MOVING -> SETTLING -> 下一点 -> DONE。
 * 只负责按 gravity_calib_config 慢速走点；采样由现有 VOFA 通道完成
 * （大/小 Pitch 目标、编码器角、IMU Pitch、final_output 都有），
 * 拟合在离线脚本里做，结果写回 gravity_config 的 sin/cos 系数。
 * 进入标定前必须确认：车在台架上、发射机构已断电、两个 Pitch 轴行程内无障碍。
 */
static void GravityCalibTask(void)
{
    GravityCalibInstance *calib = &gimbal->gravity_calib;
    const GravityCalib_Init_Config_s *config = &gimbal->gravity_calib_config;

    // 标定期间禁止任何前馈，记录到的 final_output 才是纯 PID 保持力矩。
    ClearPitchFeedforward();
    gimbal_ctrl_cmd->pitch_vel_ff = 0.0f;  // 小 Pitch 速度环前馈指针直接指向它
    gimbal->big_yaw_chassis_spin_ff.speed_rad_s = 0.0f;
    gimbal->big_yaw_feedforward.speed_rad_s = 0.0f;
    gimbal->big_yaw_feedforward.total_torque_nm = 0.0f;
    DMMotorStop(gimbal->big_yaw_motor);
    DMMotorStop(gimbal->small_yaw_motor);

    if (!gimbal_ctrl_cmd->gravity_calib_enable) {
        GravityCalibStop();
        return;
    }
    if (config->pose_count == 0U || config->pose_count > GRAVITY_CALIB_MAX_POSE) {
        GravityCalibStop();
        return;
    }
    if (!GravityCalibAxesOk()) {
        GravityCalibStop();
        DMMotorStop(gimbal->big_pitch_motor);
        DMMotorStop(gimbal->small_pitch_motor);
        return;
    }

    // 小 Pitch 统一回 IMU 语义反馈，避免连发编码器映射残留。
    UpdateSmallPitchFeedbackSource(0);
    UpdateSmallPitchFeedback();

    if (!calib->active) {
        GravityCalibSetPidAuthority(1);
        calib->active = 1;
        calib->pose_index = 0;
        calib->state = GRAVITY_CALIB_MOVING;
        calib->settle_since_ms = 0;
        // 从实测位置起步，第一拍不跳变。
        calib->big_target_rad = gimbal->big_pitch_motor->measure.total_angle;
        calib->small_target_deg = wrap180(gimbal->gimbal_IMU_data->PitchTotalAngle);
    }

    static uint32_t last_cnt;
    float dt_s = DWT_GetDeltaT(&last_cnt);
    if (!(dt_s > 0.0f && dt_s < 0.05f))
        dt_s = 0.001f;
    // rate_deg_s 配错时保持原位，便于从 VOFA 看不出运动时排查配置。
    const float step_deg = config->rate_deg_s > 0.0f ? config->rate_deg_s * dt_s : 0.0f;

    const GravityCalibPose_s *pose = &config->poses[calib->pose_index];
    calib->big_target_rad =
        MoveToward(calib->big_target_rad, pose->big_rad, step_deg * DEGREE_2_RAD);
    calib->small_target_deg =
        MoveToward(calib->small_target_deg, pose->small_deg, step_deg);

    DMMotorSetPIDRef(gimbal->big_pitch_motor, calib->big_target_rad);
    DMMotorSetPIDRef(gimbal->small_pitch_motor, calib->small_target_deg);
    DMMotorEnable(gimbal->big_pitch_motor);
    DMMotorEnable(gimbal->small_pitch_motor);

    // 到位误差必须相对最终点位算，不能相对仍在斜坡前进的目标算。
    // 否则目标以 2 deg/s 移动时跟踪误差很小，会被误判“已到位”，
    // settle_ms 采到的其实是运动中的样本。
    const float big_err = fabsf(gimbal->big_pitch_motor->measure.total_angle - pose->big_rad);
    const float small_err =
        fabsf(wrap180(gimbal->gimbal_IMU_data->PitchTotalAngle - pose->small_deg));
    const float big_vel = fabsf(gimbal->big_pitch_motor->measure.velocity);
    const float small_vel = fabsf(gimbal->small_pitch_motor->measure.velocity);
    const uint8_t reached = (big_err < kGravityCalibPosTolRad) &&
                            (small_err < kGravityCalibSmallTolDeg) &&
                            (big_vel < kGravityCalibVelTolRadS) &&
                            (small_vel < kGravityCalibVelTolRadS);
    const uint32_t now_ms = HAL_GetTick();

    switch (calib->state) {
        case GRAVITY_CALIB_MOVING:
            if (reached) {
                calib->state = GRAVITY_CALIB_SETTLING;
                calib->settle_since_ms = now_ms;
            }
            break;
        case GRAVITY_CALIB_SETTLING:
            if (!reached) {
                calib->state = GRAVITY_CALIB_MOVING;
                calib->settle_since_ms = 0;
            } else if ((uint32_t)(now_ms - calib->settle_since_ms) >= (uint32_t)config->settle_ms) {
                if ((uint32_t)calib->pose_index + 1U < (uint32_t)config->pose_count) {
                    calib->pose_index++;
                    calib->state = GRAVITY_CALIB_MOVING;
                    calib->settle_since_ms = 0;
                } else {
                    calib->state = GRAVITY_CALIB_DONE;
                }
            }
            break;
        case GRAVITY_CALIB_DONE:
        default:
            break;
    }
}
#endif

// 竖直稳定态与连发态共用纯力矩逻辑：大 Pitch 在竖直档且不在折叠/让位切换中。
static uint8_t BigPitchTorqueRequested(void)
{
    return gimbal_ctrl_cmd->big_pitch_pose == GIMBAL_BIG_PITCH_VERTICAL &&
           !gimbal_ctrl_cmd->pitch_hold_active;
}

// 竖直/连发位置死区只决定控制模式，不决定是否保留抬升力矩：实测在靠位死区内时
// 纯力矩顶限位；被后坐/外力顶出死区时切回软 PID 纠偏。进入竖直/连发也按同一判据，
// 避免上电时轴还在死区外就先用满力矩顶出去。抬升力矩前馈在两种模式下都保留。
static void UpdateBigPitchTorqueLatch(void)
{
    if (!BigPitchTorqueRequested()) {
        gimbal->big_pitch_deadzone_fallback = 0U;
        return;
    }
    const DMMotorInstance *motor = gimbal->big_pitch_motor;
    const float measured_rad = motor->measure.total_angle;
    if (!(motor->dt > 0.0f) || !isfinite(measured_rad)) {
        gimbal->big_pitch_deadzone_fallback = 1U;
        return;
    }
    const uint8_t inside =
        fabsf(measured_rad - BIG_PITCH_STOP_ANGLE) <= BIG_PITCH_STOP_DEADZONE_RAD;
    gimbal->big_pitch_deadzone_fallback = inside ? 0U : 1U;
}

static void UpdatePitchFeedforward(void)
{
    if (!UpdateGimbalGravity()) {
        ClearPitchFeedforward();
        return;
    }
    const GravityFeedforward_Init_Config_s *config = &gimbal->gravity_feedforward.config;
    // 大 Pitch 的顶靠位力矩在竖直态和连发态都常驻（两者共用同一套逻辑）；
    // 死区回退到软 PID 时它作为前馈继续叠加，只有折叠/让位切换过程清零。
    // 方向必须从竖直软 PID 目标 UP_ANGLE 指向机械靠位 BIG_PITCH_STOP_ANGLE：
    // big_total_nm 在 final_output/PID 坐标里，+ 方向与实测角增大方向一致，
    // 不能再套用重力模型的 big_pitch_direction；按两个标定角的相对大小决定顶靠位方向。
    const float press_direction = (BIG_PITCH_STOP_ANGLE >= UP_ANGLE) ? 1.0f : -1.0f;
    gimbal->pitch_feedforward.big_burst_nm = BigPitchTorqueRequested() ?
        press_direction * gimbal->pitch_feedforward.burst_config.big_pitch_nm : 0.0f;
    gimbal->pitch_feedforward.small_burst_nm = gimbal_ctrl_cmd->burst_feedforward_enabled ?
        PitchTorqueToPID(gimbal->small_pitch_motor, config->small_pitch_direction,
                         gimbal->pitch_feedforward.burst_config.small_pitch_nm) : 0.0f;
    gimbal->pitch_feedforward.big_total_nm = gimbal->gravity_feedforward.big_pitch_feedforward +
        gimbal->pitch_feedforward.big_burst_nm;
    // 小 Pitch 力矩前馈 = 重力 + 连发补偿 + 视觉加速度前馈（N*m，非视觉模式为 0）。
    gimbal->pitch_feedforward.small_total_nm = gimbal->gravity_feedforward.small_pitch_feedforward +
        gimbal->pitch_feedforward.small_burst_nm + gimbal_ctrl_cmd->pitch_acc_ff;
}
static void ResetController(Motor_Controller_s *controller)
{
    PIDClear(&controller->angle_PID);
    PIDClear(&controller->speed_PID);
    PIDClear(&controller->current_PID);
    controller->pid_ref = 0.0f;
    controller->final_output = 0.0f;
}

static float ClampFloat(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}



/* ---------------- 越限回位：只夹取 + 堵转超时 ----------------
 * 越界后不再立即停机锁存：目标从实测位置按限速向窗口内移动，电机保持使能，
 * 位置环自然把轴带回边界（上电时超出限位也能自动回位，不用手掰）。
 * 只有"越界后长时间没有向窗口内靠近"才判堵转、停机，保留机械保护。
 * 每个轴一份运行时状态，互不干扰。
 *
 * 堵转停机不是永久锁死：冷却 kAxisStallRetryMs 后自动重新起一次回位曲线，
 * 同时失能/重新使能会清掉全部锁存（见 ResetAxisLimitLatch()）。原实现只锁存
 * 不清除，且恢复条件是实测回到软窗口内，一旦锁存就必须手动把轴掰回窗口才有
 * 力矩——这正是"使能时越界不能自动回位"的原因。 */
static const uint32_t kAxisStallTimeoutMs = 800U;      // 越界后无进展多久判堵转
static const float kAxisStallProgressRad = 0.01f;      // 认为"有进展"的最小靠近量（约 0.57°）
static const float kAxisOnLimitToleranceRad = 0.05f;   // 距窗口小于此值视为已贴边（约 2.9°），不判堵转
static const float kAxisReturnSlewRadPerSec = 2.0f;    // 回位时目标的最大移动速度
static const uint32_t kAxisStallRetryMs = 1500U;       // 堵转停机后多久自动重试一次回位

typedef struct {
    uint32_t stall_since_ms;      // 0 = 当前未越界
    uint32_t retry_at_ms;         // 0 = 无待重试；>0 = 冷却结束时刻
    float stall_best_out_rad;     // 越界期间离窗口的最近距离
    float return_target_rad;      // 回位期间的目标（指令域）
    uint8_t returning;            // 1 = 正在回位
} AxisLimitRuntime_s;

static AxisLimitRuntime_s small_yaw_runtime;
static AxisLimitRuntime_s small_pitch_runtime;
static AxisLimitRuntime_s small_pitch_imu_runtime;
static AxisLimitRuntime_s big_pitch_runtime;

static void ResetAxisLimitRuntime(AxisLimitRuntime_s *rt)
{
    rt->stall_since_ms = 0U;
    rt->retry_at_ms = 0U;
    rt->stall_best_out_rad = 0.0f;
    rt->return_target_rad = 0.0f;
    rt->returning = 0U;
}

/* 失能/重新使能时清掉全部限位锁存与计时。
 * 上层重新使能就应该重新尝试一次越界回位，而不是因为上一次的堵转锁存就一直零力矩。 */
static void ResetAxisLimitLatch(void)
{
    gimbal->small_yaw_hard_fault = AXIS_LIMIT_OK;
    gimbal->small_pitch_enc_hard_fault = AXIS_LIMIT_OK;
    gimbal->small_pitch_imu_hard_fault = AXIS_LIMIT_OK;
    gimbal->small_pitch_hard_fault = AXIS_LIMIT_OK;
    gimbal->big_pitch_hard_fault = AXIS_LIMIT_OK;
    ResetAxisLimitRuntime(&small_yaw_runtime);
    ResetAxisLimitRuntime(&small_pitch_runtime);
    ResetAxisLimitRuntime(&small_pitch_imu_runtime);
    ResetAxisLimitRuntime(&big_pitch_runtime);
}

/* 大 Pitch 正在按 800 ms 曲线动作时，枪口 IMU 俯仰主要由大 Pitch 带动，
 * 小 Pitch 无法独立把 IMU 角拉回窗口。这段时间不累计小 Pitch 的堵转时间，
 * 避免大 Pitch 还没到位、小 Pitch 就先被判堵转锁存。 */
static uint8_t BigPitchIsMoving(void)
{
    if (big_pitch_transition.state == BIG_PITCH_IDLE)
        return 0U;
    const uint32_t duration_ms = gimbal_ctrl_cmd->pitch_hold_active
                                     ? kBigPitchFoldTransitionDurationMs
                                     : kBigPitchTransitionDurationMs;
    return (uint32_t)(HAL_GetTick() - big_pitch_transition.start_ms) <= duration_ms;
}

static void __attribute__((optimize("no-finite-math-only"))) UpdateBigYawVirtualImu(void)
{
    BigYawVirtualImuInstance *imu = &gimbal->big_yaw_virtual_imu;
    const INS_t *head = gimbal->gimbal_IMU_data;
    const DMMotorInstance *small = gimbal->small_yaw_motor;
    const DMMotorInstance *big = gimbal->big_yaw_motor;

    taskENTER_CRITICAL();
    const uint32_t now = DWT->CYCCNT;
    const uint32_t imu_cycles = head->yaw_sample_cycles;
    const uint32_t small_cycles = small->feed_cnt;
    const uint32_t big_cycles = big->feed_cnt;
    const float head_yaw_deg = head->YawTotalAngle;
    const float head_rate_rad_s = head->Gyro[2];
    const float small_joint_rad = small->measure.total_angle;
    const float small_rate_rad_s = small->measure.velocity;
    const float big_joint_rad = big->measure.total_angle;
    taskEXIT_CRITICAL();

    const uint32_t max_age_cycles = SystemCoreClock / 100U;  // 10 ms
    imu->valid = imu_cycles != 0U && small_cycles != 0U && big_cycles != 0U &&
        (uint32_t)(now - imu_cycles) < max_age_cycles && (uint32_t)(now - small_cycles) < max_age_cycles &&
        (uint32_t)(now - big_cycles) < max_age_cycles && DaemonIsOnline(small->daemon) && DaemonIsOnline(big->daemon) &&
        isfinite(head_yaw_deg) && isfinite(head_rate_rad_s) && isfinite(small_joint_rad) &&
        isfinite(small_rate_rad_s) && isfinite(big_joint_rad);
    if (imu->valid) {
        const float direction = gimbal->small_yaw_limit.direction;
        const float small_delta_deg = direction * (small_joint_rad - imu->config.small_yaw_center_rad) * RAD_2_DEGREE;
        imu->YawTotalAngle = head_yaw_deg - small_delta_deg;
        imu->GyroZ = head_rate_rad_s - direction * small_rate_rad_s;
        imu->angle_feedback_deg = imu->config.motor_yaw_direction * imu->YawTotalAngle;
        imu->joint_rad = big_joint_rad;
    }
}

// 通用编码器限位，每个轴调用一次。
// limit:        该轴的限位参数（方向、软限位、硬故障余量）
// joint_rad:    本拍采样的编码器角度，单位 rad
// feedback_rad: 指令域当前角度，单位 rad；编码器闭环轴直接传 total_angle
// fault:        该轴硬限位锁存标志
// target_rad:   指令域目标，单位 rad；返回时夹到允许窗口
static AxisLimit_State_e ApplyAxisLimit(DMMotorInstance *motor, const AxisLimit_Config_s *limit,
                                        AxisLimitRuntime_s *rt, float joint_rad, float feedback_rad,
                                        AxisLimit_State_e *fault, float *target_rad)
{
    // 反馈还没就绪时不做判断
    if (!(motor->dt > 0.0f) || !isfinite(joint_rad))
        return AXIS_LIMIT_OK;

    // >0 表示出软窗的距离
    const float out_rad = fmaxf(joint_rad - limit->max_rad, limit->min_rad - joint_rad);

    if (out_rad > 0.0f) {
        const uint32_t now = HAL_GetTick();

        // 已经贴到窗口边缘（只剩约 1°）：位置误差本身很小，不判堵转。
        // 否则位置环停在软限位外一点点（重力/摩擦造成的稳态误差）时，800 ms 后会被
        // 误判堵转停机，轴随后掉下去，现象就是“回到限位附近又掉回 -25°，再也要不回来”。
        if (out_rad <= kAxisOnLimitToleranceRad) {
            rt->stall_since_ms = 0U;
            rt->retry_at_ms = 0U;
            if (*fault == AXIS_LIMIT_FAULT) {
                ResetController(&motor->motor_controller);
                *fault = AXIS_LIMIT_OK;
            }
        } else {
            // 堵转锁存后不永久锁死：冷却结束后自动重新起一次回位。
            if (*fault == AXIS_LIMIT_FAULT) {
                if (rt->retry_at_ms == 0U || (int32_t)(now - rt->retry_at_ms) < 0)
                    return AXIS_LIMIT_FAULT;
                *fault = AXIS_LIMIT_OK;
                rt->retry_at_ms = 0U;
                rt->returning = 0U;
                rt->stall_since_ms = now;
                rt->stall_best_out_rad = out_rad;
            }

            // 越界不立即停机：只有长时间没有向窗口内靠近才判堵转。
            if (rt->stall_since_ms == 0U) {
                rt->stall_since_ms = now;
                rt->stall_best_out_rad = out_rad;
            } else if (out_rad < rt->stall_best_out_rad - kAxisStallProgressRad) {
                rt->stall_best_out_rad = out_rad;
                rt->stall_since_ms = now;
            } else if (now - rt->stall_since_ms > kAxisStallTimeoutMs) {
                if (*fault == AXIS_LIMIT_OK) {
                    ResetController(&motor->motor_controller);
                    DMMotorStop(motor);
                    LOGERROR("[gimbal] axis stall: joint=%.1fdeg window=[%.1f, %.1f]deg, motor stopped",
                             joint_rad * RAD_2_DEGREE, limit->min_rad * RAD_2_DEGREE,
                             limit->max_rad * RAD_2_DEGREE);
                }
                *fault = AXIS_LIMIT_FAULT;
                rt->retry_at_ms = now + kAxisStallRetryMs;
                if (rt->retry_at_ms == 0U)
                    rt->retry_at_ms = 1U;
                rt->returning = 0U;
                return AXIS_LIMIT_FAULT;
            }
        }
    } else {
        rt->stall_since_ms = 0U;
        rt->retry_at_ms = 0U;
        if (*fault == AXIS_LIMIT_FAULT) {
            if (isfinite(feedback_rad)) {
                ResetController(&motor->motor_controller);
                *fault = AXIS_LIMIT_OK;
                return AXIS_LIMIT_RECOVERED;
            }
            return AXIS_LIMIT_FAULT;
        }
    }

    // 软限位需要有效的指令域反馈才能把关节窗口映射过去
    if (!isfinite(feedback_rad) || !isfinite(*target_rad))
        return AXIS_LIMIT_OK;

    // 关节窗口 -> 指令域窗口；每周期重算，自动抵消上游关节/底盘转动。
    const float offset_rad = feedback_rad - joint_rad;
    float cmd_min_rad, cmd_max_rad;
    if (limit->direction >= 0.0f) {
        cmd_min_rad = limit->min_rad + offset_rad;
        cmd_max_rad = limit->max_rad + offset_rad;
    } else {
        cmd_min_rad = feedback_rad + joint_rad - limit->max_rad;
        cmd_max_rad = feedback_rad + joint_rad - limit->min_rad;
    }
    const float cmd_target = ClampFloat(*target_rad, cmd_min_rad, cmd_max_rad);

    if (out_rad > 0.0f) {
        // 越界回位：目标从实测出发按限速移向窗口内，避免大角度越限时猛冲。
        // 目标始终夹在“实测 -> 窗口边界”之间：轴被外力快速推回时不会反向把它拉出去。
        const float step_rad = kAxisReturnSlewRadPerSec * 0.001f;
        if (!rt->returning) {
            rt->returning = 1U;
            rt->return_target_rad = feedback_rad;
        }
        rt->return_target_rad += ClampFloat(cmd_target - rt->return_target_rad, -step_rad, step_rad);
        rt->return_target_rad = ClampFloat(rt->return_target_rad, fminf(feedback_rad, cmd_target),
                                           fmaxf(feedback_rad, cmd_target));
        *target_rad = rt->return_target_rad;
    } else {
        rt->returning = 0U;
        *target_rad = cmd_target;
    }
    return AXIS_LIMIT_OK;
}

/**
 * @brief 小 Pitch 的 IMU 反馈限位：命令域就是 IMU Pitch，非对称窗口 [min_rad, max_rad]。
 *
 * 和 ApplyAxisLimit() 的编码器窗口串联使用，两者取交集：编码器窗口先夹一次，
 * 这里再按 IMU 实测夹一次。堵转判据用实测 IMU 角（不是编码器角）。
 * max_rad <= min_rad 视为不限，直接放行（用于整段关闭）。
 * stall_enable = 0 时不累计堵转时间（大 Pitch 动作/折叠期间，IMU 俯仰不由小 Pitch 决定）。
 */
static AxisLimit_State_e ApplyImuPitchLimit(DMMotorInstance *motor, float min_rad, float max_rad,
                                            AxisLimitRuntime_s *rt, float imu_rad, uint8_t stall_enable,
                                            AxisLimit_State_e *fault, float *target_rad)
{
    // 参数没填、反馈未就绪或 IMU 数据非法时不做判断
    if (!(max_rad > min_rad) || !(motor->dt > 0.0f) || !isfinite(imu_rad))
        return AXIS_LIMIT_OK;

    const float out_rad = fmaxf(imu_rad - max_rad, min_rad - imu_rad);

    if (out_rad > 0.0f) {
        const uint32_t now = HAL_GetTick();

        if (out_rad <= kAxisOnLimitToleranceRad) {
            // 贴边（只剩约 1°）：位置误差很小，不判堵转，保持使能。
            rt->stall_since_ms = 0U;
            rt->retry_at_ms = 0U;
            if (*fault == AXIS_LIMIT_FAULT) {
                ResetController(&motor->motor_controller);
                *fault = AXIS_LIMIT_OK;
            }
        } else if (!stall_enable) {
            // 大 Pitch 动作/折叠期间由大 Pitch 决定枪口俯仰，小 Pitch 不参与堵转判定；
            // 上一拍的锁存也一并清掉，折叠期间小 Pitch 需要正常出力。
            rt->stall_since_ms = 0U;
            rt->retry_at_ms = 0U;
            if (*fault == AXIS_LIMIT_FAULT) {
                ResetController(&motor->motor_controller);
                *fault = AXIS_LIMIT_OK;
            }
        } else {
            // 堵转锁存后不永久锁死：冷却结束后自动重新起一次回位。
            if (*fault == AXIS_LIMIT_FAULT) {
                if (rt->retry_at_ms == 0U || (int32_t)(now - rt->retry_at_ms) < 0)
                    return AXIS_LIMIT_FAULT;
                *fault = AXIS_LIMIT_OK;
                rt->retry_at_ms = 0U;
                rt->returning = 0U;
                rt->stall_since_ms = now;
                rt->stall_best_out_rad = out_rad;
            }

            // 越界不立即停机：只有长时间没有向窗口内靠近才判堵转。
            if (rt->stall_since_ms == 0U) {
                rt->stall_since_ms = now;
                rt->stall_best_out_rad = out_rad;
            } else if (out_rad < rt->stall_best_out_rad - kAxisStallProgressRad) {
                rt->stall_best_out_rad = out_rad;
                rt->stall_since_ms = now;
            } else if (now - rt->stall_since_ms > kAxisStallTimeoutMs) {
                if (*fault == AXIS_LIMIT_OK) {
                    ResetController(&motor->motor_controller);
                    DMMotorStop(motor);
                    LOGERROR("[gimbal] small pitch IMU stall: %.1fdeg window=[%.1f, %.1f]deg, motor stopped",
                             imu_rad * RAD_2_DEGREE, min_rad * RAD_2_DEGREE, max_rad * RAD_2_DEGREE);
                }
                *fault = AXIS_LIMIT_FAULT;
                rt->retry_at_ms = now + kAxisStallRetryMs;
                if (rt->retry_at_ms == 0U)
                    rt->retry_at_ms = 1U;
                rt->returning = 0U;
                return AXIS_LIMIT_FAULT;
            }
        }
    } else {
        rt->stall_since_ms = 0U;
        rt->retry_at_ms = 0U;
        if (*fault == AXIS_LIMIT_FAULT) {
            ResetController(&motor->motor_controller);
            *fault = AXIS_LIMIT_OK;
            return AXIS_LIMIT_RECOVERED;
        }
    }

    // 软限位：目标夹到窗口内；越界时从实测出发按限速回位。
    const float cmd_target = ClampFloat(*target_rad, min_rad, max_rad);
    if (out_rad > 0.0f) {
        const float step_rad = kAxisReturnSlewRadPerSec * 0.001f;
        if (!rt->returning) {
            rt->returning = 1U;
            rt->return_target_rad = imu_rad;
        }
        rt->return_target_rad += ClampFloat(cmd_target - rt->return_target_rad, -step_rad, step_rad);
        // 目标始终夹在“实测 -> 窗口边界”之间，轴被外力快速推回时不会反向拉出去。
        rt->return_target_rad = ClampFloat(rt->return_target_rad, fminf(imu_rad, cmd_target),
                                           fmaxf(imu_rad, cmd_target));
        *target_rad = rt->return_target_rad;
    } else {
        rt->returning = 0U;
        *target_rad = cmd_target;
    }
    return AXIS_LIMIT_OK;
}

static void BeginSmallPitchStartupRecovery(void)
{
    small_pitch_startup_recovery_active = 0;
    if (gimbal == NULL || gimbal->gimbal_IMU_data == NULL ||
        !gimbal->small_pitch_imu_limit_enable)
        return;

    const float measured_deg = wrap180(gimbal->gimbal_IMU_data->PitchTotalAngle);
    const float min_deg = gimbal->small_pitch_imu_limit_min_deg;
    const float max_deg = gimbal->small_pitch_imu_limit_max_deg;
    if (!isfinite(measured_deg) || (measured_deg >= min_deg && measured_deg <= max_deg))
        return;

    small_pitch_startup_recovery_active = 1;
    small_pitch_startup_recovery_min_deg = fminf(min_deg, measured_deg - kSmallPitchRecoveryMarginDeg);
    small_pitch_startup_recovery_max_deg = fmaxf(max_deg, measured_deg + kSmallPitchRecoveryMarginDeg);
    small_pitch_startup_recovery_start_ms = HAL_GetTick();
}

static float UpdateGimbalLimits(void)
{
    INS_t *imu = gimbal->gimbal_IMU_data;

    // 小 Yaw：指令域是 IMU Yaw，deg -> rad 后统一用 rad 限位。
    // 水平档（YAW_CENTER_IN_HORIZONTAL）和显式小 Yaw 中位锁把目标取成虚拟 IMU 角，
    // 使小 Yaw 关节保持中位，瞄准由大 Yaw 单独完成；竖直普通档仍使用操作手的 yaw 目标。
    const uint8_t yaw_center_mode =
        YAW_CENTER_IN_HORIZONTAL && gimbal->big_yaw_virtual_imu.config.enable &&
        gimbal->big_yaw_virtual_imu.valid &&
        gimbal_ctrl_cmd->big_pitch_pose == GIMBAL_BIG_PITCH_HORIZONTAL;
    const uint8_t small_yaw_center_mode =
        gimbal_ctrl_cmd->small_yaw_center_lock &&
        gimbal->big_yaw_virtual_imu.config.enable &&
        gimbal->big_yaw_virtual_imu.valid;
    const float yaw_target_deg =
        (yaw_center_mode || small_yaw_center_mode)
            ? gimbal->big_yaw_virtual_imu.YawTotalAngle
            : gimbal_ctrl_cmd->yaw;
    float target_rad = yaw_target_deg * DEGREE_2_RAD;
    AxisLimit_State_e state = ApplyAxisLimit(gimbal->small_yaw_motor, &gimbal->small_yaw_limit,
        &small_yaw_runtime, gimbal->small_yaw_motor->measure.total_angle, imu->YawTotalAngle * DEGREE_2_RAD,
        &gimbal->small_yaw_hard_fault, &target_rad);
    const float small_yaw_target_deg = state == AXIS_LIMIT_RECOVERED ? imu->YawTotalAngle : target_rad * RAD_2_DEGREE;
    if (!gimbal->big_yaw_virtual_imu.config.enable && state != AXIS_LIMIT_FAULT)
        gimbal_ctrl_cmd->yaw = small_yaw_target_deg;

    // 小 Pitch：指令域是 IMU Pitch。先按编码器窗口夹一次，再按 IMU 反馈限位夹一次，取交集。
    // 两个窗口各自维护故障锁存：共用一个标志时，界内的那个窗口会把另一个窗口刚锁存的
    // 故障清掉，下一周期另一个窗口又立刻按旧计时重新锁存，电机就在“使能/停机”之间来回，
    // 表现就是越界后一直没有力矩、只能手动掰回窗口才恢复。
    // 小 Pitch 是有限行程关节，控制/限位按周期角计算，避免累计整圈后产生 360° 误差。
    const float imu_pitch_rad = wrap180(imu->PitchTotalAngle) * DEGREE_2_RAD;
    target_rad = gimbal_ctrl_cmd->pitch * DEGREE_2_RAD;
    AxisLimit_State_e enc_state = AXIS_LIMIT_OK;
#if SMALL_PITCH_ENCODER_LIMIT_ENABLE
    state = ApplyAxisLimit(gimbal->small_pitch_motor, &gimbal->small_pitch_limit,
        &small_pitch_runtime, gimbal->small_pitch_motor->measure.total_angle, imu_pitch_rad,
        &gimbal->small_pitch_enc_hard_fault, &target_rad);
    enc_state = state;
    if (enc_state == AXIS_LIMIT_RECOVERED)
        target_rad = imu_pitch_rad;  // 恢复时重同步，避免目标跳变
#else
    // 取消小 Pitch 编码器限位后，只保留 IMU 限位和机械保护。
    gimbal->small_pitch_enc_hard_fault = AXIS_LIMIT_OK;
#endif
    // 折叠流程或大 Pitch 曲线动作期间，枪口 IMU 俯仰由大 Pitch 带动，
    // 小 Pitch 无法独立回窗，不累计堵转时间，避免误锁存。
    const uint8_t stall_enable =
        !gimbal_ctrl_cmd->pitch_hold_active && !BigPitchIsMoving();
    const float small_pitch_imu_min_deg =
        gimbal->small_pitch_imu_limit_enable ? gimbal->small_pitch_imu_limit_min_deg : 0.0f;
    const float small_pitch_imu_max_deg =
        gimbal->small_pitch_imu_limit_enable ? gimbal->small_pitch_imu_limit_max_deg : 0.0f;
    float small_pitch_imu_min_rad = small_pitch_imu_min_deg * DEGREE_2_RAD;
    float small_pitch_imu_max_rad = small_pitch_imu_max_deg * DEGREE_2_RAD;
    if (small_pitch_startup_recovery_active) {
        const float imu_pitch_deg = imu_pitch_rad * RAD_2_DEGREE;
        if (imu_pitch_deg >= small_pitch_imu_min_deg &&
            imu_pitch_deg <= small_pitch_imu_max_deg) {
            // 已回到正常窗口，立即交回严格限位。
            small_pitch_startup_recovery_active = 0;
        } else if ((uint32_t)(HAL_GetTick() - small_pitch_startup_recovery_start_ms) >
                   kSmallPitchRecoveryTimeoutMs) {
            // 超时后也不能无限绕过机械限位。
            small_pitch_startup_recovery_active = 0;
        } else {
            small_pitch_imu_min_rad = small_pitch_startup_recovery_min_deg * DEGREE_2_RAD;
            small_pitch_imu_max_rad = small_pitch_startup_recovery_max_deg * DEGREE_2_RAD;
        }
    }
    state = ApplyImuPitchLimit(gimbal->small_pitch_motor,
        small_pitch_imu_min_rad, small_pitch_imu_max_rad,
        &small_pitch_imu_runtime, imu_pitch_rad, stall_enable,
        &gimbal->small_pitch_imu_hard_fault, &target_rad);
    gimbal->small_pitch_hard_fault =
        (enc_state == AXIS_LIMIT_FAULT || state == AXIS_LIMIT_FAULT) ? AXIS_LIMIT_FAULT : AXIS_LIMIT_OK;
    if (gimbal->small_pitch_hard_fault != AXIS_LIMIT_FAULT)
        gimbal_ctrl_cmd->pitch = target_rad * RAD_2_DEGREE;
    return small_yaw_target_deg;
}
static float InterpolateBigPitch(float start_rad, float target_rad, uint32_t duration_ms,
                                 uint32_t start_ms, uint32_t now_ms)
{
    const uint32_t elapsed_ms = now_ms - start_ms;
    if (elapsed_ms >= duration_ms || start_rad == target_rad)
        return target_rad;
    if (elapsed_ms == 0U)
        return start_rad;

    // 起止速度为零，在 u = 1/3 时达到峰值。
    const float u = (float)elapsed_ms / (float)duration_ms;
    const float remaining = 1.0f - u;
    const float weight = remaining * remaining * remaining * (1.0f + 3.0f * u);
    return target_rad + (start_rad - target_rad) * weight;
}

// Release 使用 -Ofast，保留这里的 isfinite 反馈检查。
static void __attribute__((optimize("no-finite-math-only"))) UpdateBigPitch(void)
{
    DMMotorInstance *motor = gimbal->big_pitch_motor;
    Motor_Controller_s *controller = &motor->motor_controller;
    const AxisLimit_Config_s *limit = &gimbal->big_pitch_limit;
    const float measured_rad = motor->measure.total_angle;

    const Gimbal_Big_Pitch_Pose_e pose = gimbal_ctrl_cmd->big_pitch_pose;
    float target_rad = pose == GIMBAL_BIG_PITCH_VERTICAL ? UP_ANGLE : DOWN_ANGLE;
    if (gimbal_ctrl_cmd->big_pitch_target_override && isfinite(gimbal_ctrl_cmd->big_pitch_target_rad))
        target_rad = gimbal_ctrl_cmd->big_pitch_target_rad;
    if (!DaemonIsOnline(motor->daemon) || !(motor->dt > 0.0f) || !isfinite(measured_rad) ||
        ApplyAxisLimit(motor, limit, &big_pitch_runtime, measured_rad, measured_rad,
                       &gimbal->big_pitch_hard_fault, &target_rad) == AXIS_LIMIT_FAULT) {
        DMMotorStop(motor);
        gimbal->big_pitch_torque_active = 0U;
        gimbal->big_pitch_deadzone_fallback = 0U;
        if (big_pitch_transition.state != BIG_PITCH_IDLE && gimbal->big_pitch_hard_fault == AXIS_LIMIT_OK)
            ResetController(controller);
        big_pitch_transition.state = BIG_PITCH_IDLE;
        return;
    }

    // ---- 竖直/连发纯力矩模式 ----
    // 竖直稳定态和连发态共用这一套逻辑：在靠位死区内，大 Pitch 不再跑角度环/速度环，
    // 直接把 final_output 写成重力前馈 + 抬升力矩，让枪管顶在 BIG_PITCH_STOP_ANGLE 限位上。
    // 折叠/让位切换过程由机器人层置 pitch_hold_active，自动退出本模式并走软 PID。
    // 位置死区：被后坐/外力顶出靠位 ±BIG_PITCH_STOP_DEADZONE_RAD 时切回软 PID 纠偏，
    // 抬升力矩仍作为前馈保留；回到死区内再切回纯力矩。进入竖直/连发时同样先用死区判断，
    // 不在死区内先用软 PID 拉回，避免上电瞬间满力矩顶出去。
    const uint8_t torque_mode = BigPitchTorqueRequested() && !gimbal->big_pitch_deadzone_fallback;
    if (torque_mode) {
        if (!gimbal->big_pitch_torque_active) {
            // 进入力矩模式：清掉位置/速度环内部状态，退出时不再带着旧积分跳一下。
            PIDClear(&controller->angle_PID);
            PIDClear(&controller->speed_PID);
            big_pitch_transition.state = BIG_PITCH_IDLE;
            gimbal->big_pitch_torque_active = 1U;
        }
        DMMotorSetRef(motor, gimbal->pitch_feedforward.big_total_nm);
        DMMotorEnable(motor);
        return;
    }
    if (gimbal->big_pitch_torque_active) {
        // 退出纯力矩模式：以实测位置重新切入位置环，避免目标/积分跳变。
        gimbal->big_pitch_torque_active = 0U;
        PIDClear(&controller->angle_PID);
        PIDClear(&controller->speed_PID);
        controller->pid_ref = measured_rad;
        big_pitch_transition.state = BIG_PITCH_IDLE;
        big_pitch_track_on_enable = 1U;
    }

    // 失能后重新使能：拨杆在中档就是竖直、上档就是水平，直接从实测位置按 800 ms 曲线
    // 跟过去。原实现先进 WAITING 保持实测位置、等拨杆换档，导致“中→不能直立，
    // 上→中→才能直立”；故障/掉线仍走 WAITING，避免故障后自动重复动作。
    const uint8_t follow_pose =
        big_pitch_transition.state == BIG_PITCH_IDLE && big_pitch_track_on_enable;
    if (big_pitch_transition.state == BIG_PITCH_IDLE) {
        // 用「实测位置」判断当前姿态，而不是用指令值。
        // 原实现直接取 pose：云台从 POWER_OFF 重新使能时，指令往往已经是目标姿态
        // （例如直立档一直下发 VERTICAL），latch 会把它当成"当前姿态"，于是
        // pose == initial_pose 恒成立、云台保持原地不动，必须先把拨杆切到别的姿态
        // 再切回来才会动。改用实测后：实测姿态与指令不同就立刻开始姿态运动。
        big_pitch_transition.initial_pose =
            fabsf(measured_rad - UP_ANGLE) <= fabsf(measured_rad - DOWN_ANGLE)
                ? GIMBAL_BIG_PITCH_VERTICAL
                : GIMBAL_BIG_PITCH_HORIZONTAL;
        big_pitch_transition.state = follow_pose ? BIG_PITCH_TRACKING : BIG_PITCH_WAITING_FOR_SWITCH;
        big_pitch_track_on_enable = 0U;
    }

    const uint8_t waiting = big_pitch_transition.state == BIG_PITCH_WAITING_FOR_SWITCH;
    if (waiting && pose == big_pitch_transition.initial_pose) {
        // 故障/掉线恢复后先保持实测位置，切档后才开始姿态运动；
        // 失能后的重新使能不走这里（见上面的 follow_pose）。
        if (measured_rad < limit->min_rad || measured_rad > limit->max_rad) {
            // 越限不保持也不停机：转成 RETURNING，由下面按边界缓动回位。
            big_pitch_transition.state = BIG_PITCH_RETURNING;
        } else {
            const float hold_rad = motor->stop_flag == MOTOR_STOP ? measured_rad : controller->pid_ref;
            DMMotorSetPIDRef(motor, hold_rad);
            DMMotorEnable(motor);
            return;
        }
    }

    BigPitchTransitionState next_state = BIG_PITCH_TRACKING;
    const float boundary_rad = ClampFloat(measured_rad, limit->min_rad, limit->max_rad);
    if (measured_rad != boundary_rad) {
        const float inset_rad = fminf(kBigPitchRecoveryInsetRad, 0.5f * (limit->max_rad - limit->min_rad));
        target_rad = measured_rad < boundary_rad ? boundary_rad + inset_rad : boundary_rad - inset_rad;
        next_state = BIG_PITCH_RETURNING;
    } else if (big_pitch_transition.state == BIG_PITCH_RETURNING &&
               controller->pid_ref != big_pitch_transition.target_rad) {
        // 先让回位曲线走完，再响应当前档位，避免从软限位外切入正常轨迹。
        target_rad = big_pitch_transition.target_rad;
        next_state = BIG_PITCH_RETURNING;
    }

    const uint32_t now_ms = HAL_GetTick();
    if (follow_pose || waiting || target_rad != big_pitch_transition.target_rad) {
        // 停机后从实测角起步，运动中从上一拍的参考角续接。
        big_pitch_transition.start_rad = motor->stop_flag == MOTOR_STOP
                                             ? measured_rad : controller->pid_ref;
        big_pitch_transition.target_rad = target_rad;
        big_pitch_transition.start_ms = now_ms;
    }
    big_pitch_transition.state = next_state;

    uint32_t transition_ms = gimbal_ctrl_cmd->pitch_hold_active
        ? (pose == GIMBAL_BIG_PITCH_VERTICAL ? kBigPitchFoldUpTransitionDurationMs
                                             : kBigPitchFoldTransitionDurationMs)
        : kBigPitchTransitionDurationMs;
    if (gimbal_ctrl_cmd->pitch_hold_active && pose == GIMBAL_BIG_PITCH_HORIZONTAL) {
        const float full_span = fabsf(UP_ANGLE - DOWN_ANGLE);
        const float seg_span = fabsf(target_rad - big_pitch_transition.start_rad);
        if (full_span > 0.01f && seg_span < full_span) {
            uint32_t scaled_ms = (uint32_t)((float)transition_ms * (seg_span / full_span));
            if (scaled_ms < 120U)
                scaled_ms = 120U;
            transition_ms = scaled_ms;
        }
    }
    const float ref_rad = InterpolateBigPitch(big_pitch_transition.start_rad, target_rad,
        transition_ms, big_pitch_transition.start_ms, now_ms);
    if (ref_rad == target_rad)
        big_pitch_transition.start_rad = target_rad;

    DMMotorSetPIDRef(motor, ref_rad);
    DMMotorEnable(motor);
}

/**
 * @brief 大 Yaw 目标保护：钳住"目标-实测"的领先量，长期顶死则停机锁存。
 * @return 1 = 正常工作，可以下发目标并使能；0 = 已判堵转，调用方应停止下发
 *
 * @note 调试期间可用 BIG_YAW_GUARD_ENABLE 整段关闭；关闭后前馈/跟随的目标
 *       会重新变成无界累加，被机械挡住就会满力矩堵转，测试要限时并守着电源。
 */
static uint8_t UpdateBigYawGuard(void)
{
#if !BIG_YAW_GUARD_ENABLE
    return 1U;  // 保护已关闭，直接放行
#else
    const float measured_deg = gimbal->big_yaw_motor->measure.total_angle * RAD_2_DEGREE;
    float gap = gimbal_ctrl_cmd->big_yaw - measured_deg;

    // 1) 目标不允许无限领先，钳到实测 ±kBigYawTargetGapMaxDeg
    if (gap > kBigYawTargetGapMaxDeg) {
        gimbal_ctrl_cmd->big_yaw = measured_deg + kBigYawTargetGapMaxDeg;
        gap = kBigYawTargetGapMaxDeg;
    } else if (gap < -kBigYawTargetGapMaxDeg) {
        gimbal_ctrl_cmd->big_yaw = measured_deg - kBigYawTargetGapMaxDeg;
        gap = -kBigYawTargetGapMaxDeg;
    }

    // 2) 背离不大就当作正常，清计时
    if (fabsf(gap) <= kBigYawStallGapDeg) {
        big_yaw_stall_since_ms = -1.0f;
        return 1U;
    }

    const float now_ms = DWT_GetTimeline_ms();
    if (big_yaw_stall_since_ms < 0.0f) {
        big_yaw_stall_since_ms = now_ms;   // 刚开始背离，先计时
        return 1U;
    }
    if (now_ms - big_yaw_stall_since_ms < kBigYawStallTimeoutMs) {
        return 1U;                          // 超时未到，继续观察
    }

    // 3) 持续顶死：停机锁存，等待重新使能
    if (!big_yaw_guard_fault) {
        big_yaw_guard_fault = 1U;
        ResetController(&gimbal->big_yaw_motor->motor_controller);
        DMMotorStop(gimbal->big_yaw_motor);
        LOGERROR("[gimbal] big yaw stalled: gap=%.1fdeg, target=%.1fdeg, motor stopped", gap,
                 gimbal_ctrl_cmd->big_yaw);
    }
    return 0U;
#endif
}

static void __attribute__((optimize("no-finite-math-only"))) ControlBigYawVirtualImu(void)
{
    BigYawVirtualImuInstance *imu = &gimbal->big_yaw_virtual_imu;
    DMMotorInstance *motor = gimbal->big_yaw_motor;
    if (big_yaw_guard_fault)
        return;

    if (!imu->valid || gimbal->small_yaw_hard_fault != AXIS_LIMIT_OK || !isfinite(gimbal_ctrl_cmd->yaw)) {
        DMMotorStop(motor);
        if (big_yaw_virtual_armed) {
            big_yaw_guard_fault = 1U;
            ResetController(&motor->motor_controller);
            LOGERROR("[gimbal] big yaw virtual IMU feedback invalid or small yaw limit tripped");
        }
        return;
    }
    if (!big_yaw_virtual_armed)
        big_yaw_virtual_armed = 1U;

    // 大 Yaw 直接跟随世界航向，不做相对使能位置的 ±23° 行程钳位，也不用编码器
    // 行程窗口判堵转：IMU YawTotalAngle 与遥控目标都是连续量，可 360° 多圈旋转。
    const float target_yaw_deg = gimbal_ctrl_cmd->big_yaw_world_target_valid
                                     ? gimbal_ctrl_cmd->big_yaw_world_target_deg
                                     : gimbal_ctrl_cmd->yaw;
    const float target_deg = imu->config.motor_yaw_direction * target_yaw_deg;
    gimbal_ctrl_cmd->big_yaw = target_deg;
    DMMotorSetPIDRef(motor, target_deg);
    DMMotorEnable(motor);
}

// 水平洞姿态专用：大 Yaw 不跟虚拟 IMU 世界航向，直接按电机关节角闭环。
// 反馈指针在 GimbalTask 进入/退出该模式时切换，切换时清 PID 防止旧积分跳变。
static void __attribute__((optimize("no-finite-math-only"))) ControlBigYawJoint(void)
{
    DMMotorInstance *motor = gimbal->big_yaw_motor;
    if (motor == NULL || big_yaw_guard_fault)
        return;

    if (!DaemonIsOnline(motor->daemon) || !(motor->dt > 0.0f) ||
        !isfinite(motor->measure.total_angle) || !isfinite(gimbal_ctrl_cmd->big_yaw_joint_target_rad)) {
        DMMotorStop(motor);
        return;
    }

    gimbal->big_yaw_joint_feedback_deg = motor->measure.total_angle * RAD_2_DEGREE;
    gimbal_ctrl_cmd->big_yaw = gimbal_ctrl_cmd->big_yaw_joint_target_rad * RAD_2_DEGREE;
    if (UpdateBigYawGuard()) {
        DMMotorSetPIDRef(motor, gimbal_ctrl_cmd->big_yaw);
        DMMotorEnable(motor);
    }
}

static void StopGimbal(void)
{
    if (gimbal_enabled && gimbal_ctrl_cmd != NULL && isfinite(gimbal_ctrl_cmd->yaw)) {
        last_yaw_target_deg = gimbal_ctrl_cmd->yaw;
        last_yaw_target_valid = 1;
    }
    ClearPitchFeedforward();
    DMMotorStop(gimbal->big_pitch_motor);
    DMMotorStop(gimbal->small_pitch_motor);
    DMMotorStop(gimbal->big_yaw_motor);
    DMMotorStop(gimbal->small_yaw_motor);
    if (gimbal_enabled) {
        ResetController(&gimbal->big_pitch_motor->motor_controller);
        ResetController(&gimbal->small_pitch_motor->motor_controller);
        ResetController(&gimbal->big_yaw_motor->motor_controller);
        ResetController(&gimbal->small_yaw_motor->motor_controller);
    }
    gimbal_enabled = 0;
    big_pitch_transition.state = BIG_PITCH_IDLE;
    big_pitch_track_on_enable = 1U;
    gimbal->big_pitch_torque_active = 0U;
    gimbal->big_pitch_deadzone_fallback = 0U;
    small_pitch_startup_recovery_active = 0;
    // 重新使能时清掉大 Yaw 堵转锁存，让保护逻辑重新计时；速度前馈归零
    big_yaw_guard_fault = 0U;
    big_yaw_virtual_armed = 0U;
    big_yaw_stall_since_ms = -1.0f;
    gimbal->big_yaw_chassis_spin_ff.speed_rad_s = 0.0f;
    gimbal->big_yaw_feedforward.speed_rad_s = 0.0f;
    // 各轴限位锁存/计时一并清掉：重新使能时要重新尝试越界回位，
    // 不能因为上一次堵转锁存就一直零力矩，只能手动掰回窗口。
    ResetAxisLimitLatch();
#if GRAVITY_CALIB_ENABLE
    // 标定中途断电/掉使能时恢复积分限幅并清标定状态，避免再次使能后带着
    // 放开后的积分限幅从旧点位继续。
    GravityCalibSetPidAuthority(0);
    gimbal->gravity_calib.active = 0;
    gimbal->gravity_calib.state = GRAVITY_CALIB_IDLE;
    gimbal->gravity_calib.pose_index = 0;
    gimbal->gravity_calib.settle_since_ms = 0;
#endif
}

//TODO：精简以下函数功能表达

/* ---------------- 小 Pitch 反馈源：平时 IMU，连发档切编码器 ----------------
 * 变换：等效 IMU 角 = offset + sign_small * k_small * 小轴编码器角 + sign_big * k_big * 大轴编码器角
 *   sign_small = small_pitch_limit.direction（小轴编码器增大时 IMU Pitch 的变化方向，本车 -1）
 *   sign_big   = sign_small * (gravity_config.big_pitch_direction / gravity_config.small_pitch_direction)
 *                （两轴串联且共享 gravity_config 的物理俯仰正方向，本车 +1）
 *   k_small    = SMALL_PITCH_ENCODER_RATIO，k_big = BIG_PITCH_ENCODER_RATIO
 * 等效角速度 = sign_small * k_small * 小轴角速度 + sign_big * k_big * 大轴角速度
 * offset 在切入连发的瞬间由 (锁存 IMU 角, 当拍大小轴编码器角) 反解，保证切换点处
 * 等效值与真实 IMU 完全相等，切入无跳变。
 */

/* 计算大 Pitch 编码器增大时对应的 IMU Pitch 变化方向；gravity_config 未配置时返回 0 退化为仅小轴。 */
static float BigPitchImuSign(void)
{
    const GravityFeedforward_Init_Config_s *gravity_cfg = &gimbal->gravity_feedforward.config;
    if (gravity_cfg->big_pitch_direction == 0.0f || gravity_cfg->small_pitch_direction == 0.0f)
        return 0.0f;
    return gimbal->small_pitch_limit.direction *
           (gravity_cfg->big_pitch_direction / gravity_cfg->small_pitch_direction);
}

/* 计算大小 Pitch 编码器角对等效 IMU Pitch 角的线性叠加项（未加偏置）。 */
static float PitchEncodersToDeltaImuDeg(float small_enc_deg, float big_enc_deg)
{
    return gimbal->small_pitch_limit.direction * SMALL_PITCH_ENCODER_RATIO * small_enc_deg +
           BigPitchImuSign() * BIG_PITCH_ENCODER_RATIO * big_enc_deg;
}

/* 变换函数（反解）：由 (IMU 角, 小轴编码器角, 大轴编码器角) 求映射偏置，使 EncoderToImuDeg(small, big) == imu */
static float SmallPitchEncoderOffsetDeg(float imu_deg, float small_enc_deg, float big_enc_deg)
{
    return imu_deg - PitchEncodersToDeltaImuDeg(small_enc_deg, big_enc_deg);
}

/* 变换函数（正向）：大小 Pitch 编码器角 → 与 IMU Pitch 同量纲、同符号的世界角 */
static float SmallPitchEncoderToImuDeg(float small_enc_deg, float big_enc_deg)
{
    return gimbal->small_pitch_feedback.encoder_offset_deg +
           PitchEncodersToDeltaImuDeg(small_enc_deg, big_enc_deg);
}

/* 切反馈源时只清 PID 内部状态，不动 motor_controller.pid_ref。
 * 用 ResetController() 会把 pid_ref 清零，若恰好落在 DM 任务两次调用之间，
 * 会打出一拍 (0 - 当前角) 的力矩尖峰。 */
static void ClearSmallPitchPidState(void)
{
    Motor_Controller_s *controller = &gimbal->small_pitch_motor->motor_controller;
    PIDClear(&controller->angle_PID);
    PIDClear(&controller->speed_PID);
}

/* 切入连发：锁存当前 IMU 角，算出偏置，把反馈源切到大小 Pitch 编码器 */
static void EnterSmallPitchBurstControl(void)
{
    DMMotorInstance *small_motor = gimbal->small_pitch_motor;
    DMMotorInstance *big_motor = gimbal->big_pitch_motor;
    // 任一轴编码器反馈无效就不切，下一拍再试；绝不能用 total_angle 的初值 0 建映射
    if (!(small_motor->dt > 0.0f) || !(big_motor->dt > 0.0f)) return;
    // 方向没配（0）时映射无意义，拒绝切换
    if (gimbal->small_pitch_limit.direction == 0.0f) return;

    const float imu_deg = wrap180(gimbal->gimbal_IMU_data->PitchTotalAngle);
    const float small_enc_deg = small_motor->measure.total_angle * RAD_2_DEGREE;
    const float big_enc_deg = big_motor->measure.total_angle * RAD_2_DEGREE;

    gimbal->small_pitch_feedback.latched_imu_deg = imu_deg;
    gimbal->small_pitch_feedback.encoder_offset_deg = SmallPitchEncoderOffsetDeg(imu_deg, small_enc_deg, big_enc_deg);
    gimbal->small_pitch_feedback.encoder_mode = 1;

    // 目标对齐到锁存角：切入瞬间误差为 0，不会被残余偏差抽一下
    gimbal_ctrl_cmd->pitch = imu_deg;
    ClearSmallPitchPidState();
}

/* 切出连发：恢复 IMU 反馈，目标对齐到当前 IMU 角（不追、不跳） */
static void ExitSmallPitchBurstControl(void)
{
    if (!gimbal->small_pitch_feedback.encoder_mode) return;
    gimbal->small_pitch_feedback.encoder_mode = 0;
    gimbal_ctrl_cmd->pitch = wrap180(gimbal->gimbal_IMU_data->PitchTotalAngle);
    ClearSmallPitchPidState();
}

/* 每周期按连发档维护反馈源，只做边沿动作 */
static void UpdateSmallPitchFeedbackSource(uint8_t burst_mode)
{
#if SMALL_PITCH_FEEDBACK_ENCODER
    if (burst_mode) {
        if (!gimbal->small_pitch_feedback.encoder_mode) EnterSmallPitchBurstControl();
    } else if (gimbal->small_pitch_feedback.encoder_mode) {
        ExitSmallPitchBurstControl();
    }
#else
    (void)burst_mode;
#endif
}

/* 每周期刷新 OTHER_FEED 指针读取的两个量 */
static void UpdateSmallPitchFeedback(void)
{
#if SMALL_PITCH_FEEDBACK_ENCODER
    if (gimbal->small_pitch_feedback.encoder_mode) {
        DMMotorInstance *small_motor = gimbal->small_pitch_motor;
        DMMotorInstance *big_motor = gimbal->big_pitch_motor;
        const float big_vel = DaemonIsOnline(big_motor->daemon) ? big_motor->measure.velocity : 0.0f;
        gimbal->small_pitch_feedback.angle_deg = wrap180(SmallPitchEncoderToImuDeg(
            small_motor->measure.total_angle * RAD_2_DEGREE,
            big_motor->measure.total_angle * RAD_2_DEGREE));
        gimbal->small_pitch_feedback.rate_rad_s =
            gimbal->small_pitch_limit.direction * SMALL_PITCH_ENCODER_RATIO * small_motor->measure.velocity +
            BigPitchImuSign() * BIG_PITCH_ENCODER_RATIO * big_vel;
        return;
    }
#endif
    gimbal->small_pitch_feedback.angle_deg = wrap180(gimbal->gimbal_IMU_data->PitchTotalAngle);
    gimbal->small_pitch_feedback.rate_rad_s = gimbal->gimbal_IMU_data->Gyro[0];
}

// 平放档（含从竖直折下的整个过程）把枪口 IMU 俯仰目标钉在 0°，遥控俯仰在此状态下不生效。
// 放在 UpdateGimbalLimits() 之前：0 若超出小 Pitch 的行程窗口，由限位夹到边界，不会撞限位。
static void HoldPitchTargetLevel(void)
{
    // 折叠流程（机器人层三步折叠）正在直接控制小 Pitch 目标，这里不要覆盖。
    if (gimbal_ctrl_cmd->pitch_hold_active)
        return;
    if (gimbal_ctrl_cmd->big_pitch_pose == GIMBAL_BIG_PITCH_HORIZONTAL)
        gimbal_ctrl_cmd->pitch = 0.0f;
}

GimbalInstance *GimbalInit(Gimbal_Init_Config_s *gimbal_init_config)
{
    gimbal = calloc(1, sizeof(*gimbal));

    gimbal_ctrl_cmd = &gimbal->gimbal_ctrl_cmd;
    gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;

    gimbal->gimbal_IMU_data = INS_Init(&gimbal_init_config->imu_init_config);
    gimbal->big_yaw_virtual_imu.config = gimbal_init_config->big_yaw_virtual_imu;
    gimbal->big_yaw_chassis_spin_ff.config = gimbal_init_config->big_yaw_chassis_spin_ff;

    gimbal->gravity_feedforward.config = gimbal_init_config->gravity_config;
    gimbal->pitch_feedforward.burst_config = gimbal_init_config->burst_config;
    gimbal->vision_feedforward.vel_ff_yaw = gimbal_init_config->vision_ff_config.vel_ff_yaw;
    gimbal->vision_feedforward.vel_ff_pitch = gimbal_init_config->vision_ff_config.vel_ff_pitch;
    gimbal->vision_feedforward.acc_ff_yaw = gimbal_init_config->vision_ff_config.acc_ff_yaw;
    gimbal->vision_feedforward.acc_ff_pitch = gimbal_init_config->vision_ff_config.acc_ff_pitch;
#if GRAVITY_CALIB_ENABLE
    gimbal->gravity_calib_config = gimbal_init_config->gravity_calib_config;
#endif

    // 小 Pitch 的 IMU 反馈限位：参数从机器人层拷到 instance，Ozone 之后可直接改写。
    gimbal->small_pitch_imu_limit_enable = gimbal_init_config->small_pitch_imu_limit.enable;
    gimbal->small_pitch_imu_limit_min_deg = gimbal_init_config->small_pitch_imu_limit.min_deg;
    gimbal->small_pitch_imu_limit_max_deg = gimbal_init_config->small_pitch_imu_limit.max_deg;

    // IMU 闭环轴的指令域方向：编码器 total_angle 增大时，IMU 角度增大填 +1，减小填 -1。
    // 标定：POWER_OFF 后手动转动关节，同时观察编码器 total_angle 与 IMU 角度；
    //       两者同向变化填 +1.0f，反向填 -1.0f。填反会导致软限位窗口镜像。
    // 大 Pitch 的指令域就是编码器本身，方向固定 +1，不需要此宏。

    AxisLimit_Config_s *small_yaw_limit_config = &gimbal->small_yaw_limit;
    small_yaw_limit_config->direction = (-1.0f);//优先标定确保IMU和电机方向对应
    // 窗口跟随小 Yaw 机械中位 ±40°，避免重新标定 small_yaw_center_rad 后限位仍留在旧位置。
    const float small_yaw_center_rad = gimbal->big_yaw_virtual_imu.config.small_yaw_center_rad;
    const float small_yaw_half_window_rad = 40.0f * DEGREE_2_RAD;
    small_yaw_limit_config->min_rad = small_yaw_center_rad - small_yaw_half_window_rad;
    small_yaw_limit_config->max_rad = small_yaw_center_rad + small_yaw_half_window_rad;
    small_yaw_limit_config->margin_rad = (0.10f);// 约 5.7°，超软限位多少判定硬故障

    AxisLimit_Config_s *small_pitch_limit_config = &gimbal->small_pitch_limit;
    small_pitch_limit_config->direction = (-1.0f);
    // 小 Pitch 水平（IMU Pitch≈0）时编码器约 1.73 rad；往上 0.7 rad、往下 1.3 rad。
    // 比机械标定行程各多留 0.1 rad 软件余量，减少折叠让位时的误堵转。
    // direction=-1 时，往上编码器减小、往下编码器增大。
    small_pitch_limit_config->min_rad = (1.03f);
    small_pitch_limit_config->max_rad = (3.03f);
    small_pitch_limit_config->margin_rad = (0.10f);

    AxisLimit_Config_s *big_pitch_limit_config = &gimbal->big_pitch_limit;
    big_pitch_limit_config->direction = 1.0f;
    // 兼容大 Pitch 编码器方向：竖直端保留 0.70 rad 余量，水平端保留 0.20 rad 余量。
    if (UP_ANGLE >= DOWN_ANGLE) {
        big_pitch_limit_config->min_rad = DOWN_ANGLE - 0.20f;
        big_pitch_limit_config->max_rad = UP_ANGLE + (0.70f);
    } else {
        big_pitch_limit_config->min_rad = UP_ANGLE - (0.70f);
        big_pitch_limit_config->max_rad = DOWN_ANGLE + 0.2f;
    }
    big_pitch_limit_config->margin_rad = (0.20f);
    gimbal->small_yaw_hard_fault = AXIS_LIMIT_OK;
    gimbal->small_pitch_enc_hard_fault = AXIS_LIMIT_OK;
    gimbal->small_pitch_imu_hard_fault = AXIS_LIMIT_OK;
    gimbal->small_pitch_hard_fault = AXIS_LIMIT_OK;
    gimbal->big_pitch_hard_fault = AXIS_LIMIT_OK;

    Motor_Init_Config_s *small_pitch_config = &gimbal_init_config->small_pitch_motor_config;
    // 反馈统一走实例内变量：默认逐周期镜像 IMU，SMALL_PITCH_FEEDBACK_ENCODER=1 时改为编码器折算。
    small_pitch_config->controller_param_init_config.other_angle_feedback_ptr =
        &gimbal->small_pitch_feedback.angle_deg;
    small_pitch_config->controller_param_init_config.other_speed_feedback_ptr =
        &gimbal->small_pitch_feedback.rate_rad_s;
    small_pitch_config->controller_setting_init_config.angle_feedback_source = OTHER_FEED;
    small_pitch_config->controller_setting_init_config.speed_feedback_source = OTHER_FEED;
    small_pitch_config->controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    small_pitch_config->controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;

    Motor_Init_Config_s *big_pitch_config = &gimbal_init_config->big_pitch_motor_config;
    big_pitch_config->controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    big_pitch_config->controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    big_pitch_config->controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    big_pitch_config->controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;

    Motor_Init_Config_s *big_yaw_config = &gimbal_init_config->big_yaw_motor_config;
    big_yaw_config->controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    if (gimbal->big_yaw_virtual_imu.config.enable) {
        big_yaw_config->controller_setting_init_config.angle_feedback_source = OTHER_FEED;
        big_yaw_config->controller_param_init_config.other_angle_feedback_ptr =
            &gimbal->big_yaw_virtual_imu.angle_feedback_deg;
    }
    big_yaw_config->controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    big_yaw_config->controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    big_yaw_config->controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;


    Motor_Init_Config_s *small_yaw_config = &gimbal_init_config->small_yaw_motor_config;
    small_yaw_config->controller_param_init_config.other_angle_feedback_ptr = &gimbal->gimbal_IMU_data->YawTotalAngle;
    small_yaw_config->controller_param_init_config.other_speed_feedback_ptr = &gimbal->gimbal_IMU_data->Gyro[2];
    small_yaw_config->controller_setting_init_config.angle_feedback_source = OTHER_FEED;
    small_yaw_config->controller_setting_init_config.speed_feedback_source = OTHER_FEED;
    small_yaw_config->controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    small_yaw_config->controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;

    gimbal->big_pitch_motor = DMMotorInit(big_pitch_config);
    DMMotorStop(gimbal->big_pitch_motor);

    gimbal->small_pitch_motor = DMMotorInit(small_pitch_config);
    DMMotorStop(gimbal->small_pitch_motor);

    // 双 Pitch 双 PID：保存正常/软两套参数，上电默认用正常那套。
    gimbal->small_pitch_normal_speed_PID = small_pitch_config->controller_param_init_config.speed_PID;
    gimbal->small_pitch_normal_angle_PID = small_pitch_config->controller_param_init_config.angle_PID;
    gimbal->big_pitch_normal_speed_PID = big_pitch_config->controller_param_init_config.speed_PID;
    gimbal->big_pitch_normal_angle_PID = big_pitch_config->controller_param_init_config.angle_PID;
    gimbal->small_pitch_soft_speed_PID = gimbal_init_config->pitch_soft_speed_PID;
    gimbal->small_pitch_soft_angle_PID = gimbal_init_config->pitch_soft_angle_PID;
    gimbal->big_pitch_soft_speed_PID = gimbal_init_config->big_pitch_soft_speed_PID;
    gimbal->big_pitch_soft_angle_PID = gimbal_init_config->big_pitch_soft_angle_PID;
    gimbal->pitch_soft_pid_enable = gimbal_init_config->pitch_soft_pid_enable;
    gimbal->pitch_soft_pid_active = 0;

    // 重力+连发补偿前馈指针绑定；重力单独保留供原VOFA通道观察。
    // CURRENT_FEEDFORWARD 在速度 PID 后叠加 N*m；SPEED_FEEDFORWARD 的单位是 rad/s。
    gimbal->big_pitch_motor->motor_controller.current_feedforward_ptr =
        &gimbal->pitch_feedforward.big_total_nm;
    gimbal->big_pitch_motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;
    gimbal->small_pitch_motor->motor_controller.current_feedforward_ptr =
        &gimbal->pitch_feedforward.small_total_nm;
    gimbal->small_pitch_motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;
    // 视觉速度前馈：小 Pitch 速度环目标叠加，单位 rad/s（与 IMU Gyro[0] 同量纲）。
    gimbal->small_pitch_motor->motor_controller.speed_feedforward_ptr =
        &gimbal_ctrl_cmd->pitch_vel_ff;
    gimbal->small_pitch_motor->motor_settings.feedforward_flag |= SPEED_FEEDFORWARD;

    gimbal->big_yaw_motor = DMMotorInit(big_yaw_config);
    DMMotorStop(gimbal->big_yaw_motor);

    // 大 Yaw 速度前馈：用枪口 IMU 的 Yaw 角速度直接抬高速度环目标，
    // 让大 Yaw 先跟住"头部在转"这件事，位置环只修残差。
    gimbal->big_yaw_motor->motor_controller.speed_feedforward_ptr = &gimbal->big_yaw_feedforward.speed_rad_s;
    gimbal->big_yaw_motor->motor_settings.feedforward_flag |= SPEED_FEEDFORWARD;

    // 大 Yaw 电流前馈用于视觉加速度前馈（yaw_acc_ff），在 GimbalTask 里算完再写。
    gimbal->big_yaw_motor->motor_controller.current_feedforward_ptr =
        &gimbal->big_yaw_feedforward.total_torque_nm;
    gimbal->big_yaw_motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;

    gimbal->small_yaw_motor = DMMotorInit(small_yaw_config);
    DMMotorStop(gimbal->small_yaw_motor);

    return gimbal;
}

/**
 * @brief 双 Pitch 双 PID 切换：折叠/让位切换过程和水平稳定态用软 PID，竖直/连发稳定态用硬 PID。
 *        竖直或连发时大 Pitch 超出位置死区后，锁存强制切回软 PID。
 *
 * 触发由机器人层给（gimbal_ctrl_cmd->pitch_soft_pid），这里只在值变化的那一拍
 * 用 PIDSwitchConfig() 覆盖增益块——它只拷头部参数，保留 Iout / Last_Err / Last_Output，
 * 所以切换瞬间不会因为积分清零而跳变。
 * 注意：大 Pitch 在竖直/连发期间走纯力矩模式（见 UpdateBigPitch），这里切到硬 PID 只是
 * 保持两轴选择逻辑一致，实际不会执行它的角度/速度环。
 */
static void UpdatePitchPidMode(void)
{
    if (!gimbal->pitch_soft_pid_enable)
        return;

    const uint8_t want_soft =
        (gimbal_ctrl_cmd->pitch_soft_pid || gimbal->big_pitch_deadzone_fallback) ? 1U : 0U;
    if (want_soft == gimbal->pitch_soft_pid_active)
        return;

    Motor_Controller_s *small = &gimbal->small_pitch_motor->motor_controller;
    PIDSwitchConfig(&small->speed_PID,
                    want_soft ? &gimbal->small_pitch_soft_speed_PID : &gimbal->small_pitch_normal_speed_PID);
    PIDSwitchConfig(&small->angle_PID,
                    want_soft ? &gimbal->small_pitch_soft_angle_PID : &gimbal->small_pitch_normal_angle_PID);

    Motor_Controller_s *big = &gimbal->big_pitch_motor->motor_controller;
    PIDSwitchConfig(&big->speed_PID,
                    want_soft ? &gimbal->big_pitch_soft_speed_PID : &gimbal->big_pitch_normal_speed_PID);
    PIDSwitchConfig(&big->angle_PID,
                    want_soft ? &gimbal->big_pitch_soft_angle_PID : &gimbal->big_pitch_normal_angle_PID);

    gimbal->pitch_soft_pid_active = want_soft;
}


// Release 使用 -Ofast，单独保留本函数的 NaN/Inf 检查。
static float __attribute__((optimize("no-finite-math-only"))) BigYawChassisSpinFeedforward(void)
{
    const BigYawChassisSpinFeedforward_Init_Config_s *config = &gimbal->big_yaw_chassis_spin_ff.config;
    if (!config->use_robot_config)
        return BIG_YAW_CHASSIS_SPIN_FF_SIGN * BIG_YAW_CHASSIS_SPIN_FF_GAIN *
               gimbal_ctrl_cmd->chassis_rotate_wz;

    if (!config->enable || !gimbal_ctrl_cmd->chassis_rotate_wz_valid ||
        !isfinite(gimbal_ctrl_cmd->chassis_rotate_wz) || !isfinite(config->gain) || config->gain < 0.0f ||
        (config->direction != 1.0f && config->direction != -1.0f) ||
        !isfinite(config->max_speed_rad_s) || config->max_speed_rad_s <= 0.0f)
        return 0.0f;

    const float speed_rad_s = config->direction * config->gain * gimbal_ctrl_cmd->chassis_rotate_wz;
    if (!isfinite(speed_rad_s))
        return 0.0f;
    return fmaxf(-config->max_speed_rad_s, fminf(config->max_speed_rad_s, speed_rad_s));
}

void GimbalTask(void)
{
    const uint8_t use_virtual_yaw = gimbal->big_yaw_virtual_imu.config.enable;
    if (use_virtual_yaw)
        UpdateBigYawVirtualImu();

    if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_POWER_OFF) {
        StopGimbal();
        return;
    }

    if (!gimbal_enabled) {        //保持当前姿态
        ResetController(&gimbal->big_pitch_motor->motor_controller);
        ResetController(&gimbal->small_pitch_motor->motor_controller);
        ResetController(&gimbal->big_yaw_motor->motor_controller);
        ResetController(&gimbal->small_yaw_motor->motor_controller);
        // 使能边沿重新武装限位回位：若使能时轴已经在窗口外，本周期先按实测角
        // 同步目标，下一周期起由 UpdateGimbalLimits() 以 2 rad/s 带回窗口内。
        ResetAxisLimitLatch();
        if (last_yaw_target_valid && isfinite(last_yaw_target_deg)) {
            // 遥控器失联/失能再恢复时优先恢复上次 Yaw 世界目标，避免把当前
            // 头部朝向当成新的 Follow 中位；完整上电时没有历史目标，才取 IMU 当前角。
            gimbal_ctrl_cmd->yaw = last_yaw_target_deg;
            last_yaw_target_valid = 0;
        } else {
            gimbal_ctrl_cmd->yaw = gimbal->gimbal_IMU_data->YawTotalAngle;
        }
        // 重新使能时小 Pitch 统一以 IMU 0° 为目标，水平和竖直档都先回平视。
        gimbal_ctrl_cmd->pitch = 0.0f;
        gimbal_ctrl_cmd->big_yaw = gimbal->big_yaw_motor->measure.total_angle / DEGREE_2_RAD;
        // 丢掉旧锁存；若使能时已经在连发档，按当前姿态重新锁存一次
        gimbal->small_pitch_feedback.encoder_mode = 0;
        UpdateSmallPitchFeedbackSource(gimbal_ctrl_cmd->burst_feedforward_enabled);
        UpdateSmallPitchFeedback();
        BeginSmallPitchStartupRecovery();
        gimbal_enabled = 1;
        return;
    }

    // 水平洞姿态的大 Yaw 关节角闭环：切换反馈源和清除 PID 只在进入/退出的第一拍做。
    const uint8_t big_yaw_joint_mode = use_virtual_yaw && gimbal_ctrl_cmd->big_yaw_joint_lock;
    static uint8_t big_yaw_joint_mode_active;
    if (use_virtual_yaw && big_yaw_joint_mode != big_yaw_joint_mode_active) {
        DMMotorInstance *big_yaw_motor = gimbal->big_yaw_motor;
        if (big_yaw_motor != NULL) {
            if (big_yaw_joint_mode)
                gimbal->big_yaw_joint_feedback_deg = big_yaw_motor->measure.total_angle * RAD_2_DEGREE;
            big_yaw_motor->motor_controller.other_angle_feedback_ptr =
                big_yaw_joint_mode ? &gimbal->big_yaw_joint_feedback_deg
                                   : &gimbal->big_yaw_virtual_imu.angle_feedback_deg;
            PIDClear(&big_yaw_motor->motor_controller.angle_PID);
            PIDClear(&big_yaw_motor->motor_controller.speed_PID);
        }
        big_yaw_joint_mode_active = big_yaw_joint_mode;
    }

#if GRAVITY_CALIB_ENABLE
    // 标定分支完全接管双 Pitch：不跑模式切换、限位回位和大 Yaw 跟随。
    // 上升沿/下降沿都由 GravityCalibTask() 内部处理，退出后下一拍恢复正常控制。
    if (gimbal_ctrl_cmd->gravity_calib_enable || gimbal->gravity_calib.active) {
        GravityCalibTask();
        return;
    }
#endif

    // 连发档的上升沿锁存 IMU→编码器映射，下降沿恢复 IMU 反馈
    UpdateSmallPitchFeedbackSource(gimbal_ctrl_cmd->burst_feedforward_enabled);
    // 反馈必须先于电机控制刷新；DMMotorTask 每周期读这两个变量。
    UpdateSmallPitchFeedback();

    // 竖直/连发纯力矩与位置死区锁存先于前馈更新，前馈据此给大 Pitch 抬升力矩。
    UpdateBigPitchTorqueLatch();
    // 软/硬 PID 必须在任何 DMMotorSetPIDRef 之前切换：DMMotorSetPIDRef 会立即算本周期 PID，
    // 放在 UpdateBigPitch 之后再切会让死区回退/恢复后的第一拍仍使用旧增益。
    UpdatePitchPidMode();
    // 必须先更新前馈，再计算两轴 PID。
    UpdatePitchFeedforward();

    // 大 Yaw 速度前馈由三部分相加：
    //   1) 头部世界角速度：让大 Yaw 先跟住"头部在转"，位置环只修残差；
    //   2) 底盘自转角速度：小陀螺时底盘在转，大 Yaw 必须反向跟着转，
    //      否则小 Yaw 关节被一点点吃掉、枪口看起来歪一点；
    //   3) 视觉目标角速度：由机器人层填 yaw_vel_ff（rad/s），非视觉模式必须为 0。
    // 小 Yaw 锁限位时置 0，避免拖着走。
    // 关节角闭环时目标相对底盘固定，不需要世界航向/底盘自旋前馈。
    if (big_yaw_joint_mode) {
        gimbal->big_yaw_chassis_spin_ff.speed_rad_s = 0.0f;
        gimbal->big_yaw_feedforward.speed_rad_s =
            isfinite(gimbal_ctrl_cmd->big_yaw_joint_vel_ff)
                ? ClampFloat(gimbal_ctrl_cmd->big_yaw_joint_vel_ff,
                             -kBigYawJointFeedforwardMaxRadS,
                              kBigYawJointFeedforwardMaxRadS)
                : 0.0f;
    } else {
        gimbal->big_yaw_chassis_spin_ff.speed_rad_s =
            gimbal->small_yaw_hard_fault == AXIS_LIMIT_OK ? BigYawChassisSpinFeedforward() : 0.0f;
        if (gimbal->small_yaw_hard_fault == AXIS_LIMIT_OK) {
            // 小 Yaw 优先时大 Yaw 只补偿底盘旋转，不把头部角速度喂给大 Yaw，
            // 否则大 Yaw 会和优先的小 Yaw 争抢目标响应。底盘 FOLLOW 需要的
            // 大 Yaw 旋转补偿由 chassis_spin_ff 提供。
            if (gimbal_ctrl_cmd->big_yaw_world_target_valid)
                gimbal->big_yaw_feedforward.speed_rad_s =
                    gimbal->big_yaw_chassis_spin_ff.speed_rad_s;
            else
                gimbal->big_yaw_feedforward.speed_rad_s =
                    YAW_SPEED_FF_SIGN * YAW_SPEED_FF_RATIO * gimbal->gimbal_IMU_data->Gyro[2] +
                    gimbal->big_yaw_chassis_spin_ff.speed_rad_s +
                    gimbal_ctrl_cmd->yaw_vel_ff;
        } else {
            gimbal->big_yaw_feedforward.speed_rad_s = 0.0f;
        }
    }

    
    // 平放档/折下过程：枪口 IMU 俯仰锁 0，遥控俯仰不生效（限位仍在后面做最后夹紧）。
    HoldPitchTargetLevel();

    // 小轴编码器机械限位；超过硬限位时锁存零力矩。
    // 大 Yaw 关节锁模式不使用虚拟 IMU 闭环，不能因为虚拟 IMU 未武装而把
    // 遥控器/自瞄的 yaw 目标覆盖成当前头部朝向。
    if (use_virtual_yaw && !big_yaw_joint_mode &&
        (!big_yaw_virtual_armed || !gimbal->big_yaw_virtual_imu.valid))
        gimbal_ctrl_cmd->yaw = gimbal->gimbal_IMU_data->YawTotalAngle;
    const float small_yaw_target_deg = UpdateGimbalLimits();
    // 小轴角度反馈为 deg，速度反馈为 rad/s；角度 PID 的输出须按 rad/s 整定。
    if (gimbal->small_yaw_hard_fault == AXIS_LIMIT_OK &&
        (!use_virtual_yaw || big_yaw_joint_mode || gimbal->big_yaw_virtual_imu.valid))
        DMMotorSetPIDRef(gimbal->small_yaw_motor, small_yaw_target_deg);
    if (gimbal->small_pitch_hard_fault == AXIS_LIMIT_OK)
        DMMotorSetPIDRef(gimbal->small_pitch_motor, gimbal_ctrl_cmd->pitch);
    // 大 Pitch 按其模式更新。软/硬 PID 已在本任务靠前的 UpdatePitchPidMode() 切好，
    // 因此死区回退后的第一拍就能用软 PID。
    UpdateBigPitch();

    // 大 Yaw 电流前馈 = 视觉加速度前馈（yaw_acc_ff，N*m，非视觉模式为 0）。
    gimbal->big_yaw_feedforward.total_torque_nm =
        gimbal_ctrl_cmd->big_yaw_world_target_valid ? 0.0f : gimbal_ctrl_cmd->yaw_acc_ff;

    // 大 Yaw 目标保护：先钳领先量，判到堵转就不再下发目标、不再使能。
    if (use_virtual_yaw) {
        if (big_yaw_joint_mode)
            ControlBigYawJoint();
        else
            ControlBigYawVirtualImu();
    } else if (UpdateBigYawGuard()) {
        DMMotorSetPIDRef(gimbal->big_yaw_motor, gimbal_ctrl_cmd->big_yaw * DEGREE_2_RAD);
        DMMotorEnable(gimbal->big_yaw_motor);
    }

    if (gimbal->small_pitch_hard_fault == AXIS_LIMIT_OK)
        DMMotorEnable(gimbal->small_pitch_motor);
    if (use_virtual_yaw && !gimbal->big_yaw_virtual_imu.valid) {
        if (gimbal->small_yaw_motor->stop_flag != MOTOR_STOP)
            ResetController(&gimbal->small_yaw_motor->motor_controller);
        DMMotorStop(gimbal->small_yaw_motor);
    } else if (gimbal->small_yaw_hard_fault == AXIS_LIMIT_OK) {
        DMMotorEnable(gimbal->small_yaw_motor);
    }
}
