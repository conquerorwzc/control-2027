#include "robot.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "buzzer.h"
#include "board_protocol.h"
#include "daemon.h"
#include "general_def.h"
#include "robot_config.h"
#include "user_lib.h"
#include "vofa.h"


static RobotInstance robot_instance;
static RobotInstance *robot = &robot_instance;

CANCommInstance *can_comm_instance = NULL;
// 角度高速报文（大 Yaw 角 + 小 Yaw 偏角），500 Hz 独立发送。
CANCommInstance *angle_comm_instance = NULL;
// 底盘 -> 云台 的反向报文，CANCommGet() 拿到后一直有效。
static const ChassisToGimbal_s *chassis_rx = NULL;
static uint32_t last_chassis_feedback_ms;
static uint8_t chassis_feedback_received;
static Int16ToBytes transmit_data;
static SentryGimbalToChassis_s send_data;
// 导航反馈缓冲由本板持有，navigator_send() 只在 UART DMA 空闲时读取它。
static navigator_send_t nav_send_data;
// 过洞请求与速度使用同一份 UART 快照，帧 seq 供底盘抑制重复角度增量。
static robot_cmd_t nav_cmd;
static uint8_t nav_cmd_valid;
static uint8_t nav_cmd_seq;
static uint8_t nav_passage_active;
static uint8_t nav_passage_fold;
static referee_info_t nav_referee;
// 视觉上位机下发的目标角（绝对角）与开火标志；视觉离线/未接线时保持全零。
static Vision_Receive_s *vision_recv_data = NULL;

/* 视觉目标是否存在只看目标角度；开火标志只决定是否允许发射。
 * 若把开火标志也当作目标存在条件，无目标时 Yaw/Pitch 为 0、开火标志非零的帧
 * 会让自瞄把云台拉向世界 0°。 */
static uint8_t HasVisionTarget(const Vision_Receive_s *data)
{
    if (data == NULL)
        return 0;
    return (data->gimbal_receive.pitch != 0) || (data->gimbal_receive.yaw != 0);
}

// 双 Yaw 联动：小 Yaw 相对机械中位的偏角，单位 deg。
// DM-J4310/J4310M 的累计角度反馈为 rad，板间报文使用 deg。
static float Delta_Yaw(const GimbalInstance *gimbal_ins)
{
    const float small_yaw_rad = gimbal_ins->small_yaw_motor->measure.total_angle;
    const float center_rad = gimbal_ins->big_yaw_virtual_imu.config.small_yaw_center_rad;
    return (small_yaw_rad - center_rad) * RAD_2_DEGREE;
}

/* ---- 四轴过洞折叠统一状态机 ----
 * 水平折叠由 fold_mode 触发：左[下]+右[上]，或导航过洞请求。
 * 统一按以下 4 个阶段串行推进，消除原双状态机目标互相覆盖的问题：
 *   1. FOLD_SEQ_ALIGN_CHASSIS -> FOLD_SEQ_ALIGN_JOINT：
 *      保持云台世界航向不动，先由底盘 FOLLOW 将大 Yaw 向 kSentryHorizontalBigYawRad
 *      预对齐，到位或超时后锁大 Yaw 关节闭环精对齐、回中小 Yaw、将双 Pitch 收到 UP_ANGLE / 0°。
 *   2. FOLD_SEQ_FOLD_TO_PLATFORM：
 *      保持大 Yaw 关节角与小 Pitch 0° 不动，先将大 Pitch 缓慢折到高位平台角（-0.46 rad），
 *      避免直接给 DOWN_ANGLE 压在平台上导致积分饱和。
 *   3. FOLD_SEQ_YAW_SWEEP_DROP：
 *      大 Pitch 目标切回 DOWN_ANGLE、小 Pitch 保持 0°，同时大 Yaw 按 IMU 负方向（电机 +rad）
 *      缓慢微调寻槽；一旦双 Pitch 落入 DOWN_ANGLE / 0° 立即冻结大 Yaw 实测角并进入 HORIZONTAL。
 *   4. FOLD_SEQ_FOLD_UP：
 *      退出时保持大 Yaw 关节锁定，先将大 Pitch 抬回 UP_ANGLE、小 Pitch 保持 0°，到位后释放关节锁。 */
typedef enum {
    FOLD_SEQ_VERTICAL = 0,     // 稳定竖直态
    FOLD_SEQ_ALIGN_CHASSIS,    // 阶段1a：云台稳住世界航向，底盘 FOLLOW 粗对齐大 Yaw
    FOLD_SEQ_ALIGN_JOINT,      // 阶段1b：锁大 Yaw 关节精对齐 + 小 Yaw 回中 + 双 Pitch 预收
    FOLD_SEQ_FOLD_TO_PLATFORM, // 阶段2：大 Pitch 慢折至平台高点 (-0.46 rad)，小 Pitch 保持 0°
    FOLD_SEQ_YAW_SWEEP_DROP,   // 阶段3：大 Yaw 向电机 +rad 慢扫 + 大 Pitch 下压 DOWN_ANGLE，落槽即锁死
    FOLD_SEQ_HORIZONTAL,       // 稳定水平过洞态
    FOLD_SEQ_FOLD_UP,          // 阶段4：锁大 Yaw，双 Pitch 先折回竖直再释放关节锁
    FOLD_SEQ_RETRY_RECOVER,    // 进入失败后先回竖直并回中，再自动重试
    FOLD_SEQ_ENTRY_FAILED,     // 超过最大重试次数，保持竖直等待 fold_mode 释放
} FoldSeq_e;

static FoldSeq_e fold_seq = FOLD_SEQ_VERTICAL;
static float fold_seq_start_ms;
static float horizontal_big_yaw_target;
static float horizontal_hold_yaw_deg;
static float horizontal_sweep_start_rad;
static uint8_t horizontal_big_yaw_sweep_stopped;
static float horizontal_settle_start_ms;
static uint8_t horizontal_settle_active;
static uint8_t horizontal_retry_count;
static uint8_t horizontal_retry_pending;
// 使能后的首次回位：大小 Pitch 到位前通知底盘不要进入 FOLLOW。
static uint8_t enable_pitch_recovering;
// 重新使能后的底盘大 Yaw 回中阶段：Pitch 回位后再强制 Follow 到对齐角。
static uint8_t startup_recenter_active;
static float startup_recenter_start_ms;
static uint8_t yaw_small_priority_active;
static uint8_t yaw_small_assist_active;
static float yaw_small_big_world_target_deg;
// 自瞄放行用：小 Pitch 折叠回位到位（平视 0° 附近且静止）的锁存。
// 跟踪开始后小 Pitch 会被视觉目标带着走，不能每周期都要求它在 0°；只在折叠完成/失能时置位与清零。
static uint8_t aim_small_settled;

static const float kSmallPitchLevelTolDeg = 4.0f;           // 回平视的容差，deg
static const float kSmallPitchLevelRateTolRadS = 0.15f;     // 静止判定，rad/s
static const float kFoldBigHorizontalTolRad = 0.02f;        // 水平大 Pitch 到位容差，约 1.1deg
static const float kFoldBigOtherTolRad = 0.1f;              // 其他大 Pitch 到位容差，约 5.7deg
static const float kBigPitchPlatformRad = -0.46f;           // 阶段2大 Pitch 先折到的高位平台目标，rad
static const float kBigPitchPlatformTolRad = 0.03f;         // 阶段2大 Pitch 到位容差，rad
static const float kHorizontalYawCoarseAlignTolDeg = 4.0f;  // 阶段1a 大 Yaw 最短角差到此范围即转精调
static const float kHorizontalYawFineAlignTolDeg = 4.0f;    // 阶段1b 大 Yaw 关节精对齐容差
static const float kHorizontalSmallYawTolDeg = 1.0f;        // 小 Yaw 回中容差
static const float kHorizontalBigYawSweepMaxRad = 0.25f;    // 阶段3大 Yaw 向电机 +rad 的最大寻槽行程
static const float kHorizontalBigYawSweepRateRadS = 0.30f;  // 阶段3大 Yaw 寻槽目标角速度，rad/s
static const uint32_t kHorizontalChassisAlignTimeoutMs = 1000U; // 阶段1a 底盘 FOLLOW 粗对齐最长时间
static const uint32_t kHorizontalJointAlignTimeoutMs = 1500U;
static const uint32_t kHorizontalPlatformTimeoutMs = 1200U;
static const uint32_t kHorizontalYawSweepTimeoutMs = 2200U;
static const uint32_t kFoldUpTimeoutMs = 2000U;
static const uint32_t kHorizontalSettleMs = 50U;
static const uint8_t kHorizontalEntryMaxRetries = 2U;
// 竖直档回到标定的底盘 FOLLOW 对齐角使用独立容差。
static const float kChassisAlignTolDeg = 1.0f;
// 竖直模式小 Yaw 优先：大 Yaw 保持世界目标，小 Yaw 超过启动角后提速补位。
static const float kYawAssistStartDeg = 20.0f;
static const float kYawAssistStopDeg = 1.0f;
static const float kYawAssistMaxRateRadS = 5.0f;
// 小 Pitch 反馈有效：IMU 就绪、电机在线且无硬限位故障。
static uint8_t SmallPitchReady(void)
{
    const GimbalInstance *gimbal = robot->gimbal;
    const INS_t *imu = gimbal->gimbal_IMU_data;
    const DMMotorInstance *motor = gimbal->small_pitch_motor;
    if (imu == NULL || !imu->init || motor == NULL || !DaemonIsOnline(motor->daemon) ||
        !(motor->dt > 0.0f) || gimbal->small_pitch_hard_fault != AXIS_LIMIT_OK)
        return 0;
    return 1;
}

// 枪口 IMU 俯仰接近 target_deg，且基本静止。
static uint8_t SmallPitchNearDeg(float target_deg)
{
    if (!SmallPitchReady())
        return 0;
    const INS_t *imu = robot->gimbal->gimbal_IMU_data;
    return fabsf(wrap180(imu->PitchTotalAngle - target_deg)) <= kSmallPitchLevelTolDeg &&
           fabsf(imu->Gyro[0]) <= kSmallPitchLevelRateTolRadS;
}

// 大 Pitch 实测接近给定编码器目标。
static uint8_t BigPitchNearTarget(float target, float tolerance_rad)
{
    const DMMotorInstance *motor = robot->gimbal->big_pitch_motor;
    if (motor == NULL || !(motor->dt > 0.0f) || !isfinite(motor->measure.total_angle))
        return 0;
    return fabsf(motor->measure.total_angle - target) <= tolerance_rad;
}

// 稳定态到位判断：竖直位置环停在 UP_ANGLE，纯力矩模式顶到 BIG_PITCH_STOP_ANGLE；
// 打弹开始时大 Pitch 要从 UP_ANGLE 过渡到靠位，二者都应视为竖直到位，
// 否则打弹刚使能时 aim_ready 会短暂丢失，可能导致发射命令被撤回。
static uint8_t BigPitchNear(Gimbal_Big_Pitch_Pose_e pose)
{
    if (pose == GIMBAL_BIG_PITCH_VERTICAL)
        return BigPitchNearTarget(UP_ANGLE, kFoldBigOtherTolRad) ||
               BigPitchNearTarget(BIG_PITCH_STOP_ANGLE, kFoldBigOtherTolRad);
    return BigPitchNearTarget(DOWN_ANGLE, kFoldBigHorizontalTolRad);
}

static float WrapRadPi(float angle_rad)
{
    return wrap180(angle_rad * RAD_2_DEGREE) * DEGREE_2_RAD;
}

// 大 Yaw 当前关节角（电机 total_angle，rad）；无效时返回 0。
static float CurrentBigYawJoint(void)
{
    if (robot->gimbal == NULL || robot->gimbal->big_yaw_motor == NULL)
        return 0.0f;
    const DMMotorInstance *motor = robot->gimbal->big_yaw_motor;
    if (!(motor->dt > 0.0f) || !isfinite(motor->measure.total_angle))
        return 0.0f;
    return motor->measure.total_angle;
}

// 计算距当前大 Yaw 关节角最近的 2π 等价目标角（rad）。
static float NearestBigYawTargetRad(float ref_rad)
{
    const float current_joint = CurrentBigYawJoint();
    return current_joint + WrapRadPi(ref_rad - current_joint);
}

// FOLLOW 期间大 Yaw 可能跨圈。以实测角最近的等价目标为中心，按编码器浮点精度包含两侧边界。
static uint8_t __attribute__((optimize("no-finite-math-only"))) BigYawCoarseAligned(void)
{
    const DMMotorInstance *motor = robot->gimbal != NULL ? robot->gimbal->big_yaw_motor : NULL;
    if (motor == NULL || !DaemonIsOnline(motor->daemon) || !(motor->dt > 0.0f))
        return 0;
    const float joint_rad = motor->measure.total_angle;
    if (!isfinite(joint_rad))
        return 0;
    const float turns = roundf((joint_rad - kSentryHorizontalBigYawRad) / PI2);
    const float target_rad = kSentryHorizontalBigYawRad + turns * PI2;
    const float tolerance_rad = kHorizontalYawCoarseAlignTolDeg * DEGREE_2_RAD;
    return joint_rad >= target_rad - tolerance_rad && joint_rad <= target_rad + tolerance_rad;
}

// 按实际累计关节角判断大 Yaw 是否到位（用于关节闭环锁定态）。
static uint8_t BigYawNearTarget(float target_rad, float tolerance_deg)
{
    if (robot->gimbal == NULL || robot->gimbal->big_yaw_motor == NULL)
        return 0;
    const DMMotorInstance *motor = robot->gimbal->big_yaw_motor;
    if (!(motor->dt > 0.0f) || !isfinite(motor->measure.total_angle))
        return 0;
    return fabsf(motor->measure.total_angle - target_rad) <= tolerance_deg * DEGREE_2_RAD;
}

// 竖直档大 Yaw 是否已回到标定的底盘 FOLLOW 对齐角。
static uint8_t BigYawNearYawAlign(void)
{
    if (robot->gimbal == NULL || robot->gimbal->big_yaw_motor == NULL)
        return 0;
    const DMMotorInstance *motor = robot->gimbal->big_yaw_motor;
    if (!(motor->dt > 0.0f) || !isfinite(motor->measure.total_angle))
        return 0;
    float yaw_deg = fmodf(motor->measure.total_angle * RAD_2_DEGREE, 360.0f);
    if (yaw_deg < 0.0f)
        yaw_deg += 360.0f;
    return fabsf(wrap180(yaw_deg - kSentryYawAlignAngleDeg)) <= kChassisAlignTolDeg;
}

// 小 Yaw 是否已回到机械中位。
static uint8_t SmallYawNearCenter(void)
{
    if (robot->gimbal == NULL || robot->gimbal->small_yaw_motor == NULL)
        return 0;
    const DMMotorInstance *motor = robot->gimbal->small_yaw_motor;
    if (!(motor->dt > 0.0f) || !isfinite(motor->measure.total_angle))
        return 0;
    return fabsf(Delta_Yaw(robot->gimbal)) <= kHorizontalSmallYawTolDeg;
}

static uint8_t GimbalAxisFeedbackReady(void)
{
    const GimbalInstance *gimbal = robot->gimbal;
    if (gimbal == NULL || gimbal->big_pitch_motor == NULL || gimbal->small_pitch_motor == NULL ||
        gimbal->big_yaw_motor == NULL || gimbal->small_yaw_motor == NULL ||
        gimbal->gimbal_IMU_data == NULL || gimbal->big_pitch_hard_fault != AXIS_LIMIT_OK ||
        gimbal->small_pitch_hard_fault != AXIS_LIMIT_OK || gimbal->small_yaw_hard_fault != AXIS_LIMIT_OK)
        return 0;
    const DMMotorInstance *motors[] = {gimbal->big_pitch_motor, gimbal->small_pitch_motor,
                                       gimbal->big_yaw_motor, gimbal->small_yaw_motor};
    for (size_t i = 0U; i < sizeof(motors) / sizeof(motors[0]); i++) {
        if (!DaemonIsOnline(motors[i]->daemon) || !(motors[i]->dt > 0.0f) ||
            !isfinite(motors[i]->measure.total_angle))
            return 0;
    }
    return gimbal->gimbal_IMU_data->init && isfinite(gimbal->gimbal_IMU_data->PitchTotalAngle) &&
           isfinite(gimbal->gimbal_IMU_data->Gyro[0]);
}

// 水平过洞要求四轴同时到位，供阶段3稳定性判据和上位机 READY 共用。
static uint8_t HorizontalGimbalAtTarget(void)
{
    return GimbalAxisFeedbackReady() && BigPitchNear(GIMBAL_BIG_PITCH_HORIZONTAL) &&
           SmallPitchNearDeg(0.0f) && SmallYawNearCenter() &&
           BigYawNearTarget(horizontal_big_yaw_target, kHorizontalYawFineAlignTolDeg);
}

// 一轮失败后，先等双 Pitch 回竖直，双 Yaw 回到普通 FOLLOW 对齐姿态。
static uint8_t HorizontalRetryResetPoseReady(void)
{
    return GimbalAxisFeedbackReady() && BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL) &&
           SmallPitchNearDeg(0.0f) && SmallYawNearCenter() &&
           BigYawNearYawAlign();
}

// 读取当前头部世界航向。
static uint8_t GetGimbalWorldYaw(float *yaw)
{
    if (robot->gimbal == NULL || yaw == NULL)
        return 0;
    if (robot->gimbal->big_yaw_virtual_imu.valid)
    {
        *yaw = robot->gimbal->big_yaw_virtual_imu.YawTotalAngle;
        return 1;
    }
    else if (robot->gimbal->gimbal_IMU_data != NULL)
    {
        *yaw = robot->gimbal->gimbal_IMU_data->YawTotalAngle;
        return 1;
    }
    return 0;
}

// 大 Yaw 切到关节角闭环时，把 yaw 参考同步到当前虚拟 IMU 航向。
static void CenterSmallYaw(Gimbal_Ctrl_Cmd_s *gimbal_cmd)
{
    float yaw;
    if (GetGimbalWorldYaw(&yaw))
        gimbal_cmd->yaw = yaw;
}

// 失能态统一复位：清除过渡标志并按实测大 Pitch 同步当前稳定姿态。
// 若断能时已经折倒在水平位，先暂置 FOLD_SEQ_HORIZONTAL 并锁存当前大 Yaw 实测角，
// 重新使能若仍在 fold_mode 则就地保持，若已切回竖直则经 FOLD_SEQ_FOLD_UP 先抬大 Pitch 再解锁。
static void ResetFoldWhenDisabled(Gimbal_Ctrl_Cmd_s *gimbal_cmd)
{
    horizontal_big_yaw_sweep_stopped = 0U;
    horizontal_settle_active = 0U;
    horizontal_retry_count = 0U;
    horizontal_retry_pending = 0U;
    gimbal_cmd->pitch_hold_active = 0;
    gimbal_cmd->big_pitch_target_override = 0;
    gimbal_cmd->big_pitch_target_rad = 0.0f;
    aim_small_settled = 0;  // 失能后重新使能，自瞄要重新等小 Pitch 到位

    const DMMotorInstance *pitch_motor = robot->gimbal != NULL ? robot->gimbal->big_pitch_motor : NULL;
    const DMMotorInstance *yaw_motor = robot->gimbal != NULL ? robot->gimbal->big_yaw_motor : NULL;
    if (pitch_motor != NULL && pitch_motor->dt > 0.0f && isfinite(pitch_motor->measure.total_angle) &&
        yaw_motor != NULL && yaw_motor->dt > 0.0f && isfinite(yaw_motor->measure.total_angle) &&
        fabsf(pitch_motor->measure.total_angle - DOWN_ANGLE) <
            fabsf(pitch_motor->measure.total_angle - UP_ANGLE)) {
        horizontal_big_yaw_target = yaw_motor->measure.total_angle;
        fold_seq = FOLD_SEQ_HORIZONTAL;
    } else {
        fold_seq = FOLD_SEQ_VERTICAL;
    }
}

// 退出水平/恢复竖直时释放大 Yaw 关节锁，Yaw 保持当前世界朝向；后续由底盘 FOLLOW 对齐。
static void FinishHorizontalToVertical(Gimbal_Ctrl_Cmd_s *gimbal_cmd)
{
    gimbal_cmd->big_yaw_joint_lock = 0;
    gimbal_cmd->small_yaw_center_lock = 0;
    gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
    gimbal_cmd->big_pitch_target_override = 0;
    gimbal_cmd->big_pitch_target_rad = 0.0f;
    gimbal_cmd->pitch = 0.0f;
    gimbal_cmd->pitch_hold_active = 0;
    float yaw;
    if (GetGimbalWorldYaw(&yaw))
        gimbal_cmd->yaw = yaw;
    horizontal_big_yaw_sweep_stopped = 0U;
    horizontal_settle_active = 0U;
    horizontal_retry_count = 0U;
    horizontal_retry_pending = 0U;
    fold_seq = FOLD_SEQ_VERTICAL;
}

static void BeginHorizontalAlignAttempt(Gimbal_Ctrl_Cmd_s *gimbal_cmd)
{
    gimbal_cmd->big_yaw_joint_lock = 0;
    gimbal_cmd->small_yaw_center_lock = 0;
    gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
    gimbal_cmd->big_pitch_target_override = 0;
    gimbal_cmd->big_pitch_target_rad = 0.0f;
    gimbal_cmd->pitch = 0.0f;
    gimbal_cmd->pitch_hold_active = 0;

    float yaw;
    if (GetGimbalWorldYaw(&yaw))
        horizontal_hold_yaw_deg = yaw;
    else
        horizontal_hold_yaw_deg = gimbal_cmd->yaw;
    gimbal_cmd->yaw = horizontal_hold_yaw_deg;

    horizontal_big_yaw_target = NearestBigYawTargetRad(kSentryHorizontalBigYawRad);
    horizontal_big_yaw_sweep_stopped = 0U;
    horizontal_settle_active = 0U;
    fold_seq_start_ms = DWT_GetTimeline_ms();
    fold_seq = FOLD_SEQ_ALIGN_CHASSIS;
}

static void EnterJointAlignStage(Gimbal_Ctrl_Cmd_s *gimbal_cmd, float now_ms)
{
    // 底盘粗对齐后重新按当前位置取就近 2π 目标，防止 ±180° 边界走反后转整圈。
    horizontal_big_yaw_target = NearestBigYawTargetRad(kSentryHorizontalBigYawRad);
    horizontal_settle_active = 0U;
    fold_seq_start_ms = now_ms;
    fold_seq = FOLD_SEQ_ALIGN_JOINT;

    gimbal_cmd->big_yaw_joint_lock = 1;
    gimbal_cmd->big_yaw_joint_target_rad = horizontal_big_yaw_target;
    gimbal_cmd->small_yaw_center_lock = 1;
    CenterSmallYaw(gimbal_cmd);
    gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
    gimbal_cmd->big_pitch_target_override = 0;
    gimbal_cmd->pitch = 0.0f;
    gimbal_cmd->pitch_hold_active = 1;
}

static void EnterFoldUpStage(Gimbal_Ctrl_Cmd_s *gimbal_cmd, float now_ms)
{
    horizontal_big_yaw_sweep_stopped = 0U;
    horizontal_settle_active = 0U;
    fold_seq_start_ms = now_ms;
    fold_seq = FOLD_SEQ_FOLD_UP;

    gimbal_cmd->big_yaw_joint_lock = 1;
    gimbal_cmd->big_yaw_joint_target_rad = horizontal_big_yaw_target;
    gimbal_cmd->small_yaw_center_lock = 1;
    CenterSmallYaw(gimbal_cmd);
    gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
    gimbal_cmd->big_pitch_target_override = 0;
    gimbal_cmd->big_pitch_target_rad = 0.0f;
    gimbal_cmd->pitch = 0.0f;
    gimbal_cmd->pitch_hold_active = 1;
}

static void RetryOrAbortHorizontalEntry(Gimbal_Ctrl_Cmd_s *gimbal_cmd, float now_ms)
{
    horizontal_retry_pending = horizontal_retry_count < kHorizontalEntryMaxRetries;
    if (horizontal_retry_pending)
        ++horizontal_retry_count;

    horizontal_big_yaw_sweep_stopped = 0U;
    horizontal_settle_active = 0U;
    gimbal_cmd->big_yaw_joint_lock = 0;
    gimbal_cmd->small_yaw_center_lock = 0;
    float yaw;
    if (GetGimbalWorldYaw(&yaw))
        horizontal_hold_yaw_deg = yaw;
    else
        horizontal_hold_yaw_deg = gimbal_cmd->yaw;
    gimbal_cmd->yaw = horizontal_hold_yaw_deg;
    gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
    gimbal_cmd->big_pitch_target_override = 0;
    gimbal_cmd->big_pitch_target_rad = 0.0f;
    gimbal_cmd->pitch = 0.0f;
    gimbal_cmd->pitch_hold_active = 1;
    fold_seq_start_ms = now_ms;
    fold_seq = FOLD_SEQ_RETRY_RECOVER;
}

static void UpdateFoldSequence(Gimbal_Ctrl_Cmd_s *gimbal_cmd, uint8_t fold_mode)
{
    const float now_ms = DWT_GetTimeline_ms();

    switch (fold_seq) {
    case FOLD_SEQ_VERTICAL:
        gimbal_cmd->big_yaw_joint_lock = 0;
        gimbal_cmd->small_yaw_center_lock = 0;
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->big_pitch_target_rad = 0.0f;
        gimbal_cmd->pitch_hold_active = 0;
        if (fold_mode) {
            horizontal_retry_count = 0U;
            horizontal_retry_pending = 0U;
            BeginHorizontalAlignAttempt(gimbal_cmd);
        }
        break;

    case FOLD_SEQ_ALIGN_CHASSIS:
        // 阶段1a：云台保持世界航向，底盘 FOLLOW 粗对齐。到位或超时都只转精调，不直接下压。
        gimbal_cmd->big_yaw_joint_lock = 0;
        gimbal_cmd->small_yaw_center_lock = 0;
        gimbal_cmd->yaw = horizontal_hold_yaw_deg;
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->pitch_hold_active = 0;
        if (!fold_mode) {
            FinishHorizontalToVertical(gimbal_cmd);
            break;
        }
        if (BigYawCoarseAligned() || now_ms - fold_seq_start_ms >= (float)kHorizontalChassisAlignTimeoutMs)
            EnterJointAlignStage(gimbal_cmd, now_ms);
        break;

    case FOLD_SEQ_ALIGN_JOINT:
        // 阶段1b：锁大 Yaw 关节精对齐 + 小 Yaw 回中 + 双 Pitch 预收（大 Pitch UP_ANGLE、小 Pitch 0°）。
        gimbal_cmd->big_yaw_joint_lock = 1;
        gimbal_cmd->big_yaw_joint_target_rad = horizontal_big_yaw_target;
        gimbal_cmd->small_yaw_center_lock = 1;
        CenterSmallYaw(gimbal_cmd);
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->pitch = 0.0f;
        gimbal_cmd->pitch_hold_active = 1;
        gimbal_cmd->burst_feedforward_enabled = 0;
        if (!fold_mode) {
            FinishHorizontalToVertical(gimbal_cmd);
            break;
        }
        if (BigYawNearTarget(horizontal_big_yaw_target, kHorizontalYawFineAlignTolDeg) &&
            SmallYawNearCenter() && BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL) &&
            SmallPitchNearDeg(0.0f)) {
            if (!horizontal_settle_active) {
                horizontal_settle_start_ms = now_ms;
                horizontal_settle_active = 1U;
            } else if (now_ms - horizontal_settle_start_ms >= (float)kHorizontalSettleMs) {
                horizontal_settle_active = 0U;
                fold_seq_start_ms = now_ms;
                fold_seq = FOLD_SEQ_FOLD_TO_PLATFORM;
                gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_HORIZONTAL;
                gimbal_cmd->big_pitch_target_override = 1;
                gimbal_cmd->big_pitch_target_rad = kBigPitchPlatformRad;
            }
        } else {
            horizontal_settle_active = 0U;
            if (now_ms - fold_seq_start_ms >= (float)kHorizontalJointAlignTimeoutMs)
                RetryOrAbortHorizontalEntry(gimbal_cmd, now_ms);
        }
        break;

    case FOLD_SEQ_FOLD_TO_PLATFORM:
        // 阶段2：保持大 Yaw 关节角与小 Pitch 0°，慢折大 Pitch 到高位平台目标 -0.46 rad，
        // 避免直接下发 DOWN_ANGLE 顶死平台导致积分饱和。
        gimbal_cmd->big_yaw_joint_lock = 1;
        gimbal_cmd->big_yaw_joint_target_rad = horizontal_big_yaw_target;
        gimbal_cmd->small_yaw_center_lock = 1;
        CenterSmallYaw(gimbal_cmd);
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_HORIZONTAL;
        gimbal_cmd->big_pitch_target_override = 1;
        gimbal_cmd->big_pitch_target_rad = kBigPitchPlatformRad;
        gimbal_cmd->pitch = 0.0f;
        gimbal_cmd->pitch_hold_active = 1;
        gimbal_cmd->burst_feedforward_enabled = 0;
        if (!fold_mode) {
            EnterFoldUpStage(gimbal_cmd, now_ms);
            break;
        }
        if ((BigPitchNearTarget(kBigPitchPlatformRad, kBigPitchPlatformTolRad) &&
             SmallPitchNearDeg(0.0f)) ||
            (now_ms - fold_seq_start_ms >= (float)kHorizontalPlatformTimeoutMs &&
             robot->gimbal->big_pitch_motor != NULL &&
             robot->gimbal->big_pitch_motor->measure.total_angle < -0.20f &&
             SmallPitchReady())) {
            horizontal_sweep_start_rad = horizontal_big_yaw_target;
            horizontal_big_yaw_sweep_stopped = 0U;
            horizontal_settle_active = 0U;
            fold_seq_start_ms = now_ms;
            fold_seq = FOLD_SEQ_YAW_SWEEP_DROP;
            gimbal_cmd->big_pitch_target_override = 0;
            gimbal_cmd->big_pitch_target_rad = 0.0f;
        } else if (now_ms - fold_seq_start_ms >= (float)kHorizontalPlatformTimeoutMs) {
            RetryOrAbortHorizontalEntry(gimbal_cmd, now_ms);
        }
        break;

    case FOLD_SEQ_YAW_SWEEP_DROP: {
        // 阶段3：大 Pitch 切回 DOWN_ANGLE、小 Pitch 保持 0°，同时大 Yaw 向 IMU 负方向
        // （即电机 total_angle 正方向）慢速寻槽；一旦大 Pitch 落入 DOWN_ANGLE 立即冻结大 Yaw。
        gimbal_cmd->big_yaw_joint_lock = 1;
        gimbal_cmd->small_yaw_center_lock = 1;
        CenterSmallYaw(gimbal_cmd);
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_HORIZONTAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->big_pitch_target_rad = 0.0f;
        gimbal_cmd->pitch = 0.0f;
        gimbal_cmd->pitch_hold_active = 1;
        gimbal_cmd->burst_feedforward_enabled = 0;
        if (!fold_mode) {
            EnterFoldUpStage(gimbal_cmd, now_ms);
            break;
        }

        if (!horizontal_big_yaw_sweep_stopped) {
            if (BigPitchNear(GIMBAL_BIG_PITCH_HORIZONTAL)) {
                const float current_joint = CurrentBigYawJoint();
                horizontal_big_yaw_target = fmaxf(
                    horizontal_sweep_start_rad - 0.05f,
                    fminf(horizontal_sweep_start_rad + kHorizontalBigYawSweepMaxRad,
                          current_joint));
                horizontal_big_yaw_sweep_stopped = 1U;
            } else {
                const float elapsed_s = fmaxf(0.0f, (now_ms - fold_seq_start_ms) * 0.001f);
                const float advance = fminf(kHorizontalBigYawSweepMaxRad,
                                            kHorizontalBigYawSweepRateRadS * elapsed_s);
                horizontal_big_yaw_target = horizontal_sweep_start_rad + advance;
            }
        }
        gimbal_cmd->big_yaw_joint_target_rad = horizontal_big_yaw_target;

        if (HorizontalGimbalAtTarget()) {
            if (!horizontal_settle_active) {
                horizontal_settle_start_ms = now_ms;
                horizontal_settle_active = 1U;
            } else if (now_ms - horizontal_settle_start_ms >= (float)kHorizontalSettleMs) {
                horizontal_settle_active = 0U;
                gimbal_cmd->pitch_hold_active = 0;
                fold_seq = FOLD_SEQ_HORIZONTAL;
            }
        } else {
            horizontal_settle_active = 0U;
            if (now_ms - fold_seq_start_ms >= (float)kHorizontalYawSweepTimeoutMs)
                RetryOrAbortHorizontalEntry(gimbal_cmd, now_ms);
        }
        break;
    }

    case FOLD_SEQ_HORIZONTAL:
        // 稳定水平态：锁大 Yaw 关节角，小 Yaw 回中，大 Pitch 维持 DOWN_ANGLE，小 Pitch 0°。
        gimbal_cmd->big_yaw_joint_lock = 1;
        gimbal_cmd->big_yaw_joint_target_rad = horizontal_big_yaw_target;
        gimbal_cmd->small_yaw_center_lock = 1;
        CenterSmallYaw(gimbal_cmd);
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_HORIZONTAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->big_pitch_target_rad = 0.0f;
        gimbal_cmd->pitch = 0.0f;
        gimbal_cmd->pitch_hold_active = 0;
        if (!fold_mode)
            EnterFoldUpStage(gimbal_cmd, now_ms);
        break;

    case FOLD_SEQ_FOLD_UP:
        // 阶段4：锁大 Yaw 关节不动，大 Pitch 抬回 UP_ANGLE、小 Pitch 保持 0°，到位后释放关节锁。
        gimbal_cmd->big_yaw_joint_lock = 1;
        gimbal_cmd->big_yaw_joint_target_rad = horizontal_big_yaw_target;
        gimbal_cmd->small_yaw_center_lock = 1;
        CenterSmallYaw(gimbal_cmd);
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->big_pitch_target_rad = 0.0f;
        gimbal_cmd->pitch = 0.0f;
        gimbal_cmd->pitch_hold_active = 1;
        gimbal_cmd->burst_feedforward_enabled = 0;
        if ((BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL) && SmallPitchNearDeg(0.0f)) ||
            (now_ms - fold_seq_start_ms >= (float)kFoldUpTimeoutMs)) {
            FinishHorizontalToVertical(gimbal_cmd);
        }
        break;

    case FOLD_SEQ_RETRY_RECOVER:
        gimbal_cmd->big_yaw_joint_lock = 0;
        gimbal_cmd->small_yaw_center_lock = 0;
        gimbal_cmd->yaw = horizontal_hold_yaw_deg;
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->big_pitch_target_rad = 0.0f;
        gimbal_cmd->pitch = 0.0f;
        gimbal_cmd->pitch_hold_active = 1;
        gimbal_cmd->burst_feedforward_enabled = 0;
        if (!fold_mode) {
            if (BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL) && SmallPitchNearDeg(0.0f))
                FinishHorizontalToVertical(gimbal_cmd);
            else if (now_ms - fold_seq_start_ms >= (float)kFoldUpTimeoutMs)
                FinishHorizontalToVertical(gimbal_cmd);
            break;
        }
        if (HorizontalRetryResetPoseReady() ||
            (now_ms - fold_seq_start_ms >= 3000.0f && BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL) &&
             SmallPitchNearDeg(0.0f))) {
            if (horizontal_retry_pending) {
                horizontal_retry_pending = 0U;
                BeginHorizontalAlignAttempt(gimbal_cmd);
            } else {
                gimbal_cmd->pitch_hold_active = 0;
                fold_seq = FOLD_SEQ_ENTRY_FAILED;
            }
        }
        break;

    case FOLD_SEQ_ENTRY_FAILED:
        // 重试耗尽后保持竖直和普通 FOLLOW 对齐，等待本次折叠请求释放。
        gimbal_cmd->big_yaw_joint_lock = 0;
        gimbal_cmd->small_yaw_center_lock = 0;
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->big_pitch_target_override = 0;
        gimbal_cmd->big_pitch_target_rad = 0.0f;
        gimbal_cmd->pitch_hold_active = 0;
        if (!fold_mode)
            FinishHorizontalToVertical(gimbal_cmd);
        break;

    default:
        FinishHorizontalToVertical(gimbal_cmd);
        break;
    }
}

static void ResetYawSmallPriority(void)
{
    yaw_small_priority_active = 0;
    yaw_small_assist_active = 0;
}

// 竖直模式下让小 Yaw 先跟随目标；大 Yaw 保持世界目标，小 Yaw 接近限位后
// 提速补位。大 Yaw 不锁关节角，因此底盘可以只 FOLLOW 大 Yaw。
static void UpdateYawSmallPriority(Gimbal_Ctrl_Cmd_s *gimbal_cmd, uint8_t fold_mode, float dt_s)
{
#if !SENTRY_YAW_SMALL_PRIORITY
    (void)gimbal_cmd;
    (void)fold_mode;
    (void)dt_s;
    ResetYawSmallPriority();
    return;
#else
    if (fold_mode || fold_seq != FOLD_SEQ_VERTICAL) {
        ResetYawSmallPriority();
        return;
    }

    if (!yaw_small_priority_active) {
        yaw_small_priority_active = 1;
        yaw_small_assist_active = 0;
        // 初始目标取当前大 Yaw 的世界贡献，避免使能或进入模式时大 Yaw 先跳一下。
        yaw_small_big_world_target_deg =
            robot->gimbal->big_yaw_virtual_imu.valid
                ? robot->gimbal->big_yaw_virtual_imu.YawTotalAngle
                : gimbal_cmd->yaw;
    }

    const float small_yaw_deg = Delta_Yaw(robot->gimbal);
    if (!yaw_small_assist_active) {
        if (fabsf(small_yaw_deg) > kYawAssistStartDeg)
            yaw_small_assist_active = 1;
    }

    if (yaw_small_assist_active && fabsf(small_yaw_deg) <= kYawAssistStopDeg)
        yaw_small_assist_active = 0;

    // 小 Yaw 优先期间大 Yaw 不再锁关节角，而是保持一个世界目标。这样底盘
    // FOLLOW 旋转时，大 Yaw 世界闭环仍能驱动关节角变化，不会把关节锁死。
    // 只有小 Yaw 超过启动角、进入补位时才让大 Yaw 目标追赶头部目标。
    if (yaw_small_assist_active) {
        const float big_error_deg =
            wrap180(gimbal_cmd->yaw - yaw_small_big_world_target_deg);
        const float max_step_deg = kYawAssistMaxRateRadS * dt_s * RAD_2_DEGREE;
        if (big_error_deg > max_step_deg)
            yaw_small_big_world_target_deg += max_step_deg;
        else if (big_error_deg < -max_step_deg)
            yaw_small_big_world_target_deg -= max_step_deg;
        else
            yaw_small_big_world_target_deg = gimbal_cmd->yaw;
    }

    gimbal_cmd->big_yaw_joint_lock = 0;
    gimbal_cmd->big_yaw_world_target_deg = yaw_small_big_world_target_deg;
    gimbal_cmd->big_yaw_world_target_valid = 1;
#endif
}

/* ---- 扫头 ----
 * 右[上] = 直立档，折叠到位且丢目标后立刻开始扫头
 * （有视觉时：有目标优先跟踪，目标消失 500 ms 后回到扫头）：
 *   大 Yaw：航向目标按真实 dt 单向匀速累加（虚拟 IMU 航向是连续多圈量）；
 *   小 Pitch：绕 12.5° 做正弦点头，目标按 300°/s 靠拢。
 * 扫头期间摩擦轮与拨弹盘强制关闭。只在直立档、折叠结束后生效。
 * 按需求不加大 Yaw 堵转保护：机械被挡住时参考仍会继续累加。 */
typedef struct
{
    uint8_t active;  // 1 = 本周期接管 yaw/pitch
    float yaw_ref;   // 世界航向参考，deg，与 gimbal_cmd->yaw 同域
    float phase;     // 正弦初相，rad
    float t0_ms;     // 本次扫头起始时刻
} SweepState_s;

static SweepState_s sweep;
// 最后一次看到视觉目标的时间，ms；丢目标判据用。
static float vision_last_target_ms;

static float ClampF(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

// 退出扫头：清参考，下次进入重新取相位。
static void SweepAbort(void)
{
    sweep.active = 0;
}

// 改写 gimbal_cmd 的 yaw/pitch 为扫头控制量，其余字段由调用方负责。
static void SweepUpdate(Gimbal_Ctrl_Cmd_s *gimbal_cmd, float dt_s)
{
    const float now_ms = DWT_GetTimeline_ms();

    if (!sweep.active)
    {
        // 以当前指令为起点：gimbal_cmd->yaw 在使能/折叠完成时已是连续的 IMU 航向，
        // pitch 是上一拍被限位夹过的值，两者都不会产生跳变。
        sweep.yaw_ref = gimbal_cmd->yaw;
        // 幅值为 0（关闭点头）时不给除零机会，相位固定 0。
        if (fabsf(17.5f) < 0.001f)
            sweep.phase = 0.0f;
        else
            sweep.phase = asinf(ClampF((gimbal_cmd->pitch - 12.5f) / 17.5f,
                                       -1.0f, 1.0f));
        sweep.t0_ms = now_ms;
        sweep.active = 1;
    }
    else if (fabsf(gimbal_cmd->yaw - sweep.yaw_ref) > 15.0f)
    {
        // 云台重新使能或别的路径改写了航向：跟着走，避免一次大跳。
        sweep.yaw_ref = gimbal_cmd->yaw;
    }

    // 大 Yaw：单向匀速。用 dt 积分而不是每周期固定增量，任务周期变化时转速才不变。
    sweep.yaw_ref += 150.0f * dt_s;
    gimbal_cmd->yaw = sweep.yaw_ref;

    // 小 Pitch：正弦目标 + 限速靠拢。起点取上一拍被限位夹过的指令，
    // 顶到 IMU 限位或小 Pitch 编码器窗口时目标自动停住，不会积累后弹回。
    const float t_s = (now_ms - sweep.t0_ms) * 0.001f;
    const float target = 12.5f + 17.5f * sinf(PI * 4.0f * t_s + sweep.phase);
    const float max_step = 300.0f * dt_s;
    gimbal_cmd->pitch += ClampF(target - gimbal_cmd->pitch, -max_step, max_step);
}

static void RemoteControlSet(void)
{
    Gimbal_Ctrl_Cmd_s *gimbal_cmd = &robot->gimbal->gimbal_ctrl_cmd;
    nav_passage_active = 0;

    // 扫头按真实 dt 积分；首拍或任务被长时间阻塞时按 1 ms 兜底。
    const float now_ms = DWT_GetTimeline_ms();
    static float last_ms;
    float dt_s = (now_ms - last_ms) * 0.001f;
    last_ms = now_ms;
    if (!(dt_s > 0.0f) || dt_s > 0.05f)
        dt_s = 0.001f;

    Shoot_Ctrl_Cmd_s *shoot_cmd = &robot->shoot->shoot_ctrl_cmd;
    *shoot_cmd = (Shoot_Ctrl_Cmd_s){0};

    const uint8_t gimbal_was_off = (gimbal_cmd->gimbal_mode == GIMBAL_POWER_OFF);
    robot->robot_mode = ROBOT_POWER_OFF;
    gimbal_cmd->gimbal_mode = GIMBAL_POWER_OFF;
    if (gimbal_was_off)
    {
        enable_pitch_recovering = 0;
        startup_recenter_active = 0;
        ResetYawSmallPriority();
    }
    gimbal_cmd->burst_feedforward_enabled = 0;          //连发前馈
    gimbal_cmd->pitch_soft_pid = 1;                     //默认软 PID；竖直稳定态会切硬 PID，水平稳定态保持软 PID
    gimbal_cmd->small_yaw_center_lock = 0;              //仅扫头与折叠流程置 1，强制小 Yaw 保持中位
    gimbal_cmd->big_pitch_target_override = 0;
    gimbal_cmd->big_pitch_target_rad = 0.0f;
    gimbal_cmd->big_yaw_joint_lock = 0;
    gimbal_cmd->big_yaw_joint_target_rad = 0.0f;
    gimbal_cmd->big_yaw_joint_vel_ff = 0.0f;
    gimbal_cmd->big_yaw_world_target_deg = 0.0f;
    gimbal_cmd->big_yaw_world_target_valid = 0;
    // 视觉前馈每周期清零，只有视觉跟踪分支会写入，避免退出后残留在云台上。
    gimbal_cmd->yaw_vel_ff = 0.0f;
    gimbal_cmd->pitch_vel_ff = 0.0f;
    gimbal_cmd->yaw_acc_ff = 0.0f;
    gimbal_cmd->pitch_acc_ff = 0.0f;
    VisionSetMode(0);  // 0 = 空闲；实际进入自瞄跟踪时再置 1
    if (robot->rc_data == NULL || !RemoteControlIsOnline())
    {
        ResetFoldWhenDisabled(gimbal_cmd);
        ResetYawSmallPriority();
        SweepAbort();
        return;
    }

    uint8_t left = robot->rc_data[TEMP].rc.switch_left;
    uint8_t right = robot->rc_data[TEMP].rc.switch_right;
    if (switch_is_off(left) || switch_is_off(right))
    {
        ResetFoldWhenDisabled(gimbal_cmd);
        ResetYawSmallPriority();
        SweepAbort();
        return;
    }

    // 过洞协议在左[中]导航档生效。有效释放或离开导航档才允许恢复竖直姿态。
    nav_passage_active = nav_cmd_valid && nav_cmd.passage_flag != NAV_PASSAGE_NORMAL &&
                         switch_is_mid(left) && (switch_is_mid(right) || switch_is_up(right)) &&
                         can_comm_instance != NULL && CANCommHasReceived(can_comm_instance) &&
                         CANCommIsOnline(can_comm_instance);
    if (!switch_is_mid(left) || (nav_cmd_valid && nav_cmd.passage_flag == NAV_PASSAGE_NORMAL))
        nav_passage_fold = 0;
    else if (nav_passage_active)
        nav_passage_fold = 1;


    const uint8_t left_mid = switch_is_mid(left);
    const uint8_t nav_only = nav_passage_fold;
    const uint8_t left_up = switch_is_up(left);
    const uint8_t left_down = switch_is_down(left);
    const uint8_t right_up = switch_is_up(right);
    // 左[下] + 右[上] 才进入水平模式；左[中]/[上] + 右[上] 是扫头/自瞄。
    const uint8_t fold_mode = (left_down && right_up) || nav_passage_fold;
    const uint8_t auto_aim_allowed = (left_mid || left_up) && !nav_passage_fold;

    // 左[上]：摩擦轮开，只接受视觉 fire_flag 开火；左[中]只自瞄/导航，摩擦轮关。
    if (left_up)
    {
        shoot_cmd->shoot_mode = SHOOT_ON;
        shoot_cmd->friction_mode = FRICTION_ON;
        shoot_cmd->friction_speed = FRICTION_SPEED_MID_APS;
        shoot_cmd->load_mode = LOAD_STOP;
        robot->robot_mode = ROBOT_POWER_ON;
    }
    else if (left_mid)
    {
        shoot_cmd->shoot_mode = SHOOT_OFF;
        shoot_cmd->friction_mode = FRICTION_OFF;
        shoot_cmd->load_mode = LOAD_STOP;
        robot->robot_mode = ROBOT_POWER_ON;
    }
    else
    {
        shoot_cmd->shoot_mode = SHOOT_OFF;
        shoot_cmd->friction_mode = FRICTION_OFF;
        shoot_cmd->load_mode = LOAD_STOP;
    }
    // 右[下] = 整车急停：云台断能，发射也一起关（左拨杆不再起作用）；
    // 右[中]/右[上] 都使能云台。
    if (!(switch_is_mid(right) || switch_is_up(right)))
    {
        // 发射相关的写操作在前面的左拨杆分支里做过，这里必须显式覆盖回全关，
        // 否则 左[中]/左[上] + 右[下] 会出现"车停着、摩擦轮还在转/拨盘还在打"。
        shoot_cmd->shoot_mode = SHOOT_OFF;
        shoot_cmd->friction_mode = FRICTION_OFF;
        shoot_cmd->load_mode = LOAD_STOP;
        ResetFoldWhenDisabled(gimbal_cmd);
        ResetYawSmallPriority();
        SweepAbort();
        return;
    }

    // 视觉目标状态：任一字段非零即认为有目标；丢目标计时供扫头判据使用。
    const uint8_t has_target = HasVisionTarget(vision_recv_data);
    if (has_target)
        vision_last_target_ms = now_ms;

    robot->robot_mode = ROBOT_POWER_ON;
    gimbal_cmd->gimbal_mode = GIMBAL_ON;

    // 进入/退出水平过洞的 4 阶段顺序控制；稳定后由底盘控车旋转。
    UpdateFoldSequence(gimbal_cmd, fold_mode);
    UpdateYawSmallPriority(gimbal_cmd, fold_mode, dt_s);
    const uint8_t fold_seq_active = (fold_seq != FOLD_SEQ_VERTICAL);
    const uint8_t gimbal_yaw_remote_locked =
        fold_seq_active || enable_pitch_recovering || startup_recenter_active;
    const uint8_t gimbal_pitch_remote_locked =
        nav_only || fold_mode || fold_seq_active;

    // 航向目标为连续角（deg），虚拟 IMU 模式下供大小 Yaw 共用。
    // 视觉跟踪与扫头会整体覆盖它；水平进入/折叠/恢复期间禁止大 Yaw 遥控。
    // 左[中]导航屏蔽右摇杆输入；水平档（左[下]+右[上]）把水平轴交给底盘直接控车旋转，不再改云台 Yaw。
    const uint8_t right_stick_yaw_ignored = nav_only || fold_mode;
    if (!gimbal_yaw_remote_locked && !right_stick_yaw_ignored &&
        fabsf((float)robot->rc_data[TEMP].rc.rocker_r_) > REMOTE_YAW_DEADBAND)
        gimbal_cmd->yaw += REMOTE_YAW_DIRECTION * 0.0004f * (float)robot->rc_data[TEMP].rc.rocker_r_;

    gimbal_cmd->burst_feedforward_enabled = shoot_cmd->load_mode == LOAD_BURSTFIRE;
    if (fold_seq_active)
        gimbal_cmd->burst_feedforward_enabled = 0;

    const uint8_t fold_ready = (fold_seq == FOLD_SEQ_VERTICAL);

    // ---- 自瞄放行：大 Pitch 实测竖直 + 小 Pitch 回平视到位 ----
    // 大 Pitch 到位用实测（BigPitchNear）而不是只看状态：
    //   - 折上超时后状态也会回到 VERTICAL，只有实测竖直才说明真的到位；
    //   - 上电时状态初值是 VERTICAL，实测可避免大 Pitch 还在水平就放行。
    // 小 Pitch 到位只在“进入自瞄前”要求（用锁存）：跟踪开始后它会被视觉目标带着走，
    // 不能每周期都要求它在 0°；折叠/水平档/失能时 fold_ready 为假，锁存清零重新等。
    const uint8_t big_pitch_vertical = fold_ready && BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL);
    if (!fold_ready)
        aim_small_settled = 0;
    else if (SmallPitchNearDeg(0.0f))
        aim_small_settled = 1;
    const uint8_t aim_ready = big_pitch_vertical && aim_small_settled;

    // 使能首拍记录回位等待；水平折叠/进入折叠时不等待竖直回位。
    // 重新使能后，只要不是主动进入水平模式，就应等待 Pitch 回位；
    // 不能用 fold_ready 作为前提，否则失能时大 Pitch 已在水平侧时会直接跳过 WAIT_PITCH。
    const uint8_t startup_vertical = !fold_mode && (fold_seq == FOLD_SEQ_VERTICAL || fold_seq == FOLD_SEQ_FOLD_UP);
    if (gimbal_was_off && gimbal_cmd->gimbal_mode != GIMBAL_POWER_OFF) {
        enable_pitch_recovering = startup_vertical ? 1U : 0U;
        startup_recenter_active = startup_vertical ? 1U : 0U;
        if (startup_recenter_active)
            startup_recenter_start_ms = now_ms;
    }
    if (enable_pitch_recovering &&
        (fold_mode ||
         (fold_ready && BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL) && SmallPitchNearDeg(0.0f))))
        enable_pitch_recovering = 0;
    if (startup_recenter_active) {
        if (!startup_vertical) {
            startup_recenter_active = 0;
        } else if (enable_pitch_recovering) {
            startup_recenter_start_ms = now_ms;
        } else {
            // Pitch 已经回位，再开始让底盘 Follow；大 Yaw 到 YAW_ALIGN_ANGLE 后退出。
            // 超时防止底盘被挡住时一直旋转。
            if (BigYawNearYawAlign() || (now_ms - startup_recenter_start_ms) > 5000.0f)
                startup_recenter_active = 0;
        }
    }

    // 视觉跟踪：当前模式的导航档/折叠档不接管。
    const uint8_t startup_yaw_align_active = enable_pitch_recovering || startup_recenter_active;
    const uint8_t vision_track =
        fold_ready && !fold_mode && !startup_yaw_align_active &&
        auto_aim_allowed && has_target && aim_ready;
    // 扫头：非折叠状态下右[上]、竖直到位且连续 500 ms 无目标；
    // 左[中]/左[上]均可，左[下]+右[上]属于水平折叠。
    const uint8_t want_sweep =
        fold_ready && !fold_mode && switch_is_up(right) && !has_target &&
        !startup_yaw_align_active &&
        (now_ms - vision_last_target_ms >= 500.0f);

    if (vision_track)
    {
        SweepAbort();
        // 视觉发的是绝对角。yaw 要用 wrap180 折算到"离当前指令最近"的连续角：
        // gimbal_four_axis 没有 gimbal_standard 里那条指令 unwrap（gimbal.c:90），
        // 直接赋 0~360 的回绕值会让大 Yaw 反向跨圈。
        const float cur_yaw = gimbal_cmd->yaw;
        gimbal_cmd->yaw = cur_yaw + wrap180(vision_recv_data->gimbal_receive.yaw - cur_yaw);
        gimbal_cmd->pitch = vision_recv_data->gimbal_receive.pitch;
        // 视觉速度/加速度前馈（沿用步兵分支 f66d0ca 的语义）：
        //   速度 度/秒 → rad/s；加速度乘增益直接得到力矩，增益为 0 时等于关闭。
        gimbal_cmd->yaw_vel_ff = robot->gimbal->vision_feedforward.vel_ff_yaw * vision_recv_data->gimbal_vel.yaw_vel * DEGREE_2_RAD;
        gimbal_cmd->pitch_vel_ff = robot->gimbal->vision_feedforward.vel_ff_pitch * vision_recv_data->gimbal_vel.pitch_vel * DEGREE_2_RAD;
        gimbal_cmd->yaw_acc_ff = robot->gimbal->vision_feedforward.acc_ff_yaw * vision_recv_data->gimbal_acc.yaw_acc;
        gimbal_cmd->pitch_acc_ff = robot->gimbal->vision_feedforward.acc_ff_pitch * vision_recv_data->gimbal_acc.pitch_acc;
        VisionSetMode(1);  // 1 = 自瞄（发给视觉的电控工作模式）
        // 四轴没有视觉专用控制路径，这里只是语义标签（GimbalTask 只认 POWER_OFF）。
        gimbal_cmd->gimbal_mode = GIMBAL_VISION;

        // 左[上]武装时才接受视觉 fire_flag；左[中]只看不打。
        if (left_up && vision_recv_data->shoot_receive.fire_flag == 1)
        {
            shoot_cmd->load_mode = LOAD_BURSTFIRE;
            shoot_cmd->load_period_ms = LOADER_STEP_PERIOD_UP_MS;
            // 拨弹盘由 Shoot 组件在摩擦轮稳定后才真正启动；云台连发前馈也受同一稳定判据约束。
            gimbal_cmd->burst_feedforward_enabled = ShootFrictionReady(robot->shoot);
        }
        else
        {
            shoot_cmd->load_mode = LOAD_STOP;
            gimbal_cmd->burst_feedforward_enabled = 0;
        }

    }
    else if (want_sweep)
    {
        // 扫头：接管 yaw/pitch，停止拨弹。左[上]保持摩擦轮开启（omni_gimbal 逻辑）。
        gimbal_cmd->burst_feedforward_enabled = 0;
        shoot_cmd->load_mode = LOAD_STOP;
        if (!left_up)
        {
            shoot_cmd->shoot_mode = SHOOT_OFF;
            shoot_cmd->friction_mode = FRICTION_OFF;
        }
        SweepUpdate(gimbal_cmd, dt_s);
        // 扫头不用小 Yaw 优先分配：小 Yaw 锁在中位，大 Yaw 独立跟踪扫头航向。
        // 有目标后本分支不再进入，下一周期恢复小 Yaw 优先。
        gimbal_cmd->small_yaw_center_lock = 1;
        gimbal_cmd->big_yaw_joint_lock = 0;
        gimbal_cmd->big_yaw_world_target_deg = sweep.yaw_ref;
        gimbal_cmd->big_yaw_world_target_valid = 1;
        ResetYawSmallPriority();
    }
    else
    {
        // 手动：折叠完成后俯仰摇杆才生效。
        SweepAbort();
        if (!gimbal_pitch_remote_locked && !gimbal_cmd->pitch_hold_active &&
            fabsf((float)robot->rc_data[TEMP].rc.rocker_r1) > REMOTE_PITCH_DEADBAND)
            gimbal_cmd->pitch += REMOTE_PITCH_DIRECTION * 0.0003f * (float)robot->rc_data[TEMP].rc.rocker_r1;
    }

    // 双 PID 选择：折叠/让位切换过程与水平稳定态使用软 PID；竖直、连发稳定态切回硬 PID。
    gimbal_cmd->pitch_soft_pid =
        (gimbal_cmd->pitch_hold_active ||
         fold_seq == FOLD_SEQ_HORIZONTAL ||
         fold_seq == FOLD_SEQ_FOLD_TO_PLATFORM ||
         fold_seq == FOLD_SEQ_YAW_SWEEP_DROP ||
         fold_seq == FOLD_SEQ_FOLD_UP)
            ? 1
            : 0;
}

static void FillNavCmd(float *vx, float *vy, float *wz, uint8_t *valid,
                       uint8_t *passage_flag, float *passage_yaw_delta)
{
    *valid = nav_cmd_valid;
    *vx = *valid ? nav_cmd.speed_vector.vx : 0.0f;
    *vy = *valid ? nav_cmd.speed_vector.vy : 0.0f;
    *wz = *valid ? nav_cmd.speed_vector.wz : 0.0f;
    *passage_flag = nav_passage_active ? nav_cmd.passage_flag : NAV_PASSAGE_NORMAL;
    *passage_yaw_delta = nav_passage_active ? nav_cmd.yaw_delta : 0.0f;
}

// 底盘板已经把融合速度旋转到云台系，导航 0x0010 直接使用该反馈。
static void FillNavSpeedFeedback(void)
{
    if (chassis_rx == NULL || can_comm_instance == NULL || !CANCommIsOnline(can_comm_instance) ||
        chassis_rx->chassis_speed_valid == 0u)
    {
        nav_send_data.vx = 0.0f;
        nav_send_data.vy = 0.0f;
        nav_send_data.wz = 0.0f;
        return;
    }

    nav_send_data.vx = (float)chassis_rx->chassis_vx_mm_s * 0.001f;
    nav_send_data.vy = (float)chassis_rx->chassis_vy_mm_s * 0.001f;
    nav_send_data.wz = (float)chassis_rx->chassis_wz_mrad_s * 0.001f;
}

static void FillNavAttitude(void)
{
    nav_send_data.yaw = 0.0f;
    if (chassis_rx != NULL && can_comm_instance != NULL)
    {
        // 角度和有效位来自同一包；与自转补偿共用整包到达时间，不依赖速度观测器有效位。
        taskENTER_CRITICAL();
        if (CANCommHasReceived(can_comm_instance) && CANCommIsOnline(can_comm_instance) &&
            chassis_feedback_received &&
            (uint32_t)(HAL_GetTick() - last_chassis_feedback_ms) <= CHASSIS_SPIN_FEEDBACK_TIMEOUT_MS &&
            chassis_rx->chassis_yaw_valid == 1U &&
            chassis_rx->chassis_to_gimbal_yaw_x100 >= -18000 &&
            chassis_rx->chassis_to_gimbal_yaw_x100 <= 18000)
            nav_send_data.yaw = (float)chassis_rx->chassis_to_gimbal_yaw_x100 * 0.01f;
        taskEXIT_CRITICAL();
    }
    nav_send_data.gimbal_gyro_wz = 0.0f;
    if (robot->gimbal == NULL)
        return;
    if (robot->gimbal->gimbal_IMU_data != NULL)
        nav_send_data.gimbal_gyro_wz = robot->gimbal->gimbal_IMU_data->Gyro[2];
}

static void __attribute__((optimize("no-finite-math-only"))) FillNavPassageFeedback(void)
{
    nav_send_data.passage_flag = NAV_PASSAGE_IDLE;
    if (!nav_passage_active || robot->gimbal->gimbal_ctrl_cmd.gimbal_mode == GIMBAL_POWER_OFF)
        return;
    nav_send_data.passage_flag = NAV_PASSAGE_BUSY;
    uint8_t chassis_flag = NAV_PASSAGE_IDLE;
    taskENTER_CRITICAL();
    if (chassis_rx != NULL && CANCommHasReceived(can_comm_instance) && CANCommIsOnline(can_comm_instance) &&
        chassis_feedback_received &&
        (uint32_t)(HAL_GetTick() - last_chassis_feedback_ms) <= CHASSIS_SPIN_FEEDBACK_TIMEOUT_MS)
        chassis_flag = chassis_rx->passage_flag;
    taskEXIT_CRITICAL();
    if (chassis_flag != NAV_PASSAGE_ALIGNED)
        return;
    // ALIGNED 只表示底盘自己的导航航向已对齐；READY 才表示四轴过洞姿态都已到位。
    nav_send_data.passage_flag = NAV_PASSAGE_ALIGNED;
    if (fold_seq == FOLD_SEQ_HORIZONTAL && HorizontalGimbalAtTarget())
        nav_send_data.passage_flag = NAV_PASSAGE_READY;
}

/**
 * @brief 双板通信发送：远端 24 字节布局后追加导航/过洞数据，当前总长 45 字节。
 *        [0..7] 左右摇杆与拨轮，[8..9] 大 Yaw 角度 0~360°，[10] 右拨杆。
 */
static void BoardCommSend(void)
{
    // RobotTask 约 1kHz，这里按 BOARD_COMM_PERIOD_MS 门控到约 100Hz；
    // 当前 45B 载荷加协议头尾共拆 7 个 CAN 帧。
    static float last_ms = -BOARD_COMM_PERIOD_MS;
    float now_ms = DWT_GetTimeline_ms();
    if (now_ms - last_ms < BOARD_COMM_PERIOD_MS)
        return;
    last_ms = now_ms;

    if (can_comm_instance == NULL || robot->rc_data == NULL || robot->gimbal == NULL)
        return;

    RC_ctrl_t *rc = &robot->rc_data[TEMP];

    transmit_data.value = (int16_t)rc->rc.rocker_l_;
    board_can_comm_data.tx_buff[0] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[1] = transmit_data.bytes[1];

    transmit_data.value = (int16_t)rc->rc.rocker_l1;
    board_can_comm_data.tx_buff[2] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[3] = transmit_data.bytes[1];

    // 左[中]导航屏蔽右摇杆，不把水平轴下发给底盘；左[下]+右[上]水平档下底盘用它直接控车旋转；
    // 左[下]竖直手动档仍由云台自己用于 Yaw，底盘不会采用这个字段。
    transmit_data.value = switch_is_mid(rc->rc.switch_left) ? 0 : (int16_t)rc->rc.rocker_r_;
    board_can_comm_data.tx_buff[4] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[5] = transmit_data.bytes[1];

    transmit_data.value = (int16_t)rc->rc.dial;
    board_can_comm_data.tx_buff[6] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[7] = transmit_data.bytes[1];

    // 四轴没有 yaw_motor（GM6020 单圈）字段，改用大 Yaw 累计角并归一化到 0~360°。
    float yaw_deg = 0.0f;
    if (robot->gimbal->big_yaw_motor != NULL)
    {
        yaw_deg = robot->gimbal->big_yaw_motor->measure.total_angle * RAD_2_DEGREE;
        yaw_deg = fmodf(yaw_deg, 360.0f);
        if (yaw_deg < 0.0f)
            yaw_deg += 360.0f;
    }
    transmit_data.value = (int16_t)yaw_deg;
    board_can_comm_data.tx_buff[8] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[9] = transmit_data.bytes[1];

    board_can_comm_data.tx_buff[10] = rc->rc.switch_right;

    // 云台头部 Yaw 角速度（rad/s → 0.01 rad/s），供底盘跟随环做前馈。
    float yaw_rate_100 = robot->gimbal->gimbal_IMU_data->Gyro[2] * 100.0f;
    yaw_rate_100 = fmaxf(-32767.0f, fminf(32767.0f, yaw_rate_100));
    transmit_data.value = (int16_t)yaw_rate_100;
    board_can_comm_data.tx_buff[12] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[13] = transmit_data.bytes[1];

    // 小 Yaw 相对中位的偏角 δ（0.1°）。底盘把 [8..9] 的大 Yaw 角加上它，才是"头部相对底盘"
    // 的真实朝向：只跟大 Yaw 时，小 Yaw 偏出去的那一段底盘看不见；大 Yaw 被限位或堵转冻住时
    // 底盘更是完全没有输入（历史上 Kp 就是因此被挂 0 的）。
    // 小 Yaw 离线时保持 0，让底盘退回"只跟大 Yaw"的旧行为。
    float small_yaw_delta_x10 = 0.0f;
    if (robot->gimbal->small_yaw_motor != NULL &&
        DaemonIsOnline(robot->gimbal->small_yaw_motor->daemon)) {
        small_yaw_delta_x10 = Delta_Yaw(robot->gimbal) * 10.0f;
        small_yaw_delta_x10 = fmaxf(-32767.0f, fminf(32767.0f, small_yaw_delta_x10));
    }
    transmit_data.value = (int16_t)small_yaw_delta_x10;
    board_can_comm_data.tx_buff[14] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[15] = transmit_data.bytes[1];

    // [16] 原锁大 Yaw 标志，现为保留字节，固定填 0。
    board_can_comm_data.tx_buff[16] = 0;

    memcpy(&send_data.remote, board_can_comm_data.tx_buff, sizeof(send_data.remote));
    send_data.switch_left = rc->rc.switch_left;
    send_data.rc_online = RemoteControlIsOnline();
    send_data.remote.reserved[0] = nav_cmd_seq;
    FillNavCmd(&send_data.nav_vx, &send_data.nav_vy, &send_data.nav_wz, &send_data.nav_valid,
               &send_data.passage_flag, &send_data.passage_yaw_delta);
    // 按阶段控制底盘 FOLLOW：预对齐发 ALIGN、重试/失败发 RECENTER、折叠过渡禁用 FOLLOW、水平态发 HORIZONTAL。
    if (enable_pitch_recovering)
        send_data.follow_flags = SENTRY_FOLLOW_FLAG_WAIT_PITCH;
    else if (startup_recenter_active || fold_seq == FOLD_SEQ_RETRY_RECOVER ||
             fold_seq == FOLD_SEQ_ENTRY_FAILED)
        send_data.follow_flags = SENTRY_FOLLOW_FLAG_RECENTER;
    else if (fold_seq == FOLD_SEQ_ALIGN_CHASSIS)
        send_data.follow_flags = SENTRY_FOLLOW_FLAG_ALIGN;
    else if (fold_seq == FOLD_SEQ_HORIZONTAL)
        send_data.follow_flags = SENTRY_FOLLOW_FLAG_HORIZONTAL;
    else if (fold_seq != FOLD_SEQ_VERTICAL)
        send_data.follow_flags = SENTRY_FOLLOW_FLAG_DISABLED;
    else
        send_data.follow_flags = 0U;
    CANCommSend(can_comm_instance, (uint8_t *)&send_data);
}

/**
 * @brief 角度高速报文：只发"大 Yaw 关节角 + 小 Yaw 偏角"，500 Hz（BOARD_ANGLE_PERIOD_MS）。
 *
 * 底盘算 offset_angle 只依赖这两个量，单独走一帧 4 字节的报文可以把延时从
 * 主报文的 10 ms 压到 2 ms；主报文仍按原周期发送，高速报文掉线时底盘退回用主报文。
 * 角度统一用 0.1° 量化（主报文是 1°），顺带把量化噪声也降下来。
 */
static void AngleBoardCommSend(void)
{
    static float last_ms = -BOARD_ANGLE_PERIOD_MS;
    if (angle_comm_instance == NULL || robot->gimbal == NULL)
        return;

    const float now_ms = DWT_GetTimeline_ms();
    if (now_ms - last_ms < BOARD_ANGLE_PERIOD_MS)
        return;
    last_ms = now_ms;

    float yaw_deg = 0.0f;
    if (robot->gimbal->big_yaw_motor != NULL)
    {
        yaw_deg = robot->gimbal->big_yaw_motor->measure.total_angle * RAD_2_DEGREE;
        yaw_deg = fmodf(yaw_deg, 360.0f);
        if (yaw_deg < 0.0f)
            yaw_deg += 360.0f;
    }

    float delta_x10 = 0.0f;
    if (robot->gimbal->small_yaw_motor != NULL &&
        DaemonIsOnline(robot->gimbal->small_yaw_motor->daemon))
    {
        delta_x10 = Delta_Yaw(robot->gimbal) * 10.0f;
        delta_x10 = fmaxf(-32767.0f, fminf(32767.0f, delta_x10));
    }

    GimbalAngleFast_s fast;
    fast.gimbal_yaw_angle_x10 = (uint16_t)(yaw_deg * 10.0f + 0.5f);
    fast.small_yaw_delta_x10 = (int16_t)delta_x10;
    CANCommSend(angle_comm_instance, (uint8_t *)&fast);
}

void RobotInit(void)
{
    robot->robot_mode = ROBOT_POWER_OFF;
    // DM-MC02 上 UART5 改作 DBUS 遥控接收：100000、8 位数据 + 偶校验。
    huart5.Init.BaudRate = 100000;
    huart5.Init.WordLength = UART_WORDLENGTH_9B;
    huart5.Init.Parity = UART_PARITY_EVEN;
    huart5.Init.StopBits = UART_STOPBITS_1;
    if (HAL_UART_Init(&huart5) != HAL_OK)
        Error_Handler();
    robot->rc_data = RemoteControlInit(&huart5);
    robot->gimbal = GimbalInit(&gimbal_init_config);
    robot->shoot = ShootInit(&shoot_init_config);
    // 视觉通信走 USB(CDC)；INS_Init 内部有幂等保护，与 GimbalInit 共用同一个 IMU 实例。
    robot->vision_recv_data = VisionInit(&gimbal_init_config.imu_init_config);
    vision_recv_data = robot->vision_recv_data;
    can_comm_instance = CANCommInit(&comm_config);
    angle_comm_instance = CANCommInit(&angle_comm_config);
    // 反向报文（底盘 -> 云台）：目前只用到底盘自转角速度，供大 Yaw 小陀螺补偿。
    chassis_rx = (const ChassisToGimbal_s *)CANCommGet(can_comm_instance);
    // VOFA 暂不启用；需要时取消下面注释（huart1 当前空闲）。
    // VofaInit();
    // H723 UART7（PE7 RX、PE8 TX，115200 8N1）接收导航速度，由 BoardCommSend 转发。
    robot->navigator_data = navigator_init(&huart7);
    memset(&nav_send_data, 0, sizeof(nav_send_data));
    memset(&nav_referee, 0, sizeof(nav_referee));
}

static void UpdateChassisSpinFeedback(void)
{
    const uint32_t now_ms = HAL_GetTick();
    Gimbal_Ctrl_Cmd_s *cmd = &robot->gimbal->gimbal_ctrl_cmd;
    cmd->chassis_rotate_wz = 0.0f;
    cmd->chassis_rotate_wz_valid = 0;
    if (chassis_rx == NULL || can_comm_instance == NULL)
        return;

    // CAN 回调整包更新缓冲，短临界区保证有效位与角速度来自同一包。
    int16_t wz_mrad_s;
    uint8_t valid;
    taskENTER_CRITICAL();
    if (can_comm_instance->update_flag)
    {
        CANCommGet(can_comm_instance); // 消费新包标志；其他接收者仍使用原有稳定缓冲区指针。
        last_chassis_feedback_ms = now_ms;
        chassis_feedback_received = 1;
    }
    valid = CANCommHasReceived(can_comm_instance) && CANCommIsOnline(can_comm_instance) &&
            chassis_rx->chassis_speed_valid == 1u && chassis_feedback_received &&
            (uint32_t)(now_ms - last_chassis_feedback_ms) <= CHASSIS_SPIN_FEEDBACK_TIMEOUT_MS;
    wz_mrad_s = chassis_rx->chassis_wz_mrad_s;
    taskEXIT_CRITICAL();
    if (!valid)
        return;

    // 使用已存在的实测融合角速度字段：1 LSB = 0.001 rad/s，俯视逆时针为正。
    // 不读取旧舵轮字段 chassis_yaw_rate，也不使用遥控/导航的目标 wz 代替实际转速。
    cmd->chassis_rotate_wz = (float)wz_mrad_s * 0.001f;
    cmd->chassis_rotate_wz_valid = 1;
}

static void NotifyDualBoardCommLost(void)
{
    static uint8_t lost_notified;
    if (can_comm_instance == NULL)
        return;

    // 上电等待原有守护超时；恢复后重新允许下一次掉线报警。
    if (CANCommIsOnline(can_comm_instance))
    {
        if (CANCommHasReceived(can_comm_instance))
            lost_notified = 0U;
        return;
    }
    // 入队成功后才锁存，避免蜂鸣器未就绪或队列满时漏报。
    if (!lost_notified && BuzzerNotify(BUZZER_PATTERN_COMM_LOST, NULL) == BUZZER_OK)
        lost_notified = 1U;
}

void RobotCMDTask(void)
{
    taskENTER_CRITICAL();
    nav_cmd_valid = NavigatorGetCmd(&nav_cmd);
    nav_cmd_seq = robot->navigator_data != NULL ? robot->navigator_data->seq : 0;
    taskEXIT_CRITICAL();
    NotifyDualBoardCommLost();
    UpdateChassisSpinFeedback();
    RemoteControlSet();
}

void RobotTask(void)
{
    VisionSend();  // 每周期把姿态/弹速发给视觉，视觉据此算目标绝对角
    RobotCMDTask();
    GimbalTask();
    ShootTask();
    FillNavSpeedFeedback();
    FillNavAttitude();
    FillNavPassageFeedback();
    if (chassis_rx != NULL && CANCommIsOnline(can_comm_instance))
        nav_referee.GameRobotState.robot_id = chassis_rx->robot_id;
    navigator_send(&huart7, &nav_referee, &nav_send_data);
    BoardCommSend();
    AngleBoardCommSend();
    // VofaTick();
}

RobotInstance *RobotGet(void)
{
    return robot;
}
