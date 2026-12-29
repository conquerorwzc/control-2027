#include "robot.h"

#include <math.h>

#include "bsp_dwt.h"
#include "bsp_log.h"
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
static Int16ToBytes transmit_data;
// 视觉上位机下发的目标角（绝对角）与开火标志；视觉离线/未接线时保持全零。
static Vision_Receive_s *vision_recv_data = NULL;

/* ---- 键鼠控制 ----
 * F 切换键鼠模式；进入后遥控左右摇杆和拨轮不参与控制，左右拨杆仍负责云台使能、
 * 折叠和摩擦轮等安全职责。
 * DR16 的 mouse.x/y 是协议里的“移动速度”，每帧更新后保持到下一帧；这里按控制周期
 * 的 dt 积分成 yaw/pitch 目标角。灵敏度 K 的单位是 (deg/s) / 鼠标速度单位。
 * 初值取老 MouseKeySet 的 0.007/0.003 每周期系数在约 1 kHz 控制环下的等效值。
 * 底盘只认 [-660, 660] 的虚拟摇杆，C 档只改这个虚拟摇杆的幅度，真正的缩放仍由
 * 底盘板的死区、90 倍率和轮速限幅完成。 */
static const float kKeyMouseYawSens = 7.0f;
static const float kKeyMousePitchSens = 3.0f;
#define KEYMOUSE_STICK_MAX 660.0f
static const float kKeyMouseSpeedLevels[] = {0.25f, 0.50f, 0.75f, 1.00f};
#define KEYMOUSE_SPEED_LEVEL_DEFAULT 1U  // 50%，C 键按档位表循环
#define KEYMOUSE_SPEED_LEVEL_NUM (sizeof(kKeyMouseSpeedLevels) / sizeof(kKeyMouseSpeedLevels[0]))
// 单次积分最多用 10 ms，避免调试暂停/任务卡顿后把一帧速度积分成很大的角度跳变。
static const float kKeyMouseMaxDt = 0.01f;

static uint8_t key_mouse_mode;
static uint8_t key_mouse_speed_level = KEYMOUSE_SPEED_LEVEL_DEFAULT;
static uint16_t key_mouse_key_last;
static uint32_t key_mouse_dt_cnt;

/* 视觉目标是否有效：任一字段非零即认为有目标。
 * 上位机丢目标时应主动发全零帧——recv_data 在帧之间保持旧值，模块里没有超时清零。 */
static uint8_t HasVisionTarget(const Vision_Receive_s *data)
{
    if (data == NULL)
        return 0;
    return (data->gimbal_receive.pitch != 0) || (data->gimbal_receive.yaw != 0) ||
           (data->shoot_receive.fire_flag != 0);
}

// 左拨杆短按单发、长按连发：沿用 gimbal_test 等旧机器人的 trigger_time 思路，阈值 0.5 s。
// shoot_dm_single 收到 LOAD_STOP 会立即停机，所以松手后继续保持单发命令 800 ms，
// 保证这一颗推完；保持时间小于单发周期 1000 ms，不会自动补第二颗。
static const float kLoaderBurstHoldMs = 500.0f;
static const float kLoaderSingleHoldMs = 800.0f;
static float loader_up_start_ms;
static float loader_single_hold_until_ms;
static uint8_t loader_manual_last;
static uint8_t loader_trigger_block;

// 失能/急停后清除计时，重新按上时视为新的短按。
static void ResetLoaderTrigger(float now_ms)
{
    loader_manual_last = 0;
    loader_trigger_block = 0;
    loader_up_start_ms = now_ms;
    loader_single_hold_until_ms = now_ms;
}

// ---- 2027 规则 5.1.3 射击热量保护 ----
// 热量 Q1、上限 Q0 由底盘板经 ChassisToGimbal_s 转发（底盘板接裁判系统 0x0201/0x0202）。
// 超限/永久锁定状态只在观察到对应裁判数据时置位，掉线后仍保持锁存，避免重新连上时误开火。
#ifndef HEAT_CONTROL_MODE
#error "HEAT_CONTROL_MODE must be defined in robot_config.h"
#endif
#if (HEAT_CONTROL_MODE != HEAT_CONTROL_DISABLE) && (HEAT_CONTROL_MODE != HEAT_CONTROL_REFEREE)
#error "HEAT_CONTROL_MODE must be HEAT_CONTROL_DISABLE or HEAT_CONTROL_REFEREE"
#endif

#if HEAT_CONTROL_MODE == HEAT_CONTROL_REFEREE
static uint8_t heat_overheat_latched;   // Q1 > Q0：锁定到 Q1 归零
static uint8_t heat_permanent_latched;  // Q1 >= Q2：本局永久锁定

static void BlockLoader(Shoot_Ctrl_Cmd_s *shoot_cmd, Gimbal_Ctrl_Cmd_s *gimbal_cmd, float now_ms)
{
    if (shoot_cmd->load_mode != LOAD_STOP)
    {
        shoot_cmd->load_mode = LOAD_STOP;
        // 取消短按松手后的保持段，冷却完成后不补发这一颗。
        loader_single_hold_until_ms = now_ms;
    }
    gimbal_cmd->burst_feedforward_enabled = 0;
}

// 所有发射路径（遥控单发/连发、视觉自瞄连发）最后统一过闸。
static void ApplyHeatLimit(Shoot_Ctrl_Cmd_s *shoot_cmd, Gimbal_Ctrl_Cmd_s *gimbal_cmd, float now_ms)
{
    const uint8_t referee_valid =
        (chassis_rx != NULL) && CANCommIsOnline(can_comm_instance) &&
        (chassis_rx->referee_valid != 0U) && (chassis_rx->heat_limit > 0U);
    if (!referee_valid)
    {
        // 裁判系统未接/掉线：保持原有台架行为；但已经触发的锁存不能因掉线解除。
        if (heat_permanent_latched || heat_overheat_latched)
            BlockLoader(shoot_cmd, gimbal_cmd, now_ms);
        return;
    }

    const uint32_t heat = chassis_rx->shooter_heat;
    const uint32_t limit = chassis_rx->heat_limit;

    if (heat >= limit + HEAT_Q2_OFFSET_17MM)
    {
        if (!heat_permanent_latched)
        {
            heat_permanent_latched = 1;
            LOGERROR("[heat] Q1=%u >= Q2=%u, launcher permanently locked", (unsigned)heat,
                     (unsigned)(limit + HEAT_Q2_OFFSET_17MM));
        }
    }
    if (heat > limit)
    {
        if (!heat_overheat_latched)
        {
            heat_overheat_latched = 1;
            LOGWARNING("[heat] Q1=%u > Q0=%u, stop firing until heat reaches 0", (unsigned)heat,
                       (unsigned)limit);
        }
    }
    else if (heat == 0U && heat_overheat_latched)
    {
        heat_overheat_latched = 0;
        LOGWARNING("[heat] Q1=0, overheat lock cleared");
    }

    if (heat_permanent_latched || heat_overheat_latched)
    {
        BlockLoader(shoot_cmd, gimbal_cmd, now_ms);
        return;
    }
    if (shoot_cmd->load_mode == LOAD_STOP)
        return;

    // 余量按当前拨弹周期折算：覆盖从停火到裁判热量回传稳定的在途弹，
    // 再限制为不超过 (Q0/10 - 1) 发，保证低上限（冷却优先 L1 为 40）时仍能发射。
    uint32_t period_ms = shoot_cmd->load_period_ms;
    if (period_ms == 0U)
        period_ms = 1U;
    uint32_t margin_shots =
        (HEAT_REACTION_TIME_MS + period_ms - 1U) / period_ms + 1U;
    const uint32_t capacity_shots = limit / HEAT_SHOT_COST_17MM;
    const uint32_t max_margin_shots = capacity_shots > 1U ? capacity_shots - 1U : 1U;
    if (margin_shots > max_margin_shots)
        margin_shots = max_margin_shots;
    if (heat + margin_shots * HEAT_SHOT_COST_17MM > limit)
        BlockLoader(shoot_cmd, gimbal_cmd, now_ms);
}
#endif  // HEAT_CONTROL_MODE == HEAT_CONTROL_REFEREE

static void ResetKeyMouseMode(void)
{
    key_mouse_mode = 0;
    key_mouse_speed_level = KEYMOUSE_SPEED_LEVEL_DEFAULT;
}

// 只在 F/C 的上升沿动作；键盘是状态量，每个控制周期读没问题。
static void UpdateKeyMouseMode(const RC_ctrl_t *rc, float now_ms)
{
    const uint16_t keys_now = rc->key[KEY_PRESS].keys;
    const uint16_t f_bit = (uint16_t)(1U << Key_F);
    const uint16_t c_bit = (uint16_t)(1U << Key_C);

    if ((keys_now & f_bit) && !(key_mouse_key_last & f_bit))
    {
        key_mouse_mode = !key_mouse_mode;
        key_mouse_speed_level = KEYMOUSE_SPEED_LEVEL_DEFAULT;
        ResetLoaderTrigger(now_ms);
        // 切换模式时仍按着的扳机要等松开后再算一次新的按下，避免切回遥控模式瞬间开火。
        loader_trigger_block = 1;
    }
    if (key_mouse_mode && (keys_now & c_bit) && !(key_mouse_key_last & c_bit))
        key_mouse_speed_level =
            (uint8_t)((key_mouse_speed_level + 1U) % KEYMOUSE_SPEED_LEVEL_NUM);

    key_mouse_key_last = keys_now;
}

// 双 Yaw 联动：小 Yaw 相对机械中位的偏角，单位 deg。
// DM-J4310 的累计角度反馈为 rad，板间报文使用 deg。
static float Delta_Yaw(const GimbalInstance *gimbal_ins)
{
    const float small_yaw_rad = gimbal_ins->small_yaw_motor->measure.total_angle;
    const float center_rad = gimbal_ins->big_yaw_virtual_imu.config.small_yaw_center_rad;
    return (small_yaw_rad - center_rad) * RAD_2_DEGREE;
}

/* ---- 大 Pitch 折叠流程 ----
 * 右中为垂直档、右上为水平档（见 RemoteControlSet()）。大小 Pitch 同时动作：
 *   竖 -> 平：① 小 Pitch -> 让位角 与 大 Pitch 折下 同时开始
 *              ② 大 Pitch 到位后，小 Pitch -> 0
 *   平 -> 竖：① 小 Pitch -> 让位角 与 大 Pitch 抬起 同时开始
 *              ② 小 Pitch -> 0
 * kFoldBigDelayMs 可给大 Pitch 加一点延迟（默认 0 = 完全同时）。
 * 折叠期间 pitch_hold_active = 1，禁止 HoldPitchTargetLevel() 把目标改成 0。
 * 大 Pitch 超时未到位则结束流程、保持当前姿态。 */
typedef enum {
    FOLD_IDLE = 0,     // 稳定姿态，由 fold_pose 记录
    FOLD_DOWN,         // 竖->平：大 Pitch 折下 + 小 Pitch 同时到让位角
    FOLD_DOWN_LOWER,   // 竖->平：小 Pitch 回 0
    FOLD_UP,           // 平->竖：大 Pitch 抬起 + 小 Pitch 同时到让位角
    FOLD_UP_LOWER,     // 平->竖：小 Pitch 回 0
} FoldState_e;

static FoldState_e fold_state = FOLD_IDLE;
static Gimbal_Big_Pitch_Pose_e fold_pose = GIMBAL_BIG_PITCH_VERTICAL;  // 当前稳定姿态
static float fold_stage_start_ms;
// 自瞄放行用：小 Pitch 折叠回位到位（平视 0° 附近且静止）的锁存。
// 跟踪开始后小 Pitch 会被视觉目标带着走，不能每周期都要求它在 0°；只在折叠完成/失能时置位与清零。
static uint8_t aim_small_settled;

static const float kFoldLiftDeg = 30.0f;                 // 折叠让位角（枪口 IMU 俯仰），deg
static const float kSmallPitchLevelTolDeg = 4.0f;        // 回平视的容差，deg
static const float kSmallPitchLevelRateTolRadS = 0.15f;  // 静止判定，rad/s
static const float kFoldBigTolRad = 0.1f;                // 大 Pitch 到位容差，约 5.7deg
static const uint32_t kFoldBigDelayMs = 0U;              // 大 Pitch 相对让位动作的延迟，0 = 完全同时
static const uint32_t kFoldBigTimeoutMs = 2000U;         // 大 Pitch 折叠超时（延迟 + 800ms 插值）
static const uint32_t kFoldLowerTimeoutMs = 2000U;       // 回 0 超时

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
    return fabsf(imu->PitchTotalAngle - target_deg) <= kSmallPitchLevelTolDeg &&
           fabsf(imu->Gyro[0]) <= kSmallPitchLevelRateTolRadS;
}

// 大 Pitch 实测接近给定编码器目标。
static uint8_t BigPitchNearTarget(float target)
{
    const DMMotorInstance *motor = robot->gimbal->big_pitch_motor;
    if (motor == NULL || !(motor->dt > 0.0f))
        return 0;
    return fabsf(motor->measure.total_angle - target) <= kFoldBigTolRad;
}

// 折叠过程中大 Pitch 走位置环：竖直目标是 UP_ANGLE，水平目标是 DOWN_ANGLE。
// 竖直折叠必须用它判断到位；BigPitchNear(VERTICAL) 判断的是纯力矩靠位 STOP_ANGLE，
// 位置环停在 UP_ANGLE 时与 STOP_ANGLE 相差超过容差，会导致折上永远超时。
static uint8_t BigPitchFoldNear(Gimbal_Big_Pitch_Pose_e pose)
{
    return BigPitchNearTarget(pose == GIMBAL_BIG_PITCH_VERTICAL ? UP_ANGLE : DOWN_ANGLE);
}

// 稳定态到位判断：竖直用纯力矩靠位，水平用 DOWN_ANGLE。
static uint8_t BigPitchNear(Gimbal_Big_Pitch_Pose_e pose)
{
    return BigPitchNearTarget(pose == GIMBAL_BIG_PITCH_VERTICAL ? BIG_PITCH_STOP_ANGLE : DOWN_ANGLE);
}

// 失能期间大 Pitch 零力矩，姿态可能已经被重力或手动改变；用实测重新同步折叠状态机的
// “当前稳定姿态”。否则重新使能后 fold_pose 过期，中档会误判“已经竖直”而跳过让位动作。
static void SyncFoldPoseFromMeasurement(void)
{
    const DMMotorInstance *motor = robot->gimbal->big_pitch_motor;
    if (motor == NULL || !(motor->dt > 0.0f) || !isfinite(motor->measure.total_angle))
        return;
    const float mid_rad = 0.5f * (UP_ANGLE + DOWN_ANGLE);
    fold_pose = motor->measure.total_angle < mid_rad ? GIMBAL_BIG_PITCH_VERTICAL
                                                     : GIMBAL_BIG_PITCH_HORIZONTAL;
}

// 失能态统一复位：停止折叠流程，并用实测姿态重同步 fold_pose。
static void ResetFoldWhenDisabled(Gimbal_Ctrl_Cmd_s *gimbal_cmd)
{
    fold_state = FOLD_IDLE;
    gimbal_cmd->pitch_hold_active = 0;
    aim_small_settled = 0;  // 失能后重新使能，自瞄要重新等小 Pitch 到位
    SyncFoldPoseFromMeasurement();
}

// 当前折叠序列要去的姿态（只在折叠中使用）。
static Gimbal_Big_Pitch_Pose_e FoldHeadingPose(void)
{
    return (fold_state == FOLD_DOWN || fold_state == FOLD_DOWN_LOWER) ? GIMBAL_BIG_PITCH_HORIZONTAL
                                                                     : GIMBAL_BIG_PITCH_VERTICAL;
}

// 每周期调用：want 是拨杆要求的姿态。IDLE 且与 fold_pose 不一致时启动同时折叠。
static void UpdateFold(Gimbal_Ctrl_Cmd_s *gimbal_cmd, Gimbal_Big_Pitch_Pose_e want)
{
    const float now_ms = DWT_GetTimeline_ms();

    if (fold_state == FOLD_IDLE) {
        if (want != fold_pose) {
            fold_state = (want == GIMBAL_BIG_PITCH_HORIZONTAL) ? FOLD_DOWN : FOLD_UP;
            fold_stage_start_ms = now_ms;
        } else {
            gimbal_cmd->big_pitch_pose = fold_pose;
            gimbal_cmd->pitch_hold_active = 0;
            return;
        }
    } else if (want != FoldHeadingPose() && (fold_state == FOLD_DOWN || fold_state == FOLD_UP)) {
        // 折叠途中拨回：取消，回到原姿态。
        fold_state = FOLD_IDLE;
        gimbal_cmd->big_pitch_pose = fold_pose;
        gimbal_cmd->pitch = 0.0f;
        gimbal_cmd->pitch_hold_active = 0;
        return;
    }

    gimbal_cmd->pitch_hold_active = 1;
    gimbal_cmd->burst_feedforward_enabled = 0;  // 折叠期间取消连发前馈，避免把小 Pitch 顶开

    switch (fold_state) {
    case FOLD_DOWN:
    case FOLD_UP: {
        // 小 Pitch 立即抬到让位角；大 Pitch 在延迟后开始折，两者基本同时。
        gimbal_cmd->pitch = kFoldLiftDeg;
        const uint8_t big_delay_ok = (now_ms - fold_stage_start_ms) >= (float)kFoldBigDelayMs;
        gimbal_cmd->big_pitch_pose = big_delay_ok ? FoldHeadingPose() : fold_pose;

        if (big_delay_ok && BigPitchFoldNear(FoldHeadingPose())) {
            fold_pose = FoldHeadingPose();
            fold_state = (fold_state == FOLD_DOWN) ? FOLD_DOWN_LOWER : FOLD_UP_LOWER;
            fold_stage_start_ms = now_ms;
        } else if ((now_ms - fold_stage_start_ms) > (float)kFoldBigTimeoutMs) {
            // 大 Pitch 没到位：结束流程，保持当前姿态。
            fold_state = FOLD_IDLE;
            gimbal_cmd->pitch_hold_active = 0;
        }
        break;
    }

    case FOLD_DOWN_LOWER:
    case FOLD_UP_LOWER:
        gimbal_cmd->big_pitch_pose = FoldHeadingPose();
        gimbal_cmd->pitch = 0.0f;
        if (SmallPitchNearDeg(0.0f) || (now_ms - fold_stage_start_ms) > (float)kFoldLowerTimeoutMs) {
            fold_state = FOLD_IDLE;
            gimbal_cmd->pitch = 0.0f;
            gimbal_cmd->pitch_hold_active = 0;
        }
        break;

    default:
        break;
    }
}

static void RemoteControlSet(void)
{
    Gimbal_Ctrl_Cmd_s *gimbal_cmd = &robot->gimbal->gimbal_ctrl_cmd;
    Shoot_Ctrl_Cmd_s *shoot_cmd = &robot->shoot->shoot_ctrl_cmd;
    const float now_ms = DWT_GetTimeline_ms();
    RC_ctrl_t *rc = robot->rc_data;
    const uint16_t keys_now = (rc != NULL) ? rc->key[KEY_PRESS].keys : 0U;
    float key_mouse_dt = DWT_GetDeltaT(&key_mouse_dt_cnt);
    if (key_mouse_dt > kKeyMouseMaxDt)
        key_mouse_dt = kKeyMouseMaxDt;
    else if (key_mouse_dt < 0.0f)
        key_mouse_dt = 0.0f;

    *shoot_cmd = (Shoot_Ctrl_Cmd_s){0};

    robot->robot_mode = ROBOT_POWER_OFF;
    gimbal_cmd->gimbal_mode = GIMBAL_POWER_OFF;
    gimbal_cmd->burst_feedforward_enabled = 0;          //连发前馈
    gimbal_cmd->pitch_soft_pid = 1;                     //默认软 PID；稳定状态会切硬 PID
    // 视觉前馈每周期清零，只有视觉跟踪分支会写入，避免退出后残留在云台上。
    gimbal_cmd->yaw_vel_ff = 0.0f;
    gimbal_cmd->pitch_vel_ff = 0.0f;
    gimbal_cmd->yaw_acc_ff = 0.0f;
    gimbal_cmd->pitch_acc_ff = 0.0f;
    VisionSetMode(0);  // 0 = 空闲；实际进入自瞄跟踪时再置 1
    if (rc == NULL || !RemoteControlIsOnline())
    {
        ResetKeyMouseMode();
        key_mouse_key_last = keys_now;
        ResetLoaderTrigger(now_ms);
        ResetFoldWhenDisabled(gimbal_cmd);
        return;
    }

    const uint8_t left = rc->rc.switch_left;
    const uint8_t right = rc->rc.switch_right;
    if (switch_is_off(left) || switch_is_off(right))
    {
        ResetKeyMouseMode();
        key_mouse_key_last = keys_now;
        ResetLoaderTrigger(now_ms);
        ResetFoldWhenDisabled(gimbal_cmd);
        return;
    }

    // 右中 = 云台使能（竖直档）；右上 = 水平档，云台仍使能。
    // 右下 = 云台失能，且底盘板按"下"急停。发射一并关闭，避免云台不动时摩擦轮/拨盘还在转。
    if (!switch_is_mid(right) && !switch_is_up(right))
    {
        ResetKeyMouseMode();
        key_mouse_key_last = keys_now;
        ResetLoaderTrigger(now_ms);
        ResetFoldWhenDisabled(gimbal_cmd);
        return;
    }

    // F 切换键鼠模式；失能后必须重新按 F 进入，不能因为 F 一直按着自动接管。
    UpdateKeyMouseMode(rc, now_ms);

    // 左中/左上开摩擦轮；遥控模式下左上短按（<0.5 s）单发，长按（>=0.5 s）连发。
    // 键鼠模式下鼠标左键在摩擦轮开启时走同一套节拍，左拨杆上只给视觉自动开火作武装。
    // 拨轮不再参与发射模式，只由 BoardCommSend() 下发给底盘选跟随/小陀螺。
    if (switch_is_mid(left) || switch_is_up(left))
    {
        shoot_cmd->shoot_mode = SHOOT_ON;
        shoot_cmd->friction_mode = FRICTION_ON;
        shoot_cmd->friction_speed = FRICTION_SPEED_MID_APS;
        robot->robot_mode = ROBOT_POWER_ON;
    }

    const uint8_t left_up = switch_is_up(left);
    uint8_t manual_trigger =
        key_mouse_mode ? (rc->mouse.press_l != 0U && shoot_cmd->friction_mode == FRICTION_ON)
                       : left_up;
    if (loader_trigger_block)
    {
        if (!manual_trigger)
            loader_trigger_block = 0;
        else
            manual_trigger = 0;
    }
    if (manual_trigger && !loader_manual_last)
    {
        loader_up_start_ms = now_ms;
        loader_single_hold_until_ms = now_ms + kLoaderSingleHoldMs;
    }
    loader_manual_last = manual_trigger;

    if (manual_trigger)
    {
        if (now_ms - loader_up_start_ms < kLoaderBurstHoldMs)
        {
            shoot_cmd->load_mode = LOAD_1_BULLET;
            shoot_cmd->load_period_ms = LOADER_STEP_PERIOD_MID_MS;
        }
        else
        {
            shoot_cmd->load_mode = LOAD_BURSTFIRE;
            shoot_cmd->load_period_ms = LOADER_STEP_PERIOD_UP_MS;
            // 已进入连发：松手后不再补单发，避免超过 0.5 s 的按住再松开时多打一发。
            loader_single_hold_until_ms = now_ms;
        }
    }
    else if (now_ms < loader_single_hold_until_ms)
    {
        // 短按后已回中/回下：继续下发单发命令，把这一颗推完。
        shoot_cmd->shoot_mode = SHOOT_ON;
        shoot_cmd->friction_mode = FRICTION_ON;
        shoot_cmd->friction_speed = FRICTION_SPEED_MID_APS;
        shoot_cmd->load_mode = LOAD_1_BULLET;
        shoot_cmd->load_period_ms = LOADER_STEP_PERIOD_MID_MS;
        robot->robot_mode = ROBOT_POWER_ON;
    }

    robot->robot_mode = ROBOT_POWER_ON;
    gimbal_cmd->gimbal_mode = GIMBAL_ON;

    // 视觉目标状态：任一字段非零即认为有目标。
    const uint8_t has_target = HasVisionTarget(vision_recv_data);

    // 航向目标为连续角（deg），虚拟 IMU 模式下供大小 Yaw 共用。
    if (key_mouse_mode)
        gimbal_cmd->yaw += REMOTE_YAW_DIRECTION * kKeyMouseYawSens *
                           (float)rc->mouse.x * key_mouse_dt;
    else
        gimbal_cmd->yaw += REMOTE_YAW_DIRECTION * 0.0004f * (float)rc->rc.rocker_r_;

    if (switch_is_up(right))
    {
        // 右上水平档：先关摩擦轮，避免还在转的轮子蹭到底盘；折叠期间取消连发前馈，
        // 否则会把让位中的小 Pitch 顶开。三步折叠由 UpdateFold() 维护，云台保持使能。
        shoot_cmd->friction_mode = FRICTION_OFF;
        gimbal_cmd->burst_feedforward_enabled = 0;
        UpdateFold(gimbal_cmd, GIMBAL_BIG_PITCH_HORIZONTAL);
    }
    else
    {
        // 右中垂直档：三步折叠回竖直；折叠完成后俯仰摇杆才生效。
        // 云台连发前馈跟随拨弹盘实际模式，短按单发时不叠加大幅前馈。
        gimbal_cmd->burst_feedforward_enabled = shoot_cmd->load_mode == LOAD_BURSTFIRE;
        UpdateFold(gimbal_cmd, GIMBAL_BIG_PITCH_VERTICAL);

        // 视觉自瞄只在竖直档、折叠完成且有目标时接管。遥控模式保持自动接管；
        // 键鼠模式按老逻辑需要按住右键请求自瞄，松开或丢目标回手动。
        // 折叠过程中不跟踪：pitch 由状态机接管。
        const uint8_t fold_ready = (fold_state == FOLD_IDLE) && (fold_pose == GIMBAL_BIG_PITCH_VERTICAL);

        // ---- 自瞄放行：大 Pitch 实测竖直 + 小 Pitch 回平视到位 ----
        // 大 Pitch 到位用实测（BigPitchNear，±kFoldBigTolRad）而不是只看 fold_pose：
        //   - 折上超时后 fold_state 也会回 IDLE，只有实测竖直才说明真的到位；
        //   - 上电时 fold_pose 初值是 VERTICAL，实测可避免大 Pitch 还在水平就放行。
        // 小 Pitch 到位只在“进入自瞄前”要求（用锁存）：跟踪开始后它会被视觉目标带着走，
        // 不能每周期都要求它在 0°；折叠/水平档/失能时 fold_ready 为假，锁存清零重新等。
        const uint8_t big_pitch_vertical = fold_ready && BigPitchNear(GIMBAL_BIG_PITCH_VERTICAL);
        if (!fold_ready)
            aim_small_settled = 0;
        else if (SmallPitchNearDeg(0.0f))
            aim_small_settled = 1;
        const uint8_t aim_ready = big_pitch_vertical && aim_small_settled;

        if (has_target && aim_ready && (!key_mouse_mode || rc->mouse.press_r != 0U))
        {
            // 视觉发的是绝对角。yaw 要用 wrap180 折算到"离当前指令最近"的连续角：
            // gimbal_four_axis 没有 gimbal_standard 里那条指令 unwrap，直接赋 0~360
            // 的回绕值会让大 Yaw 反向跨圈。
            const float cur_yaw = gimbal_cmd->yaw;
            gimbal_cmd->yaw = cur_yaw + wrap180(vision_recv_data->gimbal_receive.yaw - cur_yaw);
            gimbal_cmd->pitch = vision_recv_data->gimbal_receive.pitch;
            gimbal_cmd->yaw_vel_ff = VISION_VEL_FF_YAW * vision_recv_data->gimbal_vel.yaw_vel * DEGREE_2_RAD;
            gimbal_cmd->pitch_vel_ff = VISION_VEL_FF_PITCH * vision_recv_data->gimbal_vel.pitch_vel * DEGREE_2_RAD;
            gimbal_cmd->yaw_acc_ff = VISION_ACC_FF_YAW * vision_recv_data->gimbal_acc.yaw_acc;
            gimbal_cmd->pitch_acc_ff = VISION_ACC_FF_PITCH * vision_recv_data->gimbal_acc.pitch_acc;
            VisionSetMode(1);  // 1 = 自瞄（发给视觉的电控工作模式）
            gimbal_cmd->gimbal_mode = GIMBAL_VISION;

            loader_single_hold_until_ms = now_ms;
            if (switch_is_up(left) && vision_recv_data->shoot_receive.fire_flag == 1)
            {
                shoot_cmd->load_mode = LOAD_BURSTFIRE;
                shoot_cmd->load_period_ms = LOADER_STEP_PERIOD_UP_MS;
                gimbal_cmd->burst_feedforward_enabled = 1;
            }
            else
            {
                shoot_cmd->load_mode = LOAD_STOP;
                gimbal_cmd->burst_feedforward_enabled = 0;
            }
        }
        else if (!gimbal_cmd->pitch_hold_active && fold_state == FOLD_IDLE)
        {
            if (key_mouse_mode)
                gimbal_cmd->pitch += REMOTE_PITCH_DIRECTION * kKeyMousePitchSens *
                                     (float)rc->mouse.y * key_mouse_dt;
            else
                gimbal_cmd->pitch += REMOTE_PITCH_DIRECTION * 0.0003f * (float)rc->rc.rocker_r1;
        }
    }

    // 裁判系统热量保护：遥控与视觉开火命令都在这里统一裁剪。
#if HEAT_CONTROL_MODE == HEAT_CONTROL_REFEREE
    ApplyHeatLimit(shoot_cmd, gimbal_cmd, now_ms);
#endif

    // 双 PID 选择：只有折叠/让位切换过程用软 PID；竖直、连发和水平稳定状态都用硬 PID。
    // 大 Pitch 在竖直/连发期间由云台内部切到纯力矩顶限位（两个状态共用一套逻辑）；
    // 若实测超出竖直/连发位置死区，云台会锁存强制切回软 PID（这里的 0 不再生效）。
    gimbal_cmd->pitch_soft_pid = gimbal_cmd->pitch_hold_active ? 1 : 0;
}

/**
 * @brief 双板通信发送：与 infantry_steering_chassis 底盘板约定的 24 字节布局。
 *        [0..7] 左右摇杆与拨轮，[8..9] 大 Yaw 角度 0~360°，[10] 右拨杆。
 */
static void BoardCommSend(void)
{
    // RobotTask 约 1kHz，这里按 BOARD_COMM_PERIOD_MS 门控到约 100Hz；
    // 24B 载荷每帧拆 4 个 CAN 帧，降频后 CAN 负载从约 44% 降到约 4.4%。
    static float last_ms = -BOARD_COMM_PERIOD_MS;
    float now_ms = DWT_GetTimeline_ms();
    if (now_ms - last_ms < BOARD_COMM_PERIOD_MS)
        return;
    last_ms = now_ms;

    if (can_comm_instance == NULL || robot->rc_data == NULL || robot->gimbal == NULL)
        return;

    RC_ctrl_t *rc = &robot->rc_data[TEMP];
    int16_t vx_stick = rc->rc.rocker_l_;
    int16_t vy_stick = rc->rc.rocker_l1;
    int16_t dial_stick = rc->rc.dial;
    uint8_t super_cap_boost = 0U;

    if (key_mouse_mode)
    {
        // 坐标约定见 chassis_steering/chassis.c：+x 向右、+y 前进。
        // 键盘只产生虚拟摇杆量，底盘的死区、90 倍率和轮速限幅保持不变。
        const Key_t keys = rc->key[KEY_PRESS];
        const float stick_scale =
            kKeyMouseSpeedLevels[key_mouse_speed_level] * KEYMOUSE_STICK_MAX;
        vx_stick = (int16_t)(((keys.d ? 1 : 0) - (keys.a ? 1 : 0)) * stick_scale);
        vy_stick = (int16_t)(((keys.w ? 1 : 0) - (keys.s ? 1 : 0)) * stick_scale);
        // 底盘按拨轮幅值进小陀螺；Q 给正满量程，松开回 0。
        dial_stick = keys.q ? (int16_t)KEYMOUSE_STICK_MAX : 0;
        // 第 11 字节是 GimbalToChassis_s.super_cap_boost；按键鼠约定 Shift 请求超电。
        super_cap_boost = keys.shift ? 1U : 0U;
    }

    transmit_data.value = vx_stick;
    board_can_comm_data.tx_buff[0] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[1] = transmit_data.bytes[1];

    transmit_data.value = vy_stick;
    board_can_comm_data.tx_buff[2] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[3] = transmit_data.bytes[1];

    // 右摇杆只驱动云台 yaw，不再给底盘下发 wz：原实现是
    //   transmit_data.value = (int16_t)rc->rc.rocker_r_;
    // 这里显式写 0，而不是靠缓冲区初始值，避免以后有人复用 tx_buff 时出问题。
    transmit_data.value = 0;
    board_can_comm_data.tx_buff[4] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[5] = transmit_data.bytes[1];

    transmit_data.value = dial_stick;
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
    board_can_comm_data.tx_buff[11] = super_cap_boost;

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

    CANCommSend(can_comm_instance, board_can_comm_data.tx_buff);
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
    ResetKeyMouseMode();
    key_mouse_key_last = 0U;
    (void)DWT_GetDeltaT(&key_mouse_dt_cnt);

    robot->robot_mode = ROBOT_POWER_OFF;
    robot->rc_data = RemoteControlInit(&huart3);
    robot->gimbal = GimbalInit(&gimbal_init_config);
    robot->shoot = ShootInit(&shoot_init_config);
    // 视觉通信走 USB(CDC)；INS_Init 内部有幂等保护，与 GimbalInit 共用同一个 IMU 实例。
    robot->vision_recv_data = VisionInit(&gimbal_init_config.imu_init_config);
    vision_recv_data = robot->vision_recv_data;
    can_comm_instance = CANCommInit(&comm_config);
    angle_comm_instance = CANCommInit(&angle_comm_config);
    // 反向报文（底盘 -> 云台）：目前只用到底盘自转角速度，供大 Yaw 小陀螺补偿。
    chassis_rx = (const ChassisToGimbal_s *)CANCommGet(can_comm_instance);
    VofaInit();
}

void RobotCMDTask(void)
{
    // 底盘自转速度先落到指令里，GimbalTask 每周期都要用它算速度前馈；
    // 底盘离线时指针为空或数据为 0，前馈自然是 0。
    if (chassis_rx != NULL && CANCommIsOnline(can_comm_instance))
        robot->gimbal->gimbal_ctrl_cmd.chassis_rotate_wz = (float)chassis_rx->chassis_yaw_rate;
    else
        robot->gimbal->gimbal_ctrl_cmd.chassis_rotate_wz = 0.0f;

    RemoteControlSet();
}

void RobotTask(void)
{
    VisionSend();  // 每周期把姿态/弹速发给视觉，视觉据此算目标绝对角
    RobotCMDTask();
    GimbalTask();
    ShootTask();
    BoardCommSend();
    AngleBoardCommSend();
    VofaTick();
}

RobotInstance *RobotGet(void)
{
    return robot;
}
