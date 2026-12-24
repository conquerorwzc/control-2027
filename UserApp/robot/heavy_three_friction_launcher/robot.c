// 重装发射 C 板。H7 经 CAN1 转发遥控，视觉走本地 USB，六台电机走 CAN2。
#include "robot.h"
#include "robot_config.h"

#include <math.h>
#include <string.h>

#include "bench_vision.h"
#include "controller.h"
#include "general_def.h"
#include "user_lib.h"

static RobotInstance robot;
static bool loader_needs_stop = true;
static const float kYawMinDeg = -60.0f;
static const float kYawMaxDeg = 100.0f;
static const float kPitchMinDeg = -31.0f;
static const float kPitchMaxDeg = 0.0f;
static const float kYawStepDeg = -0.0002f;
static const float kPitchStepDeg = 0.00009f;

// Release 开启 -Ofast，直接检查浮点指数，避免 isfinite 被优化掉。
static bool FiniteAngle(float angle) {
    uint32_t bits;
    memcpy(&bits, &angle, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
}

// 只在新下行帧更新。两块 IMU 的零点可以不同，用入档时的差值抵消固定偏差。
static bool UpdateYawCenter(LauncherStage previous_stage, uint32_t elapsed_ms) {
    if (robot.control.stage == LAUNCHER_OFF) return true;
    YawFollow *follow = &robot.follow;
    const float chassis_yaw = robot.control.chassis_yaw_deg;
    if (previous_stage == LAUNCHER_OFF) {
        // 停机时车体可能转动。先恢复限位中心，只允许在当前姿态原地接管。
        if (follow->offset_valid && !robot.control.chassis_angles_valid) return false;
        const float center = follow->offset_valid ? wrap180(chassis_yaw + follow->center_offset_deg)
                                                  : follow->center_deg;
        const float relative_yaw = wrap180(robot.gimbal->gimbal_IMU_data->YawTotalAngle - center);
        if (relative_yaw < kYawMinDeg || relative_yaw > kYawMaxDeg) return false;
        follow->center_deg = center;
        return true;
    }
    if (previous_stage != LAUNCHER_HOLD) {
        // 发射档中限位中心不动，记录最近一次有效参考，以便停机后恢复。
        if (robot.control.stage != LAUNCHER_HOLD && !follow->offset_valid) return true;
        if (!robot.control.chassis_angles_valid) return robot.control.stage != LAUNCHER_HOLD;
        follow->center_offset_deg = wrap180(follow->center_deg - chassis_yaw);
        follow->offset_valid = true;
        return true;
    }

    // 以切档基准直接计算，避免逐帧累加误差。跨 ±180° 时只检查最短转角。
    const float center = wrap180(chassis_yaw + follow->center_offset_deg);
    const float dt_ms = fmaxf((float)elapsed_ms, ARMORED_LAUNCHER_INPUT_PERIOD_MS);
    const float speed_limit = gimbal_init_config.yaw_motor_config.controller_param_init_config.angle_PID.MaxOut;
    const float max_step = speed_limit * RAD_2_DEGREE * dt_ms * 0.001f + 0.1f;  // 留一格 CAN 量化误差
    if (!robot.control.chassis_angles_valid || fabsf(wrap180(center - follow->center_deg)) > max_step) {
        follow->offset_valid = false;  // 异常帧不能用来平移复位后的限位中心
        return false;
    }
    follow->center_deg = center;
    return true;
}

static bool ReadChassis(LauncherStage previous_stage) {
    CANCommInstance *comm = robot.chassis_comm;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    const bool online = CANCommHasReceived(comm) && CANCommIsOnline(comm);
    const bool updated = online && comm->update_flag;
    // CANCommGet 会清掉更新标志，检查与拷贝在同一临界区完成。
    if (updated) memcpy(&robot.chassis_input, CANCommGet(comm), sizeof(robot.chassis_input));
    __set_PRIMASK(primask);

    const bool was_aiming = robot.control.vision_mode;
    const uint32_t elapsed_ms = now - robot.control.last_frame_ms;
    LauncherUpdateInput(&robot.control, &robot.chassis_input, online, updated, now);
    if (updated && !UpdateYawCenter(previous_stage, elapsed_ms)) LauncherDisarm(&robot.control);
    // 失能时 GimbalTask 也会把实测 Yaw 写回连续角。异常恢复后先让它同步一轮有效值。
    const INS_t *imu = robot.gimbal->gimbal_IMU_data;
    if (!FiniteAngle(imu->YawTotalAngle) || !FiniteAngle(imu->Pitch) ||
        !FiniteAngle(imu->Gyro[2]) || !FiniteAngle(imu->Gyro[0]) ||
        !FiniteAngle(robot.gimbal->gimbal_ctrl_cmd.yaw)) {
        LauncherDisarm(&robot.control);
    }
    if (was_aiming != robot.control.vision_mode) BenchVisionReset();
    robot.robot_mode = robot.control.stage == LAUNCHER_OFF ? ROBOT_POWER_OFF : ROBOT_POWER_ON;
    return updated;
}

static void ResetIntegral(PIDInstance *pid) {
    // 清掉上一目标的积分和梯形积分历史，保留微分测量值与采样时钟。
    pid->Iout = 0.0f;
    pid->Last_Err = 0.0f;
}

static bool UsableTarget(const Vision_Receive_s *vision) {
    const float yaw = vision->gimbal_receive.yaw;
    const float pitch = vision->gimbal_receive.pitch;
    if (!FiniteAngle(yaw) || !FiniteAngle(pitch)) return false;
    if (yaw == 0.0f && pitch == 0.0f && vision->shoot_receive.fire_flag == 0) return false;
    // 视觉仍发 C 板空间角，不平移视觉目标，也不接受转弯后落在软件行程之外的目标。
    const float relative_yaw = wrap180(yaw - robot.follow.center_deg);
    return yaw >= kYawMinDeg && yaw <= kYawMaxDeg && relative_yaw >= kYawMinDeg && relative_yaw <= kYawMaxDeg &&
           pitch >= kPitchMinDeg && pitch <= kPitchMaxDeg;
}

static bool UpdateGimbal(LauncherStage previous_stage) {
    Gimbal_Ctrl_Cmd_s *cmd = &robot.gimbal->gimbal_ctrl_cmd;
    const INS_t *imu = robot.gimbal->gimbal_IMU_data;
    if (robot.robot_mode == ROBOT_POWER_OFF) {
        cmd->gimbal_mode = GIMBAL_POWER_OFF;
        robot.vision_waiting = false;
        // 重新使能前清掉旧输出，达妙通信恢复也可能触发驱动重新使能。
        DJIMotorSetRef(robot.gimbal->yaw_motor, 0.0f);
        DMMotorSetRef(robot.gimbal->pitch_motor, 0.0f);
        return false;
    }

    const bool holding = robot.control.stage == LAUNCHER_HOLD;
    Vision_Receive_s vision = {0};
    uint8_t interrupted = 0;
    const bool tracking = !holding && robot.control.vision_mode && BenchVisionReadFrame(&vision, &interrupted) &&
                          UsableTarget(&vision);
    if (interrupted) robot.control.feed_armed = false;
    const bool waiting = robot.control.vision_mode && !tracking;
    if (tracking) {
        cmd->gimbal_mode = GIMBAL_VISION;
        cmd->yaw = vision.gimbal_receive.yaw;
        cmd->pitch = vision.gimbal_receive.pitch;
    } else {
        // 首次切离发射档时锁存 C 板姿态。机械臂与底盘互切时沿用同一偏角和 Pitch。
        const bool entering_hold = holding && previous_stage != LAUNCHER_HOLD;
        if (entering_hold || cmd->gimbal_mode != GIMBAL_ON || waiting != robot.vision_waiting) {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            cmd->yaw = imu->YawTotalAngle;
            cmd->pitch = imu->Pitch;
            __set_PRIMASK(primask);
        }
        if (entering_hold) {
            robot.follow.relative_yaw_deg = wrap180(cmd->yaw - robot.follow.center_deg);
        }
        if (entering_hold || previous_stage == LAUNCHER_OFF) {
            ResetIntegral(&robot.gimbal->yaw_motor->motor_controller.angle_PID);
            ResetIntegral(&robot.gimbal->pitch_motor->motor_controller.angle_PID);
        }
        if (previous_stage == LAUNCHER_OFF) {
            ResetIntegral(&robot.gimbal->yaw_motor->motor_controller.speed_PID);
            ResetIntegral(&robot.gimbal->pitch_motor->motor_controller.speed_PID);
            robot.gimbal->pitch_motor->motor_controller.angle_PID.Last_Measure = cmd->pitch;
        }
        cmd->gimbal_mode = GIMBAL_ON;
        // 交还遥控的最后一帧也带上底盘转角。GimbalTask 负责将目标还原到最近的连续角。
        float relative_yaw = holding || previous_stage == LAUNCHER_HOLD
                                 ? robot.follow.relative_yaw_deg
                                 : wrap180(cmd->yaw - robot.follow.center_deg);
        if (!holding && !waiting) {
            relative_yaw += kYawStepDeg * robot.chassis_input.gimbal_yaw_cmd;
            cmd->pitch += kPitchStepDeg * robot.chassis_input.gimbal_pitch_cmd;
        }
        cmd->yaw = robot.follow.center_deg + float_constrain(relative_yaw, kYawMinDeg, kYawMaxDeg);
        cmd->pitch = float_constrain(cmd->pitch, kPitchMinDeg, kPitchMaxDeg);
    }
    robot.vision_waiting = waiting;
    return tracking && vision.shoot_receive.fire_flag == 1;
}

static void InhibitShooter(void) {
    Shoot_Ctrl_Cmd_s *cmd = &robot.shoot->shoot_ctrl_cmd;
    cmd->shoot_mode = SHOOT_OFF;
    cmd->friction_mode = FRICTION_OFF;
    cmd->load_mode = LOAD_STOP;
    robot.control.feed_armed = false;
    robot.loader_reverse_pending = false;
    loader_needs_stop = true;
}

static void UpdateShooter(bool updated, bool permitted) {
    Shoot_Ctrl_Cmd_s *cmd = &robot.shoot->shoot_ctrl_cmd;
    PIDInstance *pid = &robot.shoot->loader_motor->motor_controller.speed_PID;
    const bool ready = BenchFrictionReady(&robot.control);
    const bool idle = ShootLoaderReady();
    const bool blocked = pid->ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR;
    if (blocked || !ready) {
        pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
        pid->ERRORHandler.ERRORCount = 0;
    }

    if (!ready || loader_needs_stop) {
        // 不应期内 ShootTask 提前返回，旧角度目标仍在。先失能执行一次完整
        // LOAD_STOP，再允许启动，防止切出或全停后续跑上一发。
        InhibitShooter();
        ShootTask();
        loader_needs_stop = !idle;
    } else {
        cmd->shoot_mode = SHOOT_ON;
        cmd->friction_mode = FRICTION_ON;
        cmd->load_mode = LOAD_STOP;
        if (blocked) robot.loader_reverse_pending = true;
        const bool tracking = robot.gimbal->gimbal_ctrl_cmd.gimbal_mode == GIMBAL_VISION;
        const FeedRequest request = LauncherFeed(&robot.control, robot.chassis_input.fire_stick, updated,
                                                 !robot.loader_reverse_pending, tracking, permitted);
        if (idle && robot.loader_reverse_pending) {
            cmd->load_mode = LOAD_REVERSE;
            robot.loader_reverse_pending = false;
        } else if (idle && request == FEED_SINGLE) {
            cmd->load_mode = LOAD_1_BULLET;
        } else if (idle && request == FEED_AUTO) {
            cmd->load_mode = LOAD_BURSTFIRE;
        }
        ShootTask();
    }
    if (!BenchFrictionFinish()) InhibitShooter();
}

static void SendFeedback(void) {
    static uint32_t last_send_ms;
    const uint32_t now = HAL_GetTick();
    if (now - last_send_ms < (uint32_t)ARMORED_LAUNCHER_FEEDBACK_PERIOD_MS) return;
    last_send_ms = now;

    const INS_t *imu = robot.gimbal->gimbal_IMU_data;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const float yaw = imu->Yaw;
    const float pitch = imu->Pitch;
    __set_PRIMASK(primask);
    const Shoot_Ctrl_Cmd_s *cmd = &robot.shoot->shoot_ctrl_cmd;
    ArmoredLauncherToChassis_s *feedback = &robot.launcher_feedback;
    // 与 H7 一致，单圈 Yaw 先舍入到 0.1° 再归一化，Pitch 保留符号。
    if (FiniteAngle(yaw) && fabsf(yaw) <= 180.0f)
        feedback->gimbal_yaw_x10 = (uint16_t)((lroundf(yaw * 10.0f) + 3600) % 3600);
    if (FiniteAngle(pitch) && fabsf(pitch) <= 180.0f)
        feedback->gimbal_pitch_x10 = (int16_t)lroundf(pitch * 10.0f);
    feedback->gimbal_mode = robot.gimbal->gimbal_ctrl_cmd.gimbal_mode;
    feedback->shoot_mode = cmd->shoot_mode;
    feedback->friction_mode = cmd->friction_mode;
    CANCommSend(robot.chassis_comm, (uint8_t *)feedback);
}

void RobotInit(void) {
    ConfigureFrictionMotors(&shoot_init_config);
    robot.gimbal = GimbalInit(&gimbal_init_config);
    robot.shoot = ShootInit(&shoot_init_config);
    BenchFrictionInit(robot.shoot, &shoot_init_config.shoot_param);
    InhibitShooter();
    robot.gimbal->gimbal_ctrl_cmd.gimbal_mode = GIMBAL_POWER_OFF;
    GimbalTask();
    // 只保存 H7 下发的裁判快照，沿用台架未启用热量和弹速闭环的设置。
    robot.shoot->shoot_ctrl_cmd.heat_mode = NO_CONTROL;
    robot.shoot->shoot_ctrl_cmd.bullet_speed_mode = DISABLE_BULLET_SPEED;
    robot.vision_recv_data = BenchVisionInit(shoot_init_config.shoot_param.target_speed, kVisionRobotId);
    robot.chassis_comm = CANCommInit(&chassis_comm_config);
}

void RobotTask(void) {
    const LauncherStage previous_stage = robot.control.stage;
    const bool updated = ReadChassis(previous_stage);
    const bool permitted = UpdateGimbal(previous_stage);
    GimbalTask();
    UpdateShooter(updated, permitted);

    // 单发指令只有一个周期，反馈在拨盘不应期内保留本次动作，全停立即清零。
    const Shoot_Ctrl_Cmd_s *cmd = &robot.shoot->shoot_ctrl_cmd;
    if (cmd->shoot_mode == SHOOT_OFF || cmd->load_mode != LOAD_STOP || ShootLoaderReady())
        robot.launcher_feedback.load_mode = cmd->load_mode;
    BenchVisionSend(robot.gimbal->gimbal_IMU_data, robot.control.vision_mode);
    SendFeedback();
}

RobotInstance *getRobot(void) {
    return &robot;
}
