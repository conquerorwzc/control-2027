//
// Created by Dell on 2026/9/24.
//

#include "gimbal.h"
#include "general_def.h"
#include "ins_task.h"
#include <math.h>
#include <stdlib.h>

static GimbalInstance *gimbal; //云台实例
static Gimbal_Ctrl_Cmd_s *gimbal_ctrl_cmd; // 声明但不初始化
static uint8_t gimbal_enabled;  //使能标志位，上电保持原有姿态有关

static const uint32_t kBigPitchTransitionDurationMs = 500U;  // 两个方向共用的姿态切换时间

// 小 Pitch 瞄准范围：IMU 俯仰 ±45°（枪口相对水平）。编码器窗口只做机械硬限位保护。
static const float kSmallPitchImuLimitDeg = 45.0f;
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

static float PitchTorqueToPID(const DMMotorInstance *motor, float direction, float torque_nm)
{
    float output = direction * torque_nm;
    return motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -output : output;
}

static void ClearPitchFeedforward(void)
{
    gimbal->gravity_feedforward.big_pitch_feedforward = 0.0f;
    gimbal->gravity_feedforward.small_pitch_feedforward = 0.0f;
    gimbal->big_pitch_burst_feedforward = 0.0f;
    gimbal->small_pitch_burst_feedforward = 0.0f;
    gimbal->big_pitch_total_feedforward = 0.0f;
    gimbal->small_pitch_total_feedforward = 0.0f;
}

static int UpdateGimbalGravity(void)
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

static void UpdatePitchFeedforward(void)
{
    if (!UpdateGimbalGravity()) {
        ClearPitchFeedforward();
        return;
    }
    const GravityFeedforward_Init_Config_s *config = &gimbal->gravity_feedforward.config;
    // 与重力补偿相同：物理关节方向 -> 编码器坐标 -> PID坐标。
    // 连发补偿是独立恒定力矩，不乘姿态余弦，不随控制周期累加。
    gimbal->big_pitch_burst_feedforward = gimbal_ctrl_cmd->burst_feedforward_enabled ?
        PitchTorqueToPID(gimbal->big_pitch_motor, config->big_pitch_direction,
                         gimbal->burst_config.big_pitch_nm) : 0.0f;
    gimbal->small_pitch_burst_feedforward = gimbal_ctrl_cmd->burst_feedforward_enabled ?
        PitchTorqueToPID(gimbal->small_pitch_motor, config->small_pitch_direction,
                         gimbal->burst_config.small_pitch_nm) : 0.0f;
    gimbal->big_pitch_total_feedforward = gimbal->gravity_feedforward.big_pitch_feedforward +
        gimbal->big_pitch_burst_feedforward;
    gimbal->small_pitch_total_feedforward = gimbal->gravity_feedforward.small_pitch_feedforward +
        gimbal->small_pitch_burst_feedforward;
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

// 通用编码器限位，每个轴调用一次。
// limit:        该轴的限位参数（方向、软限位、硬故障余量）
// joint_rad:    本拍采样的编码器角度，单位 rad
// feedback_rad: 指令域当前角度，单位 rad；编码器闭环轴直接传 total_angle
// fault:        该轴硬限位锁存标志
// target_rad:   指令域目标，单位 rad；返回时夹到允许窗口
static AxisLimit_State_e ApplyAxisLimit(DMMotorInstance *motor, const AxisLimit_Config_s *limit,
                                        float joint_rad, float feedback_rad, AxisLimit_State_e *fault,
                                        float *target_rad)
{
    // 反馈还没就绪时不做判断
    if (!(motor->dt > 0.0f) || !isfinite(joint_rad))
        return AXIS_LIMIT_OK;

    // 硬限位：超过软限位 margin 后锁存零力矩，回到软限位内才恢复
    if (joint_rad > limit->max_rad + limit->margin_rad ||
        joint_rad < limit->min_rad - limit->margin_rad) {
        if (*fault == AXIS_LIMIT_OK) {
            ResetController(&motor->motor_controller);
            DMMotorStop(motor);
        }
        *fault = AXIS_LIMIT_FAULT;
        return AXIS_LIMIT_FAULT;
    }

    if (*fault == AXIS_LIMIT_FAULT) {
        if (joint_rad <= limit->max_rad && joint_rad >= limit->min_rad && isfinite(feedback_rad)) {
            ResetController(&motor->motor_controller);
            *fault = AXIS_LIMIT_OK;
            return AXIS_LIMIT_RECOVERED;
        }
        return AXIS_LIMIT_FAULT;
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

    // 直接夹指令，防止在限位外继续累积
    *target_rad = ClampFloat(*target_rad, cmd_min_rad, cmd_max_rad);
    return AXIS_LIMIT_OK;
}

static void UpdateGimbalLimits(void)
{
    INS_t *imu = gimbal->gimbal_IMU_data;

    // 小 Yaw：指令域是 IMU Yaw，deg -> rad 后统一用 rad 限位
    float target_rad = gimbal_ctrl_cmd->yaw * DEGREE_2_RAD;
    AxisLimit_State_e state = ApplyAxisLimit(gimbal->small_yaw_motor, &gimbal->small_yaw_limit,
        gimbal->small_yaw_motor->measure.total_angle, imu->YawTotalAngle * DEGREE_2_RAD,
        &gimbal->small_yaw_hard_fault, &target_rad);
    if (state == AXIS_LIMIT_RECOVERED)
        gimbal_ctrl_cmd->yaw = imu->YawTotalAngle;  // 恢复时重同步，避免目标跳变
    else if (state == AXIS_LIMIT_OK)
        gimbal_ctrl_cmd->yaw = target_rad * RAD_2_DEGREE;

    // 小 Pitch：指令域是 IMU Pitch。编码器窗口只负责机械硬限位保护，
    // 瞄准范围另外在 IMU 俯仰域限制为 ±kSmallPitchImuLimitDeg。
    target_rad = gimbal_ctrl_cmd->pitch * DEGREE_2_RAD;
    state = ApplyAxisLimit(gimbal->small_pitch_motor, &gimbal->small_pitch_limit,
        gimbal->small_pitch_motor->measure.total_angle, imu->PitchTotalAngle * DEGREE_2_RAD,
        &gimbal->small_pitch_hard_fault, &target_rad);
    if (state == AXIS_LIMIT_RECOVERED)
        gimbal_ctrl_cmd->pitch = imu->PitchTotalAngle;
    else if (state == AXIS_LIMIT_OK)
        gimbal_ctrl_cmd->pitch = target_rad * RAD_2_DEGREE;
    gimbal_ctrl_cmd->pitch =
        ClampFloat(gimbal_ctrl_cmd->pitch, -kSmallPitchImuLimitDeg, kSmallPitchImuLimitDeg);
}
//TODO:现在如果运动到限位以外遥控器会无法让他回位，待解决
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
    if (!DaemonIsOnline(motor->daemon) || !(motor->dt > 0.0f) || !isfinite(measured_rad) ||
        ApplyAxisLimit(motor, limit, measured_rad, measured_rad, &gimbal->big_pitch_hard_fault,
                       &target_rad) == AXIS_LIMIT_FAULT) {
        DMMotorStop(motor);
        if (big_pitch_transition.state != BIG_PITCH_IDLE && gimbal->big_pitch_hard_fault == AXIS_LIMIT_OK)
            ResetController(controller);
        big_pitch_transition.state = BIG_PITCH_IDLE;
        return;
    }

    if (big_pitch_transition.state == BIG_PITCH_IDLE) {
        big_pitch_transition.initial_pose = pose;
        big_pitch_transition.state = BIG_PITCH_WAITING_FOR_SWITCH;
    }

    const uint8_t waiting = big_pitch_transition.state == BIG_PITCH_WAITING_FOR_SWITCH;
    if (waiting && pose == big_pitch_transition.initial_pose) {
        // 使能后先保持实测位置，切档后才开始姿态运动。限位外等待期间保持停机。
        if (measured_rad < limit->min_rad || measured_rad > limit->max_rad) {
            DMMotorStop(motor);
        } else {
            const float hold_rad = motor->stop_flag == MOTOR_STOP ? measured_rad : controller->pid_ref;
            DMMotorSetPIDRef(motor, hold_rad);
            DMMotorEnable(motor);
        }
        return;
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
    if (waiting || target_rad != big_pitch_transition.target_rad) {
        // 停机后从实测角起步，运动中从上一拍的参考角续接。
        big_pitch_transition.start_rad = motor->stop_flag == MOTOR_STOP
                                             ? measured_rad : controller->pid_ref;
        big_pitch_transition.target_rad = target_rad;
        big_pitch_transition.start_ms = now_ms;
    }
    big_pitch_transition.state = next_state;

    const float ref_rad = InterpolateBigPitch(big_pitch_transition.start_rad, target_rad,
        kBigPitchTransitionDurationMs, big_pitch_transition.start_ms, now_ms);
    if (ref_rad == target_rad)
        big_pitch_transition.start_rad = target_rad;

    DMMotorSetPIDRef(motor, ref_rad);
    DMMotorEnable(motor);
}

static void StopGimbal(void)
{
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
}

GimbalInstance *GimbalInit(Gimbal_Init_Config_s *gimbal_init_config)
{
    gimbal = calloc(1, sizeof(*gimbal));

    gimbal_ctrl_cmd = &gimbal->gimbal_ctrl_cmd;
    gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;

    gimbal->gimbal_IMU_data = INS_Init(&gimbal_init_config->imu_init_config);

    gimbal->gravity_feedforward.config = gimbal_init_config->gravity_config;
    gimbal->burst_config = gimbal_init_config->burst_config;

    // 两套 Pitch 角度环 PID：竖直档直接从 motor config 抄出基准，平放档取 pitch_pid_horizontal。
    // 速度环两档共用，不切换。
    gimbal->pitch_pid_vertical.big_pitch_angle =
        gimbal_init_config->big_pitch_motor_config.controller_param_init_config.angle_PID;
    gimbal->pitch_pid_vertical.small_pitch_angle =
        gimbal_init_config->small_pitch_motor_config.controller_param_init_config.angle_PID;
    gimbal->pitch_pid_horizontal = gimbal_init_config->pitch_pid_horizontal;
    // 未配置平放参数（MaxOut 为 0）时退回竖直参数，避免切档后输出恒零。
    if (gimbal->pitch_pid_horizontal.big_pitch_angle.MaxOut == 0.0f) {
        gimbal->pitch_pid_horizontal = gimbal->pitch_pid_vertical;
    }
    gimbal->pitch_pid_mode = 0xFFU;

    // IMU 闭环轴的指令域方向：编码器 total_angle 增大时，IMU 角度增大填 +1，减小填 -1。
    // 标定：POWER_OFF 后手动转动关节，同时观察编码器 total_angle 与 IMU 角度；
    //       两者同向变化填 +1.0f，反向填 -1.0f。填反会导致软限位窗口镜像。
    // 大 Pitch 的指令域就是编码器本身，方向固定 +1，不需要此宏。

    AxisLimit_Config_s *small_yaw_limit_config = &gimbal->small_yaw_limit;
    small_yaw_limit_config->direction = (-1.0f);//优先标定确保IMU和电机方向对应
    small_yaw_limit_config->min_rad = (-1.2f);
    small_yaw_limit_config->max_rad = (0.0f);
    small_yaw_limit_config->margin_rad = (0.10f);// 约 5.7°，超软限位多少判定硬故障

    AxisLimit_Config_s *small_pitch_limit_config = &gimbal->small_pitch_limit;
    // 编码器窗口按原标定行程，只用于机械硬限位保护；瞄准范围由 UpdateGimbalLimits 里的
    // IMU 俯仰 ±kSmallPitchImuLimitDeg 限制。
    small_pitch_limit_config->direction = (-1.0f);
    small_pitch_limit_config->min_rad = (0.5f);
    small_pitch_limit_config->max_rad = (2.8f);
    small_pitch_limit_config->margin_rad = (0.10f);

    AxisLimit_Config_s *big_pitch_limit_config = &gimbal->big_pitch_limit;
    big_pitch_limit_config->direction = 1.0f;
    big_pitch_limit_config->min_rad = UP_ANGLE-(0.70f);    // 标定的上位置，编码器值较小
    big_pitch_limit_config->max_rad = DOWN_ANGLE+0.2f;  // 标定的下位置，编码器值较大
    big_pitch_limit_config->margin_rad = (0.20f);
    gimbal->small_yaw_hard_fault = AXIS_LIMIT_OK;
    gimbal->small_pitch_hard_fault = AXIS_LIMIT_OK;
    gimbal->big_pitch_hard_fault = AXIS_LIMIT_OK;

    Motor_Init_Config_s *small_pitch_config = &gimbal_init_config->small_pitch_motor_config;
    // 反馈统一走实例内变量：默认逐周期镜像 IMU，SMALL_PITCH_FEEDBACK_ENCODER=1 时改为编码器折算。
    small_pitch_config->controller_param_init_config.other_angle_feedback_ptr =
        &gimbal->small_pitch_fb_deg;
    small_pitch_config->controller_param_init_config.other_speed_feedback_ptr =
        &gimbal->small_pitch_fb_rps;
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

    PIDInit(&gimbal->yaw_follow,&gimbal_init_config->Yaw_Follow_PID);

    gimbal->big_pitch_motor = DMMotorInit(big_pitch_config);
    DMMotorStop(gimbal->big_pitch_motor);

    gimbal->small_pitch_motor = DMMotorInit(small_pitch_config);
    DMMotorStop(gimbal->small_pitch_motor);

    // 重力+连发补偿前馈指针绑定；重力单独保留供原VOFA通道观察。
    // CURRENT_FEEDFORWARD 在速度 PID 后叠加 N*m；SPEED_FEEDFORWARD 的单位是 rad/s。
    gimbal->big_pitch_motor->motor_controller.current_feedforward_ptr =
        &gimbal->big_pitch_total_feedforward;
    gimbal->big_pitch_motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;
    gimbal->small_pitch_motor->motor_controller.current_feedforward_ptr =
        &gimbal->small_pitch_total_feedforward;
    gimbal->small_pitch_motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;

    gimbal->big_yaw_motor = DMMotorInit(big_yaw_config);
    DMMotorStop(gimbal->big_yaw_motor);

    gimbal->small_yaw_motor = DMMotorInit(small_yaw_config);
    DMMotorStop(gimbal->small_yaw_motor);

    return gimbal;
}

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
    return gimbal->small_pitch_enc_offset_deg +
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

    const float imu_deg = gimbal->gimbal_IMU_data->PitchTotalAngle;
    const float small_enc_deg = small_motor->measure.total_angle * RAD_2_DEGREE;
    const float big_enc_deg = big_motor->measure.total_angle * RAD_2_DEGREE;

    gimbal->small_pitch_latch_imu_deg = imu_deg;
    gimbal->small_pitch_enc_offset_deg = SmallPitchEncoderOffsetDeg(imu_deg, small_enc_deg, big_enc_deg);
    gimbal->small_pitch_encoder_mode = 1;

    // 目标对齐到锁存角：切入瞬间误差为 0，不会被残余偏差抽一下
    gimbal_ctrl_cmd->pitch = imu_deg;
    ClearSmallPitchPidState();
}

/* 切出连发：恢复 IMU 反馈，目标对齐到当前 IMU 角（不追、不跳） */
static void ExitSmallPitchBurstControl(void)
{
    if (!gimbal->small_pitch_encoder_mode) return;
    gimbal->small_pitch_encoder_mode = 0;
    gimbal_ctrl_cmd->pitch = gimbal->gimbal_IMU_data->PitchTotalAngle;
    ClearSmallPitchPidState();
}

/* 每周期按连发档维护反馈源，只做边沿动作 */
static void UpdateSmallPitchFeedbackSource(uint8_t burst_mode)
{
#if SMALL_PITCH_FEEDBACK_ENCODER
    if (burst_mode) {
        if (!gimbal->small_pitch_encoder_mode) EnterSmallPitchBurstControl();
    } else if (gimbal->small_pitch_encoder_mode) {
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
    if (gimbal->small_pitch_encoder_mode) {
        DMMotorInstance *small_motor = gimbal->small_pitch_motor;
        DMMotorInstance *big_motor = gimbal->big_pitch_motor;
        const float big_vel = DaemonIsOnline(big_motor->daemon) ? big_motor->measure.velocity : 0.0f;
        gimbal->small_pitch_fb_deg = SmallPitchEncoderToImuDeg(
            small_motor->measure.total_angle * RAD_2_DEGREE,
            big_motor->measure.total_angle * RAD_2_DEGREE);
        gimbal->small_pitch_fb_rps =
            gimbal->small_pitch_limit.direction * SMALL_PITCH_ENCODER_RATIO * small_motor->measure.velocity +
            BigPitchImuSign() * BIG_PITCH_ENCODER_RATIO * big_vel;
        return;
    }
#endif
    gimbal->small_pitch_fb_deg = gimbal->gimbal_IMU_data->PitchTotalAngle;
    gimbal->small_pitch_fb_rps = gimbal->gimbal_IMU_data->Gyro[0];
}

// 竖直档到位判据：实测大 Pitch 角与 UP_ANGLE 偏差小于此值才算已经竖直。
// 约 2.9°，远小于竖直与平放之间约 0.5 rad 的行程，不会误判。
static const float kPitchPidVerticalSettleRad = 0.05f;
// 切到竖直后先在软参数下稳定这么久，再切硬参数，避免残余运动被增益台阶激起抖动。
static const uint32_t kPitchPidHardDelayMs = 500U;
static uint32_t pitch_hard_settle_ms;  // 连续到位计时起点，0 表示尚未开始计时

static uint8_t BigPitchSettledAtVertical(void)
{
    const DMMotorInstance *motor = gimbal->big_pitch_motor;
    if (!(motor->dt > 0.0f))
        return 0U;
    return (fabsf(motor->measure.total_angle - UP_ANGLE) <= kPitchPidVerticalSettleRad) ? 1U : 0U;
}

// 角度环档位：平放档、以及竖直<->平放的整个行程都用平放档（软参数）；
// 竖直档下要先连续到位 kPitchPidHardDelayMs，才切回竖直档，避免刚到位还在残余运动时换增益。
// 已经切硬后，竖直档内被扰动不主动回切，避免来回抖。
static void ApplyPitchPidSet(void)
{
    const uint32_t now = HAL_GetTick();
    uint8_t want = (gimbal->pitch_pid_mode == 0U) ? 0U : 1U;

    if (gimbal_ctrl_cmd->big_pitch_pose != GIMBAL_BIG_PITCH_VERTICAL) {
        // 平放档，含下降的整个过程：立刻软。
        pitch_hard_settle_ms = 0;
        want = 1U;
    } else if (gimbal->pitch_pid_mode == 0U) {
        // 已经切硬：竖直档内保持硬参数，不因扰动回切。
        want = 0U;
    } else if (BigPitchSettledAtVertical()) {
        // 已到位：连续计时满 kPitchPidHardDelayMs 才切硬。
        if (pitch_hard_settle_ms == 0U)
            pitch_hard_settle_ms = now;
        if ((uint32_t)(now - pitch_hard_settle_ms) >= kPitchPidHardDelayMs)
            want = 0U;
    } else {
        // 还在动或没到位：保持软参数并重新计时。
        pitch_hard_settle_ms = 0;
        want = 1U;
    }

    if (want == gimbal->pitch_pid_mode)
        return;
    const PitchPidSet_s *set = want ? &gimbal->pitch_pid_horizontal : &gimbal->pitch_pid_vertical;
    PIDSwitchConfig(&gimbal->big_pitch_motor->motor_controller.angle_PID, &set->big_pitch_angle);
    PIDSwitchConfig(&gimbal->small_pitch_motor->motor_controller.angle_PID, &set->small_pitch_angle);
    gimbal->pitch_pid_mode = want;
}

// 平放档下小 Pitch 的 IMU 目标锁定为 0°（枪口保持水平），遥控器俯仰不生效；
// 竖直<->平放过渡（插值进行中）期间同样锁 0°，避免折叠过程中枪口跟着俯仰。
static void HoldPitchTargetLevel(void)
{
    const uint8_t moving = (big_pitch_transition.state == BIG_PITCH_TRACKING ||
                            big_pitch_transition.state == BIG_PITCH_RETURNING) &&
                           (HAL_GetTick() - big_pitch_transition.start_ms) < kBigPitchTransitionDurationMs;
    if (moving || gimbal_ctrl_cmd->big_pitch_pose == GIMBAL_BIG_PITCH_HORIZONTAL)
        gimbal_ctrl_cmd->pitch = 0.0f;
}

void GimbalTask(void)
{
    if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_POWER_OFF) {
        StopGimbal();
        return;
    }

    if (!gimbal_enabled) {        //保持当前姿态
        ResetController(&gimbal->big_pitch_motor->motor_controller);
        ResetController(&gimbal->small_pitch_motor->motor_controller);
        ResetController(&gimbal->big_yaw_motor->motor_controller);
        ResetController(&gimbal->small_yaw_motor->motor_controller);
        gimbal_ctrl_cmd->yaw = gimbal->gimbal_IMU_data->YawTotalAngle;
        gimbal_ctrl_cmd->pitch = gimbal->gimbal_IMU_data->PitchTotalAngle;
        gimbal_ctrl_cmd->big_yaw = gimbal->big_yaw_motor->measure.total_angle / DEGREE_2_RAD;
        // 丢掉旧锁存；若使能时已经在连发档，按当前姿态重新锁存一次
        gimbal->small_pitch_encoder_mode = 0;
        UpdateSmallPitchFeedbackSource(gimbal_ctrl_cmd->burst_feedforward_enabled);
        UpdateSmallPitchFeedback();
        gimbal_enabled = 1;
        return;
    }

    // 连发档的上升沿锁存 IMU→编码器映射，下降沿恢复 IMU 反馈
    UpdateSmallPitchFeedbackSource(gimbal_ctrl_cmd->burst_feedforward_enabled);
    // 反馈必须先于电机控制刷新；DMMotorTask 每周期读这两个变量。
    UpdateSmallPitchFeedback();

    // 姿态档位决定用哪套 Pitch PID；平放档与折叠过程中枪口保持在 0°。
    ApplyPitchPidSet();
    HoldPitchTargetLevel();

    // 必须先更新前馈，再计算两轴 PID。
    UpdatePitchFeedforward();
    
    // 小轴编码器机械限位；超过硬限位时锁存零力矩。
    UpdateGimbalLimits();
    // 小轴角度反馈为 deg，速度反馈为 rad/s；角度 PID 的输出须按 rad/s 整定。
    if (gimbal->small_yaw_hard_fault == AXIS_LIMIT_OK)
        DMMotorSetPIDRef(gimbal->small_yaw_motor, gimbal_ctrl_cmd->yaw);
    if (gimbal->small_pitch_hard_fault == AXIS_LIMIT_OK)
        DMMotorSetPIDRef(gimbal->small_pitch_motor, gimbal_ctrl_cmd->pitch);
    UpdateBigPitch();

    DMMotorSetPIDRef(gimbal->big_yaw_motor, gimbal_ctrl_cmd->big_yaw * DEGREE_2_RAD);

    if (gimbal->small_pitch_hard_fault == AXIS_LIMIT_OK)
        DMMotorEnable(gimbal->small_pitch_motor);
    DMMotorEnable(gimbal->big_yaw_motor);
    if (gimbal->small_yaw_hard_fault == AXIS_LIMIT_OK)
        DMMotorEnable(gimbal->small_yaw_motor);
}
