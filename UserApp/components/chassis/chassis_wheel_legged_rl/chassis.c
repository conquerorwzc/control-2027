#include "chassis.h"
#include "rl_vofa.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "ins_task.h"
#include "kinematics.h"
#include "rl_policy.h"
#include "user_lib.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

static ChassisInstance *chassis;
static unsigned policy_phase;
static bool motor_ref_ready;

static void LegInit(LegInstance *leg, Leg_Init_Config_s *config, const Leg_Param_s *param)
{
    leg->leg_param = param;
    for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
    {
        leg->offset_rad[joint] = config->offset_rad[joint];
        Motor_Init_Config_s *motor_config = &config->joint_motor_config[joint];
        leg->joint_motor[joint] = DMMotorInit(motor_config);
        DMMotorStop(leg->joint_motor[joint]);
    }
    leg->wheel_motor = DJIMotorInit(&config->wheel_motor_config);
    DJIMotorStop(leg->wheel_motor);
}

ChassisInstance *ChassisInit(Chassis_Init_Config_s *config)
{
    chassis = zmalloc(sizeof(*chassis));
    for (unsigned side = 0; side < LEG_COUNT; ++side)
        LegInit(&chassis->leg[side], &config->leg_init_config[side], &config->leg_param);

    chassis->imu = INS_Init(&config->imu_config);
    if (!PolicyInit(&chassis->policy))
        LOGERROR("CubeAI initialization failed");
    policy_phase = 0;
    return chassis;
}


static void SendMotor(const float motor_ref[6])
{
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        const float *leg_ref = &motor_ref[side * (JOINT_COUNT + 1)];
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
        {
            DMMotorInstance *motor = leg->joint_motor[joint];
            const float encoder_target = leg->offset_rad[joint] - leg_ref[joint];
            DMMotorSetPIDRef(motor, motor->measure.total_angle +
                                    remainderf(encoder_target - motor->measure.total_angle, PI2));
            DMMotorEnable(motor);
        }

        DJIMotorSetPIDRef(leg->wheel_motor,
                          leg_ref[JOINT_COUNT] * leg->leg_param->wheel_reduction_ratio * RAD_2_DEGREE);
        DJIMotorEnable(leg->wheel_motor);
    }
}

static void ClearMotorPID(Motor_Controller_s *controller)
{
    controller->final_output = 0.0f;
    controller->pid_ref = 0.0f;
    PIDClear(&controller->angle_PID);
    PIDClear(&controller->speed_PID);
    PIDClear(&controller->current_PID);
}

static void UpdatePolicyState(void)
{
    PolicyState *state = &chassis->policy.state;
    const Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    const float gravity_n[3] = {0.0f, 0.0f, -1.0f};
    state->command[0] = cmd->vx_m_s;
    state->command[1] = cmd->vy_m_s;
    state->command[2] = cmd->wz_rad_s;
    state->command[3] = cmd->height_m;
    // Body-frame rad/s used by the EKF prediction, including its estimated gyro bias correction.
    memcpy(state->gyro_rad_s, QEKF_INS.Gyro, sizeof(state->gyro_rad_s));
    EarthFrameToBodyFrame(gravity_n, state->gravity_b, chassis->imu->q);

    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        const LegInstance *leg = &chassis->leg[side];
        const unsigned first_axis = side * (JOINT_COUNT + 1);
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
        {
            state->hip_delta_rad[side * JOINT_COUNT + joint] =
                PolicyHipDeltaRad(leg->offset_rad[joint], leg->joint_motor[joint]->measure.total_angle);
            state->velocity_rad_s[first_axis + joint] = -leg->joint_motor[joint]->measure.velocity;
        }
        state->velocity_rad_s[first_axis + JOINT_COUNT] =
            leg->wheel_motor->measure.speed_aps * DEGREE_2_RAD / leg->leg_param->wheel_reduction_ratio;
    }
}

// Diagnostic B: unity DC gain, 0.75 gain at 11.5 Hz, sampled on policy ticks only.
static float PolicyPitchRate(float x, bool reset)
{
    const float b0 = 0.9719599389f, b1 = -1.3319568574f, b2 = 0.8037195722f;
    const float a1 = -1.3319568574f, a2 = 0.7756795110f;
    static float z1, z2;
    if (reset) {
        z1 = (1.0f - b0) * x;
        z2 = (b2 - a2) * x;
    }
    float y = b0*x + z1;
    z1 = b1*x - a1*y + z2;
    z2 = b2*x - a2*y;
    return y;
}

void ChassisTask(void)
{
    UpdateLegKinematic(&chassis->leg[LEFT]);
    UpdateLegKinematic(&chassis->leg[RIGHT]);
    const uint32_t read_us = (uint32_t)DWT_GetTimeline_us();
    UpdatePolicyState();
    Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    PolicyType requested_type;
    const Chassis_Mode_e effective_mode = RlVofaGuard(chassis) ? CHASSIS_POWER_OFF : cmd->chassis_mode;
    switch (effective_mode)
    {
        case CHASSIS_FLAT: requested_type = POLICY_P1_LOCOMOTION; break;
        case CHASSIS_SPIN: requested_type = POLICY_P2_SPIN; break;
        case CHASSIS_JUMP: requested_type = POLICY_P3_JUMP; break;
        case CHASSIS_POWER_OFF:
        default:
            RlVofaOff();
            motor_ref_ready = false;
            for (unsigned side = 0; side < LEG_COUNT; ++side)
            {
                LegInstance *leg = &chassis->leg[side];
                for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
                {
                    DMMotorStop(leg->joint_motor[joint]);
                    ClearMotorPID(&leg->joint_motor[joint]->motor_controller);
                }
                DJIMotorStop(leg->wheel_motor);
                ClearMotorPID(&leg->wheel_motor->motor_controller);
            }
            chassis->policy.history_ready = false;
            memset(chassis->policy.state.action, 0, sizeof(chassis->policy.state.action));
            policy_phase = 0;
            return;
    }
    if (PolicySelect(&chassis->policy, requested_type))
        policy_phase = 0;
    if (policy_phase == 0) {
        float *pitch = &chassis->policy.state.gyro_rad_s[1];
        *pitch = PolicyPitchRate(*pitch, !chassis->policy.history_ready);
        if (PolicyRun(&chassis->policy, cmd->motor_ref)) {
            motor_ref_ready = true;
            RlVofaPolicy(chassis, read_us);
        }
    }
    policy_phase = (policy_phase + 1) % 5;
    if (motor_ref_ready)
        SendMotor(cmd->motor_ref);
}
