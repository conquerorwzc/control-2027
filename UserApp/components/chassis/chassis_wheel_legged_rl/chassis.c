#include "chassis.h"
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


static void ChassisActuate(void)
{
    const Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        const float *leg_ref = &cmd->motor_ref[side * (JOINT_COUNT + 1)];
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
        {
            DMMotorInstance *motor = leg->joint_motor[joint];
            const float angle_rad = motor->measure.total_angle;
            const float encoder_target = leg->offset_rad[joint] - leg_ref[joint];
            const float error_rad = remainderf(encoder_target - angle_rad, PI2);
            DMMotorSetPIDRef(motor, angle_rad + error_rad);
            DMMotorEnable(motor);
        }

        const float motor_target_deg_s =
            leg_ref[JOINT_COUNT] * leg->leg_param->wheel_reduction_ratio * RAD_2_DEGREE;
        DJIMotorSetPIDRef(leg->wheel_motor, motor_target_deg_s);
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
    memcpy(state->gyro_rad_s, chassis->imu->Gyro, sizeof(state->gyro_rad_s));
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

void ChassisTask(void)
{
    UpdateLegKinematic(&chassis->leg[LEFT]);
    UpdateLegKinematic(&chassis->leg[RIGHT]);
    UpdatePolicyState();
    Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    PolicyType requested_type;
    switch (cmd->chassis_mode)
    {
        case CHASSIS_FLAT: requested_type = POLICY_P1_LOCOMOTION; break;
        case CHASSIS_SPIN: requested_type = POLICY_P2_SPIN; break;
        case CHASSIS_JUMP: requested_type = POLICY_P3_JUMP; break;
        case CHASSIS_POWER_OFF:
        default:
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
    if (policy_phase == 0 && PolicyRun(&chassis->policy, cmd->motor_ref))
        ChassisActuate();
    policy_phase = (policy_phase + 1) % 5;
}
