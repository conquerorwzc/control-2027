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
static const Chassis_Init_Config_s *chassis_config;
static unsigned policy_phase;
static bool startup_pose_ready;

static void LegInit(LegInstance *leg, Leg_Init_Config_s *config, const Leg_Param_s *param)
{
    leg->leg_param = param;
    for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
    {
        Motor_Init_Config_s *motor_config = &config->joint_motor_config[joint];
        motor_config->controller_param_init_config.other_angle_feedback_ptr = &leg->joint_angle_rad[joint];
        leg->joint_motor[joint] = DMMotorInit(motor_config);
        DMMotorStop(leg->joint_motor[joint]);
    }
    leg->wheel_motor = DJIMotorInit(&config->wheel_motor_config);
    DJIMotorStop(leg->wheel_motor);
}

ChassisInstance *ChassisInit(Chassis_Init_Config_s *config)
{
    chassis = zmalloc(sizeof(*chassis));
    chassis_config = config;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
        LegInit(&chassis->leg[side], &config->leg_init_config[side], &config->leg_param);

    chassis->imu = INS_Init(&config->imu_config);
    if (!PolicyInit(&chassis->policy))
        LOGERROR("CubeAI initialization failed");
    policy_phase = 0;
    startup_pose_ready = false;
    return chassis;
}

static bool ChassisUpdate(void)
{
    if (!startup_pose_ready)
    {
        for (unsigned side = 0; side < LEG_COUNT; ++side)
            for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
                if (chassis->leg[side].joint_motor[joint]->feed_cnt == 0)
                    return false;
    }

    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
            leg->joint_angle_rad[joint] = leg->joint_motor[joint]->measure.total_angle -
                                          chassis_config->leg_init_config[side].joint_zero_rad[joint];
        UpdateLegKinematic(leg);
    }

    if (!startup_pose_ready)
    {
        // 四髋有反馈后，用实车上电时的杆角初始化位置目标。
        for (unsigned side = 0; side < LEG_COUNT; ++side)
            memcpy(chassis->chassis_ctrl_cmd.joint_target_rad[side], chassis->leg[side].joint_angle_rad,
                   sizeof(chassis->leg[side].joint_angle_rad));
        startup_pose_ready = true;
    }
    return true;
}

static void ChassisActuate(bool enabled)
{
    const Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
        {
            DMMotorInstance *motor = leg->joint_motor[joint];
            if (enabled)
            {
                const float angle_rad = leg->joint_angle_rad[joint];
                const float error_rad = remainderf(cmd->joint_target_rad[side][joint] - angle_rad, 2.0f * PI);
                DMMotorSetPIDRef(motor, angle_rad + error_rad);
                DMMotorEnable(motor);
            }
            else
                DMMotorStop(motor);
        }

        if (enabled)
        {
            const float motor_target_deg_s =
                cmd->wheel_target_rad_s[side] * leg->leg_param->wheel_reduction_ratio * RAD_2_DEGREE;
            DJIMotorSetPIDRef(leg->wheel_motor, motor_target_deg_s);
            DJIMotorEnable(leg->wheel_motor);
        }
        else
            DJIMotorStop(leg->wheel_motor);
    }
}

static void ChassisUpdatePolicyState(void)
{
    PolicyState *state = &chassis->policy.state;
    const Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    const float gravity_n[3] = {0.0f, 0.0f, -1.0f};
    // CAD 零位对应的实车杆角，左右共用。策略观测零点为训练默认髋角。
    static const float firmware_at_cad_zero[JOINT_COUNT] = {[FRONT] = 0.0f, [REAR] = 2.89622149f};
    static const float default_hip_rad = -0.12268558214f;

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
            // CAD 与杆角正向相反，先按 CAD 坐标取圈，再减训练默认角。
            const float cad_rad = remainderf(firmware_at_cad_zero[joint] - leg->joint_angle_rad[joint], 2.0f * PI);
            state->hip_delta_rad[side * JOINT_COUNT + joint] = cad_rad - default_hip_rad;
            state->velocity_rad_s[first_axis + joint] = -leg->joint_motor[joint]->measure.velocity;
        }
        state->velocity_rad_s[first_axis + JOINT_COUNT] =
            leg->wheel_motor->measure.speed_aps * DEGREE_2_RAD / leg->leg_param->wheel_reduction_ratio;
    }
}

static bool ChassisRunPolicy(void)
{
    ChassisUpdatePolicyState();
    const Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    switch (cmd->chassis_mode)
    {
        case CHASSIS_FLAT: PolicySelect(&chassis->policy, POLICY_P1_LOCOMOTION); break;
        case CHASSIS_SPIN: PolicySelect(&chassis->policy, POLICY_P2_SPIN); break;
        case CHASSIS_JUMP: PolicySelect(&chassis->policy, POLICY_P3_JUMP); break;
        case CHASSIS_POWER_OFF:
            chassis->policy.history_ready = false;
            memset(chassis->policy.state.action, 0, sizeof(chassis->policy.state.action));
        default:
            policy_phase = 0;
            return false;
    }
    if (policy_phase == 0)
        (void)PolicyRun(&chassis->policy);
    policy_phase = (policy_phase + 1) % 5;
    return true;
}

void ChassisTask(void)
{
    const bool control_ready = ChassisUpdate() && ChassisRunPolicy();
    ChassisActuate(control_ready && chassis->chassis_ctrl_cmd.actuators_enabled);
}
