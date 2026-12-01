#include "chassis.h"

#include <math.h>

#include "kinematics.h"
#include "user_lib.h"

static ChassisInstance *chassis;
static const Chassis_Init_Config_s *chassis_config;

ChassisInstance *ChassisInit(Chassis_Init_Config_s *config)
{
    chassis = zmalloc(sizeof(*chassis));
    chassis_config = config;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        leg->leg_param = &config->leg_param;
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
        {
            Motor_Init_Config_s *motor_config = &config->leg_init_config[side].joint_motor_config[joint];
            motor_config->controller_param_init_config.other_angle_feedback_ptr = &leg->joint_angle_rad[joint];
            leg->joint_motor[joint] = DMMotorInit(motor_config);
            DMMotorStop(leg->joint_motor[joint]);
        }
        leg->wheel_motor = DJIMotorInit(&config->leg_init_config[side].wheel_motor_config);
        DJIMotorStop(leg->wheel_motor);
    }
    return chassis;
}

static void ChassisUpdate(void)
{
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        const float *zero_rad = chassis_config->leg_init_config[side].joint_zero_rad;
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
            leg->joint_angle_rad[joint] = leg->joint_motor[joint]->measure.total_angle - zero_rad[joint];
        UpdateLegKinematic(leg);
    }
}

static void ChassisActuate(void)
{
    const Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    const float wheel_limit_rad_s = chassis_config->wheel_target_limit_rad_s;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
        {
            DMMotorInstance *motor = leg->joint_motor[joint];
            if (cmd->actuators_enabled)
            {
                const float angle_rad = leg->joint_angle_rad[joint];
                const float error_rad = remainderf(cmd->joint_target_rad[side][joint] - angle_rad, 2.0f * PI);
                DMMotorSetPIDRef(motor, angle_rad + error_rad);
                DMMotorEnable(motor);
            }
            else
                DMMotorStop(motor);
        }

        if (cmd->actuators_enabled)
        {
            const float target_rad_s = float_constrain(cmd->wheel_target_rad_s[side], -wheel_limit_rad_s, wheel_limit_rad_s);
            DJIMotorSetPIDRef(leg->wheel_motor, target_rad_s * chassis_config->wheel_motor_deg_s_per_rad_s);
            DJIMotorEnable(leg->wheel_motor);
        }
        else
            DJIMotorStop(leg->wheel_motor);
    }
}

void ChassisTask(void)
{
    ChassisUpdate();
    ChassisActuate();
}
