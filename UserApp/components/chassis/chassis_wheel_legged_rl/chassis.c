#include "chassis.h"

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
            leg->joint_motor[joint] = DMMotorInit(&config->leg_init_config[side].joint_motor_config[joint]);
            DMMotorStop(leg->joint_motor[joint]);
        }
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

void ChassisTask(void)
{
    ChassisUpdate();
}
