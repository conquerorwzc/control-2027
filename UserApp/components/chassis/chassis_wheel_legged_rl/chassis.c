#include "chassis.h"

#include "kinematics.h"

static ChassisInstance chassis;
static LegInstance legs[LEG_COUNT];
static const Chassis_Init_Config_s *chassis_config;

ChassisInstance *ChassisInit(Chassis_Init_Config_s *config)
{
    chassis_config = config;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        legs[side].leg_param = &config->leg_param;
        chassis.leg[side] = &legs[side];
    }
    return &chassis;
}

void ChassisTask(void)
{
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = chassis.leg[side];
        const DMMotorInstance *front = leg->joint_motor[FRONT];
        const DMMotorInstance *rear = leg->joint_motor[REAR];
        if (!front || !rear)
        {
            leg->geometry_valid = false;
            continue;
        }

        const float front_angle_rad = front->measure.total_angle;
        const float rear_angle_rad = rear->measure.total_angle;

        const float *zero_rad = chassis_config->leg_init_config[side].joint_zero_rad;
        leg->joint_angle_rad[FRONT] = front_angle_rad - zero_rad[FRONT];
        leg->joint_angle_rad[REAR] = rear_angle_rad - zero_rad[REAR];
        UpdateLegKinematic(leg);
    }
}
