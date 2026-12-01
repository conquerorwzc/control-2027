#include "robot.h"
#include "robot_config.h"

static RobotInstance robot;

void RobotInit(void)
{
    Chassis_Init_Config_s chassis_config = {
        .imu_config = CHASSIS_IMU_INIT_CONFIG,
    };
    robot.chassis = ChassisInit(&chassis_config);
}

void RobotTask(void)
{
    ChassisTask();
}
