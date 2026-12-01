#include "robot.h"
#include "robot_config.h"

static RobotInstance robot;

void RobotInit(void)
{
    Chassis_Init_Config_s chassis_config = {0};
    robot.chassis = ChassisInit(&chassis_config);
}

void RobotTask(void)
{
    ChassisTask();
}
