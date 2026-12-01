#include "robot.h"
#include "robot_config.h"

static RobotInstance robot;

void RobotInit(void)
{
    robot.chassis = ChassisInit(&chassis_init_config);
}

void RobotTask(void)
{
    ChassisTask();
}
