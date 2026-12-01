#include "robot.h"
#include "robot_config.h"

void RobotInit(void)
{
    ChassisInit();
}

void RobotTask(void)
{
    ChassisTask();
}
