#include "robot.h"
#include "robot_config.h"

static RobotInstance robot;

/**
 * @brief 将已减去中位偏置的 DBUS 通道换算为归一化杆量。
 * @param[in] input 原始通道计数，正常满杆为 ±660。
 * @return 中心死区（含边界）内返回零，其余按原符号除以 660。
 */
static float RemoteAxis(int16_t input)
{
    if (input >= -10 && input <= 10)
    {
        return 0.0f;
    }
    return (float)input / 660.0f;
}

void RobotInit(void)
{
    ChassisInit(&robot.chassis, &chassis_config);
    robot.remote = RemoteControlInit(&huart5);
    robot.cmd_pub = PubRegister(CHASSIS_CMD_TOPIC, sizeof(Chassis_Ctrl_Cmd_s));
}

void RobotTask(void)
{
    const RC_ctrl_t *remote = &robot.remote[TEMP];
    // 每周期从失能、零杆量开始填充，使切档时未使用的通道自然回零。
    Chassis_Ctrl_Cmd_s cmd = {.mode = CHASSIS_OFF};

    if (RemoteControlIsOnline())
    {
        if (switch_is_mid(remote->rc.switch_right))
        {
            cmd.mode = CHASSIS_LIFT_GUIDE;
            cmd.lift = RemoteAxis(remote->rc.rocker_r1);
            cmd.guide = -RemoteAxis(remote->rc.rocker_r_);
        }
        else if (switch_is_up(remote->rc.switch_right))
        {
            cmd.mode = CHASSIS_TRACTION;
            cmd.side_3508 = RemoteAxis(remote->rc.rocker_r1);
            cmd.side_2006 = -RemoteAxis(remote->rc.rocker_r_);
        }
        // 左摇杆纵轴按实车前进方向取反；拨轮保留原符号，在底盘解算时处理转向。
        cmd.forward = -RemoteAxis(remote->rc.rocker_l1);
        cmd.left = RemoteAxis(remote->rc.rocker_l_);
        cmd.dial = RemoteAxis(remote->rc.dial);
    }

    // 先消费上周期的 armed，再保存本周期的拨杆位置。持续上拨或以左上档进入中档均不会重触发。
    cmd.start_step = cmd.mode == CHASSIS_LIFT_GUIDE && robot.first_step_armed && switch_is_up(remote->rc.switch_left);
    robot.first_step_armed = cmd.mode == CHASSIS_LIFT_GUIDE &&
                             (switch_is_mid(remote->rc.switch_left) || switch_is_down(remote->rc.switch_left));

    PubPushMessage(robot.cmd_pub, &cmd);
    ChassisTask(&robot.chassis);
}
