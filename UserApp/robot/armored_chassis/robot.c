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
    // 串口中断会整帧更新 DBUS，本周期所有控制量取自同一帧。
    RC_ctrl_t remote;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    remote.rc = robot.remote[TEMP].rc;
    const bool online = RemoteControlIsOnline();
    __set_PRIMASK(primask);

    // DBUS 拨杆为两位，唯一非法值 0 也是首帧前的初值。
    const bool all_stop = !online || switch_is_off(remote.rc.switch_left) ||
                          switch_is_off(remote.rc.switch_right) || switch_is_down(remote.rc.switch_right);
    Chassis_Ctrl_Cmd_s cmd = {.mode = CHASSIS_OFF};

    if (!all_stop && switch_is_down(remote.rc.switch_left))
    {
        if (switch_is_mid(remote.rc.switch_right))
        {
            cmd.mode = CHASSIS_LIFT_GUIDE;
            cmd.lift = RemoteAxis(remote.rc.rocker_r1);
            cmd.guide = -RemoteAxis(remote.rc.rocker_r_);
        }
        else
        {
            cmd.mode = CHASSIS_TRACTION;
            cmd.side_3508 = RemoteAxis(remote.rc.rocker_r1);
            cmd.side_2006 = -RemoteAxis(remote.rc.rocker_r_);
        }
        // 左摇杆纵轴按实车前进方向取反；拨轮保留原符号，在底盘解算时处理转向。
        cmd.forward = -RemoteAxis(remote.rc.rocker_l1);
        cmd.left = RemoteAxis(remote.rc.rocker_l_);
        cmd.dial = RemoteAxis(remote.rc.dial);
    }
    else if (!all_stop && robot.chassis_mode != CHASSIS_OFF)
    {
        cmd.mode = CHASSIS_HOLD;
    }
    robot.chassis_mode = cmd.mode;

    PubPushMessage(robot.cmd_pub, &cmd);
    ChassisTask(&robot.chassis);
}
