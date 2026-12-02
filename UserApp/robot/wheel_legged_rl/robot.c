#include "robot.h"
#include "robot_config.h"
#include "user_lib.h"

static RobotInstance *robot;
static Chassis_Ctrl_Cmd_s *chassis_ctrl_cmd;

static void RemoteControlSet(void)
{
    static const float max_vx_m_s = 2.5f;
    static const float max_wz_rad_s = 6.0f;
    static const float stick_full_scale = 660.0f;

    const RC_ctrl_t *rc = &robot->rc_data[TEMP];
    // 左拨杆中档选择 P1 平地。
    if (switch_is_mid(rc->rc.switch_left))
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_FLAT;
        chassis_ctrl_cmd->vx_m_s = (float)rc->rc.rocker_l1 / stick_full_scale * max_vx_m_s;
        chassis_ctrl_cmd->wz_rad_s = (float)rc->rc.rocker_r_ / stick_full_scale * max_wz_rad_s;
    }
    else
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
}

static void EmergencyHandler(void)
{
    if (!RemoteControlIsOnline() || !switch_is_up(robot->rc_data[TEMP].rc.switch_right))
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;

    if (chassis_ctrl_cmd->chassis_mode == CHASSIS_POWER_OFF)
    {
        chassis_ctrl_cmd->vx_m_s = 0.0f;
        chassis_ctrl_cmd->vy_m_s = 0.0f;
        chassis_ctrl_cmd->wz_rad_s = 0.0f;
        chassis_ctrl_cmd->actuators_enabled = false;
    }
}

void RobotInit(void)
{
    robot = zmalloc(sizeof(*robot));
    robot->rc_data = RemoteControlInit(&huart5);
    robot->chassis = ChassisInit(&chassis_init_config);
    chassis_ctrl_cmd = &robot->chassis->chassis_ctrl_cmd;

    chassis_ctrl_cmd->vx_m_s = 0.0f;
    chassis_ctrl_cmd->vy_m_s = 0.0f;  // P1 保留横移输入，当前填零。
    chassis_ctrl_cmd->wz_rad_s = 0.0f;
    chassis_ctrl_cmd->height_m = 0.32f;
    chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    chassis_ctrl_cmd->actuators_enabled = false;
}

static void RobotCMDTask(void)
{
    RemoteControlSet();
    EmergencyHandler();
}

void RobotTask(void)
{
    RobotCMDTask();
    ChassisTask();
}
