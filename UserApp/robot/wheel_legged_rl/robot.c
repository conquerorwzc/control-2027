#include "robot.h"
#include "rl_vofa.h"
#include "bsp_dwt.h"
#include "robot_config.h"
#include "user_lib.h"

static RobotInstance *robot;
static Chassis_Ctrl_Cmd_s *chassis_ctrl_cmd;

// 平地直腿时，机体原点高度 = 髋到轮轴的腿长 + 轮半径 - 髋相对机体原点的高度。
static const float leg_length_to_height_m = 0.060f - 0.100f;

static void RemoteControlSet(void)
{
    static const float max_vx_m_s = 2.5f;
    static const float max_wz_rad_s = 6.0f;
    static const float stick_full_scale = 660.0f;

    const RC_ctrl_t *rc = &robot->rc_data[TEMP];
    float leg_length_m;
    switch (rc->rc.switch_left)
    {
        case RC_SW_DOWN: leg_length_m = 0.20f; break;
        case RC_SW_MID:  leg_length_m = 0.25f; break;
        case RC_SW_UP:   leg_length_m = 0.30f; break;
        default:
            chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
            return;
    }
    chassis_ctrl_cmd->height_m = leg_length_m + leg_length_to_height_m;
    chassis_ctrl_cmd->chassis_mode = CHASSIS_FLAT;
    chassis_ctrl_cmd->vx_m_s = (float)rc->rc.rocker_l1 / stick_full_scale * max_vx_m_s;
    chassis_ctrl_cmd->wz_rad_s = (float)rc->rc.rocker_r_ / stick_full_scale * max_wz_rad_s;
}

static void EmergencyHandler(void)
{
    if (!RemoteControlIsOnline() || switch_is_down(robot->rc_data[TEMP].rc.switch_right) )
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;

    if (chassis_ctrl_cmd->chassis_mode == CHASSIS_POWER_OFF)
    {
        chassis_ctrl_cmd->vx_m_s = 0.0f;
        chassis_ctrl_cmd->vy_m_s = 0.0f;
        chassis_ctrl_cmd->wz_rad_s = 0.0f;
    }
}

void RobotInit(void)
{
    robot = zmalloc(sizeof(*robot));
    robot->chassis = ChassisInit(&chassis_init_config);
    robot->rc_data = RemoteControlInit(&huart5);
    if (RL_VOFA_ENABLED)
        RlVofaInit(RL_VOFA_BAUD);
    chassis_ctrl_cmd = &robot->chassis->chassis_ctrl_cmd;

    chassis_ctrl_cmd->vx_m_s = 0.0f;
    chassis_ctrl_cmd->vy_m_s = 0.0f;  // P1 保留横移输入，当前填零。
    chassis_ctrl_cmd->wz_rad_s = 0.0f;
    chassis_ctrl_cmd->height_m = 0.25f + leg_length_to_height_m;
    chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
}

static void RobotCMDTask(void)
{
    RemoteControlSet();
    EmergencyHandler();
}

void RobotTask(void)
{
    const uint32_t start = RL_VOFA_ENABLED ? (uint32_t)DWT_GetTimeline_us() : 0;
    RobotCMDTask();
    ChassisTask();
    if (RL_VOFA_ENABLED)
        RlVofaTick(robot->chassis, start, (uint32_t)DWT_GetTimeline_us());
}
