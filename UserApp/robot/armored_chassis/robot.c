#include "robot.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>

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

/** @brief CANCommGet 返回中断更新的缓冲区，复制期间避免跨帧。 */
static void ReadFeedback(CANCommInstance *comm, void *feedback)
{
    if (!CANCommHasReceived(comm) || !CANCommIsOnline(comm))
        return;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(feedback, CANCommGet(comm), comm->recv_data_len);
    __set_PRIMASK(primask);
}

/** @brief 两条下行周期相同，共用一次 10 ms 门控，切档和全停时也持续发送。 */
static void SendBoardInputs(const RC_ctrl_t *remote, bool all_stop)
{
    static uint32_t last_send_ms;
    const uint32_t now_ms = HAL_GetTick();
    if (now_ms - last_send_ms < (uint32_t)ARMORED_LAUNCHER_INPUT_PERIOD_MS)
        return;
    last_send_ms = now_ms;

    ArmoredChassisToLauncher_s launcher = {
        .switch_left = remote->rc.switch_left,
        .switch_right = remote->rc.switch_right,
        .all_stop = all_stop,
        .gimbal_yaw_cmd = remote->rc.rocker_r_,
        .gimbal_pitch_cmd = remote->rc.rocker_r1,
        .fire_stick = remote->rc.rocker_l1,
        .dial = remote->rc.dial,
    };

    // INS 任务和裁判串口中断会更新数据，临界区内只取快照。
    attitude_t attitude = {0};
    const referee_info_t *referee = robot.referee;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    INS_GetAttitude(&attitude);
    launcher.shooter_42mm_heat = referee->PowerHeatData.shooter_42mm_barrel_heat;
    launcher.shooter_barrel_heat_limit = referee->GameRobotState.shooter_barrel_heat_limit;
    launcher.shooter_barrel_cooling_value = referee->GameRobotState.shooter_barrel_cooling_value;
    launcher.cooling_buff = referee->Buff.cooling_buff;
    launcher.projectile_allowance_42mm = referee->ProjectileAllowance.projectile_allowance_42mm;
    const float speed_m_s = referee->ShootData.initial_speed;
    __set_PRIMASK(primask);

    // INS 单圈偏航为 ±180°，先舍入到 0.1° 再映射到 [0, 3600)。
    const int32_t yaw_x10 = lroundf(attitude.Yaw * 10.0f);
    launcher.chassis_yaw_x10 = (uint16_t)((yaw_x10 + 3600) % 3600);
    launcher.chassis_pitch_x10 = (int16_t)lroundf(attitude.Pitch * 10.0f);
    launcher.initial_speed_x100 = (uint16_t)lroundf(speed_m_s * 100.0f);

    ArmoredChassisToArm_s arm = {
        .switch_left = remote->rc.switch_left,
        .switch_right = remote->rc.switch_right,
        .all_stop = all_stop,
        .rocker_l1 = remote->rc.rocker_l1,
        .rocker_l_ = remote->rc.rocker_l_,
        .rocker_r1 = remote->rc.rocker_r1,
        .rocker_r_ = remote->rc.rocker_r_,
    };
    CANCommSend(robot.launcher_comm, (uint8_t *)&launcher);
    CANCommSend(robot.arm_comm, (uint8_t *)&arm);
}

void RobotInit(void)
{
    INS_Init(&imu_config);
    ChassisInit(&robot.chassis, &chassis_config);
    robot.remote = RemoteControlInit(&huart5);
    robot.referee = RefereeInit(&huart7);
    robot.cmd_pub = PubRegister(CHASSIS_CMD_TOPIC, sizeof(Chassis_Ctrl_Cmd_s));
    robot.launcher_comm = CANCommInit(&launcher_comm_config);
    robot.arm_comm = CANCommInit(&arm_comm_config);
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
            // 此时左拨杆在下档、右拨杆在上档。chassis_mode 仍保存上一周期的模式。
            // 仅从底盘中档进入上档时发一次指令。上电、失联恢复或从其他机构切回时，
            // 即使右拨杆已在上档，也要先回中再上拨才能触发。
            cmd.start_traction = robot.chassis_mode == CHASSIS_LIFT_GUIDE;
            // 保留原手动勾取、牵引映射，半自动期间不叠加摇杆指令。
            // cmd.side_3508 = RemoteAxis(remote.rc.rocker_r1);
            // cmd.side_2006 = -RemoteAxis(remote.rc.rocker_r_);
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
    // 必须在本周期的拨杆判断结束后更新，否则会丢失中档到上档的变化。
    robot.chassis_mode = cmd.mode;

    // 发布后同周期消费。下一周期 start_traction 随 cmd 重新初始化，动作进度由 SideTask 保存。
    PubPushMessage(robot.cmd_pub, &cmd);
    ChassisTask(&robot.chassis);

    ReadFeedback(robot.launcher_comm, &robot.launcher_feedback);
    ReadFeedback(robot.arm_comm, &robot.arm_feedback);
    SendBoardInputs(&remote, all_stop);
}
