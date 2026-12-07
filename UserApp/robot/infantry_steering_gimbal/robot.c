#include "robot.h"

#include <math.h>

#include "bsp_dwt.h"
#include "daemon.h"
#include "general_def.h"
#include "robot_config.h"
#include "vofa.h"


static RobotInstance robot_instance;
static RobotInstance *robot = &robot_instance;

CANCommInstance *can_comm_instance = NULL;
static Int16ToBytes transmit_data;

//连发模式切换
static uint8_t UpdateBurstSelection(uint8_t left, int16_t dial, uint8_t control_enabled)
{
    static uint8_t burst_selected;
    if (!control_enabled || !switch_is_up(left))
        burst_selected = 0;
    else if (dial < -100)
        burst_selected = 0;
    else if (dial > 100)
        burst_selected = 1;
    return burst_selected;
}

// 双 Yaw 联动：小 Yaw 相对机械中位的偏角，单位 deg。
// DM-J4310 的累计角度反馈为 rad，这里统一换成 deg，与 Yaw_Follow_PID 的增益单位对应。
static float Delta_Yaw(const GimbalInstance *gimbal_ins)
{
    const float small_yaw_deg = gimbal_ins->small_yaw_motor->measure.total_angle / DEGREE_2_RAD;
    return small_yaw_deg - ALIGN_DEG;
}

static void RemoteControlSet(void)
{
    Gimbal_Ctrl_Cmd_s *gimbal_cmd = &robot->gimbal->gimbal_ctrl_cmd;

    static uint32_t load_period_ms = LOADER_STEP_PERIOD_MID_MS;
    Shoot_Ctrl_Cmd_s *shoot_cmd = &robot->shoot->shoot_ctrl_cmd;
    *shoot_cmd = (Shoot_Ctrl_Cmd_s){0};

    robot->robot_mode = ROBOT_POWER_OFF;
    gimbal_cmd->gimbal_mode = GIMBAL_POWER_OFF;
    gimbal_cmd->burst_feedforward_enabled = 0;          //连发前馈
    if (robot->rc_data == NULL || !RemoteControlIsOnline())
    {
        // load_period_ms = LOADER_STEP_PERIOD_MID_MS;
        UpdateBurstSelection(0, 0, 0);
        return;
    }

    uint8_t left = robot->rc_data[TEMP].rc.switch_left;
    uint8_t right = robot->rc_data[TEMP].rc.switch_right;
    if (switch_is_off(left) || switch_is_off(right))
    {
        // load_period_ms = LOADER_STEP_PERIOD_MID_MS;
        UpdateBurstSelection(0, 0, 0);
        return;
    }


    // 左中只开摩擦轮，左上拨弹；拨轮负向选 700 ms 位置步进，正向选 20 Hz 速度连发。
    if (switch_is_mid(left) || switch_is_up(left))
    {
        shoot_cmd->shoot_mode = SHOOT_ON;
        shoot_cmd->friction_mode = FRICTION_ON;
        shoot_cmd->friction_speed = FRICTION_SPEED_MID_APS;
        robot->robot_mode = ROBOT_POWER_ON;
    }

    if (switch_is_up(left))
    {
        if (robot->rc_data[TEMP].rc.dial < -100)
            load_period_ms = LOADER_STEP_PERIOD_MID_MS;
        else if (robot->rc_data[TEMP].rc.dial > 100)
            load_period_ms = LOADER_STEP_PERIOD_UP_MS;
        shoot_cmd->load_mode = load_period_ms == LOADER_STEP_PERIOD_MID_MS ? LOAD_1_BULLET : LOAD_BURSTFIRE;
        shoot_cmd->load_period_ms = load_period_ms;
    }
    else
        load_period_ms = LOADER_STEP_PERIOD_MID_MS;

    // 右中水平、右上垂直；两档均使能云台，右下关闭云台。
    if (!(switch_is_mid(right) || switch_is_up(right)))
    {
        UpdateBurstSelection(0, 0, 0);
        return;
    }

    robot->robot_mode = ROBOT_POWER_ON;
    gimbal_cmd->gimbal_mode = GIMBAL_ON;
    // 发射由另一块板控制；镜像原遥控锁存语义，仅用于云台连发补偿。
    gimbal_cmd->burst_feedforward_enabled = UpdateBurstSelection(
        left, robot->rc_data[TEMP].rc.dial, 1);

    //右上水平，右中垂直
    gimbal_cmd->big_pitch_pose = switch_is_mid(right) ?  GIMBAL_BIG_PITCH_VERTICAL :GIMBAL_BIG_PITCH_HORIZONTAL ;

    // 同步新版四轴：小 Yaw 改为 J4310，IMU 目标仍为 deg；大 Yaw 目标由下方 follow 环累加。
    gimbal_cmd->yaw += REMOTE_YAW_DIRECTION * 0.0002f * (float)robot->rc_data[TEMP].rc.rocker_r_;
    // 平放档俯仰摇杆无效（目标由 GimbalTask 锁 0）；竖直档正常控制。
    if (gimbal_cmd->big_pitch_pose == GIMBAL_BIG_PITCH_VERTICAL)
        gimbal_cmd->pitch += REMOTE_PITCH_DIRECTION * 0.0005f * (float)robot->rc_data[TEMP].rc.rocker_r1;

#if !BIG_YAW_LOCK_ENABLE
    // 双 Yaw 联动（移植自 sentry_gimbal_demo）：小 Yaw 偏角驱动大 Yaw 回中。
    // PIDCalculate(measure=δ, ref=0) 的输出为 -Kp·δ，配合 -= 即 big_yaw += Kp·δ（YAW_FOLLOW_SIGN=+1 时）。
    // 小 Yaw 触发硬限位后会零力矩锁住，偏角不再减小，此时停止累加，避免大 Yaw 一直朝一侧转。
    if (robot->gimbal->small_yaw_hard_fault == AXIS_LIMIT_OK)
    {
        const float delta_yaw_deg = Delta_Yaw(robot->gimbal);
        gimbal_cmd->big_yaw -=
            YAW_FOLLOW_SIGN * PIDCalculate(&robot->gimbal->yaw_follow, delta_yaw_deg, 0.0f);

        // 固定幅值摩擦前馈的方向：跟随目标往哪边动，就给大 Yaw 补哪边的力矩。
        // 目标增量 = -YAW_FOLLOW_SIGN·follow_out ∝ YAW_FOLLOW_SIGN·δ，所以方向取 δ 的符号。
        // 用滞回避免 δ≈0 时反复换向；δ 很小说明目标已基本静止，此时不补偿，
        // 否则保持杆位期间会一直把大 Yaw 往一侧推。
        static int8_t friction_dir = 0;
        const float abs_delta = fabsf(delta_yaw_deg);
        if (abs_delta > BIG_YAW_FRICTION_DIR_ON_DEG)
            friction_dir = (delta_yaw_deg > 0.0f) ? 1 : -1;
        else if (abs_delta < BIG_YAW_FRICTION_DIR_OFF_DEG)
            friction_dir = 0;
        gimbal_cmd->big_yaw_friction_dir =
            (YAW_FOLLOW_SIGN >= 0.0f) ? friction_dir : (int8_t)(-friction_dir);
    }
    else
    {
        gimbal_cmd->big_yaw_friction_dir = 0;
    }
#else
    // 固定目标由 GimbalTask 管理，禁止小 Yaw 偏角继续累加大 Yaw 目标。
    gimbal_cmd->big_yaw_friction_dir = 0;
#endif
}

/**
 * @brief 双板通信发送：与 infantry_steering_chassis 底盘板约定的 24 字节布局。
 *        [0..7] 左右摇杆与拨轮，[8..9] 大 Yaw 角度 0~360°，[10] 右拨杆。
 */
static void BoardCommSend(void)
{
    // RobotTask 约 1kHz，这里按 BOARD_COMM_PERIOD_MS 门控到约 100Hz；
    // 24B 载荷每帧拆 4 个 CAN 帧，降频后 CAN 负载从约 44% 降到约 4.4%。
    static float last_ms = -BOARD_COMM_PERIOD_MS;
    float now_ms = DWT_GetTimeline_ms();
    if (now_ms - last_ms < BOARD_COMM_PERIOD_MS)
        return;
    last_ms = now_ms;

    if (can_comm_instance == NULL || robot->rc_data == NULL || robot->gimbal == NULL)
        return;

    RC_ctrl_t *rc = &robot->rc_data[TEMP];

    transmit_data.value = (int16_t)rc->rc.rocker_l_;
    board_can_comm_data.tx_buff[0] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[1] = transmit_data.bytes[1];

    transmit_data.value = (int16_t)rc->rc.rocker_l1;
    board_can_comm_data.tx_buff[2] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[3] = transmit_data.bytes[1];

    // 右摇杆只驱动云台 yaw，不再给底盘下发 wz：原实现是
    //   transmit_data.value = (int16_t)rc->rc.rocker_r_;
    // 这里显式写 0，而不是靠缓冲区初始值，避免以后有人复用 tx_buff 时出问题。
    transmit_data.value = 0;
    board_can_comm_data.tx_buff[4] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[5] = transmit_data.bytes[1];

    transmit_data.value = (int16_t)rc->rc.dial;
    board_can_comm_data.tx_buff[6] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[7] = transmit_data.bytes[1];

    // 四轴没有 yaw_motor（GM6020 单圈）字段，改用大 Yaw 累计角并归一化到 0~360°。
    float yaw_deg = 0.0f;
    if (robot->gimbal->big_yaw_motor != NULL)
    {
        yaw_deg = robot->gimbal->big_yaw_motor->measure.total_angle * RAD_2_DEGREE;
        yaw_deg = fmodf(yaw_deg, 360.0f);
        if (yaw_deg < 0.0f)
            yaw_deg += 360.0f;
    }
    transmit_data.value = (int16_t)yaw_deg;
    board_can_comm_data.tx_buff[8] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[9] = transmit_data.bytes[1];

    board_can_comm_data.tx_buff[10] = rc->rc.switch_right;

    // 云台头部 Yaw 角速度（rad/s → 0.01 rad/s），供底盘跟随环做前馈。
    float yaw_rate_100 = robot->gimbal->gimbal_IMU_data->Gyro[2] * 100.0f;
    yaw_rate_100 = fmaxf(-32767.0f, fminf(32767.0f, yaw_rate_100));
    transmit_data.value = (int16_t)yaw_rate_100;
    board_can_comm_data.tx_buff[12] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[13] = transmit_data.bytes[1];

    // 小 Yaw 相对中位的偏角 δ（0.1°）。底盘把 [8..9] 的大 Yaw 角加上它，才是"头部相对底盘"
    // 的真实朝向：只跟大 Yaw 时，小 Yaw 偏出去的那一段底盘看不见；大 Yaw 被限位或堵转冻住时
    // 底盘更是完全没有输入（历史上 Kp 就是因此被挂 0 的）。
    // 小 Yaw 离线时保持 0，让底盘退回"只跟大 Yaw"的旧行为。
    float small_yaw_delta_x10 = 0.0f;
    if (robot->gimbal->small_yaw_motor != NULL &&
        DaemonIsOnline(robot->gimbal->small_yaw_motor->daemon)) {
        small_yaw_delta_x10 = Delta_Yaw(robot->gimbal) * 10.0f;
        small_yaw_delta_x10 = fmaxf(-32767.0f, fminf(32767.0f, small_yaw_delta_x10));
    }
    transmit_data.value = (int16_t)small_yaw_delta_x10;
    board_can_comm_data.tx_buff[14] = transmit_data.bytes[0];
    board_can_comm_data.tx_buff[15] = transmit_data.bytes[1];

    board_can_comm_data.tx_buff[16] = BIG_YAW_LOCK_ENABLE;

    CANCommSend(can_comm_instance, board_can_comm_data.tx_buff);
}

void RobotInit(void)
{
    robot->robot_mode = ROBOT_POWER_OFF;
    robot->rc_data = RemoteControlInit(&huart3);
    robot->gimbal = GimbalInit(&gimbal_init_config);
    robot->shoot = ShootInit(&shoot_init_config);
    can_comm_instance = CANCommInit(&comm_config);
    VofaInit();
}

void RobotCMDTask(void)
{
    RemoteControlSet();
}

void RobotTask(void)
{
    RobotCMDTask();
    GimbalTask();
    ShootTask();
    BoardCommSend();
    VofaTick();
}

RobotInstance *RobotGet(void)
{
    return robot;
}
