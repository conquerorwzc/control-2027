#include "robot.h"

#include <math.h>
#include <string.h>

#include "bsp_dwt.h"
#include "daemon.h"
#include "general_def.h"
#include "robot_config.h"
#include "vofa.h"


static RobotInstance robot_instance;
static RobotInstance *robot = &robot_instance;

CANCommInstance *can_comm_instance = NULL;
static Int16ToBytes transmit_data;
static SentryGimbalToChassis_s send_data;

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
// DM-J4310 的累计角度反馈为 rad，板间报文使用 deg。
static float Delta_Yaw(const GimbalInstance *gimbal_ins)
{
    const float small_yaw_deg = gimbal_ins->small_yaw_motor->measure.total_angle / DEGREE_2_RAD;
    return small_yaw_deg - ALIGN_DEG;
}

/* ---- 大 Pitch 折下流程 ----
 * 右中为垂直档、右上为水平档（见 RemoteControlSet()）。从垂直档切到水平档时不能直接折下：
 *   1) 水平档摩擦轮会蹭到底盘，必须先关闭；
 *   2) 小 Pitch 没回到平视（IMU Pitch = 0）时大 Pitch 折下会扫到机构，要先回正。
 * 因此右上档分三步：关摩擦轮 -> 等小 Pitch 回平视并静止 -> 大 Pitch 折到水平。
 * 摩擦轮转速反馈异常时靠超时放行，避免永远折不下来；小 Pitch 未回正则一直保持在垂直档，
 * 宁可不折也不碰撞。 */
typedef enum {
    BIG_PITCH_FOLD_VERTICAL = 0,  // 垂直档
    BIG_PITCH_FOLD_PREPARE,       // 折下准备：摩擦轮已关，等小 Pitch 回平视
    BIG_PITCH_FOLD_HORIZONTAL,    // 水平档
} BigPitchFoldState_e;

static BigPitchFoldState_e big_pitch_fold_state = BIG_PITCH_FOLD_VERTICAL;
static float big_pitch_fold_start_ms;

static const float kSmallPitchLevelTolDeg = 2.0f;        // 平视到位容差，deg
static const float kSmallPitchLevelRateTolRadS = 0.15f;  // 平视静止判定，rad/s
static const float kFrictionStoppedAps = 1500.0f;        // 摩擦轮视为停转的转速，度/秒（转子侧）
static const float kFrictionStopTimeoutMs = 5000.0f;     // 摩擦轮反馈异常时的放行超时，ms

// 枪口 IMU 已初始化、小 Pitch 无硬限位故障，且实测已到平视并基本静止。
// 直接读 IMU，与水平档 HoldPitchTargetLevel() 的 0° 目标同一坐标；云台失能期间
// small_pitch_feedback 不刷新，用它会误判。
static uint8_t SmallPitchAtLevel(void)
{
    const GimbalInstance *gimbal = robot->gimbal;
    const INS_t *imu = gimbal->gimbal_IMU_data;
    const DMMotorInstance *motor = gimbal->small_pitch_motor;
    if (imu == NULL || !imu->init || motor == NULL || !DaemonIsOnline(motor->daemon) ||
        !(motor->dt > 0.0f) || gimbal->small_pitch_hard_fault != AXIS_LIMIT_OK)
        return 0;
    return fabsf(imu->PitchTotalAngle) <= kSmallPitchLevelTolDeg &&
           fabsf(imu->Gyro[0]) <= kSmallPitchLevelRateTolRadS;
}

// 三只摩擦轮都认为停转；反馈离线时保留最后转速，由超时兜底。
static uint8_t FrictionWheelsStopped(void)
{
    for (int i = 0; i < FRICTION_NUM; ++i) {
        const DJIMotorInstance *motor = robot->shoot->friction_motor[i];
        if (motor != NULL && fabsf(motor->measure.speed_aps) > kFrictionStoppedAps)
            return 0;
    }
    return 1;
}

// 右上水平档每周期调用：维护“关摩擦轮 -> 小 Pitch 回平视 -> 大 Pitch 折下”的顺序。
static void UpdateHorizontalPose(Gimbal_Ctrl_Cmd_s *gimbal_cmd)
{
    switch (big_pitch_fold_state) {
    case BIG_PITCH_FOLD_VERTICAL:
        big_pitch_fold_start_ms = DWT_GetTimeline_ms();
        big_pitch_fold_state = BIG_PITCH_FOLD_PREPARE;
        /* fall through */
    case BIG_PITCH_FOLD_PREPARE:
        // 大 Pitch 保持垂直，小 Pitch 目标回到平视。
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->pitch = 0.0f;
        if (SmallPitchAtLevel() &&
            (FrictionWheelsStopped() ||
             DWT_GetTimeline_ms() - big_pitch_fold_start_ms >= kFrictionStopTimeoutMs))
            big_pitch_fold_state = BIG_PITCH_FOLD_HORIZONTAL;
        break;
    case BIG_PITCH_FOLD_HORIZONTAL:
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_HORIZONTAL;
        break;
    }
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
        big_pitch_fold_state = BIG_PITCH_FOLD_VERTICAL;
        UpdateBurstSelection(0, 0, 0);
        return;
    }

    uint8_t left = robot->rc_data[TEMP].rc.switch_left;
    uint8_t right = robot->rc_data[TEMP].rc.switch_right;
    if (switch_is_off(left) || switch_is_off(right))
    {
        // load_period_ms = LOADER_STEP_PERIOD_MID_MS;
        big_pitch_fold_state = BIG_PITCH_FOLD_VERTICAL;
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

    // 右中垂直、右上水平；两档均使能云台，右下关闭云台。
    if (!(switch_is_mid(right) || switch_is_up(right)))
    {
        big_pitch_fold_state = BIG_PITCH_FOLD_VERTICAL;
        UpdateBurstSelection(0, 0, 0);
        return;
    }

    robot->robot_mode = ROBOT_POWER_ON;
    gimbal_cmd->gimbal_mode = GIMBAL_ON;

    // 航向目标为连续角（deg），虚拟 IMU 模式下供大小 Yaw 共用。
    gimbal_cmd->yaw += REMOTE_YAW_DIRECTION * 0.0004f * (float)robot->rc_data[TEMP].rc.rocker_r_;

    if (switch_is_up(right))
    {
        // 右上水平档：先关摩擦轮，避免还在转的轮子蹭到底盘；折叠期间取消连发前馈，
        // 否则会把刚回平视的小 Pitch 顶开。折下顺序由 UpdateHorizontalPose() 维护。
        shoot_cmd->friction_mode = FRICTION_OFF;
        gimbal_cmd->burst_feedforward_enabled = 0;
        UpdateHorizontalPose(gimbal_cmd);
    }
    else
    {
        // 右中垂直档：俯仰摇杆正常控制，同时取消未完成的折下流程。
        // 发射由另一块板控制；镜像原遥控锁存语义，仅用于云台连发补偿。
        big_pitch_fold_state = BIG_PITCH_FOLD_VERTICAL;
        gimbal_cmd->big_pitch_pose = GIMBAL_BIG_PITCH_VERTICAL;
        gimbal_cmd->burst_feedforward_enabled = UpdateBurstSelection(
            left, robot->rc_data[TEMP].rc.dial, 1);
        gimbal_cmd->pitch += REMOTE_PITCH_DIRECTION * 0.0003f * (float)robot->rc_data[TEMP].rc.rocker_r1;
    }
}

static void FillNavCmd(float *vx, float *vy, float *wz, uint8_t *valid)
{
    robot_cmd_t cmd;
    *valid = NavigatorGetCmd(&cmd);
    *vx = *valid ? cmd.speed_vector.vx : 0.0f;
    *vy = *valid ? cmd.speed_vector.vy : 0.0f;
    *wz = *valid ? cmd.speed_vector.wz : 0.0f;
}

/**
 * @brief 双板通信发送：保留原 24 字节布局，追加导航数据，总长 40 字节。
 *        [0..7] 左右摇杆与拨轮，[8..9] 大 Yaw 角度 0~360°，[10] 右拨杆。
 */
static void BoardCommSend(void)
{
    // RobotTask 约 1kHz，这里按 BOARD_COMM_PERIOD_MS 门控到约 100Hz；
    // 哨兵 40B 载荷加协议头尾共拆 6 个 CAN 帧。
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

    board_can_comm_data.tx_buff[16] = BIG_YAW_LOCK_ENABLE && !robot->gimbal->big_yaw_virtual_imu.config.enable;

    memcpy(&send_data.remote, board_can_comm_data.tx_buff, sizeof(send_data.remote));
    send_data.switch_left = rc->rc.switch_left;
    send_data.rc_online = RemoteControlIsOnline();
    FillNavCmd(&send_data.nav_vx, &send_data.nav_vy, &send_data.nav_wz, &send_data.nav_valid);
    CANCommSend(can_comm_instance, (uint8_t *)&send_data);
}

void RobotInit(void)
{
    robot->robot_mode = ROBOT_POWER_OFF;
    robot->rc_data = RemoteControlInit(&huart3);
    robot->gimbal = GimbalInit(&gimbal_init_config);
    robot->shoot = ShootInit(&shoot_init_config);
    can_comm_instance = CANCommInit(&comm_config);
    VofaInit();
    // VOFA 保持 USART1，导航接收使用 USART6（115200 8N1）。
    robot->navigator_data = navigator_init(&huart6);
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
