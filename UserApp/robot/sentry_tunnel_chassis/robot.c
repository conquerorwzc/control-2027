#include "robot.h"

#include "FreeRTOS.h"
#include "can_comm.h"
#include "buzzer.h"
#include "sentry_board_protocol.h"
#include <string.h>
#include "general_def.h"
#include "master_process.h"
#include "new_RC_VT13.h"
#include "robot_config.h"
#include "task.h"
#include "user_lib.h"

#include <math.h>

static RobotInstance *robot;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static Chassis_Ctrl_Cmd_s *chassis_ctrl_cmd;
static float gimbal_offset_angle; // 平移与导航反馈使用的头部偏角，单位度
static uint8_t nav_cmd_valid;
static uint8_t passage_active;
static Gimbal_Ctrl_Cmd_s *gimbal_ctrl_cmd;
static Shoot_Ctrl_Cmd_s *shoot_ctrl_cmd;
static Vision_Receive_s *vision_recv_data;
// static navigator_recv_t* navigator_data;
#ifdef USE_DUAL_RC
#ifndef USE_LOCAL_RC
static Send_Data_RC *rc_data_old;
static const SentryGimbalToChassis_s *sentry_rx;
static SentryGimbalToChassis_s sentry_snapshot;
static uint32_t passage_last_can_ms;
static uint8_t sentry_follow_flags;
#endif
static RC_ctrl_t *rc_data;
static RC_ctrl_t *rc_data_last; // 遥控器数据,初始化时返回
#elif defined(USE_DUAL_RC_NEW)
#ifndef USE_LOCAL_RC
static Send_Data_RC_NEW *rc_data_new;
#endif
static VT13_RC_t *vt13_rc_data;
#endif
static SuperCapMode supercap_mode = SAFETY_MODE;
float trigger_time = 0; // 触发时间
#ifndef USE_LOCAL_RC
static float angle = 0;
CANCommInstance *can_comm_instance = NULL;
static ChassisToGimbal_s chassis_tx;
#endif
static float time = 0; // 判断按钮按下需要重复读取时间，这里简化成一次读取

static float vx_initial;       // x轴输入控制量
static float vy_initial;       // y轴输入控制量
// static  DJIMotorInstance* debug_motor;


/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
uint8_t has_non_zero_data(const Vision_Receive_s *data)
{
    // 空指针检查
    if (data == NULL)
    {
        return 0; // 或根据需求返回错误码
    }
    // 简化逻辑：只要任意字段非零，返回1；否则返回0
    return (data->gimbal_receive.pitch != 0) || (data->gimbal_receive.yaw != 0) || (data->shoot_receive.fire_flag != 0);
}
/**
 * @brief yaw 电机单圈编码器角 -> 底盘相对云台的偏角 (chassis_to_gimbal_yaw)
 * @param yaw_ecd_angle 云台板经 CAN1 0x210 上传的 yaw 电机 angle_single_round, 度, 0~360
 * @return (-180, 180] 度, 绕 +z 俯视逆时针为正:
 *         以云台指向为 0 基准, 底盘车头相对它偏了多少度, 偏左(逆时针)为正
 * @note   推导: 原代码 offset_angle = -(ecd - YAW_ALIGN_ANGLE) 表示"云台相对底盘, 逆时针为正";
 *         "底盘相对云台"就是它的相反数, 即 +(ecd - YAW_ALIGN_ANGLE)。
 *         对齐位置由 YAW_ALIGN_ANGLE 定义(云台与底盘同向)。
 */
#ifndef USE_LOCAL_RC
static float ChassisToGimbalYaw(float yaw_ecd_angle)
{
    float delta = yaw_ecd_angle - YAW_ALIGN_ANGLE;
    if (delta > 180.0f) delta -= 360.0f;
    else if (delta <= -180.0f) delta += 360.0f;
    return delta;
}
#endif

static void CalcOffsetAngle()
{
#ifdef USE_LOCAL_RC
    // 底盘板直连遥控器，无云台板，指令固定按底盘系处理。
    chassis_ctrl_cmd->offset_angle = 0.0f;
    gimbal_offset_angle = 0.0f;
#else
#ifdef USE_DUAL_RC
    angle = rc_data_old->Yaw_motor_angle;
#elif defined(USE_DUAL_RC_NEW)
    angle = rc_data_new->Yaw_motor_angle;
#endif
    // 平移坐标朝向：水平过洞档只保留大 Yaw，其他档位使用大小 Yaw 合成值。
    // 这里沿用本底盘原有零位和符号约定。
    // 与 ChassisToGimbalYaw() 互为相反数, 直接取负以保持原来的符号约定。
    gimbal_offset_angle = -ChassisToGimbalYaw(angle);
#ifdef USE_DUAL_RC
    // 两种虚拟 IMU 模式上传的都是大 Yaw 编码器关节角；FOLLOW 不叠加小 Yaw。
    chassis_ctrl_cmd->offset_angle = -ChassisToGimbalYaw((float)sentry_rx->remote.gimbal_yaw_angle);
#else
    chassis_ctrl_cmd->offset_angle = gimbal_offset_angle;
#endif
#endif
}

static void ChassisTranslationToBodyFrame(void)
{
    if (chassis_ctrl_cmd->cmd_frame != CHASSIS_CMD_GIMBAL_FRAME)
        return;

    // 平移仍按头部朝向，提前在 robot 层转换，公共组件只用大 Yaw 偏角做 FOLLOW。
    const float theta = gimbal_offset_angle * DEGREE_2_RAD;
    const float cos_theta = cosf(theta);
    const float sin_theta = sinf(theta);
    const float vx = chassis_ctrl_cmd->vx;
    const float vy = chassis_ctrl_cmd->vy;
    chassis_ctrl_cmd->vx = vx * cos_theta - vy * sin_theta;
    chassis_ctrl_cmd->vy = vx * sin_theta + vy * cos_theta;
    chassis_ctrl_cmd->cmd_frame = CHASSIS_CMD_CHASSIS_FRAME;
}


static float RemoteChannelToOutput(int16_t channel, float deadband, float max_speed)
{
    float value = (float)channel;
    if (value >= -deadband && value <= deadband)
        return 0.0f;
    value -= (value > 0.0f) ? deadband : -deadband;
    const float span = REMOTE_CHANNEL_MAX - deadband;
    if (span <= 0.0f)
        return 0.0f;
    return value / span * max_speed;
}

static float RemoteChannelToSpeed(int16_t channel, float max_speed)
{
    return RemoteChannelToOutput(channel, REMOTE_STICK_DEADBAND, max_speed);
}

static float RemoteAxisToWz(int16_t channel, float deadband)
{
    return -RemoteChannelToOutput(channel, deadband, REMOTE_ROTATEMAX);
}

// 目标大 Yaw 关节角换算为底盘 FOLLOW 的 offset_angle 目标。
// offset_angle = YAW_ALIGN_ANGLE - 归一化的大 Yaw 角，与 CalcOffsetAngle() 的符号约定一致。
static float HorizontalFollowTargetAngleDeg(void)
{
    float joint_deg = kSentryHorizontalBigYawRad * RAD_2_DEGREE;
    joint_deg = fmodf(joint_deg, 360.0f);
    if (joint_deg < 0.0f)
        joint_deg += 360.0f;

    float target = YAW_ALIGN_ANGLE - joint_deg;
    while (target > 180.0f)
        target -= 360.0f;
    while (target <= -180.0f)
        target += 360.0f;
    return target;
}
#ifndef USE_LOCAL_RC
// 云台板从 UART7 接收导航速度，经 CAN1 0x210 的 nav_* 字段转发。
// 导航和两种遥控共用三轴指令入口，保存本周期指令是否有效。
// 参数用标量而非结构体指针, 这样 Send_Data_RC / Send_Data_RC_NEW 两种内部适配格式都能复用。
static uint8_t NavValueValid(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}

static void NavigatorControlSet(float nav_vx, float nav_vy, float nav_wz, uint8_t nav_valid)
{
    static uint8_t offline_logged = 0;
    nav_cmd_valid = nav_valid && NavValueValid(nav_vx) && NavValueValid(nav_vy) && NavValueValid(nav_wz);
    if (!nav_cmd_valid)
    {
        if (!offline_logged)
            LOGWARNING("[navigator] invalid nav command from gimbal UART7, speed forced to zero");
        offline_logged = 1;
    }
    else
        offline_logged = 0;
    // 导航指令按云台系解释，由 ChassisTranslationToBodyFrame() 在下发组件前转到底盘系。
    chassis_ctrl_cmd->cmd_frame = CHASSIS_CMD_GIMBAL_FRAME;
    // 无效时显式下发零速; 云台板 FillNavCmd 已清零, 这里再兜一次, 防止双板链路半死时沿用陈旧值
    chassis_ctrl_cmd->vx = nav_cmd_valid ? nav_vx : 0.0f;
    chassis_ctrl_cmd->vy = nav_cmd_valid ? nav_vy : 0.0f;
    chassis_ctrl_cmd->wz = nav_cmd_valid ? nav_wz : 0.0f;
    chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
}
#endif

#if defined(USE_DUAL_RC)
/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
#ifdef USE_LOCAL_RC
    // 底盘板直连旧款 DBUS 遥控器：固定底盘系，左拨杆不再进入导航模式。
    robot->control_mode = MANUAL_MODE;
    chassis_ctrl_cmd->cmd_frame = CHASSIS_CMD_CHASSIS_FRAME;
    // 右拨杆[中]/[上]使能底盘，右摇杆左右控制旋转；[下]和遥控离线由 EmergencyHandler 失能。
    if (switch_is_mid(rc_data[TEMP].rc.switch_right) ||
        switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
    }
    chassis_ctrl_cmd->vx = RemoteChannelToSpeed(rc_data[TEMP].rc.rocker_l1, REMOTE_SPEEDMAX);
    chassis_ctrl_cmd->vy = -RemoteChannelToSpeed(rc_data[TEMP].rc.rocker_l_, REMOTE_SPEEDMAX);
    chassis_ctrl_cmd->wz = RemoteAxisToWz(rc_data[TEMP].rc.rocker_r_, REMOTE_STICK_DEADBAND);
    *rc_data_last = *rc_data;
#else
    /* 右拨杆[中]: 拨轮回中时只跟随大 Yaw，拨动时手动旋转；平移仍按云台系
     * 右拨杆[上]: 小陀螺 + 云台扫头, 云台指向不再代表底盘前方, 平移改按底盘系
     * 右拨杆[下]: 不置位, 落到下面的云台系默认分支(同时 EmergencyHandler 会急停底盘) */
    uint8_t chassis_frame_cmd = 0;
    // 每周期先关闭导航有效标志，只有左[中]导航分支成功接收时才重新置位。
    nav_cmd_valid = 0;
    // 右[中]，拨轮回中跟随、拨动旋转；保持云台系，不置位 chassis_frame_cmd
    if (switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        chassis_ctrl_cmd->chassis_mode =
            abs(rc_data[TEMP].rc.dial) > REMOTE_DIAL_DEADBAND ? CHASSIS_ROTATE : CHASSIS_FOLLOW;
    }
    // 右[上]，小陀螺+扫头；平移按底盘系
    else if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
        chassis_frame_cmd = 1;
    }
    // 左[中]/[上]: 导航模式(速度指令来自导航小电脑); 左[下]: 手动。
    if (switch_is_mid(rc_data[TEMP].rc.switch_left) || switch_is_up(rc_data[TEMP].rc.switch_left))
    {
        robot->control_mode = NAVIGATOR_MODE;
    }
    else
    {
        robot->control_mode = MANUAL_MODE;
    }

    // 摇杆直接生成 m/s 目标，各轴满量程 REMOTE_SPEEDMAX。
    if (robot->control_mode == MANUAL_MODE) // 手动控制，遥控器控制量
    {
        chassis_ctrl_cmd->vx = RemoteChannelToSpeed(robot->rc_data[TEMP].rc.rocker_l1,
                                                    REMOTE_SPEEDMAX); // 前进为 +x
        chassis_ctrl_cmd->vy = -RemoteChannelToSpeed(robot->rc_data[TEMP].rc.rocker_l_,
                                                     REMOTE_SPEEDMAX); // 左移为 +y
        // 水平折叠姿态（左[下]+右[上]）仍按云台系解释平移，云台朝向就是操作员的前方。
        // 其他右[上]小陀螺/扫头模式按底盘系，避免云台扫动改变平移方向。
        const uint8_t horizontal_gimbal_frame = switch_is_down(rc_data[TEMP].rc.switch_left) &&
                                                (switch_is_up(rc_data[TEMP].rc.switch_right) ||
                                                 (sentry_follow_flags & SENTRY_FOLLOW_FLAG_HORIZONTAL));
        chassis_ctrl_cmd->cmd_frame =
            (chassis_frame_cmd && !horizontal_gimbal_frame) ? CHASSIS_CMD_CHASSIS_FRAME : CHASSIS_CMD_GIMBAL_FRAME;
        chassis_ctrl_cmd->wz = RemoteAxisToWz(rc_data[TEMP].rc.dial, REMOTE_DIAL_DEADBAND);
    }
    else if (robot->control_mode == NAVIGATOR_MODE)
    {
        // 导航档完全采用导航指令，右摇杆在云台侧和底盘侧都屏蔽。
        NavigatorControlSet(rc_data_old->nav_vx, rc_data_old->nav_vy, rc_data_old->nav_wz,
                            rc_data_old->nav_valid);
    }

    // 左[上]洞姿态用右摇杆水平轴直接控车旋转（云台侧该档不再用它改 Yaw）。
    // 导航档不进入这个分支，右摇杆输入不会叠加到导航指令上。
    // 水平切换的过渡态暂停旋转，只保留平移。
    const uint8_t align_follow =
        (sentry_follow_flags & SENTRY_FOLLOW_FLAG_ALIGN) ? 1U : 0U;
    const uint8_t wait_pitch =
        (sentry_follow_flags & SENTRY_FOLLOW_FLAG_WAIT_PITCH) ? 1U : 0U;
    const uint8_t recenter =
        (sentry_follow_flags & SENTRY_FOLLOW_FLAG_RECENTER) ? 1U : 0U;
    chassis_ctrl_cmd->follow_target_angle =
        align_follow ? HorizontalFollowTargetAngleDeg() : 0.0f;
    if (wait_pitch)
    {
        // 云台使能后先等大/小 Pitch 回位，期间底盘不进入 FOLLOW。
        chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
        chassis_ctrl_cmd->wz = 0.0f;
    }
    else if (recenter)
    {
        // 重新使能后 Pitch 已回位，强制底盘 Follow 回大 Yaw 对齐角。
        chassis_ctrl_cmd->chassis_mode = CHASSIS_FOLLOW;
        chassis_ctrl_cmd->follow_target_angle = 0.0f;
        chassis_ctrl_cmd->wz = 0.0f;
    }
    else if (align_follow)
    {
        // 进入水平折叠：底盘 FOLLOW 转到标定的大 Yaw 关节角。
        chassis_ctrl_cmd->chassis_mode = CHASSIS_FOLLOW;
        chassis_ctrl_cmd->wz = 0.0f;
    }
    else if (sentry_follow_flags & SENTRY_FOLLOW_FLAG_DISABLED)
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
        chassis_ctrl_cmd->wz = 0.0f;
    }
    else if (sentry_follow_flags & SENTRY_FOLLOW_FLAG_HORIZONTAL)
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
        chassis_ctrl_cmd->wz = RemoteAxisToWz(rc_data[TEMP].rc.rocker_r_, REMOTE_STICK_DEADBAND);
    }

    // 左[中]/[上]为导航时：右[上]扫头/不允许 follow；右[中]扫头结束恢复云台 follow。
    if (!wait_pitch && !align_follow && robot->control_mode == NAVIGATOR_MODE &&
        switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_FOLLOW;
        chassis_ctrl_cmd->wz = 0.0f;
    }

    *rc_data_last = *rc_data;
#endif
}

#elif defined(USE_DUAL_RC_NEW)
static void RemoteControlSet()
{
    static float auto_mode_time = 0;
    if (switch_middle(vt13_rc_data->rc.mode_switch) || switch_right(vt13_rc_data->rc.mode_switch))
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_FOLLOW;
        if (abs(vt13_rc_data->rc.dial) > REMOTE_DIAL_DEADBAND)
            chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
    }

    // 新遥控同样直接生成 SI 目标速度。
    if (robot->control_mode == MANUAL_MODE) // 手动控制，遥控器控制量
    {
        vx_initial = RemoteChannelToSpeed(vt13_rc_data->rc.rocker_l1, REMOTE_SPEEDMAX);  // 前进为 +x
        vy_initial = -RemoteChannelToSpeed(vt13_rc_data->rc.rocker_l_, REMOTE_SPEEDMAX); // 左移为 +y
        chassis_ctrl_cmd->wz = RemoteAxisToWz(vt13_rc_data->rc.dial, REMOTE_DIAL_DEADBAND);
        auto_mode_time = time;
    }
    else if (robot->control_mode == NAVIGATOR_MODE)
    {
        NavigatorControlSet(rc_data_new->nav_vx, rc_data_new->nav_vy, rc_data_new->nav_wz,
                            rc_data_new->nav_valid);
        return;
    }
    // 不要换启动
    chassis_ctrl_cmd->vx = vx_initial;
    chassis_ctrl_cmd->vy = vy_initial;
    // 缓加速
    // if (abs(vx_initial) <= 10000) {
    //   x_speed_time = time;
    //   chassis_ctrl_cmd->vx = vx_initial;
    // }  // 速度绝对值在10000以下输出控制量=输入控制量
    // if (vx_initial > 10000 && chassis_ctrl_cmd->vx <= 60.0f * (float)vt13_rc_data->rc.rocker_l_) {
    //   chassis_ctrl_cmd->vx = 10000 + (time - x_speed_time) * 10000;
    // }
    // if (vx_initial < -10000 && chassis_ctrl_cmd->vx >= 60.0f * (float)vt13_rc_data->rc.rocker_l_) {
    //   chassis_ctrl_cmd->vx = -10000 - (time - x_speed_time) * 10000;
    // }  // 速度绝对值在10000以上输出控制量=10000+10000t(s)
    // if (abs(vy_initial) <= 10000) {
    //   y_speed_time = time;
    //   chassis_ctrl_cmd->vy = vy_initial;
    // }  // 速度绝对值在10000以下输出控制量=输入控制量
    // if (vy_initial > 10000 && chassis_ctrl_cmd->vy <= 60.0f * (float)vt13_rc_data->rc.rocker_l1) {
    //   chassis_ctrl_cmd->vy = 10000 + (time - y_speed_time) * 10000;
    // }
    // if (vy_initial < -10000 && chassis_ctrl_cmd->vy >= 60.0f * (float)vt13_rc_data->rc.rocker_l1) {
    //   chassis_ctrl_cmd->vy = -10000 - (time - y_speed_time) * 10000;
    // }  // 速度绝对值在10000以上输出控制量=10000+10000t(s)
}

#endif

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
#ifdef USE_LOCAL_RC
    uint8_t rc_online = 0;
#ifdef USE_DUAL_RC
    rc_online = RemoteControlIsOnline();
#elif defined(USE_DUAL_RC_NEW)
    rc_online = VT13RemoteIsOnline();
#endif
    if (!rc_online)
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
        return;
    }

#ifdef USE_DUAL_RC
    // 底盘板直连旧款 DBUS：右拨杆[中]/[上]使能，[下]或无效状态失能。
    if (!(switch_is_mid(rc_data[TEMP].rc.switch_right) ||
          switch_is_up(rc_data[TEMP].rc.switch_right)))
    {
        robot->robot_mode = ROBOT_POWER_ON;
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    }
#elif defined(USE_DUAL_RC_NEW)
    if (switch_left(vt13_rc_data->rc.mode_switch) || vt13_rc_data->button_status.pause_flag == 1)
    {
        robot->robot_mode = ROBOT_POWER_ON;
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    }
#endif
#else
    // 底盘双板通信离线
    if (!CANCommHasReceived(can_comm_instance) || !CANCommIsOnline(can_comm_instance))
    {
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
        LOGERROR("[CMD] Emergency Stop! DualBoardComm Lost");
    }
    else
        LOGINFO("[CMD]DualBoardComm is Online");

#ifdef USE_DUAL_RC

    if (!sentry_rx->rc_online ||
        !(switch_is_down(rc_data_old->Switch_left) || switch_is_mid(rc_data_old->Switch_left) ||
          switch_is_up(rc_data_old->Switch_left)) ||
        !(switch_is_mid(rc_data_old->Switch_right) || switch_is_up(rc_data_old->Switch_right))) // 底盘失能
    {
        robot->robot_mode = ROBOT_POWER_ON;
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    }
    // 遥控器右侧开关为[上],恢复正常运行

#elif defined(USE_DUAL_RC_NEW)
    if (switch_left(vt13_rc_data->rc.mode_switch) || vt13_rc_data->button_status.pause_flag == 1) // 底盘失能
    {
        robot->robot_mode = ROBOT_POWER_ON;
        chassis_ctrl_cmd->chassis_mode = CHASSIS_POWER_OFF;
    }
#endif
#endif
}

#if defined(USE_DUAL_RC) && !defined(USE_LOCAL_RC)
// 复用 CHASSIS_HOLD 的航向 PID。yaw_delta 是新导航帧的剩余误差，同帧只更新一次目标。
static void PassageControlSet(void)
{
    static uint8_t last_nav_seq;
    static uint8_t last_passage_flag;
    chassis_tx.passage_flag = NAV_PASSAGE_IDLE;
    const uint8_t flag = rc_data_old->passage_flag;
    const float delta = rc_data_old->passage_yaw_delta;
    const INS_t *imu = robot->chassis->chassis_IMU;
    if (robot->control_mode != NAVIGATOR_MODE || !nav_cmd_valid ||
        chassis_ctrl_cmd->chassis_mode == CHASSIS_POWER_OFF ||
        (sentry_follow_flags & SENTRY_FOLLOW_FLAG_ALIGN) ||
        (sentry_follow_flags & SENTRY_FOLLOW_FLAG_WAIT_PITCH) ||
        flag == NAV_PASSAGE_NORMAL)
    {
        passage_active = 0;
        return;
    }

    if (flag > NAV_PASSAGE_HOLD || !NavValueValid(delta) || fabsf(delta) > 3.141593f ||
        (uint32_t)(HAL_GetTick() - passage_last_can_ms) > 100U ||
        imu == NULL || !imu->init || !NavValueValid(imu->YawTotalAngle) || !NavValueValid(imu->Gyro[2]))
    {
        passage_active = 0;
        chassis_ctrl_cmd->vx = chassis_ctrl_cmd->vy = chassis_ctrl_cmd->wz = 0.0f;
        chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
        return;
    }

    const uint8_t nav_seq = sentry_rx->remote.reserved[0];
    if (!passage_active || (flag == NAV_PASSAGE_ALIGN && nav_seq != last_nav_seq) ||
        (flag == NAV_PASSAGE_HOLD && last_passage_flag != NAV_PASSAGE_HOLD))
    {
        // 进入 HOLD 锁住当前航向，超时保姿不会继续追逐先前尚未完成的转角。
        chassis_ctrl_cmd->yaw_hold_ref = imu->YawTotalAngle +
            (flag == NAV_PASSAGE_ALIGN ? delta * RAD_2_DEGREE : 0.0f);
        if (!passage_active)
            PIDClear(&robot->chassis->yaw_hold_pid);
    }
    last_nav_seq = nav_seq;
    last_passage_flag = flag;
    passage_active = 1;
    chassis_ctrl_cmd->wz = 0.0f;
    chassis_ctrl_cmd->chassis_mode = CHASSIS_HOLD;
    // 采用现有 FOLLOW 的 2°死区与通用航向保持的 0.1 rad/s 静止门限。
    const float error_deg = chassis_ctrl_cmd->yaw_hold_ref - imu->YawTotalAngle;
    chassis_tx.passage_flag = fabsf(error_deg) <= 2.0f && fabsf(imu->Gyro[2]) < 0.1f
                                 ? NAV_PASSAGE_ALIGNED : NAV_PASSAGE_BUSY;
}
#endif

#ifndef DISABLE_YAW_HOLD
// 手动与导航共用：旋转指令进入死区后，等待实测角速度稳定再锁定当前航向。
static void YawHoldControlSet()
{
    static uint8_t active = 0;
    if (chassis_ctrl_cmd->chassis_mode == CHASSIS_POWER_OFF ||
        (robot->control_mode == NAVIGATOR_MODE && !nav_cmd_valid))
    {
        active = 0;
        return;
    }

    // cmd_frame 统一由 RemoteControlSet() 决定(右[中]=云台系, 右[上]=底盘系, 导航=底盘系),
    // 这里不再改写, 否则锁航向时会把右[中]的云台系冲回底盘系。
    if (fabsf(chassis_ctrl_cmd->wz) >= 0.05f || !robot->chassis->chassis_IMU->init)
    {
        active = 0;
        chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
        return;
    }
    chassis_ctrl_cmd->wz = 0.0f;
    if (!active)
    {

#ifndef DISABLE_SPEED_OBSERVER
        if (robot->chassis->speed == NULL || fabsf(robot->chassis->speed->fused.wz) >= 0.1f)
#else
        // 速度观测关闭时用 IMU 角速度判断是否已停止旋转。
        if (fabsf(robot->chassis->chassis_IMU->Gyro[2]) >= 0.1f)
#endif
        {
            chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
            return;
        }
        chassis_ctrl_cmd->yaw_hold_ref = robot->chassis->chassis_IMU->YawTotalAngle;
        PIDClear(&robot->chassis->yaw_hold_pid);
        active = 1;
    }
    chassis_ctrl_cmd->chassis_mode = CHASSIS_HOLD;
    // 注意: 这里不能再写 cmd_frame, 见上面第 278 行的说明
}
#endif
//todo:模式决策是不是给上位机了，可以删掉吗？
// static void ModeControl()
// {
//
//     if (robot->chassis->chassis_ctrl_cmd.vx == 0 && robot->chassis->chassis_ctrl_cmd.vy == 0)
//     {
//         robot->sentry_mode = OFFENSE_POSE; // 高于50%血或占据堡垒进入进攻姿态
//         if (robot->chassis->chassis_ctrl_cmd.chassis_mode == CHASSIS_ROTATE)
//             robot->chassis->chassis_ctrl_cmd.wz -= 1000;
//     }
//     else
//     {
//         robot->sentry_mode = MOBILITY_POSE;
//         if (robot->chassis->chassis_ctrl_cmd.chassis_mode == CHASSIS_ROTATE)
//             robot->chassis->chassis_ctrl_cmd.wz += 1000;
//     }
// }
static void SuperCapControl()
{
    switch (supercap_mode)
    {
    case SAFETY_MODE:
        if (robot->super_cap->cap_msg.cap_v > 18.0f)
            supercap_mode = PASSIVE_MODE;
        robot->chassis->chassis_ctrl_cmd.max_power = 0;
        break;
    case FORCED_CHARGING_MODE:
        if (robot->super_cap->cap_msg.cap_v < 8.0f)
            supercap_mode = SAFETY_MODE;
        if (robot->super_cap->cap_msg.cap_v > 18.0f)
            supercap_mode = PASSIVE_MODE;
        robot->chassis->chassis_ctrl_cmd.max_power =
            (uint16_t)(0.4 * robot->referee_data->GameRobotState.chassis_power_limit);
        break;
    case CHARGING_MODE:
        if (robot->super_cap->cap_msg.cap_v < 10.0f)
            supercap_mode = FORCED_CHARGING_MODE;
        if (robot->super_cap->cap_msg.cap_v > 18.0f)
            supercap_mode = PASSIVE_MODE;
        robot->chassis->chassis_ctrl_cmd.max_power =
            robot->referee_data->GameRobotState.chassis_power_limit -
            (uint16_t)powf((float)robot->referee_data->GameRobotState.chassis_power_limit * 0.04f, 2);
        break;
    case PASSIVE_MODE:
        if (chassis_ctrl_cmd->max_power == 180)
            supercap_mode = ACTIVE_MODE;
        if (robot->super_cap->cap_msg.cap_v < 12.0f)
            supercap_mode = CHARGING_MODE;
        robot->chassis->chassis_ctrl_cmd.max_power = robot->referee_data->GameRobotState.chassis_power_limit;
        break;
    case ACTIVE_MODE:
        if (robot->super_cap->cap_msg.cap_v < 12.0f)
            supercap_mode = CHARGING_MODE;
        if (chassis_ctrl_cmd->max_power != 180)
            supercap_mode = PASSIVE_MODE;
        chassis_ctrl_cmd->max_power = 180;
        break;
    default:
        supercap_mode = SAFETY_MODE;
    }
    SuperCapSendMessage(robot->super_cap, (int16_t)robot->referee_data->GameRobotState.chassis_power_limit,
                        robot->referee_data->PowerHeatData.buffer_energy,
                        robot->referee_data->GameRobotState.power_management_chassis_output);
}
#ifndef USE_LOCAL_RC
static int16_t __attribute__((optimize("no-finite-math-only"))) SpeedFeedbackToInt16(float value, float scale)
{
    if (!isfinite(value))
        return 0;

    const float scaled = value * scale;
    if (scaled > 32767.0f)
        return 32767;
    if (scaled < -32768.0f)
        return -32768;
    return (int16_t)scaled;
}

// 反馈融合后的实测速度。观测器输出是底盘系，CAN 线上统一发送云台系，
// 与导航下发指令和 ChassisTranslationToBodyFrame() 使用同一套坐标约定。
static void __attribute__((optimize("no-finite-math-only"))) FillChassisSpeedFeedback(void)
{
    chassis_tx.chassis_vx_mm_s = 0;
    chassis_tx.chassis_vy_mm_s = 0;
    chassis_tx.chassis_wz_mrad_s = 0;
    chassis_tx.chassis_speed_valid = 0;

    if (robot == NULL || robot->chassis == NULL || chassis_ctrl_cmd == NULL || robot->chassis->speed == NULL ||
        (robot->chassis->speed->status & kSpeedObserverValid) == 0u)
        return;

    const Speed_s *speed = &robot->chassis->speed->fused;
    if (!isfinite(speed->vx) || !isfinite(speed->vy) || !isfinite(speed->wz) ||
        !isfinite(gimbal_offset_angle))
        return;

    const float theta = gimbal_offset_angle * DEGREE_2_RAD;
    const float cos_theta = cosf(theta);
    const float sin_theta = sinf(theta);
    const float gimbal_vx = speed->vx * cos_theta + speed->vy * sin_theta;
    const float gimbal_vy = -speed->vx * sin_theta + speed->vy * cos_theta;

    chassis_tx.chassis_vx_mm_s = SpeedFeedbackToInt16(gimbal_vx, 1000.0f);
    chassis_tx.chassis_vy_mm_s = SpeedFeedbackToInt16(gimbal_vy, 1000.0f);
    chassis_tx.chassis_wz_mrad_s = SpeedFeedbackToInt16(speed->wz, 1000.0f);
    chassis_tx.chassis_speed_valid = 1;
}

static void __attribute__((optimize("no-finite-math-only"))) FillChassisYawFeedback(void)
{
    chassis_tx.chassis_to_gimbal_yaw_x100 = 0;
    chassis_tx.chassis_yaw_valid = 0U;
    if (can_comm_instance == NULL || chassis_ctrl_cmd == NULL ||
        !CANCommHasReceived(can_comm_instance) || !CANCommIsOnline(can_comm_instance))
        return;

    // 回传头部相对底盘的朝向，不使用仅供 FOLLOW 的大 Yaw 偏角。
    const float yaw_deg = -gimbal_offset_angle;
    if (!isfinite(yaw_deg) || fabsf(yaw_deg) > 180.0f)
        return;

    chassis_tx.chassis_to_gimbal_yaw_x100 = SpeedFeedbackToInt16(yaw_deg, 100.0f);
    chassis_tx.chassis_yaw_valid = 1U;
}

void Chassis_CANCommSend()
{
    if (can_comm_instance == NULL)
        return;
    const referee_info_t *ref = robot->referee_data;
    chassis_tx.chassis_power_limit = ref->GameRobotState.chassis_power_limit;
    chassis_tx.buffer_energy = ref->PowerHeatData.buffer_energy;
    chassis_tx.shooter_heat = ref->PowerHeatData.shooter_17mm_barrel_heat;
    chassis_tx.heat_limit = ref->GameRobotState.shooter_barrel_heat_limit;
    chassis_tx.super_cap_voltage_x100 = robot->super_cap != NULL
                                           ? (uint16_t)(robot->super_cap->cap_msg.cap_v * 100.0f)
                                           : 0U;
    chassis_tx.robot_id = (uint8_t)ref->GameRobotState.robot_id;
    chassis_tx.super_cap_mode = (uint8_t)supercap_mode;
    // 旧舵轮编码保留为 0；洞哨导航与大 Yaw 补偿共用下方实测 chassis_wz_mrad_s / 有效位。
    chassis_tx.chassis_yaw_rate = 0;
    FillChassisSpeedFeedback();
    FillChassisYawFeedback();
    CANCommSend(can_comm_instance, (uint8_t *)&chassis_tx);
}
// 解析底盘板收到的遥控数据
static void DualBoardCtrlSet()
{
    if (CANCommHasReceived(can_comm_instance) && CANCommIsOnline(can_comm_instance))
    {
#ifdef USE_DUAL_RC
        // 云台报文与 sentry_chassis 相同；适配到本底盘已有控制入口，不改变 SI 速度解算。
        taskENTER_CRITICAL();
        if (can_comm_instance->update_flag)
            passage_last_can_ms = HAL_GetTick();
        memcpy(&sentry_snapshot, CANCommGet(can_comm_instance), sizeof(sentry_snapshot));
        taskEXIT_CRITICAL();
        sentry_rx = &sentry_snapshot;
        sentry_follow_flags = sentry_rx->follow_flags;
        rc_data_old->Rc_vx = sentry_rx->remote.vx_stick;
        rc_data_old->Rc_vy = sentry_rx->remote.vy_stick;
        rc_data_old->Rotate_speed = sentry_rx->remote.wz_stick;
        rc_data_old->Spin_speed = sentry_rx->remote.dial;
        // 水平过洞档由大 Yaw 单独改变枪口方向，小 Yaw 在云台侧保持中位；
        // 平移坐标换算只用大 Yaw，稳定水平态的车体旋转由右摇杆直接给出，不再 FOLLOW。
        // 竖直档继续使用大小 Yaw 的合成朝向。
        const float big_yaw_angle = (float)sentry_rx->remote.gimbal_yaw_angle;
        const float small_yaw_delta = (float)sentry_rx->remote.small_yaw_delta_x10 * 0.1f;
        const uint8_t horizontal_yaw =
            (sentry_follow_flags & (SENTRY_FOLLOW_FLAG_ALIGN | SENTRY_FOLLOW_FLAG_HORIZONTAL)) != 0;
        rc_data_old->Yaw_motor_angle = (switch_is_up(sentry_rx->switch_left) || horizontal_yaw)
                                           ? big_yaw_angle
                                           : big_yaw_angle + small_yaw_delta;
        rc_data_old->Switch_right = sentry_rx->remote.switch_right;
        rc_data_old->Switch_left = sentry_rx->switch_left;
        rc_data_old->nav_vx = sentry_rx->nav_vx;
        rc_data_old->nav_vy = sentry_rx->nav_vy;
        rc_data_old->nav_wz = sentry_rx->nav_wz;
        rc_data_old->nav_valid = sentry_rx->nav_valid;
        rc_data_old->passage_flag = sentry_rx->passage_flag;
        rc_data_old->passage_yaw_delta = sentry_rx->passage_yaw_delta;
#elif defined(USE_DUAL_RC_NEW)
        *rc_data_new = *(Send_Data_RC_NEW *)CANCommGet(can_comm_instance);
#endif

#ifdef USE_DUAL_RC
        robot->rc_data[TEMP].rc.rocker_l_ = rc_data_old->Rc_vx; // todo:后面chassis改改把负号去掉
        robot->rc_data[TEMP].rc.rocker_l1 = rc_data_old->Rc_vy;
        robot->rc_data[TEMP].rc.rocker_r_ = rc_data_old->Rotate_speed;
        robot->rc_data[TEMP].rc.dial = rc_data_old->Spin_speed;
        robot->rc_data[TEMP].rc.switch_right = rc_data_old->Switch_right;
        robot->rc_data[TEMP].rc.switch_left = rc_data_old->Switch_left;

        if (switch_is_mid(rc_data_old->Switch_right))
        {
            // gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
            if (abs(rc_data_old->Spin_speed) > REMOTE_DIAL_DEADBAND)
            {
                chassis_ctrl_cmd->chassis_mode = CHASSIS_ROTATE;
            }
            else
                chassis_ctrl_cmd->chassis_mode = CHASSIS_FOLLOW;
        }

#elifdef USE_DUAL_RC_NEW
        vt13_rc_data->rc.rocker_l_ = rc_data_new->Rc_vx;
        vt13_rc_data->rc.rocker_l1 = rc_data_new->Rc_vy;
        vt13_rc_data->rc.rocker_r_ = rc_data_new->Rotate_speed;
        vt13_rc_data->rc.dial = rc_data_new->Spin_speed;
        vt13_rc_data->rc.mode_switch = rc_data_new->Mode_switch;
        robot->control_mode = rc_data_new->Control_mode;
        vt13_rc_data->button_status.pause_flag = rc_data_new->Pause_flag;
#endif
    }
    else
    {
        /* 双板链路断开: 遥控与导航数据都不可信, 把导航指令标记为无效
         * (EmergencyHandler 会在此基础上把底盘置 CHASSIS_POWER_OFF, 这里只是不让陈旧值被采用) */
#ifdef USE_DUAL_RC
        sentry_follow_flags = 0U;
        rc_data_old->nav_valid = 0;
        rc_data_old->passage_flag = NAV_PASSAGE_NORMAL;
        rc_data_old->passage_yaw_delta = 0.0f;
#elif defined(USE_DUAL_RC_NEW)
        rc_data_new->nav_valid = 0;
        rc_data_new->passage_flag = NAV_PASSAGE_NORMAL;
        rc_data_new->passage_yaw_delta = 0.0f;
#endif
    }
}
#endif
#ifndef USE_LOCAL_RC
static void NotifyDualBoardCommLost(void)
{
    static uint8_t lost_notified;
    if (can_comm_instance == NULL)
        return;

    // 上电等待原有守护超时；恢复后重新允许下一次掉线报警。
    if (CANCommIsOnline(can_comm_instance))
    {
        if (CANCommHasReceived(can_comm_instance))
            lost_notified = 0U;
        return;
    }
    // 入队成功后才锁存，避免蜂鸣器未就绪或队列满时漏报。
    if (!lost_notified && BuzzerNotify(BUZZER_PATTERN_COMM_LOST, NULL) == BUZZER_OK)
        lost_notified = 1U;
}

static void NotifyControlModeChange(void)
{
    static uint8_t mode_seen;
    static Control_Mode_e last_mode;
    if (chassis_ctrl_cmd->chassis_mode == CHASSIS_POWER_OFF)
    {
        mode_seen = 0U;
        return;
    }
    if (mode_seen && last_mode == MANUAL_MODE && robot->control_mode == NAVIGATOR_MODE)
        BuzzerBeep(1);
    last_mode = robot->control_mode;
    mode_seen = 1U;
}
#endif

void RobotInit()
{
    robot = (RobotInstance *)zmalloc(sizeof(RobotInstance));
#ifndef USE_LOCAL_RC
    // 要在云台和底盘任务开始之前完成该任务的初始化
    vTaskDelay(CAN_COMM_TASK_INIT_TIME);
    // 初始化CAN接收
    can_comm_instance = CANCommInit(&comm_config);
#endif
#ifdef USE_LOCAL_RC
    // 遥控器直连底盘板：旧款 DBUS 接 USART3。
#ifdef USE_DUAL_RC
    robot->rc_data = RemoteControlInit(&huart3);
    rc_data = robot->rc_data;
    rc_data_last = (RC_ctrl_t *)zmalloc(sizeof(RC_ctrl_t));
    *rc_data_last = *rc_data; // 记录上一次遥控器的状态
#elif defined(USE_DUAL_RC_NEW)
    robot->vt13_rc_data = VT13RemoteInit(&huart6);
    vt13_rc_data = robot->vt13_rc_data;
#endif
#else
#ifdef USE_DUAL_RC
    // 使用旧遥控器
    rc_data_old = (Send_Data_RC *)zmalloc(sizeof(Send_Data_RC));
    sentry_rx = (const SentryGimbalToChassis_s *)CANCommGet(can_comm_instance);
    rc_data_last = (RC_ctrl_t *)zmalloc(sizeof(RC_ctrl_t));
    robot->rc_data = (RC_ctrl_t *)zmalloc(sizeof(RC_ctrl_t));
    *rc_data_last = *robot->rc_data; // 记录上一次遥控器的状态
    rc_data = robot->rc_data;
#elif defined(USE_DUAL_RC_NEW)
    // 使用新VT13遥控器
    robot->vt13_rc_data = (VT13_RC_t *)zmalloc(sizeof(VT13_RC_t));
    vt13_rc_data = robot->vt13_rc_data;
    rc_data_new = (Send_Data_RC_NEW *)zmalloc(sizeof(Send_Data_RC_NEW));
#endif
#endif

    // robot->vision_recv_data = VisionInit(&gimbal_init_config.imu_init_config);
    // 导航位于云台板 UART7；本板接收 0x210 导航指令，经 0x211 回传共享的 24 字节反馈。

    // 本目标未分配裁判串口，复用模块的数据区，不再分配一份收不到数据的副本。
    robot->referee_data = GetReferee();
    robot->sentry_mode = OFFENSE_POSE;

    robot->super_cap = SuperCapInit(&super_cap_config);

    robot->chassis = ChassisInit(&chassis_init_config);

    // 初始化控制命令指针
    chassis_ctrl_cmd = &robot->chassis->chassis_ctrl_cmd;
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发频率) */
void RobotCMDTask()
{
    time = DWT_GetTimeline_s();
#ifndef USE_LOCAL_RC
    static float last_rc_dualboard_time = 0.0f;
    static uint8_t rc_dualboard_first_run = 1;
    // 双板数据按100Hz更新，其他安全逻辑维持高频
    if (rc_dualboard_first_run || (time - last_rc_dualboard_time) >= 0.012f)
    {
        rc_dualboard_first_run = 0;
        last_rc_dualboard_time = time;
        Chassis_CANCommSend();
    }
    DualBoardCtrlSet();
    NotifyDualBoardCommLost();
#endif
    CalcOffsetAngle();
    RemoteControlSet();
    // MouseKeySet();
    EmergencyHandler();  // 处理模块离线和遥控器急停等紧急情况
#if defined(USE_DUAL_RC) && !defined(USE_LOCAL_RC)
    PassageControlSet();
#endif
#ifndef USE_LOCAL_RC
    NotifyControlModeChange();
#endif
#ifndef DISABLE_YAW_HOLD
    if (!passage_active)
        YawHoldControlSet(); // 过洞请求使用自己的目标，普通航向保持不覆盖它。
#endif
    ChassisTranslationToBodyFrame();
}

void RobotTask()
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    GimbalTask();
#endif
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    RobotCMDTask();
    // SuperCapControl();
    chassis_ctrl_cmd->max_power = 250;
    // ModeControl();
    ChassisTask();
    // 0x211 回传使用 ChassisToGimbal_s；协议不包含旧版 fb_vx/fb_vy/fb_wz 字段。
    // SuperCapSendMessage(robot->super_cap,
    //     (int16_t)robot->referee_data->GameRobotState.chassis_power_limit,
    //     robot->referee_data->PowerHeatData.buffer_energy,
    //     robot->referee_data->GameRobotState.power_management_chassis_output);
#endif
}
