#include "robot.h"

#include "can_comm.h"
#include "general_def.h"
#include "master_process.h"
#include "new_RC_VT13.h"
#include "robot_config.h"
#include "user_lib.h"
#include <math.h>

static RobotInstance *robot;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static Gimbal_Ctrl_Cmd_s *gimbal_ctrl_cmd;
static Shoot_Ctrl_Cmd_s *shoot_ctrl_cmd;
static Vision_Receive_s *vision_recv_data;
#ifdef USE_DUAL_RC
static RC_ctrl_t *rc_data;
static Send_Data_RC *send_data;
#elifdef USE_DUAL_RC_NEW
static Send_Data_RC_NEW *send_data_new;
static VT13_RC_t *vt13_rc_data;
#endif
static CANCommInstance *can_comm_instance = NULL;
static Referee_Data *RefereeData;
static float time = 0; // 判断按钮按下需要重复读取时间，这里简化成一次读取

/* 导航小电脑接在云台板 USART1: 指令在本板解析, 再经 CAN2 0x210 转发给底盘板;
 * 反馈包 0x0001/0x000B/0x0010 也由本板 USART1 发出。 */
static navigator_send_t *nav_send = NULL;
/* 本板不接裁判系统, 0x0001/0x000B 的数据源恒为 0 (协议允许未接裁判系统时照常发帧);
 * 目前只有 robot_id 能从底盘板经 CAN2 转发过来。 */
static referee_info_t nav_referee = {0};

static float DecodeBulletSpeedFromU16(uint16_t speed_raw)
{
    float speed_mps = (float)speed_raw / 100.0f;
    if (speed_mps > 30.0f)
        return 30.0f;
    return speed_mps;
}

static float ClampFloat(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

/**
 * @brief pitch 限位: 直接使用 IMU 俯仰角域, 不依赖电机 total_angle.
 */
static void PitchAngleLimit(void)
{
    if (robot == NULL || robot->gimbal == NULL || gimbal_ctrl_cmd == NULL)
        return;
    if (robot->gimbal->gimbal_IMU_data == NULL)
        return;
    if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_POWER_OFF)
        return;

    gimbal_ctrl_cmd->pitch = ClampFloat(gimbal_ctrl_cmd->pitch, PITCH_MIN_IMU_DEG, PITCH_MAX_IMU_DEG);
}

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
// static void CalcOffsetAngle() {
//   angle = (uint16_t)robot->gimbal->yaw_motor->measure.angle_single_round;
//   float delta =YAW_ALIGN_ANGLE - angle;
//   chassis_ctrl_cmd->offset_angle = delta;
//
//   if (chassis_ctrl_cmd->offset_angle > 180.0f) {
//     chassis_ctrl_cmd->offset_angle -= 360.0f;
//   } else if (chassis_ctrl_cmd->offset_angle <= -180.0f) {
//     chassis_ctrl_cmd->offset_angle += 360.0f;
//   }
// }

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
#ifdef USE_DUAL_RC
static void RemoteControlSet()
{
    static float not_found_time = 0.0f; // 最后一次看到目标
    static float sweep_start_time = 0.0f;
    static float sweep_phase = 0.0f;
    static uint8_t sweep_started = 0;

    /* ---- 左拨杆: 中/上 = 自动(视觉), 上 = 武装; 右拨杆: 中/上 = 使能, 上 = 允许扫头 ---- */
    const uint16_t sw_left = rc_data[TEMP].rc.switch_left;
    const uint16_t sw_right = rc_data[TEMP].rc.switch_right;
    const uint8_t auto_mode = switch_is_mid(sw_left) || switch_is_up(sw_left);
    const uint8_t fire_armed = switch_is_up(sw_left);
    const uint8_t has_target = has_non_zero_data(vision_recv_data);

    if (has_target)
        not_found_time = time;
    // 扫头: 右[上] + 丢目标超时, 只认右拨杆, 与左拨杆无关
    const uint8_t sweep_active = switch_is_up(sw_right) && !has_target && (time - not_found_time > 0.5f);

    /* ---- 右拨杆: 中/上 -> 云台使能 ---- */
    if (switch_is_mid(sw_right) || switch_is_up(sw_right))
    {
        gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
    }

    /* ---- 左拨杆: 上 -> 武装(摩擦轮); 其余档位发射关闭 ---- */
    if (fire_armed)
    {
        shoot_ctrl_cmd->shoot_mode = SHOOT_ON;
        shoot_ctrl_cmd->friction_mode = FRICTION_ON;
    }
    else
    {
        shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
        shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
    }
    shoot_ctrl_cmd->load_mode = LOAD_STOP; // 真正开火由下面的视觉段决定

    /* ---- 左拨杆: 中/上 -> 自动(视觉); 退出自动必须回落手动, 否则摇杆失效 ---- */
    if (auto_mode)
    {
        gimbal_ctrl_cmd->gimbal_mode = GIMBAL_VISION;
    }
    else if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_VISION)
    {
        gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
    }

    /* ---- 云台: 扫头 > 视觉 > 右摇杆 ---- */
    if (sweep_active)
    {
        const float search_center = 10.0f;
        const float search_amp = 10.0f;
        const float search_omega = PI * 4.0f; // 对应2Hz
        gimbal_ctrl_cmd->yaw += 0.15f;
        if (!sweep_started)
        { // 进入扫头: 按当前 pitch 反解相位, 避免正弦跳变
            const float normalized = ClampFloat((gimbal_ctrl_cmd->pitch - search_center) / search_amp, -1.0f, 1.0f);
            sweep_phase = asinf(normalized);
            sweep_start_time = time;
            sweep_started = 1;
        }
        gimbal_ctrl_cmd->pitch =
            search_center + search_amp * sinf(search_omega * (time - sweep_start_time) + sweep_phase);
    }
    else
    {
        sweep_started = 0; // 退出即清, 下次进入重新取相位
        if (has_target && auto_mode)
        {
            // 保持 += (未与视觉确认是绝对角还是增量); 若视觉发绝对角需改成 =
            gimbal_ctrl_cmd->yaw += vision_recv_data->gimbal_receive.yaw;
            gimbal_ctrl_cmd->pitch += vision_recv_data->gimbal_receive.pitch;
            if (fire_armed)
            { // 左[中]只看不打, 左[上]才接受视觉开火
                switch (vision_recv_data->shoot_receive.fire_flag)
                {
                case 1:
                    shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE;
                    break;
                default:
                    break;
                }
            }
        }
        else if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_ON)
        {
            // 手动: 右摇杆增量
            gimbal_ctrl_cmd->yaw += -0.0003f * (float)rc_data[TEMP].rc.rocker_r_;
            gimbal_ctrl_cmd->pitch -= 0.0001f * (float)rc_data[TEMP].rc.rocker_r1;
        }
    }

    robot->control_mode = auto_mode ? NAVIGATOR_MODE : MANUAL_MODE;
}

static void MouseKeySet()
{
    static float trigger_time = 0; // 触发时间
    if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_ON)
    {
        gimbal_ctrl_cmd->yaw -= (float)rc_data[TEMP].mouse.x * 0.007f;   // 横向灵敏度调节
        gimbal_ctrl_cmd->pitch += (float)rc_data[TEMP].mouse.y * 0.003f; // 纵向灵敏度调节 (负号反转Y轴)
    }
    switch (rc_data[TEMP].mouse.press_r % 2)
    { // 右键进入自瞄预备模式
    case 1:
        if (has_non_zero_data(vision_recv_data) == 1)
        {
            gimbal_ctrl_cmd->gimbal_mode = GIMBAL_VISION; // 右键自瞄开启

            gimbal_ctrl_cmd->yaw = vision_recv_data->gimbal_receive.yaw;
            gimbal_ctrl_cmd->pitch = vision_recv_data->gimbal_receive.pitch;
            // shoot_ctrl_cmd->load_mode=vision_recv_data->shoot_receive.fire_flag;
        }
        else
            gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON; // 人工操控模式
        break;
    default:
        break;
    }
    switch (rc_data[TEMP].mouse.press_l % 2) // 左键发射
    {
    case 0:
        if (!switch_is_up(rc_data[TEMP].rc.switch_left))
        {
            shoot_ctrl_cmd->load_mode = LOAD_STOP;
            trigger_time = time;
        }
        break;
    default:
        if (shoot_ctrl_cmd->friction_mode == FRICTION_ON &&
            (vision_recv_data->shoot_receive.fire_flag || rc_data[TEMP].mouse.press_r % 2 == 0)) // 需预先开启摩擦轮
        {
            shoot_ctrl_cmd->load_mode = LOAD_1_BULLET;
            if (time - trigger_time > 1.0f) // 长按检测，1秒
            {
                shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE;
            }
        }
        break;
    }

    // switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4)  // C键设置底盘速度
    // {
    //   case 0:
    //     chassis_ctrl_cmd->chassis_speed_buff = 10000;
    //     break;
    //   case 1:
    //     chassis_ctrl_cmd->chassis_speed_buff = 20000;
    //     break;
    //   case 2:
    //     chassis_ctrl_cmd->chassis_speed_buff = 30000;
    //     break;
    //   default:
    //     chassis_ctrl_cmd->chassis_speed_buff = 40000;
    //     break;
    // }
    // switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Q]%2) //Q自旋开启
    // {
    //   case 0:
    //     chassis_ctrl_cmd-> chassis_mode = CHASSIS_FOLLOW ;
    //     chassis_ctrl_cmd->wz+=(float)rc_data[TEMP].mouse.x * 30.0f; //主动跟随量
    //     break;
    //   default:
    //     chassis_ctrl_cmd-> chassis_mode = CHASSIS_ROTATE ;
    //     break;
    // }
}
#elifdef USE_DUAL_RC_NEW
static void RemoteControlSet()
{
    static float trigger_time = 0; // 扳机触发时间
    // static float NotFoundTime = 0.0f;      // 最后一次识别到目标的时间
    // static float search_start_time = 0.0f;
    // static float search_phase = 0.0f;
    // static uint8_t search_start_flag = 0;
    // 使用VT13遥控器的新控制逻辑
    // 控制云台&打弹
    if (switch_middle(vt13_rc_data->rc.mode_switch))
    { // 中档
        gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
    }
    if (switch_right(vt13_rc_data->rc.mode_switch))
    {
        // 上档
        shoot_ctrl_cmd->shoot_mode = SHOOT_ON;
        gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
        shoot_ctrl_cmd->friction_mode = FRICTION_ON;
        shoot_ctrl_cmd->load_mode = LOAD_STOP;
        if (vt13_rc_data->rc.trigger == 0)
            trigger_time = time;
        if (vt13_rc_data->rc.trigger == 1)
        {
            shoot_ctrl_cmd->load_mode = LOAD_1_BULLET;
            if (time - trigger_time > 2.0f)
                shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE;
        }
    }

    // 云台控制
    if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_ON)
    {
        gimbal_ctrl_cmd->yaw += -0.00015f * (float)vt13_rc_data->rc.rocker_r_;
        gimbal_ctrl_cmd->pitch -= 0.00015f * (float)vt13_rc_data->rc.rocker_r1;
    }

    // 控制模式切换
    // if (vt13_rc_data->button_status.fn_2_flag == 1) {  // 按功能右键切换模式
    //   robot->control_mode = NAVIGATOR_MODE;
    // } else {
    robot->control_mode = MANUAL_MODE;
    // }

    // if (vt13_rc_data->button_status.fn_1_flag==0) {
    //   gimbal_ctrl_cmd->gimbal_mode = GIMBAL_VISION;
    //   if (has_non_zero_data(vision_recv_data)==1){
    //     gimbal_ctrl_cmd->yaw=vision_recv_data->gimbal_receive.yaw;
    //     gimbal_ctrl_cmd->pitch=vision_recv_data->gimbal_receive.pitch;
    //     switch (vision_recv_data->shoot_receive.fire_flag) {
    //       case 0:
    //         shoot_ctrl_cmd->load_mode=LOAD_STOP;
    //         break;
    //       case 1:
    //         shoot_ctrl_cmd->load_mode=LOAD_BURSTFIRE;
    //         break;
    //       default:
    //         shoot_ctrl_cmd->load_mode=LOAD_STOP;
    //         break;
    //     }
    //     NotFoundTime=time;                   //识别到装甲板
    //     search_start_flag = 0;
    //   }
    //   else if (time-NotFoundTime>1.25f){      //丢失目标超0.5秒，进入寻敌模式
    //     const float search_center = 10.0f;
    //     const float search_amp = 10.0f;
    //     const float search_omega = PI * 4.0f;  // 对应2Hz
    //     if (robot->gimbal->yaw_motor->daemon->temp_count==2) gimbal_ctrl_cmd->yaw += 0.15f;
    //     if (!search_start_flag) {
    //       const float normalized = ClampFloat((gimbal_ctrl_cmd->pitch - search_center) / search_amp, -1.0f, 1.0f);
    //       search_phase = asinf(normalized);  // 把当前pitch角度转化到相位
    //       search_start_time = time;
    //       search_start_flag = 1;
    //     }
    //     gimbal_ctrl_cmd->pitch = search_center + search_amp * sinf(search_omega * (time - search_start_time) +
    //     search_phase);
    //   }
    // } else {
    //   search_start_flag = 0;
    // }
}

static void MouseKeySet()
{
    static float trigger_time = 0; // 触发时间
    if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_ON)
    {
        gimbal_ctrl_cmd->yaw -= (float)vt13_rc_data->mouse_key.mouse.x * 0.003f;
        gimbal_ctrl_cmd->pitch -= (float)vt13_rc_data->mouse_key.mouse.y * 0.0015f;
    }

    // 右键自瞄
    switch (vt13_rc_data->mouse_key.mouse.press_r % 2)
    {
    case 1:
        if (has_non_zero_data(vision_recv_data) == 1)
        {
            gimbal_ctrl_cmd->gimbal_mode = GIMBAL_VISION;
            gimbal_ctrl_cmd->yaw = vision_recv_data->gimbal_receive.yaw;
            gimbal_ctrl_cmd->pitch = vision_recv_data->gimbal_receive.pitch;
            shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE; // 连发
        }
        else
        {
            gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
            shoot_ctrl_cmd->load_mode = LOAD_STOP;
        }
        break;
    default:
        shoot_ctrl_cmd->load_mode = LOAD_STOP;
        break;
    }

    // 左键发射
    switch (vt13_rc_data->mouse_key.mouse.press_l)
    {
    case 0:
        if (vt13_rc_data->rc.trigger == 0)
        {
            // 停止发射逻辑
            trigger_time = time;
        }
        break;
    default:
        // 发射逻辑
        if (shoot_ctrl_cmd->friction_mode == FRICTION_ON)
        {
            if (time - trigger_time > 1.0f)
            {
                shoot_ctrl_cmd->load_mode = LOAD_BURSTFIRE; // 连发
            }
            else
            {
                shoot_ctrl_cmd->load_mode = LOAD_1_BULLET; // 单发
            }
        }
        break;
    }
}
#else
// 如果没有定义任何遥控器宏，提供空实现
static void RemoteControlSet()
{
}
static void MouseKeySet()
{
}
#endif

// pitch 堵转保护: 目标角与 IMU 俯仰角之差过大并持续超时, 直接关云台.
// 触发后保持失能, 直到偏差回落到 PITCH_STALL_CLEAR_DEG 以内自动解除.
static float pitch_stall_t0 = 0.0f;   // 超限起始时刻, 0 表示当前未超限
static uint8_t pitch_stall_off = 0;   // 1 = 已保护停机
static uint8_t pitch_stall_armed = 0; // 1 = 已进入正常区, 允许判堵转

static void PitchStallProtect(void)
{
    if (robot == NULL || robot->gimbal == NULL || robot->gimbal->gimbal_IMU_data == NULL)
        return;

    /* 进入本分支说明是"上层"(拨杆打下/急停)要求关云台: 本次 RobotCMDTask 已重算
     * 过 gimbal_mode, 保护自己置的 OFF 会在下一周期被上层覆盖, 因此这里清除锁存,
     * 实现"拨杆打下再上即可复位". */
    if (gimbal_ctrl_cmd->gimbal_mode == GIMBAL_POWER_OFF)
    {
        pitch_stall_t0 = 0.0f;
        pitch_stall_off = 0;
        pitch_stall_armed = 0;
        return;
    }

    const float err = fabsf(gimbal_ctrl_cmd->pitch - robot->gimbal->gimbal_IMU_data->Pitch);
    if (err < PITCH_STALL_CLEAR_DEG)
        pitch_stall_armed = 1; // 到过目标附近 -> 武装

    if (pitch_stall_off)
    {
        if (err < PITCH_STALL_CLEAR_DEG)
        { // 回到目标附近 -> 解除保护
            pitch_stall_off = 0;
            pitch_stall_t0 = 0.0f;
        }
        else
        {
            gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
        }
        return;
    }

    if (!pitch_stall_armed)
        return; // 上电回中/大目标追赶阶段, 先不判堵转

    if (err > PITCH_STALL_ERR_DEG)
    {
        if (pitch_stall_t0 == 0.0f)
        {
            pitch_stall_t0 = time;
        }
        else if (time - pitch_stall_t0 > PITCH_STALL_TIME_S)
        {
            pitch_stall_off = 1;
            gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
            LOGERROR("[CMD] pitch stall protect, gimbal off");
        }
    }
    else
    {
        pitch_stall_t0 = 0.0f;
    }
}

/**
 * @brief 取一次导航速度指令并写入上行包
 * @note  NavigatorGetCmd 内部含 500ms 看门狗; 离线时显式下发零速, 避免底盘板
 *        沿用上一次的陈旧指令(遥控器数据可以陈旧, 速度指令不行)
 */
static void FillNavCmd(float *vx, float *vy, float *wz, uint8_t *valid)
{
    robot_cmd_t cmd;
    *valid = NavigatorGetCmd(&cmd);
    if (*valid)
    {
        *vx = cmd.speed_vector.vx;
        *vy = cmd.speed_vector.vy;
        *wz = cmd.speed_vector.wz;
    }
    else
    {
        *vx = 0.0f;
        *vy = 0.0f;
        *wz = 0.0f;
    }
}

/* 发 0x210: 内部按 12 ms 节流(约 83Hz), 每周期调用即可.
 * 依赖文件内 time (由 RobotCMDTask 每周期更新), 只在 RobotCMDTask 中调用. */
static void Gimbal_CANCommSend(void)
{
    static float last_send_time = 0.0f;
    static uint8_t first_run = 1;
    if (!first_run && (time - last_send_time) < 0.012f)
        return;
    first_run = 0;
    last_send_time = time;

#ifdef USE_DUAL_RC
    if (can_comm_instance == NULL || rc_data == NULL)
    {
        return;
    }

    send_data->Rc_vx =
        rc_data->rc.rocker_l_ + rc_data[TEMP].key[KEY_PRESS].d * 660 - rc_data[TEMP].key[KEY_PRESS].a * 660;

    send_data->Rc_vy =
        rc_data->rc.rocker_l1 + rc_data[TEMP].key[KEY_PRESS].w * 660 - rc_data[TEMP].key[KEY_PRESS].s * 660;

    send_data->Rotate_speed = rc_data->rc.rocker_r_ + rc_data[TEMP].mouse.x * 2.0f;

    send_data->Spin_speed = rc_data->rc.dial + rc_data[TEMP].key[KEY_PRESS].q * 300;

    send_data->Yaw_motor_angle =
        robot->gimbal->yaw_motor->measure.angle_single_round; // 去掉 int16 截断, 保留 float 精度供底盘算相对角

    send_data->Switch_right = rc_data->rc.switch_right;

    send_data->Switch_left = rc_data->rc.switch_left;

    FillNavCmd(&send_data->nav_vx, &send_data->nav_vy, &send_data->nav_wz, &send_data->nav_valid);

    CANCommSend(can_comm_instance, (void *)send_data);
#elifdef USE_DUAL_RC_NEW
    if (can_comm_instance == NULL || vt13_rc_data == NULL)
    {
        return;
    }

    send_data_new->Rc_vx = vt13_rc_data->rc.rocker_l_ + vt13_rc_data->mouse_key.keyboard.d * 660 -
                           vt13_rc_data->mouse_key.keyboard.a * 660;

    send_data_new->Rc_vy = vt13_rc_data->rc.rocker_l1 + vt13_rc_data->mouse_key.keyboard.w * 660 -
                           vt13_rc_data->mouse_key.keyboard.s * 660;

    send_data_new->Rotate_speed = vt13_rc_data->rc.rocker_r_ + vt13_rc_data->mouse_key.mouse.x * 2;

    send_data_new->Spin_speed = vt13_rc_data->rc.dial - vt13_rc_data->mouse_key.keyboard.shift * 700;

    send_data_new->Yaw_motor_angle = robot->gimbal->yaw_motor->measure.angle_single_round;

    send_data_new->Mode_switch = vt13_rc_data->rc.mode_switch;

    send_data_new->Control_mode = robot->control_mode;

    send_data_new->Pause_flag = vt13_rc_data->button_status.pause_flag;

    FillNavCmd(&send_data_new->nav_vx, &send_data_new->nav_vy, &send_data_new->nav_wz, &send_data_new->nav_valid);

    CANCommSend(can_comm_instance, (void *)send_data_new);
#endif
}

/**
 * @brief yaw 电机单圈编码器角 -> 底盘相对云台的偏角 (chassis_to_gimbal_yaw)
 * @param yaw_ecd_angle 本板 yaw 电机 angle_single_round, 单位度, 0~360
 * @return (-180, 180] 度, 绕 +z 俯视逆时针为正:
 *         以云台指向为 0 基准, 底盘车头相对它偏了多少度, 偏左(逆时针)为正
 * @note   对齐位置由 YAW_CHASSIS_ALIGN_ECD 定义(云台与底盘同向)。
 *         本板直接读编码器, 不经双板 CAN, 无传输延迟。
 */
static float ChassisToGimbalYaw(float yaw_ecd_angle)
{
    float delta = yaw_ecd_angle - YAW_ALIGN_ANGLE;
    if (delta > 180.0f)
        delta -= 360.0f;
    else if (delta <= -180.0f)
        delta += 360.0f;
    return delta;
}

/* 云台板本地的姿态量: 底盘相对云台角 + 陀螺仪 yaw 角速度。
 * 全部直接读本板传感器, 与双板链路是否在线无关。 */
static void FillNavAttitude()
{
    if (nav_send == NULL || robot->gimbal == NULL)
    {
        return;
    }
    if (robot->gimbal->yaw_motor != NULL)
    {
        nav_send->yaw = ChassisToGimbalYaw(robot->gimbal->yaw_motor->measure.angle_single_round);
    }
    if (robot->gimbal->gimbal_IMU_data != NULL)
    {
        nav_send->gimbal_gyro_wz = robot->gimbal->gimbal_IMU_data->Gyro[2]; // IMU 机体系 z 轴角速度, rad/s
    }
}

static void DualBoardCtrlSet()
{
    if (CANCommIsOnline(can_comm_instance))
    {
        // 检查是否有新数据更新
        *RefereeData = *(Referee_Data *)CANCommGet(can_comm_instance);
        // 底盘转发的发射参数; 断链时保持最后一次有效值(RefereeData 不再刷新)
        shoot_ctrl_cmd->initial_speed = DecodeBulletSpeedFromU16(RefereeData->initial_speed);
        shoot_ctrl_cmd->shooter_barrel_heat = RefereeData->shooter_17mm_barrel_heat;
        // 导航 0x0010 反馈: 速度来自底盘观测器 fused; yaw 由 FillNavAttitude() 本板给, 这里不碰
        if (nav_send != NULL)
        {
            nav_send->vx = RefereeData->fb_vx;
            nav_send->vy = RefereeData->fb_vy;
            nav_send->wz = RefereeData->fb_wz;
        }
        // 本板无裁判系统, 仅 robot_id 可从底盘板转发获得
        nav_referee.GameRobotState.robot_id = RefereeData->robot_id;
    }
    else if (nav_send != NULL)
    {
        // 双板链路断开: 底盘板此时已急停(其 CAN2 daemon 100ms 超时), 速度反馈归零比沿用陈旧值更诚实
        nav_send->vx = nav_send->vy = nav_send->wz = 0.0f;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
#ifdef USE_DUAL_RC
    // 旧遥控器紧急处理逻辑
    // 两switch都在下断电
    if ((switch_is_down(rc_data[TEMP].rc.switch_right) && switch_is_down(rc_data[TEMP].rc.switch_left)) ||
        switch_is_off(rc_data[TEMP].rc.switch_left) || switch_is_off(rc_data[TEMP].rc.switch_right)) // 全部失能
    {
        robot->robot_mode = ROBOT_POWER_ON; //?
        gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
        shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
        shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
        shoot_ctrl_cmd->load_mode = LOAD_STOP;
        for (int i = 0; i < 16; i++)
            rc_data[TEMP].key_count[KEY_PRESS][i] = 0; // 复位    注意：更改键位的时候要对这里以及下面的复位进行大改。
        LOGERROR("[CMD] emergency stop!");
    }
    else
    {
        LOGINFO("[CMD] reinstate, robot ready");
    }
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || switch_is_off(rc_data[TEMP].rc.switch_left)) // 发射失能
    {
        shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
        shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
        shoot_ctrl_cmd->load_mode = LOAD_STOP;
    }
    else
    {
        if (gimbal_ctrl_cmd->gimbal_mode != GIMBAL_VISION) // 增加自瞄状态的优先级
            gimbal_ctrl_cmd->gimbal_mode = GIMBAL_ON;
    }

#elifdef USE_DUAL_RC_NEW
    // 新VT13遥控器紧急处理逻辑
    if (switch_left(vt13_rc_data->rc.mode_switch) || vt13_rc_data->button_status.pause_flag == 1 ||
        vt13_rc_data == NULL)
    { // 拨杆在左或按下暂停键时断电
        robot->robot_mode = ROBOT_POWER_ON;
        gimbal_ctrl_cmd->gimbal_mode = GIMBAL_POWER_OFF;
        shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
        shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
        shoot_ctrl_cmd->load_mode = LOAD_STOP;
        gimbal_ctrl_cmd->yaw = robot->gimbal->gimbal_IMU_data->YawTotalAngle;
        robot->gimbal->yaw_motor->motor_controller.pid_ref = robot->gimbal->gimbal_IMU_data->YawTotalAngle;
        LOGERROR("[CMD] emergency stop!");
    }
    else
    {
        LOGINFO("[CMD] reinstate, robot ready");
    }

    // shoot关闭
    if (switch_middle(vt13_rc_data->rc.mode_switch))
    { // 扳机按下时发射失能
        shoot_ctrl_cmd->shoot_mode = SHOOT_OFF;
        shoot_ctrl_cmd->friction_mode = FRICTION_OFF;
        shoot_ctrl_cmd->load_mode = LOAD_STOP;
    }

#endif
}

void RobotInit()
{
    robot = (RobotInstance *)zmalloc(sizeof(RobotInstance));
    RefereeData = (Referee_Data *)zmalloc(sizeof(Referee_Data));

#ifdef USE_DUAL_RC
    // 使用旧遥控器
    robot->rc_data = RemoteControlInit(&huart3); // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    send_data = (Send_Data_RC *)zmalloc(sizeof(Send_Data_RC));
    rc_data = robot->rc_data;
#elif defined(USE_DUAL_RC_NEW)
    // 使用新VT13遥控器
    robot->vt13_rc_data = VT13RemoteInit(&huart6);
    vt13_rc_data = robot->vt13_rc_data;
    send_data_new = (Send_Data_RC_NEW *)zmalloc(sizeof(Send_Data_RC_NEW));
#endif

    robot->gimbal = GimbalInit(&gimbal_init_config);
    robot->shoot = ShootInit(&shoot_init_config);

    // 初始化控制命令指针
    // chassis_ctrl_cmd = &robot->chassis->chassis_ctrl_cmd;
    // chassis_ctrl_cmd->max_power = 80;  // 随便给一个初始功率，后面应该要从裁判系统获取
    gimbal_ctrl_cmd = &robot->gimbal->gimbal_ctrl_cmd;
    shoot_ctrl_cmd = &robot->shoot->shoot_ctrl_cmd;

    robot->vision_recv_data = VisionInit(&gimbal_init_config.imu_init_config);
    // robot->super_cap = SuperCapInit(&super_cap_config)

    shoot_ctrl_cmd->heat_mode = NO_CONTROL;
    shoot_ctrl_cmd->bullet_speed_mode = ENABLE_BULLET_SPEED;
    // navigator_data  = robot->navigator_data;
    vision_recv_data = robot->vision_recv_data;

    // 导航小电脑接在本板 USART1: 收速度指令, 发 0x0001/0x000B/0x0010 三个反馈包
    robot->navigator_data = navigator_init(&huart1); // USART1, 115200 8N1
    robot->navigator_send_data = (navigator_send_t *)zmalloc(sizeof(navigator_send_t));
    nav_send = robot->navigator_send_data;

    can_comm_instance = CANCommInit(&comm_config);
}

/* 机器人核心控制任务, 由 robot 线程以 1kHz 调用 */
void RobotCMDTask()
{
    time = DWT_GetTimeline_s();

    Gimbal_CANCommSend(); // 0x210, 内部按 12ms 节流
    DualBoardCtrlSet();   // 0x211: 速度/robot_id, 并更新发射参数
    FillNavAttitude();    // 底盘相对云台角: 本板编码器本地算, 不依赖双板链路

    RemoteControlSet();
    // MouseKeySet();
    PitchAngleLimit();
    EmergencyHandler();  // 处理模块离线和遥控器急停等紧急情况
    PitchStallProtect(); // pitch 目标/实际偏差过大时关云台, 必须放在最后
}

void RobotTask()
{
    VisionSend();
    RobotCMDTask();
    GimbalTask();
    ShootTask();

    // 导航反馈: 内部按 10ms 槽位轮发 0x0001/0x000B/0x0010, 非阻塞;
    // navigator_send 内部不解引用空指针, 这里先判一次, 拿不到缓冲就整帧跳过
    if (nav_send != NULL)
    {
        navigator_send(&huart1, &nav_referee, nav_send);
    }

    // 正确的赋值方式 - 直接赋值指针值
    // robot->shoot->friction_motor[1];
}
