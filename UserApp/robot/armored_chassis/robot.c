/**
 * @file robot.c
 * @brief 重装底盘台架应用，负责电机注册、遥控使能、麦轮运动、齿条抬升、引导轮及侧边机构控制。
 */

#include <math.h>
#include <stdbool.h>

#include "bsp_dwt.h"
#include "remote_control.h"
#include "robot.h"
#include "robot_config.h"

static DJIMotorInstance *wheel_lf;
static DJIMotorInstance *wheel_rf;
static DJIMotorInstance *wheel_lr;
static DJIMotorInstance *wheel_rr;
static DJIMotorInstance *guide_left;
static DJIMotorInstance *guide_right;
static volatile float guide_target_deg;  // 两台引导电机相对各自上电零位的共用转子角度目标，单位 °
static DJIMotorInstance *side_left_3508;
static DJIMotorInstance *side_right_3508;
static DJIMotorInstance *side_left_2006;
static DJIMotorInstance *side_right_2006;
static volatile float side_offset_deg[4];  // 相对本次使能位置的转子角度，单位 °，顺序为左2006、右2006、左3508、右3508

static DMMotorInstance *lift_lf;
static DMMotorInstance *lift_rf;
static DMMotorInstance *lift_lr;
static DMMotorInstance *lift_rr;

// 抬升数组按左前、右前、左后、右后排列。模数为 2，前侧 30 齿，后侧 50 齿。
// 分度圆半径 r = 模数 × 齿数 / 2。齿条位移 s = r × 转角，线速度 v = r × 角速度。
static const float kLiftPitchRadiusMm[4] = {30.0f, 30.0f, 50.0f, 50.0f};
static const float kLiftSpeedMmS = 110.0f;  // 回零和正常升降共用的齿条轨迹速度，单位 mm/s
static const float kLiftSyncGain = 2.0f;   // 将各轴跟踪误差与四轴平均误差之差换算为纠偏速度，单位 1/s
static const float kLiftMaxSyncMmS = 1.0f; // 单轴纠偏速度的幅值上限，单位 mm/s

static volatile float lift_target_mm;      // 共用位移目标，松杆时保持，也可在摇杆回中时由 Ozone 写入
static volatile float lift_ref_mm;         // 回零时为向上搜索位移，正常升降时为应用分组软限位前的共用轨迹参考
static volatile float lift_position_mm[4]; // 各齿条相对上挡块的实测位移，回零后更新
static float lift_start_angle_rad[4];      // 回零时保存搜索起始角，触顶后改存各轴零位角
static float lift_speed_ff_rad_s[4];       // 叠加到各轴速度环参考值的角速度前馈，单位 rad/s

static bool lift_reference_ready; // 四路上挡块零位已建立
static bool lift_home_started;    // 本次回零搜索已初始化

static RC_ctrl_t *remote_data;
static bool motors_enabled; // 记录四个麦轮的输出状态，在遥控使能切换时更新
static float rotate_command;

/**
 * @brief 注册四个麦轮、六个引导和侧边机构电机、四个抬升电机，并初始化遥控接收。
 * @details 注册后停止各电机的控制输出，等待周期任务根据遥控状态开放输出。
 *          遥控接收使用 UART5 的 DBUS 接口。
 */
void RobotInit(void)
{
    wheel_lf = DJIMotorInit(&wheel_lf_config);
    DJIMotorStop(wheel_lf);
    wheel_rf = DJIMotorInit(&wheel_rf_config);
    DJIMotorStop(wheel_rf);
    wheel_lr = DJIMotorInit(&wheel_lr_config);
    DJIMotorStop(wheel_lr);
    wheel_rr = DJIMotorInit(&wheel_rr_config);
    DJIMotorStop(wheel_rr);

    guide_left = DJIMotorInit(&guide_left_config);
    DJIMotorStop(guide_left);
    guide_right = DJIMotorInit(&guide_right_config);
    DJIMotorStop(guide_right);

    side_left_3508 = DJIMotorInit(&side_left_3508_config);
    DJIMotorStop(side_left_3508);
    side_right_3508 = DJIMotorInit(&side_right_3508_config);
    DJIMotorStop(side_right_3508);
    side_left_2006 = DJIMotorInit(&side_left_2006_config);
    DJIMotorStop(side_left_2006);
    side_right_2006 = DJIMotorInit(&side_right_2006_config);
    DJIMotorStop(side_right_2006);

    lift_lf = DMMotorInit(&lift_lf_config);
    DMMotorStop(lift_lf);
    lift_rf = DMMotorInit(&lift_rf_config);
    DMMotorStop(lift_rf);
    lift_lr = DMMotorInit(&lift_lr_config);
    DMMotorStop(lift_lr);
    lift_rr = DMMotorInit(&lift_rr_config);
    DMMotorStop(lift_rr);

    remote_data = RemoteControlInit(&huart5);
}

/**
 * @brief 对已减去中位偏置的遥控通道应用死区并归一化。
 * @param[in] input 遥控通道原始值，正常范围为 -660 到 660。
 * @return 死区 [-10, 10] 内返回 0，其余返回按 660 归一化的有符号输入。
 */
static float RemoteAxis(int16_t input)
{
    if (input >= -10 && input <= 10)
    {
        return 0.0f;
    }
    return (float)input / 660.0f;
}

/**
 * @brief 统一切换四个麦轮的 DJI 电机输出状态。
 * @param[in] enabled 为 true 时允许输出，为 false 时由驱动发送零电流指令。
 */
static void SetDjiMotorsEnabled(bool enabled)
{
    DJIMotorInstance *const dji_motors[] = {
        wheel_lf, wheel_rf,
        wheel_lr, wheel_rr,
    };

    for (unsigned int i = 0; i < sizeof(dji_motors) / sizeof(dji_motors[0]); ++i)
    {
        if (enabled)
        {
            DJIMotorEnable(dji_motors[i]);
        }
        else
        {
            DJIMotorStop(dji_motors[i]);
        }
    }
}

/**
 * @brief 根据左摇杆和拨轮输入解算四个麦轮的速度目标并更新速度环。
 * @param[in] remote 当前有效的遥控数据。
 * @details 左摇杆竖直控制前后，水平控制横移，左拨轮控制自转。横移通道按实车方向直接取值。
 *          解算采用前进、左移和逆时针为正，四轮速度目标为电机转子角速度，单位为 °/s。
 */
static void WheelTask(const RC_ctrl_t *remote)
{
    const float max_wheel_speed_deg_s = 55536.0f;
    // 竖直通道按实车接线取反，使左摇杆上推对应前进。
    const float forward = -RemoteAxis(remote->rc.rocker_l1);
    const float left = RemoteAxis(remote->rc.rocker_l_);
    const float dial = RemoteAxis(remote->rc.dial);
    // 保留拨轮的转向符号，减小中心附近的灵敏度并平滑旋转指令。
    const float rotate_target = -0.50f * dial * fabsf(dial);

    rotate_command += 0.10f * (rotate_target - rotate_command);
    const float rotate = rotate_command;

    // 三轴叠加时统一缩放四轮目标，保持麦轮解算给出的速度比例。
    const float demand = fabsf(forward) + fabsf(left) + fabsf(rotate);
    const float speed_scale = max_wheel_speed_deg_s / fmaxf(1.0f, demand);

    DJIMotorSetPIDRef(wheel_lf, (forward - left - rotate) * speed_scale);
    DJIMotorSetPIDRef(wheel_rf, (forward + left + rotate) * speed_scale);
    DJIMotorSetPIDRef(wheel_lr, (forward + left - rotate) * speed_scale);
    DJIMotorSetPIDRef(wheel_rr, (forward - left + rotate) * speed_scale);
}

/**
 * @brief 以共用上行轨迹寻找机械上挡块，建立四路各自的零位。
 * @param[in,out] motors 按左前、右前、左后、右后排列的抬升电机实例。
 * @param[in] dt 相邻两次任务调用的实际时间间隔，单位为 s。
 * @return 正在回零或本周期完成回零时返回 true。力矩配置无效或达到搜索行程上限时返回 false，由调用方停止输出。
 * @pre 调用方已确认允许抬升输出，且四路驱动反馈有效。
 * @details 回零搜索以各轴启动角为起点，按共用正向位移推进。四轴同时满足速度和力矩判据达 0.10 s 后，
 *          把各自的当前角度记录为上挡块零位。前后组的伸出软限位在回零完成后生效。
 */
static bool LiftHomeTask(DMMotorInstance *const motors[4], float dt)
{
    static float all_stopped_s;

    if (!lift_home_started)
    {
        // 用各轴当前角度作为搜索起点，并绑定各轴的角速度前馈，回零和正常升降均使用该绑定。
        for (unsigned int i = 0; i < 4; ++i)
        {
            DMMotorInstance *motor = motors[i];
            const float threshold = kLiftHomeContactTorqueNm[i];
            const float limit = kLiftHomeTorqueLimitNm[i];

            if (threshold <= 0.0f || threshold >= limit || limit > motor->motor_controller.speed_PID.MaxOut)
                return false;

            lift_start_angle_rad[i] = motor->measure.total_angle;
            lift_speed_ff_rad_s[i] = 0.0f;
            motor->motor_controller.speed_feedforward_ptr = &lift_speed_ff_rad_s[i];
            motor->motor_settings.feedforward_flag |= SPEED_FEEDFORWARD;
        }

        lift_ref_mm = 0.0f;
        all_stopped_s = 0.0f;
        lift_home_started = true;
        return true;
    }

    // 用各轴齿轮半径将反馈角速度换算成齿条线速度，再按速度幅值和向上反馈力矩同时判断触顶。
    bool all_at_stop = true;
    for (unsigned int i = 0; i < 4; ++i)
    {
        const float speed_mm_s = motors[i]->measure.velocity * kLiftPitchRadiusMm[i];
        const bool at_stop = fabsf(speed_mm_s) <= 0.5f && motors[i]->measure.torque >= kLiftHomeContactTorqueNm[i];

        all_at_stop &= at_stop;
    }

    // 四轴须同时持续满足条件，任一轴未满足就重新计时。
    all_stopped_s = all_at_stop ? all_stopped_s + dt : 0.0f;

    // 搜索上限按共用参考位移判断，避免找不到上挡块时继续推进指令。
    if (lift_ref_mm >= 310.0f)
        return false;

    if (all_stopped_s >= 0.10f)
    {
        // 以各轴此刻的实测角度建立 0 mm，并撤掉本周期的触顶力矩。
        for (unsigned int i = 0; i < 4; ++i)
        {
            lift_start_angle_rad[i] = motors[i]->measure.total_angle;
            lift_speed_ff_rad_s[i] = 0.0f;
            DMMotorSetRef(motors[i], 0.0f);
        }

        lift_ref_mm = 0.0f;
        lift_target_mm = 0.0f;
        lift_reference_ready = true;
        return true;
    }

    // 在毫米坐标推进，再按各自的齿轮半径换算成角度目标和角速度前馈。
    lift_ref_mm = fminf(310.0f, lift_ref_mm + kLiftSpeedMmS * dt);

    for (unsigned int i = 0; i < 4; ++i)
    {
        DMMotorInstance *motor = motors[i];
        const float radius_mm = kLiftPitchRadiusMm[i];
        PIDInstance *speed_pid = &motor->motor_controller.speed_PID;
        const float normal_max_out = speed_pid->MaxOut;

        lift_speed_ff_rad_s[i] = kLiftSpeedMmS / radius_mm;
        // DMMotorSetPIDRef 会立即计算力矩，因此仅在本次计算期间使用回零上限。
        speed_pid->MaxOut = kLiftHomeTorqueLimitNm[i];
        DMMotorSetPIDRef(motor, lift_start_angle_rad[i] + lift_ref_mm / radius_mm);
        speed_pid->MaxOut = normal_max_out;
        DMMotorEnable(motor);
    }

    return true;
}

/**
 * @brief 管理四路抬升回零、共用升降轨迹、前后行程限位与同步纠偏。
 * @param[in] enabled 整机是否允许抬升电机输出。
 * @param[in] lift_stick 应用死区后的右摇杆竖直输入。正值伸出齿条，负值收回，零值保持位置目标。
 * @details 四路反馈有效时先完成机械回零。回零后，四轴以上挡块为 0 mm，向下伸出为负位移。
 *          前后组从同一条位移轨迹取得各自的位置参考，伸出时分别停在前侧和后侧软限位。
 *          从全伸位置收回时，后侧先收至前侧软限位，随后四轴沿共用轨迹收回。
 *          纠偏比较每轴相对本组目标的跟踪误差，使前后目标有意保留的位移差不参与纠偏。
 *          失能或反馈不可用时停止四路力矩输出，并重置尚未完成的回零搜索。
 */
static void LiftTask(bool enabled, float lift_stick)
{
    DMMotorInstance *const motors[] = {lift_lf, lift_rf, lift_lr, lift_rr};

    // 记录相邻两次调用的实际时间间隔，单位为秒。
    static uint32_t last_tick;
    const float dt = DWT_GetDeltaT(&last_tick);

    // 四路均处于驱动使能状态且反馈在线时，才允许回零或正常升降。
    bool all_ready = enabled;
    for (unsigned int i = 0; i < 4 && all_ready; ++i)
    {
        DMMotorInstance *motor = motors[i];
        all_ready = motor->measure.state == 1u && DaemonIsOnline(motor->daemon);
    }

    if (!all_ready)
    {
        lift_home_started = false;
    }
    else if (!lift_reference_ready)
    {
        if (LiftHomeTask(motors, dt))
            return;

        all_ready = false;
    }

    if (!all_ready)
    {
        for (unsigned int i = 0; i < 4; ++i)
            DMMotorStop(motors[i]);

        return;
    }

    // 共用目标取后侧下限到 0 mm 的范围，让轨迹能走完后侧行程。前侧下限在分组参考处应用。
    // 摇杆回中时采用保持目标或 Ozone 指令，推杆时选取对应的行程端点。
    float target_mm = fmaxf(kLiftRearMinTargetMm, fminf(0.0f, lift_target_mm));

    if (lift_stick > 0.0f)
    {
        target_mm = kLiftRearMinTargetMm; // 上推，齿条向下伸出，车身抬高
    }
    else if (lift_stick < 0.0f)
    {
        target_mm = 0.0f; // 下推，齿条向上收回
    }

    // 本周期最多推进速度乘以周期时长的距离。余量不足一步时直接贴合目标，轨迹前馈速度取零。
    const float remaining_mm = target_mm - lift_ref_mm;
    float ref_speed_mm_s = 0.0f;

    if (fabsf(remaining_mm) <= kLiftSpeedMmS * dt)
    {
        lift_ref_mm = target_mm;
    }
    else
    {
        ref_speed_mm_s = copysignf(kLiftSpeedMmS, remaining_mm);
        lift_ref_mm += ref_speed_mm_s * dt;
    }

    // 推杆期间记录本周期的轨迹位置，松杆后将该位置用作保持目标。
    if (lift_stick != 0.0f)
    {
        lift_target_mm = lift_ref_mm;
    }

    // 多圈反馈角减去各自的上挡块零位后乘以分度圆半径，得到四根齿条的实际位移。
    float sum_mm = 0.0f;
    for (unsigned int i = 0; i < 4; ++i)
    {
        lift_position_mm[i] = (motors[i]->measure.total_angle - lift_start_angle_rad[i]) * kLiftPitchRadiusMm[i];
        sum_mm += lift_position_mm[i];
    }
    const float average_mm = sum_mm / 4.0f;

    // 伸出方向为负，取较大的值即可将各组参考限制在自己的下限以上。
    // 例如共用参考为 -270 mm 时，前侧参考保持 -260 mm，后侧参考为 -270 mm。
    const float front_ref_mm = fmaxf(kLiftFrontMinTargetMm, lift_ref_mm);
    const float rear_ref_mm = fmaxf(kLiftRearMinTargetMm, lift_ref_mm);
    // 前后各有两轴，参考均值是两组参考的算术平均值。实测均值减参考均值得到四轴平均跟踪误差。
    const float average_error_mm = average_mm - (front_ref_mm + rear_ref_mm) * 0.5f;

    for (unsigned int i = 0; i < 4; ++i)
    {
        const float radius_mm = kLiftPitchRadiusMm[i];
        const float ref_mm = i < 2 ? front_ref_mm : rear_ref_mm;
        const float min_mm = i < 2 ? kLiftFrontMinTargetMm : kLiftRearMinTargetMm;

        // 本轴误差大于平均误差时，纠偏为负，推动齿条向伸出方向。反之则向收回方向纠偏。
        // 纠偏幅值单独限幅，与共用轨迹速度相加后再换算成角速度。
        const float error_mm = lift_position_mm[i] - ref_mm;
        const float sync_mm_s = kLiftSyncGain * (average_error_mm - error_mm);
        const float correction_mm_s =
            fmaxf(-kLiftMaxSyncMmS, fminf(kLiftMaxSyncMmS, sync_mm_s));

        // 本组位置参考压在软限位时，关掉该组速度前馈。位置环继续追踪限位位置，按负载输出保持力矩。
        lift_speed_ff_rad_s[i] = ref_mm <= min_mm
            ? 0.0f
            : (ref_speed_mm_s + correction_mm_s) / radius_mm;

        // 将分组位移参考换成相对转角，再加各轴的上挡块角度，得到位置环的多圈角度指令。
        const float angle_ref_rad = lift_start_angle_rad[i] + ref_mm / radius_mm;
        DMMotorSetPIDRef(motors[i], angle_ref_rad);
        DMMotorEnable(motors[i]);
    }
}

/**
 * @brief 记录两路引导的上电零位，并按右摇杆更新共用角度目标。
 * @param[in] enabled 遥控在线且右拨杆处于中位时为 true。
 * @param[in] guide_stick 应用死区并归一化后的右摇杆横向输入，左推为正，右推为负，回中为零。
 * @details 两路首次都有有效反馈时，分别记录当时的转子角度为各自的零位。
 *          每周期按杆量累加或减小共用角度目标，回中后继续跟踪最后的目标。
 *          失能或任一路掉线时停止两路电流输出。恢复使能后沿用已记录的零位和角度目标。
 */
static void GuideTask(bool enabled, float guide_stick)
{
    static uint32_t last_tick;
    static bool zero_recorded;
    static float left_zero_deg;
    static float right_zero_deg;
    // 失能期间也更新时间戳，避免把停机时间算进重新使能时的角度增量。
    const float dt = DWT_GetDeltaT(&last_tick);

    const bool motors_online = DaemonIsOnline(guide_left->daemon) &&
                               DaemonIsOnline(guide_right->daemon);

    // 守护进程上电即有初始计数，因此取零前还需确认两路都收过反馈帧。
    if (!zero_recorded && motors_online &&
        guide_left->motor_can_instance->rx_len == 8u &&
        guide_right->motor_can_instance->rx_len == 8u)
    {
        left_zero_deg = guide_left->measure.total_angle;
        right_zero_deg = guide_right->measure.total_angle;
        zero_recorded = true;
    }

    if (!enabled || !zero_recorded || !motors_online)
    {
        DJIMotorStop(guide_left);
        DJIMotorStop(guide_right);
        return;
    }

    // 归一化杆量乘满杆角速度和本次周期时长，得到本周期应增加的相对转子角度。
    guide_target_deg += guide_stick * kGuideTargetRateDegS * dt;

    // 位置环使用多圈转子角度，各轴以自己的零位加上同一个相对目标。
    DJIMotorSetPIDRef(guide_left, left_zero_deg + guide_target_deg);
    DJIMotorSetPIDRef(guide_right, right_zero_deg + guide_target_deg);
    DJIMotorEnable(guide_left);
    DJIMotorEnable(guide_right);
}

/**
 * @brief 运行 CAN3 四台侧边电机的位置环，供 Ozone 单轴调试。
 * @param[in] enabled 遥控在线且右拨杆处于中位时为 true。
 * @details 各轴独立处理离线和失能。重新使能且已收到反馈时，记录当前转子角度并清零 Ozone 偏移。
 *          使能期间将 side_offset_deg 中对应的相对角度叠加到起点，得到多圈位置目标，单位 °。
 */
static void SideTask(bool enabled)
{
    DJIMotorInstance *const motors[] = {
        side_left_2006, side_right_2006, side_left_3508, side_right_3508,
    };
    static float start_angle_deg[4];

    for (unsigned int i = 0; i < sizeof(motors) / sizeof(motors[0]); ++i)
    {
        DJIMotorInstance *motor = motors[i];

        if (!enabled || !DaemonIsOnline(motor->daemon))
        {
            DJIMotorStop(motor);
            continue;
        }

        if (motor->stop_flag == MOTOR_STOP)
        {
            // 收过反馈后才用当前角度作为使能起点，并清除上一次使能留下的偏移指令。
            if (motor->motor_can_instance->rx_len != 8u)
                continue;

            start_angle_deg[i] = motor->measure.total_angle;
            side_offset_deg[i] = 0.0f;
        }

        DJIMotorSetPIDRef(motor, start_angle_deg[i] + side_offset_deg[i]);
        DJIMotorEnable(motor);
    }
}

/**
 * @brief 周期处理遥控使能，并调度麦轮、四路抬升、引导轮和侧边机构控制。
 * @details 遥控在线且右拨杆处于中位时允许输出。左摇杆和拨轮控制麦轮，
 *          右摇杆竖直控制抬升，横向控制引导轮，侧边机构使用 Ozone 的角度偏移。
 *          撤销使能时停止电机输出并清除旋转滤波状态，引导轮仍可在反馈齐全时建立上电零位。
 *          恢复使能时各任务先更新控制目标，再允许对应电机输出。
 */
void RobotTask(void)
{
    const RC_ctrl_t *remote = &remote_data[TEMP];

    if (!RemoteControlIsOnline() || !switch_is_mid(remote->rc.switch_right))
    {
        LiftTask(false, 0.0f);
        GuideTask(false, 0.0f);
        SideTask(false);

        if (motors_enabled)
        {
            SetDjiMotorsEnabled(false);
            motors_enabled = false;
        }

        rotate_command = 0.0f;
        return;
    }

    WheelTask(remote);
    LiftTask(true, RemoteAxis(remote->rc.rocker_r1));
    GuideTask(true, -RemoteAxis(remote->rc.rocker_r_));
    SideTask(true);

    if (!motors_enabled)
    {
        SetDjiMotorsEnabled(true);
        motors_enabled = true;
    }
}
