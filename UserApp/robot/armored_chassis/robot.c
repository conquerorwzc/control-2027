/**
 * @file robot.c
 * @brief 重装底盘台架应用，负责电机注册、手动控制和一级台阶半自动控制。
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
static volatile float guide_target_deg; // 两台引导相对各自零位的共用转子角度目标，手动和上台阶共用，单位 °
static DJIMotorInstance *side_left_3508;
static DJIMotorInstance *side_right_3508;
static DJIMotorInstance *side_left_2006;
static DJIMotorInstance *side_right_2006;
// 牵引位置指令，单位为转子角度 °。顺序为左 2006、右 2006、左 3508、右 3508。
// 回零后相对各轴零位，3508 找挡块期间相对搜索起点。可由 Ozone 写入正常位置指令。
static volatile float side_offset_deg[4];

static DMMotorInstance *lift_lf;
static DMMotorInstance *lift_rf;
static DMMotorInstance *lift_lr;
static DMMotorInstance *lift_rr;

// 抬升数组按左前、右前、左后、右后排列。模数为 2，前侧 30 齿，后侧 50 齿。
// 分度圆半径 r = 模数 × 齿数 / 2。齿条位移 s = r × 转角，线速度 v = r × 角速度。
static const float kLiftPitchRadiusMm[4] = {30.0f, 30.0f, 50.0f, 50.0f};
static const float kLiftSpeedMmS = 110.0f; // 回零和正常升降共用的齿条轨迹速度，单位 mm/s
static const float kLiftSyncGain = 2.0f;   // 将各轴跟踪误差与四轴平均误差之差换算为纠偏速度，单位 1/s
static const float kLiftMaxSyncMmS = 1.0f; // 单轴纠偏速度的幅值上限，单位 mm/s

static volatile float lift_target_mm;      // 共用位移目标，由松杆保持、Ozone 或上台阶阶段给定，单位 mm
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
 * @brief 注册四个麦轮、两个引导电机、四个牵引电机和四个抬升电机，并初始化遥控接收。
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
        wheel_lf,
        wheel_rf,
        wheel_lr,
        wheel_rr,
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
 * @details 左摇杆竖直控制前后，水平控制横移，左拨轮控制自转。竖直通道按实车接线取反。
 *          四轮速度目标为各电机的转子角速度，单位为 °/s。纯前进时四个速度目标相同。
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
 * @param[in] hold_position 右拨杆上档时为 true，冻结共用位置参考并继续闭环保持。
 * @param[in] lift_stick 应用死区后的右摇杆竖直输入。正值伸出齿条，负值收回，零值保持位置目标。
 * @return 完成本周期的位置反馈更新和指令下发时返回 true，回零、失能或反馈不可用时返回 false。
 * @details 右拨杆在中档且四路反馈有效时进行机械回零。回零后，各轴以上挡块为 0 mm，向下伸出为负位移。
 *          前后组从同一条位移轨迹取得各自的位置参考，伸出时分别停在前侧和后侧软限位。
 *          从全伸位置收回时，后侧先收至前侧软限位，随后四轴沿共用轨迹收回。
 *          纠偏比较每轴相对本组目标的跟踪误差，使前后目标有意保留的位移差不参与纠偏。
 *          上台阶时由阶段任务写入 lift_target_mm，并传入零杆量，沿用同一轨迹限速和分组软限位。
 *          失能或反馈不可用时停止四路力矩输出，并重置尚未完成的回零搜索。
 */
static bool LiftTask(bool enabled, bool hold_position, float lift_stick)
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

    // 上档只能保持已建立的零位参考。尚未回零时，切回中档再启动搜索。
    if (!all_ready || (hold_position && !lift_reference_ready))
    {
        lift_home_started = false;
        all_ready = false;
    }
    else if (!lift_reference_ready)
    {
        if (LiftHomeTask(motors, dt))
            return false;

        all_ready = false;
    }

    if (!all_ready)
    {
        for (unsigned int i = 0; i < 4; ++i)
            DMMotorStop(motors[i]);

        return false;
    }

    // 共用目标取后侧下限到 0 mm 的范围，让轨迹能走完后侧行程。前侧下限在分组参考处应用。
    // 摇杆回中时采用保持目标或 Ozone 指令，推杆时选取对应的行程端点。
    float target_mm = fmaxf(kLiftRearMinTargetMm, fminf(0.0f, lift_target_mm));

    if (hold_position)
    {
        target_mm = lift_ref_mm; // 冻结切档时的位置参考
    }
    else if (lift_stick > 0.0f)
    {
        target_mm = kLiftRearMinTargetMm; // 上推，齿条向下伸出并抬高车身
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
        const float correction_mm_s = fmaxf(-kLiftMaxSyncMmS, fminf(kLiftMaxSyncMmS, sync_mm_s));

        // 本组位置参考压在软限位时，关掉该组速度前馈。位置环继续追踪限位位置，按负载输出保持力矩。
        lift_speed_ff_rad_s[i] = ref_mm <= min_mm ? 0.0f : (ref_speed_mm_s + correction_mm_s) / radius_mm;

        // 将分组位移参考换成相对转角，再加各轴的上挡块角度，得到位置环的多圈角度指令。
        const float angle_ref_rad = lift_start_angle_rad[i] + ref_mm / radius_mm;
        DMMotorSetPIDRef(motors[i], angle_ref_rad);
        DMMotorEnable(motors[i]);
    }
    return true;
}

/**
 * @brief 记录两路引导的上电零位，更新并下发共用角度目标。
 * @param[in] enabled 遥控在线且右拨杆处于上档或中档时为 true。
 * @param[in] guide_stick 应用死区并归一化后的右摇杆横向输入，左推为正，右推为负，回中为零。
 * @return 两路都已建立零位，并在本周期收到位置指令时返回 true。
 * @details 两路首次都有有效反馈时，分别记录当时的转子角度为各自的零位。
 *          中档手动操作时按横向杆量推进共用角度目标。上档传入零杆量以保持位置。
 *          上台阶时由阶段任务更新 guide_target_deg，传入零杆量后直接下发该目标。
 *          失能或任一路掉线时停止两路电流输出。恢复使能后沿用已记录的零位和角度目标。
 */
static bool GuideTask(bool enabled, float guide_stick)
{
    static uint32_t last_tick;
    static bool zero_recorded;
    static float left_zero_deg;
    static float right_zero_deg;
    // 失能期间也更新时间戳，避免把停机时间算进重新使能时的角度增量。
    const float dt = DWT_GetDeltaT(&last_tick);

    const bool motors_online = DaemonIsOnline(guide_left->daemon) && DaemonIsOnline(guide_right->daemon);

    // 守护进程上电即有初始计数，因此取零前还需确认两路都收过反馈帧。
    if (!zero_recorded && motors_online && guide_left->motor_can_instance->rx_len == 8u &&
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
        return false;
    }

    // 归一化杆量乘满杆角速度和本次周期时长，得到本周期应增加的相对转子角度。
    guide_target_deg += guide_stick * kGuideTargetRateDegS * dt;

    // 位置环使用多圈转子角度，各轴以自己的零位加上同一个相对目标。
    DJIMotorSetPIDRef(guide_left, left_zero_deg + guide_target_deg);
    DJIMotorSetPIDRef(guide_right, right_zero_deg + guide_target_deg);
    DJIMotorEnable(guide_left);
    DJIMotorEnable(guide_right);
    return true;
}

/**
 * @brief 更新四台牵引电机的角度目标，并完成首次使能回零。
 * @param[in] enabled 允许牵引电机输出时为 true。
 * @param[in] stick_2006 横向杆量，左推为正。
 * @param[in] stick_3508 竖向杆量，上推为正。
 * @details 首次使能后，两台 2006 各自将当前反馈角记为零位。两台 3508 分别向后寻找机械挡块，
 *          通过转速和电流反馈确认接触，先到位的一侧先记零。已建立的零位在本次上电期间保留。
 *          回零完成后，右拨杆上档按杆量增减角度指令，中档保持指令并可用 Ozone 调试。
 */
static void SideTask(bool enabled, float stick_2006, float stick_3508)
{
    DJIMotorInstance *const motors[] = {
        side_left_2006,
        side_right_2006,
        side_left_3508,
        side_right_3508,
    };

    const float target_rate_3508_deg_s = 2700.0f; // 3508 满杆时的位置目标变化率，单位 °/s
    const float target_rate_2006_deg_s = 900.0f;  // 2006 满杆时的位置目标变化率，单位 °/s
    const float home_rate_deg_s = 900.0f;         // 3508 向后搜索时的位置目标变化率，单位 °/s
    const float home_output_limit = 1500.0f;      // 回零时 C620 电流指令的原始计数幅值上限
    const float home_timeout_s = 10.0f;           // 单侧一次回零搜索的最长时间，单位 s

    static uint32_t last_tick;
    static float zero_deg[4]; // 3508 搜索时保存起始角，确认挡块后改存实测零位角
    static bool zero_recorded[4];
    // 这两组计时器分别对应左、右 3508。
    static float home_elapsed_s[2];
    static float contact_s[2];

    // 失能时也更新时间戳，增量只使用相邻两次任务调用的时间间隔。
    const float dt = DWT_GetDeltaT(&last_tick);

    for (unsigned int i = 0; i < 4; ++i)
    {
        DJIMotorInstance *motor = motors[i];
        const bool is_3508 = i >= 2;

        // 在线且收过完整反馈帧后，才可用该轴反馈记零或闭环控制。
        if (!enabled || !DaemonIsOnline(motor->daemon) || motor->motor_can_instance->rx_len != 8u)
        {
            // 失能或反馈中断时清除未完成的搜索计时，下次允许输出时从当前位置重新开始。
            if (is_3508 && !zero_recorded[i])
            {
                home_elapsed_s[i - 2] = 0.0f;
                contact_s[i - 2] = 0.0f;
            }

            DJIMotorStop(motor);
            continue;
        }

        PIDInstance *angle_pid = &motor->motor_controller.angle_PID;
        PIDInstance *speed_pid = &motor->motor_controller.speed_PID;

        if (motor->stop_flag == MOTOR_STOP)
        {
            // 重新允许输出前清除两级 PID 的历史状态。
            PIDClear(angle_pid);
            PIDClear(speed_pid);

            if (!zero_recorded[i])
            {
                // 2006 直接将当前位置记零。3508 先用当前位置作为搜索起点。
                zero_deg[i] = motor->measure.total_angle;
                side_offset_deg[i] = 0.0f;
                zero_recorded[i] = !is_3508;
            }
        }

        // 进入这里的只有尚未找到后挡块的 3508。
        if (!zero_recorded[i])
        {
            const unsigned int home_index = i - 2;

            if (home_elapsed_s[home_index] >= home_timeout_s)
            {
                DJIMotorStop(motor);
                continue;
            }

            home_elapsed_s[home_index] += dt;

            // 转速幅值低于 60 °/s 且反馈电流幅值高于 300 原始计数时累计接触时间。
            // 任一条件断开即清零，要求两个条件连续满足 80 ms。
            const bool at_stop =
                fabsf(motor->measure.speed_aps) < 60.0f && fabsf((float)motor->measure.real_current) > 300.0f;
            contact_s[home_index] = at_stop ? contact_s[home_index] + dt : 0.0f;

            if (contact_s[home_index] < 0.08f)
            {
                // 逐周期向负角度推进位置目标，驱动 3508 向后找挡块。
                side_offset_deg[i] -= home_rate_deg_s * dt;

                // 位置参考接口会立即计算两级 PID，只在本次回零计算中降低速度环输出上限。
                const float normal_max_out = speed_pid->MaxOut;
                speed_pid->MaxOut = fminf(normal_max_out, home_output_limit);
                DJIMotorSetPIDRef(motor, zero_deg[i] + side_offset_deg[i]);
                speed_pid->MaxOut = normal_max_out;
                DJIMotorEnable(motor);
                continue;
            }

            zero_deg[i] = motor->measure.total_angle;
            side_offset_deg[i] = 0.0f;
            zero_recorded[i] = true;

            // 清掉找挡块期间的积分，当周期将目标切换到实测零位。
            PIDClear(angle_pid);
            PIDClear(speed_pid);
            DJIMotorSetPIDRef(motor, zero_deg[i]);
            continue;
        }

        const float stick = is_3508 ? stick_3508 : stick_2006;
        if (stick != 0.0f)
        {
            // 杆量乘满杆变化率和周期时长，得到本周期应增减的转子角度。
            const float rate_deg_s = is_3508 ? target_rate_3508_deg_s : target_rate_2006_deg_s;
            side_offset_deg[i] += stick * rate_deg_s * dt;
        }

        // 3508 的零位就是后挡块，下推时目标最多退回 0°。
        if (is_3508 && side_offset_deg[i] < 0.0f)
        {
            side_offset_deg[i] = 0.0f;
        }

        DJIMotorSetPIDRef(motor, zero_deg[i] + side_offset_deg[i]);
        DJIMotorEnable(motor);
    }
}

/**
 * @brief 根据一级台阶实测的速度指令，插值得到四个麦轮共用的前进速度。
 * @param[in] elapsed_s 从引导 2006 启动开始计时，单位 s。
 * @return 麦轮目标转子角速度，单位 °/s，负值对应实测的前进方向。
 * @details 曲线起止时刻为 0.30 s 和 1.60 s，推进持续 1.30 s，区间两端的速度目标均为零。
 *          区间内按相邻采样基准点线性插值，最后 0.10 s 将目标速度降至零。
 */
static float FirstStepWheelSpeed(float elapsed_s)
{
    static const struct
    {
        float time_s;
        float speed_deg_s;
    } points[] = {
        {0.30f, 0.0f},       // 引导先行后开始推进
        {0.62f, -20800.0f},  // 前进速度幅值峰值
        {1.15f, -10000.0f},
        {1.50f, -7800.0f},   // 开始最后一段减速
        {1.60f, 0.0f},       // 麦轮停轮
    };

    if (elapsed_s < points[0].time_s)
        return 0.0f;

    for (unsigned int i = 1; i < sizeof(points) / sizeof(points[0]); ++i)
    {
        if (elapsed_s < points[i].time_s)
        {
            const float fraction = (elapsed_s - points[i - 1].time_s) / (points[i].time_s - points[i - 1].time_s);
            return points[i - 1].speed_deg_s + fraction * (points[i].speed_deg_s - points[i - 1].speed_deg_s);
        }
    }

    return 0.0f;
}

/**
 * @brief 先确认共用轨迹走到端点，再确认四根齿条各自跟到目标。
 * @param[in] target_mm 共用轨迹的阶段目标，伸出用后侧下限，收回用 0 mm。
 * @return 共用参考已到目标且四轴实际位移均在各自目标的 ±5 mm 内时返回 true。
 * @details 位置指令按前后软限位分别截取。伸出时前侧对照 −260 mm，后侧对照 −280 mm。
 *          收回时四轴均对照各自的上挡块零位。
 */
static bool FirstStepLiftAtTarget(float target_mm)
{
    // LiftTask 到达最后一步时直接把参考赋值为目标，因此这里比较端点值。
    if (lift_ref_mm != target_mm)
        return false;

    const float front_mm = fmaxf(kLiftFrontMinTargetMm, target_mm);
    const float rear_mm = fmaxf(kLiftRearMinTargetMm, target_mm);
    const float tolerance_mm = 5.0f;

    return fabsf(lift_position_mm[0] - front_mm) <= tolerance_mm &&
           fabsf(lift_position_mm[1] - front_mm) <= tolerance_mm &&
           fabsf(lift_position_mm[2] - rear_mm) <= tolerance_mm && fabsf(lift_position_mm[3] - rear_mm) <= tolerance_mm;
}

/**
 * @brief 周期执行一级台阶动作，依次抬升、推进和收回。
 * @param[in] allowed 遥控在线且右拨杆处于中档。
 * @param[in] start 左拨杆本周期刚切到上档。
 * @return 本周期接管麦轮、抬升和引导时返回 true。
 * @details 抬升完成回零后可启动。伸出期间停轮，四轴到位后启动引导角度斜坡和麦轮计时。
 *          麦轮曲线结束、引导斜坡走完且左右引导反馈到位后，开始收回抬升。
 *          四轴回到 0 mm 后结束，下一周期恢复手动控制。
 */
static bool FirstStepTask(bool allowed, bool start)
{
    static enum
    {
        STEP_IDLE,
        STEP_EXTEND,
        STEP_ADVANCE,
        STEP_RETRACT,
    } stage;
    static uint32_t last_tick;
    static float advance_s;       // 推进阶段的时间基准，从引导开始增加角度时计时，单位 s
    static float guide_start_deg; // 启动时的共用相对角度，在此基础上累加本次引导角增量

    // 空闲时也更新时间戳，推进计时只累加相邻两次任务调用的实际间隔。
    const float dt = DWT_GetDeltaT(&last_tick);
    const float guide_move_deg = 79500.0f;     // 一级台阶实测的引导目标角增量，单位 °
    const float guide_time_s = 1.65f;         // 引导完成该角增量所用的斜坡时长，单位 s
    const float guide_tolerance_deg = 500.0f; // 单侧引导转子角度的到位误差范围，单位 °

    if (!allowed)
    {
        // 中途退出时，用当前轨迹参考作为交回手动后的保持目标。
        if (stage != STEP_IDLE)
            lift_target_mm = lift_ref_mm;

        stage = STEP_IDLE;
        return false;
    }

    if (stage == STEP_IDLE)
    {
        if (!start || !lift_reference_ready)
            return false;

        stage = STEP_EXTEND;
        guide_start_deg = guide_target_deg;
        rotate_command = 0.0f;
    }

    // 伸出和推进期间保持伸出目标，收回阶段把目标设到上挡块零位。
    lift_target_mm = stage == STEP_RETRACT ? 0.0f : kLiftRearMinTargetMm;
    const bool lift_running = LiftTask(true, false, 0.0f);

    if (stage == STEP_ADVANCE)
    {
        advance_s += dt;
        // 进度最多为 1，到达本次目标角增量后保持，等待实际角度跟上。
        guide_target_deg = guide_start_deg + guide_move_deg * fminf(1.0f, advance_s / guide_time_s);
    }

    const bool guide_running = GuideTask(true, 0.0f);
    float wheel_speed_deg_s = 0.0f;

    if (!lift_running || !guide_running)
    {
        // 任一组无法继续闭环时结束本次动作，本周期的麦轮目标为零。
        lift_target_mm = lift_ref_mm;
        stage = STEP_IDLE;
    }
    else if (stage == STEP_EXTEND && FirstStepLiftAtTarget(kLiftRearMinTargetMm))
    {
        // 以四根齿条到位的时刻作为引导与麦轮推进的共同时间零点。
        advance_s = 0.0f;
        stage = STEP_ADVANCE;
    }
    else if (stage == STEP_ADVANCE)
    {
        wheel_speed_deg_s = FirstStepWheelSpeed(advance_s);

        const float left_error_deg = guide_left->motor_controller.pid_ref - guide_left->measure.total_angle;
        const float right_error_deg = guide_right->motor_controller.pid_ref - guide_right->measure.total_angle;

        // 引导斜坡完成时，麦轮曲线已经归零。左右引导均到位后开始收回。
        if (advance_s >= guide_time_s && fabsf(left_error_deg) <= guide_tolerance_deg &&
            fabsf(right_error_deg) <= guide_tolerance_deg)
        {
            stage = STEP_RETRACT;
        }
    }
    else if (stage == STEP_RETRACT && FirstStepLiftAtTarget(0.0f))
    {
        stage = STEP_IDLE;
    }

    DJIMotorSetPIDRef(wheel_lf, wheel_speed_deg_s);
    DJIMotorSetPIDRef(wheel_rf, wheel_speed_deg_s);
    DJIMotorSetPIDRef(wheel_lr, wheel_speed_deg_s);
    DJIMotorSetPIDRef(wheel_rr, wheel_speed_deg_s);
    return true;
}

/**
 * @brief 按右拨杆分配控制，并处理一级台阶的一次性触发。
 * @details 手动时，右拨杆上档用右摇杆控制牵引，保持抬升和引导位置。中档用右摇杆控制抬升和引导。
 *          右拨杆在中档时，左拨杆由中档或下档切到上档可触发一次上台阶，完成后回到手动。
 *          切出右拨杆中档会退出半自动，下档或遥控离线时停止各电机输出。
 */
void RobotTask(void)
{
    static bool first_step_armed;

    const RC_ctrl_t *remote = &remote_data[TEMP];
    const bool remote_online = RemoteControlIsOnline();
    const bool traction_mode = switch_is_up(remote->rc.switch_right);
    const bool lift_guide_mode = switch_is_mid(remote->rc.switch_right);
    const bool left_up = switch_is_up(remote->rc.switch_left);
    const bool start_first_step = first_step_armed && left_up;

    // 先在有效手动档位观察到左拨杆的中档或下档，再允许一次上拨触发。
    first_step_armed = remote_online && lift_guide_mode &&
                       (switch_is_mid(remote->rc.switch_left) || switch_is_down(remote->rc.switch_left));

    const bool first_step_active = FirstStepTask(remote_online && lift_guide_mode, start_first_step);

    if (!remote_online || (!traction_mode && !lift_guide_mode))
    {
        LiftTask(false, false, 0.0f);
        GuideTask(false, 0.0f);
        SideTask(false, 0.0f, 0.0f);

        if (motors_enabled)
        {
            SetDjiMotorsEnabled(false);
            motors_enabled = false;
        }

        rotate_command = 0.0f;
        return;
    }

    if (first_step_active)
    {
        // 上台阶任务已下发麦轮、抬升和引导指令。牵引仍按中档的零杆量更新。
        SideTask(true, 0.0f, 0.0f);
    }
    else
    {
        // 手动右摇杆按上推为正、左推为正换算，再交给当前档位对应的机构。
        const float vertical = RemoteAxis(remote->rc.rocker_r1);
        const float horizontal = -RemoteAxis(remote->rc.rocker_r_);

        WheelTask(remote);
        if (traction_mode)
        {
            LiftTask(true, true, 0.0f);
            GuideTask(true, 0.0f);
            SideTask(true, horizontal, vertical);
        }
        else
        {
            LiftTask(true, false, vertical);
            GuideTask(true, horizontal);
            SideTask(true, 0.0f, 0.0f);
        }
    }

    if (!motors_enabled)
    {
        SetDjiMotorsEnabled(true);
        motors_enabled = true;
    }
}
