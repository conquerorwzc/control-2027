#include "chassis.h"

#include "bsp_dwt.h"
#include <math.h>

void ChassisInit(ChassisInstance *chassis, Chassis_Init_Config_s *config)
{
    // 驱动 Init 会使能电机，故每次注册后立即 Stop，等首帧有效手动命令再开放输出。
    chassis->param = config->param;
    for (unsigned i = 0; i < CORNER_COUNT; ++i)
    {
        chassis->wheel[i] = DJIMotorInit(&config->wheel[i]);
        DJIMotorStop(chassis->wheel[i]);
    }
    for (unsigned i = 0; i < GUIDE_COUNT; ++i)
    {
        chassis->guide.motor[i] = DJIMotorInit(&config->guide[i]);
        DJIMotorStop(chassis->guide.motor[i]);
    }

    // 台架先注册牵引、再注册勾取。按 axis 保存驱动返回的指针，保证 SideIndex 与配置和反馈一一对应。
    const SideIndex order[SIDE_COUNT] = {LEFT_3508, RIGHT_3508, LEFT_2006, RIGHT_2006};
    for (unsigned i = 0; i < SIDE_COUNT; ++i)
    {
        SideIndex axis = order[i];
        chassis->side.motor[axis] = DJIMotorInit(&config->side[axis]);
        DJIMotorStop(chassis->side.motor[axis]);
    }
    for (unsigned i = 0; i < CORNER_COUNT; ++i)
    {
        chassis->lift.motor[i] = DMMotorInit(&config->lift[i]);
        // 四台抬升共用车型配置的发送间隔，在创建各自的 DM 发送任务前覆盖驱动默认值。
        chassis->lift.motor[i]->tx_period_ms = config->lift_tx_period_ms;
        DMMotorStop(chassis->lift.motor[i]);
    }
    chassis->cmd_sub = SubRegister(CHASSIS_CMD_TOPIC, sizeof(Chassis_Ctrl_Cmd_s));
}

/**
 * @brief 把手动平移和拨轮转向合成为四个麦轮的速度环参考（转子 °/s）。
 * @param[in,out] chassis 保存跨周期的转向滤波值，并持有四轮电机实例。
 * @param[in] cmd 已按车体方向映射的归一化输入。
 */
static void DriveWheels(ChassisInstance *chassis, const Chassis_Ctrl_Cmd_s *cmd)
{
    const float forward = cmd->forward, left = cmd->left;
    // 带符号的平方降低拨轮中心附近灵敏度，再用上一周期的转向量平滑目标。
    const float turn_target = -chassis->param->turn_scale * cmd->dial * fabsf(cmd->dial);
    chassis->rotate_command += chassis->param->turn_filter * (turn_target - chassis->rotate_command);
    const float rotate = chassis->rotate_command;
    // 三个分量可能叠加在同一只轮上。共用缩放系数限制峰值并保持轮速比例。
    const float demand = fabsf(forward) + fabsf(left) + fabsf(rotate);
    const float scale = chassis->param->wheel_speed_deg_s / fmaxf(1.0f, demand);
    DJIMotorSetPIDRef(chassis->wheel[CORNER_LF], (forward - left - rotate) * scale);
    DJIMotorSetPIDRef(chassis->wheel[CORNER_RF], (forward + left + rotate) * scale);
    DJIMotorSetPIDRef(chassis->wheel[CORNER_LR], (forward + left - rotate) * scale);
    DJIMotorSetPIDRef(chassis->wheel[CORNER_RR], (forward - left + rotate) * scale);
}

/**
 * @brief 让四根齿条共同向上搜索，持续触顶后记录各自的零位角。
 * @param[in,out] lift 保存本次搜索起点、共用搜索位移和连续触顶时间。
 * @param[in] param 齿轮半径、搜索行程、触顶判据和回零力矩上限。
 * @param[in] dt 距上一次抬升更新的时间（s）。
 * @return 搜索进行中或本周期刚记零均返回 true。力矩配置无效或搜索到达行程上限时返回 false。
 * @note 调用方已确认四台 DM 均有有效状态。是否已取得零位看 reference_ready。
 */
static bool LiftHomeTask(LiftState *lift, const LiftParam *param, float dt)
{
    if (!lift->home_started)
    {
        // 用各轴当前角度作为搜索起点，并绑定各轴的角速度前馈，回零和正常升降均使用该绑定。
        for (unsigned int i = 0; i < CORNER_COUNT; ++i)
        {
            DMMotorInstance *motor = lift->motor[i];
            const float threshold = param->contact_nm[i];
            const float limit = param->home_limit_nm[i];

            if (threshold <= 0.0f || threshold >= limit || limit > motor->motor_controller.speed_PID.MaxOut)
                return false;

            lift->zero_rad[i] = motor->measure.total_angle;
            lift->speed_ff_rad_s[i] = 0.0f;
            motor->motor_controller.speed_feedforward_ptr = &lift->speed_ff_rad_s[i];
            motor->motor_settings.feedforward_flag |= SPEED_FEEDFORWARD;
        }

        lift->ref_mm = 0.0f;
        lift->contact_s = 0.0f;
        lift->home_started = true;
        return true;
    }

    // 用各轴齿轮半径将反馈角速度换算成齿条线速度，再按速度幅值和向上反馈力矩同时判断触顶。
    bool all_at_stop = true;
    for (unsigned int i = 0; i < CORNER_COUNT; ++i)
    {
        const float speed_mm_s = lift->motor[i]->measure.velocity * param->radius_mm[i];
        const bool at_stop =
            fabsf(speed_mm_s) <= param->contact_speed_mm_s && lift->motor[i]->measure.torque >= param->contact_nm[i];

        all_at_stop &= at_stop;
    }

    // 四轴须同时持续满足条件，任一轴未满足就重新计时。
    lift->contact_s = all_at_stop ? lift->contact_s + dt : 0.0f;

    // 搜索上限按共用参考位移判断，避免找不到上挡块时继续推进指令。
    if (lift->ref_mm >= param->search_limit_mm)
        return false;

    if (lift->contact_s >= param->contact_time_s)
    {
        // 以各轴此刻的实测角度建立 0 mm，并撤掉本周期的触顶力矩。
        for (unsigned int i = 0; i < CORNER_COUNT; ++i)
        {
            lift->zero_rad[i] = lift->motor[i]->measure.total_angle;
            lift->speed_ff_rad_s[i] = 0.0f;
            DMMotorSetRef(lift->motor[i], 0.0f);
        }

        lift->ref_mm = 0.0f;
        lift->target_mm = 0.0f;
        lift->reference_ready = true;
        return true;
    }

    // 在毫米坐标推进，再按各自的齿轮半径换算成角度目标和角速度前馈。
    lift->ref_mm = fminf(param->search_limit_mm, lift->ref_mm + param->speed_mm_s * dt);

    for (unsigned int i = 0; i < CORNER_COUNT; ++i)
    {
        DMMotorInstance *motor = lift->motor[i];
        const float radius_mm = param->radius_mm[i];
        PIDInstance *speed_pid = &motor->motor_controller.speed_PID;
        const float normal_max_out = speed_pid->MaxOut;

        lift->speed_ff_rad_s[i] = param->speed_mm_s / radius_mm;
        // DMMotorSetPIDRef 会立即计算力矩，因此仅在本次计算期间使用回零上限。
        speed_pid->MaxOut = param->home_limit_nm[i];
        DMMotorSetPIDRef(motor, lift->zero_rad[i] + lift->ref_mm / radius_mm);
        speed_pid->MaxOut = normal_max_out;
        DMMotorEnable(motor);
    }

    return true;
}

/**
 * @brief 更新抬升回零或正常位置闭环，根据前后行程分别生成四轴参考。
 * @param[in,out] chassis 持有抬升状态、机械参数及电机实例。
 * @param[in] enabled 当前档位是否允许抬升输出。
 * @param[in] hold_position 离开抬升档时冻结共用轨迹，使用已建立的零位保持位置。
 * @param[in] lift_stick 归一化杆量。正值伸出，负值收回，零值沿用已保存的目标。
 */
static void LiftTask(ChassisInstance *chassis, bool enabled, bool hold_position, float lift_stick)
{
    LiftState *lift = &chassis->lift;
    const LiftParam *param = &chassis->param->lift;

    // 记录相邻两次调用的实际时间间隔，单位为秒。
    const float dt = DWT_GetDeltaT(&lift->last_tick);

    // 四路均处于驱动使能状态且反馈在线时，才允许回零或正常升降。
    bool all_ready = enabled;
    for (unsigned int i = 0; i < CORNER_COUNT && all_ready; ++i)
    {
        DMMotorInstance *motor = lift->motor[i];
        all_ready = motor->measure.state == 1u && DaemonIsOnline(motor->daemon);
    }

    // 上档只能保持已建立的零位参考。尚未回零时，切回中档再启动搜索。
    if (!all_ready || (hold_position && !lift->reference_ready))
    {
        lift->home_started = false;
        all_ready = false;
    }
    else if (!lift->reference_ready)
    {
        if (LiftHomeTask(lift, param, dt))
            return;

        all_ready = false;
    }

    if (!all_ready)
    {
        for (unsigned int i = 0; i < CORNER_COUNT; ++i)
            DMMotorStop(lift->motor[i]);

        return;
    }

    // 共用目标取后侧下限到 0 mm 的范围，让轨迹能走完后侧行程。前侧下限在分组参考处应用。
    // 摇杆回中时采用保持目标或 Ozone 指令，推杆时选取对应的行程端点。
    float target_mm = fmaxf(param->rear_min_mm, fminf(0.0f, lift->target_mm));

    if (hold_position)
    {
        target_mm = lift->ref_mm; // 冻结切档时的位置参考
    }
    else if (lift_stick > 0.0f)
    {
        target_mm = param->rear_min_mm; // 上推，齿条向下伸出并抬高车身
    }
    else if (lift_stick < 0.0f)
    {
        target_mm = 0.0f; // 下推，齿条向上收回
    }

    // 本周期最多推进速度乘以周期时长的距离。余量不足一步时直接贴合目标，轨迹前馈速度取零。
    const float remaining_mm = target_mm - lift->ref_mm;
    float ref_speed_mm_s = 0.0f;

    if (fabsf(remaining_mm) <= param->speed_mm_s * dt)
    {
        lift->ref_mm = target_mm;
    }
    else
    {
        ref_speed_mm_s = copysignf(param->speed_mm_s, remaining_mm);
        lift->ref_mm += ref_speed_mm_s * dt;
    }

    // 推杆期间记录本周期的轨迹位置，松杆后将该位置用作保持目标。
    if (lift_stick != 0.0f)
    {
        lift->target_mm = lift->ref_mm;
    }

    // 多圈反馈角减去各自的上挡块零位后乘以分度圆半径，得到四根齿条的实际位移。
    float sum_mm = 0.0f;
    for (unsigned int i = 0; i < CORNER_COUNT; ++i)
    {
        lift->position_mm[i] = (lift->motor[i]->measure.total_angle - lift->zero_rad[i]) * param->radius_mm[i];
        sum_mm += lift->position_mm[i];
    }
    const float average_mm = sum_mm / CORNER_COUNT;

    // 伸出方向为负，取较大的值即可将各组参考限制在自己的下限以上。
    // 例如共用参考为 -270 mm 时，前侧参考保持 -260 mm，后侧参考为 -270 mm。
    const float front_ref_mm = fmaxf(param->front_min_mm, lift->ref_mm);
    const float rear_ref_mm = fmaxf(param->rear_min_mm, lift->ref_mm);
    // 前后各有两轴，参考均值是两组参考的算术平均值。实测均值减参考均值得到四轴平均跟踪误差。
    const float average_error_mm = average_mm - (front_ref_mm + rear_ref_mm) * 0.5f;

    for (unsigned int i = 0; i < CORNER_COUNT; ++i)
    {
        const float radius_mm = param->radius_mm[i];
        const bool front = i == CORNER_LF || i == CORNER_RF;
        const float ref_mm = front ? front_ref_mm : rear_ref_mm;
        const float min_mm = front ? param->front_min_mm : param->rear_min_mm;

        // 本轴误差大于平均误差时，纠偏为负，推动齿条向伸出方向。反之则向收回方向纠偏。
        // 纠偏幅值单独限幅，与共用轨迹速度相加后再换算成角速度。
        const float error_mm = lift->position_mm[i] - ref_mm;
        const float sync_mm_s = param->sync_gain * (average_error_mm - error_mm);
        const float correction_mm_s = fmaxf(-param->max_sync_mm_s, fminf(param->max_sync_mm_s, sync_mm_s));

        // 本组位置参考压在软限位时，关掉该组速度前馈。位置环继续追踪限位位置，按负载输出保持力矩。
        lift->speed_ff_rad_s[i] = ref_mm <= min_mm ? 0.0f : (ref_speed_mm_s + correction_mm_s) / radius_mm;

        // 将分组位移参考换成相对转角，再加各轴的上挡块角度，得到位置环的多圈角度指令。
        const float angle_ref_rad = lift->zero_rad[i] + ref_mm / radius_mm;
        DMMotorSetPIDRef(lift->motor[i], angle_ref_rad);
        DMMotorEnable(lift->motor[i]);
    }
}

/**
 * @brief 以两台引导各自的上电零位为基准，下发相同的转子角偏移。
 * @param[in,out] chassis 持有两台引导的零位、共用目标和速率参数。
 * @param[in] enabled 当前档位是否允许引导输出。
 * @param[in] guide_stick 归一化横向杆量。传零时保留共用目标。
 */
static void GuideTask(ChassisInstance *chassis, bool enabled, float guide_stick)
{
    GuideState *guide = &chassis->guide;
    DJIMotorInstance *left = guide->motor[GUIDE_LEFT];
    DJIMotorInstance *right = guide->motor[GUIDE_RIGHT];
    // 失能期间也更新时间戳，避免把停机时间算进重新使能时的角度增量。
    const float dt = DWT_GetDeltaT(&guide->last_tick);

    const bool motors_online = DaemonIsOnline(left->daemon) && DaemonIsOnline(right->daemon);

    // 守护进程上电即有初始计数，因此取零前还需确认两路都收过反馈帧。
    if (!guide->zero_recorded && motors_online && left->motor_can_instance->rx_len == 8u &&
        right->motor_can_instance->rx_len == 8u)
    {
        guide->zero_deg[GUIDE_LEFT] = left->measure.total_angle;
        guide->zero_deg[GUIDE_RIGHT] = right->measure.total_angle;
        guide->zero_recorded = true;
    }

    if (!enabled || !guide->zero_recorded || !motors_online)
    {
        DJIMotorStop(left);
        DJIMotorStop(right);
        return;
    }

    // 归一化杆量乘满杆角速度和本次周期时长，得到本周期应增加的相对转子角度。
    guide->target_deg += guide_stick * chassis->param->guide_rate_deg_s * dt;

    // 位置环使用多圈转子角度，各轴以自己的零位加上同一个相对目标。
    DJIMotorSetPIDRef(left, guide->zero_deg[GUIDE_LEFT] + guide->target_deg);
    DJIMotorSetPIDRef(right, guide->zero_deg[GUIDE_RIGHT] + guide->target_deg);
    DJIMotorEnable(left);
    DJIMotorEnable(right);
}

/**
 * @brief 逐轴处理勾取堵转失能、牵引回零和正常位置闭环。
 * @param[in,out] chassis 持有四轴各自的零位、目标及回零计时。
 * @param[in] cmd 切出底盘时只保持已记零的轴，全停时失能。
 * @note M2006 首次使能时原地记零，堵转后单轴锁定。M3508 向后找挡块，触挡后以此为零位。
 */
static void SideTask(ChassisInstance *chassis, const Chassis_Ctrl_Cmd_s *cmd)
{
    SideState *side = &chassis->side;
    const SideParam *param = &chassis->param->side;
    const ChassisMode mode = cmd->mode;

    // 失能时也更新时间戳，增量只使用相邻两次任务调用的时间间隔。
    const float dt = DWT_GetDeltaT(&side->last_tick);

    const bool starting = cmd->start_traction && side->stage == SIDE_IDLE && side->zero_recorded[LEFT_3508] &&
                          side->zero_recorded[RIGHT_3508];
    // 回中不打断牵引。全停或切出底盘时取消未完成的动作，已完成的流程不再触发。
    if (mode == CHASSIS_OFF || mode == CHASSIS_HOLD)
    {
        if (side->stage != SIDE_DONE)
            side->stage = SIDE_IDLE;
        side->arrive_s = 0.0f;
    }
    else if (starting)
    {
        side->stage = SIDE_EXTEND;
    }
    else if (side->stage == SIDE_HOOK && side->hook_stalled[LEFT_2006] && side->hook_stalled[RIGHT_2006])
    {
        side->stage = SIDE_RETRACT;
    }

    const bool extending = side->stage == SIDE_EXTEND;
    const bool moving = extending || side->stage == SIDE_RETRACT;
    const float target_deg = extending ? param->max_3508_deg : param->retract_3508_deg;
    bool arrived = true;

    for (unsigned int i = 0; i < SIDE_COUNT; ++i)
    {
        DJIMotorInstance *motor = side->motor[i];
        const bool is_3508 = motor->motor_type == M3508;

        // 锁定时已调用 DJIMotorStop。跳过本轴的重新使能流程，其余轴继续独立运行。
        if (side->hook_stalled[i])
        {
            continue;
        }

        // 在线且收过完整反馈帧后，才可用该轴反馈记零或闭环控制。
        if (mode == CHASSIS_OFF || (mode == CHASSIS_HOLD && !side->zero_recorded[i]) ||
            !DaemonIsOnline(motor->daemon) || motor->motor_can_instance->rx_len != 8u)
        {
            if (is_3508)
                arrived = false; // 本轴没有有效反馈，不能确认双侧到位。

            // 未确认的堵转或触挡计时不能跨越失能和反馈中断。
            side->contact_s[i] = 0.0f;
            if (is_3508 && !side->zero_recorded[i])
            {
                side->home_elapsed_s[i] = 0.0f;
            }

            DJIMotorStop(motor);
            continue;
        }

        if (!is_3508)
        {
            // 勾取在两个方向都可能顶住机构。用反馈幅值判定，回杆后保持位置时也继续计时。
            // dt 是本次 SideTask 的间隔，连续时间按控制周期累计，任一条件不满足即清零。
            const bool stalled = fabsf(motor->measure.speed_aps) < param->hook_stall_speed_deg_s &&
                                 fabsf((float)motor->measure.real_current) >= param->hook_stall_current;
            side->contact_s[i] = stalled ? side->contact_s[i] + dt : 0.0f;

            // 支持故障码的 C610 上报 6 时可能已自行切断电流，直接锁定该轴，无需等电流判据成立。
            if (side->contact_s[i] >= param->hook_stall_time_s ||
                (param->hook_has_error_code[i] && motor->measure.c610_error_code == 6u))
            {
                // 驱动组帧时将本轴电流置零。PID 保留停机前的值，调试时同时观察 stop_flag。
                DJIMotorStop(motor);
                side->hook_stalled[i] = true;
                continue;
            }
        }

        PIDInstance *angle_pid = &motor->motor_controller.angle_PID;
        PIDInstance *speed_pid = &motor->motor_controller.speed_PID;

        if (motor->stop_flag == MOTOR_STOP)
        {
            // 重新使能时清除两级 PID 的历史状态。已记零的轴保留零位和停机前的相对目标。
            PIDClear(angle_pid);
            PIDClear(speed_pid);

            if (!side->zero_recorded[i])
            {
                // 2006 直接将当前位置记零。3508 先用当前位置作为搜索起点。
                side->zero_deg[i] = motor->measure.total_angle;
                side->offset_deg[i] = 0.0f;
                side->zero_recorded[i] = !is_3508;
            }
        }

        // 进入这里的只有尚未找到后挡块的 3508。
        if (!side->zero_recorded[i])
        {
            // 超时后保留累计时间，避免下一周期自动重试。失能或反馈中断后才允许重新搜索。
            if (side->home_elapsed_s[i] >= param->home_timeout_s)
            {
                DJIMotorStop(motor);
                continue;
            }

            side->home_elapsed_s[i] += dt;

            // 两条件连续满足才确认挡块；任一条件中断就重新计时。
            const bool at_stop = fabsf(motor->measure.speed_aps) < param->contact_speed_deg_s &&
                                 fabsf((float)motor->measure.real_current) > param->contact_current;
            side->contact_s[i] = at_stop ? side->contact_s[i] + dt : 0.0f;

            if (side->contact_s[i] < param->contact_time_s)
            {
                // 逐周期向负角度推进位置目标，驱动 3508 向后找挡块。
                side->offset_deg[i] -= param->home_rate_deg_s * dt;

                // 位置参考接口会立即计算两级 PID，只在本次回零计算中降低速度环输出上限。
                const float normal_max_out = speed_pid->MaxOut;
                speed_pid->MaxOut = fminf(normal_max_out, param->home_output_limit);
                DJIMotorSetPIDRef(motor, side->zero_deg[i] + side->offset_deg[i]);
                speed_pid->MaxOut = normal_max_out;
                DJIMotorEnable(motor);
                continue;
            }

            side->zero_deg[i] = motor->measure.total_angle;
            side->offset_deg[i] = 0.0f;
            side->zero_recorded[i] = true;

            // 清掉找挡块期间的积分，当周期将目标切换到实测零位。
            PIDClear(angle_pid);
            PIDClear(speed_pid);
            DJIMotorSetPIDRef(motor, side->zero_deg[i]);
            continue;
        }

        float offset_deg = side->offset_deg[i];
        // 原手动控制：按摇杆量逐周期累加相对目标角。
        // const float stick = is_3508 ? cmd->side_3508 : cmd->side_2006;
        // const float rate_deg_s = is_3508 ? param->rate_3508_deg_s : param->rate_2006_deg_s;
        // offset_deg += stick * rate_deg_s * dt;
        if (is_3508)
        {
            if (moving)
            {
                // 触发时从各自的实测位置起步，之后按速率推进目标，最后一步贴合端点。
                const float position_deg = motor->measure.total_angle - side->zero_deg[i];
                if (starting)
                    offset_deg = position_deg;
                const float step_deg = param->rate_3508_deg_s * dt;
                offset_deg = extending ? fminf(target_deg, offset_deg + step_deg)
                                       : fmaxf(target_deg, offset_deg - step_deg);
                arrived &= offset_deg == target_deg && fabsf(position_deg - target_deg) <= param->arrive_error_deg;
            }
            offset_deg = fmaxf(0.0f, fminf(param->max_3508_deg, offset_deg));
        }
        else if (side->stage == SIDE_HOOK)
        {
            offset_deg += param->rate_2006_deg_s * dt;
        }
        side->offset_deg[i] = offset_deg;

        // 位置环以多圈角为参考。目标不变时仍计算两级 PID，保持当前位置指令。
        DJIMotorSetPIDRef(motor, side->zero_deg[i] + offset_deg);
        DJIMotorEnable(motor);
    }

    // 两侧目标均走完，且实际位置同时进入误差带并持续到位，才切换阶段。
    if (moving)
    {
        side->arrive_s = arrived ? side->arrive_s + dt : 0.0f;
        if (side->arrive_s >= param->arrive_time_s)
        {
            side->stage = extending ? SIDE_HOOK : SIDE_DONE;
            side->arrive_s = 0.0f;
        }
    }
}

void ChassisTask(ChassisInstance *chassis)
{
    Chassis_Ctrl_Cmd_s cmd = {.mode = CHASSIS_OFF};
    SubGetMessage(chassis->cmd_sub, &cmd);

    if (cmd.mode == CHASSIS_OFF)
    {
        LiftTask(chassis, false, false, 0.0f);
        GuideTask(chassis, false, 0.0f);
        SideTask(chassis, &cmd);
        for (unsigned i = 0; i < CORNER_COUNT; ++i)
            DJIMotorStop(chassis->wheel[i]);
        chassis->rotate_command = 0.0f;
        return;
    }

    if (cmd.mode == CHASSIS_HOLD)
        chassis->rotate_command = 0.0f; // 切档当周期清除转向滤波余量。
    DriveWheels(chassis, &cmd);
    LiftTask(chassis, true, cmd.mode != CHASSIS_LIFT_GUIDE, cmd.lift);
    GuideTask(chassis, true, cmd.guide);
    SideTask(chassis, &cmd);
    for (unsigned i = 0; i < CORNER_COUNT; ++i)
        DJIMotorEnable(chassis->wheel[i]);
}
