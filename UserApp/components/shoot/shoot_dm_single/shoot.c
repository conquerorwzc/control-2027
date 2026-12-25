#include "shoot.h"

#include "cmsis_os.h"
#include "daemon.h"
#include "general_def.h"
#include "user_lib.h"
#include <math.h>

#ifdef SHOOT_LOADER_CALIB_SLOW
#pragma message("提示：SHOOT_LOADER_CALIB_SLOW 已启用，慢速连发扫相位，退弹关闭、分段前馈 1.5/4.2 N*m")
#endif
#ifdef SHOOT_LOADER_CALIB_SINGLE_FF
#pragma message("提示：SHOOT_LOADER_CALIB_SINGLE_FF 已启用，单发固定前馈 1.2 N*m，退弹保持")
#endif
#ifdef SHOOT_LOADER_CALIB_BURST
#pragma message("提示：SHOOT_LOADER_CALIB_BURST 已启用，连发 FF=0，退弹与前馈关闭")
#endif

static ShootInstance *shoot;

static void UpdateFrictionReady(void);

typedef enum
{
    LOADER_NORMAL = 0, // 正常拨弹，尚无有效的受阻检测窗口。
    LOADER_CHECK,      // 受阻条件连续成立，累计时间和角度范围；仍执行正常拨弹。
    LOADER_BACK        // 已确认卡弹，暂时接管输出并追踪固定退弹目标。
} Loader_State_e;

static Loader_State_e loader_state;

// 非零指令按幅值限制在有效转速范围内，保留原旋转方向；零指令用于关闭。
static float LimitFrictionSpeed(float speed)
{
    if (speed == 0.0f)
        return 0.0f;
    float magnitude = fabsf(speed);
    if (magnitude < shoot->config->friction_speed_min)
        magnitude = shoot->config->friction_speed_min;
    if (magnitude > shoot->config->friction_speed_max)
        magnitude = shoot->config->friction_speed_max;
    return copysignf(magnitude, speed);
}

ShootInstance *ShootInit(Shoot_Init_Config_s *shoot_init_config)
{
    shoot = (ShootInstance *)zmalloc(sizeof(ShootInstance));
    // 固定参数只保存引用，配置对象需在整个发射任务期间保持有效。
    shoot->config = shoot_init_config;
    shoot->friction_ready_target = 0.0f;
    shoot->friction_ready_band = 0;
    for (int i = 0; i < FRICTION_NUM; ++i)
    {
        shoot_init_config->friction_motor_config[i].controller_param_init_config.current_feedforward_ptr =
            &shoot->friction_current_ff;
        shoot->friction_motor[i] = DJIMotorInit(&shoot_init_config->friction_motor_config[i]);
        DJIMotorStop(shoot->friction_motor[i]);
    }
    shoot->loader_motor = DMMotorInit(&shoot_init_config->loader_motor_config);
    DMMotorStop(shoot->loader_motor);
    return shoot;
}

static void FrictionControl(void)
{
    Shoot_Ctrl_Cmd_s *cmd = &shoot->shoot_ctrl_cmd;
    shoot->friction_set = cmd->shoot_mode == SHOOT_ON && cmd->friction_mode == FRICTION_ON
                              ? LimitFrictionSpeed(cmd->friction_speed)
                              : 0.0f;
    // 在计算速度 PI 前选择前馈；仅开摩擦轮时沿用单发值，关闭时清零。
    shoot->friction_current_ff = 0.0f;
    if (shoot->friction_set != 0.0f)
        shoot->friction_current_ff = cmd->load_mode == LOAD_BURSTFIRE
                                         ? shoot->config->friction_burst_current_ff
                                         : shoot->config->friction_single_current_ff;
    for (int i = 0; i < FRICTION_NUM; ++i)
    {
        DJIMotorInstance *motor = shoot->friction_motor[i];
        if (shoot->friction_set == 0.0f || !DaemonIsOnline(motor->daemon) || motor->motor_can_instance->rx_len != 8U)
        {
            // 关闭或反馈掉线时发送零电流，不再用旧反馈计算零速制动。
            DJIMotorStop(motor);
            motor->motor_controller.pid_ref = 0.0f;
            DJIMotorSetRef(motor, 0.0f);
            PIDClear(&motor->motor_controller.speed_PID);
            continue;
        }
        // 先更新输出再使能，避免恢复时发出上一周期残留的电流。
        DJIMotorSetPIDRef(motor, shoot->config->friction_coefficients[i] * shoot->friction_set);
        DJIMotorEnable(motor);
    }
    UpdateFrictionReady();
}

static void ResetFrictionReadyState(void)
{
    shoot->friction_ready = 0;
    shoot->friction_ready_band = 0;
    shoot->friction_ready_since_ms = 0;
}

// 摩擦轮发射互锁：所有轮速都进入目标窗口并保持一段时间后才允许拨弹。
static void UpdateFrictionReady(void)
{
    const Shoot_Init_Config_s *config = shoot->config;
    if (!config->friction_fire_interlock_enable) {
        shoot->friction_ready = 1;
        shoot->friction_ready_band = 0;
        return;
    }

    const float target = shoot->friction_set;
    if (target == 0.0f) {
        shoot->friction_ready_target = 0.0f;
        ResetFrictionReadyState();
        return;
    }

    // 摩擦轮目标改变后重新计稳定时间，不能沿用旧目标的判定。
    if (shoot->friction_ready_target != target) {
        shoot->friction_ready_target = target;
        ResetFrictionReadyState();
    }

    const float enter_ratio = config->friction_ready_tol_ratio > 0.0f
                                  ? config->friction_ready_tol_ratio : 0.05f;
    const float exit_ratio = config->friction_ready_exit_ratio > enter_ratio
                                 ? config->friction_ready_exit_ratio : enter_ratio * 2.0f;
    const float min_tol = config->friction_ready_min_tol_aps > 0.0f
                              ? config->friction_ready_min_tol_aps : 1000.0f;
    const uint32_t hold_ms = config->friction_ready_hold_ms != 0U
                                 ? config->friction_ready_hold_ms : 200U;

    uint8_t enter_ok = 1;
    uint8_t exit_ok = 1;
    for (uint8_t i = 0; i < FRICTION_NUM; ++i) {
        const DJIMotorInstance *motor = shoot->friction_motor[i];
        if (motor == NULL || motor->motor_can_instance == NULL ||
            !DaemonIsOnline(motor->daemon) || motor->motor_can_instance->rx_len != 8U ||
            !isfinite(motor->measure.speed_aps)) {
            enter_ok = 0;
            exit_ok = 0;
            break;
        }
        const float motor_target = config->friction_coefficients[i] * target;
        const float error = fabsf(motor->measure.speed_aps - motor_target);
        const float enter_tol = fmaxf(min_tol, fabsf(motor_target) * enter_ratio);
        const float exit_tol = fmaxf(min_tol, fabsf(motor_target) * exit_ratio);
        if (error > enter_tol)
            enter_ok = 0;
        if (error > exit_tol)
            exit_ok = 0;
    }

    if (shoot->friction_ready) {
        if (!exit_ok)
            ResetFrictionReadyState();
        return;
    }
    if (!enter_ok) {
        ResetFrictionReadyState();
        return;
    }

    const uint32_t now = osKernelSysTick();
    if (!shoot->friction_ready_band) {
        shoot->friction_ready_band = 1;
        shoot->friction_ready_since_ms = now;
        if (hold_ms == 0U)
            shoot->friction_ready = 1;
        return;
    }
    if ((uint32_t)(now - shoot->friction_ready_since_ms) >= hold_ms)
        shoot->friction_ready = 1;
}

uint8_t ShootFrictionReady(const ShootInstance *instance)
{
    if (instance == NULL || instance->config == NULL)
        return 0;
    if (!instance->config->friction_fire_interlock_enable)
        return 1;
    return instance->friction_ready;
}

uint8_t ShootFiringActive(const ShootInstance *instance)
{
    if (instance == NULL || instance->config == NULL)
        return 0;
    return instance->firing_active && ShootFrictionReady(instance);
}

// 统一复位动作状态并设置正常单发/连发参数；退弹只在进入时额外缩小两个输出限幅。
static void LoaderMode(Load_Mode_e mode, uint32_t now)
{
    DMMotorInstance *motor = shoot->loader_motor;
    // 停止、模式切换和退弹恢复共用此入口；下一次合格采样会重新建立检测窗口。
    loader_state = LOADER_NORMAL;
    // 连发直接用速度 PI；单发及自动退弹用原位置双环和对应的速度 PI。
    PIDSwitchConfig(&motor->motor_controller.speed_PID,
                    mode == LOAD_BURSTFIRE
                        ? &shoot->config->loader_burst_pid
                        : &shoot->config->loader_motor_config.controller_param_init_config.speed_PID);
    motor->motor_controller.angle_PID.MaxOut =
        shoot->config->loader_motor_config.controller_param_init_config.angle_PID.MaxOut;
    DMMotorOuterLoop(motor, mode == LOAD_BURSTFIRE ? SPEED_LOOP : ANGLE_LOOP);
    PIDClear(&motor->motor_controller.angle_PID);
    PIDClear(&motor->motor_controller.speed_PID);
#ifdef SHOOT_LOADER_CALIB_BURST
    // 标定：预置积分，避免 Ki 从零建积分耗时数秒、而弹链只能维持 ~2.5 s。
    // 只影响均值收敛速度，稳态纹波形状与预置值无关。
    if (mode == LOAD_BURSTFIRE)
        motor->motor_controller.speed_PID.Iout = SHOOT_LOADER_CALIB_I_PRELOAD;
#endif
    // Ref 同时保存连发斜坡状态，必须在清 PID 后重建。
    motor->motor_controller.speed_PID.Ref = mode == LOAD_BURSTFIRE ? motor->measure.velocity : 0.0f;
    shoot->loader_torque_feedforward = 0.0f;
    // 按阶段作为单发调度、连发斜坡或退弹开始的时间基准。
    shoot->last_load_tick = now;
}

// 返回 1 表示状态机已接管本周期输出；speed 为正常拨弹的目标平均角速度。
static uint8_t LoaderJam(float speed, uint32_t now)
{
#ifdef SHOOT_LOADER_CALIB_JAM_OFF
    // SLOW/BURST 标定：不检测卡弹，拨弹盘始终按原指令推进，避免退弹掩盖真实负载。
    (void)speed;
    (void)now;
    return 0;
#else
    // CHECK 使用独立计时；resume_angle 保存退弹前尚未完成的单发目标。
    static uint32_t start_tick;
    static float angle_min, angle_max, resume_angle;
    DMMotorInstance *motor = shoot->loader_motor;
    Load_Mode_e mode = shoot->shoot_ctrl_cmd.load_mode;
    float angle = motor->measure.total_angle;
    switch (loader_state)
    {
    case LOADER_NORMAL:
    case LOADER_CHECK:
    {
        uint8_t single = mode == LOAD_1_BULLET;
        // 单发只在仍需正向推进时检测；连发等斜坡达到目标速度一半后再检测。
        uint8_t active = single ? motor->motor_controller.pid_ref - angle > shoot->config->loader_angle_tolerance
                                : motor->motor_controller.speed_PID.Ref >= 0.5f * speed;
        // 慢速单发按目标平均速度缩小低速阈值，避免将正常缓慢推进判成卡弹。
        float low_speed = single ? fminf(1.0f, 0.2f * speed) : 1.0f;
        // 必须同时满足：正在推进、实际速度低、反馈正向力矩足够大；任一中断则重新计时。
        if (!active || fabsf(motor->measure.velocity) >= low_speed || motor->measure.torque < 1.5f)//TODO：重新标定力矩
        {
            loader_state = LOADER_NORMAL;
            return 0;
        }
        if (loader_state == LOADER_NORMAL)
        {
            // 从首个合格采样开始计时，不计入此前未满足条件的时间。
            start_tick = now;
            angle_min = angle_max = angle;
            loader_state = LOADER_CHECK;
            return 0;
        }
        angle_min = fminf(angle_min, angle);
        angle_max = fmaxf(angle_max, angle);
        if (angle_max - angle_min > 3.0f * DEGREE_2_RAD)
        {
            // 已移动超过候选范围，说明并非持续停滞；从当前角度重新累计窗口。
            start_tick = now;
            angle_min = angle_max = angle;
            return 0;
        }
        // 无符号时间差兼容毫秒计数回绕；连续满足 80 ms 才确认卡弹。
        if ((uint32_t)(now - start_tick) < 80U)
            return 0;

        // 仅在确认瞬间设置一次实际角度减 18°，后续周期不再累加退角；18° 实机效果优于 22°。
        resume_angle = motor->motor_controller.pid_ref;
        LoaderMode(LOAD_1_BULLET, now);
        motor->motor_controller.pid_ref = angle - 18.0f * DEGREE_2_RAD;
        motor->motor_controller.angle_PID.MaxOut = 4.0f;
        motor->motor_controller.speed_PID.MaxOut = 3.0f;
        loader_state = LOADER_BACK;
    }
        // 确认当周期直接执行退弹输出，不额外等待一个控制周期。
        /* fall through */
    case LOADER_BACK:
        // 到位只看角度误差；即使未到位，满 200 ms 也立即恢复原模式。
        if (fabsf(motor->motor_controller.pid_ref - angle) < 3.0f * DEGREE_2_RAD ||
            (uint32_t)(now - shoot->last_load_tick) >= 200U)
        {
            LoaderMode(mode, now);
            // 单发继续完成原来的那一颗，避免退弹后再额外追加一个齿距。
            if (mode == LOAD_1_BULLET)
                motor->motor_controller.pid_ref = resume_angle;
            return 0; // 同周期恢复原发射模式，不等待、不追加单发目标。
        }
        DMMotorSetPIDRef(motor, motor->motor_controller.pid_ref);
        DMMotorEnable(motor);
        return 1;
    }
    return 0;
#endif
}

static void LoaderStop(void)
{
    DMMotorInstance *motor = shoot->loader_motor;
    uint32_t now = osKernelSysTick();
    DMMotorStop(motor);
    DMMotorSetRef(motor, 0.0f);
    shoot->firing_active = 0;
    // 仅首次进入停止时恢复参数并取消卡弹动作，保持停止时不重复清 PID。
    if (shoot->last_load_mode != LOAD_STOP)
        LoaderMode(shoot->last_load_mode, now);
    // 丢弃旧位置目标及斜坡参考，下次启动从实际反馈重新建立参考。
    motor->motor_controller.pid_ref = motor->measure.total_angle;
    motor->motor_controller.speed_PID.Ref = 0.0f;
    shoot->last_load_mode = LOAD_STOP;
}

// 连发与单发推进段共用：按实际拨盘角度所在的齿相位补偿阻力，返回力矩，单位 N*m。
static float LoaderFeedforward(void)
{
#ifdef SHOOT_LOADER_CALIB_BURST
    // BURST 标定：不叠加阻力前馈，PI 输出即为待辨识的原始负载力矩。
    return 0.0f;
#else
    // 相位以接触角为 0°，30° 齿距取模到 [0°, 30°)。
    float phase = fmodf(shoot->loader_motor->measure.total_angle - shoot->config->loader_contact_angle,
                        shoot->config->loader_step_angle);
    if (phase < 0.0f)
        phase += shoot->config->loader_step_angle;
    phase *= RAD_2_DEGREE;

#ifdef SHOOT_LOADER_CALIB_SLOW
    // SLOW 标定：分段前馈把速度环拉到工作点附近，PI 只补余量；负载仍读 measure.torque。
    // 段位来自进度1第三次（高载段 3.9~4.1 N*m，固定 3.2 会产生 65 Hz 极限环）。
    // 接触角由 7.7139 改为实测 7.9139 后，断点整体左移 0.200 rad（11.46°），物理输出不变。
    if (phase < 2.54f)
        return 1.5f;
    if (phase < 5.54f)
        return 1.5f + 2.7f * (phase - 2.54f) / 3.0f;
    if (phase < 15.54f)
        return 4.2f;
    if (phase < 18.54f)
        return 4.2f - 2.7f * (phase - 15.54f) / 3.0f;
    return 1.5f;
#else
    // 连发：261213 采集三 18 齿分箱折叠（7.9139 锚点）：均值 2.88、幅值 0.42、峰位 25.1°。
    // 旧曲线峰 6.3°（旧锚点 7.7139）换算到新锚点 = 24.84°，两者相差 0.3°，相位只差锚点旋转。
    // 均值由 1.67 提到 2.9（当前弹链比 261201 重约 1.2 N*m），幅值沿用整定后的 0.45。
    if (shoot->shoot_ctrl_cmd.load_mode == LOAD_BURSTFIRE)
        return 2.9f + 0.45f * cosf((phase - 25.0f) * 0.20943951f);

#ifdef SHOOT_LOADER_CALIB_SINGLE_FF
    // 单发标定：固定前馈，PI 只承担剩余负载；总力矩直接读 measure.torque。
    // final_output 已含此值，分析时不要再叠加 1.2 N*m。
    return SHOOT_LOADER_CALIB_SINGLE_FF_NM;
#else
    // 单发：慢扫形状（阶段一第三次）+ 261213 采集二落座峰（7.9139 锚点）。
    // 12 点 LUT，2.5° 间隔，线性插值；峰 3.4 @15°（中位实测 3.38 @14°）。
    // 尾段按 261213 单发限位标定补力：φ20~28° 每发都要 2.2~4.85 N*m 才脱离，
    // 原 LUT 只给 1.2~2.2，爬行/堵转并触发 4 次误退弹。现 20~25° 给 3.4~3.5，27.5° 2.6。
    static const float kSingleFfLut[12] = {
        1.2f, 1.2f, 1.4f, 2.0f, 2.8f, 3.3f, 3.4f, 3.4f, 3.5f, 3.5f, 3.4f, 2.6f};
    float lut_pos = phase / 2.5f;
    uint8_t index = (uint8_t)lut_pos;
    float fraction = lut_pos - (float)index;
    if (index >= 12U)
    {
        index = 0U;
        fraction = 0.0f;
    }
    return kSingleFfLut[index] + (kSingleFfLut[(index + 1U) % 12U] - kSingleFfLut[index]) * fraction;
#endif // SHOOT_LOADER_CALIB_SINGLE_FF
#endif // SHOOT_LOADER_CALIB_SLOW
#endif // SHOOT_LOADER_CALIB_BURST
}

static void LoaderBurst(float speed, uint32_t now)
{
    DMMotorInstance *motor = shoot->loader_motor;
    float change = 60.0f * (float)(uint32_t)(now - shoot->last_load_tick) * 0.001f; // rad/s，60 rad/s² 斜坡。
    shoot->last_load_tick = now;
    // 上次 PI 的 Ref 同时作为斜坡记忆值，每周期最多变化 change。
    float speed_ref = motor->motor_controller.speed_PID.Ref;
    speed_ref += fmaxf(-change, fminf(change, speed - speed_ref));
    shoot->loader_torque_feedforward = LoaderFeedforward();
    float torque = PIDCalculate(&motor->motor_controller.speed_PID, motor->measure.velocity, speed_ref);
    torque += shoot->loader_torque_feedforward; // 仅补偿阻力，不加入加速度前馈。
    // PI 与前馈相加后再限制最终力矩；连发在此计算输出，直接交给电机发送。
    LIMIT_MIN_MAX(torque, -motor->motor_controller.speed_PID.MaxOut, motor->motor_controller.speed_PID.MaxOut);
    DMMotorSetRef(motor, torque);
    DMMotorEnable(motor);
}

static void LoaderControl(void)
{
    const Shoot_Ctrl_Cmd_s *cmd = &shoot->shoot_ctrl_cmd;
    DMMotorInstance *motor = shoot->loader_motor;
    // 单发、连发命令直接指定正周期，单位为 ms；停止命令不使用周期。
    uint32_t period = cmd->load_period_ms;
    uint32_t now = osKernelSysTick();
    shoot->firing_active = 0;
    Load_Mode_e effective_load_mode = cmd->load_mode;
    // 每次发射入口都检查当前轮速；保留原始 load_mode，使摩擦轮继续按原前馈运行。
    if (shoot->config->friction_fire_interlock_enable &&
        (effective_load_mode == LOAD_1_BULLET || effective_load_mode == LOAD_BURSTFIRE) &&
        !shoot->friction_ready) {
        effective_load_mode = LOAD_STOP;
    }
    // 联动、停止与反馈检查统一放在入口，不增加摩擦轮到速判定。
    if (shoot->friction_set == 0.0f || effective_load_mode == LOAD_STOP ||
        !DaemonIsOnline(motor->daemon) || motor->motor_can_instance->rx_len != 8U)
    {
        LoaderStop();
        return;
    }

    // 一齿角度 / 周期得到平均角速度（rad/s），供检测、连发和单发速度前馈共用。
    float speed = shoot->config->loader_step_angle * 1000.0f / (float)period;
    if (effective_load_mode != shoot->last_load_mode)
    {
        // 外部模式改变会取消旧退弹动作，并从实际位置进入新模式。
        LoaderMode(effective_load_mode, now);
        motor->motor_controller.pid_ref = motor->measure.total_angle;
        if (effective_load_mode == LOAD_1_BULLET)
            shoot->last_load_tick = now - period; // 进入单发立即启动第一颗。
    }

    // CHECK 不接管输出；BACK 才跳过正常控制，回退结束当周期可立即恢复。
    if (!LoaderJam(speed, now))
    {
        shoot->firing_active = 1;
        if (effective_load_mode == LOAD_BURSTFIRE)
            LoaderBurst(speed, now);
        else
        {
            float error = motor->motor_controller.pid_ref - motor->measure.total_angle;
            // 单发需同时到位且周期已过才拨下一颗
            if (fabsf(error) <= shoot->config->loader_angle_tolerance &&
                (uint32_t)(now - shoot->last_load_tick) >= period)
            {
                // 在原目标上加一齿，避免容差范围内的实际位置误差逐次造成相位漂移。
                motor->motor_controller.pid_ref += shoot->config->loader_step_angle;
                shoot->last_load_tick = now;
                error = motor->motor_controller.pid_ref - motor->measure.total_angle;
            }
            // 正向未到位时叠加相位力矩前馈；到位或超调后清零，不使用速度前馈。
            // 误差门控用 1 倍公差斜坡：误差 2 倍公差（约 3.44°）即全量。
            // 4 倍斜坡在目标前 8.6° 内衰减过快，261213 细调第二次曾在 φ25°、差 3.2° 处
            // 只剩 0.68 N*m 前馈而挂死 430 ms；N=1 时同样位置给 2.9 N*m，仍能过墙。
            // 回摆 2~3° 时 gate 约 0.2~0.7，补踢 0.7~2.5 N*m，低于二值门控的全量 3.4。
            float ff_gate = (error - shoot->config->loader_angle_tolerance) /
                            shoot->config->loader_angle_tolerance;
            LIMIT_MIN_MAX(ff_gate, 0.0f, 1.0f);
            shoot->loader_torque_feedforward = ff_gate * LoaderFeedforward();
            DMMotorSetPIDRef(motor, motor->motor_controller.pid_ref);
            // 双环结果已写入final_output，力矩前馈叠加后统一限幅发送。
            float torque = motor->motor_controller.final_output + shoot->loader_torque_feedforward;
            LIMIT_MIN_MAX(torque, -motor->motor_controller.speed_PID.MaxOut,
                          motor->motor_controller.speed_PID.MaxOut);
            DMMotorSetRef(motor, torque);
            DMMotorEnable(motor);
        }
    }
    // 只记录外部命令模式，自动退弹状态单独由 loader_state 表示。
    shoot->last_load_mode = effective_load_mode;
}

void ShootTask(void)
{
    // 先计算摩擦轮指令，拨弹入口复用 friction_set 判断发射联动是否允许。
    FrictionControl();
    LoaderControl();
}
