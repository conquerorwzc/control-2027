//
// grab_6dof: 7 关节达妙电机机械臂的执行组件
//   robot 层 : 读遥控 -> 写 grab_ctrl_cmd -> 调 GrabTask        (不碰电机)
//   组件层   : 读 grab_ctrl_cmd -> 使能握手/锚定/下发            (所有碰电机的代码)
//   无回零动作: 上电/急停恢复均以锚定时刻的当前位置为参考直接保持
//   逐轴掉线保护: 某轴掉线只停该轴, 其余轴照常可控; 轴回线时以当前位置重新接管, 丢弃掉线期间推的目标
//

/* Private includes ----------------------------------------------------------*/
#include "grab.h"

#include "bsp_log.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include <math.h>  // tanhf(摩擦前馈)/isfinite(前馈守卫), 不随重力开关
#if GRAB_GRAVITY_COMP_ENABLE
#include "arm_gravity_current.h"  // arm_model 生成品拷贝: −τ_g/J2反装/J3÷1.5 已封装在 arm_gravity_hold()
#endif

/* Private variables ---------------------------------------------------------*/
static GrabInstance *grab;              // 组件单例, GrabInit 赋值
static Grab_Ctrl_Cmd_s *grab_ctrl_cmd;  // 指向实例内嵌命令层; robot.c 的同名指针指向同一块内存
/* 逐轴掉线保护状态: joint_active=1 表示该轴已就绪并已接管(受闭环控制), 0 表示零力矩. */
static uint8_t joint_active[GRAB_MOTOR_NUM];
static uint16_t ready_streak[GRAB_MOTOR_NUM];  // 未接管轴的连续就绪周期计数(去抖用)
static uint32_t joint_feed_cnt[GRAB_MOTOR_NUM];  // 上次观测到的 feed_cnt
static uint32_t joint_feed_ms[GRAB_MOTOR_NUM];   // feed_cnt 最近一次变化的时刻
#if GRAB_GRAVITY_COMP_ENABLE
static float grab_grav_scale = GRAB_GRAVITY_COMP_SCALE;
#endif
#if GRAB_FRICTION_FF_ENABLE
static float grab_fric_scale = GRAB_FRICTION_FF_SCALE;   // 摩擦前馈比例(×τc, 0.7~0.9), Ozone 在线可改
static float grab_fric_v0 = GRAB_FRICTION_FF_V0;         // tanh 线性区宽(电机域 rad/s), Ozone 在线可改
#endif
static float prev_cmd[GRAB_MOTOR_NUM];                   // 上一周期 cmd_angle: 速度前馈差分基点(JointTakeover 时对齐)
static uint32_t vel_dt_cnt;                              // 速度前馈差分 DWT 计时

/* Private function prototypes -----------------------------------------------*/
static void EnableHandshake(uint8_t idx); // 上电使能握手, 有界阻塞
static void JointFeedWatch(void);         // 每周期观测各轴 feed_cnt 是否变化(就绪判定的依据)
static uint8_t JointIsReady(uint8_t idx); // 单轴就绪判定: 最近 GRAB_FRESH_MS 内有新反馈帧 且 已使能
static void JointTakeover(uint8_t idx);   // 单轴接管: 以当前角为目标并恢复输出
#if GRAB_GRAVITY_COMP_ENABLE
static void GravityFeedforwardUpdate(void);
#endif
#if GRAB_FRICTION_FF_ENABLE
static void FrictionFeedforwardUpdate(void);
#endif

/**
 * @brief 关节域 -> 电机域 (指令方向): ref = q × reduction
 */
static float JointToMotor(uint8_t i, float q)
{
    return q * grab->joint[i].reduction;
}

/**
 * @brief 电机域 -> 关节域 (反馈方向): q = θ ÷ reduction
 * @note  reduction 填 0 会在锚定时除零, GrabInit 里有守卫
 */
static float MotorToJoint(uint8_t i, float theta)
{
    return theta / grab->joint[i].reduction;
}

/**
 * @brief 上电使能握手(首次 GrabTask 调用时每台执行一次, 有界阻塞).
 * @note  必须放 GrabTask(RobotTask 内首调)而不是 RobotInit: 中断在 os_task.c:56 __enable_irq 之前全关,
 *        RobotInit 期间读不到反馈帧.
 *        三分支: state==1 确认使能 / ==0 失能但活着, 继续等保活重使能 / 8~E 故障锁存, 先 0xFB 清错
 */
static void EnableHandshake(uint8_t idx)
{
    DMMotorInstance *motor = grab->joint[idx].motor;
    for (uint8_t attempt = 0; attempt < 20; attempt++)  // 总时长上界
    {


        uint32_t feed_snapshot = motor->feed_cnt;
        osDelay(10);  // 使能帧由电机线程保活补发, 这里只等反馈
        if (motor->feed_cnt == feed_snapshot)  // 无反馈: 电机还没启动完/不在线
        {
            osDelay(100);
            continue;
        }
        uint8_t state = motor->measure.state;
        if (state == 1)  // 已使能, 确认
        {
            LOGINFO("[robot] motor[%d] enabled", idx);
            return;
        }
        if (state >= 8)  // 故障码(欠压/通讯丢失等锁存): 先清错, 下一轮重发使能, 若仍无法成功，则可能存在故障
        {
            LOGERROR("[robot] motor[%d] fault state=%d, clear error", idx, state);
            DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
            osDelay(10);
        }
        // state==0: 失能但活着, 等电机线程保活重使能
    }
    LOGERROR("[robot] motor[%d] enable handshake FAILED, go ESTOP", idx);
    grab_ctrl_cmd->grab_mode = GRAB_ESTOP;
}

#if GRAB_GRAVITY_COMP_ENABLE
/**
 * @brief 重力前馈计算(每周期): q_model = q + grav_q_offset → arm_gravity_hold()
 *         → grav_ff = 整体scale × 关节scale × σ × hold[i].
 *        闭式结论: τ_ff = −sign(reduction)·τ_g/ARM_GEAR —— σ·hold 中 ARM_DIR 平方自消,
 *        前馈正确 ⟺ |reduction|=ARM_GEAR ∧ reduction 符号经两点标定 ∧ offset=0.
 *        守卫: 电机离线或结果非有限值 → 该关节清零(PID 兜底). 在 q 刷新后、RUN 下发前调用
 *        (例程纪律: 先更新前馈再算 PID; 前馈在 dmmotor.c 速度环 PID 之后叠加, 不过 PID 限幅).
 */
static void GravityFeedforwardUpdate(void)
{
    static uint8_t hold_logged = 0;
    float q_model[ARM_NJ], hold[ARM_NJ];
    uint8_t n = grab->grab_param.motor_num < ARM_NJ ? grab->grab_param.motor_num : ARM_NJ;

    for (uint8_t i = 0; i < ARM_NJ; i++)
        q_model[i] = (i < n) ? grab->joint[i].q + grab->joint[i].grav_q_offset : 0.0f;
    arm_gravity_hold(q_model, hold);

    for (uint8_t i = 0; i < GRAB_MOTOR_NUM; i++)
    {
        if (i >= n) { grab->joint[i].grav_ff = 0.0f; continue; }  // 夹爪等模型外关节恒 0
        Grab_Joint_s *j = &grab->joint[i];
        float ff = grab_grav_scale * j->grav_ff_scale * j->grav_sign * hold[i];
        if (!DaemonIsOnline(j->motor->daemon) || !isfinite(ff))
            ff = 0.0f;
        j->grav_ff = ff;
    }

    if (!hold_logged)  // 首算对拍(CAD收臂位): 新零点系下该位姿 q≈{0,−1.571,+1.389,−0.873,0,0} rad
    {                  // (=−ARM_ZERO_DEG), hold 应≈{0,−3.10,−3.40,0,0,0} N·m (current_config.md);
                       // 若 J2 打印为正 = 正反馈征兆, 立即断电检查 reduction 符号
        hold_logged = 1;
        LOGINFO("[grab] hold[q]=%.2f %.2f %.2f %.2f %.2f %.2f N*m (motor side)",
                hold[0], hold[1], hold[2], hold[3], hold[4], hold[5]);
    }
}
#endif

#if GRAB_FRICTION_FF_ENABLE
/**
 * @brief 摩擦前馈计算(每周期): τ_ff = fric_scale·τc·tanh(v̂/v0)【电机域】.
 *        v̂ = 上一周期速度环 ref(SetPIDRef 内角度环输出写入 speed_PID.Ref, 本函数在下发前读取,
 *        恰为"当前运动意图"方向) —— 勿改用 measure.velocity: 卡住时读 0, 前馈恰在最需要时消失.
 *        tanh 过零平滑: 保持段小误差附近输出连续, 不像 sign() 在带边颤振; τc 逐台配置(暖机
 *        巡航拟合), J6/夹爪未实测=0 不补. 并入 grav_ff 总槽(dmmotor.c 在速度环 PID 之后叠加、
 *        不过 PID 限幅, 扫描遥测 ff 通道同源). 守卫: 离线/非有限 → 仅摩擦项清零(重力不受牵连);
 *        掉线轴整体被 JointGuard 零力矩路径覆盖, 与本函数正交.
 */
static void FrictionFeedforwardUpdate(void)
{
    for (uint8_t i = 0; i < grab->grab_param.motor_num; i++)
    {
        Grab_Joint_s *j = &grab->joint[i];
        float ff = grab_fric_scale * j->fric_tc *
                   tanhf(j->motor->motor_controller.speed_PID.Ref / grab_fric_v0);
        if (!DaemonIsOnline(j->motor->daemon) || !isfinite(ff))
            ff = 0.0f;
        j->fric_ff = ff;
        j->grav_ff += ff;  // 总前馈槽: current_feedforward_ptr 指向处, 发送线程随 final_output 下发
    }
}
#endif

/**
 * @brief 单轴反馈新鲜度观测(每周期调用, 且必须先于同周期的所有 JointIsReady; GrabAnchorEntry 入口也调一次).
 */
static void JointFeedWatch(void)
{
    uint32_t now = osKernelSysTick();
    for (uint8_t i = 0; i < grab->grab_param.motor_num; i++)
    {
        uint32_t feed = grab->joint[i].motor->feed_cnt;
        if (feed != joint_feed_cnt[i])
        {
            joint_feed_cnt[i] = feed;
            joint_feed_ms[i] = now;
        }
    }
}

/**
 * @brief 单轴就绪判定: 最近 GRAB_FRESH_MS 内有新反馈帧 且 电机处于已使能态(state==1).
 */
static uint8_t JointIsReady(uint8_t idx)
{
    Grab_Joint_s *j = &grab->joint[idx];
    return (uint8_t)((osKernelSysTick() - joint_feed_ms[idx]) <= GRAB_FRESH_MS && j->motor->measure.state == 1);
}

/**
 * @brief 单轴接管(锚定入口 / 掉线回线共用): 以当前位置为目标, 清积分后恢复输出.
 *        初始误差 0 -> 进闭环瞬间无力矩跳变; 该轴掉线期间推的目标在此被丢弃.
 */
static void JointTakeover(uint8_t idx)
{
    Grab_Joint_s *j = &grab->joint[idx];

    PIDClear(&j->motor->motor_controller.speed_PID);  // 清停控期间残留的积分, 防 re-arm 跳变
    PIDClear(&j->motor->motor_controller.angle_PID);
    DMMotorSetRef(j->motor, 0.0f);  // 清 final_output, 使能后新输出算出之前不受旧输出影响

    grab_ctrl_cmd->cmd_angle[idx] = MotorToJoint(idx, j->motor->measure.total_angle);  // 将当前位置作为REF，避免跳变
    prev_cmd[idx] = grab_ctrl_cmd->cmd_angle[idx];  // 速度前馈差分基点对齐, 防接管瞬间差分尖峰
    DMMotorEnable(j->motor);  // 离线回调(DMMotorSetLostStop)/ESTOP 分支置过零力矩, 这里恢复输出
    joint_active[idx] = 1;
    ready_streak[idx] = 0;
}

void GrabAnchorEntry()
{
    JointFeedWatch();  // 两个调用入口(上电首调/robot.c 恢复仪式)都先用本周期的新鲜度判定
    for (uint8_t i = 0; i < grab->grab_param.motor_num; i++)
    {
        if (!JointIsReady(i))  // 掉线/未使能的轴不锚: 保持零力矩, 回线后由 GrabTask 原地接管
        {
            joint_active[i] = 0;
            ready_streak[i] = 0;
            DMMotorStop(grab->joint[i].motor);
            LOGWARNING("[robot] anchor joint[%d] skipped: not ready (state=%d)", i, grab->joint[i].motor->measure.state);
            continue;
        }
        JointTakeover(i);
        LOGINFO("[robot] anchor joint[%d] ref=%f", i, grab_ctrl_cmd->cmd_angle[i]);
    }
}

/**
 * @brief 机械臂组件初始化: 注册 DM 电机 + 初始化命令层
 */
GrabInstance *GrabInit(Grab_Init_Config_s *config)
{
    GrabInstance *grab_instance = (GrabInstance *)zmalloc(sizeof(GrabInstance));
    grab_instance->grab_param = config->grab_param;

    for (uint8_t i = 0; i < config->grab_param.motor_num; i++)
    {
        Grab_Joint_s *j = &grab_instance->joint[i];
        j->motor = DMMotorInit(&config->joint[i].motor_config);
        DMMotorSetLostStop(j->motor, 1);  // 掉线时置零力矩+清积分, 回线后等 JointTakeover 重新锚定再恢复输出
        joint_feed_ms[i] = osKernelSysTick() - GRAB_FRESH_MS - 1u;  // 还没见过反馈: 先算不新鲜, 等首帧到来
        j->reduction = config->joint[i].reduction;
        j->q_min = config->joint[i].q_min;
        j->q_max = config->joint[i].q_max;
        j->grav_q_offset = config->joint[i].grav_q_offset;
        j->grav_ff_scale = config->joint[i].grav_ff_scale;
        j->fric_tc = config->joint[i].fric_tc;
        if (j->reduction == 0.0f) LOGERROR("[grab] joint[%d] reduction == 0! MotorToJoint would div-by-0", i);
        if (j->q_max <= j->q_min) LOGINFO("[grab] joint[%d] q_max<=q_min, 行程限位未启用(未标零?)", i);
#if GRAB_GRAVITY_COMP_ENABLE
        /* 前馈符号 σ 由 reduction 推导(单一真相源): 固件 q=θ/reduction 对齐模型 q=σ·θ/κ
         * (κ=ARM_DIR·ARM_GEAR) ⟹ σ = sign(reduction)·ARM_DIR[i].
         * 台架方向不对时翻该关节 reduction 符号: 角度域/限位钳位/前馈一次全对, 勿单独改前馈符号. */
        if (i < ARM_NJ)
        {
            j->grav_sign = (config->joint[i].reduction >= 0.0f ? 1.0f : -1.0f) * ARM_DIR[i];
            if (fabsf(config->joint[i].reduction) != ARM_GEAR[i])
                LOGWARNING("[grab] joint[%d] |reduction|=%.3f != ARM_GEAR=%.3f, 带轮比与模型不符?",
                           i, config->joint[i].reduction, ARM_GEAR[i]);
            /* DMMotorInit 不拷贝前馈指针, 必须在 init 之后绑定(参照 gimbal_four_axis) */
            j->motor->motor_controller.current_feedforward_ptr = &j->grav_ff;
            j->motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;
        }
#endif
        /* 速度前馈槽(全关节, 与重力无关): RUN 分支每周期写 vel_ff = reduction×d(cmd)/dt,
         * dmmotor.c 在速度环 PID 之前叠加(角度环输出+vel_ff → 速度环 ref), 消巡航 v/Kp_θ 滞后 */
        j->motor->motor_controller.speed_feedforward_ptr = &j->vel_ff;
        j->motor->motor_settings.feedforward_flag |= SPEED_FEEDFORWARD;
    }

    grab = grab_instance;
    grab_ctrl_cmd = &grab->grab_ctrl_cmd;

    grab_ctrl_cmd->grab_mode = GRAB_RUN;
    return grab_instance;
}

/**
 * @brief 机械臂任务: 首调完成使能握手与锚定, 之后刷新关节反馈并按 grab_mode 两态执行.
 *        RUN 分支逐轴门控(掉线保护), 语义见 grab.h GrabTask 注释
 */
void GrabTask()
{
    static uint8_t first_run = 1;
    if (first_run)
    {
        for (uint8_t i = 0; i < grab->grab_param.motor_num; i++) EnableHandshake(i);
        if (grab_ctrl_cmd->grab_mode != GRAB_ESTOP) GrabAnchorEntry();  // 入口自带一次新鲜度观测(握手可能阻塞数秒)
        first_run = 0;
    }

    JointFeedWatch();  // 每周期先观测新鲜度, 再做任何就绪判定

    // 关节反馈刷新: 全组件统一在此换算一次
    for (uint8_t i = 0; i < grab->grab_param.motor_num; i++)
    {
        Grab_Joint_s *j = &grab->joint[i];
        j->q = MotorToJoint(i, j->motor->measure.total_angle);
    }

#if GRAB_GRAVITY_COMP_ENABLE
    GravityFeedforwardUpdate();  // q 刷新后、下发前更新前馈(先更新前馈再算 PID)
#endif
#if GRAB_FRICTION_FF_ENABLE
    FrictionFeedforwardUpdate();  // 同点: 上一周期速度环 ref 定方向, 并入总前馈槽(先前馈后 PID)
#endif

    switch (grab_ctrl_cmd->grab_mode)
    {
    case GRAB_RUN:
    {
        // 逐轴门控: 就绪且已接管的轴闭环跟随 cmd_angle, 其余轴零力矩. 某轴掉线不影响其它轴
        float dt = DWT_GetDeltaT(&vel_dt_cnt);
        if (dt <= 0.0f) dt = 0.001f;  // 首调/计时异常兜底; ESTOP 久置后首次 dt 巨大 → v_ref≈0 天然安全
        for (uint8_t i = 0; i < grab->grab_param.motor_num; i++)
        {
            Grab_Joint_s *j = &grab->joint[i];

            if (!JointIsReady(i))
            {
                if (joint_active[i])  // 掉线边沿: 停控 + 清积分, 此后不再对冻结的反馈算 PID
                {
                    LOGWARNING("[grab] joint[%d] lost (state=%d) -> zero torque", i, j->motor->measure.state);
                    joint_active[i] = 0;
                    ready_streak[i] = 0;
                    PIDClear(&j->motor->motor_controller.speed_PID);
                    PIDClear(&j->motor->motor_controller.angle_PID);
                    DMMotorSetRef(j->motor, 0.0f);
                }
            }
            else if (!joint_active[i] && ++ready_streak[i] >= GRAB_READY_DEBOUNCE)
            {
                // 回线边沿: 连续就绪若干周期才接管(防接触不良反复重锚), 以当前位置为目标
                LOGINFO("[grab] joint[%d] back (state=%d) -> re-anchor", i, j->motor->measure.state);
                JointTakeover(i);
            }

            if (joint_active[i])
            {
                /* 速度前馈: cmd 差分→关节域 v_ref→电机域 vel_ff, dmmotor.c 速度环 PID 前叠加,
                 * 消巡航 v/Kp_θ 跟随滞后; ref 静止时差分恒 0 自动归零;
                 * 接管瞬间 prev_cmd 已在 JointTakeover 对齐, 无恢复尖峰 */
                float v_ref = (grab_ctrl_cmd->cmd_angle[i] - prev_cmd[i]) / dt;  // 关节域 rad/s
                j->vel_ff = float_constrain(JointToMotor(i, v_ref), -GRAB_VEL_FF_MAX, GRAB_VEL_FF_MAX);
                DMMotorSetPIDRef(j->motor, JointToMotor(i, grab_ctrl_cmd->cmd_angle[i]));
            }
            else
            {
                j->vel_ff = 0.0f;       // 未接管轴的前馈槽清零(虽不会被解引用, 双保险)
                DMMotorStop(j->motor);  // 未接管: 零力矩
            }
            prev_cmd[i] = grab_ctrl_cmd->cmd_angle[i];  // 差分基点前移(接管/未接管轴都前移)
        }
        break;
    }
    default:  // GRAB_ESTOP
        for (uint8_t i = 0; i < grab->grab_param.motor_num; i++)
        {
            Grab_Joint_s *j = &grab->joint[i];
            DMMotorStop(j->motor);                  //置ESTOP位，不再输出力矩
            joint_active[i] = 0;                    // 离开 ESTOP 必须经过 GrabAnchorEntry 重新接管
            ready_streak[i] = 0;
            j->vel_ff = 0.0f;                       // 速度前馈随停(恢复经 JointTakeover 对齐 prev_cmd, 双保险)
#if GRAB_GRAVITY_COMP_ENABLE
            j->grav_ff = 0.0f;                      // 发送线程 stop_flag 清力矩之外的第二重保险
#endif
        }
        break;
    }
}
