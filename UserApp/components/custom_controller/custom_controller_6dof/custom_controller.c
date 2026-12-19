//
// custom_controller_6dof: 6 关节混合驱动自定义控制器(主臂)执行组件
//   robot 层 : 读遥控/链路 -> 写 cmd -> 调 CustomControllerTask        (不碰电机)
//   组件层   : 使能握手/锚定/四态机/力反馈律/下发            (所有碰电机的代码)
//   上电默认 ESTOP: 力矩在人手, 恢复走 CustomControllerEngageEntry(调用端显式)
//   单位契约: DM 反馈 rad·rad/s, DJI 反馈 deg·deg/s -> 组件内统一关节域 rad;
//             力矩律在关节域计算, 下发折算电机域(N·m)再按驱动分派(DJI 再转 C620 raw)
//

/* Private includes ----------------------------------------------------------*/
#include "custom_controller.h"

#include <math.h>
#include "bsp_log.h"
#include "cmsis_os.h"
#include "general_def.h"
#include "custom_controller_link.h"
#include "user_lib.h"
#if CC_GRAVITY_COMP_ENABLE
#include "custom_controller_gravity_current.h"  // ctrl_model/gen_c.py 生成品(拟合法), 对拍自检 PASS <1e-4
#endif

/* Private variables ---------------------------------------------------------*/
static CustomControllerInstance *cc;        // 组件单例, CustomControllerInit 赋值
static CustomController_Ctrl_Cmd_s *cmd;        // 指向实例中的命令层
#if CC_GRAVITY_COMP_ENABLE
static float grav_scale = CC_GRAVITY_COMP_SCALE;  // 整体补偿程度
#endif

static float fb_tau[CC_MOTOR_NUM];      // 本周期力反馈力矩【关节域】(RUN 专用)
static float follow_ref[CC_MOTOR_NUM];  // FOLLOW 速率限幅后的本地参考
static CustomController_Mode_e last_mode = CC_ESTOP;
static uint8_t homing_axis = CC_MOTOR_NUM;  // 堵转标定轴(无=CC_MOTOR_NUM); 仅 DJI 轴可标
#if CC_TEST_BENCH
volatile uint8_t CC_TestTrig = 0;   // Ozone watch: 1 = ESTOP 下堵转标零单轴测试(空闲=武装/运行=中止), 消费后回 0
static uint8_t test_home_busy = 0;  // 测试运行中: ESTOP 分支标零轴让位给 HomingStep, robot 层闭锁解锁
static int8_t test_home_axis = -1;  // 测试轴(首武装按 config 找, 重测沿用)
#endif

/* Private function prototypes -----------------------------------------------*/
static void EnableHandshake(uint8_t idx);  // 上电 DM 使能握手 / DJI 首帧锚定, 有界阻塞
static void FeedbackLawReset(void);
static uint8_t ForceFeedbackUpdate(void);
static int8_t HomingFindAxis(void);        // 找需标零的轴, 无则 -1
static void HomingArm(uint8_t axis);       // 武装堵转标零(组件内部, INIT 步0)
static void HomingStep(void);              // 堵转标零状态机步进(INIT 步0 执行器)
static void HomingClampArm(CustomController_Joint_s *j);
static void HomingRestoreClamps(CustomController_Joint_s *j);
static void HomingFinish(void);
static void HomingError(void);
static void InitArm(void);                 // 进入 CC_INIT 时武装清单
static void InitStep(void);                // 初始化清单步进(标零→初始位姿)
static void InitFail(void);                // 初始化失败: 回写 ESTOP + Status=ERROR
#if CC_TEST_BENCH
static void TestBenchTick(void);           // 台架测试(Ozone 触发): ESTOP 下堵转标零的武装/收兵
#endif
#if CC_GRAVITY_COMP_ENABLE
static void GravityFeedforwardUpdate(void);
#endif

/**
 * @brief 关节域 -> 电机域 (指令方向): θ_ref = (q + q_zero) × reduction
 * @note  与 MotorToJoint 互逆. q_zero 非零(DJI 首帧锚定/J5 homing 中点)时,
 *        模式进入 follow_ref=q 的重锚命令恰好等于当前电机角, 不产生跳变.
 */
static float JointToMotor(uint8_t i, float q)
{
    return (q + cc->joint[i].q_zero) * cc->joint[i].reduction;
}

/**
 * @brief 电机域 -> 关节域 (反馈方向, 含零位偏移): q = θ ÷ reduction − q_zero
 * @note  reduction 填 0 会除零, CustomControllerInit 有守卫
 */
static float MotorToJoint(uint8_t i, float theta)
{
    return theta / cc->joint[i].reduction - cc->joint[i].q_zero;
}

/**
 * @brief 关节反馈刷新: DM(rad,rad/s) / DJI(deg,deg/s) 统一换算关节域 rad·rad/s
 */
static void JointFeedbackUpdate(void)
{
    for (uint8_t i = 0; i < cc->motor_num; i++)
    {
        CustomController_Joint_s *j = &cc->joint[i];
        float theta, w_motor;
        if (j->dm_motor != NULL)
        {
            theta = j->dm_motor->measure.total_angle;
            w_motor = j->dm_motor->measure.velocity;
        }
        else
        {
            theta = j->dji_motor->measure.total_angle * DEGREE_2_RAD;
            w_motor = j->dji_motor->measure.speed_aps * DEGREE_2_RAD;
        }
        j->q = MotorToJoint(i, theta);
        j->omega = w_motor / cc->joint[i].reduction;
    }
}

/**
 * @brief 该关节驱动器守护是否在线 (DM/DJI 均已注册 daemon)
 */
static uint8_t JointOnline(CustomController_Joint_s *j)
{
    DaemonInstance *d = (j->dm_motor != NULL) ? j->dm_motor->daemon : j->dji_motor->daemon;
    return DaemonIsOnline(d);
}

/**
 * @brief 上电使能握手(首调 CustomControllerTask 每台一次, 有界阻塞).
 *        DM: init 期 0xFC 可能因电机启动期丢失, 重试直到反馈确认:
 *        state==1 确认 / ==0 失能但活着重发 / >=8 故障锁存先 0xFB 清错. 失败置 ESTOP.
 *        DJI: 免握手, 等首帧后锚定 q_zero(上电位姿=关节零), 超时置 ESTOP 且不再补锚.
 */
static void EnableHandshake(uint8_t idx)
{
    CustomController_Joint_s *j = &cc->joint[idx];
    if (j->dm_motor == NULL)  // DJI 轴: 免握手, 首帧锚定 q_zero
    {
        DJIMotorInstance *motor = j->dji_motor;
        for (uint8_t attempt = 0; attempt < 20; attempt++)
        {
            uint32_t feed_snapshot = motor->feed_cnt;
            osDelay(10);
            if (motor->feed_cnt == feed_snapshot)  // 无反馈: 电机未启动完/不在线
            {
                osDelay(100);
                continue;
            }
            osDelay(50);  // 避开上电头几帧编码器读数不稳, 稳定后再采
            j->q_zero = motor->measure.total_angle * DEGREE_2_RAD / j->reduction;
            LOGINFO("[cc] motor[%d] anchored, q0=%d (0.01rad)", idx, (int)(j->q_zero * 100.0f));
            return;
        }
        LOGERROR("[cc] motor[%d] first frame timeout, no anchor", idx);
        cmd->mode = CC_ESTOP;
        return;
    }
    DMMotorInstance *motor = j->dm_motor;
    for (uint8_t attempt = 0; attempt < 20; attempt++)
    {
        uint32_t feed_snapshot = motor->feed_cnt;
        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);  // 使能帧 0xFC
        osDelay(10);
        if (motor->feed_cnt == feed_snapshot)  // 无反馈: 电机未启动完/不在线
        {
            osDelay(100);
            continue;
        }
        uint8_t state = motor->measure.state;
        if (state == 1)
        {
            LOGINFO("[cc] motor[%d] enabled", idx);
            return;
        }
        if (state >= 8)
        {
            LOGERROR("[cc] motor[%d] fault state=%d, clear error", idx, state);
            DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
            osDelay(10);
        }
    }
    LOGERROR("[cc] motor[%d] enable handshake FAILED, go ESTOP", idx);
    cmd->mode = CC_ESTOP;
}

/**
 * @brief 反馈律状态复位(engage/进 RUN 时), 防旧斜率在恢复瞬间跳变
 */
static void FeedbackLawReset(void)
{
    for (uint8_t i = 0; i < CC_MOTOR_NUM; i++) fb_tau[i] = 0.0f;
}

/**
 * @brief 力反馈律(每周期, 仅在RUN下使用),
 *        域改 rad: err = q_slave − q_master → 死区弹簧 → 本地阻尼 → 限幅 → 斜率限制.
 *        阻尼用驱动器速度反馈(无差分, 无需播种历史角).
 * @return 1=链路正常(力反馈有效), 0=超时(fb_tau 已清零, 调用方退化纯阻尼)
 */
static uint8_t ForceFeedbackUpdate(void)
{
    if (!CustomControllerLinkSlaveFresh())
    {
        FeedbackLawReset();
        return 0;
    }
    for (uint8_t i = 0; i < cc->motor_num; i++)
    {
        CustomController_Joint_s *j = &cc->joint[i];
        float err = cmd->cmd_angle[i] - j->q;

        // 1. 死区弹簧
        float spring = 0.0f;
        if (err > j->deadband) spring = j->k_spring * (err - j->deadband);
        else if (err < -j->deadband) spring = j->k_spring * (err + j->deadband);

        // 2. 本地阻尼 + 限幅
        float tau = spring - j->k_damp * j->omega;
        if (j->tau_max > 0.0f) LIMIT_MIN_MAX(tau, -j->tau_max, j->tau_max);

        // 3. 斜率限制
        if (j->tau_step > 0.0f)
        {
            float d = tau - fb_tau[i];
            LIMIT_MIN_MAX(d, -j->tau_step, j->tau_step);
            tau = fb_tau[i] + d;
        }
        fb_tau[i] = tau;
    }
    return 1;
}

#if CC_GRAVITY_COMP_ENABLE
/**
 * @brief 重力前馈计算(每周期, q 刷新后/下发前): q_model = q + offset → ctrl_gravity_hold()
 *        → grav_ff = scale × 关节scale × σ × hold[i]. 守卫: 离线/非有限值该关节清零.
 *        hold() 内部已做 −τg×CTRL_DIR÷CTRL_GEAR(电机端力矩, 机械方向), σ 只补编码器方向
 *        符号(=reduction 符号) —— 勿再乘 DIR/除 GEAR, 二次换算即方向翻倍.
 *        DJI 槽位另写 raw 域镜像 grav_ff_raw(init 已挂 ptr); 标零轴零注入(阈值系无前馈标定).
 */
static void GravityFeedforwardUpdate(void)
{
    float q_model[CTRL_NJ], hold[CTRL_NJ];
    uint8_t n = cc->motor_num < CTRL_NJ ? cc->motor_num : CTRL_NJ;

    for (uint8_t i = 0; i < CTRL_NJ; i++)
        q_model[i] = (i < n) ? cc->joint[i].q + cc->joint[i].grav_q_offset : 0.0f;
    ctrl_gravity_hold(q_model, hold);

    for (uint8_t i = 0; i < cc->motor_num; i++)
    {
        CustomController_Joint_s *j = &cc->joint[i];
        float ff = (i < n) ? grav_scale * j->grav_ff_scale * j->grav_sign * hold[i] : 0.0f;
        if (!JointOnline(j) || !isfinite(ff)) ff = 0.0f;
        // 标零轴零注入: CC_HOME_* 阈值系无前馈时台架标定, 前馈叠加会顶假堵转(INIT 与台架测试两路)
        if (i == homing_axis && cc->init_state == CC_INIT_S_HOMING) ff = 0.0f;
#if CC_TEST_BENCH
        if (test_home_busy && (uint8_t)test_home_axis == i) ff = 0.0f;
#endif
        j->grav_ff = ff;
        // DJI 槽位 raw 镜像(镜像 TorqueApply DJI 数学: ×σ 回机械方向 → ÷red 折电机域 → C620 raw),
        // DM 槽位不适用恒 0; 前馈不过 PID 限幅, 故镜像自钳(超幅即前馈已越过 C620 满幅 0.32 N·m)
        if (j->dji_motor != NULL)
        {
            j->grav_ff_raw = ff * j->grav_sign / j->reduction * DJI_RAW_PER_NM;
            LIMIT_MIN_MAX(j->grav_ff_raw, -16384.0f, 16384.0f);
        }
        else
            j->grav_ff_raw = 0.0f;
    }
}
#endif

/**
 * @brief 下发一个关节力矩【关节域 N·m】: 折算电机域后按驱动分派.
 *        DM: MIT 纯力矩帧(发送线程 Kp=Kd=0, 自钳 DM_T_MAX);
 *        DJI: τ→C620 raw, 组件自钳 ±16384(驱动层只钳 GM6020 电流模式, M3508 无钳位).
 */
static void TorqueApply(uint8_t i, float tau_joint)
{
    CustomController_Joint_s *j = &cc->joint[i];
    float tau_motor = tau_joint / j->reduction;
    j->tau_motor = tau_motor;
    if (j->dm_motor != NULL)
    {
        DMMotorSetRef(j->dm_motor, tau_motor);
    }
    else
    {
        float raw = tau_motor * DJI_RAW_PER_NM;
        LIMIT_MIN_MAX(raw, -16384.0f, 16384.0f);
        DJIMotorSetRef(j->dji_motor, raw);
    }
}

/**
 * @brief 离线关节零力矩: SetRef(0) 走正常发帧路径, 不动 enable 门
 */
static void TorqueZero(CustomController_Joint_s *j)
{
    if (j->dm_motor != NULL) DMMotorSetRef(j->dm_motor, 0.0f);
    else DJIMotorSetRef(j->dji_motor, 0.0f);
    j->tau_motor = 0.0f;
}

void CustomControllerEngageEntry(void)
{
    for (uint8_t i = 0; i < cc->motor_num; i++)
    {
        CustomController_Joint_s *j = &cc->joint[i];
        if (j->dm_motor != NULL)
        {
            PIDClear(&j->dm_motor->motor_controller.speed_PID);  // 清积分防 re-arm 跳变
            PIDClear(&j->dm_motor->motor_controller.angle_PID);
            DMMotorSetRef(j->dm_motor, 0.0f);
            DMMotorEnable(j->dm_motor);
        }
        else
        {
            PIDClear(&j->dji_motor->motor_controller.speed_PID);
            PIDClear(&j->dji_motor->motor_controller.angle_PID);
            DJIMotorSetRef(j->dji_motor, 0.0f);
            DJIMotorEnable(j->dji_motor);
        }
        cmd->cmd_angle[i] = j->q;  // 锚定当前位置(链路数据到达后覆盖)
    }
    FeedbackLawReset();
    LOGINFO("[cc] engaged, anchored at current q");
}

/**
 * @brief 标定期缩小速度环输出/积分上限 + 清 PID 残留.
 *        由 HomingRestoreClamps 恢复.
 */
static void HomingClampArm(CustomController_Joint_s *j)
{
    DJIMotorInstance *m = j->dji_motor;
    j->homing.maxout_bak = m->motor_controller.speed_PID.MaxOut;
    j->homing.ilimit_bak = m->motor_controller.speed_PID.IntegralLimit;
    m->motor_controller.speed_PID.MaxOut = CC_HOME_MAXOUT;
    m->motor_controller.speed_PID.IntegralLimit = CC_HOME_ILIMIT;
    PIDClear(&m->motor_controller.speed_PID);
    PIDClear(&m->motor_controller.angle_PID);
}

/**
 * @brief 恢复标定前的速度环钳位
 */
static void HomingRestoreClamps(CustomController_Joint_s *j)
{
    DJIMotorInstance *m = j->dji_motor;
    m->motor_controller.speed_PID.MaxOut = j->homing.maxout_bak;
    m->motor_controller.speed_PID.IntegralLimit = j->homing.ilimit_bak;
}

/**
 * @brief 标定完成: 恢复钳位, 零点=行程中点, 限位=±(行程/2−边距), 命令层重锚到新域零点.
 */
static void HomingFinish(void)
{
    CustomController_Joint_s *j = &cc->joint[homing_axis];
    DJIMotorInstance *m = j->dji_motor;
    float travel = fabsf(j->homing.theta_stop[0] - j->homing.theta_stop[1]) * DEGREE_2_RAD / fabsf(j->reduction);
    float margin = travel * (1.0f - CC_HOME_SAFE_RATIO) * 0.5f;

    HomingRestoreClamps(j);
    PIDClear(&m->motor_controller.speed_PID);
    PIDClear(&m->motor_controller.angle_PID);
    j->q_zero = 0.5f * (j->homing.theta_stop[0] + j->homing.theta_stop[1]) * DEGREE_2_RAD / j->reduction;
    j->q_min = -0.5f * travel + margin;
    j->q_max = 0.5f * travel - margin;
    j->homing.homed = 1;
    j->homing.state = CC_HOME_S_DONE;

    // 交棒 POSE 步: 速率参考按新域零点起步(命令层由清单完成时统一重锚)
    follow_ref[homing_axis] = 0.0f;
    LOGINFO("[cc] homing done, travel %d (0.01rad)", (int)(travel * 100.0f));
}

/**
 * @brief 标定失败: 恢复钳位 + 立即停轴, 零点不更新; INIT 清单收尾(InitFail 回写 ESTOP).
 */
static void HomingError(void)
{
    CustomController_Joint_s *j = &cc->joint[homing_axis];
    HomingRestoreClamps(j);
    DJIMotorStop(j->dji_motor);
    j->homing.state = CC_HOME_S_ERROR;
    LOGERROR("[cc] homing axis %d ERROR", (int)homing_axis);
}

/**
 * @brief 堵转标零步进:
 *        A向斜坡推进→堵转→B向反向推进→堵转→退回行程中点→写 q_zero/限位.
 *        判据: 斜坡+超前量钳位+电流/速度双判据+单向超时;
 *        掉线/超时→ERROR 不更新零点.
 */
static void HomingStep(void)
{
    CustomController_Joint_s *j = &cc->joint[homing_axis];
    DJIMotorInstance *m = j->dji_motor;
    float theta = m->measure.total_angle;            // deg, 上电清零
    float speed = m->measure.speed_aps;              // deg/s (0.85 IIR)
    float current = (float)m->measure.real_current;  // raw (0.9 IIR)

    switch (j->homing.state)
    {
    case CC_HOME_S_PUSH: {
        float dir = (j->homing.leg == 0) ? j->homing.cfg.dir : -j->homing.cfg.dir;  //反向
        j->homing.phase_cnt++;
        if (!JointOnline(j))  // 掉线停止回零
        {
            HomingError();
            break;
        }
        // 斜坡推进 + 超前量钳位: 目标不脱离实际位置太远, 堵转时 PID 误差有界
        j->homing.target += dir * j->homing.cfg.speed;
        if (dir > 0.0f && j->homing.target > theta + CC_HOME_SLIP) j->homing.target = theta + CC_HOME_SLIP;
        if (dir < 0.0f && j->homing.target < theta - CC_HOME_SLIP) j->homing.target = theta - CC_HOME_SLIP;
        DJIMotorSetPIDRef(m, j->homing.target);

        if (j->homing.phase_cnt > CC_HOME_TIMEOUT_TICKS)  // 单向超时: 挡块没找到, 不更新零点
        {
            HomingError();
            break;
        }
        // 堵转判据(宽限期后): 速度贴零 + 电流顶起, 连续满足 CC_HOME_STALL_TICKS
        if (j->homing.phase_cnt > CC_HOME_GRACE_TICKS &&
            fabsf(speed) < CC_HOME_STALL_SPEED && fabsf(current) > CC_HOME_STALL_CURRENT)
            j->homing.stall_cnt++;
        else
            j->homing.stall_cnt = 0;

        if (j->homing.stall_cnt >= CC_HOME_STALL_TICKS)
        {
            j->homing.theta_stop[j->homing.leg] = theta;
            LOGINFO("[cc] homing leg %c stop @%d (0.1deg)",
                    (int)(j->homing.leg == 0 ? 'A' : 'B'), (int)(theta * 10.0f));
            j->homing.leg++;
            j->homing.phase_cnt = 0;
            j->homing.stall_cnt = 0;
            if (j->homing.leg >= 2)
                j->homing.state = CC_HOME_S_BACK;
            else
                j->homing.target = theta;  // 换向: 从当前位起步, 下一拍斜坡反向
        }
        break;
    }
    case CC_HOME_S_BACK: {
        float mid = 0.5f * (j->homing.theta_stop[0] + j->homing.theta_stop[1]);
        j->homing.phase_cnt++;
        j->homing.target = mid;
        DJIMotorSetPIDRef(m, j->homing.target);
        if (fabsf(mid - theta) < CC_HOME_POS_TOL || j->homing.phase_cnt > CC_HOME_BACK_TICKS)
            HomingFinish();
        break;
    }
    default:  // DONE/ERROR/IDLE: 保持上一拍输出
        break;
    }
}

/**
 * @brief 找需标零的轴(homing.cfg.speed>0 且未标零), 无则 -1
 */
static int8_t HomingFindAxis(void)
{
    for (uint8_t i = 0; i < cc->motor_num; i++)
        if (cc->joint[i].homing.cfg.speed > 0.0f && !cc->joint[i].homing.homed) return (int8_t)i;
    return -1;
}

/**
 * @brief 堵转标零开始(组件内部, INIT 步0 入口): 压标定期钳位, 从当前位起步.
 */
static void HomingArm(uint8_t axis)
{
    CustomController_Joint_s *j = &cc->joint[axis];
    homing_axis = axis;
    HomingClampArm(j);
    j->homing.target = j->dji_motor->measure.total_angle;  // 从当前位起步
    j->homing.leg = 0;
    j->homing.phase_cnt = 0;
    j->homing.stall_cnt = 0;
    j->homing.state = CC_HOME_S_PUSH;
    LOGINFO("[cc] homing armed, axis %d", (int)axis);
}

/**
 * @brief 进入 CC_INIT 时: 有轴需标零 → 步0 HOMING, 否则直入步1 POSE
 */
static void InitArm(void)
{
    cc->init_cnt = 0;
    int8_t axis = HomingFindAxis();
    if (axis >= 0)
    {
        HomingArm((uint8_t)axis);
        cc->init_state = CC_INIT_S_HOMING;
    }
    else
    {
        cc->init_state = CC_INIT_S_POSE;
        LOGINFO("[cc] init: no axis to home, go pose");
    }
}

/**
 * @brief 初始化失败: Status=ERROR 粘滞 + 组件回写 ESTOP(致命错回写契约).
 *        标定失败时 HomingError 已恢复钳位并停轴; POSE 失败由 ESTOP 分支兜底停全轴.
 */
static void InitFail(void)
{
    cc->init_state = CC_INIT_S_ERROR;
    cmd->mode = CC_ESTOP;
    LOGERROR("[cc] init FAILED -> ESTOP");
}

#if CC_TEST_BENCH
/**
 * @brief 台架测试(每拍, CC_TEST_BENCH 门控): Ozone 写 CC_TestTrig=1 触发 ESTOP 下的堵转标零.
 *        武装: 清 homed 粘滞 + 使能该轴 + HomingArm(压标定钳位, 从当前位起步) —— 期间 mode 保持
 *        CC_ESTOP, 由 ESTOP 分支内钩子驱动 HomingStep(其余轴零力矩可手掰), robot 层经
 *        CustomControllerTestHomingBusy() 闭锁解锁; 运行中写 1 = 中止(恢复钳位+停轴);
 *        DONE/ERROR 自动收兵(钳位已由 HomingFinish/HomingError 恢复).
 *        与 INIT 清单除 homed 粘滞位外无共享状态; 删 CC_TEST_BENCH 定义即整体消失.
 */
static void TestBenchTick(void)
{
    if (test_home_busy &&
        (cc->joint[test_home_axis].homing.state == CC_HOME_S_DONE ||
         cc->joint[test_home_axis].homing.state == CC_HOME_S_ERROR))
    {
        uint8_t done = (cc->joint[test_home_axis].homing.state == CC_HOME_S_DONE);
        test_home_busy = 0;
        if (done)
            LOGINFO("[cc-test] homing done, axis %d q0=%d (0.01rad)", test_home_axis,
                    (int)(cc->joint[test_home_axis].q_zero * 100.0f));
        else
            LOGERROR("[cc-test] homing failed, axis %d (零点未更新, 钳位已恢复)", test_home_axis);
    }

    if (CC_TestTrig == 0) return;
    CC_TestTrig = 0;  // 消费触发, 防重复执行
    if (test_home_busy)  // 运行中再触发 = 中止
    {
        CustomController_Joint_s *j = &cc->joint[test_home_axis];
        HomingRestoreClamps(j);
        DJIMotorStop(j->dji_motor);
        j->homing.state = CC_HOME_S_IDLE;
        test_home_busy = 0;
        LOGINFO("[cc-test] homing abort");
        return;
    }
    if (test_home_axis < 0) test_home_axis = HomingFindAxis();  // config 判据同 InitArm(当前仅 J5)
    if (test_home_axis < 0 || cc->joint[test_home_axis].dji_motor == NULL)
    {
        LOGERROR("[cc-test] homing: config 无 DJI 标零轴, 触发无效");
        test_home_axis = -1;
        return;
    }
    CustomController_Joint_s *j = &cc->joint[test_home_axis];
    j->homing.homed = 0;  // 重测: 清 DONE 粘滞
    PIDClear(&j->dji_motor->motor_controller.speed_PID);
    PIDClear(&j->dji_motor->motor_controller.angle_PID);
    DJIMotorEnable(j->dji_motor);
    HomingArm((uint8_t)test_home_axis);
    test_home_busy = 1;
    LOGINFO("[cc-test] homing armed, axis %d (再写 CC_TestTrig=1 中止)", test_home_axis);
}

uint8_t CustomControllerTestHomingBusy(void)
{
    return test_home_busy;
}
#endif

/**
 * @brief 初始化清单步进(1kHz, 仅 CC_INIT 态调用):
 *        步0 HOMING: 标定轴跑堵转状态机, 其余轴锚定保持; 标完 → 进 POSE
 *        步1 POSE:   全轴位置环逼近 init_q(follow_rate 限速), 全轴到位 → DONE
 *                    (完成时命令层锚到位姿, 外层接管后从静止起步)
 *        新增准备工作(自检/模型校验等)在 HOMING 与 POSE 之间插步即可.
 */
static void InitStep(void)
{
    switch (cc->init_state)
    {
    case CC_INIT_S_HOMING: {
        // 其余轴锚定保持(标定轴由 HomingStep 驱动)
        for (uint8_t i = 0; i < cc->motor_num; i++)
        {
            if (i == homing_axis) continue;
            CustomController_Joint_s *j = &cc->joint[i];
            if (!JointOnline(j))
            {
                TorqueZero(j);
                continue;
            }
            float d = cmd->cmd_angle[i] - follow_ref[i];
            float step = j->follow_rate * 0.001f;
            LIMIT_MIN_MAX(d, -step, step);
            follow_ref[i] += d;
            j->tau_motor = 0.0f;
            if (j->dm_motor != NULL)
                DMMotorSetPIDRef(j->dm_motor, JointToMotor(i, follow_ref[i]));
            else
                DJIMotorSetPIDRef(j->dji_motor, JointToMotor(i, follow_ref[i]) * RAD_2_DEGREE);
        }
        HomingStep();  // 内部含掉线/超时→ERROR 处理
        if (cc->joint[homing_axis].homing.state == CC_HOME_S_DONE)
        {
            cc->init_state = CC_INIT_S_POSE;
            cc->init_cnt = 0;
        }
        else if (cc->joint[homing_axis].homing.state == CC_HOME_S_ERROR)
        {
            InitFail();
        }
        break;
    }
    case CC_INIT_S_POSE: {
        uint8_t arrived = 1;
        cc->init_cnt++;
        for (uint8_t i = 0; i < cc->motor_num; i++)
        {
            CustomController_Joint_s *j = &cc->joint[i];
            if (!JointOnline(j))
            {
                InitFail();
                return;
            }
            float target = j->init_q;
            if (j->q_max > j->q_min) LIMIT_MIN_MAX(target, j->q_min, j->q_max);  // 防占位限位外的配置
            float d = target - follow_ref[i];
            float step = j->follow_rate * 0.001f;
            LIMIT_MIN_MAX(d, -step, step);
            follow_ref[i] += d;
            j->tau_motor = 0.0f;
            if (j->dm_motor != NULL)
                DMMotorSetPIDRef(j->dm_motor, JointToMotor(i, follow_ref[i]));
            else
                DJIMotorSetPIDRef(j->dji_motor, JointToMotor(i, follow_ref[i]) * RAD_2_DEGREE);
            if (fabsf(j->q - target) > CC_INIT_POSE_TOL) arrived = 0;
        }
        if (cc->init_cnt > CC_INIT_POSE_TIMEOUT_TICKS)
            InitFail();
        else if (arrived)
        {
            for (uint8_t i = 0; i < cc->motor_num; i++) cmd->cmd_angle[i] = cc->joint[i].q;
            cc->init_state = CC_INIT_S_DONE;
            LOGINFO("[cc] init done at init pose");
        }
        break;
    }
    default:  // IDLE/DONE/ERROR: 保持上一拍输出
        break;
    }
}

CC_Init_Status_e CustomControllerInitStatus(void)
{
    return cc->init_state;
}

/**
 * @brief 主臂组件初始化: 按 motor_type 注册 DM/DJI 电机 + 拷贝关节档案
 */
CustomControllerInstance *CustomControllerInit(CustomController_Init_Config_s *config)
{
    CustomControllerInstance *instance = (CustomControllerInstance *)zmalloc(sizeof(CustomControllerInstance));
    instance->motor_num = config->motor_num;

    for (uint8_t i = 0; i < config->motor_num; i++)
    {
        CustomController_Joint_s *j = &instance->joint[i];
        CustomController_Joint_Init_s *ci = &config->joint[i];

        // 混合驱动分派: M3508 走 DJI 驱动, 其余走 DM
        if (ci->motor_config.motor_type == M3508)
            j->dji_motor = DJIMotorInit(&ci->motor_config);
        else
            j->dm_motor = DMMotorInit(&ci->motor_config);

        j->reduction = ci->reduction;
        j->q_min = ci->q_min;
        j->q_max = ci->q_max;
        j->q_zero = ci->q_zero;
        j->grav_q_offset = ci->grav_q_offset;
        j->grav_ff_scale = ci->grav_ff_scale;
        j->k_spring = ci->k_spring;
        j->k_damp = ci->k_damp;
        j->deadband = ci->deadband;
        j->tau_max = ci->tau_max;
        j->tau_step = ci->tau_step;
        j->follow_rate = ci->follow_rate;
        j->teach_damp = ci->teach_damp;
        j->init_q = ci->init_q;
        j->homing.cfg = ci->homing;  // 标定参数整体拷贝

        if (j->reduction == 0.0f) LOGERROR("[cc] joint[%d] reduction == 0!", i);
        if (j->q_max <= j->q_min) LOGINFO("[cc] joint[%d] q_max<=q_min, 行程限位未启用(未标零?)", i);
        if (j->homing.cfg.speed > 0.0f && j->dji_motor == NULL) LOGERROR("[cc] joint[%d] homing 仅支持 DJI 轴!", i);

#if CC_GRAVITY_COMP_ENABLE
        /* 前馈指针: DM 槽位直挂 N·m 的 grav_ff; DJI 槽位 final_output 是 raw 域, N·m 不可直挂,
         * 改挂 raw 域镜像 grav_ff_raw(GravityFeedforwardUpdate 单点换算, 镜像 TorqueApply DJI 数学).
         * DJI init 会拷贝 config 侧 ff 指针(config 未填=NULL), 此处后绑覆盖. */
        if (i < CTRL_NJ)
        {
            j->grav_sign = (j->reduction >= 0.0f ? 1.0f : -1.0f);  // 编码器方向; hold() 已含 CTRL_DIR/GEAR
            if (j->dm_motor != NULL)
            {
                j->dm_motor->motor_controller.current_feedforward_ptr = &j->grav_ff;  // DM init 不拷贝, 须后绑
                j->dm_motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;
            }
            else
            {
                j->dji_motor->motor_controller.current_feedforward_ptr = &j->grav_ff_raw;
                j->dji_motor->motor_settings.feedforward_flag |= CURRENT_FEEDFORWARD;
            }
        }
#endif
    }

    cc = instance;
    cmd = &instance->cmd;
    cmd->mode = CC_ESTOP;  // 上电默认急停, 拨杆仪式解锁
    return instance;
}

/**
 * @brief 主臂任务: 首调完成 DM 使能握手与 DJI 首帧锚定, 之后刷新反馈并按 mode 六态执行
 */
void CustomControllerTask(void)
{
    static uint8_t first_run = 1;
    if (first_run)
    {
        for (uint8_t i = 0; i < cc->motor_num; i++) EnableHandshake(i);
        first_run = 0;
    }

#if CC_TEST_BENCH
    TestBenchTick();  // 台架测试触发/收兵(仅门控内, CC_TestTrig 消费与 DONE/ERROR 监视)
#endif

    // 模式切换边界: 进 RUN 重置反馈力矩, 进 FOLLOW/RCPOS/INIT 速率参考重锚(防跳变)
    if (cmd->mode != last_mode)
    {
        if (cmd->mode == CC_RUN) FeedbackLawReset();
#if CC_TEST_BENCH
        if (cmd->mode == CC_RUN)  // 台架测试: 上电未跑 INIT 清单, 切 RUN 锚定当前位姿(命令层+速率参考)
        {
            for (uint8_t i = 0; i < cc->motor_num; i++)
            {
                cmd->cmd_angle[i] = cc->joint[i].q;
                follow_ref[i] = cc->joint[i].q;
            }
            LOGINFO("[cc-test] RUN entry: anchored at current q");
        }
#endif
        if (cmd->mode == CC_FOLLOW || cmd->mode == CC_RCPOS || cmd->mode == CC_INIT)
            for (uint8_t i = 0; i < cc->motor_num; i++) follow_ref[i] = cc->joint[i].q;
        // 进入 INIT: 武装清单(有轴需标零→步0, 否则直入步1)
        if (cmd->mode == CC_INIT) InitArm();
        // 离开 INIT 的中止路径(DOWN/遥控离线): 标定钳位恢复, 清单作废(重走仪式即重跑)
        if (last_mode == CC_INIT &&
            (cc->init_state == CC_INIT_S_HOMING || cc->init_state == CC_INIT_S_POSE))
        {
            if (cc->init_state == CC_INIT_S_HOMING)  // 仅此步 homing_axis 有效
            {
                CustomController_Joint_s *j = &cc->joint[homing_axis];
                if (j->homing.state == CC_HOME_S_PUSH || j->homing.state == CC_HOME_S_BACK)
                {
                    HomingRestoreClamps(j);
                    j->homing.state = CC_HOME_S_IDLE;
                }
            }
            cc->init_state = CC_INIT_S_IDLE;
            LOGINFO("[cc] init aborted");
        }
        last_mode = cmd->mode;
    }

    JointFeedbackUpdate();
#if CC_GRAVITY_COMP_ENABLE
    GravityFeedforwardUpdate();  // q 刷新后、下发前(先更新前馈再算 PID)
#endif

    switch (cmd->mode)
    {
    case CC_RUN: {
        uint8_t fresh = ForceFeedbackUpdate();
        for (uint8_t i = 0; i < cc->motor_num; i++)
        {
            CustomController_Joint_s *j = &cc->joint[i];
            float damp = fresh ? j->k_damp : j->teach_damp;  // 链路超时: 撤弹簧退化纯阻尼
            // 本式在关节域(机械方向); grav_ff 是编码器域(ptr 路径直挂) → ×σ 回机械方向, TorqueApply 再 /red
            float tau = j->grav_ff * j->grav_sign + fb_tau[i] - damp * j->omega;
            if (!JointOnline(j)) tau = 0.0f;
            if (!isfinite(tau)) tau = 0.0f;
            TorqueApply(i, tau);
        }
        break;
    }
    case CC_TEACH:
        for (uint8_t i = 0; i < cc->motor_num; i++)
        {
            CustomController_Joint_s *j = &cc->joint[i];
            // 同 RUN: 关节域公式, grav_ff(编码器域) ×σ 回机械方向
            float tau = j->grav_ff * j->grav_sign - j->teach_damp * j->omega;
            if (!JointOnline(j)) tau = 0.0f;
            if (!isfinite(tau)) tau = 0.0f;
            TorqueApply(i, tau);
        }
        break;
    case CC_FOLLOW:  // CC_RCPOS 同执行体: cmd_angle 源不同(链路帧 / 摇杆增量)
    case CC_RCPOS:
        for (uint8_t i = 0; i < cc->motor_num; i++)
        {
            CustomController_Joint_s *j = &cc->joint[i];
            if (!JointOnline(j))  // 离线关节零力矩, 发帧路径保持
            {
                TorqueZero(j);
                continue;
            }
            // 速率限幅逼近目标(RobotTask 1kHz, 步长=follow_rate×0.001)
            float d = cmd->cmd_angle[i] - follow_ref[i];
            float step = j->follow_rate * 0.001f;
            LIMIT_MIN_MAX(d, -step, step);
            follow_ref[i] += d;
            j->tau_motor = 0.0f;  // FOLLOW 实发力矩由驱动 PID 内部产生, 不经此处
            if (j->dm_motor != NULL)
            {
                DMMotorSetPIDRef(j->dm_motor, JointToMotor(i, follow_ref[i]));
            }
            else
            {
                DJIMotorSetPIDRef(j->dji_motor, JointToMotor(i, follow_ref[i]) * RAD_2_DEGREE);  // DJI 位置环 deg 域
                // SetPIDRef 同步算完级联: 前馈不过 PID 限幅, PID(MaxOut=16384)+前馈可越 C620 满幅,
                // 驱动层仅钳 GM6020 电流模式(M3508 无钳位), int16 强转前在此收口
                float out = j->dji_motor->motor_controller.final_output;
                LIMIT_MIN_MAX(out, -16384.0f, 16384.0f);
                j->dji_motor->motor_controller.final_output = out;
            }
        }
        break;
    case CC_INIT:  // 上电初始化清单: 步0 标零 → 步1 初始位姿 → DONE(交棒外层)
        InitStep();
        break;
    default:  // CC_ESTOP
        for (uint8_t i = 0; i < cc->motor_num; i++)
        {
            CustomController_Joint_s *j = &cc->joint[i];
#if CC_TEST_BENCH
            if (test_home_busy && (uint8_t)test_home_axis == i)
            {
                HomingStep();  // 台架测试: 标零轴在 ESTOP 下由状态机驱动(其余轴照常零力矩可手掰)
                continue;
            }
#endif
            if (j->dm_motor != NULL) DMMotorStop(j->dm_motor);  // 置 stop 位, 发送线程打包零力矩
            else DJIMotorStop(j->dji_motor);
            j->grav_ff = 0.0f;
            j->grav_ff_raw = 0.0f;  // 镜像同步清零: 防 ESTOP 内任何 SetPIDRef 路径(台架测试)注入陈旧前馈
            j->tau_motor = 0.0f;
        }
        break;
    }
}
