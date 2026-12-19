//
// armored_custom_controller: 2027 自定义控制器(主臂) robot 层
//   ModeHandler    : 读遥控 -> 急停状态机 + 模式仲裁(UP/MID=遥控位控两档 / DOWN=ESTOP)
//   CmdMap         : 摇杆增量 -> 命令层 cmd_angle(仅 RCPOS 写)
//   LinkRecvUpdate : 从臂帧 -> 命令层 cmd_angle(仅链路模式, 新鲜才覆盖)
//   CustomControllerTask     : 组件内执行使能握手/五态
//   CustomControllerLinkTick : 30Hz 上行本臂关节角
//

#include "robot.h"

#include "bsp_dwt.h"
#include "bsp_gpio.h"
#include "bsp_log.h"
#include "remote_control.h"

#include "custom_controller.h"
#include "custom_controller_link.h"
#include "custom_controller_twin_stream.h"
#include "robot_config.h"

static RC_ctrl_t *rc_data;

// 急停恢复条件: 本轮连接后见过 DOWN + 左开关不在 DOWN + 四轴回中
static uint8_t saw_down_after_connect = 0;

// 从臂下行模式字节(0键鼠/1力反馈/2半自动), 链路陈旧时保持旧值; 默认力反馈
static uint8_t slave_mode = 1;

// 主臂组件实例与命令入口
CustomControllerInstance *cc;
CustomController_Ctrl_Cmd_s *cc_cmd;

#if defined(STM32H723xx)
/* ===== MC-02 电源使能: PC13(24V_L)/PC14(24V_R)/PC15(5V), 仅 H7 ===== */
static GPIOInstance *gpio_24V_R_EN;
static GPIO_Init_Config_s gpio_init_config_24v_r = {
    .GPIO_Pin = POWER_24V_R_Pin,
    .GPIOx = POWER_24V_R_GPIO_Port,
    .pin_state = GPIO_PIN_SET,
};

static GPIOInstance *gpio_24V_L_EN;
static GPIO_Init_Config_s gpio_init_config_24v_l = {
    .GPIO_Pin = POWER_24V_L_Pin,
    .GPIOx = POWER_24V_L_GPIO_Port,
    .pin_state = GPIO_PIN_SET,
};

static GPIOInstance *gpio_5V_EN;
static GPIO_Init_Config_s gpio_init_config_5v = {
    .GPIO_Pin = POWER_5V_Pin,
    .GPIOx = POWER_5V_GPIO_Port,
    .pin_state = GPIO_PIN_SET,
};
#endif

/**
 * @brief 从臂帧 → 命令层: 新鲜才覆盖 cmd_angle(陈旧冻结, 组件侧退化纯阻尼/保持)
 */
static void LinkRecvUpdate(void)
{
    CustomControllerLink_Frame_s rx;
    if (!CustomControllerLinkSlaveData(&rx)) return;
    if (!CustomControllerLinkSlaveFresh()) return;
    for (uint8_t i = 0; i < cc->motor_num; i++)
        cc_cmd->cmd_angle[i] = rx.q[i];
    slave_mode = rx.aux;
}

/**
 * @brief 摇杆→单轴增量: raw 偏离回中 = 目标以 rate rad/s 移动, 钳位 [q_min,q_max]
 */
static float AxisStep(float target, int16_t raw, float rate, float q_min, float q_max, float dt)
{
    if (raw > -ROCKER_DEADZONE && raw < ROCKER_DEADZONE) return target;
    target += (float)raw / 660.0f * rate * dt;
    if (q_max > q_min) LIMIT_MIN_MAX(target, q_min, q_max);
    return target;
}

/**
 * @brief 遥控位控映射(仅 CC_RCPOS 调用): 上档驱动 J1~J3, 中档驱动 J4~J6, 各档右摇杆左右空闲
 */
static void CmdMap(void)
{
    static uint32_t cmd_dt_cnt = 0;
    float dt = DWT_GetDeltaT(&cmd_dt_cnt);
    if (dt > 0.05f) dt = 0.05f;  // 首调/长时间未进 RCPOS: 不允许 dt 放大步长

    uint8_t sw = rc_data->rc.switch_left;
    if (switch_is_up(sw))
    {
        cc_cmd->cmd_angle[0] = AxisStep(cc_cmd->cmd_angle[0], rc_data->rc.rocker_l1, CMD_RATE_0, cc->joint[0].q_min, cc->joint[0].q_max, dt);
        cc_cmd->cmd_angle[1] = AxisStep(cc_cmd->cmd_angle[1], rc_data->rc.rocker_l_, CMD_RATE_1, cc->joint[1].q_min, cc->joint[1].q_max, dt);
        cc_cmd->cmd_angle[2] = AxisStep(cc_cmd->cmd_angle[2], rc_data->rc.rocker_r1, CMD_RATE_2, cc->joint[2].q_min, cc->joint[2].q_max, dt);
    }
    else if (switch_is_mid(sw))
    {
        cc_cmd->cmd_angle[3] = AxisStep(cc_cmd->cmd_angle[3], rc_data->rc.rocker_l1, CMD_RATE_3, cc->joint[3].q_min, cc->joint[3].q_max, dt);
        cc_cmd->cmd_angle[4] = AxisStep(cc_cmd->cmd_angle[4], rc_data->rc.rocker_l_, CMD_RATE_4, cc->joint[4].q_min, cc->joint[4].q_max, dt);
        cc_cmd->cmd_angle[5] = AxisStep(cc_cmd->cmd_angle[5], rc_data->rc.rocker_r1, CMD_RATE_5, cc->joint[5].q_min, cc->joint[5].q_max, dt);
    }
}

/**
 * @brief 拨杆档位 → 目标模式. 基线: UP/MID=遥控位控两档(UP=J1~J3 / MID=J4~J6 摇杆增量), DOWN=ESTOP.
 *        台架门控内 UP=TEACH(12-14 晚临时恢复: 拟合 grav_ff_scale 已回填 config, 上档拖动手感验收
 *        纯重力补偿; teach_damp=0 → τ=grav_ff−0, 中档仍 J4~J6 位控); 删 robot.cmake CC_TEST_BENCH
 *        行即整体回双档位控. 拟合验收收尾后此分支应删回基线.
 */
static CustomController_Mode_e SwitchWant(uint8_t sw)
{
#if CC_TEST_BENCH
    if (switch_is_up(sw)) return CC_TEACH;   // 拟合参数手感验证档: τ = grav_ff×σ (teach_damp=0)
    if (switch_is_mid(sw)) return CC_RCPOS;  // J4~J6 摇杆位控
    return CC_ESTOP;
#else
    if (switch_is_up(sw) || switch_is_mid(sw)) return CC_RCPOS;
    return CC_ESTOP;
#endif
}

/**
 * @brief 急停/模式状态机(输入侧): 写 mode.
 *        进入 ESTOP: 遥控离线 / 左开关 DOWN. ESTOP→工作态过解锁入口(锚定当前位置), 直落档;
 *        12-13 拍板不走 CC_INIT 自动清单(标零/初始位姿), 回零走 CC_TestTrig 标志位(台架门控).
 *        工作态间直切(TEACH/RUN/FOLLOW), 组件内做状态重置.
 */
static void ModeHandler(void)
{
    if (!RemoteControlIsOnline())
    {
        if (cc_cmd->mode != CC_ESTOP) LOGINFO("[robot] rc offline -> ESTOP");
        cc_cmd->mode = CC_ESTOP;
        saw_down_after_connect = 0;  // 重连后必须重新"打下-拨上"
        return;
    }

    uint8_t sw = rc_data->rc.switch_left;
    if (switch_is_down(sw))
    {
        saw_down_after_connect = 1;
        if (cc_cmd->mode != CC_ESTOP) LOGINFO("[robot] sw DOWN -> ESTOP");
        cc_cmd->mode = CC_ESTOP;
        return;
    }

#if CC_TEST_BENCH
    if (CustomControllerTestHomingBusy())  // 台架标零测试运行中: 闭锁解锁, 强制 ESTOP
    {
        if (cc_cmd->mode != CC_ESTOP) LOGINFO("[robot] test homing busy -> hold ESTOP");
        cc_cmd->mode = CC_ESTOP;
        return;  // 测试结束后须重新"打下-拨上"解锁
    }
#endif

    if (cc_cmd->mode == CC_INIT)  // 初始化监视: 完成落目标档(失败时组件已回写 ESTOP)
    {
        if (CustomControllerInitStatus() == CC_INIT_S_DONE)
        {
            cc_cmd->mode = SwitchWant(sw);
            LOGINFO("[robot] init done -> mode %d", (int)cc_cmd->mode);
        }
        return;
    }

    if (cc_cmd->mode != CC_ESTOP)  // 工作态间直切(初始化态已被上分支拦截)
    {
        cc_cmd->mode = SwitchWant(sw);
        return;
    }

    // ESTOP: 检查恢复授权
    uint8_t centered =
        rc_data->rc.rocker_l1 > -ROCKER_DEADZONE && rc_data->rc.rocker_l1 < ROCKER_DEADZONE &&
        rc_data->rc.rocker_l_ > -ROCKER_DEADZONE && rc_data->rc.rocker_l_ < ROCKER_DEADZONE &&
        rc_data->rc.rocker_r1 > -ROCKER_DEADZONE && rc_data->rc.rocker_r1 < ROCKER_DEADZONE &&
        rc_data->rc.rocker_r_ > -ROCKER_DEADZONE && rc_data->rc.rocker_r_ < ROCKER_DEADZONE;
    if (saw_down_after_connect && centered)
    {
        CustomControllerEngageEntry();  // 锚定+清状态(先), 紧挨写模式(顺序不可反)
        // 12-13 拍板: 不走 CC_INIT 自动清单(上电不自动标零/不跑初始位姿), 解锁直落档;
        // 回零 = Ozone 写 CC_TestTrig=1 (ESTOP 下单轴堵转, 台架门控内).
        // CC_INIT 清单代码保留但无人写该模式; 要恢复自动初始化在此处改写 CC_INIT.
        cc_cmd->mode = SwitchWant(sw);
        LOGINFO("[robot] engage -> mode %d (no auto init)", (int)cc_cmd->mode);
    }
}

void RobotInit()
{
#ifdef STM32H723xx
    /* MC-02 专属电源使能(见文件头部说明): ioc 已初始化, 此处仅注册+置高保底 */
    gpio_24V_R_EN = GPIORegister(&gpio_init_config_24v_r);
    GPIOSet(gpio_24V_R_EN);

    gpio_24V_L_EN = GPIORegister(&gpio_init_config_24v_l);
    GPIOSet(gpio_24V_L_EN);

    gpio_5V_EN = GPIORegister(&gpio_init_config_5v);
    GPIOSet(gpio_5V_EN);
#endif

#ifdef STM32F407xx
    rc_data = RemoteControlInit(&huart3);  // C板 DBUS 口(板载反相器, 100000 8E1)
#elifdef STM32H723xx
    rc_data = RemoteControlInit(&huart5);  // MC-02
#endif

    cc = CustomControllerInit(&cc_init_config);  // 电机注册在组件内
    cc_cmd = &cc->cmd;
    if (!CustomControllerLinkInit(&CC_LINK_UART)) LOGERROR("[robot] custom_controller_link selftest FAIL");
    CustomControllerTwinStreamInit(cc);  // 默认关闭(与链路共用 USART1), 空实现
}

void RobotTask()
{
    ModeHandler();

    // 命令层写入口按模式互斥: 链路帧只写 RUN/FOLLOW, 摇杆只写 RCPOS
    if (cc_cmd->mode == CC_RUN || cc_cmd->mode == CC_FOLLOW)
        LinkRecvUpdate();
    else if (cc_cmd->mode == CC_RCPOS)
        CmdMap();

    CustomControllerTask();  // 首调完成 DM 使能握手; ESTOP 下零力矩

    // 30Hz 上行本臂关节角
    CustomControllerLink_Frame_s tx;
    for (uint8_t i = 0; i < cc->motor_num; i++) tx.q[i] = cc->joint[i].q;
    tx.aux = cc_cmd->gripper_user;
    CustomControllerLinkTick(&tx);

    CustomControllerTwinStreamTick();
}
