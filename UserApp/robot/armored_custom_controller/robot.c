//
// armored_custom_controller: 2027 自定义控制器(主臂) robot 层
//   ModeHandler    : 读遥控 -> 急停状态机 + 模式仲裁(UP=TEACH / MID=按从臂下行模式 / DOWN=ESTOP)
//   LinkRecvUpdate : 从臂帧 -> 命令层 cmd_angle(新鲜才覆盖)
//   CustomControllerTask     : 组件内执行使能握手/四态
//   CustomControllerLinkTick : 30Hz 上行本臂关节角
//

#include "robot.h"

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

static GPIOInstance *gpio_24V_R_EN;
static GPIO_Init_Config_s gpio_init_config_24v_r = {
    .GPIO_Pin = POWER_24V_R_Pin,
    .GPIOx = POWER_5V_GPIO_Port,
    .pin_state = GPIO_PIN_SET,
};

static GPIOInstance *gpio_24V_L_EN;
static GPIO_Init_Config_s gpio_init_config_24v_l = {
    .GPIO_Pin = POWER_24V_L_Pin,
    .GPIOx = POWER_5V_GPIO_Port,
    .pin_state = GPIO_PIN_SET,
};

static GPIOInstance *gpio_5V_EN;
static GPIO_Init_Config_s gpio_init_config_5v = {
    .GPIO_Pin = POWER_5V_Pin,
    .GPIOx = POWER_24V_R_GPIO_Port,
    .pin_state = GPIO_PIN_SET,
};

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
 * @brief 拨杆档位 → 目标模式: UP=TEACH, MID=按从臂下行模式(1→力反馈, 0/2→随动), 其余=ESTOP
 */
static CustomController_Mode_e SwitchWant(uint8_t sw)
{
    if (switch_is_up(sw)) return CC_TEACH;
    if (switch_is_mid(sw)) return (slave_mode == 1) ? CC_RUN : CC_FOLLOW;
    return CC_ESTOP;
}

/**
 * @brief 急停/模式状态机(输入侧): 写 mode.
 *        进入 ESTOP: 遥控离线 / 左开关 DOWN. ESTOP→工作态过解锁入口(锚定当前位置).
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

    if (cc_cmd->mode != CC_ESTOP)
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
        cc_cmd->mode = SwitchWant(sw);
        LOGINFO("[robot] engage -> mode %d", (int)cc_cmd->mode);
    }
}

void RobotInit()
{
    gpio_24V_R_EN = GPIORegister(&gpio_init_config_24v_r);
    GPIOSet(gpio_24V_R_EN);

    gpio_24V_L_EN = GPIORegister(&gpio_init_config_24v_l);
    GPIOSet(gpio_24V_L_EN);

    gpio_5V_EN = GPIORegister(&gpio_init_config_5v);
    GPIOSet(gpio_5V_EN);

    rc_data = RemoteControlInit(&huart5);

    cc = CustomControllerInit(&cc_init_config);  // 电机注册在组件内
    cc_cmd = &cc->cmd;
    if (!CustomControllerLinkInit(&CC_LINK_UART)) LOGERROR("[robot] custom_controller_link selftest FAIL");
    CustomControllerTwinStreamInit(cc);  // 默认关闭(与链路共用 USART1), 空实现
}

void RobotTask()
{
    ModeHandler();
    LinkRecvUpdate();

    CustomControllerTask();  // 首调完成 DM 使能握手; ESTOP 下零力矩

    // 30Hz 上行本臂关节角
    CustomControllerLink_Frame_s tx;
    for (uint8_t i = 0; i < cc->motor_num; i++) tx.q[i] = cc->joint[i].q;
    tx.aux = cc_cmd->gripper_user;
    CustomControllerLinkTick(&tx);

    CustomControllerTwinStreamTick();
}
