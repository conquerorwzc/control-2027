// 在主机运行实际底盘控制、DBUS、消息中心、CANComm 和 daemon。从板仅模拟通信端点。
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define LOGWARNING(...) ((void)0)
#define __get_PRIMASK() 0
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define LOGERROR(...) assert(0)
typedef int UART_HandleTypeDef;
static int huart5, huart7, hfdcan1, hfdcan2, hfdcan3;
static uint32_t tick;
static uint32_t HAL_GetTick(void) { return tick; }
static float DWT_GetDeltaT(uint32_t *last)
{
    *last = tick;
    return 0.001f;
}

// 经典 CAN 按标准帧 ID 立即投递，统计不含位填充和重发的线长。
typedef struct CANInstance CANInstance;
typedef struct
{
    int *can_handle;
    unsigned tx_id, rx_id;
    void *id;
    void (*can_module_callback)(CANInstance *);
} CAN_Init_Config_s;
struct CANInstance
{
    void *id;
    unsigned rx_id, rx_len, tx_len;
    uint8_t tx_buff[8], rx_buff[8];
    CAN_Init_Config_s config;
};
static CANInstance bus[4];
static unsigned count, frames[4], bits, drop_id;
static CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    assert(count < 4);
    CANInstance *node = &bus[count++];
    node->id = config->id;
    node->rx_id = config->rx_id;
    node->config = *config;
    return node;
}
static void CANSetDLC(CANInstance *node, unsigned len) { node->tx_len = len; }
static void CANTransmit(CANInstance *node, int timeout)
{
    (void)timeout;
    unsigned id = node->config.tx_id;
    assert(id >= 0x210 && id <= 0x213);
    // 按方案的四种分包长度逐帧核对，末帧不能补齐到 8 字节。
    static const unsigned kParts[] = {4, 2, 2, 5};
    static const unsigned kTailBytes[] = {7, 4, 7, 1};
    const unsigned index = id - 0x210;
    const bool last = ++frames[index] % kParts[index] == 0;
    assert(node->tx_len == (last ? kTailBytes[index] : 8));
    bits += 47 + 8 * node->tx_len;
    if (id == drop_id)
        return;
    for (unsigned i = 0; i < count; ++i)
    {
        CANInstance *peer = &bus[i];
        if (peer->rx_id != id)
            continue;
        peer->rx_len = node->tx_len;
        memcpy(peer->rx_buff, node->tx_buff, node->tx_len);
        peer->config.can_module_callback(peer);
    }
}

#include "daemon.c"
#include "crc8.c"
#include "can_comm.c"
#include "message_center.c"

typedef struct
{
    void (*module_callback)(void);
    int *usart_handle;
    unsigned recv_buff_size;
} USART_Init_Config_s;
typedef struct
{
    uint8_t recv_buff[18];
    unsigned recv_len;
    void (*receive)(void);
} USARTInstance;
static USARTInstance dbus;
static USARTInstance *USARTRegister(USART_Init_Config_s *cfg)
{
    assert(cfg->usart_handle == &huart5 && cfg->recv_buff_size == sizeof dbus.recv_buff);
    dbus.receive = cfg->module_callback;
    return &dbus;
}
static void USARTServiceInit(USARTInstance *port) { assert(port == &dbus); }
#include "remote_control.c"

// 只记录电机参考和使能状态，不模拟 PID 或机械运动。
typedef struct { float Kp, Ki, MaxOut; } PID_Init_Config_s, PIDInstance;
static void PIDClear(PIDInstance *pid) { (void)pid; }
#include "motor_def.h"
typedef struct
{
    Motor_Controller_s motor_controller;
    Motor_Type_e motor_type;
    Motor_Control_Setting_s motor_settings;
    Motor_Working_Type_e stop_flag;
    uint16_t tx_period_ms;
    CANInstance *motor_can_instance;
    DaemonInstance *daemon;
    struct
    {
        float total_angle, speed_aps, torque, velocity, real_current;
        int c610_error_code, state;
    } measure;
} DJIMotorInstance, DMMotorInstance;

static DJIMotorInstance motors[14];
static DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *cfg)
{
    static unsigned index;
    static CANInstance feedback = {.rx_len = 8};
    static DaemonInstance online = {.temp_count = 1};
    assert(index < 14);
    DJIMotorInstance *motor = &motors[index++];
    motor->motor_type = cfg->motor_type;
    motor->motor_controller.speed_PID = cfg->controller_param_init_config.speed_PID;
    motor->measure.state = 1;
    motor->motor_can_instance = &feedback;
    motor->daemon = &online;
    return motor;
}
static void DJIMotorStop(DJIMotorInstance *motor) { motor->stop_flag = MOTOR_STOP; }
static void DJIMotorEnable(DJIMotorInstance *motor) { motor->stop_flag = MOTOR_ENALBED; }
static void DJIMotorSetPIDRef(DJIMotorInstance *motor, float ref) { motor->motor_controller.pid_ref = ref; }
#define DMMotorInit DJIMotorInit
#define DMMotorStop DJIMotorStop
#define DMMotorEnable DJIMotorEnable
#define DMMotorSetRef DJIMotorSetPIDRef
#define DMMotorSetPIDRef DJIMotorSetPIDRef
#include "chassis.c"

#include "robot.h"
static referee_info_t referee;
referee_info_t *RefereeInit(UART_HandleTypeDef *port)
{
    assert(port == &huart7);
    return &referee;
}
typedef struct { int flag, offset_flag; float scale[3]; } IMU_Init_Config_s;
typedef struct { float Yaw, Pitch; } attitude_t;
static attitude_t attitude_input;
static void INS_Init(IMU_Init_Config_s *cfg)
{
    assert(cfg->flag && !cfg->offset_flag);
    for (int i = 0; i < 3; ++i)
        assert(cfg->scale[i] == 1.0f);
}
static int INS_GetAttitude(attitude_t *out)
{
    *out = attitude_input;
    return 1;
}
#include "robot.c"

// 固定 DBUS 样本，右横 -321、右纵 11、左横 -9、左纵 654、拨轮 -456。
// 左横在底盘死区内，转发给机械臂时仍应为 -9。
static void RemoteFrame(unsigned left, unsigned right, unsigned len)
{
    const uint8_t frame[18] = {191, 90, 224, 253, 28, 13 | (left << 6) | (right << 4), [16] = 56, [17] = 2};
    memcpy(dbus.recv_buff, frame, len);
    dbus.recv_len = len;
    dbus.receive();
}

static CANCommInstance *launcher, *arm;
static ArmoredChassisToLauncher_s *launcher_input;
static ArmoredChassisToArm_s *arm_input;

static void CheckBus(void)
{
    // 模拟对端独立给出规格值，防止把底盘配错的 ID 或长度同时用作期望值。
    CANComm_Init_Config_s launcher_cfg = {
        .can_config = {.tx_id = 0x211, .rx_id = 0x210}, .send_data_len = 8, .recv_data_len = 27, .daemon_count = 5};
    CANComm_Init_Config_s arm_cfg = {
        .can_config = {.tx_id = 0x213, .rx_id = 0x212}, .send_data_len = 29, .recv_data_len = 11, .daemon_count = 5};
    launcher = CANCommInit(&launcher_cfg);
    arm = CANCommInit(&arm_cfg);
    assert(bus[0].config.can_handle == &hfdcan1 && bus[1].config.can_handle == &hfdcan1);
    assert(!CANCommHasReceived(robot.launcher_comm) && !CANCommHasReceived(robot.arm_comm));
    assert(!CANCommHasReceived(launcher) && !CANCommHasReceived(arm));

    ArmoredLauncherToChassis_s lf = {.gimbal_pitch_x10 = -322, .load_mode = 4};
    ArmoredArmToChassis_s af = {.joint_angle = {1, 2, 3, 4, 5, 6, 7}, .grab_mode = 1};
    Subscriber_t *monitor = SubRegister(CHASSIS_CMD_TOPIC, sizeof(Chassis_Ctrl_Cmd_s));
    Chassis_Ctrl_Cmd_s cmd;
    RemoteFrame(2, 3, 6); // 短帧已带有合法拨杆位，不能解除首帧前全停。
    for (tick = 0; tick < 1000;)
    {
        ++tick;
        if (tick % 10 == 0)
            DaemonTask();
        if (tick % 14 == 0)
            RemoteFrame(2, 3, 18);
        if (tick % 20 == 0)
            CANCommSend(launcher, (uint8_t *)&lf);
        if (tick % 33 == 0)
            CANCommSend(arm, (uint8_t *)&af);
        RobotTask();
        assert(SubGetMessage(monitor, &cmd));
        assert(cmd.mode == (tick < 14 ? CHASSIS_OFF : CHASSIS_LIFT_GUIDE));
        assert(frames[0] == 4 * (tick / 10) && frames[2] == 2 * (tick / 10));
        if (tick == 10)
        {
            assert(CANCommHasReceived(launcher) && CANCommHasReceived(arm));
            launcher_input = CANCommGet(launcher);
            arm_input = CANCommGet(arm);
            assert(launcher_input->all_stop && arm_input->all_stop);
        }
    }
    assert(cmd.left == 0 && cmd.forward < 0 && cmd.dial < 0);
    assert(frames[1] == 100 && frames[3] == 150 && bits == 89470);
    assert(!memcmp(&lf, &robot.launcher_feedback, sizeof lf));
    assert(!memcmp(&af, &robot.arm_feedback, sizeof af));
    assert(launcher_input->dial == -456 && launcher_input->fire_stick == 654);
    assert(launcher_input->gimbal_yaw_cmd == -321 && launcher_input->gimbal_pitch_cmd == 11);
    assert(arm_input->rocker_l_ == -9 && arm_input->rocker_l1 == 654);
    assert(arm_input->rocker_r_ == -321 && arm_input->rocker_r1 == 11);
    printf("CAN1: %u bit/s, %.3f%% including 555000 bit/s for wheels\n", bits, (bits + 555000) / 10000.0);
}

static void SelectMode(unsigned left, unsigned right, ChassisMode mode, bool stop)
{
    RemoteFrame(left, right, 18);
    tick += 10;
    RobotTask();
    assert(robot.chassis_mode == mode);
    assert(launcher_input->switch_left == left && arm_input->switch_left == left);
    assert(launcher_input->switch_right == right && arm_input->switch_right == right);
    assert(launcher_input->all_stop == stop && arm_input->all_stop == stop);
    if (mode == CHASSIS_OFF)
        for (unsigned i = 0; i < 14; ++i)
            assert(motors[i].stop_flag == MOTOR_STOP);
}

static void CheckModes(void)
{
    ChassisInstance *chassis = &robot.chassis;
    assert(chassis->rotate_command != 0);
    SelectMode(3, 3, CHASSIS_HOLD, false);
    assert(chassis->side.motor[LEFT_3508]->stop_flag == MOTOR_STOP);
    // 提供持续触挡反馈，让组件自行完成回零并开始响应带杆输入。
    for (unsigned i = 0; i < CORNER_COUNT; ++i)
        chassis->lift.motor[i]->measure.torque = 1.0f;
    chassis->side.motor[LEFT_3508]->measure.real_current = 400;
    chassis->side.motor[RIGHT_3508]->measure.real_current = 400;
    for (unsigned i = 0; i < 120; ++i)
    {
        if (i % 14 == 0)
            RemoteFrame(2, 3, 18);
        ++tick;
        RobotTask();
    }
    assert(chassis->lift.reference_ready && chassis->side.zero_recorded[LEFT_3508]);
    const float lift = chassis->lift.ref_mm;
    const float guide = chassis->guide.target_deg;
    SelectMode(2, 1, CHASSIS_TRACTION, false);
    const float hook = chassis->side.offset_deg[LEFT_2006];
    const float traction = chassis->side.offset_deg[LEFT_3508];
    assert(lift < 0 && guide != 0 && hook != 0 && traction != 0);
    SelectMode(1, 1, CHASSIS_HOLD, false);
    SelectMode(3, 3, CHASSIS_HOLD, false);
    for (unsigned i = 0; i < CORNER_COUNT; ++i)
    {
        assert(chassis->wheel[i]->stop_flag == MOTOR_ENALBED && chassis->wheel[i]->motor_controller.pid_ref == 0);
        assert(chassis->lift.motor[i]->stop_flag == MOTOR_ENALBED);
    }
    assert(chassis->lift.ref_mm == lift && chassis->guide.target_deg == guide);
    assert(chassis->side.offset_deg[LEFT_2006] == hook && chassis->side.offset_deg[LEFT_3508] == traction);
    SelectMode(1, 2, CHASSIS_OFF, true);
    SelectMode(3, 1, CHASSIS_OFF, false);
    SelectMode(2, 1, CHASSIS_TRACTION, false);
    SelectMode(0, 1, CHASSIS_OFF, true);
    SelectMode(2, 3, CHASSIS_LIFT_GUIDE, false);
    SelectMode(2, 0, CHASSIS_OFF, true);
}

static void CheckLinks(void)
{
    SelectMode(2, 3, CHASSIS_LIFT_GUIDE, false);
    for (int i = 0; i < 10; ++i)
        DaemonTask();
    tick += 10;
    RobotTask();
    assert(!RemoteControlIsOnline() && robot.chassis_mode == CHASSIS_OFF);
    assert(launcher_input->all_stop && arm_input->all_stop);
    assert(!CANCommIsOnline(robot.launcher_comm) && !CANCommIsOnline(robot.arm_comm));

    // 反馈恢复时刷新各自的数据，单路在线不能把另一路标成在线。
    ArmoredLauncherToChassis_s lf = {.gimbal_pitch_x10 = 123};
    CANCommSend(launcher, (uint8_t *)&lf);
    SelectMode(3, 1, CHASSIS_OFF, false);
    assert(CANCommIsOnline(robot.launcher_comm) && !CANCommIsOnline(robot.arm_comm));
    assert(robot.launcher_feedback.gimbal_pitch_x10 == 123 && robot.arm_feedback.grab_mode == 1);
    ArmoredArmToChassis_s af = {.joint_angle = {-1}};
    CANCommSend(arm, (uint8_t *)&af);
    SelectMode(2, 1, CHASSIS_TRACTION, false);
    assert(CANCommIsOnline(robot.arm_comm) && robot.arm_feedback.joint_angle[0] == -1);

    // 分别丢弃一条下行，让对应接收端的 daemon 到期。另一条链路和底盘仍可工作。
    for (drop_id = 0x210; drop_id <= 0x212; drop_id += 2)
    {
        for (int i = 0; i < 6; ++i)
        {
            DaemonTask();
            RemoteFrame(2, 1, 18);
            tick += 10;
            RobotTask();
        }
        assert(CANCommIsOnline(launcher) == (drop_id != 0x210));
        assert(CANCommIsOnline(arm) == (drop_id != 0x212));
        assert(robot.chassis_mode == CHASSIS_TRACTION);
    }
    drop_id = 0;
    SelectMode(2, 1, CHASSIS_TRACTION, false);
    assert(CANCommIsOnline(launcher) && CANCommIsOnline(arm));
}

static void CheckSensors(void)
{
    referee.PowerHeatData.shooter_17mm_barrel_heat = 42;
    referee.PowerHeatData.shooter_42mm_barrel_heat = 173;
    referee.GameRobotState.shooter_barrel_heat_limit = 400;
    referee.GameRobotState.shooter_barrel_cooling_value = 61;
    referee.Buff.cooling_buff = 261;
    referee.ProjectileAllowance.projectile_allowance_42mm = 22;
    referee.ShootData.initial_speed = 15.276f;
    attitude_input = (attitude_t){-90.0f, -12.36f};
    SelectMode(1, 3, CHASSIS_HOLD, false);
    assert(launcher_input->chassis_yaw_x10 == 2700 && launcher_input->chassis_pitch_x10 == -124);
    assert(launcher_input->shooter_42mm_heat == 173 && launcher_input->shooter_barrel_heat_limit == 400);
    assert(launcher_input->shooter_barrel_cooling_value == 61 && launcher_input->cooling_buff == 261);
    assert(launcher_input->projectile_allowance_42mm == 22 && launcher_input->initial_speed_x100 == 1528);
    referee.ProjectileAllowance.projectile_allowance_42mm = 0;
    attitude_input = (attitude_t){-0.04f, 12.36f};
    SelectMode(1, 3, CHASSIS_HOLD, false);
    assert(!launcher_input->projectile_allowance_42mm);
    assert(launcher_input->chassis_yaw_x10 == 0 && launcher_input->chassis_pitch_x10 == 124);
}

int main(void)
{
    RobotInit();
    CheckBus();
    CheckModes();
    CheckLinks();
    CheckSensors();
    return 0;
}
