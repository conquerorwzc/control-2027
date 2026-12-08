#ifndef DMMOTOR_H
#define DMMOTOR_H
#include <stdint.h>

#include "bsp_can.h"
#include "controller.h"
#include "daemon.h"
#include "motor_def.h"

#define DM_MOTOR_CNT 6

#define DM_P_MIN_J4310 (-12.5f)
#define DM_P_MAX_J4310 12.5f
#define DM_V_MIN_J4310 (-30.0f)  // J4310 30.0f J8009P 45.0f
#define DM_V_MAX_J4310 30.0f
#define DM_T_MIN_J4310 (-10.0f)  // J4310 10.0f J8009P 54.0f
#define DM_T_MAX_J4310 10.0f

#define DM_P_MIN_H6215 (-12.0f)
#define DM_P_MAX_H6215 12.0f
#define DM_V_MIN_H6215 (-45.0f)  // J4310 30.0f J8009P 45.0f
#define DM_V_MAX_H6215 45.0f
#define DM_T_MIN_H6215 (-18.0f)  // J4310 10.0f J8009P 54.0f
#define DM_T_MAX_H6215 18.0f

#define DM_P_MIN_J8009P (-12.5f)
#define DM_P_MAX_J8009P 12.5f
#define DM_V_MIN_J8009P (-45.0f)  // J4310 30.0f J8009P 45.0f
#define DM_V_MAX_J8009P 45.0f
#define DM_T_MIN_J8009P (-54.0f)  // J4310 10.0f J8009P 54.0f
#define DM_T_MAX_J8009P 54.0f

#define DM_P_MIN_J4340 (-12.5f)
#define DM_P_MAX_J4340 12.5f
#define DM_V_MIN_J4340 (-10.0f)
#define DM_V_MAX_J4340 10.0f
#define DM_T_MIN_J4340 (-28.0f)
#define DM_T_MAX_J4340 28.0f

// MIT 反馈字节 0 的高四位。枚举保持单字节存储，方便调试器显示状态名。
typedef enum __attribute__((packed)) {
    DM_STATE_DISABLED = 0x0,                     // 失能
    DM_STATE_ENABLED = 0x1,                      // 使能
    DM_STATE_MOTOR_NOT_RECOGNIZED = 0x2,         // 电机未识别
    DM_STATE_OUTPUT_SHAFT_NOT_RECOGNIZED = 0x3,  // 输出轴未识别
    DM_STATE_UNDEFINED_0X4 = 0x4,
    DM_STATE_ENCODER_READ_ERROR_0X5 = 0x5,       // 读取编码器错误
    DM_STATE_UNDEFINED_0X6 = 0x6,
    DM_STATE_ENCODER_READ_ERROR_0X7 = 0x7,       // 读取编码器错误
    DM_STATE_OVERVOLTAGE = 0x8,                  // 过压
    DM_STATE_UNDERVOLTAGE = 0x9,                 // 欠压
    DM_STATE_OVERCURRENT = 0xA,                  // 过流
    DM_STATE_MOS_OVERTEMPERATURE = 0xB,          // MOS 过温
    DM_STATE_WINDING_OVERTEMPERATURE = 0xC,      // 电机线圈过温
    DM_STATE_COMM_LOST = 0xD,                    // 通讯丢失
    DM_STATE_OVERLOAD = 0xE,                     // 过载
    DM_STATE_UNDEFINED_0XF = 0xF,
} DMMotor_State_e;

typedef struct {
    uint8_t id;
    volatile DMMotor_State_e state;
    float velocity;
    float last_position;
    float position;
    float torque;
    float T_Mos;
    float T_Rotor;
    float total_angle;    // 总角度,注意方向
    int32_t total_round;  // 总跳变次数,注意方向
} DM_Motor_Measure_s;

typedef struct {
    uint16_t position_des;
    uint16_t velocity_des;
    uint16_t torque_des;
    uint16_t Kp;
    uint16_t Kd;
} DM_Motor_Send_s;

typedef struct {
    DM_Motor_Measure_s measure;
    Motor_Control_Setting_s motor_settings;
    Motor_Controller_s motor_controller;

    CANInstance* motor_can_instance;
    Motor_Type_e motor_type;
    volatile Motor_Working_Type_e stop_flag;

    DaemonInstance* daemon;
    uint32_t feed_cnt;
    volatile float dt;
} DMMotorInstance;

typedef enum {
    DM_CMD_MOTOR_MODE = 0xfc,     // 使能,会响应指令
    DM_CMD_RESET_MODE = 0xfd,     // 停止
    DM_CMD_ZERO_POSITION = 0xfe,  // 将当前的位置设置为编码器零位
    DM_CMD_CLEAR_ERROR = 0xfb     // 清除电机过热错误
} DMMotor_Mode_e;

// MIT 映射为 [-max, +max]，三个上限均应与驱动器寄存器一致。
typedef struct {
    float position_max;  // rad
    float velocity_max;  // rad/s
    float torque_max;    // N·m
} DMMotor_MIT_Limits_s;

DMMotorInstance* DMMotorInit(Motor_Init_Config_s* config);

// 使用每台电机的实际映射量程。limits 为 NULL 时使用型号预设。
// 仅在你确认使用了上位机修改了电机原厂TMAX等参数时才使用这个初始化函数
// 无型号预设且未传入 limits 时，初始化返回 NULL。
DMMotorInstance* DMMotorInitWithLimits(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits);

// 初始化时直接发送失能帧，显式请求使能后才发送使能帧。limits 为 NULL 时使用型号预设。
DMMotorInstance* DMMotorInitStopped(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits);

void DMMotorSetRef(DMMotorInstance* motor, float ref);

void DMMotorOuterLoop(DMMotorInstance* motor, Closeloop_Type_e closeloop_type);

void DMMotorEnable(DMMotorInstance* motor);

void DMMotorStop(DMMotorInstance* motor);

// 仅在 RobotInit() 中、DMMotorTaskInit() 之前调用。发送置零帧后忙等 300 ms。
void DMMotorCaliEncoder(DMMotorInstance* motor);

void DMMotorSetPIDRef(DMMotorInstance* motor, float pid_ref);

void DMMotorTask(void const* argument);

void DMMotorTaskInit(void);
#endif  // !DMMOTOR
