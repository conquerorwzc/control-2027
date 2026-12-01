#pragma once
typedef struct
{
    float command[4];       // vx、vy、wz、站高，单位 m/s、m/s、rad/s、m
    float gyro_rad_s[3];    // 车体系 x、y、z 角速度
    float gravity_b[3];     // 车体系单位重力，直立时 [0, 0, -1]
    float hip_delta_rad[4];// 四髋实际角减默认角，左前、左后、右前、右后
    float velocity_rad_s[6];// 左前、左后、左轮、右前、右后、右轮
} PolicyState;
#include <stdint.h>
#include "dji_motor.h"
#include "dmmotor.h"
#include "ins_task.h"
typedef enum
{
    LEFT = 0,
    RIGHT,
    LEG_COUNT,
} Chassis_Leg_Index_e;

typedef enum
{
    FRONT =0,
    REAR,
    JOINT_COUNT,
} Chassis_Hip_Index_e;

typedef struct
{

} Chassis_Mode_e;

typedef struct
{
    float vx_m_s;
    float vy_m_s;
    float wz_rad_s;
    float height_m;
    Chassis_Mode_e chassis_mode;
    // float offset_angle; // 底盘朝向相对云台朝向的偏角，单位：度
    // int chassis_speed_buff;//键鼠灵敏度？
    // uint16_t max_power;  // 经过超电策略处理后的底盘功率预算
    // uint8_t SuperCapBoost; // bit0：超电加速请求，bit1：UI 重新初始化触发
} Chassis_Ctrl_Cmd_s;



typedef struct
{
    Motor_Init_Config_s joint_motor_config[JOINT_COUNT];
    Motor_Init_Config_s wheel_motor_config;
} Leg_Init_Config_s;

typedef struct
{
    IMU_Init_Config_s imu_config;
    // TODO：远端 WIP 尚未定义 Chassis_Param_s，定义后接入 chassis_param。
    // Chassis_Param_s chassis_param;
    Leg_Init_Config_s leg_init_config[LEG_COUNT];
} Chassis_Init_Config_s;

typedef struct
{
    DMMotorInstance *joint_motor[JOINT_COUNT];
    DJIMotorInstance *wheel_motor;

    float joint_position_rad[JOINT_COUNT];
    float joint_velocity_rad_s[JOINT_COUNT];
    float wheel_speed_rad_s;
} LegInstance;

typedef struct
{
    Chassis_Ctrl_Cmd_s chassis_ctrl_cmd;
    LegInstance *leg[LEG_COUNT];
    // SuperCapInstance *super_cap;
    // SuperCapMode super_cap_mode;
} ChassisInstance;


ChassisInstance *ChassisInit(Chassis_Init_Config_s *config);
void ChassisTask(void);
