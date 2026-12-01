#pragma once
#include <stdbool.h>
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
    float command[4];       // vx、vy、wz、站高，单位 m/s、m/s、rad/s、m
    float gyro_rad_s[3];    // 车体系 x、y、z 角速度
    float gravity_b[3];     // 车体系单位重力，直立时 [0, 0, -1]
    float hip_delta_rad[4];// 四髋实际角减默认角，左前、左后、右前、右后
    float velocity_rad_s[6];// 左前、左后、左轮、右前、右后、右轮
    float action[6];        // 最近一次成功推理的原始动作，供下一策略拍组帧
} PolicyState;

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
    bool actuators_enabled;
    float joint_target_rad[LEG_COUNT][JOINT_COUNT];
    float wheel_target_rad_s[LEG_COUNT];
    // float offset_angle; // 底盘朝向相对云台朝向的偏角，单位：度
    // int chassis_speed_buff;//键鼠灵敏度？
    // uint16_t max_power;  // 经过超电策略处理后的底盘功率预算
    // uint8_t SuperCapBoost; // bit0：超电加速请求，bit1：UI 重新初始化触发
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float first_m;
    float second_m;
    float virtual_second_m;
    float center_delta_rad;      // 标定姿态下前髋角减后髋角
    float min_leg_length_m;      // 腿长有效范围下限
    float max_leg_length_m;      // 腿长有效范围上限
} Leg_Param_s;

typedef struct
{
    Motor_Init_Config_s joint_motor_config[JOINT_COUNT];
    Motor_Init_Config_s wheel_motor_config;
    float joint_zero_rad[JOINT_COUNT];
} Leg_Init_Config_s;

typedef struct
{
    Leg_Param_s leg_param;
    IMU_Init_Config_s imu_config;
    Leg_Init_Config_s leg_init_config[LEG_COUNT];
    float wheel_target_limit_rad_s;
    float wheel_motor_deg_s_per_rad_s;
} Chassis_Init_Config_s;

typedef struct
{
    DMMotorInstance *joint_motor[JOINT_COUNT];
    DJIMotorInstance *wheel_motor;
    const Leg_Param_s *leg_param;
    float joint_angle_rad[JOINT_COUNT];
    float leg_length_m;
    float leg_angle_rad;
    bool geometry_valid;
} LegInstance;

typedef struct
{
    Chassis_Ctrl_Cmd_s chassis_ctrl_cmd;
    LegInstance leg[LEG_COUNT];
    // SuperCapInstance *super_cap;
    // SuperCapMode super_cap_mode;
} ChassisInstance;


ChassisInstance *ChassisInit(Chassis_Init_Config_s *config);
void ChassisTask(void);
