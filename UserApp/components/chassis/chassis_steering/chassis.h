//
// 由 yang6 创建于 2025/11/17.
//
/**
 * @file    chassis.h
 * @author  YZC
 * @author  注释与修改：SRM-Control 2026
 * @date    2026/1/1
 * @copyright Copyright (c) SHU SRM 2026 all rights reserved
 * @brief   舵轮底盘模块（对外仅暴露 ChassisInit / ChassisTask）
 */
#pragma once

#include <stdint.h>

#include "dji_motor.h"
#include "general_def.h"
#ifdef CHASSIS_STEERING_HKUST
#include "super_cap_HKUST.h"
#else
#include "super_cap.h"
#endif

#define DEG2R(x) ((x) * PI / 180.0f)

/**
 * @brief 所有轮组/舵向数组统一使用的四个舵轮模块顺序。
 *
 * 该顺序需要和 robot_config.h 保持一致：
 * LF -> LB -> RB -> RF.
 */
typedef enum
{
    LF = 0,
    LB,
    RB,
    RF,
    WHEEL_COUNT,
} Chassis_Wheel_Index_e;

#define MAX_WHEEL_SPEED 40000.0f

typedef enum
{
    CHASSIS_POWER_OFF = 0,   // 停止轮电机和舵电机输出
    CHASSIS_ROTATE,          // 小陀螺模式，同时保留平移控制
    CHASSIS_FOLLOW,          // 跟随云台零位
    CHASSIS_FOLLOW_DIAGONAL, // 跟随云台并保持 45 度底盘偏置
    CHASSIS_FREE,            // 平移与自转由上层给定，跳过跟随 PID
    CHASSIS_RUDDER_CALIB,    // 舵电机失能，四轮使用 vy 作为正向速度参考
} Chassis_Mode_e;

#pragma pack(1)
typedef struct
{
    float vx; // 当前枪口坐标系下的平移速度，向右为正
    float vy; // 向前为正；两种模式均朝小 Yaw 当前枪口方向
    float wz; // 偏航角速度指令，跟随 PID 会在此基础上叠加反馈
    Chassis_Mode_e chassis_mode;
    float offset_angle; // 底盘相对所选平移正向的偏角，顺时针为正，单位：度
    float small_yaw_offset_angle; // 仅由小 Yaw 偏角给出的平移正朝向，deg，顺时针为正；
                                  // 小陀螺时用它当平移正向（大 Yaw 在自转中绕线，不适合做参考）
    uint8_t big_yaw_lock_enable; // 锁定模式下正面跟随当前枪口，不自动选正反面
    int chassis_speed_buff;
    uint16_t max_power;  // 经过超电策略处理后的底盘功率预算
    uint8_t SuperCapBoost; // bit0：超电加速请求，bit1：UI 重新初始化触发
} Chassis_Ctrl_Cmd_s;
#pragma pack()

typedef enum
{
    SAFETY_MODE = 0,      // 电容电压过低，底盘保持保守输出
    PASSIVE_MODE,         // 常规模式，使用裁判系统功率限制
    ACTIVE_MODE,          // 主动使用超级电容能量
    CHARGING_MODE,        // 降低底盘功率以恢复电容电压
    FORCED_CHARGING_MODE, // 电容接近低压阈值时进一步降额
} SuperCapMode;

typedef struct
{
    float k0;
    float k1;
    float k2;
    float k3;
    float k4;
    float k5;
} Power_Param_3508_s;

typedef struct
{
    float k0;
    float k1;
    float k2;
    float k3;
    float k4;
    float k5;
} Power_Param_6020_s;

typedef struct
{
    float wheel_base;             // 纵向轴距，单位：mm
    float track_width;            // 横向轮距，单位：mm
    float center_gimbal_offset_x; // 云台中心相对底盘中心的 x 轴偏移，单位：mm
    float center_gimbal_offset_y; // 云台中心相对底盘中心的 y 轴偏移，单位：mm
    float wheel_radius;
    float wheel_reduction_ratio;
    Power_Param_3508_s power_param; // 3508 轮电机功率模型参数
    Power_Param_6020_s power_param_6020;
    uint16_t rudder_motor_offset[WHEEL_COUNT]; // 6020 舵电机零位编码器偏移
} Chassis_Param_s;

/**
 * @brief 底盘初始化配置。
 *
 * @note 超级电容是可选外设：只有当 `super_cap_config.can_config.can_handle` 非空时才会注册。
 *       台架调试(无超电)把该字段留空即可，底盘会退化为"固定的裁判系统功率上限"，
 *       既不注册 CAN 实例，也不把超电帧挂到总线上。
 */
typedef struct
{
    /* 裁判系统无有效功率值时的兜底功率(W)；0 表示使用组件默认的 80W。 */
    uint16_t power_limit;
    Chassis_Param_s chassis_param;
    Motor_Init_Config_s rudder_motor_config[WHEEL_COUNT];
    Motor_Init_Config_s wheel_motor_config[WHEEL_COUNT];
    Motor_Init_Config_s yaw_motor_config;
    PID_Init_Config_s rudder_angle_pid_config;
    PID_Init_Config_s rudder_speed_pid_config;
    PID_Init_Config_s driver_speed_pid_config;
    PID_Init_Config_s follow_pid;
    PID_Init_Config_s planar_motion_pid_config;
    PID_Init_Config_s rotate_pid_config;
    SuperCap_Init_Config_s super_cap_config;
    uint8_t rudder_only; // 台架验舵向时，轮电机执行零速闭环
} Chassis_Init_Config_s;

/* ==========================================================================================
 *  坐标系约定 (解算与 robot 层共用, 推导过程见 chassis.c 里 kSteerPos 上方的注释)
 *
 *      +x = 向右平移        +y = 前进(车头方向)        +wz = 顺时针旋转(俯视)
 *
 *  @attention 这不是数学上常见的右手系(那套是 +x 前 / +y 左 / 逆时针为正),
 *             是本车按队伍习惯固定下来的约定。改任何解算公式前先读 chassis.c 里
 *             "坐标系与轮组位置约定" 那一段, 并按 v_i·r_i = 0 重新核对四个轮子。
 *
 *  @attention 舵机零偏必须在【舵轮指向机械正前方】的位置标定: 解算给出的舵角
 *             以正前方为 0°。若零偏标在"指向右侧"之类的位置, 整车会整体偏 90°,
 *             表现为"推前进却横向平移"。
 *
 *  @attention 舵机 total_angle 必须随顺时针增大。原始编码器随逆时针增大时，
 *             将该舵机的 feedback_reverse_flag 设为 FEEDBACK_DIRECTION_REVERSE。
 *             零偏始终填写机械正前方的原始编码器读数。
 * ========================================================================================== */

typedef struct
{
    Chassis_Ctrl_Cmd_s chassis_ctrl_cmd;
    DJIMotorInstance *wheel_motor[WHEEL_COUNT];
    DJIMotorInstance *rudder_motor[WHEEL_COUNT];
    uint16_t rudder_offset[WHEEL_COUNT];
    SuperCapInstance *super_cap; // 未配置超电时为 NULL
    SuperCapMode super_cap_mode;
    uint8_t rudder_only;
} ChassisInstance;

/* ==========================================================================================
 *  对外接口
 *
 *  只暴露 ChassisInit() / ChassisTask()：超电状态机、功率限制、舵角门控、状态记录与
 *  故障处理全部在 chassis.c 内部完成，robot 层不需要轮询任何状态。
 * ========================================================================================== */

/**
 * @brief 初始化舵轮底盘电机、跟随 PID、裁判系统指针和超电模块。
 *
 * @note 超电未配置(`super_cap_config.can_config.can_handle == NULL`)时跳过注册；
 *       四个 GM6020 的零偏必须全部非 0，且收到有效反馈后才会使能底盘。
 *       裁判系统无有效功率值时使用 power_limit，power_limit 为 0 时用默认 80W。
 *
 * @return 底盘运行时实例；内存分配失败时返回 NULL。
 */
ChassisInstance *ChassisInit(Chassis_Init_Config_s *chassis_init_config);

/**
 * @brief 周期性底盘控制入口，需要在 ChassisInit() 之后调用。
 *
 * @note 超电状态机、功率限制、舵角门控、状态记录与故障处理均在组件内部完成；
 *       状态日志周期 1s，robot 层无需轮询任何状态。
 */
void ChassisTask(void);

/* 四轮正解出的底盘自转角速度，与 wz 同单位、同号（正 = 顺时针）。
 * 定义在 chassis.c；双板通信里要上报给云台，做大 Yaw 的小陀螺反向补偿。 */
extern float FK_Wz;
