#pragma once

#include "dmmotor.h"
#include "ins_task.h"
// 大 Pitch 电机反馈坐标中的标定目标，单位 rad；须确认安装零位、方向和传动比。
#ifndef PI
#define PI 3.14159265358979f
#endif
// #define UP_ANGLE (-0.40f)
#define UP_ANGLE (0.10f)
#define DOWN_ANGLE (1.11562538f)

/* 小 Pitch 反馈源选择（诊断开关）
 * 0 = 原来的 IMU 闭环（角度量 PitchTotalAngle、速度量 Gyro[0]）
 * 1 = 用大小 Pitch 编码器线性叠加折算出一份"语义等于 IMU Pitch(deg) / Gyro[0](rad/s)"的反馈，
 *     命令、限位、VOFA、增益全部保持原样。用于隔离 IMU 漂移对机构的影响。
 * 极性不写死：小轴取 small_pitch_limit.direction，大轴由其与 gravity_config 共同决定。
 */
#define SMALL_PITCH_FEEDBACK_ENCODER 1
// 编码器角 → 关节角 的比例。DM-J4310 回传的就是输出侧角度，直连取 1.0；
// 若实测比例不是 1，用日志回归（tuning/analyze_burst_pitch.py 的 k）替换。
#define SMALL_PITCH_ENCODER_RATIO 1.0f
#define BIG_PITCH_ENCODER_RATIO 1.0f


// 硬限位状态。锁存标志只使用 AXIS_LIMIT_OK / AXIS_LIMIT_FAULT 两态；
// AXIS_LIMIT_RECOVERED 仅作为 ApplyAxisLimit() 的当周期返回值。
typedef enum {
    AXIS_LIMIT_OK = 0,     // 未达到硬限位；目标已按需夹紧
    AXIS_LIMIT_FAULT,      // 已达到硬限位，锁存零力矩
    AXIS_LIMIT_RECOVERED,  // 刚从硬限位恢复到软限位内
} AxisLimit_State_e;

// 单轴限位参数；不涉及电机/BSP 层定义。
typedef struct {
    float direction;   // 编码器 total_angle 增大时，指令域角度的变化方向，+1 同向、-1 反向
    float min_rad;     // 编码器软限位下限，单位 rad
    float max_rad;     // 编码器软限位上限，单位 rad
    float margin_rad;  // 超出软限位多少后判硬故障，单位 rad
} AxisLimit_Config_s;


typedef enum {
    GIMBAL_POWER_OFF = 0,  // 电机零输出，不代表承重机构保持当前位置
    GIMBAL_ON,
    GIMBAL_VISION
} Gimbal_Mode_e;

// 大 Pitch 用于改变枪口高度，不参与小 Pitch 的瞄准回中。
// 姿态相对地面定义，不能直接作为电机编码器目标值。
typedef enum {
    GIMBAL_BIG_PITCH_HORIZONTAL = 0,  // 相对地面 0°
    GIMBAL_BIG_PITCH_VERTICAL,        // 相对地面 90°
} Gimbal_Big_Pitch_Pose_e;

typedef struct {
    float yaw;                // 枪口绝对 Yaw 目标，单位 deg，多圈连续角
    float pitch;              // 枪口绝对 Pitch 目标，单位 deg
    float big_yaw;            // 大 Yaw 电机反馈坐标中的目标，单位 deg，多圈连续角；上游处理安装零偏
    float chassis_rotate_wz;  // 底盘旋转角速度前馈，使用前须与速度环反馈统一单位和方向
    Gimbal_Big_Pitch_Pose_e big_pitch_pose;  // 大 Pitch 目标姿态，不表示已经到位
    Gimbal_Mode_e gimbal_mode;
    uint8_t burst_feedforward_enabled;  // 连发指令有效期间置1，不代表已实际出弹
} Gimbal_Ctrl_Cmd_s;
/* 重力补偿极性定义
 *      o--------o---------Δ
 *     大pitch  小pitch    负载
 *     逆时针旋转 angle增加极性为正
 */
typedef struct {
    float big_pitch_scale_nm;    // 大轴近端重力矩系数，单位 N*m；不含小轴末端偏心项
    float small_pitch_scale_nm;  // 小轴末端重力矩系数，单位 N*m；同时作用于大轴

    float big_pitch_zero_rad;    // 两轴连线水平时的大轴电机反馈角，单位 rad
    float small_pitch_zero_rad;  // 大轴处于上述零位时，末端重心方向水平的小轴反馈角

    // 关节角到电机控制坐标的方向映射：正向直连为 1，反向直连为 -1。
    float big_pitch_direction;
    float small_pitch_direction;
} GravityFeedforward_Init_Config_s;

typedef struct {
    GravityFeedforward_Init_Config_s config;

    float big_pitch_feedforward;    // 最终大轴补偿力矩，单位 N*m，在速度 PID 后独立叠加
    float small_pitch_feedforward;  // 最终小轴补偿力矩，单位 N*m
} GravityFeedforwardInstance;

typedef struct {
    // 正值沿各关节物理抬升方向；经gravity_config方向映射及电机反向转换到PID坐标。
    float big_pitch_nm;
    float small_pitch_nm;
} BurstFeedforward_Init_Config_s;

// 一套 Pitch 角度环 PID：竖直档沿用 motor config 里的整定值，平放档使用 pitch_pid_horizontal。
// 速度环两档共用、不切换，所以这里只放角度环。
typedef struct {
    PID_Init_Config_s big_pitch_angle;
    PID_Init_Config_s small_pitch_angle;
} PitchPidSet_s;

typedef struct {
    Motor_Init_Config_s big_yaw_motor_config;      // DM-J4310
    Motor_Init_Config_s small_yaw_motor_config;    // DM-J4310
    Motor_Init_Config_s big_pitch_motor_config;    // DM-J4310
    Motor_Init_Config_s small_pitch_motor_config;  // DM-J4310
    PID_Init_Config_s Yaw_Follow_PID;
    IMU_Init_Config_s imu_init_config;  // IMU 安装在枪口/小 Pitch 上，用于绝对姿态反馈
    GravityFeedforward_Init_Config_s gravity_config;  // 串联双 Pitch 重力补偿配置
    BurstFeedforward_Init_Config_s burst_config;
    // 平放（水平）姿态用的 Pitch PID 组；竖直姿态沿用 motor config 里的整定值。
    // 全零表示未配置，GimbalInit 会退回竖直参数。
    PitchPidSet_s pitch_pid_horizontal;
} Gimbal_Init_Config_s;

typedef struct {
    Gimbal_Ctrl_Cmd_s gimbal_ctrl_cmd;
    DMMotorInstance* big_yaw_motor;
    DMMotorInstance* small_yaw_motor;
    DMMotorInstance* big_pitch_motor;
    DMMotorInstance* small_pitch_motor;
    PIDInstance yaw_follow;
    INS_t* gimbal_IMU_data;  // 枪口 IMU 数据；电机编码器用于关节相对角度和机械限位
    GravityFeedforwardInstance gravity_feedforward;
    BurstFeedforward_Init_Config_s burst_config;
    float big_pitch_burst_feedforward;    // PID坐标，N*m
    float small_pitch_burst_feedforward;  // PID坐标，N*m
    float big_pitch_total_feedforward;    // 重力+连发，供驱动读取
    float small_pitch_total_feedforward;
    // 小 Pitch 反馈量：由 GimbalTask 每周期刷新，供 OTHER_FEED 指针读取。
    // 平时逐周期镜像 IMU；连发档期间由大小 Pitch 编码器线性叠加并经 offset 变换得到，语义仍等于 IMU Pitch/Gyro[0]。
    float small_pitch_fb_deg;             // 语义 = PitchTotalAngle(deg)
    float small_pitch_fb_rps;             // 语义 = Gyro[0](rad/s)
    float small_pitch_enc_offset_deg;     // 编码器→IMU 映射偏置，切入连发时由 (IMU, 大小Pitch编码器) 反解
    float small_pitch_latch_imu_deg;      // 切入连发瞬间锁存的 IMU 角，供观测/复盘
    uint8_t small_pitch_encoder_mode;     // 1 = 连发档，反馈来自编码器；0 = IMU 闭环
    // 编码器限位参数与锁存标志；参数在 GimbalInit() 中按 gimbal.h 的宏初始化。
    AxisLimit_Config_s small_yaw_limit;
    AxisLimit_Config_s small_pitch_limit;
    AxisLimit_Config_s big_pitch_limit;
    AxisLimit_State_e small_yaw_hard_fault;
    AxisLimit_State_e small_pitch_hard_fault;
    AxisLimit_State_e big_pitch_hard_fault;
    // 两套 Pitch PID 与当前生效档位：0 = 竖直，1 = 平放，0xFF = 尚未应用。
    PitchPidSet_s pitch_pid_vertical;
    PitchPidSet_s pitch_pid_horizontal;
    uint8_t pitch_pid_mode;
} GimbalInstance;
/**
 * @brief 初始化云台,会被RobotInit()调用
 *
 */
GimbalInstance* GimbalInit(Gimbal_Init_Config_s* gimbal_init_config);

/**
 * @brief 云台任务
 *
 */
void GimbalTask(void);
