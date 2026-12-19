#pragma once

#include <stdint.h>

// 重装三板共用经典 CAN 标准帧。下列结构体只包含 CANComm 载荷，多字节字段按小端传输。
#define ARMORED_CHASSIS_TO_LAUNCHER_ID 0x210u
#define ARMORED_LAUNCHER_TO_CHASSIS_ID 0x211u
#define ARMORED_CHASSIS_TO_ARM_ID 0x212u
#define ARMORED_ARM_TO_CHASSIS_ID 0x213u

#define ARMORED_LAUNCHER_INPUT_PERIOD_MS 10.0f
#define ARMORED_LAUNCHER_FEEDBACK_PERIOD_MS 20.0f
#define ARMORED_ARM_INPUT_PERIOD_MS 10.0f
#define ARMORED_ARM_FEEDBACK_PERIOD_MS 33.0f

// 两条下行均转发 DBUS 原值。拨杆 1 上、3 中、2 下、0 无效，摇杆和拨轮已减中位，范围 ±660。
// 底盘在首帧前、遥控离线、拨杆非法或右拨杆下拉时将 all_stop 置 1，优先于档位选择。
// 从板在收到首条有效下行报文前或下行超时时自行全停。
#pragma pack(1)

// 底盘 -> 发射板
typedef struct
{
    uint8_t switch_left;  // 上选发射板，中选机械臂，下选底盘
    uint8_t switch_right; // 选中发射板时，上为发射准备，中为仅云台，下为全停
    uint8_t all_stop;     // 1 全停，0 按档位控制

    int16_t gimbal_yaw_cmd;   // 右摇杆横轴
    int16_t gimbal_pitch_cmd; // 右摇杆纵轴
    int16_t fire_stick;       // 左摇杆纵轴，发射准备时下拨单发，回中后可再次触发
    int16_t dial;             // 左拨轮，上拨进入自瞄，下拨退出

    uint16_t chassis_yaw_x10;  // 底盘 IMU 偏航角，0.1°，范围 [0°, 360°)
    int16_t chassis_pitch_x10; // 底盘 IMU 俯仰角，0.1°

    uint16_t shooter_42mm_heat;            // 0x0202，42 mm 当前热量
    uint16_t shooter_barrel_heat_limit;    // 0x0201，热量上限
    uint16_t shooter_barrel_cooling_value; // 0x0201，每秒基础冷却量
    uint16_t cooling_buff;                 // 0x0204，每秒额外冷却量
    uint16_t projectile_allowance_42mm;    // 0x0208，42 mm 允许发弹量（发）
    uint16_t initial_speed_x100;           // 0x0207，最近一发初速，0.01 m/s
} ArmoredChassisToLauncher_s;

// 发射板 -> 底盘
typedef struct
{
    uint16_t gimbal_yaw_x10;  // 云台实测偏航角，0.1°，范围 [0°, 360°)
    int16_t gimbal_pitch_x10; // 云台实测俯仰角，0.1°
    uint8_t gimbal_mode;      // 0 失能，1 手动，2 视觉
    uint8_t shoot_mode;       // 0 关闭，1 开启
    uint8_t friction_mode;    // 0 关闭，1 开启
    uint8_t load_mode;        // 0 停止，1 反转，2 单发，3 三发，4 连发
} ArmoredLauncherToChassis_s;

// 底盘 -> 机械臂
typedef struct
{
    uint8_t switch_left;  // 中档选中机械臂
    uint8_t switch_right; // 选中机械臂时，上选 J1~J4，中选 J5、J6 和夹爪，下为全停
    uint8_t all_stop;     // 1 全停，0 按档位控制
    int16_t rocker_l1;    // 左摇杆纵轴
    int16_t rocker_l_;    // 左摇杆横轴
    int16_t rocker_r1;    // 右摇杆纵轴
    int16_t rocker_r_;    // 右摇杆横轴
} ArmoredChassisToArm_s;

// 机械臂 -> 底盘
typedef struct
{
    float joint_angle[7]; // 依次为 J1~J6 和夹爪的实测关节角，rad，IEEE 754 单精度
    uint8_t grab_mode;    // 0 急停，1 运行
} ArmoredArmToChassis_s;

#pragma pack()

_Static_assert(sizeof(ArmoredChassisToLauncher_s) == 27, "ArmoredChassisToLauncher_s size");
_Static_assert(sizeof(ArmoredLauncherToChassis_s) == 8, "ArmoredLauncherToChassis_s size");
_Static_assert(sizeof(ArmoredChassisToArm_s) == 11, "ArmoredChassisToArm_s size");
_Static_assert(sizeof(ArmoredArmToChassis_s) == 29, "ArmoredArmToChassis_s size");
