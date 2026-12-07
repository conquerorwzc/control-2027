#pragma once

#include <stdint.h>

// 双板 CAN 通信协议,云台板 <-> 底盘板,各 24 字节

#pragma pack(1)

typedef struct {
    int16_t vx_stick;
    int16_t vy_stick;
    int16_t wz_stick;
    int16_t dial;
    uint16_t gimbal_yaw_angle;  // 0-360 度
    uint8_t switch_right;
    uint8_t super_cap_boost;
    int16_t gimbal_yaw_rate_x100;  // 云台头部 Yaw 角速度，单位 0.01 rad/s，供底盘跟随前馈
    int16_t small_yaw_delta_x10;   // 小 Yaw 相对中位的偏角 δ，单位 0.1°；
                                   // 与 [8..9] 的大 Yaw 角相加才是"头部相对底盘"的真实朝向。
                                   // 旧云台固件不发这个字段时读到 0，底盘行为与原来一致。
    uint8_t big_yaw_lock_enable;  // [16]：1 = 锁大 Yaw，底盘仅跟随小 Yaw 中位；0 = 正常跟随
    uint8_t reserved[7];
} GimbalToChassis_s;

typedef struct {
    uint16_t chassis_power_limit;
    uint16_t buffer_energy;
    uint16_t shooter_heat;
    uint16_t heat_limit;
    uint16_t super_cap_voltage_x100;  // cap_v * 100
    uint8_t robot_id;
    uint8_t super_cap_mode;
    uint8_t reserved[12];
} ChassisToGimbal_s;

#pragma pack()

_Static_assert(sizeof(GimbalToChassis_s) == 24, "GimbalToChassis_s size");
_Static_assert(sizeof(ChassisToGimbal_s) == 24, "ChassisToGimbal_s size");
