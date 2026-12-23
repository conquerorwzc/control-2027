#pragma once

#include <stdint.h>

// 双板 CAN 通信协议,云台板 <-> 底盘板,各 24 字节

#pragma pack(1)

typedef struct {
    int16_t vx_stick;
    int16_t vy_stick;
    int16_t wz_stick;  // 右摇杆水平轴；洞姿态下底盘直接用它旋转，导航档固定为 0
    int16_t dial;
    uint16_t gimbal_yaw_angle;  // 0-360 度
    uint8_t switch_right;
    uint8_t super_cap_boost;
    int16_t gimbal_yaw_rate_x100;  // 云台头部 Yaw 角速度，单位 0.01 rad/s，供底盘跟随前馈
    int16_t small_yaw_delta_x10;   // 小 Yaw 相对中位的偏角 δ，单位 0.1°；
                                   // 与 [8..9] 的大 Yaw 角相加才是"头部相对底盘"的真实朝向。
                                   // 旧云台固件不发这个字段时读到 0，底盘行为与原来一致。
    uint8_t big_yaw_lock_enable;  // [16]：1 = 锁大 Yaw，底盘正面跟随当前枪口；0 = 正常跟随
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
    int16_t chassis_yaw_rate;  // [12..13] 底盘实测自转角速度（与 wz 同单位、同号），
                               // 供云台大 Yaw 做小陀螺反向补偿；旧底盘不发时读到 0。
    int16_t chassis_vx_mm_s;   // [14..15] 云台系融合速度 vx，mm/s
    int16_t chassis_vy_mm_s;   // [16..17] 云台系融合速度 vy，mm/s
    int16_t chassis_wz_mrad_s; // [18..19] 融合角速度 wz，mrad/s
    uint8_t chassis_speed_valid; // [20] 1: 观测反馈有效，0: 无效或数据过期
    int16_t chassis_to_gimbal_yaw_x100; // [21..22] 底盘相对云台偏角，0.01°，逆时针为正
    uint8_t chassis_yaw_valid : 1;     // [23] bit0，相对角有效
    uint8_t passage_flag : 2;          // bit1..2，0 空闲，1 对齐中，2 航向到位
    uint8_t reserved_status : 5;
} ChassisToGimbal_s;

/* 云台 -> 底盘 的角度高速报文：独立 CAN ID，只带"头部相对底盘"的两个角度量，
 * 用更高频率单独发送，降低底盘算 offset_angle 时的延时。
 * 4 字节净荷 + 4 字节帧头尾 = 8 字节，正好一帧 CAN 发完。
 * 与主报文的关系：主报文里仍有旧的 gimbal_yaw_angle / small_yaw_delta_x10，
 * 高速报文掉线时底盘自动退回用主报文的字段。 */
typedef struct {
    uint16_t gimbal_yaw_angle_x10;  // 大 Yaw 关节角，0.0~360.0°，单位 0.1°
    int16_t small_yaw_delta_x10;    // 小 Yaw 相对中位的偏角，单位 0.1°，±180°
} GimbalAngleFast_s;

#pragma pack()

_Static_assert(sizeof(GimbalToChassis_s) == 24, "GimbalToChassis_s size");
_Static_assert(sizeof(ChassisToGimbal_s) == 24, "ChassisToGimbal_s size");
_Static_assert(sizeof(GimbalAngleFast_s) == 4, "GimbalAngleFast_s size");
