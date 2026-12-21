#pragma once

#include "board_protocol.h"

// 哨兵专用扩展：保留原 24 字节遥控数据，追加云台坐标系导航速度。
#pragma pack(1)
typedef struct {
    GimbalToChassis_s remote;
    float nav_vx;  // 前，m/s
    float nav_vy;  // 左，m/s
    float nav_wz;  // 逆时针，rad/s
    uint8_t nav_valid;
    uint8_t switch_left;
    uint8_t rc_online;
    uint8_t follow_disabled;  // 1 = 云台处于大 Yaw/折叠切换过程中，底盘暂停 FOLLOW
} SentryGimbalToChassis_s;
#pragma pack()

_Static_assert(sizeof(SentryGimbalToChassis_s) == 40, "SentryGimbalToChassis_s size");
