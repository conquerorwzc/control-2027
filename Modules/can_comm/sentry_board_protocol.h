#pragma once

#include "board_protocol.h"

#define SENTRY_FOLLOW_FLAG_DISABLED 0x01U
#define SENTRY_FOLLOW_FLAG_HORIZONTAL 0x02U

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
    union {
        uint8_t follow_flags;     // bit0 = 暂停 FOLLOW；bit1 = 水平稳定态，保持新的相对角
        uint8_t follow_disabled;  // 兼容原 0/1 写法，与 follow_flags 共用一个字节
    };
} SentryGimbalToChassis_s;
#pragma pack()

_Static_assert(sizeof(SentryGimbalToChassis_s) == 40, "SentryGimbalToChassis_s size");
