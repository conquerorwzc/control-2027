#pragma once

#include "board_protocol.h"

typedef enum
{
    SENTRY_FOLLOW_FLAG_NONE = 0,
    SENTRY_FOLLOW_FLAG_DISABLED = 1u << 0,
    SENTRY_FOLLOW_FLAG_HORIZONTAL = 1u << 1,
    // 进入过洞时由底盘 FOLLOW 对齐到过洞的大 Yaw 关节角。
    SENTRY_FOLLOW_FLAG_ALIGN = 1u << 2,
    // 云台使能后等待大/小 Pitch 回位完成，期间底盘不进入 FOLLOW。
    SENTRY_FOLLOW_FLAG_WAIT_PITCH = 1u << 3,
    // 重新使能或过洞失败复位时，底盘强制 FOLLOW 回普通大 Yaw 对齐角。
    SENTRY_FOLLOW_FLAG_RECENTER = 1u << 4,
} SentryFollowFlag_e;

// 水平过洞折叠的大 Yaw 关节目标（rad），按就近 2π 等价角对齐，供底盘 FOLLOW 预对齐与云台关节闭环共用。
static const float kSentryHorizontalBigYawRad = -2.35204216f;
// 竖直档底盘 FOLLOW 对齐时的大 Yaw 关节目标，deg（0~360 归一化值）。
// 实测 total_angle = -0.20 rad，归一化后约 348.5408°。
static const float kSentryYawAlignAngleDeg =279.0f;

// 哨兵专用扩展：遥控数据、云台系导航速度与过洞航向请求。
#pragma pack(1)
typedef struct {
    GimbalToChassis_s remote;  // reserved[0] 透传导航帧头 seq，重复帧不重复累加 yaw_delta
    float nav_vx;  // 前，m/s
    float nav_vy;  // 左，m/s
    float nav_wz;  // 逆时针，rad/s
    uint8_t nav_valid;
    uint8_t switch_left;
    uint8_t rc_online;
    union {
        uint8_t follow_flags;     // bit0 = 暂停 FOLLOW；bit1 = 水平稳定态；bit2 = 水平对齐；bit3 = 等待 Pitch；bit4 = 大 Yaw 回中
        uint8_t follow_disabled;  // 兼容原 0/1 写法，与 follow_flags 共用一个字节
    };
    uint8_t passage_flag;  // 0=普通/释放，1=增量对齐，2=保持航向
    float passage_yaw_delta;  // flag=1 时为剩余有符号角差，rad，逆时针为正
} SentryGimbalToChassis_s;
#pragma pack()

_Static_assert(sizeof(SentryGimbalToChassis_s) == 45, "SentryGimbalToChassis_s size");
