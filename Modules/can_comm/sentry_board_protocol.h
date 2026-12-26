#pragma once

#include "board_protocol.h"

typedef enum
{
    SENTRY_FOLLOW_FLAG_NONE = 0,
    SENTRY_FOLLOW_FLAG_DISABLED = 1u << 0,
    SENTRY_FOLLOW_FLAG_HORIZONTAL = 1u << 1,
    // 进入水平折叠时由底盘 FOLLOW 对齐到标定的大 Yaw 关节角。
    SENTRY_FOLLOW_FLAG_ALIGN = 1u << 2,
    // 云台使能后等待大/小 Pitch 回位完成，期间底盘不进入 FOLLOW。
    SENTRY_FOLLOW_FLAG_WAIT_PITCH = 1u << 3,
    // 重新使能后 Pitch 已回位、但大 Yaw 尚未对齐 YAW_ALIGN_ANGLE，底盘强制 FOLLOW 到中位。
    SENTRY_FOLLOW_FLAG_RECENTER = 1u << 4,
} SentryFollowFlag_e;

// 水平过洞折叠的大 Yaw 关节目标（rad）。云台与底盘共用，底盘据此计算 FOLLOW 目标。
static const float kSentryHorizontalBigYawRad = -1.12189247;
// 竖直档底盘 FOLLOW 对齐时的大 Yaw 关节目标，deg（0~360 归一化值）。
// 实测 total_angle = -0.20 rad，归一化后约 348.5408°。
static const float kSentryYawAlignAngleDeg = 348.54084f;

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
