#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "armored_board_protocol.h"

typedef enum {
    LAUNCHER_OFF,
    LAUNCHER_GIMBAL,
    LAUNCHER_PREPARE,
    LAUNCHER_HOLD,  // 机械臂或底盘接管遥控，已使能的云台 Yaw 随车、Pitch 保持
} LauncherStage;

typedef enum {
    FEED_NONE,
    FEED_SINGLE,
    FEED_AUTO,
} FeedRequest;

typedef struct {
    LauncherStage stage;
    bool input_online;
    bool centered;
    bool vision_mode;
    bool feed_armed;  // 已收到回中帧，不代表正在下拉
    uint32_t last_frame_ms;
    // 仅校验报文角度范围。协议无 IMU 时间戳，不能据此判断 H7 的传感器是否刷新。
    bool chassis_angles_valid;
    float chassis_yaw_deg;    // 车头 0°，[-180°, 180°)，正后方统一为 -180°
    float chassis_pitch_deg;  // 仅供观测，水平 0°，抬头为负，低头为正
} LauncherControl;

void LauncherDisarm(LauncherControl *control);
void LauncherUpdateInput(LauncherControl *control, const ArmoredChassisToLauncher_s *input,
                         bool online, bool updated, uint32_t now_ms);
FeedRequest LauncherFeed(LauncherControl *control, int16_t stick, bool updated, bool ready,
                         bool tracking, bool permitted);
