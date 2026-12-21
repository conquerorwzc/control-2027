#include "launcher_control.h"

enum { kUp = 1, kDown = 2, kMid = 3, kTrigger = 300, kNeutral = 150, kAxisMax = 660 };
static const uint32_t kInputTimeoutMs = 50u;

static bool ValidAxis(int16_t value) {
    return value >= -kAxisMax && value <= kAxisMax;
}

static bool Neutral(int16_t value) {
    return value > -kNeutral && value < kNeutral;
}

void LauncherDisarm(LauncherControl *control) {
    control->stage = LAUNCHER_OFF;
    control->centered = false;
    control->vision_mode = false;
    control->feed_armed = false;
}

void LauncherUpdateInput(LauncherControl *control, const ArmoredChassisToLauncher_s *input,
                         bool online, bool updated, uint32_t now_ms) {
    const bool gap = control->input_online && now_ms - control->last_frame_ms >= kInputTimeoutMs;
    if (!online || gap) *control = (LauncherControl){0};
    if (!online || !updated) return;

    control->input_online = true;
    control->last_frame_ms = now_ms;
    control->chassis_angles_valid = input->chassis_yaw_x10 < 3600 &&
                                    input->chassis_pitch_x10 >= -1800 && input->chassis_pitch_x10 <= 1800;
    if (control->chassis_angles_valid) {
        // H7 已把车头设为 0°，CAN 将负 Yaw 编到 [1800, 3599]。先按有符号格数还原再转度。
        const int32_t yaw_x10 = input->chassis_yaw_x10;
        control->chassis_yaw_deg = (yaw_x10 >= 1800 ? yaw_x10 - 3600 : yaw_x10) * 0.1f;
        // Pitch 已经是上负下正，不取反，也不套用云台的机械限位。
        control->chassis_pitch_deg = input->chassis_pitch_x10 * 0.1f;
    }

    // 即使恢复帧赶在本轮任务前到达，也要让摩擦轮保护先看到一次失能。
    if (gap || input->all_stop ||
        (input->switch_left != kUp && input->switch_left != kMid && input->switch_left != kDown) ||
        (input->switch_right != kMid && input->switch_right != kUp) ||
        !ValidAxis(input->gimbal_yaw_cmd) || !ValidAxis(input->gimbal_pitch_cmd) ||
        !ValidAxis(input->fire_stick) || !ValidAxis(input->dial)) {
        LauncherDisarm(control);
        return;
    }

    control->centered = Neutral(input->fire_stick) && Neutral(input->dial) &&
                        Neutral(input->gimbal_yaw_cmd) && Neutral(input->gimbal_pitch_cmd);
    if (input->switch_left != kUp) {
        // 保持档只能从已使能状态进入，不能在上电、全停或断联后自行启动。
        if (control->stage != LAUNCHER_OFF) control->stage = LAUNCHER_HOLD;
        control->vision_mode = false;
        control->feed_armed = false;
        return;
    }
    // 切回左上时，等摇杆和拨轮回中再交还控制权，期间延续原来的停机或保持状态。
    if ((control->stage == LAUNCHER_OFF || control->stage == LAUNCHER_HOLD) && !control->centered) return;

    const LauncherStage stage = input->switch_right == kUp ? LAUNCHER_PREPARE : LAUNCHER_GIMBAL;
    bool vision = control->vision_mode;
    if (input->dial >= kTrigger) vision = true;
    if (input->dial <= -kTrigger) vision = false;
    if (stage != control->stage || vision != control->vision_mode) control->feed_armed = false;
    control->stage = stage;
    control->vision_mode = vision;
}

FeedRequest LauncherFeed(LauncherControl *control, int16_t stick, bool updated, bool ready,
                         bool tracking, bool permitted) {
    if (control->stage != LAUNCHER_PREPARE || !ready || (control->vision_mode && !tracking)) {
        control->feed_armed = false;
        return FEED_NONE;
    }
    // 上电、切档、跟踪中断后，必须收到新的回中帧。
    if (updated && Neutral(stick)) control->feed_armed = true;
    if (!control->feed_armed || stick > -kTrigger) return FEED_NONE;
    if (control->vision_mode) return permitted ? FEED_AUTO : FEED_NONE;
    if (!updated) return FEED_NONE;
    control->feed_armed = false;  // 即使拨盘忙也消耗这次下拉，不补发
    return FEED_SINGLE;
}
