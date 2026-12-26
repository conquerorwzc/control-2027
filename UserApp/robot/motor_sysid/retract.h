#pragma once

// 仅从 READY 进入。中途回到长端按正常越界处理，不能再次触发内收。
static void RetractFromLongStop(ChassisRequest *request, uint64_t now_us)
{
    static float shortest_m;
    static uint64_t retract_start_us;
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const unsigned first = 2u * side;
    const ChassisLeg *leg = &robot.chassis->legs[side];
    const ChassisJointFeedback *front = &leg->joint[0], *rear = &leg->joint[1];
    if (robot.state == SYSID_STATE_READY)
    {
        const float entry_margin = SYSID_SINGLE_NO_SPRING ? HIP_RETRACT_CLEARANCE_M : HIP_SWEEP_STOP_MARGIN_M;
        if (!(leg->length_m >= length_pid_config.maximum_m - entry_margin))
            return;
        shortest_m = leg->length_m;
        retract_start_us = now_us;
        robot.state = SYSID_STATE_RETRACTING;
        robot.phase = SYSID_PHASE_POSITIONING;
    }

    const uint64_t elapsed = now_us - retract_start_us;
    if (!leg->geometry_valid || !front->valid || !rear->valid ||
        !isfinite(front->q_rad) || !isfinite(rear->q_rad) ||
        !(leg->hip_delta_rad > -PI && leg->hip_delta_rad < 0.0f) ||
        !(leg->length_m <= length_pid_config.maximum_m + HIP_RETRACT_TOLERANCE_M &&
          leg->length_m <= shortest_m + HIP_RETRACT_BACKSLIDE_M && leg->length_m >= HIP_SWEEP_WORK_LENGTH_M) ||
        !(fabsf(front->qd_rad_s) < HIP_RETRACT_MAX_RAD_S && fabsf(rear->qd_rad_s) < HIP_RETRACT_MAX_RAD_S) ||
        elapsed >= HIP_RETRACT_TIMEOUT_US)
    {
        robot.state = SYSID_STATE_FAULT;
        return;
    }
    shortest_m = fminf(shortest_m, leg->length_m);
    if (leg->length_m <= length_pid_config.maximum_m - HIP_RETRACT_CLEARANCE_M)
    {
        // 同拍从实测姿态重新进入位置控制，接续上一拍内收力矩，保留 PD 速度阻尼。
        robot.state = SYSID_STATE_READY;
        return;
    }

    // 杆角差 front - rear 减小即收腿。只施加内收力矩，随收腿速度增大卸力。
    const float ramp = fminf(HIP_RETRACT_MAX_NM - HIP_GRAVITY_BIAS_NM, HIP_RETRACT_RAMP_NM_S * (float)elapsed * 1e-6f);
    const float speed = rear->qd_rad_s - front->qd_rad_s;
    const float torque = HIP_GRAVITY_BIAS_NM + ramp * float_constrain(1.0f - speed / HIP_RETRACT_UNLOAD_RAD_S, 0.0f, 1.0f);
    request->hip_torque_mask = SYSID_JOINT_MASK;
    request->hip_torque_nm[first] = -torque;
    request->hip_torque_nm[first + 1u] = torque;
    request->hip_position_rad[first] = front->q_rad; // 力矩模式下仅作 VOFA 记录
    request->hip_position_rad[first + 1u] = rear->q_rad;
    request->enabled = true;
}
