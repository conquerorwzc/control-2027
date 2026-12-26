// Shared spring-off bench sequence. Only the upright rig needs gravity support and long-stop retraction.
#include "horizontal.h"
#include "robot_config.h"
#include "vofa_watch.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "user_lib.h"
#ifdef SYSID_UPRIGHT
#include "../motor_sysid/retract.h"
static const float kGravityNm[2] = {-HIP_GRAVITY_BIAS_NM, HIP_GRAVITY_BIAS_NM};
#else
static const float kGravityNm[2] = {0};
#endif

#if (defined(HORIZONTAL_CHECK) + defined(HORIZONTAL_GRID) + defined(HORIZONTAL_DYNAMIC) + defined(HORIZONTAL_FULL)) != 1
#error "Choose one horizontal test plan"
#endif
_Static_assert(SYSID_REAL_HARDWARE && SYSID_SINGLE_NO_SPRING && !SYSID_INIT_ALL && !SYSID_WHEEL_MASK &&
               SYSID_EXPERIMENT == SYSID_HIP_BATCH, "Single spring-off leg only");
_Static_assert(SYSID_CONTROL_HZ == 500 && configTICK_RATE_HZ % SYSID_CONTROL_HZ == 0, "Invalid VOFA cadence");

enum
{
    kSide = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT,
    kFirst = 2 * kSide,
    kPeriodUs = 1000000 / SYSID_CONTROL_HZ,
    kGridRows = 10,
#if defined(SYSID_UPRIGHT) || defined(HORIZONTAL_EXTENDED)
    kGridCols = 11, // -20°..+20°，包含正下方。
#else
    kGridCols = 10,
#endif
    kGridVisits = 2 * kGridRows * kGridCols,
    kFreezeStartUs = 5000000,
    kRampTimeoutUs = 6000000
};
_Static_assert(7u + kGridVisits - 1u <= UINT8_MAX, "Grid ID must fit VOFA");

static const float kPreloadRad = 0.055f;  // Per shaft. Differential excursion 0.110 rad.
static const float kApproachRad = 0.020f;
static const float kMatchRad = 0.010f;
#ifdef SYSID_UPRIGHT
static const float kTrimMaxNm = 3.0f;
#else
static const float kTrimMaxNm = 1.8f;
#endif
#if defined(HORIZONTAL_FULL) || (defined(HORIZONTAL_CHECK) && SYSID_TEST_SIDES == 1)
static const bool kUseAdaptiveTrim = true;
#else
static const bool kUseAdaptiveTrim = false;
#endif
static uint64_t freeze_us;
static const float kRampMaxNm = 3.0f;

typedef struct
{
    SysIdTrial trial;
    SysIdMode mode;
    SysIdHipPattern axis;
    int direction;
} Trial;

typedef struct
{
    float length_m, swing_deg;
    bool measure_start;
} Pose;

static const Pose kPoses[] = {
    {HIP_SWEEP_WORK_LENGTH_M, SYSID_TEST_SIDES == 2u ? HIP_RIGHT_1939_SWING_DEG : HIP_LEFT_1739_SWING_DEG, true},
    {HIP_LONG_POSE_M, 5.0f, false}, {0.260f, 5.0f, true}, {HIP_SHORT_POSE_M, 5.0f, true},
    {HIP_SHORT_POSE_M, 20.0f, false}, {HIP_LONG_POSE_M, 20.0f, false}, {0.260f, 20.0f, false},
#if defined(SYSID_UPRIGHT) || defined(HORIZONTAL_EXTENDED)
    // P7..P9 与 P2、P6 共用 260 mm。-5° 复用 +5° 的起动试验，-20° 对照 +20°。
    {0.260f, 0.0f, true}, {0.260f, -5.0f, true}, {0.260f, -20.0f, false},
#endif
};

#ifdef SYSID_GRAVITY_CHECK
// 从 10×11 网格抽取原行列，保留 FULL 的静态 ID 和动态工作点编号。
static const uint8_t kGravityRows[] = {0, 5, 9};
static const uint8_t kGravityCols[] = {0, 3, 5, 7, 10};
static const uint8_t kGravityPoints[] = {1, 2, 3, 6, 7, 9};
static unsigned pose_index;
#endif

static const Trial kGrid = {SYSID_HIP_STATIC, SYSID_MODE_STATIC_HOLD, SYSID_HIP_FRONT, -1};
static const Trial kSweeps[] = {
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_FRONT, 1},
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_REAR, 1},
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_BOTH_IN_PHASE, 1},
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_BOTH_ANTI_PHASE, 1},
};

static Trial test;
static unsigned visit, item;
static uint64_t stage_us, stable_us, last_us;
static float from[2], target[2], start_bias[2];
static bool positioning, pending_next, approached;
static float approach_delta;
static unsigned rejected;
static float ramp_angle, ramp_length, ramp_base;
static unsigned ramp_samples;
static bool ramp_done;
static SysIdPhase ramp_result;
static uint64_t ramp_end_us;

static const ChassisLeg *Leg(void)
{
    return &robot.chassis->legs[kSide];
}

static bool Fresh(void)
{
    return Leg()->joint[0].updated && Leg()->joint[1].updated;
}

static bool Still(void)
{
    return Fresh() && fabsf(Leg()->joint[0].qd_rad_s) < HIP_MOTION_RAD_S &&
           fabsf(Leg()->joint[1].qd_rad_s) < HIP_MOTION_RAD_S;
}

static float Smooth(float x)
{
    x = float_constrain(x, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

static bool InTravel(float length)
{
    return length > length_pid_config.minimum_m + HIP_SWEEP_STOP_MARGIN_M &&
           length < length_pid_config.maximum_m - HIP_SWEEP_STOP_MARGIN_M;
}

static bool LegReady(void)
{
    const ChassisLeg *leg = Leg();
    if (!leg->geometry_valid || !isfinite(leg->length_m) ||
        !(leg->hip_delta_rad < 0 && leg->hip_delta_rad > -PI) || !isfinite(leg->angle_rad))
        return false;
    for (unsigned j = 0; j < 2; ++j)
    {
        const ChassisJointFeedback *fb = &leg->joint[j];
        if (!fb->valid || !isfinite(fb->q_rad) || !isfinite(fb->qd_rad_s) || !isfinite(fb->tau_nm))
            return false;
    }
    return true;
}

static bool AllowedReference(const ChassisRequest *request)
{
    const float *ref = &request->hip_position_rad[kFirst];
    const float q[] = {remainderf(ref[0] - ref[1], 2 * PI), 0.0f};
    const float speed[2] = {0};
    LegLengthState out;
    return q[0] < 0 && LegLengthGeometry(&length_pid_config, q, speed, &out) && InTravel(out.length_m);
}

static void SetTarget(float length, float swing)
{
    const float a = length_pid_config.first_m, b = length_pid_config.second_m;
    const float half = -acosf((length * length + a * a - b * b) / (2 * length * a));
    for (unsigned j = 0; j < 2; ++j)
    {
        const float q = PI * 0.5f + swing + (j ? -half : half);
        target[j] = from[j] + remainderf(q - from[j], 2 * PI);
    }
}

static void Reference(ChassisRequest *request, unsigned j, float ref, float trim)
{
    request->hip_position_rad[kFirst + j] = ref;
    request->hip_torque_nm[kFirst + j] = trim;
    robot.hold_bias_nm[j] = trim;
}

static float Trim(unsigned j, float ref, float dt)
{
    // Limit the stiction correction relative to the gravity bias. I25/I26 record the total.
    const float error = remainderf(ref - Leg()->joint[j].q_rad, 2 * PI);
    float bias = robot.hold_bias_nm[j];
    if (Fresh() && fabsf(error) > 0.004f)
        bias += 70.0f * dt * error;
    return float_constrain(bias, kGravityNm[j] - kTrimMaxNm, kGravityNm[j] + kTrimMaxNm);
}

static float TransitionBias(unsigned j, float u)
{
    return start_bias[j] * (1.0f - u) + kGravityNm[j] * u;
}

static void BeginGrid(uint64_t now)
{
#ifdef SYSID_GRAVITY_CHECK
    const unsigned cols = sizeof(kGravityCols) / sizeof(kGravityCols[0]);
    const unsigned line = visit / (2u * cols);
    const unsigned slot = (visit / 2u) % cols;
    const unsigned row = kGravityRows[line];
    const unsigned col = kGravityCols[line % 2u ? cols - 1u - slot : slot];
#else
    unsigned row = visit / (2u * kGridCols);
    unsigned col = (visit / 2u) % kGridCols;
#if defined(HORIZONTAL_CHECK)
    static const unsigned rows[] = {0, 5, 9};
    row = rows[visit / 2u];
    col = 5u;
#else
    if (row % 2u)
        col = kGridCols - 1u - col;
#endif
#endif
    test = kGrid;
    test.direction = visit % 2u ? 1 : -1;
    robot.static_visit_id = 7u + 2u * (kGridCols * row + col) + visit % 2u;
    const float length = HIP_GRID_SHORT_M + (HIP_GRID_LONG_M - HIP_GRID_SHORT_M) * row / (kGridRows - 1u);
#if defined(SYSID_UPRIGHT) || defined(HORIZONTAL_EXTENDED)
    const float swing = (4.0f * col - 20.0f) * (PI / 180.0f);
#else
    const float swing = kPoses[0].swing_deg * PI / 180 + HIP_GRID_SWING_RAD * (2.0f * col / (kGridCols - 1u) - 1);
#endif
    SetTarget(length, swing);
    stage_us = now;
    stable_us = 0;
    approached = false;
    freeze_us = kUseAdaptiveTrim ? 0 : now + kFreezeStartUs;
}

static void GridTick(ChassisRequest *request, uint64_t now, float dt)
{
    const uint64_t elapsed = now - stage_us;
    const float t = elapsed * 1e-6f;
    const float delta = Leg()->hip_delta_rad;
    const float desired = remainderf(target[0] - target[1], 2 * PI);
    const int dir = test.direction;
    bool matched = Still() && !robot.chassis->clipped;
    for (unsigned j = 0; j < 2; ++j)
    {
        const bool at_target = fabsf(remainderf(target[j] - Leg()->joint[j].q_rad, 2 * PI)) <= kMatchRad;
        const float pre = target[j] + (j ? dir : -dir) * kPreloadRad;
        float ref, bias;
        if (elapsed < 2700000u)
        {
            ref = from[j] + Smooth(t / 1.7f) * (pre - from[j]);
            bias = elapsed < 1700000u ? TransitionBias(j, Smooth(t / 1.7f)) : Trim(j, ref, dt);
        }
        else
        {
            const float u = Smooth((t - 2.7f) / 0.9f);
            ref = pre + u * (target[j] - pre);
            if (elapsed < 3600000u)
                bias = TransitionBias(j, u);
            else if (kUseAdaptiveTrim ? (!freeze_us && !at_target) : now < freeze_us)
                bias = Trim(j, ref, dt);
            else
                bias = robot.hold_bias_nm[j];
        }
        matched = matched && at_target;
        Reference(request, j, ref, bias);
    }

    if (elapsed >= 1700000u && elapsed < 2700000u)
    {
        for (unsigned j = 0; j < 2; ++j)
            start_bias[j] = robot.hold_bias_nm[j];
        if (Still() && dir * (desired - delta) >= kApproachRad)
        {
            approached = true;
            approach_delta = delta;
        }
    }

    // Only the frozen final second counts. Moving to a target without actual reversal cannot pass.
    robot.phase = SYSID_PHASE_EXCITE;
    if (!freeze_us)
    {
        if (!matched || elapsed < 3600000u)
            stable_us = 0;
        else if (!stable_us)
            stable_us = now;
        const bool settled = stable_us && now - stable_us >= 250000u;
        if (elapsed < kFreezeStartUs || (!settled && elapsed < kFreezeStartUs + 1500000u))
            return;
        freeze_us = now;
        stable_us = 0;
    }
    if (now < freeze_us)
        return;
    if (matched && approached && dir * (delta - approach_delta) >= kApproachRad)
    {
        if (!stable_us)
            stable_us = now;
        robot.phase = SYSID_PHASE_BASELINE;
    }
    else
    {
        stable_us = 0;
        robot.phase = SYSID_PHASE_UNSETTLED;
    }
    if (now - freeze_us + kPeriodUs >= 1000000u)
    {
        if (!stable_us || now - stable_us < 500000u)
        {
            ++rejected;
            robot.phase = SYSID_PHASE_UNSETTLED;
        }
        pending_next = true;
    }
}

#if !defined(HORIZONTAL_CHECK)
static bool SelectTrial(void)
{
#ifdef SYSID_GRAVITY_CHECK
    if (item >= 2)
        return false;
    test = kSweeps[item == 0 ? SYSID_HIP_BOTH_IN_PHASE : SYSID_HIP_BOTH_ANTI_PHASE];
    return true;
#else
    // P0 also covers common and differential triangles. Each pose selects its own ramps.
    const Pose *pose = &kPoses[robot.workpoint_id];
    unsigned index = item;
    if (pose->measure_start)
    {
        if (index < 4)
        {
            test = (Trial){SYSID_HIP_RAMP, SYSID_MODE_HIP_RAMP, index / 2u, index % 2u ? -1 : 1};
            return true;
        }
        index -= 4;
    }
    const unsigned triangles = robot.workpoint_id == 0 ? 12 : 6;
    if (index < triangles)
    {
        test = (Trial){SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_02 + index % 3u, index / 3u, 1};
        return true;
    }
    index -= triangles;
    if (index < 4)
    {
        test = kSweeps[index];
        return true;
    }
    index -= 4;
    if (index >= 4)
        return false;
    test = (Trial){SYSID_HIP_STEP, SYSID_MODE_HIP_STEP, index / 2u, index % 2u ? -1 : 1};
    return true;
#endif
}
#endif

static void BeginPose(uint64_t now)
{
    const Pose *pose = &kPoses[robot.workpoint_id];
    SetTarget(pose->length_m, pose->swing_deg * PI / 180);
    stable_us = 0;
    positioning = true;
    stage_us = now;
    item = 0;
#if defined(HORIZONTAL_CHECK)
    test = kSweeps[SYSID_HIP_BOTH_ANTI_PHASE];
#else
    SelectTrial();
#endif
}

static void BeginTrial(uint64_t now)
{
    stage_us = now;
    stable_us = 0;
    ramp_done = false;
    ramp_samples = 0;
    ramp_base = 0.0f;
    ramp_result = SYSID_PHASE_NONE;
}

static void Finish(void)
{
    robot.state = SYSID_STATE_HOLDING;
    robot.phase = rejected ? SYSID_PHASE_UNSETTLED : SYSID_PHASE_RECOVERY;
}

static void Advance(uint64_t now)
{
    pending_next = false;
    for (unsigned j = 0; j < 2; ++j)
    {
        from[j] = target[j];
        start_bias[j] = robot.hold_bias_nm[j];
    }
    if (test.trial == SYSID_HIP_STATIC)
    {
        ++visit;
#if defined(HORIZONTAL_CHECK)
        const unsigned count = 6;
#elif defined(SYSID_GRAVITY_CHECK)
        const unsigned count = 2u * (sizeof(kGravityRows) / sizeof(kGravityRows[0])) *
                               (sizeof(kGravityCols) / sizeof(kGravityCols[0]));
#else
        const unsigned count = kGridVisits;
#endif
        if (visit < count)
            BeginGrid(now);
        else
        {
#if defined(HORIZONTAL_GRID)
            Finish();
#else
            if (rejected == count)
                Finish();
            else
            {
                robot.static_visit_id = 0;
#ifdef SYSID_GRAVITY_CHECK
                pose_index = 0;
                robot.workpoint_id = kGravityPoints[pose_index];
#endif
                BeginPose(now);
            }
#endif
        }
        return;
    }
#if defined(HORIZONTAL_CHECK)
    Finish();
#else
    ++item;
    if (SelectTrial())
        BeginTrial(now);
#ifdef SYSID_GRAVITY_CHECK
    else if (++pose_index < sizeof(kGravityPoints) / sizeof(kGravityPoints[0]))
    {
        robot.workpoint_id = kGravityPoints[pose_index];
        BeginPose(now);
    }
#else
    else if (robot.workpoint_id + 1u < sizeof(kPoses) / sizeof(kPoses[0]))
    {
        ++robot.workpoint_id;
        BeginPose(now);
    }
#endif
    else
        Finish();
#endif
}

static void Start(uint64_t now, ChassisRequest *request)
{
    const bool retracting = robot.state == SYSID_STATE_RETRACTING;
#if defined(SYSID_UPRIGHT) || defined(HORIZONTAL_EXTENDED)
    // 自然下垂只决定本次起始姿态，机械零点和横放对照点 P0 分别保留。
    const float start_center_rad = 0.0f;
#else
    const float start_center_rad = kPoses[0].swing_deg * PI / 180;
#endif
    if ((!retracting && !Still()) || Leg()->length_m < HIP_GRID_SHORT_M ||
        fabsf(Leg()->angle_rad - start_center_rad) > 30.0f * PI / 180)
    {
        robot.state = SYSID_STATE_FAULT;
        return;
    }
#ifdef SYSID_UPRIGHT
    RetractFromLongStop(request, now);
    if (robot.state != SYSID_STATE_READY)
        return;
#else
    (void)request;
    if (Leg()->length_m > HIP_GRID_LONG_M)
    {
        robot.state = SYSID_STATE_FAULT;
        return;
    }
#endif
    for (unsigned j = 0; j < 2; ++j)
    {
        from[j] = Leg()->joint[j].q_rad;
        robot.hold_bias_nm[j] = start_bias[j] = retracting ? Leg()->joint[j].command_torque_nm : kGravityNm[j];
    }
    robot.workpoint_id = robot.static_visit_id = 0;
    visit = rejected = 0;
    pending_next = positioning = false;
    robot.state = SYSID_STATE_RUNNING;
    last_us = now;
#if defined(HORIZONTAL_DYNAMIC)
    BeginPose(now);
#else
    BeginGrid(now);
#endif
}

static void PositionTick(ChassisRequest *request, uint64_t now, float dt)
{
    const uint64_t elapsed = now - stage_us;
    const float u = Smooth(elapsed * 1e-6f / HIP_SWEEP_POSITIONING_S);
    bool settled = u >= 1.0f && Still() && !robot.chassis->clipped &&
                   fabsf(Leg()->length_m - kPoses[robot.workpoint_id].length_m) <= 0.005f;
    for (unsigned j = 0; j < 2; ++j)
    {
        const float ref = from[j] + u * (target[j] - from[j]);
        const float trim = u < 1 ? TransitionBias(j, u) : Trim(j, ref, dt);
        Reference(request, j, ref, trim);
        settled = settled && fabsf(remainderf(target[j] - Leg()->joint[j].q_rad, 2 * PI)) <= 0.015f;
    }
    robot.phase = SYSID_PHASE_POSITIONING;
    if (!settled)
        stable_us = 0;
    else if (!stable_us)
        stable_us = now;
    else if (now - stable_us >= 250000u)
    {
        positioning = false;
        BeginTrial(now);
    }
    if (elapsed >= HIP_SWEEP_POSITION_TIMEOUT_US)
        robot.state = SYSID_STATE_FAULT;
}

static void RampTick(ChassisRequest *request, uint64_t now)
{
    const unsigned j = test.axis;
    const ChassisJointFeedback *fb = &Leg()->joint[j];
    const uint64_t elapsed = now - stage_us;
    if (ramp_done)
    {
        robot.phase = ramp_result == SYSID_PHASE_MOTION_DETECTED ? SYSID_PHASE_RECOVERY : ramp_result;
        if (now - ramp_end_us >= 1000000u)
            pending_next = true;
        return;
    }
    if (elapsed < 1000000u)
    {
        robot.phase = SYSID_PHASE_BASELINE;
        if (elapsed >= 500000u)
        {
            if (Still() && !robot.chassis->clipped)
            {
                ramp_base += fb->command_torque_nm;
                ++ramp_samples;
            }
            else
            {
                ramp_samples = 0;
                ramp_base = 0;
            }
        }
        return;
    }
    if (robot.phase == SYSID_PHASE_BASELINE)
    {
        if (ramp_samples < SYSID_CONTROL_HZ / 4u)
            ramp_result = SYSID_PHASE_UNSETTLED;
        else
            ramp_base /= ramp_samples;
        ramp_angle = fb->q_rad;
        ramp_length = Leg()->length_m;
    }
    const float displacement = test.direction * remainderf(fb->q_rad - ramp_angle, 2 * PI);
    if (!Fresh() || test.direction * fb->qd_rad_s < HIP_MOTION_RAD_S)
        stable_us = 0;
    else if (!stable_us)
        stable_us = now;
    const float extra = HIP_BATCH_RAMP_NM_S * (elapsed - 1000000u) * 1e-6f;
    if (ramp_result == SYSID_PHASE_NONE)
    {
        if (extra >= kRampMaxNm || elapsed >= 1000000u + kRampTimeoutUs)
            ramp_result = SYSID_PHASE_TORQUE_LIMIT;
        else if (fabsf(Leg()->length_m - ramp_length) >= 0.005f || fabsf(displacement) >= 0.05f)
            ramp_result = SYSID_PHASE_UNSETTLED;
        else if (stable_us && now - stable_us >= 50000u && displacement >= 0.002f)
            ramp_result = SYSID_PHASE_MOTION_DETECTED;
    }
    if (ramp_result != SYSID_PHASE_NONE)
    {
        if (ramp_result != SYSID_PHASE_MOTION_DETECTED)
            ++rejected;
        ramp_done = true;
        ramp_end_us = now;
        robot.phase = ramp_result;
        return;
    }
    request->hip_torque_mask = 1u << (kFirst + j);
    request->hip_torque_nm[kFirst + j] = ramp_base + test.direction * extra;
    robot.phase = SYSID_PHASE_EXCITE;
}

static void DynamicTick(ChassisRequest *request, uint64_t now)
{
    // The position trim is frozen per pose and recorded on I25/I26. No differential load table.
    for (unsigned j = 0; j < 2; ++j)
        Reference(request, j, target[j], robot.hold_bias_nm[j]);
    if (test.trial == SYSID_HIP_RAMP)
    {
        RampTick(request, now);
        return;
    }
    const float t = (now - stage_us) * 1e-6f - 1.0f;
    const bool anti = test.axis == SYSID_HIP_BOTH_ANTI_PHASE;
    float offset = 0, duration, recovery;
    if (test.trial == SYSID_HIP)
    {
        duration = SWEEP_DURATION_S;
        recovery = 2.0f;
        const float rate = (SWEEP_END_HZ - SWEEP_START_HZ) / duration;
        const float hz = SWEEP_START_HZ + rate * t;
        const float high = Smooth((hz - HIP_SWEEP_BOOST_START_HZ) / (SWEEP_END_HZ - HIP_SWEEP_BOOST_START_HZ));
        const float amplitude = (anti ? HIP_BATCH_ANTI_RAD : HIP_BATCH_SINGLE_RAD) * (1 + high * (anti ? 0.25f : 0.5f));
        const float edge = float_constrain(fminf(t, duration - t) / SWEEP_EDGE_S, 0, 1);
        offset = amplitude * edge * sinf(2 * PI * t * (SWEEP_START_HZ + 0.5f * rate * t));
    }
    else if (test.trial == SYSID_HIP_TRIANGLE)
    {
        const float speed = kTriangleSpeedRadS[test.mode - SYSID_MODE_HIP_TRIANGLE_02];
        const float peak = HIP_TRIANGLE_RAD * (anti ? 0.5f : 1.0f);
        const unsigned cycles = test.mode == SYSID_MODE_HIP_TRIANGLE_10 ? 6u : 3u;
        duration = 4 * peak * cycles / speed;
        recovery = 1.0f;
        const float s = fmodf(peak + speed * fmaxf(t, 0), 4 * peak);
        offset = s <= 2 * peak ? s - peak : 3 * peak - s;
    }
    else
    {
        duration = STEP_HOLD_S;
        recovery = STEP_RECOVERY_S + 1.0f;
        offset = test.direction * HIP_STEP_RAD;
    }
    robot.phase = t < 0 ? SYSID_PHASE_BASELINE : t < duration ? SYSID_PHASE_EXCITE : SYSID_PHASE_RECOVERY;
    if (robot.phase == SYSID_PHASE_EXCITE)
    {
        if (test.axis != SYSID_HIP_REAR)
            request->hip_position_rad[kFirst] += offset;
        if (test.axis != SYSID_HIP_FRONT)
            request->hip_position_rad[kFirst + 1] += anti ? -offset : offset;
    }
    if (t + 0.002f >= duration + recovery)
        pending_next = true;
}

void HorizontalInit(void)
{
    robot.rc_data = RemoteControlInit(SYSID_RC_PORT);
    test = kGrid;
    if (!robot.rc_data || !VofaInit())
        return;
    const ChassisGeometryConfig *g = &chassis_init_config.geometry;
    length_pid_config.first_m = g->first_m;
    length_pid_config.second_m = g->second_m;
    length_pid_config.virtual_second_m = g->virtual_second_m;
    length_pid_config.epsilon = g->singular_epsilon_m;
    if (kUseAdaptiveTrim)
        for (unsigned j = 0; j < 2; ++j)
        {
            chassis_init_config.hip[kFirst + j].kp_nm_per_rad = 40.0f;
            chassis_init_config.hip[kFirst + j].kd_nm_per_rad_s = 1.2f;
        }
    robot.chassis = ChassisInit(&chassis_init_config);
}

void HorizontalTask(void)
{
    static TickType_t last_tick;
    const TickType_t tick = xTaskGetTickCount();
    const TickType_t period = configTICK_RATE_HZ / SYSID_CONTROL_HZ;
    if (tick - last_tick < period)
        return;
    last_tick = tick;
    const uint64_t now = DWT_GetTimeline_us();
    ChassisRequest request = {0};
    if (robot.chassis)
        ChassisFeedbackUpdate(robot.chassis);

    taskENTER_CRITICAL();
    const bool online = robot.rc_data && RemoteControlIsOnline();
    const uint8_t left = online ? robot.rc_data[TEMP].rc.switch_left : RC_SW_OFF;
    const uint8_t right = online ? robot.rc_data[TEMP].rc.switch_right : RC_SW_OFF;
    taskEXIT_CRITICAL();

    if (!robot.chassis)
        robot.state = SYSID_STATE_FAULT;
    else if (!online || switch_is_off(left) || switch_is_off(right))
        robot.state = SYSID_STATE_NEED_ESTOP;
    else if (!switch_is_up(left) || !switch_is_up(right))
    {
        robot.state = SYSID_STATE_READY;
        robot.phase = SYSID_PHASE_NONE;
        robot.hold_bias_nm[0] = robot.hold_bias_nm[1] = 0;
    }
    else if (robot.state == SYSID_STATE_READY || robot.state == SYSID_STATE_RETRACTING ||
             robot.state == SYSID_STATE_RUNNING ||
             robot.state == SYSID_STATE_HOLDING)
    {
        if (!LegReady() || robot.chassis->clipped ||
            (robot.state != SYSID_STATE_READY && now - last_us > 10000u))
            robot.state = SYSID_STATE_FAULT;
        else
        {
            if (robot.state == SYSID_STATE_READY || robot.state == SYSID_STATE_RETRACTING)
                Start(now, &request);
            else if (pending_next)
                Advance(now);
            const float dt = fminf((now - last_us) * 1e-6f, 0.004f);
            last_us = now;
            if (robot.state != SYSID_STATE_RETRACTING && !InTravel(Leg()->length_m))
                robot.state = SYSID_STATE_FAULT;
            if (robot.state == SYSID_STATE_HOLDING)
            {
                for (unsigned j = 0; j < 2; ++j)
                    Reference(&request, j, target[j], robot.hold_bias_nm[j]);
            }
            else if (robot.state == SYSID_STATE_RUNNING)
            {
                if (positioning)
                    PositionTick(&request, now, dt);
                else if (test.trial == SYSID_HIP_STATIC)
                    GridTick(&request, now, dt);
                else
                    DynamicTick(&request, now);
            }
            if ((robot.state == SYSID_STATE_RUNNING || robot.state == SYSID_STATE_HOLDING) &&
                !AllowedReference(&request))
                robot.state = SYSID_STATE_FAULT;
            request.enabled = robot.state == SYSID_STATE_RUNNING || robot.state == SYSID_STATE_HOLDING ||
                              robot.state == SYSID_STATE_RETRACTING;
        }
    }

    if (robot.chassis)
    {
        ChassisTask(robot.chassis, &request);
        if (request.enabled && !robot.chassis->enabled)
            robot.state = SYSID_STATE_FAULT;
    }
    const SysIdMode mode = robot.state == SYSID_STATE_READY || robot.state == SYSID_STATE_NEED_ESTOP ?
                           SYSID_MODE_NONE : test.mode;
    VofaTick(&request, now, online, SYSID_JOINT_MASK, test.trial, mode, test.axis, test.direction);
}
