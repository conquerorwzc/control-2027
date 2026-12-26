#include "robot.h"
#if defined(SYSID_HORIZONTAL)
#include "../motor_sysid_horizontal/horizontal.h"

// Ozone 各任务均可直接观察同一份电机实例。
RobotInstance robot;

RobotInstance *RobotGet(void)
{
    return &robot;
}

void RobotInit(void)
{
    HorizontalInit();
}

void RobotTask(void)
{
    HorizontalTask();
}
#else
#include "right_validation_path.h"
#include "wheel_ident.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "robot_config.h"
#include "paired_grid.h"
#include "task.h"
#include "user_lib.h"
#include "vofa_watch.h"

static RobotInstance robot = {.hip_pattern = SYSID_HIP_PATTERN};
static LegLengthState length_state[CHASSIS_LEG_COUNT];
static float hold_sum_nm[CHASSIS_JOINT_COUNT];
static unsigned hold_samples;
static unsigned moving_mask;
static uint64_t probe_start_us;
static float probe_start_length, probe_start_angle;
static unsigned probe_motion_frames;
static uint64_t stable_since_us;
static uint64_t moving_since_us;
static uint64_t start_us;
static float sweep_half_delta_change;
static float sweep_mean_change;
static float grid_hold_bias_nm[2];
// Average the two approach directions with equal weight. Abscissa is the measured front-minus-rear angle.
typedef struct
{
    float delta_sum, torque_sum;
    unsigned count;
} GridLoadSamples;
static GridLoadSamples grid_load[10][2];
static float load_delta[10], load_torque[10];
static unsigned load_points;
static uint64_t sweep_bias_time_us;
typedef struct
{
    SysIdTrial trial;
    SysIdMode mode;
    SysIdHipPattern axis;
    int direction;
} HipTest;

// Each combination has a distinct experiment/mode/axis/direction tuple in VOFA.
static const HipTest kHipTests[] = {
    {SYSID_HIP_STATIC, SYSID_MODE_STATIC_GRID, SYSID_HIP_FRONT, 1},
    {SYSID_HIP_RAMP, SYSID_MODE_HIP_RAMP, SYSID_HIP_FRONT, 1},
    {SYSID_HIP_RAMP, SYSID_MODE_HIP_RAMP, SYSID_HIP_FRONT, -1},
    {SYSID_HIP_RAMP, SYSID_MODE_HIP_RAMP, SYSID_HIP_REAR, 1},
    {SYSID_HIP_RAMP, SYSID_MODE_HIP_RAMP, SYSID_HIP_REAR, -1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_02, SYSID_HIP_FRONT, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_05, SYSID_HIP_FRONT, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_10, SYSID_HIP_FRONT, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_02, SYSID_HIP_REAR, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_05, SYSID_HIP_REAR, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_10, SYSID_HIP_REAR, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_02, SYSID_HIP_BOTH_IN_PHASE, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_05, SYSID_HIP_BOTH_IN_PHASE, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_10, SYSID_HIP_BOTH_IN_PHASE, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_02, SYSID_HIP_BOTH_ANTI_PHASE, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_05, SYSID_HIP_BOTH_ANTI_PHASE, 1},
    {SYSID_HIP_TRIANGLE, SYSID_MODE_HIP_TRIANGLE_10, SYSID_HIP_BOTH_ANTI_PHASE, 1},
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_FRONT, 1},
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_REAR, 1},
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_BOTH_IN_PHASE, 1},
    {SYSID_HIP, SYSID_MODE_HIP_IN_PHASE, SYSID_HIP_BOTH_ANTI_PHASE, 1},
    {SYSID_HIP_STEP, SYSID_MODE_HIP_STEP, SYSID_HIP_FRONT, 1},
    {SYSID_HIP_STEP, SYSID_MODE_HIP_STEP, SYSID_HIP_FRONT, -1},
    {SYSID_HIP_STEP, SYSID_MODE_HIP_STEP, SYSID_HIP_REAR, 1},
    {SYSID_HIP_STEP, SYSID_MODE_HIP_STEP, SYSID_HIP_REAR, -1},
};
static unsigned batch_index;
static PairedGrid cold_grid;
static bool cold_grid_pending, cold_grid_running;
typedef struct
{
    float length_m;
    float swing_deg; // Same absolute body-frame convention as ChassisLeg.angle_rad.
    bool measure_starting_friction;
} HipWorkpoint;

static const HipWorkpoint kDynamicPoses[] = {
    {HIP_LONG_POSE_M, 5.0f, false}, {0.260f, 5.0f, true}, {HIP_SHORT_POSE_M, 5.0f, true},
    {HIP_SHORT_POSE_M, 20.0f, false}, {HIP_LONG_POSE_M, 20.0f, false}, {0.260f, 20.0f, false}, // #6 held out
};

static const bool kRepeatMissing1818 = SYSID_REPEAT_MISSING_1818 && SYSID_MULTIPOSE &&
                                       SYSID_EXPERIMENT == SYSID_HIP_BATCH && SYSID_TEST_SIDES == 1u;
static const bool kBaselineFirst = SYSID_MULTIPOSE && SYSID_EXPERIMENT == SYSID_HIP_BATCH &&
                                   ((SYSID_TEST_SIDES == 1u && SYSID_LEFT_BASELINE_FIRST && !SYSID_REPEAT_MISSING_1818) ||
                                    (SYSID_TEST_SIDES == 2u && SYSID_RIGHT_BASELINE_FIRST));
static const bool kSplitBatch = SYSID_BATCH_PART && kBaselineFirst && !kRepeatMissing1818;
_Static_assert(SYSID_BATCH_PART >= 0 && SYSID_BATCH_PART <= 3, "Select batch 0..3");
static const struct { unsigned first, last; } kBatchPoseRange[] = {
    {0, 0}, {0, 1}, {2, 3}, {4, 6}
};

static const bool kResumeRightPart3 = SYSID_RESUME_RIGHT_PART3 && SYSID_BATCH_PART == 3 &&
                                      SYSID_TEST_SIDES == (1u << CHASSIS_RIGHT);
static const bool kRightTriangleMakeup = kResumeRightPart3 && SYSID_RESUME_RIGHT_PART3 == 2;
_Static_assert(SYSID_RESUME_RIGHT_PART3 >= 0 && SYSID_RESUME_RIGHT_PART3 <= 2, "Select right part-3 schedule 0..2");
static uint64_t length_sample_us;
static float length_sample_m;
static bool returning_short_trial;
static bool triangle_center_ready;
static uint64_t triangle_center_since_us;
static float makeup_offset;
static unsigned makeup_leg;
static uint64_t makeup_tick_us, makeup_leg_start_us;
static float return_ref[2], return_feedforward[2];

static void StartSplitBatch(void)
{
    robot.workpoint_id = kBatchPoseRange[SYSID_BATCH_PART].first;
    returning_short_trial = false;
    length_sample_us = 0;
    cold_grid_pending = SYSID_REAL_HARDWARE && !kResumeRightPart3;
    if (kResumeRightPart3)
    {
        // Right part-3 accepted static holds from right3.csv, averaged equally by approach.
        const float delta[] = {-2.655985f, -2.563060f, -2.222608f, -2.142385f, -1.905135f, -1.798035f};
        const float torque[] = {-15.34940f, -16.33165f, -18.39153f, -18.21237f, -18.01625f, -17.70260f};
        memcpy(load_delta, delta, sizeof(delta));
        memcpy(load_torque, torque, sizeof(torque));
        load_points = sizeof(delta) / sizeof(delta[0]);
    }
    cold_grid_running = false;
}

static bool HasFixedSwing(void)
{
    return SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT) || robot.workpoint_id || (kBaselineFirst && (SYSID_TEST_SIDES == 1u || SYSID_REPEAT_RIGHT_1939));
}

static float WorkpointSwingRad(void)
{
    if (SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT))
        return kPathSwingRad;
    const float baseline = SYSID_TEST_SIDES == 1u ? HIP_LEFT_1739_SWING_DEG : HIP_RIGHT_1939_SWING_DEG;
    const float degrees = robot.workpoint_id ? kDynamicPoses[robot.workpoint_id - 1u].swing_deg : baseline;
    return degrees * (PI / 180.0f);
}

static bool IncludeBatchTest(unsigned index)
{
    if (!robot.workpoint_id)
        return !kSplitBatch || index != 0u; // The complete static grid is distributed across all three runs.
    const HipTest *test = &kHipTests[index];
    if (kSplitBatch && kRightTriangleMakeup)
        return robot.workpoint_id == 4u && test->trial == SYSID_HIP_TRIANGLE &&
               (test->axis == SYSID_HIP_REAR ||
                (test->axis == SYSID_HIP_FRONT && test->mode != SYSID_MODE_HIP_TRIANGLE_02));
    if (kSplitBatch && kResumeRightPart3 && robot.workpoint_id == 4u &&
        test->mode == SYSID_MODE_HIP_TRIANGLE_02 && test->axis == SYSID_HIP_FRONT)
        return false; // Completed in 111.csv.
    if (kRepeatMissing1818 && robot.workpoint_id == 4u && test->trial == SYSID_HIP_STEP)
        return false;
    if (test->trial == SYSID_HIP_STATIC)
        return false;
    if (test->trial == SYSID_HIP_RAMP)
        return kDynamicPoses[robot.workpoint_id - 1u].measure_starting_friction;
    return test->trial != SYSID_HIP_TRIANGLE || test->axis == SYSID_HIP_FRONT || test->axis == SYSID_HIP_REAR;
}

static float PositionLength(void)
{
    if (SYSID_EXPERIMENT == SYSID_WHEEL_ON_PURE_PD)
        return kWheelOnCenterM;
    if (SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT))
        return kPathCenterM;
    return robot.workpoint_id ? kDynamicPoses[robot.workpoint_id - 1u].length_m : HIP_SWEEP_WORK_LENGTH_M;
}
static uint64_t batch_recover_until_us;
static const unsigned kAllJoints = (1u << CHASSIS_JOINT_COUNT) - 1u;
_Static_assert(SYSID_TEST_SIDES >= 1u && SYSID_TEST_SIDES <= 3u, "Select left, right or both legs");
_Static_assert(SYSID_TRIAL_DIRECTION == 1 || SYSID_TRIAL_DIRECTION == -1, "Select a trial direction");
_Static_assert(SYSID_EXPERIMENT != SYSID_HIP_BATCH || SYSID_TEST_SIDES != 3u, "Batch requires a single leg");
_Static_assert(SYSID_EXPERIMENT != SYSID_WHEEL_ON_PURE_PD || SYSID_TEST_SIDES != 3u, "Select a single validation leg");
_Static_assert(!SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT) || SYSID_EXPERIMENT == SYSID_WHEEL_ON_PURE_PD ||
               SYSID_TEST_SIDES == (SYSID_EXPERIMENT == SYSID_RIGHT_PATH_VALIDATION ? 2u : 1u), "Incorrect validation leg");
_Static_assert(SYSID_EXPERIMENT <= SYSID_WHEEL_IDENT && SYSID_HIP_PATTERN <= SYSID_HIP_BOTH_ANTI_PHASE,
               "Select a valid trial and hip pattern");

static bool WheelsConfigured(void)
{
    const Chassis_Init_Config_s *c = &chassis_init_config;
    for (unsigned side = 0; side < CHASSIS_LEG_COUNT; ++side)
    {
        if (!(c->wheel_mask & (1u << side)))
            continue;
        if (fabsf(c->wheel[side].direction) != 1.0f || !(c->wheel[side].max_current_a > 0.0f) ||
            !(c->wheel[side].max_speed_rad_s > 0.0f) ||
            (SYSID_EXPERIMENT != SYSID_WHEEL_CURRENT_RAMP && !(c->wheel[side].kp_a_per_rad_s > 0.0f)))
            return false;
    }
    return true;
}

static SysIdMode SelectMode(uint8_t right)
{
    switch (SYSID_EXPERIMENT)
    {
    case SYSID_WHEEL_ON_PURE_PD:
    case SYSID_RIGHT_PATH_VALIDATION:
    case SYSID_HIP_RADIAL_VALIDATION:
    case SYSID_HIP_PATH_VALIDATION:
    case SYSID_HIP_BATCH:
        return switch_is_up(right) ? SYSID_MODE_HIP_IN_PHASE : SYSID_MODE_NONE;
    case SYSID_HIP_STATIC:
        if (switch_is_up(right))
            return SYSID_MODE_STATIC_HOLD;
        return switch_is_mid(right) ? SYSID_MODE_STATIC_GRID : SYSID_MODE_NONE;
    case SYSID_HIP:
        if (switch_is_up(right))
            return SYSID_MODE_HIP_IN_PHASE;
        if (switch_is_mid(right) && SYSID_JOINT_MASK == kAllJoints)
            return SYSID_MODE_HIP_ANTI_PHASE;
        if (switch_is_down(right))
            return SYSID_MODE_LEG_LENGTH;
        break;
    case SYSID_HIP_STEP:
        return switch_is_mid(right) ? SYSID_MODE_HIP_STEP : SYSID_MODE_NONE;
    case SYSID_HIP_RAMP:
        return switch_is_mid(right) ? SYSID_MODE_HIP_RAMP : SYSID_MODE_NONE;
    case SYSID_HIP_TRIANGLE:
        if (switch_is_up(right))
            return SYSID_MODE_HIP_TRIANGLE_02;
        if (switch_is_mid(right))
            return SYSID_MODE_HIP_TRIANGLE_05;
        if (switch_is_down(right))
            return SYSID_MODE_HIP_TRIANGLE_10;
        break;
    case SYSID_WHEEL_STEP:
    case SYSID_WHEEL_STEADY:
    case SYSID_WHEEL_COAST:
        if (switch_is_up(right))
            return SYSID_MODE_WHEEL_STEP_10;
        if (switch_is_mid(right))
            return SYSID_MODE_WHEEL_STEP_30;
        if (switch_is_down(right))
            return SYSID_MODE_WHEEL_STEP_60;
        break;
    case SYSID_WHEEL_IDENT:
    case SYSID_WHEEL_SWEEP:
        return switch_is_up(right) ? SYSID_MODE_WHEEL_SWEEP : SYSID_MODE_NONE;
    case SYSID_WHEEL_CURRENT_RAMP:
        return switch_is_mid(right) ? SYSID_MODE_WHEEL_CURRENT_RAMP : SYSID_MODE_NONE;
    }
    return SYSID_MODE_NONE;
}

static float TrialParameter(SysIdMode mode)
{
    switch (mode)
    {
    case SYSID_MODE_STATIC_HOLD:
    case SYSID_MODE_STATIC_GRID:
        return 1.0f;
    case SYSID_MODE_HIP_IN_PHASE:
    case SYSID_MODE_HIP_ANTI_PHASE:
        if (kSplitBatch)
            return robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE ? 0.09f : 0.08f;
        if (SYSID_EXPERIMENT == SYSID_HIP_BATCH)
            return robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE ? HIP_BATCH_ANTI_RAD : HIP_BATCH_SINGLE_RAD;
        return HIP_SWEEP_AMPLITUDE_RAD;
    case SYSID_MODE_HIP_STEP:
        return HIP_STEP_RAD;
    case SYSID_MODE_HIP_RAMP:
        return SYSID_EXPERIMENT == SYSID_HIP_BATCH ? HIP_BATCH_RAMP_NM_S : HIP_RAMP_NM_S;
    case SYSID_MODE_HIP_TRIANGLE_02:
    case SYSID_MODE_HIP_TRIANGLE_05:
    case SYSID_MODE_HIP_TRIANGLE_10:
        return kTriangleSpeedRadS[mode - SYSID_MODE_HIP_TRIANGLE_02];
    case SYSID_MODE_WHEEL_STEP_10:
    case SYSID_MODE_WHEEL_STEP_30:
    case SYSID_MODE_WHEEL_STEP_60:
        return kWheelStepRadS[mode - SYSID_MODE_WHEEL_STEP_10];
    case SYSID_MODE_WHEEL_SWEEP:
        return SYSID_EXPERIMENT == SYSID_WHEEL_IDENT ? 1.0f : WHEEL_SWEEP_RAD_S; // 综合试验幅值取各段定义。
    case SYSID_MODE_WHEEL_CURRENT_RAMP:
        return WHEEL_RAMP_A_S;
    case SYSID_MODE_NONE:
    case SYSID_MODE_LEG_LENGTH:
        return 0.0f;
    }
    return 0.0f;
}

static int JointPhase(unsigned joint)
{
    static const int signs[][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
    const int axis = signs[robot.hip_pattern][joint % 2u];
    return joint >= 2u && robot.mode == SYSID_MODE_HIP_ANTI_PHASE ? -axis : axis;
}

static float DeltaAtLength(float length)
{
    const float a = chassis_init_config.geometry.first_m, b = chassis_init_config.geometry.second_m;
    return -2.0f * acosf((length * length + a * a - b * b) / (2.0f * length * a));
}

static float SplitExcursion(float position, float center_delta)
{
    const unsigned first = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT_FRONT : CHASSIS_RIGHT_FRONT;
    const int differential = JointPhase(first) - JointPhase(first + 1u);
    if (!differential)
        return position;
    // Reserve 10 mm for tracking overshoot at both mechanical stops.
    const float shortward = DeltaAtLength(length_pid_config.minimum_m + 0.010f) - center_delta;
    const float longward = DeltaAtLength(length_pid_config.maximum_m - 0.010f) - center_delta;
    return float_constrain(position * differential, shortward, longward) / differential;
}

static void BuildHipRequest(ChassisRequest *request, float position);

static void BuildSplitExcitation(ChassisRequest *request, float position, float peak)
{
    const float center_delta = DeltaAtLength(PositionLength());
    if (peak > 0.0f)
        position *= fabsf(SplitExcursion(copysignf(peak, position), center_delta)) / peak;
    BuildHipRequest(request, position);
    if (robot.workpoint_id || !SYSID_REAL_HARDWARE)
        return;
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const unsigned first = 2u * side;
    // Same test settings on both legs; assistance magnitude is based on left-leg startup data.
    // Assist toward the reference, tapering to zero as the measured position reaches it.
    for (unsigned j = 0; j < 2u; ++j)
    {
        const float offset = JointPhase(first + j) * position;
        const ChassisJointFeedback *fb = &robot.chassis->legs[side].joint[j];
        const float error = remainderf(request->hip_position_rad[first + j] - fb->q_rad, 2.0f * PI);
        const float limit = j == CHASSIS_FRONT && offset < 0.0f ? 1.2f : 0.8f;
        if (offset * error > 0.0f)
            request->hip_torque_nm[first + j] += copysignf(limit * fminf(fabsf(error) / 0.05f, 1.0f), offset);
    }
}

static bool WithinHipTravel(float length_m)
{
    return length_m > length_pid_config.minimum_m + HIP_SWEEP_STOP_MARGIN_M &&
           length_m < length_pid_config.maximum_m - HIP_SWEEP_STOP_MARGIN_M;
}

// 角差按实际装配分支取主值，避免右腿跨 2π 时把短腿判为另一支解。
static bool TargetWithinTravel(float delta)
{
    const float q[2] = {remainderf(delta, 2.0f * PI), 0.0f};
    const float zero_speed[2] = {0};
    LegLengthState target;
    return q[0] < 0.0f && LegLengthGeometry(&length_pid_config, q, zero_speed, &target) &&
           WithinHipTravel(target.length_m);
}

// 包括定位、网格预靠和起动斜坡。纯力矩轴没有位置目标，仍检查反馈腿长。
static bool HipCommandWithinTravel(const ChassisRequest *request)
{
    for (unsigned side = 0; side < CHASSIS_LEG_COUNT; ++side)
    {
        const unsigned first = 2u * side;
        const unsigned mask = 3u << first;
        if (!(SYSID_JOINT_MASK & mask))
            continue;
        const ChassisLeg *leg = &robot.chassis->legs[side];
        if (!leg->geometry_valid)
            return false;
        if (robot.state == SYSID_STATE_RETRACTING)
        {
            // 唯一的长端例外：只允许所选腿的一对等大内收力矩，不允许位置环顶止挡。
            const float torque = request->hip_torque_nm[first + 1u];
            return request->hip_torque_mask == mask && torque >= 0.0f && torque <= HIP_RETRACT_MAX_NM &&
                   request->hip_torque_nm[first] == -torque &&
                   leg->length_m > length_pid_config.maximum_m - HIP_RETRACT_CLEARANCE_M &&
                   leg->length_m <= length_pid_config.maximum_m + HIP_RETRACT_TOLERANCE_M;
        }
        if (!WithinHipTravel(leg->length_m))
            return false;
        const float *ref = &request->hip_position_rad[first];
        if (!(request->hip_torque_mask & mask) && !TargetWithinTravel(ref[0] - ref[1]))
            return false;
    }
    return true;
}

// 就位前后检查激励的两个极值；运行时另外检查每拍的实际值与目标值。
static bool SweepFitsTravel(unsigned side, float amplitude)
{
    const unsigned front = 2u * side;
    const ChassisLeg *leg = &robot.chassis->legs[side];
    const float excursion = amplitude * (JointPhase(front) - JointPhase(front + 1u));
    if (!leg->geometry_valid || !WithinHipTravel(leg->length_m))
        return false;
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float delta = kSplitBatch ? DeltaAtLength(PositionLength()) : leg->hip_delta_rad;
        const float offset = kSplitBatch
                                 ? SplitExcursion(sign * amplitude, delta) * (JointPhase(front) - JointPhase(front + 1u))
                                 : sign * excursion;
        if (!TargetWithinTravel(delta + offset))
            return false;
    }
    return true;
}

static bool TrialCanStart(float parameter)
{
    if (!(parameter > 0.0f) || (SYSID_EXPERIMENT == SYSID_HIP_TRIANGLE && !(HIP_TRIANGLE_RAD > 0.0f)))
        return false;

    if (SYSID_EXPERIMENT == SYSID_HIP_RAMP && SYSID_REAL_HARDWARE && HIP_MOTION_RAD_S <= 0.0f)
        return false;
    if (SYSID_EXPERIMENT == SYSID_WHEEL_CURRENT_RAMP &&
        (WHEEL_RAMP_MAX_A <= 0.0f || (SYSID_REAL_HARDWARE && WHEEL_MOTION_RAD_S <= 0.0f)))
        return false;

    if (!SYSID_IS_HIP(SYSID_EXPERIMENT))
        return true;

    for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
    {
        if (!(SYSID_JOINT_MASK & (1u << i)))
            continue;
        if (!SYSID_REAL_HARDWARE)
        {
            robot.hip_workpoint_rad[i] = chassis_init_config.hip[i].center_rad;
            continue;
        }
        if (!robot.chassis)
            return false;
        const ChassisJointFeedback *fb = &robot.chassis->legs[i / 2u].joint[i % 2u];
        if (!fb->valid || !isfinite(fb->q_rad))
            return false;
        robot.hip_workpoint_rad[i] = fb->q_rad;
    }
    if (!SYSID_REAL_HARDWARE && HasFixedSwing())
    {
        const unsigned first = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT_FRONT : CHASSIS_RIGHT_FRONT;
        const float a = chassis_init_config.geometry.first_m, b = chassis_init_config.geometry.second_m;
        const float length = PositionLength();
        const float half_delta = -acosf((length * length + a * a - b * b) / (2.0f * length * a));
        const float mean = PI * 0.5f + WorkpointSwingRad();
        robot.hip_workpoint_rad[first] = mean + half_delta;
        robot.hip_workpoint_rad[first + 1u] = mean - half_delta;
        return isfinite(half_delta);
    }
    if (SYSID_REAL_HARDWARE && (SYSID_EXPERIMENT == SYSID_HIP || SYSID_EXPERIMENT == SYSID_HIP_BATCH ||
                               SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT)) &&
        SYSID_JOINT_MASK != kAllJoints)
    {
        const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
        const ChassisLeg *leg = &robot.chassis->legs[side];
        const float length = PositionLength();
        const float a = length_pid_config.first_m, b = length_pid_config.second_m;
        const float target_delta = -2.0f * acosf((length * length + a * a - b * b) / (2.0f * length * a));
        if (!leg->geometry_valid || !isfinite(target_delta) || !isfinite(leg->hip_delta_rad) ||
            leg->hip_delta_rad >= 0.0f || leg->hip_delta_rad <= -PI ||
            !WithinHipTravel(leg->length_m) || !WithinHipTravel(length))
            return false;
        sweep_half_delta_change = 0.5f * (target_delta - leg->hip_delta_rad);
        sweep_mean_change = 0.0f;
        if (HasFixedSwing())
        {
            const float angle = WorkpointSwingRad();
            if (!isfinite(leg->angle_rad))
                return false;
            sweep_mean_change = remainderf(angle - leg->angle_rad, 2.0f * PI);
        }
        return true;
    }
    if (SYSID_REAL_HARDWARE)
        for (unsigned side = 0; side < CHASSIS_LEG_COUNT; ++side)
        {
            const float span = SYSID_EXPERIMENT == SYSID_HIP_TRIANGLE ? HIP_TRIANGLE_RAD :
                               SYSID_EXPERIMENT == SYSID_HIP_STATIC || SYSID_EXPERIMENT == SYSID_HIP_RAMP ?
                                   0.0f : parameter;
            if ((SYSID_TEST_SIDES & (1u << side)) && !SweepFitsTravel(side, span))
                return false;
        }
    return true;
}

static void BuildHipRequest(ChassisRequest *request, float position)
{
    request->enabled = SYSID_REAL_HARDWARE;
    for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
        if (SYSID_JOINT_MASK & (1u << i))
            request->hip_position_rad[i] = robot.hip_workpoint_rad[i] + JointPhase(i) * position;
}

static float BiasUpdateInterval(uint64_t now_us)
{
    const float dt = fminf((float)(now_us - sweep_bias_time_us) * 1e-6f, 2.0f / SYSID_CONTROL_HZ);
    sweep_bias_time_us = now_us;
    return dt;
}

static float IntegrateHoldingBias(unsigned axis, float ref, float bias, float dt, float gain)
{
    const ChassisJointFeedback *fb = &robot.chassis->legs[axis / 2u].joint[axis % 2u];
    const float error = remainderf(ref - fb->q_rad, 2.0f * PI);
    const float pd = chassis_init_config.hip[axis].kp_nm_per_rad * error -
                     chassis_init_config.hip[axis].kd_nm_per_rad_s * fb->qd_rad_s;
    const float limit = fminf(chassis_init_config.hip[axis].max_torque_nm, DM_T_MAX_J8009P);
    // Integrate only into available command headroom; allow unwinding in the opposite direction.
    const float change = float_constrain(gain * dt * error,
                                         fminf(0.0f, -limit - pd - bias), fmaxf(0.0f, limit - pd - bias));
    return float_constrain(bias + change, -limit, limit);
}

static float UpdateHoldingBias(unsigned axis, float ref, float bias, float dt)
{
    return IntegrateHoldingBias(axis, ref, bias, dt, HIP_SWEEP_BIAS_GAIN);
}

static void PositionSingleLeg(ChassisRequest *request, uint64_t now_us, float peak_amplitude)
{
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const unsigned first = 2u * side;
    const ChassisLeg *leg = &robot.chassis->legs[side];
    const uint64_t elapsed = now_us - start_us;
    if (!leg->geometry_valid || !leg->joint[0].valid || !leg->joint[1].valid ||
        elapsed >= HIP_SWEEP_POSITION_TIMEOUT_US)
    {
        robot.state = SYSID_STATE_FAULT;
        return;
    }
    float u = fminf((float)elapsed * 1e-6f / HIP_SWEEP_POSITIONING_S, 1.0f);
    const bool at_end = u >= 1.0f;
    u = u * u * (3.0f - 2.0f * u);
    const float dt = BiasUpdateInterval(now_us);
    bool settled = at_end && fabsf(leg->length_m - PositionLength()) <= 0.007f &&
                   !robot.chassis->clipped;
    if (HasFixedSwing())
        settled = settled && fabsf(remainderf(leg->angle_rad -
            WorkpointSwingRad(), 2.0f * PI)) <= 3.0f * (PI / 180.0f);
    for (unsigned j = 0; j < 2u; ++j)
    {
        const float change = j == CHASSIS_FRONT ? sweep_half_delta_change : -sweep_half_delta_change;
        const float ref = robot.hip_workpoint_rad[first + j] + u * (sweep_mean_change + change);
        const ChassisJointFeedback *fb = &leg->joint[j];
        robot.hold_bias_nm[j] = UpdateHoldingBias(first + j, ref, robot.hold_bias_nm[j], dt);
        request->hip_position_rad[first + j] = ref;
        request->hip_torque_nm[first + j] = robot.hold_bias_nm[j];
        settled = settled && fabsf(fb->qd_rad_s) < HIP_MOTION_RAD_S;
    }
    request->enabled = true;
    if (!settled)
        stable_since_us = 0;
    else if (!stable_since_us)
        stable_since_us = now_us;
    else if (now_us - stable_since_us >= 250000u && SweepFitsTravel(side, peak_amplitude))
    {
        robot.hip_workpoint_rad[first] = request->hip_position_rad[first];
        robot.hip_workpoint_rad[first + 1u] = request->hip_position_rad[first + 1u];
        for (unsigned j = 0; j < 2u; ++j)
            grid_hold_bias_nm[j] = robot.hold_bias_nm[j];
        robot.phase = SYSID_PHASE_BASELINE;
        start_us = now_us;
    }
}

static void BuildWheelRequest(ChassisRequest *request, float reference, bool current_mode)
{
    request->enabled = SYSID_REAL_HARDWARE;
    request->wheel_current_mode = current_mode;
    for (unsigned side = 0; side < CHASSIS_LEG_COUNT; ++side)
        if (SYSID_WHEEL_MASK & (1u << side))
            request->wheel_reference[side] = reference;
}

static void RunWheelIdent(ChassisRequest *request, uint64_t now_us, int first_direction)
{
    static uint64_t moving_since[CHASSIS_LEG_COUNT];
    static bool started[CHASSIS_LEG_COUNT];
    float t = 0.0f;
    const unsigned point = WheelIdentStage(now_us - start_us, &t);
    if (point == 0u)
    {
        robot.phase = SYSID_PHASE_RECOVERY;
        robot.state = SYSID_STATE_FINISHED;
        return;
    }
    const WheelSegment stage = WheelIdentSegment(point);
    const int direction = first_direction * WheelIdentSign(point);
    if (point != robot.workpoint_id && stage.kind == WHEEL_BREAKAWAY)
    {
        memset(moving_since, 0, sizeof(moving_since));
        memset(started, 0, sizeof(started));
    }
    robot.workpoint_id = point;
    const bool current_mode = stage.kind == WHEEL_BREAKAWAY || stage.kind == WHEEL_CURRENT_PULSE ||
                              stage.kind == WHEEL_ZERO_CURRENT || stage.kind == WHEEL_REST;
    robot.phase = stage.kind == WHEEL_ZERO_CURRENT || stage.kind == WHEEL_REST ? SYSID_PHASE_RECOVERY :
                  stage.kind == WHEEL_SPEED_HOLD && stage.value == 0 ? SYSID_PHASE_BASELINE : SYSID_PHASE_EXCITE;
    BuildWheelRequest(request, direction * WheelIdentReference(&stage, t), current_mode);
    if (stage.kind != WHEEL_BREAKAWAY || !SYSID_REAL_HARDWARE)
        return;
    // Stop each ramp independently after sustained motion, so the first wheel
    // can coast while the other is still measuring its breakaway current.
    for (unsigned i = 0; i < CHASSIS_LEG_COUNT; ++i)
    {
        if (!(SYSID_WHEEL_MASK & (1u << i)))
            continue;
        const ChassisWheelFeedback *fb = &robot.chassis->legs[i].wheel_feedback;
        if (fb->valid && fb->updated && !started[i])
        {
            if (direction * fb->speed_rad_s < 0.25f)
                moving_since[i] = 0;
            else if (!moving_since[i])
                moving_since[i] = fb->feedback_time_us;
            else if (fb->feedback_time_us - moving_since[i] >= 60000u)
                started[i] = true;
        }
        if (started[i])
            request->wheel_reference[i] = 0.0f;
    }
}

static void RunLegLength(ChassisRequest *request, float dial)
{
    robot.length_target_m = LegLengthTarget(dial, kRemoteDialFullScale, &length_pid_config);
    if (!SYSID_REAL_HARDWARE)
        return;

    for (unsigned side = 0; side < CHASSIS_LEG_COUNT; ++side)
    {
        const unsigned first = 2u * side;
        if (!(SYSID_JOINT_MASK & (3u << first)))
            continue;

        const ChassisLeg *leg = &robot.chassis->legs[side];
        LegLengthState *state = &length_state[side];
        // 腿长和长度雅可比只依赖角差，使用底盘对齐过的装配分支。
        const float q[2] = {leg->hip_delta_rad, 0.0f};
        const float qd[2] = {leg->joint[CHASSIS_FRONT].qd_rad_s, leg->joint[CHASSIS_REAR].qd_rad_s};
        if (!leg->geometry_valid || !LegLengthGeometry(&length_pid_config, q, qd, state) ||
            !LegLengthStep(&length_pid_config, robot.length_target_m, state))
        {
            robot.state = SYSID_STATE_FAULT;
            return;
        }
        request->hip_torque_nm[first] = state->torque_nm[CHASSIS_FRONT];
        request->hip_torque_nm[first + 1u] = state->torque_nm[CHASSIS_REAR];
    }
    request->hip_torque_mask = SYSID_JOINT_MASK;
    request->enabled = true;
}

static void RecordHoldingTorque(uint64_t now_us)
{
    if (!SYSID_REAL_HARDWARE)
        return;
    const unsigned mask = SYSID_JOINT_MASK;
    bool stable = robot.chassis->enabled && !robot.chassis->clipped;
    for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
    {
        if (!(mask & (1u << i)))
            continue;
        const ChassisJointFeedback *fb = &robot.chassis->legs[i / 2u].joint[i % 2u];
        if (!fb->valid || fabsf(fb->qd_rad_s) >= HIP_MOTION_RAD_S)
            stable = false;
    }
    if (!stable)
    {
        for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
            hold_sum_nm[i] = 0.0f;
        hold_samples = 0;
        stable_since_us = 0;
        return;
    }
    if (!stable_since_us)
        stable_since_us = now_us;
    ++hold_samples;
    for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
        if (mask & (1u << i))
            hold_sum_nm[i] += robot.chassis->legs[i / 2u].joint[i % 2u].command_torque_nm;
}

static bool MotionDetected(bool hip, int direction, uint64_t now_us)
{
    if (!SYSID_REAL_HARDWARE)
        return false;
    unsigned observed = 0;
    if (hip)
    {
        for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
        {
            if (!(SYSID_JOINT_MASK & (1u << i)) || !JointPhase(i))
                continue;
            const ChassisJointFeedback *fb = &robot.chassis->legs[i / 2u].joint[i % 2u];
            if (fb->qd_rad_s * JointPhase(i) * direction >= HIP_MOTION_RAD_S)
                observed |= 1u << i;
        }
    }
    else
    {
        for (unsigned i = 0; i < CHASSIS_LEG_COUNT; ++i)
            if ((SYSID_WHEEL_MASK & (1u << i)) &&
                robot.chassis->legs[i].wheel_feedback.speed_rad_s * direction >= WHEEL_MOTION_RAD_S)
                observed |= 1u << i;
    }
    if (!observed || !(moving_mask & observed))
    {
        moving_mask = observed;
        moving_since_us = now_us;
        return false;
    }
    moving_mask &= observed;
    return (float)(now_us - moving_since_us) * 1.0e-6f >= MOTION_CONFIRMATION_S;
}

// Each split-batch breakaway direction starts from a freshly balanced workpoint.
static bool PrepareSplitRamp(ChassisRequest *request, uint64_t now_us)
{
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const unsigned first = 2u * side;
    const ChassisLeg *leg = &robot.chassis->legs[side];
    const float dt = BiasUpdateInterval(now_us);
    bool at_target = fabsf(leg->length_m - PositionLength()) <= (robot.workpoint_id == 2u ? 0.004f : 0.003f);
    BuildHipRequest(request, 0.0f);
    for (unsigned j = 0; j < 2u; ++j)
    {
        const float ref = request->hip_position_rad[first + j];
        robot.hold_bias_nm[j] = UpdateHoldingBias(first + j, ref, robot.hold_bias_nm[j], dt);
        at_target = at_target && fabsf(remainderf(ref - leg->joint[j].q_rad, 2.0f * PI)) <= 0.020f;
    }
    robot.phase = SYSID_PHASE_BASELINE;
    if (!at_target)
    {
        hold_samples = 0;
        stable_since_us = 0;
        memset(hold_sum_nm, 0, sizeof(hold_sum_nm));
    }
    else
    {
        if (!hold_samples)
            stable_since_us = 0;
        RecordHoldingTorque(now_us);
    }
    if (hold_samples && now_us - stable_since_us >= 250000u)
    {
        for (unsigned j = 0; j < 2u; ++j)
            hold_sum_nm[first + j] /= hold_samples;
        probe_start_length = leg->length_m;
        probe_start_angle = leg->joint[robot.hip_pattern].q_rad;
        probe_start_us = now_us;
        return true;
    }
    if (now_us - start_us >= HIP_SWEEP_POSITION_TIMEOUT_US)
    {
        robot.phase = SYSID_PHASE_UNSETTLED;
        robot.state = SYSID_STATE_FINISHED;
    }
    return false;
}

static bool EndSplitRamp(int direction)
{
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const ChassisLeg *leg = &robot.chassis->legs[side];
    const ChassisJointFeedback *fb = &leg->joint[robot.hip_pattern];
    const int sign = JointPhase(2u * side + robot.hip_pattern) * direction;
    const float displacement = sign * remainderf(fb->q_rad - probe_start_angle, 2.0f * PI);
    if (fabsf(leg->length_m - probe_start_length) >= 0.005f)
        robot.phase = SYSID_PHASE_UNSETTLED;
    else
    {
        if (fb->updated)
            probe_motion_frames = sign * fb->qd_rad_s >= HIP_MOTION_RAD_S ? probe_motion_frames + 1u : 0u;
        if (probe_motion_frames < 3u || displacement < 0.002f)
            return false;
        robot.phase = SYSID_PHASE_MOTION_DETECTED;
    }
    robot.state = SYSID_STATE_FINISHED;
    return true;
}

static void RunRamp(ChassisRequest *request, float parameter, float elapsed_s, uint64_t now_us, bool hip, int direction)
{
    float ramp_s = elapsed_s - STEP_BASELINE_S;
    const bool split_hip = hip && kSplitBatch && SYSID_REAL_HARDWARE;
    if (split_hip)
    {
        if (!probe_start_us && !PrepareSplitRamp(request, now_us))
            return;
        ramp_s = (float)(now_us - probe_start_us) * 1.0e-6f;
    }
    else if (ramp_s < 0.0f)
    {
        robot.phase = SYSID_PHASE_BASELINE;
        if (hip)
        {
            BuildHipRequest(request, 0.0f);
            // 用启动结束前的稳定时间窗，配平力矩来自限幅后的有效保持指令。
            if (-ramp_s <= 2.0f * HIP_HOLD_AVERAGE_S)
                RecordHoldingTorque(now_us);
        }
        else
            BuildWheelRequest(request, 0.0f, true);
        return;
    }

    if (!split_hip && robot.phase == SYSID_PHASE_BASELINE && hip && SYSID_REAL_HARDWARE)
    {
        RecordHoldingTorque(now_us);
        if (!hold_samples || (float)(now_us - stable_since_us) * 1.0e-6f < HIP_HOLD_AVERAGE_S)
        {
            if (SYSID_EXPERIMENT == SYSID_HIP_BATCH)
            {
                robot.phase = SYSID_PHASE_UNSETTLED;
                robot.state = SYSID_STATE_FINISHED;
            }
            else
                robot.state = SYSID_STATE_FAULT;
            return;
        }
        for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
            hold_sum_nm[i] /= hold_samples;
    }
    robot.phase = SYSID_PHASE_EXCITE;
    if (split_hip && EndSplitRamp(direction))
        return;
    if (!split_hip && MotionDetected(hip, direction, now_us))
    {
        robot.phase = SYSID_PHASE_MOTION_DETECTED;
        robot.state = SYSID_STATE_FINISHED;
        return;
    }

    float magnitude = parameter * ramp_s;
    if (!hip)
    {
        if (magnitude > WHEEL_RAMP_MAX_A)
        {
            robot.state = SYSID_STATE_FINISHED;
            return;
        }
        BuildWheelRequest(request, direction * magnitude, true);
        return;
    }

    // Signed headroom from this run's holding command to each active motor's absolute limit.
    float headroom_nm = INFINITY;
    for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
    {
        const int sign = JointPhase(i) * direction;
        if ((SYSID_JOINT_MASK & (1u << i)) && sign)
        {
            const float limit_nm = fminf(chassis_init_config.hip[i].max_torque_nm, DM_T_MAX_J8009P);
            headroom_nm = fminf(headroom_nm, limit_nm - sign * hold_sum_nm[i]);
        }
    }
    headroom_nm = fmaxf(0.0f, headroom_nm);
    if (magnitude > headroom_nm + parameter * MOTION_CONFIRMATION_S)
    {
        robot.phase = SYSID_PHASE_TORQUE_LIMIT;
        robot.state = SYSID_STATE_FINISHED;
        return;
    }
    magnitude = fminf(magnitude, headroom_nm);
    BuildHipRequest(request, 0.0f);
    for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
    {
        if (!(SYSID_JOINT_MASK & (1u << i)) || !JointPhase(i))
            continue;
        request->hip_torque_mask |= 1u << i;
        request->hip_torque_nm[i] = hold_sum_nm[i] + JointPhase(i) * direction * magnitude;
    }
}

static void FinishLoadMap(void)
{
    load_points = 0;
    for (unsigned row = 0; row < 10u; ++row)
    {
        const GridLoadSamples *a = &grid_load[row][0], *b = &grid_load[row][1];
        // The split protocol counts complete holds; the continuous protocol counts fresh frames.
        const unsigned minimum = kSplitBatch ? 1u : SYSID_CONTROL_HZ / 2u;
        if (a->count < minimum || b->count < minimum)
            continue;
        const float delta = 0.5f * (a->delta_sum / a->count + b->delta_sum / b->count);
        if (load_points && delta <= load_delta[load_points - 1u])
            continue;
        load_delta[load_points] = delta;
        load_torque[load_points++] = 0.5f * (a->torque_sum / a->count + b->torque_sum / b->count);
    }
}

static float GridDifferentialTorque(float delta)
{
    delta = load_delta[0] + remainderf(delta - load_delta[0], 2.0f * PI);
    if (delta <= load_delta[0])
        return load_torque[0];
    for (unsigned i = 1; i < load_points; ++i)
        if (delta <= load_delta[i])
        {
            const float u = (delta - load_delta[i - 1u]) / (load_delta[i] - load_delta[i - 1u]);
            return load_torque[i - 1u] + u * (load_torque[i] - load_torque[i - 1u]);
        }
    return load_torque[load_points - 1u];
}

// Each of 100 poses has two 2 s holds, approached from opposite relative-angle directions.
static void GridPose(unsigned side, unsigned visit, bool approach, float target[2])
{
    const unsigned row = visit / 20u;
    unsigned column = (visit / 2u) % 10u;
    if (row % 2u)
        column = 9u - column;
    const float length = HIP_GRID_SHORT_M + (HIP_GRID_LONG_M - HIP_GRID_SHORT_M) * (float)row / 9.0f;
    const float first = chassis_init_config.geometry.first_m, second = chassis_init_config.geometry.second_m;
    const float delta = -2.0f * acosf((length * length + first * first - second * second) / (2.0f * length * first));
    const float *center = &robot.hip_workpoint_rad[2u * side];
    const float branch = chassis_init_config.hip[2u * side].center_rad - chassis_init_config.hip[2u * side+1u].center_rad;
    const float start_delta = branch + remainderf(center[0] - center[1] - branch, 2.0f * PI);
    const float swing = HIP_GRID_SWING_RAD * (2.0f * (float)column / 9.0f - 1.0f);
    const float preload = approach ? (visit % 2u ? -0.02f : 0.02f) : 0.0f;
    target[0] = center[0] + swing + 0.5f * (delta - start_delta) + preload;
    target[1] = center[1] + swing - 0.5f * (delta - start_delta) - preload;
}

static void RunStatic(ChassisRequest *request, float elapsed_s, SysIdMode mode, uint64_t now_us)
{
    if (mode == SYSID_MODE_STATIC_HOLD)
    {
        robot.phase = SYSID_PHASE_BASELINE;
        BuildHipRequest(request, 0.0f);
        return;
    }
    const unsigned visit = (unsigned)(elapsed_s / 5.0f);
    if (visit >= 200u)
    {
        // Return from the last grid target to the batch workpoint before switching experiments.
        if (SYSID_EXPERIMENT == SYSID_HIP_BATCH && elapsed_s < 1002.0f)
        {
            const unsigned s = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
            float last[2];
            GridPose(s, 199u, false, last);
            float u = (elapsed_s - 1000.0f) * 0.5f;
            u = u*u*(3.0f - 2.0f*u);
            BuildHipRequest(request, 0.0f);
            for (unsigned j = 0; j < 2u; ++j)
            {
                request->hip_position_rad[2u*s+j] = last[j] + u*(robot.hip_workpoint_rad[2u*s+j] - last[j]);
                // RunHipBatch adds the workpoint bias. Fade only the extra grid bias on the return.
                request->hip_torque_nm[2u*s+j] = (1.0f - u) * (grid_hold_bias_nm[j] - robot.hold_bias_nm[j]);
            }
            robot.phase = SYSID_PHASE_RECOVERY;
            return;
        }
        robot.state = SYSID_STATE_FINISHED;
        return;
    }
    const float within = elapsed_s - 5.0f * (float)visit;
    robot.phase = within < 3.0f ? SYSID_PHASE_EXCITE : SYSID_PHASE_BASELINE;
    request->enabled = SYSID_REAL_HARDWARE;
    const bool balance_grid = SYSID_REAL_HARDWARE && SYSID_EXPERIMENT == SYSID_HIP_BATCH && kBaselineFirst;
    const float dt = balance_grid ? BiasUpdateInterval(now_us) : 0.0f;
    for (unsigned s = 0; s < CHASSIS_LEG_COUNT; ++s)
    {
        if (!(SYSID_TEST_SIDES & (1u << s)))
            continue;
        float from[2], to[2];
        if (within >= 2.0f)
            GridPose(s, visit, true, from);
        else if (visit)
            GridPose(s, visit - 1u, false, from);
        else
        {
            from[0] = robot.hip_workpoint_rad[2u*s];
            from[1] = robot.hip_workpoint_rad[2u*s+1u];
        }
        GridPose(s, visit, within < 2.0f, to);
        float u = within < 2.0f ? within * 0.5f : fminf(within - 2.0f, 1.0f);
        u = u*u*(3.0f - 2.0f*u);
        for (unsigned j = 0; j < 2u; ++j)
        {
            const unsigned axis = 2u*s+j;
            const float ref = from[j] + u*(to[j] - from[j]);
            request->hip_position_rad[axis] = ref;
            if (balance_grid)
            {
                // Freeze the last second of each hold, including the entire 0.5 s analysis window.
                if (within < 4.0f)
                    grid_hold_bias_nm[j] = UpdateHoldingBias(axis, ref, grid_hold_bias_nm[j], dt);
                request->hip_torque_nm[axis] = grid_hold_bias_nm[j] - robot.hold_bias_nm[j];
            }
        }
        if (balance_grid && within >= 4.5f)
        {
            const ChassisLeg *leg = &robot.chassis->legs[s];
            const ChassisJointFeedback *f = &leg->joint[0], *r = &leg->joint[1];
            if (leg->geometry_valid && !robot.chassis->clipped && f->updated && r->updated &&
                fabsf(f->qd_rad_s) < HIP_MOTION_RAD_S && fabsf(r->qd_rad_s) < HIP_MOTION_RAD_S &&
                isfinite(leg->hip_delta_rad) && isfinite(f->tau_nm) && isfinite(r->tau_nm))
            {
                GridLoadSamples *bin = &grid_load[visit / 20u][visit % 2u];
                bin->delta_sum += leg->hip_delta_rad;
                bin->torque_sum += 0.5f * (f->tau_nm - r->tau_nm);
                ++bin->count;
            }
        }
    }
}

static bool ShortTriangle(void)
{
    return kSplitBatch && SYSID_REAL_HARDWARE && (robot.workpoint_id == 3u || robot.workpoint_id == 4u);
}

// The two 1 rad/s captures are complete and remain reference repeats.
static bool RightSlowMakeupTriangle(void)
{
    return kSplitBatch && kRightTriangleMakeup && robot.workpoint_id == 4u &&
           kHipTests[batch_index].trial == SYSID_HIP_TRIANGLE &&
           kHipTests[batch_index].mode != SYSID_MODE_HIP_TRIANGLE_10;
}

// Rebalance BOTH axes at the actual center before starting the waveform clock.
static bool PrepareTriangleCenter(ChassisRequest *request, uint64_t now_us)
{
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const unsigned first = 2u * side;
    const ChassisLeg *leg = &robot.chassis->legs[side];
    BuildHipRequest(request, 0.0f);
    robot.phase = SYSID_PHASE_BASELINE;
    const float dt = BiasUpdateInterval(now_us);
    bool settled = fabsf(leg->length_m - PositionLength()) <= 0.004f && !robot.chassis->clipped;
    for (unsigned j = 0; j < 2u; ++j)
    {
        const ChassisJointFeedback *fb = &leg->joint[j];
        const float ref = request->hip_position_rad[first + j];
        if (fb->updated)
        {
            // Speed up bias convergence only while stationary outside the length tolerance.
            const bool stalled = RightSlowMakeupTriangle() && fabsf(leg->length_m - PositionLength()) > 0.004f &&
                                 fabsf(fb->qd_rad_s) < HIP_MOTION_RAD_S;
            const float gain = stalled ? 2.0f * HIP_SWEEP_BIAS_GAIN : HIP_SWEEP_BIAS_GAIN;
            robot.hold_bias_nm[j] = IntegrateHoldingBias(first + j, ref, robot.hold_bias_nm[j], dt, gain);
        }
        settled = settled && fb->updated && fabsf(remainderf(ref - fb->q_rad, 2.0f * PI)) <= 0.020f &&
                  fabsf(fb->qd_rad_s) < HIP_MOTION_RAD_S;
    }
    if (!settled)
        triangle_center_since_us = 0;
    else if (!triangle_center_since_us)
        triangle_center_since_us = now_us;
    else if (now_us - triangle_center_since_us >= 250000u)
    {
        triangle_center_ready = true;
        start_us = now_us;
        return true;
    }
    if (now_us - start_us >= HIP_SWEEP_POSITION_TIMEOUT_US)
    {
        robot.phase = SYSID_PHASE_UNSETTLED;
        robot.state = SYSID_STATE_FINISHED;
    }
    return false;
}

// Seven monotone strokes: center/high/low/high/low/high/low/center.
static void RunTrackedMakeup(ChassisRequest *request, float speed, uint64_t now_us)
{
    const ChassisLeg *leg = &robot.chassis->legs[CHASSIS_RIGHT];
    const unsigned axis = robot.hip_pattern == SYSID_HIP_FRONT ? CHASSIS_FRONT : CHASSIS_REAR;
    const float sign = axis == CHASSIS_FRONT ? 1.0f : -1.0f;
    const float low = DeltaAtLength(0.192f) - DeltaAtLength(PositionLength());
    const float high = low + 0.24f;
    const unsigned last = 2u * TRIANGLE_CYCLES;
    const float endpoint = makeup_leg == last ? 0.0f : (makeup_leg % 2u ? low : high);
    if (!makeup_tick_us)
        makeup_leg_start_us = makeup_tick_us = now_us;
    const float dt = fminf((float)(now_us - makeup_tick_us) * 1e-6f, 2.0f / SYSID_CONTROL_HZ);
    makeup_tick_us = now_us;
    BuildHipRequest(request, sign * makeup_offset);
    const unsigned first = CHASSIS_RIGHT_FRONT;
    const float front_error = remainderf(request->hip_position_rad[first] - leg->joint[0].q_rad, 2.0f * PI);
    const float rear_error = remainderf(request->hip_position_rad[first + 1u] - leg->joint[1].q_rad, 2.0f * PI);
    const float swing_error = 0.5f * (front_error + rear_error);
    const bool fresh = leg->joint[0].updated && leg->joint[1].updated;
    robot.phase = SYSID_PHASE_EXCITE;
    // Length and swing jointly describe the endpoint. A shared hip angle error
    // must not reject a stationary wheel already at the requested length.
    const float target_delta = DeltaAtLength(PositionLength()) + endpoint;
    const float endpoint_q[2] = {target_delta, 0.0f}, zero_speed[2] = {0};
    LegLengthState target;
    if (fresh && makeup_offset == endpoint &&
        LegLengthGeometry(&length_pid_config, endpoint_q, zero_speed, &target) &&
        fabsf(leg->length_m - target.length_m) <= 0.003f && fabsf(swing_error) <= 0.022f &&
        fabsf(leg->joint[0].qd_rad_s) < 0.12f && fabsf(leg->joint[1].qd_rad_s) < 0.12f)
    {
        if (makeup_leg == last)
        {
            robot.state = SYSID_STATE_FINISHED;
            return;
        }
        ++makeup_leg;
        makeup_leg_start_us = now_us;
        return;
    }
    if (now_us - makeup_leg_start_us >= HIP_SWEEP_POSITION_TIMEOUT_US)
    {
        robot.phase = SYSID_PHASE_UNSETTLED;
        robot.state = SYSID_STATE_FINISHED;
        return;
    }
    // Traverse the interior at the specified reference speed. Wait for the measured
    // endpoint before reversing; the short-travel guard and stroke timeout still apply.
    const float dir = endpoint >= makeup_offset ? 1.0f : -1.0f;
    const float remaining = fabsf(endpoint - makeup_offset);
    const float step = fresh ? fminf(speed * dt, remaining) : 0.0f;
    makeup_offset = step >= remaining ? endpoint : makeup_offset + dir * step;
    BuildHipRequest(request, sign * makeup_offset);
    if (step > 0.0f && dt > 0.0f)
    {
        // Chassis applies -Kd*qdot. Add Kd*qdot_ref on the driven hip only and
        // fade it during the last 0.02 rad so holding a vertex has zero velocity demand.
        const unsigned driven = first + axis;
        const float taper = fminf(remaining / 0.020f, 1.0f);
        request->hip_torque_nm[driven] += chassis_init_config.hip[driven].kd_nm_per_rad_s *
                                          sign * dir * (step / dt) * taper;
    }
}

static void RunTrajectory(ChassisRequest *request, float parameter, uint64_t now_us, SysIdTrial trial, int direction)
{
    const float elapsed_s = (float)(now_us - start_us) * 1.0e-6f;
    switch (trial)
    {
    case SYSID_WHEEL_IDENT:
        RunWheelIdent(request, now_us, direction);
        return;
    case SYSID_WHEEL_ON_PURE_PD:
    case SYSID_RIGHT_PATH_VALIDATION:
    case SYSID_HIP_RADIAL_VALIDATION:
    case SYSID_HIP_PATH_VALIDATION:
    case SYSID_HIP_BATCH: // The batch runner dispatches individual trials.
        robot.state = SYSID_STATE_FAULT;
        return;
    case SYSID_HIP_STATIC:
        RunStatic(request, elapsed_s, SYSID_EXPERIMENT == SYSID_HIP_BATCH ? kHipTests[batch_index].mode : robot.mode,
                  now_us);
        return;
    case SYSID_HIP_RAMP:
    case SYSID_WHEEL_CURRENT_RAMP:
        RunRamp(request, parameter, elapsed_s, now_us, trial == SYSID_HIP_RAMP, direction);
        return;
    case SYSID_HIP:
    case SYSID_WHEEL_SWEEP: {
        float sweep_s = elapsed_s;
        if (trial == SYSID_HIP)
        {
            if (SYSID_EXPERIMENT != SYSID_HIP_BATCH && SYSID_REAL_HARDWARE && SYSID_JOINT_MASK != kAllJoints)
            {
                if (robot.phase == SYSID_PHASE_POSITIONING)
                {
                    PositionSingleLeg(request, now_us, parameter * HIP_SWEEP_HIGH_GAIN);
                    return;
                }
                const unsigned first = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT_FRONT : CHASSIS_RIGHT_FRONT;
                request->hip_torque_nm[first] = robot.hold_bias_nm[0];
                request->hip_torque_nm[first + 1u] = robot.hold_bias_nm[1];
            }
            sweep_s -= HIP_SWEEP_HOLD_S;
            if (sweep_s >= SWEEP_DURATION_S + HIP_SWEEP_HOLD_S)
                break;
            if (sweep_s < 0.0f || sweep_s >= SWEEP_DURATION_S)
            {
                robot.phase = sweep_s < 0.0f ? SYSID_PHASE_BASELINE : SYSID_PHASE_RECOVERY;
                BuildHipRequest(request, 0.0f);
                return;
            }
        }
        else
        {
            sweep_s -= STEP_BASELINE_S;
            if (sweep_s >= SWEEP_DURATION_S + STEP_RECOVERY_S)
            {
                robot.phase = SYSID_PHASE_RECOVERY;
                break;
            }
            if (sweep_s < 0.0f || sweep_s >= SWEEP_DURATION_S)
            {
                robot.phase = sweep_s < 0.0f ? SYSID_PHASE_BASELINE : SYSID_PHASE_RECOVERY;
                BuildWheelRequest(request, 0.0f, false);
                return;
            }
        }
        robot.phase = SYSID_PHASE_EXCITE;
        const float f_rate_hz_s = (SWEEP_END_HZ - SWEEP_START_HZ) / SWEEP_DURATION_S;
        const float phase_rad = 2.0f * PI * sweep_s * (SWEEP_START_HZ + 0.5f * f_rate_hz_s * sweep_s);
        const float edge_s = fminf(sweep_s, SWEEP_DURATION_S - sweep_s);
        float amplitude = parameter;
        if (trial == SYSID_HIP && SYSID_JOINT_MASK != kAllJoints)
        {
            const float hz = SWEEP_START_HZ + f_rate_hz_s * sweep_s;
            const float u = float_constrain((hz - HIP_SWEEP_BOOST_START_HZ) /
                                            (SWEEP_END_HZ - HIP_SWEEP_BOOST_START_HZ), 0.0f, 1.0f);
            float gain = HIP_SWEEP_HIGH_GAIN;
            if (SYSID_EXPERIMENT == SYSID_HIP_BATCH)
            {
                if (kSplitBatch)
                    gain = 1.5f;
                else if (robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE)
                    gain = 1.25f;
                else if (SYSID_SINGLE_NO_SPRING)
                    gain = 1.5f;
            }
            amplitude *= 1.0f + (gain - 1.0f) * u * u * (3.0f - 2.0f * u);
        }
        const float reference =
            direction * amplitude * float_constrain(edge_s / SWEEP_EDGE_S, 0.0f, 1.0f) * sinf(phase_rad);
        if (trial == SYSID_HIP && kSplitBatch)
            BuildSplitExcitation(request, reference, amplitude);
        else if (trial == SYSID_HIP)
            BuildHipRequest(request, reference);
        else
            BuildWheelRequest(request, reference, false);
        return;
    }
    case SYSID_HIP_TRIANGLE: {
        const float peak = kSplitBatch ? (robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE ? 0.11f : 0.12f) :
                           robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE && SYSID_EXPERIMENT == SYSID_HIP_BATCH
                               ? HIP_TRIANGLE_RAD * 0.5f : HIP_TRIANGLE_RAD;
        const float cycle_rad = 4.0f * peak;
        const bool centered = ShortTriangle();
        if (centered && !triangle_center_ready && !PrepareTriangleCenter(request, now_us))
            return;
        if (centered && RightSlowMakeupTriangle())
        {
            RunTrackedMakeup(request, parameter, now_us);
            return;
        }
        const float triangle_s = centered ? (float)(now_us - start_us) * 1e-6f : elapsed_s - STEP_BASELINE_S;
        const float distance_rad = parameter * triangle_s;
        if (distance_rad >= TRIANGLE_CYCLES * cycle_rad)
            break;
        robot.phase = distance_rad < 0.0f ? SYSID_PHASE_BASELINE : SYSID_PHASE_EXCITE;
        const float within_cycle = fmodf(fmaxf(0.0f, distance_rad) + peak, cycle_rad);
        const float offset = within_cycle <= 2.0f * peak ? within_cycle - peak : 3.0f * peak - within_cycle;
        if (kSplitBatch && robot.phase == SYSID_PHASE_EXCITE)
            BuildSplitExcitation(request, direction * offset, peak);
        else
            BuildHipRequest(request, direction * offset);
        return;
    }
    case SYSID_HIP_STEP:
    case SYSID_WHEEL_STEP:
    case SYSID_WHEEL_STEADY:
    case SYSID_WHEEL_COAST: {
        const float hold_s =
            trial == SYSID_HIP_STEP || trial == SYSID_WHEEL_STEP ? STEP_HOLD_S : WHEEL_STEADY_S;
        const bool coast = trial == SYSID_WHEEL_COAST;
        const float hold_end_s = STEP_BASELINE_S + hold_s;
        if (elapsed_s >= hold_end_s + (coast ? WHEEL_COAST_S : STEP_RECOVERY_S))
            break;
        const bool moving = elapsed_s >= STEP_BASELINE_S && elapsed_s < hold_end_s;
        robot.phase = moving                        ? SYSID_PHASE_EXCITE
                      : elapsed_s < STEP_BASELINE_S ? SYSID_PHASE_BASELINE
                                                    : SYSID_PHASE_RECOVERY;
        const float reference = moving ? direction * parameter : 0.0f;
        if (trial == SYSID_HIP_STEP && kSplitBatch && moving)
            BuildSplitExcitation(request, reference, parameter);
        else if (trial == SYSID_HIP_STEP)
            BuildHipRequest(request, reference);
        else
            BuildWheelRequest(request, reference, coast && robot.phase == SYSID_PHASE_RECOVERY);
        return;
    }
    }
    robot.state = SYSID_STATE_FINISHED;
}

static void ResetRampMeasurements(void)
{
    makeup_leg = 0;
    makeup_tick_us = 0;
    makeup_offset = 0.0f;
    triangle_center_ready = false;
    triangle_center_since_us = 0;
    probe_start_us = 0;
    probe_motion_frames = 0;
    hold_samples = moving_mask = 0u;
    stable_since_us = moving_since_us = 0u;
    for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
        hold_sum_nm[i] = 0.0f;
}

// Compare the measured length with the instantaneous command on the measured assembly branch.
static bool ShorteningBeyondTarget(const ChassisLeg *leg, const float ref[2], uint64_t now_us)
{
    if (!leg->joint[0].updated || !leg->joint[1].updated)
        return false;
    if (kHipTests[batch_index].trial == SYSID_HIP_TRIANGLE)
    {
        // Use the short end of the commanded envelope, not the instantaneous
        // tracking error during reversal. Check actual travel on every fresh frame.
        const float center = DeltaAtLength(PositionLength());
        const float peak = robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE ? 0.11f : 0.12f;
        const unsigned first = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT_FRONT : CHASSIS_RIGHT_FRONT;
        const int differential = JointPhase(first) - JointPhase(first + 1u);
        const float offset = differential >= 0 ? -peak : peak;
        const float endpoint[2] = {center + differential * SplitExcursion(offset, center), 0.0f};
        const float zero_speed[2] = {0};
        LegLengthState envelope;
        if (!LegLengthGeometry(&length_pid_config, endpoint, zero_speed, &envelope))
            return true;
        const float floor_m = fmaxf(0.175f, envelope.length_m - 0.005f);
        return leg->length_m <= floor_m;
    }
    if (!length_sample_us || now_us - length_sample_us > 40000u)
    {
        length_sample_us = now_us;
        length_sample_m = leg->length_m;
        return false;
    }
    if (now_us - length_sample_us < 20000u)
        return false;
    const float change = leg->length_m - length_sample_m;
    length_sample_us = now_us;
    length_sample_m = leg->length_m;
    if (robot.workpoint_id == 4u && kHipTests[batch_index].trial == SYSID_HIP &&
        robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE && leg->length_m > 0.175f)
        return false;
    const float q[2] = {leg->hip_delta_rad + remainderf(ref[0] - ref[1] - leg->hip_delta_rad, 2.0f * PI), 0.0f};
    const float zero_speed[2] = {0};
    LegLengthState target;
    return LegLengthGeometry(&length_pid_config, q, zero_speed, &target) &&
           target.length_m - leg->length_m > 0.010f && change < -0.0004f;
}

static void RunHipBatch(ChassisRequest *request, uint64_t now_us)
{
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const unsigned first = 2u * side;
    const float span = fmaxf(HIP_TRIANGLE_RAD, HIP_STEP_RAD);
    const float positioning_span = kSplitBatch ? 0.135f :
                                   robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE ? 0.5f * span : span;
    if (robot.phase == SYSID_PHASE_POSITIONING)
    {
        PositionSingleLeg(request, now_us, positioning_span);
        if (cold_grid_pending && robot.phase == SYSID_PHASE_BASELINE)
        {
            PairedGridReset(&cold_grid, now_us, &robot.chassis->legs[side]);
            robot.static_visit_id = PairedGridVisitId(SYSID_BATCH_PART - 1u, 0u);
            robot.phase = SYSID_PHASE_EXCITE;
            cold_grid_pending = false;
            cold_grid_running = true;
        }
        return;
    }
    if (SYSID_REAL_HARDWARE)
    {
        const ChassisLeg *leg = &robot.chassis->legs[side];
        if (!leg->geometry_valid || !leg->joint[0].valid || !leg->joint[1].valid ||
            leg->length_m <= length_pid_config.minimum_m || leg->length_m >= length_pid_config.maximum_m)
        {
            robot.state = SYSID_STATE_FAULT;
            return;
        }
    }
    if (cold_grid_running)
    {
        const ChassisLeg *leg = &robot.chassis->legs[side];
        static GridLoadSamples visit_load;
        const unsigned visit = cold_grid.visit;
        request->enabled = true;
        const bool done = PairedGridRun(&cold_grid, SYSID_BATCH_PART - 1u, now_us, leg, robot.chassis->clipped,
                                        &request->hip_position_rad[first], &request->hip_torque_nm[first]);
        if (cold_grid.visit != visit)
        {
            // Commit one equally weighted mean per completed, accepted hold. Discard partial retries.
            if (visit_load.count && robot.phase == SYSID_PHASE_BASELINE)
            {
                GridLoadSamples *bin = &grid_load[PairedGridRow(SYSID_BATCH_PART - 1u, visit)][visit % 2u];
                bin->delta_sum += visit_load.delta_sum / visit_load.count;
                bin->torque_sum += visit_load.torque_sum / visit_load.count;
                ++bin->count;
            }
            visit_load = (GridLoadSamples){0};
        }
        else if (cold_grid.phase == PAIRED_GRID_ACCEPTED && isfinite(leg->joint[0].tau_nm) && isfinite(leg->joint[1].tau_nm))
        {
            visit_load.delta_sum += leg->hip_delta_rad;
            visit_load.torque_sum += 0.5f * (leg->joint[0].tau_nm - leg->joint[1].tau_nm);
            ++visit_load.count;
        }
        else
            visit_load = (GridLoadSamples){0};
        if (!done)
        {
            robot.static_visit_id = PairedGridVisitId(SYSID_BATCH_PART - 1u, cold_grid.visit);
            robot.phase = cold_grid.phase == PAIRED_GRID_ACCEPTED ? SYSID_PHASE_BASELINE :
                          cold_grid.phase == PAIRED_GRID_REJECTED ? SYSID_PHASE_UNSETTLED : SYSID_PHASE_EXCITE;
            return;
        }
        cold_grid_running = false;
        FinishLoadMap();
        for (unsigned j = 0; j < 2u; ++j)
            robot.hold_bias_nm[j] = leg->joint[j].command_torque_nm;
        if (!TrialCanStart(span))
        {
            request->enabled = false;
            robot.state = SYSID_STATE_FAULT;
            return;
        }
        ResetRampMeasurements();
        start_us = sweep_bias_time_us = now_us;
        robot.phase = SYSID_PHASE_POSITIONING;
        PositionSingleLeg(request, now_us, positioning_span);
        return;
    }
    if (batch_recover_until_us && now_us >= batch_recover_until_us)
    {
        if (kBaselineFirst && !robot.workpoint_id && batch_index == 0u)
            FinishLoadMap();
        unsigned next = batch_index + 1u;
        const unsigned count = sizeof(kHipTests) / sizeof(kHipTests[0]);
        while (next < count && !IncludeBatchTest(next))
            ++next;
        bool reposition = false;
        if (next == count)
        {
            const unsigned last_pose = kRepeatMissing1818 ? 4u : sizeof(kDynamicPoses) / sizeof(kDynamicPoses[0]);
            if ((kSplitBatch && kRightTriangleMakeup) || (!robot.workpoint_id && !kBaselineFirst) ||
                robot.workpoint_id == (kSplitBatch ? kBatchPoseRange[SYSID_BATCH_PART].last : last_pose))
            {
                robot.state = SYSID_STATE_FINISHED;
                return;
            }
            ++robot.workpoint_id;
            next = 0;
            while (next < count && !IncludeBatchTest(next))
                ++next;
            reposition = true;
        }
        returning_short_trial = false;
        length_sample_us = 0;
        batch_index = next;
        robot.hip_pattern = kHipTests[batch_index].axis;
        batch_recover_until_us = 0;
        start_us = now_us;
        ResetRampMeasurements();
        if (reposition)
        {
            // The new reference starts at the measured angles. Carry the applied holding command across poses.
            if (SYSID_REAL_HARDWARE)
                for (unsigned j = 0; j < 2u; ++j)
                    robot.hold_bias_nm[j] = robot.chassis->legs[side].joint[j].command_torque_nm;
            if (!TrialCanStart(span))
            {
                robot.state = SYSID_STATE_FAULT;
                return;
            }
            if (SYSID_REAL_HARDWARE)
            {
                sweep_bias_time_us = now_us;
                robot.phase = SYSID_PHASE_POSITIONING;
                PositionSingleLeg(request, now_us, span);
                return;
            }
        }
        const float stage_span = kSplitBatch ? 0.135f :
                                 robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE ? fmaxf(0.5f * span, 1.25f * HIP_BATCH_ANTI_RAD) : span;
        if (SYSID_REAL_HARDWARE && !SweepFitsTravel(side, stage_span))
        {
            robot.state = SYSID_STATE_FAULT;
            return;
        }
    }
    if (!batch_recover_until_us)
    {
        const HipTest *test = &kHipTests[batch_index];
        RunTrajectory(request, TrialParameter(test->mode), now_us, test->trial, test->direction);
        if (robot.state == SYSID_STATE_FAULT)
            return;
        if (robot.state == SYSID_STATE_FINISHED)
        {
            robot.state = SYSID_REAL_HARDWARE ? SYSID_STATE_RUNNING : SYSID_STATE_DRY_RUNNING;
            if (robot.phase != SYSID_PHASE_MOTION_DETECTED && robot.phase != SYSID_PHASE_UNSETTLED &&
                robot.phase != SYSID_PHASE_TORQUE_LIMIT)
                robot.phase = SYSID_PHASE_RECOVERY;
            batch_recover_until_us = now_us + 1000000u;
        }
    }
    else if (robot.phase != SYSID_PHASE_UNSETTLED && robot.phase != SYSID_PHASE_TORQUE_LIMIT)
        robot.phase = SYSID_PHASE_RECOVERY;
    if (batch_recover_until_us)
        BuildHipRequest(request, 0.0f);
    // Position excitation only: retain the independently balanced center and add the measured
    // change in differential load. Direct breakaway ramps retain their original torque waveform.
    if (load_points >= 2u && robot.phase == SYSID_PHASE_EXCITE && !request->hip_torque_mask &&
        (kHipTests[batch_index].trial == SYSID_HIP || kHipTests[batch_index].trial == SYSID_HIP_TRIANGLE ||
         kHipTests[batch_index].trial == SYSID_HIP_STEP))
    {
        const float *ref = &request->hip_position_rad[first], *center = &robot.hip_workpoint_rad[first];
        const float change = GridDifferentialTorque(ref[0] - ref[1]) - GridDifferentialTorque(center[0] - center[1]);
        request->hip_torque_nm[first] += change;
        request->hip_torque_nm[first + 1u] -= change;
    }
    // At the short workpoints, balance only the non-excited axis. Fold in the map
    // contribution when checking available torque headroom, then store only the center bias.
    if (kSplitBatch && SYSID_REAL_HARDWARE && (robot.workpoint_id == 3u || robot.workpoint_id == 4u) &&
        robot.phase == SYSID_PHASE_EXCITE && !request->hip_torque_mask && request->enabled &&
        kHipTests[batch_index].trial != SYSID_HIP_RAMP && !cold_grid_running)
    {
        const ChassisLeg *leg = &robot.chassis->legs[side];
        // Half the relative-angle error is each axis's differential-mode error.
        // Equal and opposite torques raise differential stiffness without driving common swing.
        if (robot.workpoint_id == 4u && (kHipTests[batch_index].trial == SYSID_HIP_TRIANGLE ||
            (kHipTests[batch_index].trial == SYSID_HIP && robot.hip_pattern == SYSID_HIP_BOTH_ANTI_PHASE)))
        {
            const float ref_delta = request->hip_position_rad[first] - request->hip_position_rad[first + 1u];
            const float error = remainderf(ref_delta - leg->hip_delta_rad, 2.0f * PI);
            const float relative_speed = leg->joint[0].qd_rad_s - leg->joint[1].qd_rad_s;
            const float correction = 0.25f * (HIP_POSITION_KP_NM_PER_RAD * error -
                                               HIP_POSITION_KD_NM_PER_RAD_S * relative_speed);
            request->hip_torque_nm[first] += correction;
            request->hip_torque_nm[first + 1u] -= correction;
        }
        if (robot.hip_pattern == SYSID_HIP_FRONT || robot.hip_pattern == SYSID_HIP_REAR)
        {
            const unsigned held = robot.hip_pattern == SYSID_HIP_FRONT ? 1u : 0u;
            const unsigned joint = first + held;
            const float extra = request->hip_torque_nm[joint];
            const float dt = BiasUpdateInterval(now_us);
            if (RightSlowMakeupTriangle())
            {
                const unsigned active = 1u - held;
                const unsigned i = first + active;
                const float ff = request->hip_torque_nm[i];
                if (leg->joint[active].updated)
                    robot.hold_bias_nm[active] = UpdateHoldingBias(i, request->hip_position_rad[i],
                                                                  robot.hold_bias_nm[active] + ff, dt) - ff;
            }
            if (leg->joint[held].updated)
                robot.hold_bias_nm[held] = UpdateHoldingBias(joint, request->hip_position_rad[joint],
                                                            robot.hold_bias_nm[held] + extra, dt) - extra;
        }
        if (ShorteningBeyondTarget(leg, &request->hip_position_rad[first], now_us))
        {
            returning_short_trial = true;
            robot.phase = SYSID_PHASE_UNSETTLED;
            batch_recover_until_us = now_us + 1000000u;
            for (unsigned j = 0; j < 2u; ++j)
            {
                return_ref[j] = request->hip_position_rad[first + j];
                return_feedforward[j] = request->hip_torque_nm[first + j];
            }
        }
    }
    if (returning_short_trial)
    {
        float u = 1.0f - (float)(batch_recover_until_us - now_us) * 1e-6f;
        u = u * u * (3.0f - 2.0f * u);
        for (unsigned j = 0; j < 2u; ++j)
        {
            request->hip_position_rad[first + j] = return_ref[j] + u * (robot.hip_workpoint_rad[first + j] - return_ref[j]);
            request->hip_torque_nm[first + j] = (1.0f - u) * return_feedforward[j];
        }
    }
    for (unsigned j = 0; j < 2u; ++j)
        if (!(request->hip_torque_mask & (1u << (first + j))))
            request->hip_torque_nm[first + j] += robot.hold_bias_nm[j];
}

// The chassis supplies the entire PD torque. This path only writes position references,
// including while leaving the natural hanging stop. Timings do not depend on tracking error.
static void RunWheelOnPurePd(ChassisRequest *request, uint64_t now_us)
{
    const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
    const unsigned first = 2u * side;
    const uint64_t elapsed = now_us - start_us;
    const unsigned setup_us = kWheelOnApproachUs + kWheelOnSettleUs;
    if (elapsed >= setup_us + kPathBlockUs)
    {
        robot.phase = SYSID_PHASE_RECOVERY;
        robot.state = SYSID_STATE_FINISHED;
        return;
    }
    const bool setup = elapsed < setup_us;
    if (SYSID_REAL_HARDWARE)
    {
        const ChassisLeg *leg = &robot.chassis->legs[side];
        const float max_length = length_pid_config.maximum_m + (setup ? HIP_SWEEP_STOP_MARGIN_M : 0.0f);
        if (!leg->geometry_valid || !leg->joint[0].valid || !leg->joint[1].valid ||
            leg->length_m <= length_pid_config.minimum_m || leg->length_m >= max_length)
        {
            robot.state = SYSID_STATE_FAULT;
            return;
        }
    }
    const float blend = PathBlend(fminf(1.0f, (float)elapsed / kWheelOnApproachUs));
    const ValidationPose pose = setup ? (ValidationPose){0} : ValidationPath((elapsed - setup_us) * 1e-6f);
    const float half = 0.5f * (DeltaAtLength(kWheelOnCenterM + pose.length_offset_m) - DeltaAtLength(kWheelOnCenterM));
    robot.phase = setup ? SYSID_PHASE_POSITIONING : pose.moving ? SYSID_PHASE_EXCITE : SYSID_PHASE_BASELINE;
    for (unsigned j = 0; j < 2u; ++j)
    {
        const float sign = j == CHASSIS_FRONT ? 1.0f : -1.0f;
        request->hip_position_rad[first + j] = robot.hip_workpoint_rad[first + j] +
            blend * (sweep_mean_change + sign * sweep_half_delta_change) + pose.swing_offset_rad + sign * half;
    }
    request->enabled = SYSID_REAL_HARDWARE;
}

static void RunPathValidation(ChassisRequest *request, uint64_t now_us)
{
    if (SYSID_EXPERIMENT == SYSID_WHEEL_ON_PURE_PD)
    {
        RunWheelOnPurePd(request, now_us);
        return;
    }
    if (robot.phase == SYSID_PHASE_POSITIONING)
    {
        PositionSingleLeg(request, now_us, 0.0f);
        return;
    }
    const bool right = SYSID_EXPERIMENT == SYSID_RIGHT_PATH_VALIDATION;
    const unsigned side = right ? CHASSIS_RIGHT : CHASSIS_LEFT;
    const unsigned first = 2u * side;
    const unsigned block_us = right ? kRightPathBlockUs : kPathBlockUs;
    const ChassisLeg *leg = SYSID_REAL_HARDWARE ? &robot.chassis->legs[side] : NULL;
    if (leg && (!leg->geometry_valid || leg->length_m <= length_pid_config.minimum_m ||
                leg->length_m >= length_pid_config.maximum_m))
    {
        robot.state = SYSID_STATE_FAULT;
        return;
    }
    const uint64_t elapsed = now_us - start_us;
    if (elapsed >= 4u * block_us)
    {
        robot.phase = SYSID_PHASE_RECOVERY;
        robot.state = SYSID_STATE_FINISHED;
        return;
    }
    robot.workpoint_id = 1u + elapsed / block_us;
    const float seconds = (float)(elapsed % block_us) * 1e-6f;
    const bool radial = SYSID_EXPERIMENT == SYSID_HIP_RADIAL_VALIDATION;
    const ValidationPose pose = right ? RightValidationPath(seconds) :
                                radial ? RadialValidationPath(seconds, robot.workpoint_id) : ValidationPath(seconds);
    robot.phase = pose.moving ? SYSID_PHASE_EXCITE : SYSID_PHASE_BASELINE;
    const float half_delta = 0.5f * (DeltaAtLength(kPathCenterM + pose.length_offset_m) - DeltaAtLength(kPathCenterM));
    const bool candidate = radial || robot.workpoint_id == 2u || robot.workpoint_id == 3u;
    request->enabled = SYSID_REAL_HARDWARE;
    for (unsigned j = 0; j < 2u; ++j)
    {
        const float ref = robot.hip_workpoint_rad[first + j] + pose.swing_offset_rad + (j ? -half_delta : half_delta);
        request->hip_position_rad[first + j] = ref;
        request->hip_torque_nm[first + j] = robot.hold_bias_nm[j];
        if (leg && candidate)
        {
            // ChassisTask supplies the base PD and enforces the final motor torque limit.
            const float error = remainderf(ref - leg->joint[j].q_rad, 2.0f * PI);
            request->hip_torque_nm[first + j] += ((right ? kRightPathKp : 52.0f) - chassis_init_config.hip[first + j].kp_nm_per_rad) * error -
                                         ((right ? kRightPathKd : 2.5f) - chassis_init_config.hip[first + j].kd_nm_per_rad_s) * leg->joint[j].qd_rad_s;
        }
    }
}

// 仅从 READY 进入。中途回到长端按正常越界处理，不能再次触发内收。
static void RetractFromLongStop(ChassisRequest *request, uint64_t now_us)
{
    static float shortest_m;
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
        start_us = now_us;
        robot.state = SYSID_STATE_RETRACTING;
        robot.phase = SYSID_PHASE_POSITIONING;
    }

    const uint64_t elapsed = now_us - start_us;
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
        // 同拍从实测姿态重新执行 TrialCanStart，接续上一拍内收力矩，保留 PD 速度阻尼。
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

static void RobotCMDTask(ChassisRequest *request, uint8_t left, SysIdMode selected, float dial, uint64_t now_us)
{
    const bool was_retracting = robot.state == SYSID_STATE_RETRACTING;
    const bool single_leg_sweep = (SYSID_EXPERIMENT == SYSID_HIP || SYSID_EXPERIMENT == SYSID_HIP_BATCH ||
                                   SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT)) &&
                                  SYSID_JOINT_MASK != kAllJoints;
    if (single_leg_sweep || SYSID_EXPERIMENT == SYSID_WHEEL_SWEEP || SYSID_EXPERIMENT == SYSID_WHEEL_IDENT)
    {
        // 离开双上就停止并准备下一次。上电或重连时已在双上，须先退出一次。
        const SysIdMode trigger = single_leg_sweep ? SYSID_MODE_HIP_IN_PHASE : SYSID_MODE_WHEEL_SWEEP;
        if (!switch_is_up(left) || selected != trigger)
        {
            robot.state = SYSID_STATE_READY;
            robot.mode = SYSID_MODE_NONE;
            robot.phase = SYSID_PHASE_NONE;
            return;
        }
        if (robot.state == SYSID_STATE_READY)
            robot.mode = selected;
        if (SYSID_REAL_HARDWARE && single_leg_sweep &&
            (SYSID_EXPERIMENT == SYSID_HIP || (SYSID_EXPERIMENT == SYSID_HIP_BATCH && !kSplitBatch)) &&
            (robot.state == SYSID_STATE_READY || robot.state == SYSID_STATE_RETRACTING))
        {
            RetractFromLongStop(request, now_us);
            if (robot.state != SYSID_STATE_READY)
                return;
        }
    }
    else if (switch_is_down(left))
    {
        robot.state = SYSID_STATE_ESTOP;
        robot.mode = SYSID_MODE_NONE;
        robot.phase = SYSID_PHASE_NONE;
        return;
    }

    else if (switch_is_mid(left) && (robot.state == SYSID_STATE_ESTOP || robot.state == SYSID_STATE_READY))
    {
        robot.state = SYSID_STATE_READY;
        robot.mode = selected;
        return;
    }

    if (robot.state != SYSID_STATE_READY && robot.state != SYSID_STATE_RUNNING &&
        robot.state != SYSID_STATE_DRY_RUNNING)
        return;

    if (!switch_is_up(left) || selected == SYSID_MODE_NONE || selected != robot.mode)
    {
        robot.state = SYSID_STATE_NEED_ESTOP;
        robot.phase = SYSID_PHASE_NONE;
        return;
    }

    const bool length_mode = SYSID_EXPERIMENT == SYSID_HIP && selected == SYSID_MODE_LEG_LENGTH;
    const float parameter = TrialParameter(selected);
    if (robot.state == SYSID_STATE_READY)
    {
        const unsigned side = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT : CHASSIS_RIGHT;
        // 从行程内启动时也要承受轮组重力。内收后沿用实发力矩，避免切入 PD 时腿长回弹。
        for (unsigned j = 0; j < 2u; ++j)
            robot.hold_bias_nm[j] = was_retracting ? robot.chassis->legs[side].joint[j].command_torque_nm :
                                                   (j == CHASSIS_FRONT ? -HIP_GRAVITY_BIAS_NM : HIP_GRAVITY_BIAS_NM);
        robot.hip_pattern = SYSID_HIP_PATTERN;
        if (SYSID_EXPERIMENT == SYSID_HIP_BATCH)
        {
            memset(grid_load, 0, sizeof(grid_load));
            load_points = 0;
            robot.workpoint_id = SYSID_MULTIPOSE && !kBaselineFirst ? 1u : 0u;
            if (kSplitBatch)
                StartSplitBatch();
            batch_index = 0;
            while (!IncludeBatchTest(batch_index))
                ++batch_index;
            batch_recover_until_us = 0;
            robot.hip_pattern = kHipTests[batch_index].axis;
        }
        if (SYSID_EXPERIMENT == SYSID_HIP && !single_leg_sweep && !length_mode)
        {
            if (dial < -0.5f * kRemoteDialFullScale)
                robot.hip_pattern = SYSID_HIP_BOTH_IN_PHASE;
            else if (dial > 0.5f * kRemoteDialFullScale)
                robot.hip_pattern = SYSID_HIP_BOTH_ANTI_PHASE;
        }
        if (SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT))
            robot.workpoint_id = 1u;
        if (!length_mode && !TrialCanStart(parameter))
        {
            robot.state = SYSID_STATE_FAULT;
            return;
        }
        start_us = now_us;
        sweep_bias_time_us = now_us;
        robot.phase = single_leg_sweep && SYSID_REAL_HARDWARE ? SYSID_PHASE_POSITIONING : SYSID_PHASE_NONE;
        ResetRampMeasurements();
        if (length_mode && SYSID_REAL_HARDWARE)
            for (unsigned side = 0; side < CHASSIS_LEG_COUNT; ++side)
                PIDClear(&length_state[side].pid);
        robot.state = SYSID_REAL_HARDWARE ? SYSID_STATE_RUNNING : SYSID_STATE_DRY_RUNNING;
    }
    if (SYSID_IS_PATH_VALIDATION(SYSID_EXPERIMENT))
        RunPathValidation(request, now_us);
    else if (length_mode)
        RunLegLength(request, dial);
    else if (SYSID_EXPERIMENT == SYSID_HIP_BATCH)
        RunHipBatch(request, now_us);
    else
        RunTrajectory(request, parameter, now_us, SYSID_EXPERIMENT, SYSID_TRIAL_DIRECTION);
}

void RobotInit(void)
{
    robot.rc_data = RemoteControlInit(SYSID_RC_PORT);
    if (!VofaInit())
        LOGERROR("[motor_sysid] VOFA init failed");
    if (!SYSID_REAL_HARDWARE)
        return;

    if (!WheelsConfigured())
    {
        LOGERROR("[motor_sysid] Check wheel configuration");
        return;
    }

    if (SYSID_EXPERIMENT == SYSID_WHEEL_ON_PURE_PD)
        for (unsigned i = 0; i < CHASSIS_JOINT_COUNT; ++i)
        {
            chassis_init_config.hip[i].kp_nm_per_rad = i / 2u == CHASSIS_RIGHT ? kRightPathKp : 52.0f;
            chassis_init_config.hip[i].kd_nm_per_rad_s = i / 2u == CHASSIS_RIGHT ? kRightPathKd : 2.5f;
        }
    robot.chassis = ChassisInit(&chassis_init_config);
    if (!robot.chassis)
    {
        LOGERROR("[motor_sysid] Chassis init failed: check CAN filter slots");
        return;
    }
    if (SYSID_IS_HIP(SYSID_EXPERIMENT))
    {
        const ChassisGeometryConfig *geometry = &chassis_init_config.geometry;
        length_pid_config.first_m = geometry->first_m;
        length_pid_config.second_m = geometry->second_m;
        length_pid_config.virtual_second_m = geometry->virtual_second_m;
        length_pid_config.epsilon = geometry->singular_epsilon_m;
        for (unsigned side = 0; side < CHASSIS_LEG_COUNT; ++side)
            PIDInit(&length_state[side].pid, &length_pid_config.pid);
    }
}

RobotInstance *RobotGet(void)
{
    return &robot;
}

void RobotTask(void)
{
    // 扫频和 VOFA 在队内 RobotTask 上按 2 tick 采样，错过的采样不补发。
    _Static_assert(configTICK_RATE_HZ % SYSID_CONTROL_HZ == 0, "SysID period must align with RTOS ticks");
    static TickType_t last_tick;
    const TickType_t period = configTICK_RATE_HZ / SYSID_CONTROL_HZ;
    const TickType_t tick = xTaskGetTickCount();
    const TickType_t elapsed = tick - last_tick;
    if (elapsed < period)
        return;
    last_tick = tick - (elapsed % period);
    const uint64_t now_us = DWT_GetTimeline_us();
    ChassisRequest command = {0};
    if (robot.chassis)
        ChassisFeedbackUpdate(robot.chassis);

    taskENTER_CRITICAL();
    const bool online = RemoteControlIsOnline();
    const uint8_t left = online ? robot.rc_data[TEMP].rc.switch_left : RC_SW_OFF;
    const uint8_t right = online ? robot.rc_data[TEMP].rc.switch_right : RC_SW_OFF;
    const float dial = online ? (float)robot.rc_data[TEMP].rc.dial : 0.0f;
    taskEXIT_CRITICAL();

    if (SYSID_REAL_HARDWARE && !robot.chassis)
        robot.state = SYSID_STATE_FAULT;
    else if (!online || switch_is_off(left) || switch_is_off(right))
    {
        robot.state = SYSID_STATE_NEED_ESTOP;
        robot.phase = SYSID_PHASE_NONE;
    }
    else
        RobotCMDTask(&command, left, SelectMode(right), dial, now_us);

    if (robot.chassis)
    {
        // 正常完成后仅在保持双上时继续托住轮组。拨杆退出、遥控丢失和故障仍立即撤力。
        if (SYSID_SINGLE_NO_SPRING && (robot.state == SYSID_STATE_FINISHED || robot.state == SYSID_STATE_HOLDING))
        {
            robot.state = SYSID_STATE_HOLDING;
            BuildHipRequest(&command, 0.0f);
            const unsigned first = SYSID_TEST_SIDES == 1u ? CHASSIS_LEFT_FRONT : CHASSIS_RIGHT_FRONT;
            command.hip_torque_nm[first] = robot.hold_bias_nm[0];
            command.hip_torque_nm[first + 1u] = robot.hold_bias_nm[1];
        }
        if (command.enabled && SYSID_JOINT_MASK && !HipCommandWithinTravel(&command))
        {
            command.enabled = false;
            robot.state = SYSID_STATE_FAULT;
        }
        ChassisTask(robot.chassis, &command);
        if (command.enabled && !robot.chassis->enabled)
            robot.state = SYSID_STATE_FAULT;
    }
    if (cold_grid_running && robot.state == SYSID_STATE_RUNNING)
    {
        VofaTick(&command, now_us, online, SYSID_JOINT_MASK, SYSID_HIP_STATIC, SYSID_MODE_STATIC_HOLD,
                 SYSID_HIP_FRONT, cold_grid.visit % 2u ? 1 : -1);
    }
    else if (SYSID_EXPERIMENT == SYSID_HIP_BATCH)
    {
        const HipTest *test = &kHipTests[batch_index];
        VofaTick(&command, now_us, online, SYSID_JOINT_MASK, test->trial,
                 robot.mode == SYSID_MODE_NONE ? SYSID_MODE_NONE : test->mode, test->axis, test->direction);
    }
    else
    {
        const int direction = SYSID_EXPERIMENT == SYSID_WHEEL_IDENT ?
                              SYSID_TRIAL_DIRECTION * WheelIdentSign(robot.workpoint_id) : SYSID_TRIAL_DIRECTION;
        VofaTick(&command, now_us, online, SYSID_JOINT_MASK, SYSID_EXPERIMENT, robot.mode, robot.hip_pattern, direction);
    }
}
#endif
