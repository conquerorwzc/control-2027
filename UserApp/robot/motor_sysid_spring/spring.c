// Fixed horizontal rig only. Spring installed, wheel free. Never enable both legs.
#include "../motor_sysid_horizontal/horizontal.h"
#include "robot_config.h"
#include "vofa_watch.h"
#include "buzzer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "user_lib.h"

#if (defined(SPRING_CHECK) + defined(SPRING_GRID) + defined(SPRING_DYNAMIC) + defined(SPRING_FULL) + \
     defined(SPRING_PART1) + defined(SPRING_PART2) + defined(SPRING_MAKEUP) + defined(SPRING_RETEST) + \
     defined(SPRING_EXTENDED) + defined(SPRING_EXTENDED_GRID) + defined(SPRING_EXTENDED_DYNAMIC)) != 1
#error "Select exactly one spring-on plan"
#endif
_Static_assert(SYSID_TEST_SIDES == 1 || SYSID_TEST_SIDES == 2, "Single leg only");
_Static_assert(SYSID_REAL_HARDWARE && SYSID_EXPERIMENT == SYSID_HIP_BATCH && !SYSID_INIT_ALL &&
               !SYSID_WHEEL_MASK && !SYSID_SINGLE_NO_SPRING, "Wrong rig configuration");
_Static_assert(SYSID_CONTROL_HZ == 500 && configTICK_RATE_HZ % SYSID_CONTROL_HZ == 0, "Wrong tick rate");

enum
{
    kSide = SYSID_TEST_SIDES == 1 ? CHASSIS_LEFT : CHASSIS_RIGHT,
    kFirst = 2 * kSide,
    kEntryId = 240,
    kReturnId = 241,
    kReleaseId = 242,
    kDoneId = 243
};

// EXTENDED follows the actual spring-off captures: grid 7..226 and P0..P9.
// Keep the earlier 10x10, P0..P6 plans selectable for their own CSV files.
#if defined(SPRING_PART1) || defined(SPRING_PART2) || defined(SPRING_MAKEUP) || defined(SPRING_EXTENDED) || \
    defined(SPRING_EXTENDED_GRID) || defined(SPRING_EXTENDED_DYNAMIC) || defined(SPRING_RETEST)
static const bool kExtended = true;
enum { kCols = 11, kPoseCount = 10 };
#else
static const bool kExtended = false;
enum { kCols = 10, kPoseCount = 7 };
#endif
// Each ELF runs one part only. Right MAKEUP replaces PART1, including P0.
// Keep absolute point numbers for the CSV; kPoints is the exclusive end.
#if defined(SPRING_PART2) || defined(SPRING_RETEST)
static const unsigned kFirstPoint = 1;
#else
static const unsigned kFirstPoint = 0;
#endif
#if defined(SPRING_RETEST)
// Right captures 1..5: keep both directions together and the two long-end pairs last.
_Static_assert(SYSID_TEST_SIDES == 2, "Retest is for the right leg only");
static const uint8_t kRetestIds[] = {99, 100, 105, 106, 113, 114, 135, 136, 119, 120, 163, 164, 205, 206};
// Original PART2 item numbers at P2: anti-phase, rear, front, then anti-phase chirp.
static const uint8_t kP2Items[] = {6, 7, 8, 3, 4, 5, 0, 1, 2, 12};
enum { kVisits = sizeof(kRetestIds) / sizeof(kRetestIds[0]), kPoints = 6 };
_Static_assert(kVisits == 14, "Expected seven static pairs");
#elif defined(SPRING_MAKEUP)
#include "makeup.h"
_Static_assert(SYSID_TEST_SIDES == 2, "Makeup IDs are for the right leg only");
enum { kVisits = sizeof(kMakeupIds) / sizeof(kMakeupIds[0]), kPoints = 1 };
_Static_assert(kVisits == 115, "Incomplete right PART1 supplement");
#elif defined(SPRING_PART1)
static const unsigned kVisits = 20 * kCols, kPoints = 1;
#elif defined(SPRING_PART2)
static const unsigned kVisits = 0, kPoints = kPoseCount;
#elif defined(SPRING_CHECK)
static const unsigned kVisits = 6, kPoints = 1;
#elif defined(SPRING_GRID) || defined(SPRING_EXTENDED_GRID)
static const unsigned kVisits = 20 * kCols, kPoints = 0;
#elif defined(SPRING_DYNAMIC) || defined(SPRING_EXTENDED_DYNAMIC)
static const unsigned kVisits = 0, kPoints = kPoseCount;
#else
static const unsigned kVisits = 20 * kCols, kPoints = kPoseCount;
#endif
_Static_assert(7 + 20 * kCols <= kEntryId, "Grid overlaps transit IDs");

#if defined(SPRING_PART1) || defined(SPRING_MAKEUP) || defined(SPRING_RETEST) || \
    defined(SPRING_EXTENDED) || defined(SPRING_EXTENDED_GRID)
#include "matched.h"
_Static_assert(sizeof(kMatched) / sizeof(kMatched[0]) == 20 * kCols, "Incomplete static targets");
#define USE_MATCHED_GRID 1
#else
#define USE_MATCHED_GRID 0
#endif

static const float kBaseDeg = SYSID_TEST_SIDES == 1 ? HIP_LEFT_1739_SWING_DEG : HIP_RIGHT_1939_SWING_DEG;
static const float kHomeDeg = kCols == 11 ? 0 : (SYSID_TEST_SIDES == 1 ? HIP_LEFT_1739_SWING_DEG : HIP_RIGHT_1939_SWING_DEG);
static const float kKp = 76.0f, kKd = 3.4f, kLimit = 30.0f;
static const float kMargin = .005f; // Measured travel: 165.08 to 330.72 mm. Targets are unchanged.
// Both legs: long-end feedback only, never a position target. Allow float roundoff at 350 mm.
static const float kEndReadingMax = .350f + 1e-7f;
static const float kTrimLimit = 6.5f;
static const float kMaxPull = 24.0f;
// Matched static acquisition only, not travel guards or the dynamic center.
static const float kStaticTolerance = .010f;
static const float kPreloadTime = USE_MATCHED_GRID ? .90f : 1.7f;
static const float kApproachTime = USE_MATCHED_GRID ? .80f : .90f;
enum
{
    kPreloadStableUs = USE_MATCHED_GRID ? 220000 : 450000,
    kApproachStableUs = USE_MATCHED_GRID ? 200000 : 300000,
    kFreezeUs = USE_MATCHED_GRID ? 800000 : 1200000,
    kFreezeTimeoutUs = USE_MATCHED_GRID ? 1600000 : 2600000
};

typedef enum
{
    ARM, RETRACT, ENTRY, PRELOAD, APPROACH, FREEZE, CENTER, EXCITE, RECENTER, RETURN, RELEASE, UNLOAD, DONE
} Stage;

typedef enum
{
    OK, FEEDBACK, TIMING, TRAVEL, START_POSE, RETRACT_FAILED, TRACKING, RETURN_FAILED,
    COMMAND = 9, DRIVE // Keep existing fault numbers for Ozone; 8 is retired.
} Fault;

typedef struct
{
    Stage stage;
    Fault fault;
    uint64_t since, stable, last, bad_since;
    unsigned visit, point, item;
    unsigned retried_pose, rejected, recoveries, window;
    bool retry; // Only the repeated item uses reduced excitation amplitude.
    float from[2], center[2], goal[2], trim[2], duration;
    float pull, shortest, pre_delta, low, high, release_delta, rest_length;
    float pre_bias, neutral;
    float row_bias[10]; // Static trim midpoint vs length. Only complete opposite approaches enter.
    unsigned row_count[10], pair_id, balance_leg;
    float first_bias, wave_center_length, point_bias;
    uint64_t drift_since;
    unsigned neutral_samples;
    uint64_t stalled_since;
    bool pending, notified;
    SysIdTrial trial;
    SysIdMode mode;
    SysIdHipPattern axis;
    int direction;
} SpringRun;

static SpringRun run; // Ozone: run.stage / fault / rejected / recoveries

static const ChassisLeg *Leg(void)
{
    return &robot.chassis->legs[kSide];
}

static float Error(float ref, float actual)
{
    return remainderf(ref - actual, 2 * PI);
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

static float DeltaSpeed(void)
{
    return Leg()->joint[0].qd_rad_s - Leg()->joint[1].qd_rad_s;
}

static float Smooth(float u)
{
    u = float_constrain(u, 0, 1);
    return u * u * (3 - 2 * u);
}

static void Fail(Fault fault)
{
    run.fault = fault;
    robot.state = SYSID_STATE_FAULT;
    robot.phase = SYSID_PHASE_UNSETTLED;
}

static void Enter(Stage stage, uint64_t now)
{
    run.stage = stage;
    run.since = now;
    run.stable = run.bad_since = run.drift_since = 0;
}

static bool Held(bool condition, uint64_t now, unsigned us)
{
    if (!condition)
        run.stable = 0;
    else if (!run.stable)
        run.stable = now;
    return run.stable && now - run.stable >= us;
}

// 1127 CAD: x = rod extension in mm, jac = |dx/dq_front| in mm/rad.
// The balance torque is [-F*jac, +F*jac] in chassis axes, not motor encoder axes.
// Clamp outside the table; do not extrapolate the mechanism through a stop.
static float Balance(float length)
{
    static const float x[] = {1.690f,3.498f,5.405f,7.408f,9.505f,11.691f,13.965f,16.324f,18.765f,
                              21.285f,23.883f,26.554f,29.299f,32.113f,34.995f,37.944f,40.958f,42.710f};
    static const float jac[] = {22.741f,24.882f,26.939f,28.896f,30.740f,32.461f,34.049f,35.499f,36.803f,
                                37.956f,38.954f,39.793f,40.467f,40.972f,41.304f,41.456f,41.423f,41.317f};
    float bin = float_constrain((length - .170f) * 100, 0, 16.999f);
    unsigned i = (unsigned)bin;
    float a = i == 16 ? float_constrain((length - .330f) / .00572f, 0, 1) : bin - i;
    float mm = x[i] + a * (x[i+1] - x[i]);
    float arm = (jac[i] + a * (jac[i+1] - jac[i])) * .001f;
    float force = SYSID_TEST_SIDES == 1 ? 430.46f - 2.62075f * (mm - 20) : 445.34f - 3.172f * (mm - 20);
    return arm * force;
}

static float Half(float length)
{
    float a = length_pid_config.first_m, b = length_pid_config.second_m;
    return -acosf((length * length + a * a - b * b) / (2 * length * a));
}

static void Target(float length, float swing)
{
    float half = Half(length);
    for (unsigned j = 0; j < 2; j++)
    {
        float q = Leg()->joint[j].q_rad;
        run.center[j] = q + Error(.5f * PI + swing + (j ? -half : half), q);
    }
}

static float Preload(void)
{
    if (!USE_MATCHED_GRID)
        return .055f;
    // Limit only the approach displacement, never change the measured target.
    // The angular Jacobian is monotone on the current negative-delta branch.
    float half = .5f * Error(run.center[0], run.center[1]);
    float pre = float_constrain(half - run.direction * .055f, Half(.186f), Half(.313f));
    return (half - pre) * run.direction;
}

static void Position(Stage stage, float duration, uint64_t now)
{
    run.duration = duration;
    float preload = stage == PRELOAD ? Preload() : 0;
    for (unsigned j = 0; j < 2; j++)
    {
        run.from[j] = Leg()->joint[j].q_rad;
        run.goal[j] = run.center[j];
        if (stage == CENTER && run.balance_leg && run.balance_leg % 2)
            run.goal[j] += (j ? -1 : 1) * (run.balance_leg == 1 ? .040f : -.040f);
        if (stage == PRELOAD)
            run.goal[j] += (j ? 1 : -1) * run.direction * preload;
        // Even after recovery, do not compress a long transition into a normal short move.
        run.duration = fmaxf(run.duration, 2.5f * fabsf(run.goal[j] - run.from[j]));
    }
    Enter(stage, now);
}

static void Transit(unsigned id)
{
    run.trial = SYSID_HIP_STATIC;
    run.axis = SYSID_HIP_BOTH_ANTI_PHASE;
    run.direction = 1;
    run.mode = SYSID_MODE_LEG_LENGTH;
    robot.workpoint_id = id;
    robot.static_visit_id = 0;
}

// Match the two single-axis triangles of the uninstalled rig at every point.
// P0 also has common triangles. Differential triangles at all lengths measure
// extension and compression at three rates without an open-loop torque ramp.
static unsigned Triangles(void)
{
    if (!kExtended)
        return 3;
    return run.point == 0 ? 12 : 9;
}

static unsigned Items(void)
{
#if defined(SPRING_RETEST)
    if (run.point == 2)
        return sizeof(kP2Items) / sizeof(kP2Items[0]);
    return run.point == 5 ? 2 : 1;
#elif defined(SPRING_CHECK)
    return 2;
#else
    return Triangles() + 4;
#endif
}

// Absolute targets. No point or reversal is generated from the previous measured endpoint.
static void Select(uint64_t now)
{
    if (run.visit < kVisits)
    {
#if defined(SPRING_MAKEUP) || defined(SPRING_RETEST)
#if defined(SPRING_RETEST)
        unsigned id = kRetestIds[run.visit];
#else
        unsigned id = kMakeupIds[run.visit];
#endif
        if (id < 7 || id >= 7 + 20 * kCols)
        {
            Fail(COMMAND);
            return;
        }
        robot.static_visit_id = id;
#else
        unsigned row = run.visit / (2 * kCols), col = (run.visit / 2) % kCols;
#if defined(SPRING_CHECK)
        static const unsigned rows[] = {9, 5, 0};
        row = rows[run.visit / 2];
        col = 5;
#else
        if (row % 2)
            col = kCols - 1 - col;
#endif
        robot.static_visit_id = 7 + 2 * (kCols * row + col) + run.visit % 2;
#endif
        run.trial = SYSID_HIP_STATIC;
        run.axis = SYSID_HIP_FRONT;
        run.mode = SYSID_MODE_STATIC_HOLD;
        run.direction = (robot.static_visit_id - 7u) % 2 ? 1 : -1;
#if USE_MATCHED_GRID
        // Address by the logged ID, not the serpentine visit index.
        const float *angles = kMatched[robot.static_visit_id - 7u];
        for (unsigned j = 0; j < 2; ++j)
        {
            float actual = Leg()->joint[j].q_rad;
            run.center[j] = actual + Error(angles[j], actual);
        }
#else
        float angle = kBaseDeg * PI / 180 + .18f * (2.0f * col / 9 - 1);
        Target(.200f + .100f * row / 9, angle);
#endif
        Position(PRELOAD, kPreloadTime, now);
    }
    else if (run.point < kPoints)
    {
        static const float lengths[] = {.270f,.290f,.260f,.210f,.210f,.290f,.260f,.260f,.260f,.260f};
        static const float degrees[] = {0,5,5,5,20,20,20,0,-5,-20};
        robot.static_visit_id = 0;
        robot.workpoint_id = run.point;
        unsigned i = run.item;
        bool rebalance = !run.item || run.retry;
#if defined(SPRING_RETEST)
        // P1/P4: anti chirp only. P5: common followed by anti. Do not renumber VOFA points.
        if (run.point == 2)
        {
            i = kP2Items[run.item];
            rebalance = run.retry || run.item % 3 == 0;
        }
        else
            i = Triangles() + (run.point == 5 && !run.item ? SYSID_HIP_BOTH_IN_PHASE : SYSID_HIP_BOTH_ANTI_PHASE);
#elif defined(SPRING_CHECK)
        i = i ? 6 : 0;
#endif
        if (i < Triangles())
        {
            run.trial = SYSID_HIP_TRIANGLE;
            run.mode = (SysIdMode)(SYSID_MODE_HIP_TRIANGLE_02 + i % 3);
            run.axis = !kExtended || (run.point && i >= 6) ? SYSID_HIP_BOTH_ANTI_PHASE :
                                                            (SysIdHipPattern)(i / 3);
        }
        else
        {
            run.trial = SYSID_HIP;
            run.mode = SYSID_MODE_HIP_IN_PHASE;
            run.axis = (SysIdHipPattern)(i - Triangles());
        }
        run.direction = 1;
        float deg = run.point ? degrees[run.point] : kBaseDeg;
        run.wave_center_length = lengths[run.point];
        Target(run.wave_center_length, deg * PI / 180);
        // In a standalone dynamic run no static table is available. Approach
        // the point from each side once to remove the static trim history.
        if (kExtended && rebalance)
        {
#if defined(SPRING_RETEST)
            // A sparse static retest is not a substitute for local two-sided calibration.
            run.balance_leg = 1;
            run.point_bias = run.neutral;
#else
            unsigned row = (unsigned)float_constrain((run.wave_center_length - .2f) * 90 + .5f, 0, 9);
            run.balance_leg = run.retry || run.row_count[row] < 3 ? 1 : 0;
            run.point_bias = run.balance_leg ? run.neutral : run.row_bias[row];
#endif
        }
        Position(CENTER, run.item ? .8f : 2.4f, now);
    }
    else
    {
        Transit(kReturnId);
        Target(.305f, kHomeDeg * PI / 180);
        Position(RETURN, 3, now);
    }
}

static void Next(uint64_t now)
{
    if (run.stage != ENTRY)
    {
        if (run.trial == SYSID_HIP_STATIC)
            ++run.visit;
        else if (++run.item == Items())
        {
            run.item = 0;
            ++run.point;
#if defined(SPRING_RETEST)
            if (run.point == 3)
                ++run.point; // P1 -> P2 -> P4 -> P5 -> RETURN
#endif
        }
    }
    run.retry = false; // Do not reset the shared retry budget on an axis or direction change.
    run.pending = false;
    Select(now);
}

// Stay in position control during every measurement. Only update slow trim in
// settling intervals, never use a velocity or position integrator to generate travel.
static void Track(ChassisRequest *req, const float ref[2], const float speed[2], bool balance, float dt)
{
    float nominal = Balance(Leg()->length_m);
    // Passive restoring action near a guard, including the approach and recovery phases.
    float ahead = Leg()->length_m + .018f * .16f * DeltaSpeed();
    float long_brake = kExtended ? .315f : .318f;
    float barrier = fmaxf(0, ahead - long_brake) - fmaxf(0, .180f - ahead);
    nominal += float_constrain(700 * barrier, -5, 5);
    for (unsigned j = 0; j < 2; j++)
    {
        const ChassisJointFeedback *fb = &Leg()->joint[j];
        float error = Error(ref[j], fb->q_rad);
        float motion = 2.8f * speed[j] + 1.55f * float_constrain(speed[j] / .12f, -1, 1);
        float ff = (j ? nominal : -nominal) + motion;
        float pd = kKp * error - kKd * fb->qd_rad_s;
        // Do not wind an already centered shaft against stiction while waiting for its peer.
        float deadband = USE_MATCHED_GRID && run.stage == APPROACH ? .0045f : .003f;
        if (balance && Fresh() && fabsf(error) > deadband)
        {
            float step = float_constrain(180 * error, -7, 7) * dt;
            if ((ff + pd + run.trim[j]) * step <= 0 || fabsf(ff + pd + run.trim[j]) < kLimit - .5f)
                run.trim[j] = float_constrain(run.trim[j] + step, -kTrimLimit, kTrimLimit);
        }
        // Keep a complete record of the feedforward actually sent, including the soft cap.
        float raw = pd + ff + run.trim[j];
        if (!isfinite(raw))
        {
            Fail(COMMAND);
            return;
        }
        float out = float_constrain(raw, -kLimit + .1f, kLimit - .1f);
        req->hip_position_rad[kFirst+j] = ref[j];
        req->hip_torque_nm[kFirst+j] = robot.hold_bias_nm[j] = out - pd;
        if (raw != out)
            robot.phase = SYSID_PHASE_TORQUE_LIMIT;
    }
}

static void Pull(ChassisRequest *req, float nm)
{
    // Only resist extension. No positive differential drive near the long stop.
    nm = float_constrain(nm, 0, kMaxPull);
    req->hip_torque_mask = SYSID_JOINT_MASK;
    for (unsigned j = 0; j < 2; j++)
    {
        req->hip_position_rad[kFirst+j] = Leg()->joint[j].q_rad;
        req->hip_torque_nm[kFirst+j] = robot.hold_bias_nm[j] = j ? nm : -nm;
    }
}

static void Retract(ChassisRequest *req, uint64_t now, float dt)
{
    const ChassisLeg *leg = Leg();
    float speed = DeltaSpeed();
    run.shortest = fminf(run.shortest, leg->length_m);
    if (leg->length_m < .305f || leg->length_m > run.shortest + .0015f ||
        fabsf(speed) > 1.0f || now - run.since > 12000000u)
    {
        Fail(RETRACT_FAILED);
        return;
    }
    // Ramp up against a loaded stop. On breakaway, unload in proportion to closing speed.
    run.pull = float_constrain(run.pull + dt * float_constrain(26 * (.18f + speed), -14, 4), 0, kMaxPull);
    float nm = float_constrain(run.pull + 4.0f * speed, 0, kMaxPull);
    Pull(req, nm);
    if (leg->length_m > .319f)
        return;
    if (run.pull < 8.0f) // Unexpectedly unloaded mechanism.
    {
        Fail(RETRACT_FAILED);
        return;
    }
    float trim = float_constrain(nm - Balance(leg->length_m), -kTrimLimit, kTrimLimit);
    run.trim[0] = -trim;
    run.trim[1] = trim;
    robot.state = SYSID_STATE_RUNNING;
    Target(.270f, kHomeDeg * PI / 180);
    Position(ENTRY, 2.8f, now);
}

static void Recover(uint64_t now, bool direct_preload)
{
    // All visits of a pose are adjacent. Two static directions share one retry;
    // all waveforms at a dynamic point also share one. Zero means none spent.
    unsigned pose = run.trial == SYSID_HIP_STATIC ? 1 + (robot.static_visit_id - 7u) / 2u
                                                 : kEntryId + run.point;
    robot.phase = SYSID_PHASE_UNSETTLED;
    run.balance_leg = 0;
    if (run.retried_pose == pose)
    {
        ++run.rejected;
        run.pending = true;
        return;
    }
    run.retried_pose = pose;
    run.retry = true;
    ++run.recoveries;
    if (direct_preload)
        Position(PRELOAD, kPreloadTime, now);
    else
        Position(RECENTER, 1.8f, now);
}

static bool Matched(void)
{
    bool matched_hold = USE_MATCHED_GRID && (run.stage == APPROACH || run.stage == FREEZE);
    float limit = matched_hold ? kStaticTolerance : .010f;
    return Still() && fabsf(Error(run.goal[0], Leg()->joint[0].q_rad)) <= limit &&
           fabsf(Error(run.goal[1], Leg()->joint[1].q_rad)) <= limit;
}

static bool ApproachOK(void)
{
    return (Leg()->hip_delta_rad - run.pre_delta) * run.direction >= .020f;
}

static void Move(ChassisRequest *req, uint64_t now, float dt)
{
    float elapsed = (now - run.since) * 1e-6f;
    float t = fminf(elapsed / run.duration, 1);
    float ref[2], speed[2];
    for (unsigned j = 0; j < 2; j++)
    {
        float delta = run.goal[j] - run.from[j];
        ref[j] = run.from[j] + Smooth(t) * delta;
        speed[j] = 6 * t * (1 - t) * delta / run.duration;
    }
    robot.phase = run.stage == RECENTER ? SYSID_PHASE_UNSETTLED : SYSID_PHASE_POSITIONING;
    // Start canceling the opposite preload in the decelerating half of the
    // approach. Stop integrating as soon as the stationary acceptance window starts.
    bool balance = USE_MATCHED_GRID && run.stage == APPROACH ? t >= .5f && (t < 1 || !Matched()) : t >= 1;
    Track(req, ref, speed, balance, dt);
    if (robot.state == SYSID_STATE_FAULT)
        return;
    // Abort a jammed transition rather than winding trim against an obstacle.
    float worst = fmaxf(fabsf(Error(ref[0], Leg()->joint[0].q_rad)), fabsf(Error(ref[1], Leg()->joint[1].q_rad)));
    if (worst < .10f && robot.phase != SYSID_PHASE_TORQUE_LIMIT)
        run.bad_since = 0;
    else if (!run.bad_since)
        run.bad_since = now;
    if (worst > .17f || (run.bad_since && now - run.bad_since > 150000u))
    {
        Fail(TRACKING);
        return;
    }
    if (t < 1)
        return;
    unsigned stable_us = run.stage == PRELOAD ? kPreloadStableUs : run.stage == APPROACH ? kApproachStableUs : 300000;
    bool static_move = USE_MATCHED_GRID && (run.stage == PRELOAD || run.stage == APPROACH);
    if (Held(Matched() && robot.phase != SYSID_PHASE_TORQUE_LIMIT, now, stable_us))
    {
        switch (run.stage)
        {
        case ENTRY: run.pending = true; break;
        case PRELOAD:
            run.pre_delta = Leg()->hip_delta_rad;
            run.pre_bias = .5f * (run.trim[1] - run.trim[0]);
            Position(APPROACH, kApproachTime, now);
            break;
        case APPROACH:
            if (!ApproachOK())
                Recover(now, false);
            else
                Enter(FREEZE, now);
            break;
        case RECENTER: Select(now); break;
        case CENTER:
        {
            // A stationary approach can leave the full breakaway load in the
            // trim. Start both directions near its midpoint, not at one extreme.
            float current = .5f * (run.trim[1] - run.trim[0]);
            if (run.balance_leg)
            {
                if (run.balance_leg == 2)
                    run.first_bias = current;
                if (run.balance_leg < 4)
                {
                    ++run.balance_leg;
                    Position(CENTER, .85f, now);
                    break;
                }
                run.point_bias = .5f * (run.first_bias + current);
#if defined(SPRING_RETEST)
                // Right 5: P2 triangle trim near -1.9 Nm moved the mean length by +5 mm.
                // P2 chirp and other 260 mm runs centered within +/-0.5 Nm of Balance().
                // Bound the midpoint only; keep the existing 2 Nm correction cap and all guards.
                if (run.point == 2)
                    run.point_bias = float_constrain(run.point_bias, -.5f, .5f);
#endif
                run.balance_leg = 0;
            }
            float correction = (kExtended ? run.point_bias : run.neutral) - current;
            float change = float_constrain(correction, -2, 2);
            run.trim[0] = float_constrain(run.trim[0] - change, -kTrimLimit, kTrimLimit);
            run.trim[1] = float_constrain(run.trim[1] + change, -kTrimLimit, kTrimLimit);
            if (kExtended)
            {
                // No static swing preload during reversals. Keep the differential
                // compensation; cap common torque to avoid creeping on one side.
                float common = .5f * (run.trim[0] + run.trim[1]);
                float excess = common - float_constrain(common, -.35f, .35f);
                for (unsigned j = 0; j < 2; ++j)
                    run.trim[j] = float_constrain(run.trim[j] - excess, -kTrimLimit, kTrimLimit);
            }
            run.stalled_since = 0;
            run.low = run.high = 0;
            run.window = 0;
            Enter(EXCITE, now);
            break;
        }
        case RETURN:
            run.pull = .5f * (robot.hold_bias_nm[1] - robot.hold_bias_nm[0]);
            run.release_delta = Leg()->hip_delta_rad;
            Enter(RELEASE, now);
            break;
        default: Fail(TRACKING);
        }
    }
    else if (elapsed > run.duration + (static_move ? 3.0f : 4.0f))
    {
        if (run.stage == ENTRY || run.stage == RECENTER || run.stage == RETURN)
            Fail(TRACKING);
        else
        {
            // Only a small stationary miss can skip the redundant move to center.
            bool direct = static_move && run.stage == APPROACH && worst < .020f &&
                          Still() && ApproachOK() && robot.phase == SYSID_PHASE_POSITIONING;
            Recover(now, direct);
        }
    }
}

static void Freeze(ChassisRequest *req, uint64_t now, float dt)
{
    const float zero[2] = {0};
    robot.phase = SYSID_PHASE_BASELINE;
    Track(req, run.goal, zero, false, dt);
    if (robot.state == SYSID_STATE_FAULT)
        return;
    if (Held(Matched() && ApproachOK() && robot.phase == SYSID_PHASE_BASELINE, now, kFreezeUs))
    {
        // Opposite preload and final approaches; keep only a slow scalar correction.
        float mid = .5f * (run.pre_bias + .5f * (run.trim[1] - run.trim[0]));
        if (kExtended)
        {
            // Only a pair at the same target cancels direction-dependent preload.
            float bias = .5f * (run.trim[1] - run.trim[0]);
            unsigned id = robot.static_visit_id;
            if (run.direction < 0)
            {
                run.pair_id = id;
                run.first_bias = bias;
            }
            else if (run.pair_id + 1 == id)
            {
                unsigned row = (id - 7) / (2 * kCols);
                mid = .5f * (run.first_bias + bias);
                ++run.row_count[row];
                run.row_bias[row] += (mid - run.row_bias[row]) / run.row_count[row];
            }
        }
        ++run.neutral_samples;
        run.neutral += (mid - run.neutral) / fminf(16, run.neutral_samples);
        run.pending = true;
    }
    else if (now - run.since > kFreezeTimeoutUs)
        Recover(now, false);
}


// Triangles have constant speed except for rounded corners. A short envelope at
// the start/end prevents a velocity-feedforward step. Return one cycle coordinate.
static float Wave(float t, float *offset, float *velocity, float *duration)
{
    float scale = run.retry ? .76f : 1.0f;
    if (run.trial == SYSID_HIP_TRIANGLE)
    {
        float v = kTriangleSpeedRadS[run.mode - SYSID_MODE_HIP_TRIANGLE_02];
        bool anti = run.axis == SYSID_HIP_BOTH_ANTI_PHASE;
        float peak = scale * (kExtended ? (anti ? .050f : .100f) : .066f);
        float period = 4 * peak / v;
        *duration = period * (v > .8f ? 6 : 3);
        float p = fmodf(t, period);
        float sign = p < period / 2 ? 1 : -1;
        float u = p - (sign > 0 ? .25f : .75f) * period;
        float round = fminf(.045f, .12f * period);
        float distance = fabsf(u) < round ? .5f * (round + u * u / round) : fabsf(u);
        *offset = sign * (peak - v * distance);
        *velocity = -sign * v * float_constrain(u / round, -1, 1) *
                    Smooth(fminf(t, *duration - t) / .035f);
        return t / period;
    }
    *duration = SWEEP_DURATION_S;
    float rate = (SWEEP_END_HZ - SWEEP_START_HZ) / *duration;
    float cycles = t * (SWEEP_START_HZ + .5f * rate * t);
    float frequency = SWEEP_START_HZ + rate * t;
    float peak = (run.axis == SYSID_HIP_BOTH_ANTI_PHASE ? .056f : .068f) * scale;
    float fade = fminf(t, *duration - t) / SWEEP_EDGE_S;
    float envelope = peak * Smooth(fade);
    if (kExtended)
    {
        bool anti = run.axis == SYSID_HIP_BOTH_ANTI_PHASE;
        float high = Smooth((frequency - HIP_SWEEP_BOOST_START_HZ) / (SWEEP_END_HZ - HIP_SWEEP_BOOST_START_HZ));
        envelope = .060f * scale * (1 + high * (anti ? .25f : .5f)) * float_constrain(fade, 0, 1);
    }
    *offset = envelope * sinf(2 * PI * cycles);
    *velocity = envelope * 2 * PI * frequency * cosf(2 * PI * cycles);
    return cycles;
}

static void Excite(ChassisRequest *req, uint64_t now, float dt)
{
    float t = (now - run.since) * 1e-6f;
    float u, v, duration;
    float cycles = Wave(t, &u, &v, &duration);
    if (t >= duration)
        u = v = 0;
    float ref[2], speed[2], measured = 0, worst = 0;
    for (unsigned j = 0; j < 2; j++)
    {
        int sign = run.axis == SYSID_HIP_BOTH_ANTI_PHASE ? (j ? -1 : 1) :
                   (run.axis == SYSID_HIP_BOTH_IN_PHASE || run.axis == j ? 1 : 0);
        ref[j] = run.center[j] + sign * u;
        speed[j] = sign * v;
        measured += sign * Error(Leg()->joint[j].q_rad, run.center[j]);
        worst = fmaxf(worst, fabsf(Error(ref[j], Leg()->joint[j].q_rad)));
    }
    if (run.axis >= SYSID_HIP_BOTH_IN_PHASE)
        measured *= .5f;
    robot.phase = SYSID_PHASE_EXCITE;
    Track(req, ref, speed, false, dt);
    // Do not allow the frozen static preload to drive one direction through a reversal.
    if (Fresh())
    {
        run.low = fminf(run.low, measured);
        run.high = fmaxf(run.high, measured);
    }
    bool bad = worst > .085f || robot.phase == SYSID_PHASE_TORQUE_LIMIT;
    if (!bad)
        run.bad_since = 0;
    else if (!run.bad_since)
        run.bad_since = now;
    // Extra early check for a leg staying at center despite a substantial request.
    if ((run.trial == SYSID_HIP && (t < 1 || t > duration - 1)) || fabsf(u) < .030f || fabsf(measured) > .008f)
        run.stalled_since = 0;
    else if (!run.stalled_since)
        run.stalled_since = now;
    bool stuck = (run.bad_since && now - run.bad_since > 80000u) ||
                 (run.stalled_since && now - run.stalled_since > 60000u);
    // An axis can track swing while the leg ratchets radially. Compare actual
    // length against instantaneous commanded length, not against the start pose.
    if (kExtended)
    {
        LegLengthState desired;
        const float delta[] = {Error(ref[0], ref[1]), 0}, zero[2] = {0};
        if (!LegLengthGeometry(&length_pid_config, delta, zero, &desired))
        {
            Fail(COMMAND);
            return;
        }
        if (fabsf(desired.length_m - Leg()->length_m) <= .017f)
            run.drift_since = 0;
        else if (!run.drift_since)
            run.drift_since = now;
        else if (now - run.drift_since > 100000u)
            stuck = true;
    }
    // Test each complete triangle or a 2 s section of chirp outside the fade-in/out.
    unsigned window = run.trial == SYSID_HIP_TRIANGLE ? (unsigned)(cycles + .0001f) :
                      (t < 1 ? 0 : 1 + (unsigned)((t - 1) / 2));
    // Use the same cycle index on both sides of a jittered end tick.
    if (run.trial == SYSID_HIP_TRIANGLE && t >= duration)
        window = run.mode == SYSID_MODE_HIP_TRIANGLE_10 ? 6 : 3;
    if (window != run.window)
    {
        bool check = run.trial == SYSID_HIP_TRIANGLE || (run.window && t <= duration - .9f);
        if (check && (run.low > -.010f || run.high < .010f))
            stuck = true;
        run.window = window;
        run.low = run.high = 0;
    }
    if (stuck)
    {
        Recover(now, false);
        const float hold[] = {Leg()->joint[0].q_rad, Leg()->joint[1].q_rad}, zero[2] = {0};
        Track(req, hold, zero, false, dt);
    }
    else if (t >= duration)
    {
        robot.phase = SYSID_PHASE_RECOVERY;
        run.pending = true;
    }
}

// Outside the measurement envelope, allow ONLY inward torque. Meter spring
// extension by varying the opposing torque, never by driving the long stop.
static void Release(ChassisRequest *req, uint64_t now, float dt)
{
    const ChassisLeg *leg = Leg();
    Transit(kReleaseId);
    float left = run.rest_length - leg->length_m;
    float speed = DeltaSpeed();
    robot.phase = SYSID_PHASE_RECOVERY;
    if (leg->length_m < .285f)
    {
        Fail(RETURN_FAILED);
        return;
    }
    if (run.stage == RELEASE)
    {
        float desired = .018f + .060f * Smooth((left - .005f) / .015f);
        // Slow (about 2.4 mm/s) over the final 5 mm; limit positional lead if stuck.
        run.release_delta = fminf(run.release_delta + desired * dt, leg->hip_delta_rad + .020f);
        float error = leg->hip_delta_rad - run.release_delta;
        run.pull = float_constrain(run.pull + float_constrain(140 * error, -2.0f, 3.0f) * dt, 0, kMaxPull);
        float nm = run.pull + 30 * error + 5 * (speed - desired);
        Pull(req, nm);
        // A loaded stop can settle short of its unloaded reading. Do not drop
        // restraint on a speed spike or timeout: brake, then bleed off torque.
        bool near_stop = leg->length_m >= length_pid_config.maximum_m - .002f;
        bool settled = Held(near_stop && Still(), now, 600000u);
        if (settled || (left <= .0003f && fabsf(speed) < .10f && Fresh()) ||
            now - run.since > 28000000u)
        {
            run.pull = float_constrain(nm, 0, kMaxPull);
            Enter(UNLOAD, now);
        }
        return;
    }
    // At speed keep the velocity brake. If settling is slow, decay the
    // baseline rather than switching the drive off with torque still applied.
    if (Fresh())
    {
        float rate = fabsf(speed) < .075f ? 6.0f : (now - run.since > 8000000u ? 1.0f : 0.0f);
        run.pull = fmaxf(0, run.pull - rate * dt);
    }
    Pull(req, run.pull + 5 * fmaxf(0, speed - .045f));
    bool released = robot.hold_bias_nm[1] == 0 && Still() &&
                    fabsf(leg->joint[0].tau_nm) < .8f && fabsf(leg->joint[1].tau_nm) < .8f;
    if (Held(released, now, 400000))
    {
        if (leg->length_m < length_pid_config.maximum_m - .002f)
        {
            Fail(RETURN_FAILED); // Stationary but not extended: never signal success.
            return;
        }
        Enter(DONE, now);
        Transit(kDoneId);
        robot.state = SYSID_STATE_FINISHED;
        robot.phase = run.rejected ? SYSID_PHASE_UNSETTLED : SYSID_PHASE_RECOVERY;
    }
}

static bool NormalLength(float length)
{
    return length > length_pid_config.minimum_m + kMargin && length < length_pid_config.maximum_m - kMargin;
}

static bool Healthy(uint64_t now)
{
    const ChassisLeg *leg = Leg();
    const bool end_phase = run.stage == ARM || run.stage == RETRACT ||
                           run.stage == RELEASE || run.stage == UNLOAD;
    const bool length_ok = end_phase ? leg->length_m > length_pid_config.minimum_m + kMargin &&
                                      leg->length_m <= kEndReadingMax
                                    : NormalLength(leg->length_m);
    if (run.last && (now <= run.last || now - run.last > 10000u))
        Fail(TIMING);
    else if (!leg->geometry_valid || !(leg->hip_delta_rad < 0 && leg->hip_delta_rad > -PI) ||
             !isfinite(leg->angle_rad) || !isfinite(leg->length_m))
        Fail(FEEDBACK);
    else if (!length_ok || fabsf(Error(leg->angle_rad, kHomeDeg * PI / 180)) > .80f)
        Fail(TRAVEL);
    for (unsigned j = 0; j < 2 && robot.state != SYSID_STATE_FAULT; j++)
    {
        const ChassisJointFeedback *fb = &leg->joint[j];
        if (!fb->valid || !isfinite(fb->q_rad) || !isfinite(fb->qd_rad_s) || !isfinite(fb->tau_nm) ||
            !isfinite(fb->temperature_c))
            Fail(FEEDBACK);
        else if (fabsf(fb->qd_rad_s) > 4.0f)
            Fail(TRAVEL);
    }
    return robot.state != SYSID_STATE_FAULT;
}

static void Control(ChassisRequest *req, uint64_t now)
{
    if (!Healthy(now))
        return;
    const ChassisLeg *leg = Leg();
    float dt = run.last ? (now - run.last) * 1e-6f : .002f;
    run.last = now;
    if (run.stage == ARM)
    {
        if (!run.since)
            run.since = now;
        if (leg->length_m < length_pid_config.maximum_m - .002f ||
            fabsf(Error(leg->angle_rad, kHomeDeg * PI / 180)) > .52f || now - run.since > 2000000u)
        {
            Fail(START_POSE);
            return;
        }
        if (!Held(Still(), now, 200000))
            return;
        robot.state = SYSID_STATE_RETRACTING;
        robot.phase = SYSID_PHASE_POSITIONING;
        run.shortest = leg->length_m;
        run.rest_length = fminf(leg->length_m, length_pid_config.maximum_m);
        Enter(RETRACT, now);
    }
    if (run.pending)
        Next(now);
    if (run.stage == RETRACT)
        Retract(req, now, dt);
    else if (run.stage == RELEASE || run.stage == UNLOAD)
        Release(req, now, dt);
    else
    {
        // Brake before recovery, keeping a margin to the measured travel guard.
        // Project 18 ms of measured radial velocity (max |dL/ddelta| < .16 m/rad).
        float predicted = leg->length_m + .018f * .16f * DeltaSpeed();
        if ((run.stage == EXCITE || run.stage == PRELOAD || run.stage == APPROACH || run.stage == FREEZE) &&
            (predicted < .175f || predicted > .321f))
            Recover(now, false);
        if (run.pending)
        {
            const float hold[] = {leg->joint[0].q_rad,leg->joint[1].q_rad}, zero[2] = {0};
            Track(req, hold, zero, false, dt);
        }
        else if (run.stage == FREEZE)
            Freeze(req, now, dt);
        else if (run.stage == EXCITE)
            Excite(req, now, dt);
        else
            Move(req, now, dt);
    }
    if (robot.state == SYSID_STATE_FAULT || robot.state == SYSID_STATE_FINISHED)
        return;
    const float *ref = &req->hip_position_rad[kFirst];
    const float *ff = &req->hip_torque_nm[kFirst];
    if (req->hip_torque_mask)
    {
        if (req->hip_torque_mask != SYSID_JOINT_MASK || !(ff[0] == -ff[1] && ff[1] >= 0 && ff[1] <= kMaxPull))
            Fail(COMMAND);
    }
    else
    {
        LegLengthState geo;
        const float q[] = {Error(ref[0], ref[1]),0}, zero[2] = {0};
        if (!(q[0] < 0) || !LegLengthGeometry(&length_pid_config, q, zero, &geo) ||
            !NormalLength(geo.length_m) || !isfinite(ff[0]) || !isfinite(ff[1]))
            Fail(COMMAND);
    }
    req->enabled = robot.state != SYSID_STATE_FAULT;
}

void HorizontalInit(void)
{
    robot.rc_data = RemoteControlInit(SYSID_RC_PORT);
    if (!robot.rc_data || !VofaInit())
        return;
    for (unsigned j = kFirst; j < kFirst+2; j++)
    {
        chassis_init_config.hip[j].kp_nm_per_rad = kKp;
        chassis_init_config.hip[j].kd_nm_per_rad_s = kKd;
        chassis_init_config.hip[j].max_torque_nm = kLimit;
    }
    chassis_init_config.feedback_timeout_ms = 10;
    const ChassisGeometryConfig *g = &chassis_init_config.geometry;
    length_pid_config.first_m = g->first_m;
    length_pid_config.second_m = g->second_m;
    length_pid_config.virtual_second_m = g->virtual_second_m;
    length_pid_config.epsilon = g->singular_epsilon_m;
    robot.chassis = ChassisInit(&chassis_init_config);
}

void HorizontalTask(void)
{
    static TickType_t last;
    TickType_t tick = xTaskGetTickCount();
    if (tick - last < configTICK_RATE_HZ / SYSID_CONTROL_HZ)
        return;
    last = tick;
    uint64_t now = DWT_GetTimeline_us();
    ChassisRequest request = {0};
    if (robot.chassis)
        ChassisFeedbackUpdate(robot.chassis);
    taskENTER_CRITICAL();
    bool online = robot.rc_data && RemoteControlIsOnline();
    uint8_t left = online ? robot.rc_data[TEMP].rc.switch_left : RC_SW_OFF;
    uint8_t right = online ? robot.rc_data[TEMP].rc.switch_right : RC_SW_OFF;
    taskEXIT_CRITICAL();
    if (!robot.chassis)
        Fail(DRIVE);
    else if (!online || switch_is_off(left) || switch_is_off(right))
        robot.state = SYSID_STATE_NEED_ESTOP;
    else if (!switch_is_up(left) || !switch_is_up(right))
    {
        run = (SpringRun){.point = kFirstPoint, .neutral = SYSID_TEST_SIDES == 1 ? .90f : .80f};
        Transit(kEntryId);
        robot.state = SYSID_STATE_READY;
        robot.phase = SYSID_PHASE_NONE;
        robot.hold_bias_nm[0] = robot.hold_bias_nm[1] = 0;
    }
    else if (robot.state == SYSID_STATE_READY || robot.state == SYSID_STATE_RETRACTING ||
             robot.state == SYSID_STATE_RUNNING)
        Control(&request, now);

    if (robot.chassis)
    {
        ChassisTask(robot.chassis, &request);
        if (request.enabled && (!robot.chassis->enabled || robot.chassis->clipped))
        {
            Fail(DRIVE);
            request = (ChassisRequest){0};
            ChassisTask(robot.chassis, &request);
        }
    }
    if (robot.state == SYSID_STATE_FINISHED && !run.notified)
        run.notified = BuzzerBeep(3) != 0;
    VofaTick(&request, now, online, SYSID_JOINT_MASK, run.trial, run.mode, run.axis, run.direction);
}
