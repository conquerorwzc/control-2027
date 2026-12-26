// Fixed horizontal rig only. Spring installed, wheel free. Never enable both legs.
#include "../motor_sysid_horizontal/horizontal.h"
#include "robot_config.h"
#include "vofa_watch.h"
#include "buzzer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "user_lib.h"

#if (defined(SPRING_CHECK) + defined(SPRING_GRID) + defined(SPRING_DYNAMIC) + defined(SPRING_FULL)) != 1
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

#if defined(SPRING_CHECK)
static const unsigned kVisits = 6, kPoints = 1, kItems = 2;
#elif defined(SPRING_GRID)
static const unsigned kVisits = 200, kPoints = 0, kItems = 7;
#elif defined(SPRING_DYNAMIC)
static const unsigned kVisits = 0, kPoints = 7, kItems = 7;
#else
static const unsigned kVisits = 200, kPoints = 7, kItems = 7;
#endif

static const float kBaseDeg = SYSID_TEST_SIDES == 1 ? HIP_LEFT_1739_SWING_DEG : HIP_RIGHT_1939_SWING_DEG;
static const float kKp = 76.0f, kKd = 3.4f, kLimit = 30.0f;
static const float kMargin = 0.010f; // Normal operation: 170.08 to 325.72 mm.
static const float kLongTolerance = 0.001f;
static const float kTrimLimit = 6.5f;
static const float kMaxPull = 24.0f;
static const float kMaxTemperature = 65.0f; // Bench stop, not a motor rating.

typedef enum
{
    ARM, RETRACT, ENTRY, PRELOAD, APPROACH, FREEZE, CENTER, EXCITE, RECENTER, RETURN, RELEASE, UNLOAD, DONE
} Stage;

typedef enum
{
    OK, FEEDBACK, TIMING, TRAVEL, START_POSE, RETRACT_FAILED, TRACKING, RETURN_FAILED, HOT, COMMAND, DRIVE
} Fault;

typedef struct
{
    Stage stage;
    Fault fault;
    uint64_t since, stable, last, bad_since;
    unsigned visit, point, item;
    unsigned retry, rejected, recoveries, window;
    float from[2], center[2], goal[2], trim[2], duration;
    float pull, shortest, pre_delta, low, high, release_delta, rest_length;
    float pre_bias, neutral;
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
    run.stable = run.bad_since = 0;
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

static void Position(Stage stage, float duration, uint64_t now)
{
    run.duration = duration;
    for (unsigned j = 0; j < 2; j++)
    {
        run.from[j] = Leg()->joint[j].q_rad;
        run.goal[j] = run.center[j];
        if (stage == PRELOAD)
            run.goal[j] += (j ? 1 : -1) * run.direction * .055f;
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

// Absolute targets. No point or reversal is generated from the previous measured endpoint.
static void Select(uint64_t now)
{
    if (run.visit < kVisits)
    {
        unsigned row = run.visit / 20, col = (run.visit / 2) % 10;
#if defined(SPRING_CHECK)
        static const unsigned rows[] = {9, 5, 0};
        row = rows[run.visit / 2];
        col = 5;
#else
        if (row % 2)
            col = 9 - col;
#endif
        run.trial = SYSID_HIP_STATIC;
        run.axis = SYSID_HIP_FRONT;
        run.mode = SYSID_MODE_STATIC_HOLD;
        run.direction = (run.visit % 2) ? 1 : -1;
        robot.static_visit_id = 7 + 2 * (10 * row + col) + run.visit % 2;
        Target(.200f + .100f * row / 9, kBaseDeg * PI / 180 + .18f * (2.0f * col / 9 - 1));
        Position(PRELOAD, 1.7f, now);
    }
    else if (run.point < kPoints)
    {
        static const float lengths[] = {.270f,.290f,.260f,.210f,.210f,.290f,.260f};
        robot.static_visit_id = 0;
        robot.workpoint_id = run.point;
        unsigned i = run.item;
#if defined(SPRING_CHECK)
        i = i ? 6 : 0; // Slow reciprocation and differential chirp.
#endif
        run.trial = i < 3 ? SYSID_HIP_TRIANGLE : SYSID_HIP;
        run.axis = i < 3 ? SYSID_HIP_BOTH_ANTI_PHASE : (SysIdHipPattern)(i - 3);
        run.mode = i < 3 ? (SysIdMode)(SYSID_MODE_HIP_TRIANGLE_02 + i) : SYSID_MODE_HIP_IN_PHASE;
        run.direction = 1;
        float deg = run.point == 0 ? kBaseDeg : (run.point <= 3 ? 5 : 20);
        Target(lengths[run.point], deg * PI / 180);
        Position(CENTER, run.item ? .8f : 2.4f, now);
    }
    else
    {
        Transit(kReturnId);
        Target(.305f, kBaseDeg * PI / 180);
        Position(RETURN, 3, now);
    }
}

static void Next(uint64_t now)
{
    if (run.stage != ENTRY)
    {
        if (run.trial == SYSID_HIP_STATIC)
            ++run.visit;
        else if (++run.item == kItems)
        {
            run.item = 0;
            ++run.point;
        }
    }
    run.retry = 0;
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
    float barrier = fmaxf(0, ahead - .318f) - fmaxf(0, .180f - ahead);
    nominal += float_constrain(700 * barrier, -5, 5);
    for (unsigned j = 0; j < 2; j++)
    {
        const ChassisJointFeedback *fb = &Leg()->joint[j];
        float error = Error(ref[j], fb->q_rad);
        float motion = 2.8f * speed[j] + 1.55f * float_constrain(speed[j] / .12f, -1, 1);
        float ff = (j ? nominal : -nominal) + motion;
        float pd = kKp * error - kKd * fb->qd_rad_s;
        if (balance && Fresh() && fabsf(error) > .003f)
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
    Target(.270f, kBaseDeg * PI / 180);
    Position(ENTRY, 2.8f, now);
}

static void Recover(uint64_t now)
{
    ++run.recoveries;
    robot.phase = SYSID_PHASE_UNSETTLED;
    // Cancel this waveform; never extend the period or integrate a failed reversal.
    if (run.retry++)
    {
        ++run.rejected;
        run.pending = true;
    }
    else
        Position(RECENTER, 1.8f, now);
}

static bool Matched(void)
{
    return Still() && fabsf(Error(run.goal[0], Leg()->joint[0].q_rad)) <= .010f &&
           fabsf(Error(run.goal[1], Leg()->joint[1].q_rad)) <= .010f;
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
    Track(req, ref, speed, t >= 1, dt);
    if (t < 1 || robot.state == SYSID_STATE_FAULT)
        return;
    if (Held(Matched() && robot.phase != SYSID_PHASE_TORQUE_LIMIT, now, run.stage == PRELOAD ? 450000 : 300000))
    {
        switch (run.stage)
        {
        case ENTRY: run.pending = true; break;
        case PRELOAD:
            run.pre_delta = Leg()->hip_delta_rad;
            run.pre_bias = .5f * (run.trim[1] - run.trim[0]);
            Position(APPROACH, .9f, now);
            break;
        case APPROACH:
            if (!ApproachOK())
                Recover(now);
            else
                Enter(FREEZE, now);
            break;
        case RECENTER: Select(now); break;
        case CENTER:
        {
            // A stationary approach can leave the full breakaway load in the
            // trim. Start both directions near its midpoint, not at one extreme.
            float current = .5f * (run.trim[1] - run.trim[0]);
            float change = float_constrain(run.neutral - current, -2, 2);
            run.trim[0] = float_constrain(run.trim[0] - change, -kTrimLimit, kTrimLimit);
            run.trim[1] = float_constrain(run.trim[1] + change, -kTrimLimit, kTrimLimit);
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
    else if (elapsed > run.duration + 4)
    {
        if (run.stage == ENTRY || run.stage == RECENTER || run.stage == RETURN)
            Fail(TRACKING);
        else
            Recover(now);
    }
}

static void Freeze(ChassisRequest *req, uint64_t now, float dt)
{
    const float zero[2] = {0};
    robot.phase = SYSID_PHASE_BASELINE;
    Track(req, run.goal, zero, false, dt);
    if (Held(Matched() && ApproachOK() && robot.phase == SYSID_PHASE_BASELINE, now, 1200000))
    {
        // Opposite preload and final approaches; keep only a slow scalar correction.
        float mid = .5f * (run.pre_bias + .5f * (run.trim[1] - run.trim[0]));
        ++run.neutral_samples;
        run.neutral += (mid - run.neutral) / fminf(16, run.neutral_samples);
        run.pending = true;
    }
    else if (now - run.since > 2600000u)
        Recover(now);
}


// Triangles have constant speed except for rounded corners. A short envelope at
// the start/end prevents a velocity-feedforward step. Return one cycle coordinate.
static float Wave(float t, float *offset, float *velocity, float *duration)
{
    float scale = run.retry ? .76f : 1.0f;
    if (run.trial == SYSID_HIP_TRIANGLE)
    {
        float v = kTriangleSpeedRadS[run.mode - SYSID_MODE_HIP_TRIANGLE_02];
        float peak = .066f * scale;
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
    float envelope = peak * Smooth(fminf(t, *duration - t) / SWEEP_EDGE_S);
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
        Recover(now);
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
    if (leg->length_m < .285f || fabsf(speed) > .85f || now - run.since > 28000000u)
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
        if (left <= .0003f && fabsf(speed) < .10f && Fresh())
        {
            run.pull = float_constrain(nm, 0, kMaxPull);
            Enter(UNLOAD, now);
        }
        return;
    }
    if (left > .0015f || now - run.since > 8000000u)
    {
        Fail(RETURN_FAILED);
        return;
    }
    // Reduce the remaining restraint gradually, pausing the ramp while moving.
    if (Fresh() && fabsf(speed) < .075f)
        run.pull = fmaxf(0, run.pull - 6 * dt);
    Pull(req, run.pull + 5 * fmaxf(0, speed - .045f));
    bool released = robot.hold_bias_nm[1] == 0 && left <= .0008f && Still() &&
                    fabsf(leg->joint[0].tau_nm) < .8f && fabsf(leg->joint[1].tau_nm) < .8f;
    if (Held(released, now, 400000))
    {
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
    if (run.last && (now <= run.last || now - run.last > 10000u))
        Fail(TIMING);
    else if (!leg->geometry_valid || !(leg->hip_delta_rad < 0 && leg->hip_delta_rad > -PI) ||
             !isfinite(leg->angle_rad) || !isfinite(leg->length_m))
        Fail(FEEDBACK);
    else if (leg->length_m <= length_pid_config.minimum_m + kMargin ||
             leg->length_m > length_pid_config.maximum_m + kLongTolerance ||
             ((run.stage >= ENTRY && run.stage <= RETURN) && !NormalLength(leg->length_m)) ||
             fabsf(Error(leg->angle_rad, kBaseDeg * PI / 180)) > .80f)
        Fail(TRAVEL);
    for (unsigned j = 0; j < 2 && robot.state != SYSID_STATE_FAULT; j++)
    {
        const ChassisJointFeedback *fb = &leg->joint[j];
        if (!fb->valid || !isfinite(fb->q_rad) || !isfinite(fb->qd_rad_s) || !isfinite(fb->tau_nm) ||
            !isfinite(fb->temperature_c))
            Fail(FEEDBACK);
        else if (fb->temperature_c >= kMaxTemperature)
            Fail(HOT);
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
            fabsf(Error(leg->angle_rad, kBaseDeg * PI / 180)) > .52f || now - run.since > 2000000u)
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
        // Soft intervention precedes the uncompromised 10 mm hard measurement guard.
        // Project 18 ms of measured radial velocity (max |dL/ddelta| < .16 m/rad).
        float predicted = leg->length_m + .018f * .16f * DeltaSpeed();
        if ((run.stage == EXCITE || run.stage == PRELOAD || run.stage == APPROACH || run.stage == FREEZE) &&
            (predicted < .178f || predicted > .317f))
            Recover(now);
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
        run = (SpringRun){.neutral = SYSID_TEST_SIDES == 1 ? .90f : .80f};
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
