// Spring removed, wheel suspended. Same motion program and calibrated shaft frame on either rig.
#include "../motor_sysid_horizontal/horizontal.h"
#include "robot_config.h"
#include "vofa_watch.h"
#include "buzzer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "user_lib.h"
#include "protocol.h"

_Static_assert(SYSID_REAL_HARDWARE && SYSID_EXPERIMENT == SYSID_HIP_BATCH && SYSID_SINGLE_NO_SPRING &&
               !SYSID_INIT_ALL && !SYSID_WHEEL_MASK && (SYSID_TEST_SIDES == 1 || SYSID_TEST_SIDES == 2),
               "Single-leg no-spring rig only");
_Static_assert(SYSID_CONTROL_HZ == 500 && configTICK_RATE_HZ % SYSID_CONTROL_HZ == 0, "Wrong rate");

enum { kSide = SYSID_TEST_SIDES == 1 ? CHASSIS_LEFT : CHASSIS_RIGHT, kFirst = 2 * kSide };
static const float kKp = 40, kKd = 1.2f;
static const float kPre = .055f;
static const float kTrim = 2.8f;

typedef enum
{
    ARM, RETRACT, ENTRY, PRELOAD, APPROACH, FREEZE, CENTER, BASELINE,
    WAVEFORM, RAMP, RECOVERY, RECENTER, PARK, HOLD
} Stage;

typedef enum
{
    NO_FAULT, FEEDBACK, TIMING, TRAVEL, START_POSE, RETRACT_FAILED, TRACKING, HOT, COMMAND, DRIVE
} Fault;

typedef struct
{
    Stage stage;
    Fault fault;
    Target target;
    uint64_t since, stable, last, lag, motion;
    unsigned index, pose, item, retry, rejected, recoveries, window, samples, failures;
    float from[2], goal[2], trim[2], initial_trim[2], duration, pre_delta;
    float low, high, ramp_sum, base, start_angle, start_length, shortest, pull;
    bool notified, pending, failed;
} Sweep;

static Sweep bench; // Ozone: bench.stage, bench.fault, bench.recoveries, bench.rejected

static const ChassisLeg *Leg(void)
{
    return &robot.chassis->legs[kSide];
}

static float Wrap(float a)
{
    return remainderf(a, 2 * PI);
}

static bool Fresh(void)
{
    return Leg()->joint[0].updated && Leg()->joint[1].updated;
}

static bool Still(void)
{
    return Fresh() && fabsf(Leg()->joint[0].qd_rad_s) < .08f && fabsf(Leg()->joint[1].qd_rad_s) < .08f;
}

static void Fail(Fault code)
{
    bench.fault = code;
    robot.state = SYSID_STATE_FAULT;
    robot.phase = SYSID_PHASE_UNSETTLED;
}

static void Enter(Stage stage, uint64_t now)
{
    bench.stage = stage;
    bench.since = now;
    bench.stable = bench.lag = bench.motion = 0;
}

static bool Held(bool valid, uint64_t now, uint32_t us)
{
    if (!valid)
        bench.stable = 0;
    else if (!bench.stable)
        bench.stable = now;
    return bench.stable && now - bench.stable >= us;
}

static float Span(void)
{
    return ZERO_SPAN * kRad;
}

static bool InTravel(float length)
{
    return length > length_pid_config.minimum_m + HIP_SWEEP_STOP_MARGIN_M &&
           length < length_pid_config.maximum_m - HIP_SWEEP_STOP_MARGIN_M;
}

static bool Healthy(uint64_t now)
{
    const ChassisLeg *leg = Leg();
    if (bench.last && (now <= bench.last || now - bench.last > 10000u))
        Fail(TIMING);
    else if (!leg->geometry_valid || !isfinite(leg->angle_rad) || !isfinite(leg->length_m) ||
             !(leg->hip_delta_rad < 0 && leg->hip_delta_rad > -PI))
        Fail(FEEDBACK);
    else if (fabsf(leg->angle_rad) >= Span() + 8 * kRad ||
             (!(ZERO_VERTICAL && bench.stage <= RETRACT) && !InTravel(leg->length_m)) ||
             leg->length_m > length_pid_config.maximum_m + .001f || leg->length_m <= .17008f)
        Fail(TRAVEL);
    for (unsigned j = 0; j < 2 && robot.state != SYSID_STATE_FAULT; j++)
    {
        const ChassisJointFeedback *fb = &leg->joint[j];
        if (!fb->valid || !isfinite(fb->q_rad) || !isfinite(fb->qd_rad_s) ||
            !isfinite(fb->tau_nm) || !isfinite(fb->temperature_c))
            Fail(FEEDBACK);
        else if (fb->temperature_c >= 65)
            Fail(HOT);
        else if (fabsf(fb->qd_rad_s) >= 4)
            Fail(TRAVEL);
    }
    return robot.state != SYSID_STATE_FAULT;
}

// 1127 no-spring CAD with free wheel. Each row gives static holding torque
// [front, rear] at 0 and +90 degrees, in firmware coordinates. Changes of
// swing at a fixed length rotate the whole mechanism: G = G0*cos + G90*sin.
// This is a nominal controller input only (no learned load multiplier).
static void Gravity(float length, float angle, float g[2])
{
    static const float table[][4] = {
        {-1.756f,.893f,.692f,.547f}, {-1.795f,.945f,.825f,.616f}, {-1.813f,.980f,.953f,.684f},
        {-1.812f,1.000f,1.078f,.752f}, {-1.795f,1.007f,1.200f,.821f}, {-1.763f,1.002f,1.319f,.889f},
        {-1.715f,.985f,1.437f,.958f}, {-1.652f,.957f,1.553f,1.026f}, {-1.573f,.918f,1.668f,1.095f}
    };
    if (!ZERO_VERTICAL)
    {
        g[0] = g[1] = 0;
        return;
    }
    float bin = float_constrain((length - .170f) * 50, 0, 8);
    unsigned i = bin >= 8 ? 7 : (unsigned)bin;
    float a = bin - i;
    for (unsigned j = 0; j < 2; j++)
    {
        const float *p = &table[i][j], *q = &table[i + 1][j];
        g[j] = (p[0] + a * (q[0] - p[0])) * cosf(angle) +
               (p[2] + a * (q[2] - p[2])) * sinf(angle);
    }
}

static void SetTarget(Target target)
{
    bench.target = target;
    robot.static_visit_id = target.mode == SYSID_MODE_STATIC_HOLD ? target.point : 0;
    robot.workpoint_id = robot.static_visit_id ? 0 : target.point;
}

static void MoveTo(Stage stage, float minimum, uint64_t now)
{
    const Target *p = &bench.target;
    float a = length_pid_config.first_m, b = length_pid_config.second_m, l = p->length;
    float half = -acosf((l*l + a*a - b*b) / (2*l*a));
    if (stage == PRELOAD)
        half -= p->sign * kPre;
    bench.duration = minimum;
    for (unsigned j = 0; j < 2; j++)
    {
        // Keep the calibrated continuous shaft branch across +/-pi, not the shortest
        // swing through the back of the chassis.
        float desired = PI * .5f + p->swing + (j ? -half : half);
        float actual = Leg()->joint[j].q_rad;
        float change = Wrap(desired - actual);
        bench.from[j] = actual;
        bench.goal[j] = actual + change;
        bench.initial_trim[j] = bench.trim[j];
        float speed = .65f;
        bench.duration = fmaxf(bench.duration, 1.5f * fabsf(change) / speed);
    }
    Enter(stage, now);
}

static void Select(uint64_t now)
{
    if (bench.index < Visits())
    {
        SetTarget(GridTarget(bench.index));
        MoveTo(PRELOAD, 1.60f, now);
    }
    else if (bench.pose < PointCount())
    {
        SetTarget(DynamicTarget(bench.pose, bench.item));
        MoveTo(CENTER, bench.item ? .65f : 2.f, now);
    }
    else
    {
        SetTarget(Transit(kPark, ZERO_VERTICAL ? .315f : .260f, 0));
        MoveTo(PARK, 3.f, now);
    }
}

static void Advance(uint64_t now)
{
    if (bench.stage != ENTRY)
    {
        if (bench.target.trial == SYSID_HIP_STATIC)
            ++bench.index;
        else if (++bench.item == ItemCount(bench.target.point))
        {
            bench.item = 0;
            ++bench.pose;
        }
        if (!bench.failed)
            bench.failures = 0;
        bench.failed = false;
    }
    bench.retry = 0;
    bench.pending = false;
    Select(now);
}

// Expose the complete feedforward to VOFA. During an active trial it depends
// only on the commanded pose and a frozen per-trial trim, not measured torque.
static void Track(ChassisRequest *req, const float q[2], const float v[2], bool integrate, float dt)
{
    float delta[2] = {Wrap(q[0] - q[1]), 0}, zero[2] = {0};
    float swing = Wrap(q[1] + .5f * delta[0] - PI * .5f);
    LegLengthState geo;
    if (!(delta[0] < 0) || !LegLengthGeometry(&length_pid_config, delta, zero, &geo) ||
        !InTravel(geo.length_m) || !(fabsf(swing) < Span() + 4 * kRad))
    {
        Fail(COMMAND);
        return;
    }
    float g[2];
    Gravity(geo.length_m, swing, g);
    for (unsigned j = 0; j < 2; j++)
    {
        float error = Wrap(q[j] - Leg()->joint[j].q_rad);
        float pd = kKp * error - kKd * Leg()->joint[j].qd_rad_s;
        if (integrate && Fresh() && fabsf(error) > .003f)
        {
            float step = float_constrain(110 * error, -4, 4) * dt;
            if ((g[j] + pd + bench.trim[j]) * step <= 0 ||
                fabsf(g[j] + pd + bench.trim[j]) < HIP_TORQUE_LIMIT_NM - .5f)
                bench.trim[j] = float_constrain(bench.trim[j] + step, -kTrim, kTrim);
        }
        float ff = g[j] + bench.trim[j] + 1.2f * v[j] + .80f * float_constrain(v[j] / .12f, -1, 1);
        if (!isfinite(ff + pd) || fabsf(ff + pd) >= HIP_TORQUE_LIMIT_NM)
        {
            Fail(COMMAND);
            return;
        }
        req->hip_position_rad[kFirst+j] = q[j];
        req->hip_torque_nm[kFirst+j] = robot.hold_bias_nm[j] = ff;
    }
}

static void Hold(ChassisRequest *req)
{
    const float zero[2] = {0};
    Track(req, bench.goal, zero, false, 0);
}

static bool Matched(void)
{
    return Still() && fabsf(Wrap(bench.goal[0] - Leg()->joint[0].q_rad)) <= .010f &&
           fabsf(Wrap(bench.goal[1] - Leg()->joint[1].q_rad)) <= .010f;
}

static bool ApproachOK(void)
{
    return bench.target.sign * (Leg()->hip_delta_rad - bench.pre_delta) >= .020f;
}

static void Recover(uint64_t now)
{
    ++bench.recoveries;
    robot.phase = SYSID_PHASE_UNSETTLED;
    if (bench.stage == ENTRY || bench.stage == PARK || bench.stage == RECENTER || bench.stage == HOLD)
    {
        Fail(TRACKING);
        return;
    }
    if (bench.retry++ == 0)
        MoveTo(RECENTER, 1.45f, now);
    else
    {
        ++bench.rejected;
        bench.failed = bench.pending = true;
        if (++bench.failures >= 3)
            Fail(TRACKING);
    }
}

static void Move(ChassisRequest *req, uint64_t now, float dt)
{
    float elapsed = (now - bench.since) * 1e-6f;
    float t = fminf(1, elapsed / bench.duration), u = t*t*(3 - 2*t);
    float q[2], v[2];
    for (unsigned j = 0; j < 2; j++)
    {
        float diff = bench.goal[j] - bench.from[j];
        q[j] = bench.from[j] + diff*u;
        v[j] = diff * 6*t*(1-t) / bench.duration;
        if (t < 1)
            bench.trim[j] = (1-u) * bench.initial_trim[j];
    }
    robot.phase = bench.stage == RECENTER ? SYSID_PHASE_UNSETTLED : SYSID_PHASE_POSITIONING;
    Track(req, q, v, t >= 1, dt);
    if (robot.state == SYSID_STATE_FAULT)
        return;
    float worst = fmaxf(fabsf(Wrap(q[0]-Leg()->joint[0].q_rad)), fabsf(Wrap(q[1]-Leg()->joint[1].q_rad)));
    if (worst < .095f)
        bench.lag = 0;
    else if (!bench.lag)
        bench.lag = now;
    if (worst > .16f || (bench.lag && now - bench.lag > 140000u))
    {
        Fail(TRACKING);
        return;
    }
    if (t < 1)
        return;
    if (!Held(Matched(), now, bench.stage == PRELOAD ? 400000 : 300000))
    {
        if (elapsed > bench.duration + 4)
            Recover(now);
        return;
    }
    switch (bench.stage)
    {
    case ENTRY: bench.pending = true; break;
    case PRELOAD:
        bench.pre_delta = Leg()->hip_delta_rad;
        MoveTo(APPROACH, .95f, now);
        break;
    case APPROACH:
        if (ApproachOK())
            Enter(FREEZE, now);
        else
            Recover(now);
        break;
    case RECENTER: Select(now); break;
    case CENTER:
        bench.ramp_sum = 0;
        bench.samples = 0;
        Enter(BASELINE, now);
        break;
    case PARK:
        SetTarget(Transit(kDone, bench.target.length, 0));
        robot.phase = bench.rejected ? SYSID_PHASE_UNSETTLED : SYSID_PHASE_RECOVERY;
        robot.state = SYSID_STATE_HOLDING;
        Enter(HOLD, now);
        break;
    default: Fail(TRACKING);
    }
}

static void Freeze(ChassisRequest *req, uint64_t now)
{
    robot.phase = SYSID_PHASE_BASELINE;
    Hold(req);
    bool valid = Matched() && ApproachOK();
    if (Held(valid, now, 1200000))
        bench.pending = true;
    else if (now - bench.since > 2600000u)
        Recover(now);
}


static void Baseline(ChassisRequest *req, uint64_t now)
{
    robot.phase = SYSID_PHASE_BASELINE;
    Hold(req);
    if (bench.target.trial == SYSID_HIP_RAMP)
    {
        unsigned j = bench.target.axis;
        if (Still())
        {
            ++bench.samples;
            bench.ramp_sum += Leg()->joint[j].command_torque_nm;
        }
        else
        {
            bench.samples = 0;
            bench.ramp_sum = 0;
        }
        if (bench.samples >= 200 && Matched())
        {
            bench.start_angle = Leg()->joint[j].q_rad;
            bench.start_length = Leg()->length_m;
            bench.base = bench.ramp_sum / bench.samples;
            Enter(RAMP, now);
        }
        else if (now - bench.since > 1500000u)
            Recover(now);
    }
    else if (now - bench.since >= 500000)
    {
        // Never carry a full static friction preload into one side of a waveform.
        for (unsigned j = 0; j < 2; j++)
            bench.trim[j] = float_constrain(bench.trim[j], -.50f, .50f);
        bench.low = bench.high = 0;
        bench.window = 0;
        Enter(WAVEFORM, now);
    }
}

static void Ramp(ChassisRequest *req, uint64_t now)
{
    unsigned j = bench.target.axis;
    int sign = bench.target.sign;
    const ChassisJointFeedback *fb = &Leg()->joint[j];
    Hold(req);
    float extra = (now - bench.since) * 5e-7f;
    float displacement = sign * Wrap(fb->q_rad - bench.start_angle);
    if (!Fresh() || sign * fb->qd_rad_s < .08f)
        bench.motion = 0;
    else if (!bench.motion)
        bench.motion = now;
    if (fabsf(displacement) >= .045f || fabsf(Leg()->length_m - bench.start_length) >= .005f ||
        fabsf(fb->qd_rad_s) >= .70f || extra >= 3.6f)
    {
        Recover(now);
        return;
    }
    if (bench.motion && now - bench.motion >= 50000 && displacement >= .002f)
    {
        robot.phase = SYSID_PHASE_MOTION_DETECTED;
        Enter(RECOVERY, now);
        return;
    }
    float torque = bench.base + sign * extra;
    if (!isfinite(torque) || fabsf(torque) >= HIP_TORQUE_LIMIT_NM)
    {
        Fail(COMMAND);
        return;
    }
    robot.phase = SYSID_PHASE_EXCITE;
    req->hip_torque_mask = 1u << (kFirst+j);
    req->hip_torque_nm[kFirst+j] = robot.hold_bias_nm[j] = torque;
}

static void Excite(ChassisRequest *req, uint64_t now)
{
    const Target *p = &bench.target;
    float elapsed = (now - bench.since) * 1e-6f, duration;
    unsigned window;
    float velocity = 0;
    float wave = Wave(p, elapsed, bench.retry ? .8f : 1, &duration, &window, &velocity);
    bool done = elapsed >= duration;
    if (done)
        wave = 0;
    float q[2], v[2], measured = 0, worst = 0;
    for (unsigned j = 0; j < 2; j++)
    {
        int sign = p->axis == SYSID_HIP_BOTH_ANTI_PHASE ? (j ? -1 : 1) :
                   (p->axis == SYSID_HIP_BOTH_IN_PHASE || p->axis == j ? 1 : 0);
        q[j] = bench.goal[j] + sign * wave;
        v[j] = sign * velocity;
        measured += sign * Wrap(Leg()->joint[j].q_rad - bench.goal[j]);
        worst = fmaxf(worst, fabsf(Wrap(q[j] - Leg()->joint[j].q_rad)));
    }
    if (p->axis >= SYSID_HIP_BOTH_IN_PHASE)
        measured *= .5f;
    if (worst < .115f)
        bench.lag = 0;
    else if (!bench.lag)
        bench.lag = now;
    bool stuck = worst > .165f || (bench.lag && now - bench.lag > 120000u);
    if (Fresh())
    {
        bench.low = fminf(bench.low, measured);
        bench.high = fmaxf(bench.high, measured);
    }
    if (p->trial == SYSID_HIP_STEP)
    {
        if (done && (p->sign > 0 ? bench.high : -bench.low) < .015f)
            stuck = true;
    }
    else if (window != bench.window || done)
    {
        bool check = p->trial == SYSID_HIP_TRIANGLE || (bench.window && elapsed <= duration - .9f);
        if (check && (bench.low > -.010f || bench.high < .010f))
            stuck = true;
        bench.window = window;
        bench.low = bench.high = 0;
    }
    if (stuck)
    {
        Recover(now);
        const float actual[] = {Leg()->joint[0].q_rad, Leg()->joint[1].q_rad}, zero[2] = {0};
        Track(req, actual, zero, false, 0);
        return;
    }
    robot.phase = done ? SYSID_PHASE_RECOVERY : SYSID_PHASE_EXCITE;
    Track(req, q, v, false, 0);
    if (done)
        Enter(RECOVERY, now);
}

static void Entry(uint64_t now)
{
    robot.state = SYSID_STATE_RUNNING;
    SetTarget(Transit(kEntry, .260f, 0));
    MoveTo(ENTRY, 2.5f, now);
}

// Only the upright rig can start outside the measurement envelope. Opposing
// torque only until clear of the end stop. No position target beyond the guard.
static void Retract(ChassisRequest *req, uint64_t now, float dt)
{
    const ChassisLeg *leg = Leg();
    float closing = leg->joint[1].qd_rad_s - leg->joint[0].qd_rad_s;
    bench.shortest = fminf(bench.shortest, leg->length_m);
    if (leg->length_m > bench.shortest + .0015f || fabsf(closing) > .9f ||
        fabsf(leg->angle_rad) > .36f || leg->length_m < .300f || now - bench.since > 8500000u)
    {
        Fail(RETRACT_FAILED);
        return;
    }
    bench.pull = float_constrain(bench.pull + dt * float_constrain(14 * (.18f - closing), -6, 2), 0, 5);
    float torque = float_constrain(bench.pull - 3 * closing, 0, 5);
    req->hip_torque_mask = SYSID_JOINT_MASK;
    for (unsigned j = 0; j < 2; j++)
    {
        req->hip_position_rad[kFirst+j] = leg->joint[j].q_rad;
        req->hip_torque_nm[kFirst+j] = robot.hold_bias_nm[j] = j ? torque : -torque;
    }
    if (leg->length_m <= .318f)
    {
        float g[2];
        Gravity(leg->length_m, leg->angle_rad, g);
        for (unsigned j = 0; j < 2; j++)
            bench.trim[j] = float_constrain(robot.hold_bias_nm[j] - g[j], -kTrim, kTrim);
        Entry(now);
    }
}

static bool NearGuard(void)
{
    const ChassisLeg *leg = Leg();
    float front = leg->joint[0].qd_rad_s, rear = leg->joint[1].qd_rad_s;
    float angle = leg->angle_rad + .012f * (front + rear);
    float length = leg->length_m + .024f * .16f * (front - rear);
    return fabsf(angle) > Span() + 4.5f * kRad || length < .177f || length > .319f;
}

static void Control(ChassisRequest *req, uint64_t now)
{
    if (!Healthy(now))
        return;
    const ChassisLeg *leg = Leg();
    float dt = bench.last ? (now - bench.last) * 1e-6f : .002f;
    bench.last = now;
    if (bench.stage == ARM)
    {
        if (!bench.since)
            bench.since = now;
        if (leg->length_m < .200f || (!ZERO_VERTICAL && leg->length_m > .300f) ||
            fabsf(leg->angle_rad) > 15 * kRad || now - bench.since > 2000000u)
        {
            Fail(START_POSE);
            return;
        }
        if (!Held(Still(), now, 200000))
            return;
        if (ZERO_VERTICAL && leg->length_m > .318f)
        {
            bench.shortest = leg->length_m;
            robot.state = SYSID_STATE_RETRACTING;
            robot.phase = SYSID_PHASE_POSITIONING;
            Enter(RETRACT, now);
        }
        else
            Entry(now);
    }
    if (bench.pending)
        Advance(now);
    if (bench.stage == RETRACT)
        Retract(req, now, dt);
    else if (bench.stage == HOLD)
    {
        robot.phase = bench.rejected ? SYSID_PHASE_UNSETTLED : SYSID_PHASE_RECOVERY;
        Hold(req);
        if (fabsf(leg->length_m - bench.target.length) > .010f || fabsf(leg->angle_rad) > .08f)
            Fail(TRACKING);
    }
    else if (NearGuard() && bench.stage != ENTRY && bench.stage != PARK && bench.stage != RECENTER)
    {
        Recover(now);
        if (robot.state == SYSID_STATE_FAULT)
            return;
        if (bench.pending)
        {
            const float actual[] = {leg->joint[0].q_rad, leg->joint[1].q_rad}, zero[2] = {0};
            Track(req, actual, zero, false, 0);
        }
        else
            Move(req, now, dt);
    }
    else if (bench.stage == FREEZE)
        Freeze(req, now);
    else if (bench.stage == BASELINE)
        Baseline(req, now);
    else if (bench.stage == RAMP)
        Ramp(req, now);
    else if (bench.stage == WAVEFORM)
        Excite(req, now);
    else if (bench.stage == RECOVERY)
    {
        robot.phase = SYSID_PHASE_RECOVERY;
        Hold(req);
        if (now - bench.since >= 800000)
            bench.pending = true;
    }
    else
        Move(req, now, dt);
    if (robot.state == SYSID_STATE_FAULT)
        return;
    req->enabled = robot.state == SYSID_STATE_RETRACTING || robot.state == SYSID_STATE_RUNNING ||
                   robot.state == SYSID_STATE_HOLDING;
}

void HorizontalInit(void)
{
    robot.rc_data = RemoteControlInit(SYSID_RC_PORT);
    if (!robot.rc_data || !VofaInit())
        return;
    for (unsigned j = kFirst; j < kFirst + 2; j++)
    {
        chassis_init_config.hip[j].kp_nm_per_rad = kKp;
        chassis_init_config.hip[j].kd_nm_per_rad_s = kKd;
    }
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
        bench = (Sweep){0};
        SetTarget(Transit(kEntry, .260f, 0));
        robot.state = SYSID_STATE_READY;
        robot.phase = SYSID_PHASE_NONE;
        robot.hold_bias_nm[0] = robot.hold_bias_nm[1] = 0;
    }
    else if (robot.state == SYSID_STATE_READY || robot.state == SYSID_STATE_RETRACTING ||
             robot.state == SYSID_STATE_RUNNING || robot.state == SYSID_STATE_HOLDING)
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
    if (robot.state == SYSID_STATE_HOLDING && !bench.notified)
        bench.notified = BuzzerBeep(3) != 0;
    VofaTick(&request, now, online, SYSID_JOINT_MASK, bench.target.trial, bench.target.mode,
             bench.target.axis, bench.target.sign);
}
