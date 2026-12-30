#pragma once
// Fixed-body bench. Angles are atan2(wheel_x - hip_x, hip_z - wheel_z).
// Metadata in I3 distinguishes horizontal (version 4) and vertical (5).
typedef enum
{
    PLAN_GRID, PLAN_SHORT, PLAN_MID, PLAN_LONG, PLAN_DYNAMIC, PLAN_FULL
} ZeroPlan;

_Static_assert(ZERO_PLAN >= PLAN_GRID && ZERO_PLAN <= PLAN_FULL, "Missing plan");
_Static_assert(ZERO_SPAN >= 30 && ZERO_SPAN <= 80, "Unsafe angle span");
_Static_assert(ZERO_VERTICAL == 0 || ZERO_VERTICAL == 1, "Missing orientation");

enum { kColumns = 11, kRows = 10, kPoseCount = 15, kEntry = 240, kPark = 241, kDone = 242 };
static const float kRad = PI / 180.0f;
static const float kGridDeg[kColumns] = {-80, -60, -45, -30, -15, 0, 15, 30, 45, 60, 80};

static const float kLength[] = {.210f, .260f, .290f};

typedef struct
{
    float length, swing;
    unsigned point;
    SysIdTrial trial;
    SysIdHipPattern axis;
    SysIdMode mode;
    int sign;
} Target;

static float Degrees(float nominal)
{
    return nominal * (ZERO_SPAN / 80.f) * kRad;
}

static Target Transit(unsigned point, float length, float swing)
{
    return (Target){length, swing, point, SYSID_HIP_STATIC, SYSID_HIP_BOTH_IN_PHASE, SYSID_MODE_LEG_LENGTH, 1};
}

static unsigned Visits(void)
{
    return ZERO_PLAN == PLAN_FULL || ZERO_PLAN == PLAN_GRID ? 2 * kColumns * kRows : 0;
}

static Target GridTarget(unsigned index)
{
    unsigned row = index / (2 * kColumns);
    unsigned col = (index / 2) % kColumns;
    if (row % 2)
        col = kColumns - 1 - col;
    unsigned id = 1 + 2 * (row * kColumns + col) + index % 2;
    return (Target){.200f + .100f * row / (kRows - 1), Degrees(kGridDeg[col]), id, SYSID_HIP_STATIC,
                    SYSID_HIP_FRONT, SYSID_MODE_STATIC_HOLD, index % 2 ? 1 : -1};
}

// Fixed IDs, independent of the traversal order or which band was compiled.
// Each length visits -75,-45,0,+45,+75 degrees. The middle band is reversed.
static unsigned PointCount(void)
{
    if (ZERO_PLAN == PLAN_DYNAMIC || ZERO_PLAN == PLAN_FULL)
        return kPoseCount;
    return ZERO_PLAN >= PLAN_SHORT && ZERO_PLAN <= PLAN_LONG ? 5 : 0;
}

static unsigned PointId(unsigned index)
{
    unsigned row = PointCount() == 5 ? ZERO_PLAN - PLAN_SHORT : index / 5;
    unsigned col = index % 5;
    return 5 * row + (row == 1 ? 4 - col : col);
}

static bool HasRamp(unsigned id)
{
    return (id >= 5 && id < 10) || id % 5 == 2;
}

static unsigned ItemCount(unsigned id)
{
    return 20 + (HasRamp(id) ? 4 : 0);
}

static Target DynamicTarget(unsigned index, unsigned item)
{
    unsigned id = PointId(index);
    float swing = Degrees(45 * ((int)(id % 5) - 2));
    if (id % 5 == 0 || id % 5 == 4)
        swing = (id % 5 ? 1 : -1) * (ZERO_SPAN - 5) * kRad;
    Target target = Transit(id, kLength[id / 5], swing);
    if (HasRamp(id))
    {
        if (item < 4)
        {
            target.trial = SYSID_HIP_RAMP;
            target.mode = SYSID_MODE_HIP_RAMP;
            target.axis = (SysIdHipPattern)(item / 2);
            target.sign = item % 2 ? -1 : 1;
            return target;
        }
        item -= 4;
    }
    if (item < 12)
    {
        target.trial = SYSID_HIP_TRIANGLE;
        target.axis = (SysIdHipPattern)(item / 3);
        target.mode = (SysIdMode)(SYSID_MODE_HIP_TRIANGLE_02 + item % 3);
    }
    else if (item < 16)
    {
        target.trial = SYSID_HIP;
        target.axis = (SysIdHipPattern)(item - 12);
        target.mode = SYSID_MODE_HIP_IN_PHASE;
    }
    else
    {
        target.trial = SYSID_HIP_STEP;
        target.mode = SYSID_MODE_HIP_STEP;
        target.axis = (SysIdHipPattern)((item - 16) / 2);
        target.sign = item % 2 ? -1 : 1;
    }
    return target;
}

// Absolute displacement from the workpoint, not integrated from a measured endpoint.
static float Wave(const Target *target, float t, float scale, float *duration, unsigned *window, float *velocity)
{
    bool anti = target->axis == SYSID_HIP_BOTH_ANTI_PHASE;
    if (target->trial == SYSID_HIP_TRIANGLE)
    {
        float speed = kTriangleSpeedRadS[target->mode - SYSID_MODE_HIP_TRIANGLE_02];
        float peak = scale * (anti ? (target->point / 5 == 1 ? .080f : .070f) : .100f);
        float period = 4 * peak / speed;
        unsigned cycles = speed > .8f ? 6 : 3;
        *duration = period * cycles;
        *window = t >= *duration ? cycles : (unsigned)(t / period);
        float s = fmodf(peak + speed * fminf(t, *duration), 4 * peak);
        // Roll the velocity feedforward through zero at each corner.
        float corner = float_constrain((2 * peak - s) / (.030f * speed), -1, 1);
        float slope = fminf(s, 4 * peak - s) / (.030f * speed);
        float edge = fminf(t, *duration - t) / .030f;
        *velocity = speed * corner * float_constrain(fminf(slope, edge), 0, 1);
        return s <= 2 * peak ? s - peak : 3 * peak - s;
    }
    if (target->trial == SYSID_HIP_STEP)
    {
        *duration = 3;
        *window = 0;
        return scale * target->sign * .080f;
    }
    *duration = SWEEP_DURATION_S;
    *window = t < 1 ? 0 : 1 + (unsigned)((t - 1) / 2);
    float rate = (SWEEP_END_HZ - SWEEP_START_HZ) / *duration;
    float gain = float_constrain((SWEEP_START_HZ + rate * t - 3) / 2, 0, 1);
    float amp = .060f + (anti ? .010f : .025f) * gain * gain * (3 - 2 * gain);
    float edge = float_constrain(fminf(t, *duration - t), 0, 1);
    return scale * amp * edge * sinf(2 * PI * t * (SWEEP_START_HZ + .5f * rate * t));
}
