#pragma once

#include <math.h>
#include <stdint.h>

typedef enum
{
    WHEEL_SPEED_HOLD, WHEEL_BREAKAWAY, WHEEL_SPEED_CHIRP, WHEEL_FAST_CHIRP, WHEEL_CURRENT_PULSE, WHEEL_ZERO_CURRENT,
    WHEEL_HIGH_DEMAND
} WheelSegmentKind;

typedef struct
{
    unsigned duration_ms;
    WheelSegmentKind kind;
    float value; // rad/s for speed, A/s for breakaway, A for pulse
} WheelSegment;

// Segment IDs are local to one direction. Each coast immediately follows a
// speed plateau or a known current pulse, with no intervening speed-loop tick.
static const WheelSegment kWheelIdentSegments[] = {
    {1000, WHEEL_SPEED_HOLD, 0},     {4000, WHEEL_BREAKAWAY, 0.75f},
    {1000, WHEEL_SPEED_HOLD, 0},     {3000, WHEEL_SPEED_HOLD, 3},
    {3000, WHEEL_SPEED_HOLD, 6},     {3000, WHEEL_SPEED_HOLD, 10},
    {2000, WHEEL_SPEED_HOLD, 6},     {12000, WHEEL_SPEED_CHIRP, 6},
    {2000, WHEEL_SPEED_HOLD, 10},    {5000, WHEEL_ZERO_CURRENT, 0},
    {2000, WHEEL_SPEED_HOLD, 0},     {80, WHEEL_CURRENT_PULSE, 2.5f},
    {4000, WHEEL_ZERO_CURRENT, 0},   {2000, WHEEL_SPEED_HOLD, 0},
    {3000, WHEEL_SPEED_HOLD, 20},    {3000, WHEEL_SPEED_HOLD, 32},
    {3000, WHEEL_SPEED_HOLD, 42},    {3000, WHEEL_SPEED_HOLD, 52},
    {2000, WHEEL_SPEED_HOLD, 32},    {20000, WHEEL_FAST_CHIRP, 32},
    {6500, WHEEL_HIGH_DEMAND, 83},   {8000, WHEEL_ZERO_CURRENT, 0},
    {2000, WHEEL_SPEED_HOLD, 0},     {100, WHEEL_CURRENT_PULSE, 4.0f},
    {5000, WHEEL_ZERO_CURRENT, 0},   {2000, WHEEL_SPEED_HOLD, 0},
    {3000, WHEEL_SPEED_HOLD, 1.5f},  {1000, WHEEL_SPEED_HOLD, 0},
};
enum { kWheelIdentStages = sizeof(kWheelIdentSegments) / sizeof(kWheelIdentSegments[0]) };

// Return zero at completion. All boundaries use the board clock, including the 80 ms pulse.
static inline unsigned WheelIdentStage(uint64_t elapsed_us, float *local_s)
{
    // Pair directions within each experiment to reduce temperature drift. Each
    // group ends at rest. Reverse which direction goes first in successive groups.
    static const unsigned ends[] = {3, 11, 14, 23, kWheelIdentStages};
    unsigned first = 0u;
    for (unsigned group = 0; group < sizeof(ends) / sizeof(ends[0]); ++group)
    {
        for (unsigned pass = 0; pass < 2u; ++pass)
        {
            const unsigned offset = ((group + pass) & 1u) * kWheelIdentStages;
            for (unsigned i = first; i < ends[group]; ++i)
            {
                const unsigned duration_us = 1000u * kWheelIdentSegments[i].duration_ms;
                if (elapsed_us < duration_us)
                {
                    *local_s = (float)elapsed_us * 1.0e-6f;
                    return offset + i + 1u;
                }
                elapsed_us -= duration_us;
            }
        }
        first = ends[group];
    }
    return 0u;
}

static inline float WheelIdentReference(const WheelSegment *stage, float t)
{
    if (stage->kind == WHEEL_BREAKAWAY)
        return stage->value * t;
    // Separate requested speed from achieved speed near the no-load limit.
    if (stage->kind == WHEEL_HIGH_DEMAND)
    {
        if (t < 2.0f)
            return 50.0f;
        if (t < 5.0f)
            return 60.0f;
        return stage->value;
    }
    if (stage->kind != WHEEL_SPEED_CHIRP && stage->kind != WHEEL_FAST_CHIRP)
        return stage->value;
    const float duration = 0.001f * stage->duration_ms;
    const float envelope = fminf(1.0f, fminf(t, duration - t));
    if (stage->kind == WHEEL_FAST_CHIRP)
    {
        // Equal time per octave from 0.5 to 12 Hz. expm1 keeps the initial phase accurate.
        const float rate = 3.17805383f / duration; // ln(12 / 0.5)
        const float phase = 6.28318530718f * 0.5f * expm1f(rate * t) / rate;
        return stage->value + 5.0f * envelope * sinf(phase);
    }
    const float phase = 6.28318530718f * t * (0.5f + 0.5f * (5.0f - 0.5f) * t / duration);
    return stage->value + 2.0f * envelope * sinf(phase);
}
