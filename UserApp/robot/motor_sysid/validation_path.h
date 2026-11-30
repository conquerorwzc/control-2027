#pragma once

#include <stdbool.h>

// The four identical passes use 40/2, 52/2.5, 52/2.5, 40/2 (front and rear).
static const unsigned kPathBlockUs = 30000000u;
static const float kPathCenterM = 0.268f;
static const float kPathSwingRad = 0.104719755f; // 6 degrees
// Joint position reference for the wheel-on, zero-feedforward validation.
static const float kWheelOnCenterM = 0.200f;
static const unsigned kWheelOnApproachUs = 4000000u, kWheelOnSettleUs = 2000000u;

typedef struct
{
    float length_offset_m, swing_offset_rad;
    bool moving;
} ValidationPose;

static inline float PathBlend(float u)
{
    return u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
}

static inline ValidationPose ValidationPath(float t)
{
    // Two settled excursions in opposite directions. The common center is visited
    // from both sides, at different approach speeds.
    float a = 0.0f;
    bool moving = false;
    if (t >= 2.0f && t < 7.5f)
    {
        moving = t < 4.0f || t >= 5.5f;
        a = t < 4.0f ? PathBlend((t - 2.0f) / 2.0f) :
            t < 5.5f ? 1.0f : 1.0f - PathBlend((t - 5.5f) / 2.0f);
    }
    else if (t >= 9.0f && t < 14.5f)
    {
        moving = t < 10.5f || t >= 13.0f;
        a = t < 10.5f ? -PathBlend((t - 9.0f) / 1.5f) :
            t < 13.0f ? -1.0f : PathBlend((t - 13.0f) / 1.5f) - 1.0f;
    }
    else if ((t >= 16.0f && t < 23.0f) || (t >= 24.0f && t < 28.0f))
    {
        // Two cubic Bezier arcs in (length, swing), sharing position and
        // tangent at the far end. Reverse the same path at a higher speed.
        const float phase = t < 23.0f ? PathBlend((t - 16.0f) / 7.0f) :
                                        1.0f - PathBlend((t - 24.0f) / 4.0f);
        const float u = phase < 0.5f ? 2.0f * phase : 2.0f * phase - 1.0f;
        const float v = 1.0f - u;
        const float b1 = 3.0f * v * v * u, b2 = 3.0f * v * u * u;
        const float length = 0.040f * (b1 + b2) * (phase < 0.5f ? 1.0f : -1.0f);
        const float swing = phase < 0.5f ? -0.24f * b1 + 0.20f * (b2 + u*u*u) :
                                            0.20f * (v*v*v + b1) - 0.24f * b2;
        return (ValidationPose){length, swing, true};
    }
    return (ValidationPose){0.024f * a, 0.174532925f * a, moving};
}
