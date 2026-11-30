#pragma once

#include "radial_validation_path.h"

static const unsigned kRightPathBlockUs = 38000000u;
static const float kRightPathKp = 48.0f;
static const float kRightPathKd = 3.0f;

// The first 30 s match the left closed path. At fixed target length, sweep the
// swing angle with two constant-speed traversals in each direction.
static inline ValidationPose RightValidationPath(float t)
{
    if (t < 30.0f)
        return ValidationPath(t);

    static const struct { float start, duration, angle; } swing[] = {
        {30.5f, 0.8f, -0.16f}, {31.7f, 0.64f, 0.16f}, {32.7f, 0.64f, -0.16f},
        {33.8f, 0.40f, 0.16f}, {34.8f, 0.40f, -0.16f}, {36.0f, 0.8f, 0.0f},
    };
    float previous = 0.0f;
    for (unsigned i = 0; i < sizeof(swing) / sizeof(swing[0]); ++i)
    {
        const float u = (t - swing[i].start) / swing[i].duration;
        if (u < 0.0f)
            break;
        if (u < 1.0f)
            return (ValidationPose){0.0f, previous + (swing[i].angle - previous) * TravelFraction(u), true};
        previous = swing[i].angle;
    }
    return (ValidationPose){0.0f, previous, false};
}
