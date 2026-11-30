#pragma once

#include "validation_path.h"

// Integrate a smooth velocity ramp over the first and last fifths of each move.
// The central 60 percent has constant reference speed in length or swing.
static inline float TravelFraction(float u)
{
    const float edge = 0.2f;
    if (u >= edge && u <= 1.0f - edge)
        return (u - 0.5f * edge) / (1.0f - edge);
    const float p = (u < edge ? u : 1.0f - u) / edge;
    const float d = edge * p * p * p * (1.0f - 0.5f * p) / (1.0f - edge);
    return u < edge ? d : 1.0f - d;
}

static inline ValidationPose RadialValidationPath(float seconds, unsigned pass)
{
    // Move one coordinate at a time. The gaps deliberately hold the last target.
    static const struct { float start, end, length_m, swing_rad; } moves[] = {
        {1.0f, 3.0f, 0.032f, 0.0f}, {3.5f, 7.5f, -0.032f, 0.0f},
        {8.0f, 12.0f, 0.032f, 0.0f}, {12.5f, 14.5f, 0.0f, 0.0f},
        {15.5f, 17.5f, -0.032f, 0.0f}, {18.0f, 20.0f, 0.0f, 0.0f},
        {21.5f, 23.5f, 0.0f, 0.13962634f}, {24.0f, 27.0f, 0.0f, -0.13962634f},
        {27.5f, 29.0f, 0.0f, 0.0f}
    };
    ValidationPose pose = {0};
    for (unsigned i = 0; i < sizeof(moves) / sizeof(moves[0]); ++i)
    {
        const float span = moves[i].end - moves[i].start;
        // Keep the swing control identical across all four passes.
        const bool fast_radial = (pass == 2u || pass == 3u) && i < 6u;
        const float start = moves[i].start + (fast_radial ? 0.25f * span : 0.0f);
        const float duration = fast_radial ? span * 0.5f : span;
        if (seconds < start)
            break;
        if (seconds < start + duration)
        {
            const float u = TravelFraction((seconds - start) / duration);
            pose.length_offset_m += u * (moves[i].length_m - pose.length_offset_m);
            pose.swing_offset_rad += u * (moves[i].swing_rad - pose.swing_offset_rad);
            pose.moving = true;
            break;
        }
        pose.length_offset_m = moves[i].length_m;
        pose.swing_offset_rad = moves[i].swing_rad;
    }
    return pose;
}
