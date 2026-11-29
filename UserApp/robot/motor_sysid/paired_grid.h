#ifndef SYSID_PAIRED_GRID_H
#define SYSID_PAIRED_GRID_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "robot_config.h"

enum
{
    PAIRED_GRID_BATCHES = 3u,
    PAIRED_GRID_TOTAL_VISITS = 200u,
};

typedef enum
{
    PAIRED_GRID_APPROACH,
    PAIRED_GRID_SETTLE,
    PAIRED_GRID_ACCEPTED,
    PAIRED_GRID_REJECTED,
} PairedGridPhase;

typedef struct
{
    PairedGridPhase phase;
    unsigned visit;
    uint64_t visit_us, last_us, quality_us, marker_us;
    float start[2], reference[2], bias[2];
    bool approached;
} PairedGrid;

// Grid coordinates are zero-based, with columns in increasing swing order.
// Tests 1–3 use batch indices 0–2. Each visit ID encodes (row, column,
// direction) in both legs as 7 + 2*(10*row + column) + (direction > 0).
#include "paired_grid_targets.h"

static inline unsigned PairedGridVisits(unsigned batch)
{
    return batch < PAIRED_GRID_BATCHES ? (batch == 0u ? 68u : 66u) : 0u;
}

static inline unsigned PairedGridVisitId(unsigned batch, unsigned visit)
{
    if (visit >= PairedGridVisits(batch))
        return 0u;

    unsigned pair = visit / 2u;
    for (unsigned row = 0u; row < 10u; ++row)
    {
        // The first column satisfying (row + column) % 3 == batch.
        const unsigned first = (batch + 3u - row % 3u) % 3u;
        const unsigned count = (12u - first) / 3u;
        if (pair < count)
            return 7u + 2u * (10u * row + first + 3u * pair) + visit % 2u;
        pair -= count;
    }
    return 0u;
}

static inline unsigned PairedGridRow(unsigned batch, unsigned visit)
{
    const unsigned id = PairedGridVisitId(batch, visit);
    return id ? (id - 7u) / 20u : 10u;
}


static inline void PairedGridReset(PairedGrid *grid, uint64_t now_us, const ChassisLeg *leg)
{
    *grid = (PairedGrid){.phase = PAIRED_GRID_APPROACH, .visit_us = now_us, .last_us = now_us};
    for (unsigned j = 0; j < 2u; ++j)
    {
        grid->start[j] = grid->reference[j] = leg->joint[j].q_rad;
        grid->bias[j] = leg->joint[j].command_torque_nm;
    }
}

static inline float PairedGridSmooth(float u)
{
    u = fminf(fmaxf(u, 0.0f), 1.0f);
    return u * u * (3.0f - 2.0f * u);
}

static inline bool PairedGridRun(PairedGrid *grid, unsigned batch, uint64_t now_us,
                                 const ChassisLeg *leg, bool clipped, float refs[2], float bias[2])
{
    const unsigned id = PairedGridVisitId(batch, grid->visit);
    if (!id)
        return true;

    const unsigned side = SYSID_TEST_SIDES == (1u << CHASSIS_RIGHT) ? CHASSIS_RIGHT : CHASSIS_LEFT;
    const float *raw_target = kPairedGridTarget[side][id - 7u];
    // Interpolate along the nearest motor-angle branch independently for each axis.
    const float target[2] = {
        grid->start[0] + remainderf(raw_target[0] - grid->start[0], 2.0f * PI),
        grid->start[1] + remainderf(raw_target[1] - grid->start[1], 2.0f * PI),
    };

    const float direction = grid->visit % 2u ? 1.0f : -1.0f;
    const uint64_t elapsed = now_us - grid->visit_us;
    const float dt = fminf((float)(now_us - grid->last_us) * 1e-6f, 0.004f);
    grid->last_us = now_us;
    const ChassisJointFeedback *front = &leg->joint[0], *rear = &leg->joint[1];
    const bool usable = leg->geometry_valid && front->valid && rear->valid && !clipped &&
                        isfinite(front->q_rad) && isfinite(rear->q_rad) &&
                        isfinite(front->qd_rad_s) && isfinite(rear->qd_rad_s);
    const bool fresh = usable && front->updated && rear->updated;
    const bool still = fresh && fabsf(front->qd_rad_s) < HIP_MOTION_RAD_S &&
                               fabsf(rear->qd_rad_s) < HIP_MOTION_RAD_S;
    const float front_error = remainderf(front->q_rad - target[0], 2.0f * PI);
    const float rear_error = remainderf(rear->q_rad - target[1], 2.0f * PI);
    const bool matched = still && fabsf(front_error) <= 0.01f && fabsf(rear_error) <= 0.01f;

    if (grid->phase == PAIRED_GRID_APPROACH || grid->phase == PAIRED_GRID_SETTLE)
    {
        for (unsigned j = 0; j < 2u; ++j)
        {
            const float preload = target[j] + (j ? direction : -direction) * 0.04f;
            if (elapsed < 1700000u)
                grid->reference[j] = grid->start[j] + PairedGridSmooth((float)elapsed / 1700000.0f) *
                                                      (preload - grid->start[j]);
            else
                grid->reference[j] = preload + PairedGridSmooth(((float)elapsed - 2700000.0f) / 900000.0f) *
                                              (target[j] - preload);
        }
        // Confirm that measured differential angle was on the commanded side before approaching.
        if (fresh && elapsed >= 1700000u && elapsed < 2700000u &&
            direction * (front_error - rear_error) <= -0.02f)
            grid->approached = true;
        if (elapsed >= 3600000u)
            grid->phase = PAIRED_GRID_SETTLE;

        if (grid->phase == PAIRED_GRID_SETTLE && matched && grid->approached)
        {
            if (!grid->quality_us)
                grid->quality_us = now_us;
            if (now_us - grid->quality_us >= 160000u)
            {
                grid->phase = PAIRED_GRID_ACCEPTED;
                grid->marker_us = now_us;
            }
        }
        else
            grid->quality_us = 0u;

        if (grid->phase != PAIRED_GRID_ACCEPTED && elapsed >= 5800000u)
        {
            grid->phase = PAIRED_GRID_REJECTED;
            grid->marker_us = now_us;
        }
        // The integrated feedforward shifts the equilibrium toward the measured target.
        // Freeze it when in tolerance or during a marker. Bound it against the current PD term.
        if (fresh && grid->phase <= PAIRED_GRID_SETTLE &&
            (elapsed < 2700000u || elapsed >= 3600000u) && !matched)
        {
            for (unsigned j = 0; j < 2u; ++j)
            {
                const ChassisJointFeedback *fb = &leg->joint[j];
                const float error = remainderf(grid->reference[j] - fb->q_rad, 2.0f * PI);
                const float pd = chassis_init_config.hip[2u * side + j].kp_nm_per_rad * error -
                                 chassis_init_config.hip[2u * side + j].kd_nm_per_rad_s * fb->qd_rad_s;
                const float limit = fminf(chassis_init_config.hip[2u * side + j].max_torque_nm, DM_T_MAX_J8009P);
                const float step = 70.0f * dt * error;
                const float change = fminf(fmaxf(step, fminf(0.0f, -limit - pd - grid->bias[j])),
                                          fmaxf(0.0f, limit - pd - grid->bias[j]));
                grid->bias[j] = fminf(fmaxf(grid->bias[j] + change, -limit), limit);
            }
        }
    }
    else if (grid->phase == PAIRED_GRID_ACCEPTED && !matched)
    {
        // The whole recorded window must qualify. Retry if time remains, otherwise publish failure.
        grid->phase = elapsed < 5800000u ? PAIRED_GRID_SETTLE : PAIRED_GRID_REJECTED;
        grid->quality_us = 0u;
        grid->marker_us = now_us;
    }

    for (unsigned j = 0; j < 2u; ++j)
    {
        refs[j] = grid->reference[j];
        bias[j] = grid->bias[j];
    }

    if (grid->phase >= PAIRED_GRID_ACCEPTED && now_us - grid->marker_us >= 500000u)
    {
        grid->visit++;
        grid->phase = PAIRED_GRID_APPROACH;
        grid->approached = false;
        grid->quality_us = 0u;
        grid->visit_us = now_us;
        for (unsigned j = 0; j < 2u; ++j)
            grid->start[j] = grid->reference[j];
    }
    return grid->visit == PairedGridVisits(batch);
}

#endif
