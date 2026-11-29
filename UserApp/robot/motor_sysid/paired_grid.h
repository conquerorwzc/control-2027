#ifndef SYSID_PAIRED_GRID_H
#define SYSID_PAIRED_GRID_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "robot_config.h"

enum
{
    PAIRED_GRID_BATCHES = 3u,
    PAIRED_GRID_VISITS = 20u,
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

// Left leg firmware angles from the accepted, settled 1739 no-spring visits.
// Local visit 2k approaches in the negative front-minus-rear direction, 2k+1 positive.
static const float kPairedGridTarget[PAIRED_GRID_BATCHES][PAIRED_GRID_VISITS][2] =
{
    {
        {0.38580f, 3.02560f}, // 1739 visit 5, grid 1, 3, approach -1
        {0.38540f, 3.04170f}, // 1739 visit 6, grid 1, 3, approach +1
        {0.99690f, 2.64490f}, // 1739 visit 195, grid 10, 3, approach -1
        {0.98090f, 2.64530f}, // 1739 visit 196, grid 10, 3, approach +1
        {0.56240f, 3.09090f}, // 1739 visit 31, grid 2, 5, approach -1
        {0.55210f, 3.10540f}, // 1739 visit 32, grid 2, 5, approach +1
        {0.93130f, 2.70940f}, // 1739 visit 175, grid 9, 8, approach -1
        {0.93090f, 2.71470f}, // 1739 visit 176, grid 9, 8, approach +1
        {0.63800f, 3.06380f}, // 1739 visit 55, grid 3, 8, approach -1
        {0.63760f, 3.08020f}, // 1739 visit 56, grid 3, 8, approach +1
        {0.96370f, 2.84180f}, // 1739 visit 151, grid 8, 5, approach -1
        {0.94540f, 2.84220f}, // 1739 visit 152, grid 8, 5, approach +1
        {0.66770f, 2.97530f}, // 1739 visit 75, grid 4, 3, approach -1
        {0.66240f, 2.97720f}, // 1739 visit 76, grid 4, 3, approach +1
        {0.63260f, 2.65940f}, // 1739 visit 125, grid 7, 3, approach -1
        {0.63220f, 2.66170f}, // 1739 visit 126, grid 7, 3, approach +1
        {0.58840f, 2.81200f}, // 1739 visit 89, grid 5, 5, approach -1
        {0.58800f, 2.82840f}, // 1739 visit 90, grid 5, 5, approach +1
        {0.91760f, 3.07180f}, // 1739 visit 105, grid 6, 8, approach -1
        {0.91720f, 3.07220f}, // 1739 visit 106, grid 6, 8, approach +1
    },
    {
        {1.06140f, 2.72500f}, // 1739 visit 191, grid 10, 5, approach -1
        {1.04690f, 2.72540f}, // 1739 visit 192, grid 10, 5, approach +1
        {0.45260f, 3.09470f}, // 1739 visit 9, grid 1, 5, approach -1
        {0.45220f, 3.11110f}, // 1739 visit 10, grid 1, 5, approach +1
        {0.73450f, 2.55950f}, // 1739 visit 165, grid 9, 3, approach -1
        {0.73410f, 2.55990f}, // 1739 visit 166, grid 9, 3, approach +1
        {0.67840f, 3.22400f}, // 1739 visit 25, grid 2, 8, approach -1
        {0.66240f, 3.22440f}, // 1739 visit 26, grid 2, 8, approach +1
        {1.02020f, 2.95620f}, // 1739 visit 145, grid 8, 8, approach -1
        {1.01980f, 2.95850f}, // 1739 visit 146, grid 8, 8, approach +1
        {0.44990f, 2.89520f}, // 1739 visit 45, grid 3, 3, approach -1
        {0.44950f, 2.90850f}, // 1739 visit 46, grid 3, 3, approach +1
        {0.70390f, 2.70750f}, // 1739 visit 129, grid 7, 5, approach -1
        {0.70360f, 2.71210f}, // 1739 visit 130, grid 7, 5, approach +1
        {0.74480f, 3.05540f}, // 1739 visit 71, grid 4, 5, approach -1
        {0.72870f, 3.05540f}, // 1739 visit 72, grid 4, 5, approach +1
        {0.76380f, 2.87530f}, // 1739 visit 115, grid 6, 3, approach -1
        {0.75050f, 2.87570f}, // 1739 visit 116, grid 6, 3, approach +1
        {0.71580f, 2.92840f}, // 1739 visit 95, grid 5, 8, approach -1
        {0.71500f, 2.94480f}, // 1739 visit 96, grid 5, 8, approach +1
    },
    {
        {0.51860f, 2.77500f}, // 1739 visit 85, grid 5, 3, approach -1
        {0.51820f, 2.77580f}, // 1739 visit 86, grid 5, 3, approach +1
        {0.84740f, 2.95557f}, // 1739 visit 111, grid 6, 5, approach -1
        {0.82870f, 2.95580f}, // 1739 visit 112, grid 6, 5, approach +1
        {0.80080f, 3.18850f}, // 1739 visit 65, grid 4, 8, approach -1
        {0.80050f, 3.19040f}, // 1739 visit 66, grid 4, 8, approach +1
        {0.81500f, 2.82570f}, // 1739 visit 135, grid 7, 8, approach -1
        {0.81460f, 2.83110f}, // 1739 visit 136, grid 7, 8, approach +1
        {0.52120f, 2.96190f}, // 1739 visit 49, grid 3, 5, approach -1
        {0.52120f, 2.97800f}, // 1739 visit 50, grid 3, 5, approach +1
        {0.88100f, 2.76130f}, // 1739 visit 155, grid 8, 3, approach -1
        {0.86427f, 2.76170f}, // 1739 visit 156, grid 8, 3, approach +1
        {0.51550f, 3.05460f}, // 1739 visit 35, grid 2, 3, approach -1
        {0.49640f, 3.05500f}, // 1739 visit 36, grid 2, 3, approach +1
        {0.80160f, 2.59610f}, // 1739 visit 169, grid 9, 5, approach -1
        {0.80120f, 2.61250f}, // 1739 visit 170, grid 9, 5, approach +1
        {0.56660f, 3.22780f}, // 1739 visit 15, grid 1, 8, approach -1
        {0.56590f, 3.24460f}, // 1739 visit 16, grid 1, 8, approach +1
        {1.11980f, 2.85590f}, // 1739 visit 185, grid 10, 8, approach -1
        {1.11940f, 2.85630f}, // 1739 visit 186, grid 10, 8, approach +1
    },
};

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
    if (batch >= PAIRED_GRID_BATCHES || grid->visit >= PAIRED_GRID_VISITS)
        return true;

    const float *target = kPairedGridTarget[batch][grid->visit];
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
    const bool matched = still && fabsf(front->q_rad - target[0]) <= 0.01f &&
                                  fabsf(rear->q_rad - target[1]) <= 0.01f;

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
            direction * ((front->q_rad - rear->q_rad) - (target[0] - target[1])) <= -0.02f)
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
                const float error = grid->reference[j] - fb->q_rad;
                const float pd = chassis_init_config.hip[j].kp_nm_per_rad * error -
                                 chassis_init_config.hip[j].kd_nm_per_rad_s * fb->qd_rad_s;
                const float limit = fminf(chassis_init_config.hip[j].max_torque_nm, DM_T_MAX_J8009P);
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
    return grid->visit == PAIRED_GRID_VISITS;
}

#endif
