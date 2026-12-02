//
// Created by September on 2026/12/1.
//

#include "kinematics.h"

#include <math.h>

void UpdateLegKinematic(LegInstance *leg)
{
    static const float two_pi = 6.28318530718f;

    const Leg_Param_s *param = leg->leg_param;
    // 策略 q=0 时的真实前、后杆几何相位；杆角与 q 的正向相反。
    const float front_rad = 0.12268558214f + (leg->joint_motor[FRONT]->measure.total_angle - leg->offset_rad[FRONT]);
    const float rear_rad = 3.018907071f + (leg->joint_motor[REAR]->measure.total_angle - leg->offset_rad[REAR]);

    const float scale = param->virtual_second_m / param->second_m;
    const float active_m = scale * param->first_m;
    // Align the hip angle difference to the calibrated assembly branch.
    const float delta_rad = param->center_delta_rad +
        remainderf(front_rad - rear_rad - param->center_delta_rad, two_pi);
    const float half_delta_rad = 0.5f * delta_rad;
    const float normal_m = active_m * sinf(half_delta_rad);
    const float discriminant = param->virtual_second_m * param->virtual_second_m - normal_m * normal_m;
    const float radius_m = active_m * cosf(half_delta_rad) + sqrtf(discriminant);
    const float length_m = radius_m / scale;
    const float mean_rad = remainderf(rear_rad, two_pi) + half_delta_rad;

    leg->leg_length_m = length_m;
    leg->leg_angle_rad = atan2f(-cosf(mean_rad), sinf(mean_rad));
    leg->geometry_valid = length_m >= param->min_leg_length_m &&
                          length_m <= param->max_leg_length_m;
}
