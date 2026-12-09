#include "pursuit.h"
#include "arm_math_types.h"
#include "dsp/fast_math_functions.h"
#include "dsp/statistics_functions.h"
#include "dsp/utils.h"
#include <math.h>

static go_to_goal_parameters_t pursuit_parameters = {
    .distance_gain = 1.0,
    .angle_gain = 0.1,
    .vel_parallel_max = 0.2,
    .vel_angle_max = 3.0,
    .goal_tolerance = 0.05
};


void calc_pose_to_goal(
    float32_t pose_x, float32_t pose_y, float32_t pose_theta,
    float32_t ref_x, float32_t ref_y,
    float32_t * vel_parallel, float32_t * omega
)
{
    float32_t dx = ref_x - pose_x;
    float32_t dy = ref_y - pose_y;

    float32_t L2 = dx*dx + dy*dy;
    if (L2 <= pursuit_parameters.goal_tolerance * pursuit_parameters.goal_tolerance_m)
    {
        *vel_parallel = 0.0f;
        *omega = 0.0f;
        return;
    }

    float32_t distance_diff;
    arm_sqrt_f32(L2, &distance_diff);

    float32_t alpha;
    arm_atan2_f32(dy, dx, &alpha);
    float32_t angle_diff = remainderf(alpha - pose_theta, 2.0f * PI);

    const float32_t requested_speed = distance_diff * pursuit_parameters.distance_gain * arm_cos_f32(angle_diff);
    *vel_parallel = MIN(MAX(requested_speed, 0.0f), pursuit_parameters.vel_parallel_max);
    *omega = MAX(MIN(pursuit_parameters.angle_gain * angle_diff, pursuit_parameters.vel_angle_max), -pursuit_parameters.vel_angle_max);
}
