#include "pursuit.h"
#include "arm_math_types.h"
#include "dsp/fast_math_functions.h"
#include "dsp/statistics_functions.h"
#include "dsp/utils.h"
#include <math.h>

static go_to_goal_parameters_t pursuit_parameters = {
    .distance_gain = 1.0,
    .angle_gain = 2.0,
    .vel_parallel_max = 0.2,
    .vel_angle_max = 3.0,
    .goal_tolerance = 0.05
};


void lidar_to_robot_center(
    float32_t lidar_x, float32_t lidar_y, float32_t theta,
    float32_t *robot_x, float32_t *robot_y
)
{
    const float32_t c = arm_cos_f32(theta);
    const float32_t s = arm_sin_f32(theta);
    *robot_x = lidar_x - (c * LIDAR_X_M - s * LIDAR_Y_M);
    *robot_y = lidar_y - (s * LIDAR_X_M + c * LIDAR_Y_M);
}

static float32_t angular_velocity(float32_t angle_diff)
{
    const float32_t limit = pursuit_parameters.vel_angle_max;
    return MAX(MIN(pursuit_parameters.angle_gain * angle_diff, limit), -limit);
}

bool calc_pose_to_goal(
    float32_t pose_x, float32_t pose_y, float32_t pose_theta,
    float32_t ref_x, float32_t ref_y,
    float32_t * vel_parallel, float32_t * omega
)
{
    float32_t dx = ref_x - pose_x;
    float32_t dy = ref_y - pose_y;

    float32_t L2 = dx*dx + dy*dy;
    if (L2 <= pursuit_parameters.goal_tolerance * pursuit_parameters.goal_tolerance)
    {
        *vel_parallel = 0.0f;
        *omega = 0.0f;
        return true;
    }

    float32_t distance_diff;
    arm_sqrt_f32(L2, &distance_diff);

    float32_t alpha;
    arm_atan2_f32(dy, dx, &alpha);
    float32_t angle_diff = remainderf(alpha - pose_theta, 2.0f * PI);

    const float32_t requested_speed = distance_diff * pursuit_parameters.distance_gain * arm_cos_f32(angle_diff);
    *vel_parallel = MIN(MAX(requested_speed, 0.0f), pursuit_parameters.vel_parallel_max);
    *omega = angular_velocity(angle_diff);
    return false;
}

bool calc_rotate(
    float32_t pose_theta,
    float32_t ref_theta,
    float32_t * omega
)
{
    const float32_t tolerance = 5.0f * PI / 180.0f;
    const float32_t angle_diff = remainderf(ref_theta - pose_theta, 2.0f * PI);
    *omega = isfinite(angle_diff) && fabsf(angle_diff) > tolerance
        ? angular_velocity(angle_diff) : 0.0f;
    return isfinite(angle_diff) && fabsf(angle_diff) <= tolerance;
}
