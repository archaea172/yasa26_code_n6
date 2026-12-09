#ifndef __PURE_PURSUIT_H
#define __PURE_PURSUIT_H

#include "arm_math.h"
#include "arm_math_types.h"

typedef struct
{
    float32_t distance_gain;
    float32_t angle_gain;
    float32_t vel_parallel_max;
    float32_t vel_angle_max;
    float32_t goal_tolerance;
} go_to_goal_parameters_t;

void calc_pose_to_goal(
    float32_t pose_x, float32_t pose_y, float32_t pose_theta,
    float32_t ref_x, float32_t ref_y,
    float32_t * vel_parallel, float32_t * omega
);

#endif
