#ifndef __PURE_PURSUIT_H
#define __PURE_PURSUIT_H

#include "arm_math.h"
#include "arm_math_types.h"
#include <stdbool.h>

/* LiDAR relative to the wheel midpoint, +X forward and +Y left. */
#define LIDAR_X_M (-0.071503f)
#define LIDAR_Y_M (0.02800f)

void lidar_to_robot_center(
    float32_t lidar_x, float32_t lidar_y, float32_t theta,
    float32_t *robot_x, float32_t *robot_y
);

typedef struct
{
    float32_t distance_gain;
    float32_t angle_gain;
    float32_t vel_parallel_max;
    float32_t vel_angle_max;
    float32_t goal_tolerance;
} go_to_goal_parameters_t;

/* Return true only when the target is within tolerance. */
bool calc_pose_to_goal(
    float32_t pose_x, float32_t pose_y, float32_t pose_theta,
    float32_t ref_x, float32_t ref_y,
    float32_t * vel_parallel, float32_t * omega
);

bool calc_rotate(
    float32_t pose_theta,
    float32_t ref_theta,
    float32_t * omega
);

#endif
