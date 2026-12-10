#ifndef __mcl_n6_H
#define __mcl_n6_H

#include "arm_math.h"
#include "main.h"

#define PARTICLE_NUM 150

typedef struct
{
    float32_t x;
    float32_t y;
    float32_t theta;
} Pose2D_t;

typedef struct
{
    float32_t x[1024];
    float32_t y[1024];
    float32_t theta[1024];
    float32_t weight[1024];
} particles_t;

typedef struct
{
    float32_t x[1024];
    float32_t y[1024];
} point_cloud_t;

typedef struct
{
    Pose2D_t initial_pose;
    uint16_t particle_num;

    float32_t odom_noise_tt;
    float32_t odom_noise_rt;
    float32_t odom_noise_tr;
    float32_t odom_noise_rr;

    float32_t distance_sigma;
    float32_t map_match;
    float32_t rand_match;

    float32_t odom_noise_initial_linear;
    float32_t odom_noise_initial_theta;

    uint32_t scan_skip;
} mcl_param_t;

HAL_StatusTypeDef mcl_init(particles_t *particles, Pose2D_t *initial_pose);
/* Ranges are in metres, scan angles are counterclockwise radians from forward.
 * The estimated position is the LiDAR origin. odom is its displacement
 * expressed in the robot axes at the start of the interval:
 * x forward (m), y left (m), theta counterclockwise (rad). */
Pose2D_t mcl_process(
    const float32_t *ranges, const float32_t *angles, const uint32_t scan_count,
    particles_t *particles,
    const Pose2D_t odom
);

#endif
