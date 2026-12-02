#ifndef __mcl_n6_H
#define __mcl_n6_H

#include "arm_math.h"

#define PARTICLE_NUM 200

typedef struct
{
    float32_t x;
    float32_t y;
    float32_t theta;
} Pose2D;

typedef struct
{
    Pose2D pose;
    float32_t weight;
} particle;

typedef struct
{
    Pose2D initial_pose;
    uint16_t particle_num;

    float32_t odom_noise_tt;
    float32_t odom_noise_rt;
    float32_t odom_noise_tr;
    float32_t odom_noise_rr;

    float32_t distance_sigma;
    float32_t map_match;
    float32_t rand_match;

    float32_t odom_noise_initial_x;
    float32_t odom_noise_initial_y;
    float32_t odom_noise_initial_theta;
} mcl_param;

typedef struct
{
    Pose2D pose;
    particle particles[];
} mcl_return_value;

void mcl_init(particle *particles);
mcl_return_value mcl_process(
    const float32_t *ranges, const float32_t *angles,
    const particle *particles,
    const Pose2D odom
);

#endif