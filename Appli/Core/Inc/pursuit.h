#ifndef __PURE_PURSUIT_H
#define __PURE_PURSUIT_H

#include "arm_math.h"
#include "arm_math_types.h"

typedef struct
{
    
} pure_pursuit_t;

float32_t calc_omega(
    float32_t v_parallel,
    float32_t pose_x, float32_t pose_y, float32_t pose_theta,
    float32_t ref_x, float32_t ref_y
);

#endif
