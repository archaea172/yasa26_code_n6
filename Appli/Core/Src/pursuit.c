#include "pursuit.h"
#include "arm_math_types.h"
#include "dsp/fast_math_functions.h"

float32_t calc_omega(
    float32_t v_parallel,
    float32_t pose_x, float32_t pose_y, float32_t pose_theta,
    float32_t ref_x, float32_t ref_y
)
{
    float32_t dx = ref_x - pose_x;
    float32_t dy = ref_y - pose_y;

    float32_t L2 = dx * dx + dy * dy;
    if (L2 < 1e-8)
        return 0.0;

    float32_t sint = arm_sin_f32(pose_theta);
    float32_t cost = arm_cos_f32(pose_theta);

    float32_t lateral = dy * cost - dx * sint;

    float32_t omega = 2.0 * lateral / L2;

    return omega;
}
