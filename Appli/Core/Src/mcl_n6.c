#include "mcl_n6.h"
#include "stm32n6xx_hal_def.h"
#include "mcl_map.h"

extern RNG_HandleTypeDef hrng;

static mcl_param_t parameters = {
    .initial_pose.x = 0.25,
    .initial_pose.y = 0.25,
    .initial_pose.theta = 0,
};

static void radom_normal(float32_t mean, float32_t sigma, uint32_t rng_value_u1, uint32_t rng_value_u2, float32_t *return_value)
{
    float32_t u1 = 0.5 - (float32_t)rng_value_u1 / UINT32_MAX;
    float32_t u2 = (float32_t)rng_value_u2 / UINT32_MAX;

    float32_t z1;
    arm_sqrt_f32(-2.0 * log(u1), &z1);
    float32_t z_cos = z1 * arm_cos_f32(2 * PI * u2);
    float32_t z_sin = z1 * arm_sin_f32(2 * PI * u2);

    return_value[0] = mean + sigma * z_cos;
    return_value[1] = mean + sigma * z_sin;
}

static point_cloud_t convert_range2point(const float32_t *ranges, const float32_t *angles, const uint32_t count)
{
    point_cloud_t pointCloud;
    for (int i = 0; i < count; ++i)
    {
        float32_t x = ranges[i] * arm_cos_f32(angles[i]);
        float32_t y = ranges[i] * arm_sin_f32(angles[i]);
        pointCloud.x[i] = x;
        pointCloud.y[i] = y;
    }

    return pointCloud;
}

static void update_particles(particles_t *particles, const Pose2D_t odom, const point_cloud_t point_cloud, const uint32_t scan_count)
{
    // update pose
    const float32_t d_trans2 = odom.x * odom.x + odom.y * odom.y;
    const float32_t d_theta2 = odom.theta * odom.theta;

    const float32_t odom_noise_tt = parameters.odom_noise_tt;
    const float32_t odom_noise_rt = parameters.odom_noise_rt;
    const float32_t odom_noise_tr = parameters.odom_noise_tr;
    const float32_t odom_noise_rr = parameters.odom_noise_rr;

    float32_t sigma_trans, sigma_theta;
    arm_sqrt_f32(odom_noise_tt * d_trans2 + odom_noise_rt * d_theta2, &sigma_trans);
    arm_sqrt_f32(odom_noise_tr * d_trans2 + odom_noise_rr * d_theta2, &sigma_theta);

    uint32_t rng_r1, rng_r2, rng_r3, rng_r4;

    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        const float32_t cos_t = arm_cos_f32(particles->theta[i]);
        const float32_t sin_t = arm_sin_f32(particles->theta[i]);


        if ((HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r1))
            && (HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r2))
            && (HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r3))
            && (HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r4))
        )
            Error_Handler();

        float32_t noise_trans[2];
        float32_t noise_theta[2];

        radom_normal(0.0, sigma_trans, rng_r1, rng_r2, noise_trans);
        radom_normal(0.0, sigma_theta, rng_r3, rng_r4, noise_theta);

        particles->x[i] = particles->x[i] + cos_t * noise_trans[0] - sin_t *noise_trans[1];
        particles->y[i] = particles->y[i] + sin_t * noise_trans[0] + cos_t *noise_trans[1];
        particles->theta[i] = particles->theta[i] + noise_theta[0];
    }

    // update weight

}

static void resample_particles(particles_t *particles)
{

}

static float32_t calc_distance(const Pose2D_t pose)
{

}

HAL_StatusTypeDef mcl_init(particles_t *particles)
{
    const float32_t w0 = 1.0 / PARTICLE_NUM;
    uint32_t rng_r1, rng_r2, rng_r3, rng_r4;
    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        if ((HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r1))
            && (HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r2))
            && (HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r3))
            && (HAL_OK != HAL_RNG_GenerateRandomNumber(&hrng, &rng_r4))
        )
            return HAL_ERROR;
        
        float32_t noise1[2];
        float32_t noise2[2];
        radom_normal(0, parameters.odom_noise_initial_linear, rng_r1, rng_r2, noise1);
        radom_normal(0, parameters.odom_noise_initial_theta, rng_r3, rng_r4, noise2);
        particles->x[i] += noise1[0];
        particles->y[i] += noise1[1];
        particles->theta[i] += noise2[0];
        particles->weight[i] = w0;
    }

    return HAL_OK;
}

Pose2D_t mcl_process(
    const float32_t *ranges, const float32_t *angles, const uint32_t scan_count,
    particles_t *particles,
    const Pose2D_t odom
)
{
    point_cloud_t point_cloud = convert_range2point(ranges, angles, scan_count);
    update_particles(particles, odom, point_cloud, scan_count);

    Pose2D_t new_pose;
    new_pose.x = 0.0;
    new_pose.y = 0.0;
    
    float32_t sin_sum = 0.0;
    float32_t cos_sum = 0.0;

    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        new_pose.x += particles->x[i] * particles->weight[i];
        new_pose.y += particles->y[i] * particles->weight[i];

        sin_sum += arm_sin_f32(particles->theta[i]) * particles->weight[i];
        cos_sum += arm_cos_f32(particles->theta[i]) * particles->weight[i];
    }

    arm_atan2_f32(sin_sum, cos_sum, &new_pose.theta);
    
    resample_particles(particles);

    return new_pose;
}
