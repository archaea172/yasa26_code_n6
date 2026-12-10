#include "mcl_n6.h"
#include "dsp/fast_math_functions.h"
#include "main.h"
#include "stm32n6xx_hal_def.h"
#include "mcl_map.h"
#include "stm32n6xx_hal_rng.h"
#include "cmsis_os2.h"

#include <math.h>

extern RNG_HandleTypeDef hrng;

/* STM32CubeMonitor updates these RAM values through the debug probe. */
static volatile mcl_param_t parameters = {
    .initial_pose.x = 0.25,
    .initial_pose.y = 0.25,
    .initial_pose.theta = PI / 2,
    .odom_noise_tt = 0.2,
    .odom_noise_rt = 0.2,
    .odom_noise_tr = 0.4,
    .odom_noise_rr = 0.4,
    .distance_sigma = 0.03,
    .odom_noise_initial_linear = 0.1,
    .odom_noise_initial_theta = 0.3,
    .scan_skip = 5,
};

static HAL_StatusTypeDef mcl_read_random(uint32_t *value)
{
    for (;;)
    {
        HAL_StatusTypeDef status = HAL_RNG_GenerateRandomNumber(&hrng, value);
        if (status != HAL_ERROR ||
            (hrng.ErrorCode != HAL_RNG_ERROR_SEED && hrng.ErrorCode != HAL_RNG_ERROR_RECOVERSEED))
            return status;

        /* Only the MCL task uses the RNG. Reinitialize the HAL lock as well. */
        do
        {
            osDelay(1U);
            __HAL_RCC_RNG_FORCE_RESET();
            __HAL_RCC_RNG_RELEASE_RESET();
            __HAL_RNG_RESET_HANDLE_STATE(&hrng);
        } while (HAL_RNG_Init(&hrng) != HAL_OK);
    }
}

static void radom_normal(float32_t mean, float32_t sigma, uint32_t rng_value_u1, uint32_t rng_value_u2, float32_t *return_value)
{
    const float32_t scale = 1.0f / 16777216.0f;  // 1 / 2^24
    const float32_t u1 = ((rng_value_u1 >> 8) + 1U) * scale;
    const float32_t u2 =  (rng_value_u2 >> 8)        * scale;

    float32_t z1;
    arm_sqrt_f32(-2.0 * logf(u1), &z1);
    float32_t z_cos = z1 * arm_cos_f32(2 * PI * u2);
    float32_t z_sin = z1 * arm_sin_f32(2 * PI * u2);

    return_value[0] = mean + sigma * z_cos;
    return_value[1] = mean + sigma * z_sin;
}

static uint32_t convert_range2point(const float32_t *ranges, const float32_t *angles,
                                    uint32_t scan_count, point_cloud_t *point_cloud)
{
    const uint32_t scan_skip = parameters.scan_skip;
    const uint32_t stride = scan_skip > 0U ? scan_skip : 1U;
    const uint32_t point_capacity = sizeof(point_cloud->x) / sizeof(point_cloud->x[0]);
    const uint32_t sampled_count = scan_count > 0U ? 1U + (scan_count - 1U) / stride : 0U;
    uint32_t point_count = 0U;

    for (uint32_t i = 0; i < sampled_count && point_count < point_capacity; ++i)
    {
        const uint32_t scan_index = i * stride;
        const float32_t range = ranges[scan_index];
        if (!isfinite(range) || range <= 0.0f)
            continue;

        point_cloud->x[point_count] = range * arm_cos_f32(angles[scan_index]);
        point_cloud->y[point_count] = range * arm_sin_f32(angles[scan_index]);
        ++point_count;
    }

    return point_count;
}

static float32_t calc_log_likelihood(float32_t map_x, float32_t map_y)
{
    const float32_t grid_x = map_x * MCL_MAP_RESOLUTION;
    const float32_t grid_y = map_y * MCL_MAP_RESOLUTION;
    if (!(grid_x >= 0.0f && grid_x < MCL_MAP_COLS &&
          grid_y >= 0.0f && grid_y < MCL_MAP_ROWS))
    {
        return MCL_MAP_OUTSIDE_LOG_LIKELIHOOD;
    }

    // The map origin is at the bottom left and the array starts at the top.
    const int row = MCL_MAP_ROWS - 1 - (int)grid_y;
    const int col = (int)grid_x;
    return mcl_map_log_likelihood[row][col];
}

static void update_particles_weight(particles_t *particles, const point_cloud_t *point_cloud,
                                    uint32_t scan_count)
{
    const float32_t map_cos = arm_cos_f32(MCL_MAP_ORIGIN_YAW_RAD);
    const float32_t map_sin = arm_sin_f32(MCL_MAP_ORIGIN_YAW_RAD);
    float32_t max_log_weight = -INFINITY;

    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        const float32_t prior_weight = particles->weight[i];
        if (prior_weight == 0.0f)
        {
            particles->weight[i] = -INFINITY;
            continue;
        }

        const float32_t dx = particles->x[i] - MCL_MAP_ORIGIN_X_M;
        const float32_t dy = particles->y[i] - MCL_MAP_ORIGIN_Y_M;
        const float32_t map_x = map_cos * dx + map_sin * dy;
        const float32_t map_y = -map_sin * dx + map_cos * dy;
        const float32_t map_theta = particles->theta[i] - MCL_MAP_ORIGIN_YAW_RAD;
        const float32_t cos_t = arm_cos_f32(map_theta);
        const float32_t sin_t = arm_sin_f32(map_theta);
        float32_t log_likelihood = 0.0f;

        for (uint32_t j = 0; j < scan_count; ++j)
        {
            const float32_t px = point_cloud->x[j];
            const float32_t py = point_cloud->y[j];
            const float32_t x = map_x + cos_t * px - sin_t * py;
            const float32_t y = map_y + sin_t * px + cos_t * py;
            log_likelihood += calc_log_likelihood(x, y);
        }

        const float32_t log_weight = logf(prior_weight) + log_likelihood;
        particles->weight[i] = log_weight;
        if (log_weight > max_log_weight)
        {
            max_log_weight = log_weight;
        }
    }

    float32_t weight_sum = 0.0f;
    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        particles->weight[i] = expf(particles->weight[i] - max_log_weight);
        weight_sum += particles->weight[i];
    }
    const float32_t inv_weight_sum = 1.0f / weight_sum;
    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        particles->weight[i] *= inv_weight_sum;
    }
}

static void predict_particles(particles_t *particles, const Pose2D_t odom)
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


        if ((HAL_OK != mcl_read_random(&rng_r1))
            || (HAL_OK != mcl_read_random(&rng_r2))
            || (HAL_OK != mcl_read_random(&rng_r3))
            || (HAL_OK != mcl_read_random(&rng_r4))
        )
            Error_Handler();

        float32_t noise_trans[2];
        float32_t noise_theta[2];

        radom_normal(0.0, sigma_trans, rng_r1, rng_r2, noise_trans);
        radom_normal(0.0, sigma_theta, rng_r3, rng_r4, noise_theta);

        const float32_t body_dx = odom.x + noise_trans[0];
        const float32_t body_dy = odom.y + noise_trans[1];
        particles->x[i] += cos_t * body_dx - sin_t * body_dy;
        particles->y[i] += sin_t * body_dx + cos_t * body_dy;
        particles->theta[i] += odom.theta + noise_theta[0];
    }
}

static void resample_particles(particles_t *particles)
{
    static Pose2D_t next_pose[PARTICLE_NUM];
    uint32_t r_u32;
    if (HAL_OK != mcl_read_random(&r_u32))
        Error_Handler();

    const double offset = (r_u32 >> 8) / 16777216.0;
    double total_weight = 0.0;
    for (int i = 0; i < PARTICLE_NUM; ++i)
        total_weight += particles->weight[i];

    const double step = total_weight / PARTICLE_NUM;
    int source = 0;
    double cumulative = particles->weight[source];

    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        const double target = (i + offset) * step;
        while (target >= cumulative && source + 1 < PARTICLE_NUM)
        {
            ++source;
            cumulative += particles->weight[source];
        }
        next_pose[i].x = particles->x[source];
        next_pose[i].y = particles->y[source];
        next_pose[i].theta = particles->theta[source];
    }

    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        particles->x[i] = next_pose[i].x;
        particles->y[i] = next_pose[i].y;
        particles->theta[i] = next_pose[i].theta;
        particles->weight[i] = 1.0f / PARTICLE_NUM;
    }
}

HAL_StatusTypeDef mcl_init(particles_t *particles, Pose2D_t *initial_pose)
{
    const Pose2D_t center = parameters.initial_pose;
    const float32_t linear_sigma = parameters.odom_noise_initial_linear;
    const float32_t theta_sigma = parameters.odom_noise_initial_theta;
    const float32_t w0 = 1.0 / PARTICLE_NUM;
    uint32_t rng_r1, rng_r2, rng_r3, rng_r4;
    for (int i = 0; i < PARTICLE_NUM; ++i)
    {
        if ((HAL_OK != mcl_read_random(&rng_r1))
            || (HAL_OK != mcl_read_random(&rng_r2))
            || (HAL_OK != mcl_read_random(&rng_r3))
            || (HAL_OK != mcl_read_random(&rng_r4))
        )
            return HAL_ERROR;
        
        float32_t noise1[2];
        float32_t noise2[2];
        radom_normal(0, linear_sigma, rng_r1, rng_r2, noise1);
        radom_normal(0, theta_sigma, rng_r3, rng_r4, noise2);
        particles->x[i]     = center.x     + noise1[0];
        particles->y[i]     = center.y     + noise1[1];
        particles->theta[i] = center.theta + noise2[0];
        particles->weight[i] = w0;
    }

    *initial_pose = center;
    return HAL_OK;
}

Pose2D_t mcl_process(
    const float32_t *ranges, const float32_t *angles, const uint32_t scan_count,
    particles_t *particles,
    const Pose2D_t odom
)
{
    static point_cloud_t point_cloud;
    const uint32_t point_count = convert_range2point(ranges, angles, scan_count, &point_cloud);
    predict_particles(particles, odom);
    if (point_count > 0U)
        update_particles_weight(particles, &point_cloud, point_count);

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
    if (point_count == 0U)
        return new_pose;
    
    float32_t sum_w2 = 0.0;
    for (int i = 0; i < PARTICLE_NUM; ++i)
        sum_w2 += particles->weight[i] * particles->weight[i];
    float n_eff = 1.0 / sum_w2;
    if (n_eff < 0.5 * PARTICLE_NUM)
        resample_particles(particles);

    return new_pose;
}
