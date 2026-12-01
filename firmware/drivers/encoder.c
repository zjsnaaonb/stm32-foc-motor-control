/*
 * encoder.c —— 正交编码器（QEI）角度 / 转速换算
 */
#include "encoder.h"
#include "motor_params.h"

float encoder_counts_to_angle(uint32_t counts, uint32_t lines_per_rev)
{
    uint32_t total = 4u * lines_per_rev; /* 4 倍频 */
    uint32_t c = counts % total;
    return (float)c / (float)total * 2.0f * M_PI_F;
}

float encoder_mech_to_elec(float theta_mech, float pole_pairs)
{
    float theta_e = theta_mech * pole_pairs;
    while (theta_e >= 2.0f * M_PI_F) {
        theta_e -= 2.0f * M_PI_F;
    }
    return theta_e;
}

float encoder_counts_to_speed(int32_t delta_counts, uint32_t lines_per_rev, float dt)
{
    uint32_t total = 4u * lines_per_rev;
    float dtheta = (float)delta_counts / (float)total * 2.0f * M_PI_F;
    return dtheta / dt;
}
