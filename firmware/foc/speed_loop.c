/*
 * speed_loop.c —— 速度环 PI
 */
#include "speed_loop.h"

void speed_loop_init(SpeedLoop *sl, float kp, float ki, float i_max)
{
    sl->i_max = i_max;
    pi_init(&sl->pi, kp, ki, -i_max, i_max);
}

float speed_loop_step(SpeedLoop *sl, float omega_ref, float omega_meas, float dt)
{
    return pi_update(&sl->pi, omega_ref - omega_meas, dt);
}
