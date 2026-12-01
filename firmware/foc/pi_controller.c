/*
 * pi_controller.c —— 带积分抗饱和的离散 PI 控制器
 */
#include "pi_controller.h"

void pi_init(PI_Controller *pi, float kp, float ki, float out_min, float out_max)
{
    pi->kp      = kp;
    pi->ki      = ki;
    pi->i_term  = 0.0f;
    pi->out_min = out_min;
    pi->out_max = out_max;
    pi->out     = 0.0f;
}

void pi_reset(PI_Controller *pi)
{
    pi->i_term = 0.0f;
    pi->out    = 0.0f;
}

float pi_update(PI_Controller *pi, float err, float dt)
{
    /* 试探积分：先算出假设积分后的输出 */
    float i_new = pi->i_term + pi->ki * err * dt;
    float u     = pi->kp * err + i_new;

    if (u > pi->out_max) {
        u = pi->out_max;
        /* 只有误差在把输出往回拉时才接受积分 */
        if (err < 0.0f) {
            pi->i_term = i_new;
        }
    } else if (u < pi->out_min) {
        u = pi->out_min;
        if (err > 0.0f) {
            pi->i_term = i_new;
        }
    } else {
        pi->i_term = i_new;
    }

    pi->out = u;
    return u;
}
