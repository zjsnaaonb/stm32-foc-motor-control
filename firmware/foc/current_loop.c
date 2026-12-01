/*
 * current_loop.c —— dq 轴电流环
 */
#include "current_loop.h"
#include "transforms.h"
#include <math.h>

void current_loop_init(CurrentLoop *cl, const MotorParams *mp, float vdc,
                       float kp, float ki)
{
    cl->mp   = *mp; /* 按值拷贝 */
    cl->vdc  = vdc;
    cl->vmax = svpwm_vmax(vdc);
    /* PI 输出本身也限幅到电压圆半径，抗饱和与圆限幅双保险 */
    pi_init(&cl->id_pi, kp, ki, -cl->vmax, cl->vmax);
    pi_init(&cl->iq_pi, kp, ki, -cl->vmax, cl->vmax);
}

void current_loop_step(CurrentLoop *cl, float id_ref, float iq_ref,
                       float id, float iq, float omega_e, float dt,
                       float *vd, float *vq)
{
    const MotorParams *mp = &cl->mp;

    /* PI + 前馈解耦：抵消 dq 交叉耦合与反电动势 */
    float vd_out = pi_update(&cl->id_pi, id_ref - id, dt)
                 - omega_e * mp->lq * iq;
    float vq_out = pi_update(&cl->iq_pi, iq_ref - iq, dt)
                 + omega_e * mp->ld * id
                 + omega_e * mp->psi_f;

    /* 电压圆限幅：|V| ≤ Vdc/√3，超限按比例缩放，保持电压矢量方向 */
    float vmag = sqrtf(vd_out * vd_out + vq_out * vq_out);
    if (vmag > cl->vmax) {
        float k = cl->vmax / vmag;
        vd_out *= k;
        vq_out *= k;
    }

    *vd = vd_out;
    *vq = vq_out;
}
