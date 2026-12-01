/*
 * foc.c —— FOC 顶层控制器
 */
#include "foc.h"
#include "transforms.h"
#include <math.h>
#include <stdlib.h>

/* 默认带宽：电流环 800 Hz，速度环 80 Hz，观测器 600 Hz，PLL 150 Hz
 * 观测器与 PLL 带宽取较高值的原因：无传感器模式下速度环用的
 * 是观测器估计的转速与角度，估计滞后会直接吃掉速度环的相位裕度；
 * 观测器带宽越高，相位滞后 2·atan(ωe/ωo) 越小且对转速变化越不敏感，
 * PLL 带宽越高，转速估计对转速波动的跟踪越紧。代价是对测量噪声
 * 更敏感——实际硬件上需按电流采样噪声折中，本仿真无采样噪声。 */
#define CURRENT_LOOP_BW_HZ 800.0f
#define SPEED_LOOP_BW_HZ   80.0f
#define OBSERVER_BW_HZ     600.0f
#define PLL_BW_HZ          150.0f
#define SPEED_LOOP_DIV     10 /* 速度环分频：每 10 拍电流环执行一次 */

void foc_init(FOC_Controller *foc, const MotorParams *mp,
              float vdc, float i_max, int sensorless)
{
    foc->mp         = *mp;
    foc->vdc        = vdc;
    foc->i_max      = i_max;
    foc->theta      = 0.0f;
    foc->omega_e    = 0.0f;
    foc->speed_ref  = 0.0f;
    foc->id_ref     = 0.0f;
    foc->iq_ref     = 0.0f;
    foc->id         = 0.0f;
    foc->iq         = 0.0f;
    foc->vd         = 0.0f;
    foc->vq         = 0.0f;
    foc->valpha     = 0.0f;
    foc->vbeta      = 0.0f;
    foc->duty[0]    = 0.5f;
    foc->duty[1]    = 0.5f;
    foc->duty[2]    = 0.5f;
    foc->sensorless = sensorless;
    foc->tick       = 0;

    /* 电流环：极点对消整定 Kp = L·ωc，Ki = Rs·ωc */
    float wc = 2.0f * M_PI_F * CURRENT_LOOP_BW_HZ;
    float kp_i = mp->ld * wc;
    float ki_i = mp->rs * wc;
    current_loop_init(&foc->cl, mp, vdc, kp_i, ki_i);

    /* 速度环：Kp = J·ωs，Ki = Kp·ωs/5 */
    float ws = 2.0f * M_PI_F * SPEED_LOOP_BW_HZ;
    float kp_s = mp->inertia * ws;
    float ki_s = kp_s * ws / 5.0f;
    speed_loop_init(&foc->sl, kp_s, ki_s, i_max);

    /* 反电动势观测器：二阶极点配到 ωo（ζ = 1）
     * 误差特征方程 s² + (R/L + k1)·s + k2/L = 0
     *   k1 = 2·ωo - R/L，k2 = ωo²·L */
    float wo = 2.0f * M_PI_F * OBSERVER_BW_HZ;
    float k1 = 2.0f * wo - mp->rs / mp->ld;
    float k2 = wo * wo * mp->ld;
    /* PLL：二阶环，Kp = 2·ωn，Ki = ωn²（ζ = 1） */
    float wn = 2.0f * M_PI_F * PLL_BW_HZ;
    observer_init(&foc->ob, mp, k1, k2, 2.0f * wn, wn * wn);
}

FOC_Controller *foc_create(const MotorParams *mp, float vdc, float i_max, int sensorless)
{
    FOC_Controller *foc = (FOC_Controller *)malloc(sizeof(FOC_Controller));
    if (foc) {
        foc_init(foc, mp, vdc, i_max, sensorless);
    }
    return foc;
}

void foc_destroy(FOC_Controller *foc)
{
    free(foc);
}

void foc_set_speed_ref(FOC_Controller *foc, float omega_ref_mech)
{
    foc->speed_ref = omega_ref_mech;
}

void foc_set_sensorless(FOC_Controller *foc, int sensorless)
{
    foc->sensorless = sensorless;
}

void foc_step(FOC_Controller *foc, float ia, float ib,
              float theta_meas, float omega_meas,
              float dt, float duty_out[3])
{
    foc->tick++;

    /* 1. Clarke：三相电流 → αβ */
    float ialpha, ibeta;
    clarke(ia, ib, &ialpha, &ibeta);

    /* 2. 转子角度 / 角速度来源。
     * 观测器常驻运行（影子模式）：编码器模式下也在后台跟踪反电动势，
     * 切到无传感器时角度已锁定，可无缝接管，避免冷启动收敛过程。 */
    observer_step(&foc->ob, foc->valpha, foc->vbeta, ialpha, ibeta, dt);
    if (foc->sensorless) {
        foc->theta   = foc->ob.theta;
        foc->omega_e = foc->ob.omega_e;
    } else {
        foc->theta   = theta_meas;
        foc->omega_e = foc->mp.pole_pairs * omega_meas;
    }

    /* 3. Park：αβ → dq */
    park(ialpha, ibeta, foc->theta, &foc->id, &foc->iq);

    /* 4. 速度环（分频执行）：输出 iq_ref */
    if ((foc->tick % SPEED_LOOP_DIV) == 0) {
        float omega_e_ref = foc->speed_ref * foc->mp.pole_pairs;
        foc->iq_ref = speed_loop_step(&foc->sl, omega_e_ref, foc->omega_e,
                                      dt * (float)SPEED_LOOP_DIV);
    }
    foc->id_ref = 0.0f; /* id = 0 控制 */

    /* 5. 电流环：输出 dq 电压 */
    current_loop_step(&foc->cl, foc->id_ref, foc->iq_ref,
                      foc->id, foc->iq, foc->omega_e, dt,
                      &foc->vd, &foc->vq);

    /* 6. 逆 Park + SVPWM：输出三相占空比 */
    inv_park(foc->vd, foc->vq, foc->theta, &foc->valpha, &foc->vbeta);
    svpwm(foc->valpha, foc->vbeta, foc->vdc, dt, foc->duty);

    duty_out[0] = foc->duty[0];
    duty_out[1] = foc->duty[1];
    duty_out[2] = foc->duty[2];
}

float foc_get_id(const FOC_Controller *foc)      { return foc->id; }
float foc_get_iq(const FOC_Controller *foc)      { return foc->iq; }
float foc_get_theta(const FOC_Controller *foc)   { return foc->theta; }
float foc_get_omega_e(const FOC_Controller *foc) { return foc->omega_e; }
float foc_get_iq_ref(const FOC_Controller *foc)  { return foc->iq_ref; }
float foc_get_vd(const FOC_Controller *foc)      { return foc->vd; }
float foc_get_vq(const FOC_Controller *foc)      { return foc->vq; }
float foc_get_observer_theta(const FOC_Controller *foc)   { return foc->ob.theta; }
float foc_get_observer_omega(const FOC_Controller *foc)   { return foc->ob.omega_e; }
float foc_get_observer_e_alpha(const FOC_Controller *foc) { return foc->ob.e_alpha; }
float foc_get_observer_e_beta(const FOC_Controller *foc)  { return foc->ob.e_beta; }
