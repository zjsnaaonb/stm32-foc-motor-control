/*
 * transforms.c —— Clarke / Park 变换与 SVPWM 七段式调制
 */
#include "transforms.h"
#include "motor_params.h"
#include <math.h>

#define SQRT3_F 1.73205080756887729352781f

void clarke(float ia, float ib, float *ialpha, float *ibeta)
{
    *ialpha = ia;
    *ibeta  = (ia + 2.0f * ib) / SQRT3_F;
}

void inv_clarke(float ialpha, float ibeta, float *ia, float *ib, float *ic)
{
    *ia = ialpha;
    *ib = -0.5f * ialpha + (SQRT3_F / 2.0f) * ibeta;
    *ic = -0.5f * ialpha - (SQRT3_F / 2.0f) * ibeta;
}

void park(float ialpha, float ibeta, float theta, float *id, float *iq)
{
    float c = cosf(theta);
    float s = sinf(theta);
    *id =  ialpha * c + ibeta * s;
    *iq = -ialpha * s + ibeta * c;
}

void inv_park(float vd, float vq, float theta, float *valpha, float *vbeta)
{
    float c = cosf(theta);
    float s = sinf(theta);
    *valpha = vd * c - vq * s;
    *vbeta  = vd * s + vq * c;
}

float svpwm_vmax(float vdc)
{
    return vdc / SQRT3_F;
}

int svpwm(float valpha, float vbeta, float vdc, float ts, float duty[3])
{
    float vref = sqrtf(valpha * valpha + vbeta * vbeta);
    float vmax = svpwm_vmax(vdc);
    int overmod = 0;

    /* 超出线性区：按比例钳制到圆形边界，不做过调制 */
    if (vref > vmax) {
        float k = vmax / vref;
        valpha *= k;
        vbeta  *= k;
        vref    = vmax;
        overmod = 1;
    }

    /* 参考矢量角度 [0, 2π)，扇区 1~6，每扇区 60° */
    float angle = atan2f(vbeta, valpha);
    if (angle < 0.0f) {
        angle += 2.0f * M_PI_F;
    }
    int sector = (int)(angle / (M_PI_F / 3.0f)) + 1;
    if (sector > 6) {
        sector = 6;
    }
    /* 扇区内角 γ ∈ [0, 60°) */
    float gamma = angle - (float)(sector - 1) * (M_PI_F / 3.0f);

    /* 相邻基本矢量作用时间（标幺到 ts） */
    float t1 = SQRT3_F * ts * vref / vdc * sinf(M_PI_F / 3.0f - gamma);
    float t2 = SQRT3_F * ts * vref / vdc * sinf(gamma);
    float t0 = ts - t1 - t2;
    if (t0 < 0.0f) {
        t0 = 0.0f; /* 数值保护，正常钳制后不会触发 */
    }

    /* 七段式：每相占空比 = 该相高电平时间 / ts */
    float ta, tb, tc;
    switch (sector) {
    case 1:
        ta = (t1 + t2 + t0 * 0.5f) / ts;
        tb = (t2 + t0 * 0.5f) / ts;
        tc = (t0 * 0.5f) / ts;
        break;
    case 2:
        ta = (t1 + t0 * 0.5f) / ts;
        tb = (t1 + t2 + t0 * 0.5f) / ts;
        tc = (t0 * 0.5f) / ts;
        break;
    case 3:
        ta = (t0 * 0.5f) / ts;
        tb = (t1 + t2 + t0 * 0.5f) / ts;
        tc = (t2 + t0 * 0.5f) / ts;
        break;
    case 4:
        ta = (t0 * 0.5f) / ts;
        tb = (t1 + t0 * 0.5f) / ts;
        tc = (t1 + t2 + t0 * 0.5f) / ts;
        break;
    default: /* 5 */
        ta = (t2 + t0 * 0.5f) / ts;
        tb = (t0 * 0.5f) / ts;
        tc = (t1 + t2 + t0 * 0.5f) / ts;
        break;
    case 6:
        ta = (t1 + t2 + t0 * 0.5f) / ts;
        tb = (t0 * 0.5f) / ts;
        tc = (t1 + t0 * 0.5f) / ts;
        break;
    }

    duty[0] = ta;
    duty[1] = tb;
    duty[2] = tc;

    /* 钳制到 [0, 1]：理论上占空比天然有界，钳制只防浮点舍入越界 */
    for (int k = 0; k < 3; k++) {
        if (duty[k] < 0.0f) duty[k] = 0.0f;
        if (duty[k] > 1.0f) duty[k] = 1.0f;
    }
    return overmod ? -1 : sector;
}
