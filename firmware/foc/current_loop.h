/*
 * current_loop.h —— dq 轴电流环
 *
 * 两个独立 PI（d 轴、q 轴），带：
 *   - 前馈解耦：vd_ff = -ωe·Lq·iq，vq_ff = ωe·Ld·id + ωe·ψf
 *     （抵消 dq 轴之间的交叉耦合和反电动势）
 *   - 电压圆限幅：|V| ≤ Vdc/√3，超限时按比例缩放 vd、vq
 *
 * 增益按极点对消整定：Kp = L·ωc，Ki = Rs·ωc，
 * ωc 为电流环带宽（单位 rad/s），由 foc.c 传入。
 */
#ifndef CURRENT_LOOP_H
#define CURRENT_LOOP_H

#include "motor_params.h"
#include "pi_controller.h"

typedef struct {
    PI_Controller id_pi;
    PI_Controller iq_pi;
    MotorParams mp; /* 电机参数按值拷贝：避免调用方临时变量释放后悬空 */
    float vdc;  /* 直流母线电压 */
    float vmax; /* 电压圆限幅 = Vdc / √3 */
} CurrentLoop;

void current_loop_init(CurrentLoop *cl, const MotorParams *mp, float vdc,
                       float kp, float ki);

/* 一步电流环：输入 dq 电流参考与实测、当前电角速度、控制周期，输出 dq 电压 */
void current_loop_step(CurrentLoop *cl, float id_ref, float iq_ref,
                       float id, float iq, float omega_e, float dt,
                       float *vd, float *vq);

#endif /* CURRENT_LOOP_H */
