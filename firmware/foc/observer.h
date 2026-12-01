/*
 * observer.h —— 无传感器反电动势观测器 + 锁相环（PLL）
 *
 * 原理（αβ 静止坐标系，假设表贴式 PMSM，Ld = Lq = Ls）：
 *   电机模型：L·di/dt = v - R·i - e，其中 e 为反电动势
 *             eα = -ψf·ωe·sinθ，eβ = ψf·ωe·cosθ
 *   Luenberger 观测器：以电流估计误差驱动电流估计与反电动势估计
 *             dî/dt = (v - R·î - ê)/L + k1·(i - î)
 *             dê/dt = -k2·(i - î)
 *   注意反电动势估计的符号：实测电流大于估计值（i > î）时，
 *   说明真实反电动势小于估计值（反电动势越大电流增长越慢），
 *   所以 ê 应当减小，即 dê/dt = -k2·(i - î)；符号反了观测器
 *   误差方程会出现正实部极点而发散。
 *   角度由估计反电动势直接得到 θe = atan2(-êα, êβ)，
 *   再经二阶 PLL 平滑，输出转子电角度与电角速度。
 *   观测器对旋转的反电动势矢量存在相位滞后：由观测器传递函数
 *   Ê/E = ωo²/(s + ωo)²，相位滞后恰为 2·atan(ωe/ωo)，
 *   输出角度按此精确补偿（ωo 为观测器带宽）。
 *
 * 适用范围与局限（诚实说明）：
 *   - 反电动势幅值正比于转速，零速 / 极低速下信噪比不足，无法估计角度；
 *     实际系统需用 I-f 开环拖动或高频注入起动到一定转速后再切入本观测器。
 *   - 本实现默认电机参数准确；Rs、Ls 偏差会直接进入角度估计误差。
 */
#ifndef OBSERVER_H
#define OBSERVER_H

#include "motor_params.h"

typedef struct {
    MotorParams mp;  /* 电机参数按值拷贝：避免调用方临时变量释放后悬空 */
    float i_alpha_hat; /* 估计电流 α */
    float i_beta_hat;  /* 估计电流 β */
    float e_alpha;     /* 估计反电动势 α */
    float e_beta;      /* 估计反电动势 β */
    float theta;       /* 输出转子电角度 [0, 2π)，已做观测器延迟补偿 */
    float pll_theta;   /* PLL 内部角度状态（未补偿） */
    float omega_e;     /* 估计电角速度，单位 rad/s */
    float pll_int;     /* PLL 积分器状态 */
    float omega_o;     /* 观测器带宽（单位 rad/s），由 k2 = ωo²·L 反推 */
    float k1;          /* 观测器增益：电流误差 → 电流估计 */
    float k2;          /* 观测器增益：电流误差 → 反电动势估计 */
    float pll_kp;      /* PLL 比例增益 */
    float pll_ki;      /* PLL 积分增益 */
    float e_min;       /* 反电动势幅值门限，低于它时保持上一拍估计 */
} BemfObserver;

void observer_init(BemfObserver *ob, const MotorParams *mp,
                   float k1, float k2, float pll_kp, float pll_ki);

/* 一步观测：输入上一拍施加的 αβ 电压与本拍实测 αβ 电流 */
void observer_step(BemfObserver *ob, float valpha, float vbeta,
                   float ialpha, float ibeta, float dt);

#endif /* OBSERVER_H */
