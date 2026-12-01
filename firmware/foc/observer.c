/*
 * observer.c —— 无传感器反电动势观测器 + 锁相环（PLL）
 */
#include "observer.h"
#include "motor_params.h"
#include <math.h>

/* 把角度包络到 (-π, π] */
static float wrap_pi(float a)
{
    while (a >  M_PI_F) a -= 2.0f * M_PI_F;
    while (a <= -M_PI_F) a += 2.0f * M_PI_F;
    return a;
}

void observer_init(BemfObserver *ob, const MotorParams *mp,
                   float k1, float k2, float pll_kp, float pll_ki)
{
    ob->mp           = *mp; /* 按值拷贝 */
    ob->i_alpha_hat  = 0.0f;
    ob->i_beta_hat   = 0.0f;
    ob->e_alpha      = 0.0f;
    ob->e_beta       = 0.0f;
    ob->theta        = 0.0f;
    ob->pll_theta    = 0.0f;
    ob->omega_e      = 0.0f;
    ob->pll_int      = 0.0f;
    ob->k1           = k1;
    ob->k2           = k2;
    ob->pll_kp       = pll_kp;
    ob->pll_ki       = pll_ki;
    ob->e_min        = 2.0f; /* V：反电动势幅值低于 2 V 时不更新 PLL */
    /* 观测器带宽 ωo：由增益关系 k2 = ωo²·L 反推，供相位补偿使用 */
    ob->omega_o      = sqrtf(k2 / mp->ld);
}

void observer_step(BemfObserver *ob, float valpha, float vbeta,
                   float ialpha, float ibeta, float dt)
{
    const MotorParams *mp = &ob->mp;
    float ls = mp->ld; /* 表贴式：Ld = Lq = Ls */

    /* 电流估计误差 */
    float err_a = ialpha - ob->i_alpha_hat;
    float err_b = ibeta  - ob->i_beta_hat;

    /* Luenberger 观测器（前向欧拉离散化） */
    float di_a = (valpha - mp->rs * ob->i_alpha_hat - ob->e_alpha) / ls
               + ob->k1 * err_a;
    float di_b = (vbeta  - mp->rs * ob->i_beta_hat  - ob->e_beta)  / ls
               + ob->k1 * err_b;
    ob->i_alpha_hat += di_a * dt;
    ob->i_beta_hat  += di_b * dt;
    /* 注意负号：i > î 说明真实反电动势小于估计值，ê 应当减小。
     * 符号反了会使观测器误差方程出现正实部极点而发散。 */
    ob->e_alpha -= ob->k2 * err_a * dt;
    ob->e_beta  -= ob->k2 * err_b * dt;

    /* 反电动势幅值足够时才更新 PLL（低速下反电动势淹没在噪声里） */
    float e_mag = sqrtf(ob->e_alpha * ob->e_alpha + ob->e_beta * ob->e_beta);
    if (e_mag > ob->e_min) {
        /* 由反电动势矢量直接得到角度量测：θe = atan2(-êα, êβ) */
        float theta_meas = atan2f(-ob->e_alpha, ob->e_beta);
        float err = wrap_pi(theta_meas - ob->pll_theta);

        ob->pll_int += ob->pll_ki * err * dt;
        ob->omega_e  = ob->pll_kp * err + ob->pll_int;
        ob->pll_theta += ob->omega_e * dt;

        /* 电角度包络到 [0, 2π) */
        while (ob->pll_theta >= 2.0f * M_PI_F) ob->pll_theta -= 2.0f * M_PI_F;
        while (ob->pll_theta <  0.0f)          ob->pll_theta += 2.0f * M_PI_F;

        /* 输出角度：PLL 角度 + 观测器相位滞后补偿
         * 观测器传递函数 Ê/E = ωo²/(s+ωo)²，在 ωe 处的相位滞后
         * 恰为 2·atan(ωe/ωo)，按此精确补偿（符号跟随转向）。
         * 再减去两项离散化引入的单步超前（每项 ωe·dt，合计 2·ωe·dt）：
         *   - 前向欧拉离散化使观测器估计相位超前一拍；
         *   - PLL 本拍输出基于上一拍角度，同样差一拍。
         * 补偿后残差主要来自 atan 近似与数值舍入，量级 < 0.01 rad。 */
        float w = ob->omega_e;
        float comp = 2.0f * atanf(fabsf(w) / ob->omega_o)
                   - 2.0f * fabsf(w) * dt;
        if (w < 0.0f) {
            comp = -comp;
        }
        float theta_out = ob->pll_theta + comp;
        while (theta_out >= 2.0f * M_PI_F) theta_out -= 2.0f * M_PI_F;
        while (theta_out <  0.0f)          theta_out += 2.0f * M_PI_F;
        ob->theta = theta_out;
    }
}
