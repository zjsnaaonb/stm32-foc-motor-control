/*
 * test_foc.c —— FOC 核心算法单元测试（主机编译运行，不需要 pytest）
 *
 *   gcc -O2 -I../firmware/foc -I../firmware/drivers -o test_foc test_foc.c
 *       ../firmware/foc/transforms.c ../firmware/foc/pi_controller.c
 *       ../firmware/foc/current_loop.c ../firmware/foc/speed_loop.c
 *       ../firmware/foc/observer.c ../firmware/foc/foc.c
 *       ../firmware/drivers/pwm.c ../firmware/drivers/adc.c
 *       ../firmware/drivers/encoder.c -lm && ./test_foc
 *
 * 覆盖：
 *   1. Clarke / Park 正反变换往返一致性
 *   2. SVPWM 扇区判定与平均电压重建
 *   3. SVPWM 过调制钳制
 *   4. PI 积分抗饱和
 *   5. PI 闭环收敛
 *   6. 反电动势观测器在合成 αβ 模型下的角度收敛
 *   7. FOC 单步冒烟（占空比有界、无 NaN）
 *   8. ADC / 编码器换算往返
 *   9. 回归：控制器由函数内临时 MotorParams 初始化，返回后仍可用
 *      （曾因电流环/观测器存了指向调用方参数的指针，临时变量释放后
 *      读到垃圾导致观测器发散到 NaN）
 */
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include "motor_params.h"
#include "transforms.h"
#include "pi_controller.h"
#include "current_loop.h"
#include "speed_loop.h"
#include "observer.h"
#include "foc.h"
#include "adc.h"
#include "encoder.h"
#include "pwm.h"

static int failures = 0;
static int checks   = 0;

#define CHECK(cond) do { \
    checks++; \
    if (!(cond)) { \
        printf("  FAIL line %d: %s\n", __LINE__, #cond); \
        failures++; \
    } \
} while (0)

#define CHECK_NEAR(a, b, tol) do { \
    checks++; \
    float _a = (a), _b = (b); \
    if (fabsf(_a - _b) > (tol)) { \
        printf("  FAIL line %d: |%f - %f| > %f\n", __LINE__, _a, _b, (double)(tol)); \
        failures++; \
    } \
} while (0)

/* 确定性伪随机数（LCG），保证测试可复现 */
static uint32_t rng_state = 12345u;
static float randf(float lo, float hi)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    float u = (float)(rng_state >> 8) * (1.0f / 16777216.0f);
    return lo + (hi - lo) * u;
}

static float wrap_pi(float a)
{
    while (a >  M_PI_F) a -= 2.0f * M_PI_F;
    while (a <= -M_PI_F) a += 2.0f * M_PI_F;
    return a;
}

/* 1. Clarke / Park 往返 */
static void test_clarke_park_roundtrip(void)
{
    printf("test_clarke_park_roundtrip\n");
    for (int i = 0; i < 200; i++) {
        float ia = randf(-8.0f, 8.0f);
        float ib = randf(-8.0f, 8.0f);
        float ic = -ia - ib;
        float theta = randf(-6.0f, 6.0f);
        float al, be, id, iq, al2, be2, ia2, ib2, ic2;
        clarke(ia, ib, &al, &be);
        park(al, be, theta, &id, &iq);
        inv_park(id, iq, theta, &al2, &be2);
        inv_clarke(al2, be2, &ia2, &ib2, &ic2);
        CHECK_NEAR(ia2, ia, 1e-4f);
        CHECK_NEAR(ib2, ib, 1e-4f);
        CHECK_NEAR(ic2, ic, 1e-4f);
    }
}

/* 2. SVPWM 扇区与平均电压重建 */
static void test_svpwm_reconstruction(void)
{
    printf("test_svpwm_reconstruction\n");
    float vdc = 48.0f;
    float ts  = 1e-4f;
    float vmax = svpwm_vmax(vdc);
    float mags[3] = { 0.2f, 0.5f, 0.9f };
    for (int m = 0; m < 3; m++) {
        for (int deg = 0; deg < 360; deg += 15) {
            float ang = (float)deg * M_PI_F / 180.0f;
            float va_ref = mags[m] * vmax * cosf(ang);
            float vb_ref = mags[m] * vmax * sinf(ang);
            float duty[3];
            int sector = svpwm(va_ref, vb_ref, vdc, ts, duty);
            int expect = deg / 60 + 1;
            CHECK(sector == expect);
            for (int k = 0; k < 3; k++) {
                CHECK(duty[k] >= 0.0f && duty[k] <= 1.0f);
            }
            /* 平均相电压重建：极电压 pa = Vdc·(da - 0.5)，三线制电机
             * 无中线，相电压 = 极电压 - 中性点电压 vn = (pa+pb+pc)/3，
             * 再 Clarke 回 αβ 与参考矢量比较 */
            float pa = vdc * (duty[0] - 0.5f);
            float pb = vdc * (duty[1] - 0.5f);
            float pc = vdc * (duty[2] - 0.5f);
            float vn = (pa + pb + pc) / 3.0f;
            float va = pa - vn;
            float vb = pb - vn;
            float al, be;
            clarke(va, vb, &al, &be);
            CHECK_NEAR(al, va_ref, vmax * 1e-3f);
            CHECK_NEAR(be, vb_ref, vmax * 1e-3f);
        }
    }
}

/* 3. SVPWM 过调制钳制 */
static void test_svpwm_overmodulation(void)
{
    printf("test_svpwm_overmodulation\n");
    float vdc = 48.0f;
    float duty[3];
    int r = svpwm(1.5f * svpwm_vmax(vdc), 0.0f, vdc, 1e-4f, duty);
    CHECK(r == -1);
    for (int k = 0; k < 3; k++) {
        CHECK(duty[k] >= 0.0f && duty[k] <= 1.0f);
    }
    /* 钳制后参考矢量幅值应为 vmax，角度 0° → 扇区 1 的占空比形态 */
    float pa = vdc * (duty[0] - 0.5f);
    float pb = vdc * (duty[1] - 0.5f);
    float pc = vdc * (duty[2] - 0.5f);
    float vn = (pa + pb + pc) / 3.0f;
    float va = pa - vn;
    float vb = pb - vn;
    float al, be;
    clarke(va, vb, &al, &be);
    CHECK_NEAR(sqrtf(al * al + be * be), svpwm_vmax(vdc), 1e-2f);
}

/* 4. PI 积分抗饱和：持续大误差下积分项不发散，输出钳制在限幅 */
static void test_pi_antiwindup(void)
{
    printf("test_pi_antiwindup\n");
    PI_Controller pi;
    pi_init(&pi, 1.0f, 100.0f, -10.0f, 10.0f);
    for (int i = 0; i < 2000; i++) {
        float u = pi_update(&pi, 100.0f, 1e-3f);
        CHECK(u == 10.0f);
    }
    CHECK(fabsf(pi.i_term) < 50.0f); /* 无抗饱和时积分项会冲到 20000 */
    /* 误差反向后应能立即脱离饱和 */
    float u = pi_update(&pi, -100.0f, 1e-3f);
    CHECK(u < 10.0f);
}

/* 5. PI 闭环收敛（一阶假对象） */
static void test_pi_convergence(void)
{
    printf("test_pi_convergence\n");
    PI_Controller pi;
    pi_init(&pi, 2.0f, 5.0f, -100.0f, 100.0f);
    float y = 0.0f;
    for (int i = 0; i < 500; i++) {
        float u = pi_update(&pi, 1.0f - y, 1e-3f);
        y += 0.1f * u * 1e-3f * 100.0f; /* 假对象：y 每步向 u 靠拢 */
    }
    CHECK_NEAR(y, 1.0f, 0.05f);
}

/* 6. 反电动势观测器：合成 αβ 电机模型，角度收敛 */
static void test_observer_convergence(void)
{
    printf("test_observer_convergence\n");
    MotorParams mp = motor_params_default();
    BemfObserver ob;
    float wo = 2.0f * M_PI_F * 600.0f;
    float wn = 2.0f * M_PI_F * 150.0f;
    observer_init(&ob, &mp, 2.0f * wo - mp.rs / mp.ld, wo * wo * mp.ld,
                  2.0f * wn, wn * wn);

    float dt = 1e-4f;
    float omega_e = 2.0f * M_PI_F * 50.0f; /* 电角速度 314 rad/s */
    float ia = 0.0f, ib = 0.0f;            /* αβ 电流（用 ia/ib 变量名存 αβ） */
    float vm = 10.0f;                      /* 旋转电压矢量幅值 */
    float err_sum = 0.0f;
    float werr_sum = 0.0f;
    int n = 0;
    for (int i = 0; i < 5000; i++) {
        float t = (float)i * dt;
        float theta = omega_e * t;
        /* 真实反电动势 */
        float ea = -mp.psi_f * omega_e * sinf(theta);
        float eb =  mp.psi_f * omega_e * cosf(theta);
        /* 施加旋转电压 */
        float va = vm * cosf(theta);
        float vb = vm * sinf(theta);
        /* αβ 电机模型（前向欧拉） */
        ia += (va - mp.rs * ia - ea) / mp.ld * dt;
        ib += (vb - mp.rs * ib - eb) / mp.ld * dt;
        observer_step(&ob, va, vb, ia, ib, dt);
        /* 后 0.1 s 统计。注意：本拍观测器处理的是欧拉步进后的
         * 植物状态（对应 t+dt 时刻），故与 θ((i+1)·dt) 比较 */
        if (i >= 4000) {
            float theta_next = omega_e * (float)(i + 1) * dt;
            err_sum  += fabsf(wrap_pi(ob.theta - theta_next));
            werr_sum += fabsf(ob.omega_e - omega_e) / omega_e;
            n++;
        }
    }
    float err_mean  = err_sum / (float)n;
    float werr_mean = werr_sum / (float)n;
    printf("  observer: mean |angle err| = %.4f rad, mean |speed err| = %.2f%%\n",
           (double)err_mean, (double)(werr_mean * 100.0f));
    CHECK(err_mean < 0.05f);
    CHECK(werr_mean < 0.05f);
}

/* 7. FOC 单步冒烟 */
static void test_foc_smoke(void)
{
    printf("test_foc_smoke\n");
    MotorParams mp = motor_params_default();
    FOC_Controller foc;
    foc_init(&foc, &mp, 48.0f, 8.0f, 0);
    foc_set_speed_ref(&foc, 100.0f);
    float dt = 1e-4f;
    for (int i = 0; i < 2000; i++) {
        float theta = 0.01f * (float)i;
        float ia = 1.0f * sinf(theta);
        float ib = 1.0f * sinf(theta - 2.0f * M_PI_F / 3.0f);
        float duty[3];
        foc_step(&foc, ia, ib, theta, 25.0f, dt, duty);
        for (int k = 0; k < 3; k++) {
            CHECK(duty[k] >= 0.0f && duty[k] <= 1.0f);
        }
        CHECK(isfinite(foc.id) && isfinite(foc.iq));
        CHECK(isfinite(foc.vd) && isfinite(foc.vq));
        CHECK(fabsf(foc.iq_ref) <= 8.0f + 1e-6f);
    }
}

/* 8. ADC / 编码器换算往返 */
static void test_adc_encoder(void)
{
    printf("test_adc_encoder\n");
    /* 电流 2.5 A → 码值 → 电流 */
    uint16_t c = current_to_adc_counts(2.5f, 3.3f, 1.65f, 0.005f, 20.0f);
    float i = adc_counts_to_current(c, 3.3f, 1.65f, 0.005f, 20.0f);
    CHECK_NEAR(i, 2.5f, 0.01f);
    /* 母线电压换算：分压 47k/1k，60 V 应落在量程内 */
    float v = adc_counts_to_vdc(4095, 3.3f, 47000.0f, 1000.0f);
    CHECK(v > 150.0f); /* 满量程约 158 V，合理 */
    /* 编码器：1000 线，4 倍频，每转 4000 计数 */
    float ang = encoder_counts_to_angle(1000, 1000);
    CHECK_NEAR(ang, M_PI_F / 2.0f, 1e-4f);
    float elec = encoder_mech_to_elec(M_PI_F, 4.0f);
    CHECK_NEAR(elec, 0.0f, 1e-4f); /* 4·π mod 2π = 0 */
    float spd = encoder_counts_to_speed(4000, 1000, 1.0f);
    CHECK_NEAR(spd, 2.0f * M_PI_F, 1e-3f);
    /* PWM 占空比 → CCR */
    CHECK(pwm_duty_to_ccr(0.5f, 8399) == 4200u);
    CHECK(pwm_duty_to_ccr(1.5f, 8399) == 8400u);
    /* 死区：100 ns @ 168 MHz ≈ 17 个时钟 */
    uint32_t dtg = pwm_deadtime_to_dtg(100.0f, 168e6f);
    CHECK(dtg >= 15 && dtg <= 19);
}

/* 9. 回归：控制器由函数内临时 MotorParams 初始化，返回后仍可用 */
static FOC_Controller make_foc_from_temporary(void)
{
    MotorParams mp = motor_params_default();
    FOC_Controller foc;
    foc_init(&foc, &mp, 48.0f, 8.0f, 1); /* 无传感器模式，逼观测器工作 */
    return foc;
}

static void test_no_dangling_params(void)
{
    printf("test_no_dangling_params\n");
    FOC_Controller foc = make_foc_from_temporary();
    foc_set_speed_ref(&foc, 100.0f);
    float dt = 1e-4f;
    for (int i = 0; i < 2000; i++) {
        float theta = 0.05f * (float)i;
        float ia = 1.0f * sinf(theta);
        float ib = 1.0f * sinf(theta - 2.0f * M_PI_F / 3.0f);
        float duty[3];
        foc_step(&foc, ia, ib, theta, 25.0f, dt, duty);
        CHECK(isfinite(foc.ob.e_alpha) && isfinite(foc.ob.e_beta));
        CHECK(isfinite(foc.ob.i_alpha_hat) && isfinite(foc.ob.i_beta_hat));
        CHECK(isfinite(foc.vd) && isfinite(foc.vq));
    }
}

int main(void)
{
    test_clarke_park_roundtrip();
    test_svpwm_reconstruction();
    test_svpwm_overmodulation();
    test_pi_antiwindup();
    test_pi_convergence();
    test_observer_convergence();
    test_foc_smoke();
    test_adc_encoder();
    test_no_dangling_params();

    printf("\n%d checks, %d failures\n", checks, failures);
    if (failures == 0) {
        printf("ALL TESTS PASSED\n");
    }
    return failures == 0 ? 0 : 1;
}
