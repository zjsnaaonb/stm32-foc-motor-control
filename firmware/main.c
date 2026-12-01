/*
 * main.c —— STM32 FOC 主程序（固件入口）
 *
 * 控制节拍（TIM1 中心对称 PWM，中断触发）：
 *   - 电流环：每 PWM 周期执行一次 foc_step，10 kHz（dt = 100 µs）；
 *   - 速度环：foc 内部按每 10 拍分频，1 kHz；
 *   - ADC 与 PWM 同步采样：ADC 在 PWM 周期中点触发，采样值经 DMA
 *     送入缓冲区，中断里读出并换算成 ia、ib。
 *
 * 本文件按 STM32 HAL 工程组织。主机编译时（#ifndef STM32_BUILD）
 * 只保留空的 main 入口，控制逻辑本身在 foc.c，主机仿真直接调用它。
 */
#include "foc/foc.h"
#include "foc/motor_params.h"
#include "drivers/pwm.h"
#include "drivers/adc.h"
#include "drivers/encoder.h"

#ifdef STM32_BUILD

/* 由 CubeMX 生成的外设句柄（此处声明，定义在 CubeMX 生成文件里） */
extern TIM_HandleTypeDef htim1; /* 高级定时器：三相 PWM + 中断 */
extern TIM_HandleTypeDef htim2; /* 编码器模式定时器 */
extern ADC_HandleTypeDef hadc1; /* ADC1：电流 + 母线电压，DMA 模式 */

#define PWM_PERIOD_S  0.0001f /* 10 kHz */
#define ADC_VREF      3.3f
#define ADC_VOFFSET   1.65f   /* 电流采样运放偏置 */
#define ADC_R_SENSE   0.005f  /* 采样电阻 5 mΩ */
#define ADC_OP_GAIN   20.0f   /* 运放增益 */
#define ENC_LINES     1000u   /* 编码器线数 */

static FOC_Controller foc;
static uint16_t adc_buf[4]; /* DMA 缓冲：ia、ib、ic、vdc */
static uint32_t enc_last;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != htim1.Instance) {
        return;
    }

    /* 1. 读 ADC 换算电流（DMA 已搬运完毕） */
    float ia = adc_counts_to_current(adc_buf[0], ADC_VREF, ADC_VOFFSET,
                                     ADC_R_SENSE, ADC_OP_GAIN);
    float ib = adc_counts_to_current(adc_buf[1], ADC_VREF, ADC_VOFFSET,
                                     ADC_R_SENSE, ADC_OP_GAIN);

    /* 2. 读编码器换算角度 / 转速 */
    uint32_t enc_now = __HAL_TIM_GET_COUNTER(&htim2);
    float theta_mech = encoder_counts_to_angle(enc_now, ENC_LINES);
    float theta_e    = encoder_mech_to_elec(theta_mech, foc.mp.pole_pairs);
    float omega_mech = encoder_counts_to_speed((int32_t)(enc_now - enc_last),
                                               ENC_LINES, PWM_PERIOD_S);
    enc_last = enc_now;

    /* 3. 一步 FOC，输出占空比写入 PWM 比较寄存器 */
    float duty[3];
    foc_step(&foc, ia, ib, theta_e, omega_mech, PWM_PERIOD_S, duty);
    pwm_set_duty(&htim1, htim1.Period, duty);
}

int main(void)
{
    /* HAL 与时钟初始化、CubeMX 生成的外设初始化（此处略，见 CubeMX 工程） */
    MotorParams mp = motor_params_default();
    foc_init(&foc, &mp, 48.0f, 8.0f, 0); /* 48 V 母线，8 A 限流，编码器模式 */
    foc_set_speed_ref(&foc, 0.0f);

    pwm_start(&htim1);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, 4);

    while (1) {
        /* 控制全在定时器中断里，主循环只做状态上报 / 通信等低优先级任务 */
    }
}

#else /* 主机编译 */

int main(void)
{
    return 0; /* 主机仿真不走固件 main，见 host_sim/ */
}

#endif /* STM32_BUILD */
