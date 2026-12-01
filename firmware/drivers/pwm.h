/*
 * pwm.h —— 高级定时器互补 PWM 驱动（TIM1，三相六路，带死区）
 *
 * 用途：把 FOC 输出的三相占空比写进定时器比较寄存器。
 * 死区时间由 ns 换算成定时器时钟计数值，换算关系见 pwm.c。
 */
#ifndef PWM_H
#define PWM_H

#include <stdint.h>
#include "hal_stub.h"

/* 占空比 [0, 1] → 比较寄存器值：CCR = duty * (ARR + 1)，ARR 为自动重装载值 */
static inline uint32_t pwm_duty_to_ccr(float duty, uint32_t arr)
{
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    return (uint32_t)(duty * (float)(arr + 1u));
}

/*
 * 死区时间换算：TIM1 的 BDTR.DTG 字段。
 *   deadtime_ns：期望死区，单位 ns
 *   timer_clk_hz：定时器时钟频率，单位 Hz
 * 返回 DTG 寄存器值（0~255，超出范围钳制到 255）。
 * 换算按 RM0090：DTG[7:5]=0xx 时步进 = tDTS；0x 在此按最常用的
 * tDTS = timer_clk 周期近似，精确配置以 CubeMX 生成代码为准。
 */
uint32_t pwm_deadtime_to_dtg(float deadtime_ns, float timer_clk_hz);

/* 三相占空比写入比较寄存器（CH1/CH2/CH3 互补通道） */
void pwm_set_duty(TIM_HandleTypeDef *htim, uint32_t arr, const float duty[3]);

/* 启动三相 PWM（含互补输出） */
HAL_StatusTypeDef pwm_start(TIM_HandleTypeDef *htim);

#endif /* PWM_H */
