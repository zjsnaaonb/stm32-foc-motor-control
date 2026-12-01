/*
 * pwm.c —— 高级定时器互补 PWM 驱动
 */
#include "pwm.h"

uint32_t pwm_deadtime_to_dtg(float deadtime_ns, float timer_clk_hz)
{
    /* tDTS = 1 / timer_clk；DTG 步进按 tDTS 计（DTG[7:5] = 000 档） */
    float t_dts_ns = 1.0e9f / timer_clk_hz;
    uint32_t dtg = (uint32_t)(deadtime_ns / t_dts_ns + 0.5f);
    if (dtg > 255u) {
        dtg = 255u;
    }
    return dtg;
}

void pwm_set_duty(TIM_HandleTypeDef *htim, uint32_t arr, const float duty[3])
{
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, pwm_duty_to_ccr(duty[0], arr));
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, pwm_duty_to_ccr(duty[1], arr));
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_3, pwm_duty_to_ccr(duty[2], arr));
}

HAL_StatusTypeDef pwm_start(TIM_HandleTypeDef *htim)
{
#ifdef STM32_BUILD
    /* 真实硬件：启动三相 PWM + 互补输出（含死区，由 CubeMX 配好 BDTR） */
    HAL_StatusTypeDef st = HAL_OK;
    st = (HAL_StatusTypeDef)(st | HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1));
    st = (HAL_StatusTypeDef)(st | HAL_TIM_PWM_Start(htim, TIM_CHANNEL_2));
    st = (HAL_StatusTypeDef)(st | HAL_TIM_PWM_Start(htim, TIM_CHANNEL_3));
    return st;
#else
    (void)htim;
    return HAL_OK; /* 主机编译：空实现 */
#endif
}
