/*
 * hal_stub.h —— 主机编译用的最小 HAL 替身
 *
 * 真实硬件上（STM32CubeMX 生成工程）这些类型和函数由 STM32 HAL 库提供，
 * 本文件只在主机编译（#ifndef STM32_BUILD）时生效，让驱动层代码
 * 能在没有 HAL 的环境下通过编译和做寄存器换算的单元检查。
 * 驱动里的 HAL 调用本身写在 #ifdef STM32_BUILD 分支里，见各驱动 .c 文件。
 */
#ifndef HAL_STUB_H
#define HAL_STUB_H

#include <stdint.h>

#ifdef STM32_BUILD
#include "stm32f4xx_hal.h" /* 实际工程里由 CubeMX 生成的头文件提供 */
#else

typedef struct { uint32_t Instance; uint32_t Period; } TIM_HandleTypeDef;
typedef struct { uint32_t Instance; } ADC_HandleTypeDef;

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;

#define TIM_CHANNEL_1 1u
#define TIM_CHANNEL_2 2u
#define TIM_CHANNEL_3 3u

static inline HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch)
{ (void)h; (void)ch; return HAL_OK; }
static inline HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *buf, uint32_t n)
{ (void)h; (void)buf; (void)n; return HAL_OK; }
static inline void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *h, uint32_t ch, uint32_t v)
{ (void)h; (void)ch; (void)v; }

#endif /* STM32_BUILD */
#endif /* HAL_STUB_H */
