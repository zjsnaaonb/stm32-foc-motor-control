/*
 * adc.h —— ADC 同步采样换算（电流 / 母线电压）
 *
 * 采样链路（典型硬件）：
 *   相电流：采样电阻 Rsense 上的压降 → 运放增益 G → ADC
 *           I = (ADC/4095·Vref - Voffset) / (Rsense·G)
 *   母线电压：电阻分压 → ADC，Vdc = ADC/4095·Vref·(R1+R2)/R2
 *
 * 本文件只做“码值 ↔ 物理量”的换算（纯函数，可在主机上单测），
 * ADC 外设配置与 DMA 搬运由 CubeMX 生成代码完成。
 */
#ifndef ADC_H
#define ADC_H

#include <stdint.h>

/* 12 位 ADC 码值 → 相电流（单位 A） */
float adc_counts_to_current(uint16_t counts, float vref, float v_offset,
                            float r_sense, float opamp_gain);

/* 12 位 ADC 码值 → 母线电压（单位 V） */
float adc_counts_to_vdc(uint16_t counts, float vref, float r_upper, float r_lower);

/* 相电流 → 12 位 ADC 码值（仿真 / 自检用，与上面互逆） */
uint16_t current_to_adc_counts(float current, float vref, float v_offset,
                               float r_sense, float opamp_gain);

#endif /* ADC_H */
