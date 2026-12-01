/*
 * adc.c —— ADC 同步采样换算
 */
#include "adc.h"

float adc_counts_to_current(uint16_t counts, float vref, float v_offset,
                            float r_sense, float opamp_gain)
{
    float v_adc = (float)counts / 4095.0f * vref;
    return (v_adc - v_offset) / (r_sense * opamp_gain);
}

float adc_counts_to_vdc(uint16_t counts, float vref, float r_upper, float r_lower)
{
    float v_adc = (float)counts / 4095.0f * vref;
    return v_adc * (r_upper + r_lower) / r_lower;
}

uint16_t current_to_adc_counts(float current, float vref, float v_offset,
                               float r_sense, float opamp_gain)
{
    float v_adc = current * r_sense * opamp_gain + v_offset;
    if (v_adc < 0.0f) {
        v_adc = 0.0f;
    }
    if (v_adc > vref) {
        v_adc = vref;
    }
    return (uint16_t)(v_adc / vref * 4095.0f + 0.5f);
}
