/*
 * encoder.h —— 正交编码器（QEI）角度 / 转速换算
 *
 * 编码器每转线数 lines，定时器 4 倍频计数后每转总计数 = 4·lines。
 * 机械角 θm ∈ [0, 2π)，电角度 θe = p·θm mod 2π。
 * 转速由相邻两次采样（间隔 dt）的计数差换算。
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

/* 定时器计数值 → 机械角度 [0, 2π) */
float encoder_counts_to_angle(uint32_t counts, uint32_t lines_per_rev);

/* 机械角度 → 转子电角度 [0, 2π)，pole_pairs 为极对数 */
float encoder_mech_to_elec(float theta_mech, float pole_pairs);

/* 两次采样的计数差 → 机械角速度（单位 rad/s），dt 为采样间隔 */
float encoder_counts_to_speed(int32_t delta_counts, uint32_t lines_per_rev, float dt);

#endif /* ENCODER_H */
