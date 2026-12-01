/*
 * speed_loop.h —— 速度环 PI
 *
 * 输出为 q 轴电流参考 iq_ref，限幅到 ±i_max（功率器件与电机允许的最大电流）。
 * 速度环执行频率低于电流环（典型 1 kHz vs 10 kHz），由 foc.c 按节拍分频调用。
 */
#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

#include "pi_controller.h"

typedef struct {
    PI_Controller pi;
    float i_max; /* iq_ref 限幅 */
} SpeedLoop;

void  speed_loop_init(SpeedLoop *sl, float kp, float ki, float i_max);
float speed_loop_step(SpeedLoop *sl, float omega_ref, float omega_meas, float dt);

#endif /* SPEED_LOOP_H */
