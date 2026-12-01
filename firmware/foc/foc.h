/*
 * foc.h —— FOC 顶层控制器
 *
 * 控制结构（id = 0 矢量控制）：
 *
 *   速度参考 ──→ [速度环 PI] ──→ iq_ref ──┐
 *                                        ↓
 *   ia, ib ──→ Clarke ──→ Park(θ) ──→ [电流环 PI + 前馈解耦] ──→ vd, vq
 *                                        ↓
 *                                  逆 Park ──→ SVPWM ──→ 三相占空比
 *
 * 角度 θ 的来源：编码器模式用实测 θ；无传感器模式用反电动势观测器 + PLL。
 * 执行节拍：电流环每拍（典型 10 kHz，dt = 100 µs），
 *           速度环每 10 拍（典型 1 kHz），由 tick 计数分频。
 */
#ifndef FOC_H
#define FOC_H

#include "motor_params.h"
#include "current_loop.h"
#include "speed_loop.h"
#include "observer.h"
#include <stdint.h>

typedef struct {
    MotorParams mp;
    CurrentLoop cl;
    SpeedLoop   sl;
    BemfObserver ob;

    float vdc;        /* 直流母线电压 */
    float i_max;      /* 相电流限幅（速度环输出 iq_ref 的限幅） */
    float theta;      /* 当前转子电角度 [0, 2π) */
    float omega_e;    /* 当前电角速度，单位 rad/s */
    float speed_ref;  /* 速度参考（机械角速度，单位 rad/s） */
    float id_ref;     /* d 轴电流参考（恒为 0） */
    float iq_ref;     /* q 轴电流参考（速度环输出） */
    float id, iq;     /* 实测 dq 电流 */
    float vd, vq;     /* dq 电压输出 */
    float valpha, vbeta; /* αβ 电压输出（供观测器使用上一拍的值） */
    float duty[3];    /* 三相占空比输出 */
    int   sensorless; /* 1 = 无传感器（观测器），0 = 编码器 */
    uint32_t tick;    /* 电流环节拍计数 */
} FOC_Controller;

/* 初始化（栈上分配时用）；增益按电机参数与默认带宽自动整定 */
void foc_init(FOC_Controller *foc, const MotorParams *mp,
              float vdc, float i_max, int sensorless);

/* 堆上创建 / 销毁（供主机仿真经 ctypes 调用） */
FOC_Controller *foc_create(const MotorParams *mp, float vdc, float i_max, int sensorless);
void foc_destroy(FOC_Controller *foc);

/* 设定速度参考（机械角速度，单位 rad/s） */
void foc_set_speed_ref(FOC_Controller *foc, float omega_ref_mech);

/* 切换角度来源：1 = 无传感器（观测器），0 = 编码器 */
void foc_set_sensorless(FOC_Controller *foc, int sensorless);

/*
 * 一步 FOC 控制（电流环节拍，dt 典型 100 µs）。
 *   ia, ib：实测两相电流（ic = -ia - ib）
 *   theta_meas：编码器测得的转子电角度（无传感器模式下忽略）
 *   omega_meas：编码器测得的机械角速度 rad/s（无传感器模式下忽略）
 *   duty_out[3]：输出三相占空比 [0, 1]
 */
void foc_step(FOC_Controller *foc, float ia, float ib,
              float theta_meas, float omega_meas,
              float dt, float duty_out[3]);

/* 供仿真 / 调试读取内部状态 */
float foc_get_id(const FOC_Controller *foc);
float foc_get_iq(const FOC_Controller *foc);
float foc_get_theta(const FOC_Controller *foc);
float foc_get_omega_e(const FOC_Controller *foc);
float foc_get_iq_ref(const FOC_Controller *foc);
float foc_get_vd(const FOC_Controller *foc);
float foc_get_vq(const FOC_Controller *foc);

/* 观测器遥测（调试 / 上位机监控用） */
float foc_get_observer_theta(const FOC_Controller *foc);
float foc_get_observer_omega(const FOC_Controller *foc);
float foc_get_observer_e_alpha(const FOC_Controller *foc);
float foc_get_observer_e_beta(const FOC_Controller *foc);

#endif /* FOC_H */
