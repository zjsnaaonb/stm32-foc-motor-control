/*
 * motor_params.h —— PMSM 电机参数
 *
 * 本文件只放参数定义，不依赖任何硬件头文件，主机仿真和固件共用。
 * 默认参数对应一台 48 V 小功率表贴式 PMSM（Ld = Lq），
 * 额定转速约 1000 rpm，额定电流约 5 A。
 */
#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

#define M_PI_F 3.14159265358979323846f

/* 电机本体参数 */
typedef struct {
    float rs;         /* 定子电阻，单位 Ω */
    float ld;         /* d 轴电感，单位 H */
    float lq;         /* q 轴电感，单位 H */
    float psi_f;      /* 永磁体磁链，单位 Wb */
    float pole_pairs; /* 极对数 */
    float inertia;    /* 转动惯量，单位 kg·m^2 */
    float friction;   /* 粘性摩擦系数，单位 N·m·s */
} MotorParams;

/* 默认电机：一台 48 V 表贴式 PMSM */
static inline MotorParams motor_params_default(void)
{
    MotorParams mp;
    mp.rs         = 0.5f;     /* Ω */
    mp.ld         = 1.5e-3f;  /* H */
    mp.lq         = 1.5e-3f;  /* H，表贴式 Ld = Lq */
    mp.psi_f      = 0.05f;    /* Wb */
    mp.pole_pairs = 4.0f;
    mp.inertia    = 1.0e-4f;  /* kg·m^2 */
    mp.friction   = 1.0e-4f;  /* N·m·s */
    return mp;
}

/* 转矩常数 kt = 1.5 * p * psi_f，单位 N·m/A（id = 0 时 Te = kt * iq） */
static inline float motor_torque_constant(const MotorParams *mp)
{
    return 1.5f * mp->pole_pairs * mp->psi_f;
}

#endif /* MOTOR_PARAMS_H */
