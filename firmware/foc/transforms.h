/*
 * transforms.h —— Clarke / Park 变换与 SVPWM
 *
 * 约定（全部采用幅值不变换）：
 *   Clarke:  iα = ia，iβ = (ia + 2·ib) / √3
 *   Park:    id = iα·cosθ + iβ·sinθ，iq = -iα·sinθ + iβ·cosθ
 *   逆 Park:  vα = vd·cosθ - vq·sinθ，vβ = vd·sinθ + vq·cosθ
 *   θ 为转子电角度，d 轴与转子永磁磁链方向重合。
 *
 * SVPWM 采用七段式开关序列，占空比输出范围 [0, 1]，
 * 对应中心对称 PWM 的上桥臂导通占空比。
 */
#ifndef TRANSFORMS_H
#define TRANSFORMS_H

/* Clarke 变换：三相电流 ia、ib（ic = -ia - ib）→ αβ 静止坐标系 */
void clarke(float ia, float ib, float *ialpha, float *ibeta);

/* Clarke 逆变换：αβ → 三相 */
void inv_clarke(float ialpha, float ibeta, float *ia, float *ib, float *ic);

/* Park 变换：αβ → dq 旋转坐标系 */
void park(float ialpha, float ibeta, float theta, float *id, float *iq);

/* Park 逆变换：dq → αβ */
void inv_park(float vd, float vq, float theta, float *valpha, float *vbeta);

/*
 * SVPWM 七段式调制。
 *   valpha, vbeta：参考电压矢量（αβ 系）
 *   vdc：直流母线电压
 *   ts：PWM 周期（单位 s）
 *   duty[3]：输出三相占空比 [0, 1]
 * 返回值：扇区号 1~6；参考电压超过线性区（|Vref| > Vdc/√3）时返回 -1，
 *          此时已把参考电压按比例钳制到线性区边界再调制（不做过调制）。
 */
int svpwm(float valpha, float vbeta, float vdc, float ts, float duty[3]);

/* 线性调制区最大相电压幅值 |Vref|max = Vdc / √3 */
float svpwm_vmax(float vdc);

#endif /* TRANSFORMS_H */
