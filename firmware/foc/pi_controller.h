/*
 * pi_controller.h —— 带积分抗饱和的离散 PI 控制器
 *
 * 离散形式（向后欧拉积分）：
 *   u = Kp·e + I，I += Ki·e·dt
 * 抗饱和采用钳制法（conditional integration）：输出已饱和且误差
 * 继续把输出往饱和方向推时，暂停积分；误差反向时恢复积分。
 */
#ifndef PI_CONTROLLER_H
#define PI_CONTROLLER_H

typedef struct {
    float kp;       /* 比例增益 */
    float ki;       /* 积分增益（连续域，单位 1/s） */
    float i_term;   /* 积分项状态 */
    float out_min;  /* 输出下限 */
    float out_max;  /* 输出上限 */
    float out;      /* 上次输出 */
} PI_Controller;

void  pi_init(PI_Controller *pi, float kp, float ki, float out_min, float out_max);
void  pi_reset(PI_Controller *pi);
float pi_update(PI_Controller *pi, float err, float dt);

#endif /* PI_CONTROLLER_H */
