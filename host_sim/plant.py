"""
plant.py —— dq 坐标系 PMSM 模型 + 三相逆变器模型（主机仿真用）

电机方程（表贴式 PMSM，Ld = Lq = Ls，id = 0 控制）：
    vd = Rs·id + Ls·did/dt - ωe·Ls·iq
    vq = Rs·iq + Ls·diq/dt + ωe·Ls·id + ωe·ψf
    Te = 1.5·p·ψf·iq
    J·dωm/dt = Te - TL - B·ωm
    dθe/dt = ωe = p·ωm

逆变器：理想开关模型，忽略死区与管压降。
    极电压 pa = Vdc·(da - 0.5)，相电压 = 极电压 - 中性点电压。
"""

import math

import numpy as np


class PMSMPlant:
    """dq 坐标系 PMSM + 逆变器，前向欧拉积分（可分子步）。"""

    def __init__(self, rs=0.5, ld=1.5e-3, lq=1.5e-3, psi_f=0.05,
                 pole_pairs=4.0, inertia=1.0e-4, friction=1.0e-4, vdc=48.0):
        self.rs = rs
        self.ld = ld
        self.lq = lq
        self.psi_f = psi_f
        self.p = pole_pairs
        self.j = inertia
        self.b = friction
        self.vdc = vdc
        self.load_torque = 0.0  # 负载转矩，单位 N·m

        # 状态
        self.id = 0.0
        self.iq = 0.0
        self.omega_m = 0.0   # 机械角速度 rad/s
        self.theta_e = 0.0   # 转子电角度 rad

    @property
    def omega_e(self):
        return self.p * self.omega_m

    @property
    def torque(self):
        return 1.5 * self.p * (self.psi_f * self.iq
                               + (self.ld - self.lq) * self.id * self.iq)

    def phase_currents(self):
        """dq 电流 → 三相电流（逆 Park + 逆 Clarke）。"""
        c = math.cos(self.theta_e)
        s = math.sin(self.theta_e)
        ialpha = self.id * c - self.iq * s
        ibeta = self.id * s + self.iq * c
        ia = ialpha
        ib = -0.5 * ialpha + (math.sqrt(3.0) / 2.0) * ibeta
        ic = -ia - ib
        return ia, ib, ic

    def _voltages_from_duty(self, duty):
        """占空比 → dq 电压（经逆变器 + Clarke + Park）。"""
        pa = self.vdc * (duty[0] - 0.5)
        pb = self.vdc * (duty[1] - 0.5)
        pc = self.vdc * (duty[2] - 0.5)
        vn = (pa + pb + pc) / 3.0
        va, vb = pa - vn, pb - vn
        valpha = va
        vbeta = (va + 2.0 * vb) / math.sqrt(3.0)
        c = math.cos(self.theta_e)
        s = math.sin(self.theta_e)
        vd = valpha * c + vbeta * s
        vq = -valpha * s + vbeta * c
        return vd, vq

    def step(self, duty, dt, substeps=4):
        """推进一个控制周期 dt（内部分子步积分）。"""
        h = dt / substeps
        for _ in range(substeps):
            vd, vq = self._voltages_from_duty(duty)
            we = self.omega_e
            did = (vd - self.rs * self.id + we * self.lq * self.iq) / self.ld
            diq = (vq - self.rs * self.iq - we * self.ld * self.id
                   - we * self.psi_f) / self.lq
            domega = (self.torque - self.load_torque - self.b * self.omega_m) / self.j
            self.id += did * h
            self.iq += diq * h
            self.omega_m += domega * h
            self.theta_e += we * h
            # 电角度包络到 [0, 2π)
            self.theta_e %= 2.0 * math.pi


def rpm(rad_per_s):
    """机械角速度 rad/s → rpm。"""
    return rad_per_s * 60.0 / (2.0 * math.pi)
