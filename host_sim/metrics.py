"""
metrics.py —— 闭环仿真指标计算（超调、调节时间、稳态误差、跟踪误差）
"""

import math

import numpy as np


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def overshoot_pct(y, target, t, t0, t1):
    """t0~t1 区间内相对目标值的最大超调（%）。"""
    m = (t >= t0) & (t <= t1)
    peak = np.max(y[m])
    return (peak - target) / abs(target) * 100.0


def settling_time(t, y, target, t0, t1, band=0.02):
    """t0 之后首次进入 ±band 目标值带宽且此后一直保持在带宽内的时刻
    （相对 t0 的秒数）；t1 之前未进入则返回 None。"""
    m = (t >= t0) & (t <= t1)
    tt = t[m]
    yy = y[m]
    ok = np.abs(yy - target) <= band * abs(target)
    # 从后往前找最后一个“出带宽”的点
    bad = np.where(~ok)[0]
    if len(bad) == 0:
        return 0.0
    last_bad = bad[-1]
    if last_bad == len(ok) - 1:
        return None
    return float(tt[last_bad + 1] - t0)


def steady_state_error(y, t, t0, t1, target):
    """t0~t1 区间均值与目标值的偏差。"""
    m = (t >= t0) & (t <= t1)
    return float(np.mean(y[m]) - target)


def rms(a):
    return float(np.sqrt(np.mean(np.asarray(a) ** 2)))
