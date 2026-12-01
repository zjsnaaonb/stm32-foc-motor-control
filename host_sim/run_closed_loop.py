"""
run_closed_loop.py —— 编码器模式闭环仿真

场景：0.1 s 时速度参考 0 → 1000 rpm 阶跃；0.8 s 时突加 0.3 N·m 负载。
控制器为真实的 FOC C 代码（经 ctypes 调用），被控对象为 dq 电机模型。

用法：
    python3 run_closed_loop.py            # 打印指标，有 matplotlib 时画图
    python3 run_closed_loop.py --no-plot  # 只打印指标

输出 closed_loop.png（转速 / iq / 占空比）。
"""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from foc_ctypes import FOCController
from metrics import overshoot_pct, rms, settling_time, steady_state_error
from plant import PMSMPlant, rpm

DT = 1e-4          # 电流环周期 100 µs（10 kHz）
T_END = 1.2        # 仿真时长
T_STEP = 0.1       # 速度阶跃时刻
T_LOAD = 0.8       # 突加负载时刻
SPEED_REF_RPM = 1000.0
LOAD_TORQUE = 0.3  # N·m


def run():
    plant = PMSMPlant()
    foc = FOCController(vdc=48.0, i_max=8.0, sensorless=0)

    n = int(T_END / DT)
    t = np.arange(n) * DT
    speed = np.zeros(n)
    id_log = np.zeros(n)
    iq_log = np.zeros(n)
    iq_ref_log = np.zeros(n)
    duty_max = np.zeros(n)

    speed_ref = 0.0
    duty = np.array([0.5, 0.5, 0.5])
    for i in range(n):
        if t[i] >= T_STEP:
            speed_ref = SPEED_REF_RPM * 2.0 * math.pi / 60.0
        if t[i] >= T_LOAD:
            plant.load_torque = LOAD_TORQUE
        foc.set_speed_ref(speed_ref)

        ia, ib, _ = plant.phase_currents()
        duty = foc.step(ia, ib, plant.theta_e, plant.omega_m, DT)
        plant.step(duty, DT)

        speed[i] = rpm(plant.omega_m)
        id_log[i] = foc.id
        iq_log[i] = foc.iq
        iq_ref_log[i] = foc.iq_ref
        duty_max[i] = float(np.max(duty))

    return t, speed, id_log, iq_log, iq_ref_log, duty_max


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    t, speed, id_log, iq_log, iq_ref_log, duty_max = run()

    os_ = overshoot_pct(speed, SPEED_REF_RPM, t, T_STEP, T_LOAD)
    ts = settling_time(t, speed, SPEED_REF_RPM, T_STEP, T_LOAD)
    sse = steady_state_error(speed, t, 0.6, T_LOAD, SPEED_REF_RPM)
    iq_rmse = rms(iq_log[(t >= 0.6) & (t < T_LOAD)]
                  - iq_ref_log[(t >= 0.6) & (t < T_LOAD)])
    id_rms = rms(id_log[(t >= 0.6) & (t < T_LOAD)])
    # 负载扰动：0.8 s 后最低转速与恢复时间
    m_load = t >= T_LOAD
    dip = float(np.min(speed[m_load]))
    ts_load = settling_time(t, speed, SPEED_REF_RPM, T_LOAD, T_END)

    print("== 编码器模式闭环仿真（速度阶跃 0 → 1000 rpm，0.8 s 突加 0.3 N·m）==")
    print(f"  超调量            {os_:.2f} %")
    print(f"  调节时间 (2%)     {ts * 1000:.1f} ms" if ts is not None else "  调节时间 (2%)     未进入")
    print(f"  稳态误差          {sse:+.2f} rpm")
    print(f"  iq 跟踪 RMS 误差  {iq_rmse:.3f} A")
    print(f"  id RMS（参考 0）  {id_rms:.3f} A")
    print(f"  负载突加后最低转速 {dip:.1f} rpm（跌落 {SPEED_REF_RPM - dip:.1f} rpm）")
    print(f"  负载恢复时间 (2%) {ts_load * 1000:.1f} ms" if ts_load is not None else "  负载恢复时间 (2%) 未恢复")
    print(f"  最大占空比        {float(np.max(duty_max)):.3f}")
    print(f"  稳态 iq          {float(np.mean(iq_log[(t >= 0.6) & (t < T_LOAD)])):.3f} A")

    if not args.no_plot:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
            axes[0].plot(t, speed)
            axes[0].axhline(SPEED_REF_RPM, color="r", ls="--", lw=1)
            axes[0].set_ylabel("speed (rpm)")
            axes[0].grid(True)
            axes[1].plot(t, iq_log, label="iq")
            axes[1].plot(t, iq_ref_log, label="iq_ref", ls="--")
            axes[1].plot(t, id_log, label="id")
            axes[1].set_ylabel("current (A)")
            axes[1].legend()
            axes[1].grid(True)
            axes[2].plot(t, duty_max)
            axes[2].set_ylabel("max duty")
            axes[2].set_xlabel("time (s)")
            axes[2].grid(True)
            fig.tight_layout()
            out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "closed_loop.png")
            fig.savefig(out, dpi=120)
            print(f"  图已保存：{out}")
        except ImportError:
            print("  （无 matplotlib，跳过画图）")


if __name__ == "__main__":
    main()
