"""
run_sensorless.py —— 无传感器模式闭环仿真

场景：
  0.1 s  速度参考 0 → 300 rpm（编码器模式起动，反电动势观测器影子跟踪）；
  0.6 s  切换到无传感器模式（观测器角度已锁定，无缝接管）；
  0.7 s  速度参考 300 → 1000 rpm 阶跃（无传感器）；
  1.2 s  突加 0.3 N·m 负载。

用法与输出同 run_closed_loop.py，图存为 sensorless.png。
"""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from foc_ctypes import FOCController
from metrics import overshoot_pct, rms, settling_time, steady_state_error, wrap_pi
from plant import PMSMPlant, rpm

DT = 1e-4
T_END = 1.6
T_STEP1 = 0.1    # 起动到 300 rpm
T_SWITCH = 0.6   # 切无传感器
T_STEP2 = 0.7    # 无传感器下阶跃到 1000 rpm
T_LOAD = 1.2
SPEED1_RPM = 300.0
SPEED2_RPM = 1000.0
LOAD_TORQUE = 0.3


def run():
    plant = PMSMPlant()
    foc = FOCController(vdc=48.0, i_max=8.0, sensorless=0)

    n = int(T_END / DT)
    t = np.arange(n) * DT
    speed = np.zeros(n)
    speed_pre = np.zeros(n)  # 步进前转速（与观测时刻对齐，供估计误差用）
    speed_est = np.zeros(n)
    angle_err = np.zeros(n)
    iq_log = np.zeros(n)
    iq_ref_log = np.zeros(n)

    speed_ref = 0.0
    duty = np.array([0.5, 0.5, 0.5])
    for i in range(n):
        if t[i] >= T_STEP1:
            speed_ref = SPEED1_RPM * 2.0 * math.pi / 60.0
        if t[i] >= T_SWITCH:
            foc.set_sensorless(1)
        if t[i] >= T_STEP2:
            speed_ref = SPEED2_RPM * 2.0 * math.pi / 60.0
        if t[i] >= T_LOAD:
            plant.load_torque = LOAD_TORQUE
        foc.set_speed_ref(speed_ref)

        # 观测时刻的真实状态（foc.step 看到的就是这一拍的量）
        theta_pre = plant.theta_e
        omega_pre = plant.omega_m
        ia, ib, _ = plant.phase_currents()
        duty = foc.step(ia, ib, theta_pre, omega_pre, DT)
        plant.step(duty, DT)

        speed[i] = rpm(plant.omega_m)
        speed_pre[i] = rpm(omega_pre)
        speed_est[i] = rpm(foc.omega_e / plant.p)
        # 角度误差与观测时刻的真实角度比较（步进后比较会多出 ωe·dt 的假误差）
        angle_err[i] = wrap_pi(foc.theta - theta_pre)
        iq_log[i] = foc.iq
        iq_ref_log[i] = foc.iq_ref

    return t, speed, speed_pre, speed_est, angle_err, iq_log, iq_ref_log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    t, speed, speed_pre, speed_est, angle_err, iq_log, iq_ref_log = run()

    # 指标区间：切无传感器并稳定后（0.8 s 起）
    m = (t >= 0.8) & (t < T_LOAD)
    ang_rmse = rms(angle_err[m]) * 180.0 / math.pi  # 转成度
    ang_max = float(np.max(np.abs(angle_err[m]))) * 180.0 / math.pi
    spd_err = rms(speed_est[m] - speed_pre[m])
    os_ = overshoot_pct(speed, SPEED2_RPM, t, T_STEP2, T_LOAD)
    ts = settling_time(t, speed, SPEED2_RPM, T_STEP2, T_LOAD)
    sse = steady_state_error(speed, t, 1.0, T_LOAD, SPEED2_RPM)
    m_load = t >= T_LOAD
    dip = float(np.min(speed[m_load]))
    ts_load = settling_time(t, speed, SPEED2_RPM, T_LOAD, T_END)

    print("== 无传感器模式闭环仿真（300 rpm 切入观测器，阶跃到 1000 rpm）==")
    print(f"  角度估计 RMS 误差 {ang_rmse:.2f}°（最大 {ang_max:.2f}°）")
    print(f"  转速估计 RMS 误差 {spd_err:.2f} rpm")
    print(f"  超调量            {os_:.2f} %")
    print(f"  调节时间 (2%)     {ts * 1000:.1f} ms" if ts is not None else "  调节时间 (2%)     未进入")
    print(f"  稳态误差          {sse:+.2f} rpm")
    print(f"  负载突加后最低转速 {dip:.1f} rpm（跌落 {SPEED2_RPM - dip:.1f} rpm）")
    print(f"  负载恢复时间 (2%) {ts_load * 1000:.1f} ms" if ts_load is not None else "  负载恢复时间 (2%) 未恢复")

    if not args.no_plot:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
            axes[0].plot(t, speed, label="true")
            axes[0].plot(t, speed_est, label="estimated", ls="--")
            axes[0].axvline(T_SWITCH, color="g", ls=":", lw=1)
            axes[0].set_ylabel("speed (rpm)")
            axes[0].legend()
            axes[0].grid(True)
            axes[1].plot(t, np.degrees(angle_err))
            axes[1].axvline(T_SWITCH, color="g", ls=":", lw=1)
            axes[1].set_ylabel("angle err (deg)")
            axes[1].grid(True)
            axes[2].plot(t, iq_log, label="iq")
            axes[2].plot(t, iq_ref_log, label="iq_ref", ls="--")
            axes[2].set_ylabel("current (A)")
            axes[2].set_xlabel("time (s)")
            axes[2].legend()
            axes[2].grid(True)
            fig.tight_layout()
            out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "sensorless.png")
            fig.savefig(out, dpi=120)
            print(f"  图已保存：{out}")
        except ImportError:
            print("  （无 matplotlib，跳过画图）")


if __name__ == "__main__":
    main()
