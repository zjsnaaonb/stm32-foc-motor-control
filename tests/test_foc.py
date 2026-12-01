"""
test_foc.py —— Python 闭环仿真测试（主机运行，不需要 pytest）

    python3 test_foc.py

复用 host_sim 的闭环仿真，断言关键指标在合理范围内。
阈值按实测结果留出余量（见 host_sim 仿真输出）。
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "host_sim"))

import numpy as np

from metrics import overshoot_pct, rms, settling_time, steady_state_error
from run_closed_loop import DT, LOAD_TORQUE, SPEED_REF_RPM, T_LOAD, T_STEP, run as run_enc
from run_sensorless import (SPEED2_RPM, T_LOAD as SL_T_LOAD,
                            T_STEP2, run as run_sl)

failures = []


def check(name, cond, detail=""):
    status = "PASS" if cond else "FAIL"
    print(f"  [{status}] {name} {detail}")
    if not cond:
        failures.append(name)


def main():
    print("test_closed_loop_encoder")
    t, speed, id_log, iq_log, iq_ref_log, duty_max = run_enc()
    os_ = overshoot_pct(speed, SPEED_REF_RPM, t, T_STEP, T_LOAD)
    ts = settling_time(t, speed, SPEED_REF_RPM, T_STEP, T_LOAD)
    sse = steady_state_error(speed, t, 0.6, T_LOAD, SPEED_REF_RPM)
    iq_rmse = rms(iq_log[(t >= 0.6) & (t < T_LOAD)]
                  - iq_ref_log[(t >= 0.6) & (t < T_LOAD)])
    check("overshoot < 10%", os_ < 10.0, f"({os_:.2f}%)")
    check("settling time < 300 ms", ts is not None and ts < 0.30,
          f"({ts * 1000:.1f} ms)" if ts is not None else "(none)")
    check("steady-state error < 1%", abs(sse) < 0.01 * SPEED_REF_RPM,
          f"({sse:+.2f} rpm)")
    check("iq tracking RMSE < 0.5 A", iq_rmse < 0.5, f"({iq_rmse:.3f} A)")
    check("duty in [0, 1]", float(np.min(duty_max)) >= 0.0
          and float(np.max(duty_max)) <= 1.0)
    m_load = t >= T_LOAD
    dip = float(np.min(speed[m_load]))
    check("load dip < 150 rpm", SPEED_REF_RPM - dip < 150.0,
          f"(dip {SPEED_REF_RPM - dip:.1f} rpm)")

    print("test_closed_loop_sensorless")
    t, speed, speed_pre, speed_est, angle_err, iq_log, iq_ref_log = run_sl()
    m = (t >= 0.8) & (t < SL_T_LOAD)
    ang_rmse_deg = rms(angle_err[m]) * 180.0 / np.pi
    spd_rmse = rms(speed_est[m] - speed_pre[m])
    os_sl = overshoot_pct(speed, SPEED2_RPM, t, T_STEP2, SL_T_LOAD)
    check("angle estimation RMSE < 5 deg", ang_rmse_deg < 5.0,
          f"({ang_rmse_deg:.2f} deg)")
    check("speed estimation RMSE < 20 rpm", spd_rmse < 20.0,
          f"({spd_rmse:.2f} rpm)")
    # 无传感器超调允许放宽到 15%：速度反馈来自观测器估计，估计滞后
    # 会吃掉速度环相位裕度，超调天然大于编码器模式（实测 2%）
    check("sensorless overshoot < 15%", os_sl < 15.0, f"({os_sl:.2f}%)")
    check("sensorless stays stable (no NaN)", bool(np.all(np.isfinite(speed))))

    print(f"\n{len(failures)} failures")
    if not failures:
        print("ALL PYTHON TESTS PASSED")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
