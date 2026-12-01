"""
foc_ctypes.py —— 把真实的 FOC 固件 C 代码编译成共享库，供 Python 仿真调用

编译的是 firmware/foc/ 下的全部 C 文件（transforms / pi / current_loop /
speed_loop / observer / foc），即最终要烧进 STM32 的同一份代码，
不是为仿真重写的 Python 版。ctypes 只做薄薄一层封装。
"""

import ctypes
import os
import subprocess
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
_FOC_DIR = os.path.join(_ROOT, "firmware", "foc")
_LIB = os.path.join(_HERE, "_foc.so")

_FOC_SRCS = ["transforms.c", "pi_controller.c", "current_loop.c",
             "speed_loop.c", "observer.c", "foc.c"]


class MotorParams(ctypes.Structure):
    """与 firmware/foc/motor_params.h 的 MotorParams 结构体同布局。"""
    _fields_ = [
        ("rs", ctypes.c_float),
        ("ld", ctypes.c_float),
        ("lq", ctypes.c_float),
        ("psi_f", ctypes.c_float),
        ("pole_pairs", ctypes.c_float),
        ("inertia", ctypes.c_float),
        ("friction", ctypes.c_float),
    ]


def _build():
    """编译共享库（有改动才重新编译）。"""
    srcs = [os.path.join(_FOC_DIR, s) for s in _FOC_SRCS]
    need = (not os.path.exists(_LIB)
            or max(os.path.getmtime(s) for s in srcs) > os.path.getmtime(_LIB))
    if not need:
        return
    cc = os.environ.get("CC", "gcc")
    cmd = [cc, "-O2", "-shared", "-fPIC", "-std=c11", f"-I{_FOC_DIR}",
           "-o", _LIB] + srcs + ["-lm"]
    subprocess.check_call(cmd)


def _load():
    _build()
    lib = ctypes.CDLL(_LIB)
    lib.foc_create.restype = ctypes.c_void_p
    lib.foc_create.argtypes = [ctypes.POINTER(MotorParams), ctypes.c_float,
                               ctypes.c_float, ctypes.c_int]
    lib.foc_destroy.argtypes = [ctypes.c_void_p]
    lib.foc_set_speed_ref.argtypes = [ctypes.c_void_p, ctypes.c_float]
    lib.foc_set_sensorless.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.foc_step.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float,
                             ctypes.c_float, ctypes.c_float, ctypes.c_float,
                             ctypes.POINTER(ctypes.c_float)]
    for name in ("foc_get_id", "foc_get_iq", "foc_get_theta",
                 "foc_get_omega_e", "foc_get_iq_ref", "foc_get_vd", "foc_get_vq",
                 "foc_get_observer_theta", "foc_get_observer_omega",
                 "foc_get_observer_e_alpha", "foc_get_observer_e_beta"):
        fn = getattr(lib, name)
        fn.restype = ctypes.c_float
        fn.argtypes = [ctypes.c_void_p]
    return lib


class FOCController:
    """FOC 控制器（C 实现）的 Python 封装。"""

    def __init__(self, vdc=48.0, i_max=8.0, sensorless=0, **motor_kwargs):
        self._lib = _load()
        params = MotorParams(rs=0.5, ld=1.5e-3, lq=1.5e-3, psi_f=0.05,
                             pole_pairs=4.0, inertia=1.0e-4, friction=1.0e-4)
        for key, value in motor_kwargs.items():
            setattr(params, key, value)
        self._ptr = self._lib.foc_create(ctypes.byref(params), vdc, i_max,
                                         int(sensorless))
        if not self._ptr:
            raise RuntimeError("foc_create 失败")
        self._duty = (ctypes.c_float * 3)(0.5, 0.5, 0.5)

    def __del__(self):
        if getattr(self, "_ptr", None):
            self._lib.foc_destroy(self._ptr)
            self._ptr = None

    def set_speed_ref(self, omega_ref_mech):
        self._lib.foc_set_speed_ref(self._ptr, float(omega_ref_mech))

    def set_sensorless(self, sensorless):
        self._lib.foc_set_sensorless(self._ptr, int(sensorless))

    def step(self, ia, ib, theta_meas, omega_meas, dt):
        """一步 FOC，返回三相占空比 np.array([da, db, dc])。"""
        self._lib.foc_step(self._ptr, float(ia), float(ib), float(theta_meas),
                           float(omega_meas), float(dt), self._duty)
        return np.array([self._duty[0], self._duty[1], self._duty[2]])

    @property
    def id(self):
        return self._lib.foc_get_id(self._ptr)

    @property
    def iq(self):
        return self._lib.foc_get_iq(self._ptr)

    @property
    def theta(self):
        return self._lib.foc_get_theta(self._ptr)

    @property
    def omega_e(self):
        return self._lib.foc_get_omega_e(self._ptr)

    @property
    def iq_ref(self):
        return self._lib.foc_get_iq_ref(self._ptr)

    @property
    def vd(self):
        return self._lib.foc_get_vd(self._ptr)

    @property
    def vq(self):
        return self._lib.foc_get_vq(self._ptr)

    @property
    def observer_theta(self):
        return self._lib.foc_get_observer_theta(self._ptr)

    @property
    def observer_omega_e(self):
        return self._lib.foc_get_observer_omega(self._ptr)

    @property
    def observer_e_alpha(self):
        return self._lib.foc_get_observer_e_alpha(self._ptr)

    @property
    def observer_e_beta(self):
        return self._lib.foc_get_observer_e_beta(self._ptr)
