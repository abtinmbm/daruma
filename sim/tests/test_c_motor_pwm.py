"""Volts to DRV8871 input duties: C against Python, and both against what the driver chip does with them."""

from __future__ import annotations

import ctypes
import math

import numpy as np
import pytest

from daruma.controllers import motor_duties

DUTY_MAX = 2048


class MotorPwm(ctypes.Structure):
    _fields_ = [("in1", ctypes.c_uint32), ("in2", ctypes.c_uint32)]


@pytest.fixture(scope="module")
def lib(build_c_lib) -> ctypes.CDLL:
    library = build_c_lib("daruma_motor_pwm", ["control/motor_pwm.c"])
    f = ctypes.c_float
    library.motor_pwm_from_volts.argtypes = [f, f, ctypes.c_uint32, ctypes.POINTER(MotorPwm)]
    library.motor_pwm_from_volts.restype = ctypes.c_bool
    return library


def c_duties(lib: ctypes.CDLL, volts: float, v_battery: float) -> tuple[int, int] | None:
    out = MotorPwm(7, 9)
    if lib.motor_pwm_from_volts(volts, v_battery, DUTY_MAX, ctypes.byref(out)):
        return out.in1, out.in2
    assert (out.in1, out.in2) == (7, 9)  # untouched when refused
    return None


def average_volts(in1: int, in2: int, v_battery: float) -> float:
    """Steps through one PWM period with the DRV8871 truth table (TI SLVSCY9B, Table 1): both inputs start high together."""
    total = 0.0
    for tick in range(DUTY_MAX):
        a, b = tick < in1, tick < in2
        assert a or b, "both inputs low while driving: the chip coasts instead of braking"
        total += v_battery * (int(a) - int(b))
    return total / DUTY_MAX


@pytest.mark.parametrize("v_battery", [8.0, 9.6, 11.6])
@pytest.mark.parametrize("volts", [-20.0, -9.6, -3.3, -0.01, 0.0, 0.01, 0.5, 3.3, 8.0, 20.0])
def test_the_motor_gets_the_voltage_asked_for(lib: ctypes.CDLL, volts: float, v_battery: float) -> None:
    duties = c_duties(lib, volts, v_battery)
    assert duties is not None
    wanted = max(-v_battery, min(v_battery, volts))
    assert average_volts(*duties, v_battery) == pytest.approx(wanted, abs=v_battery / DUTY_MAX)


def test_zero_volts_brakes() -> None:
    assert motor_duties(0.0, 9.6, DUTY_MAX) == (DUTY_MAX, DUTY_MAX)


def test_c_matches_python(lib: ctypes.CDLL) -> None:
    rng = np.random.default_rng(0)
    for v, vb in zip(rng.uniform(-15, 15, 5000), rng.uniform(6, 12, 5000), strict=True):
        assert c_duties(lib, float(v), float(vb)) == motor_duties(float(v), float(vb), DUTY_MAX)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_unusable_numbers_are_refused(lib: ctypes.CDLL, bad: float) -> None:
    for args in ((bad, 9.6), (1.0, bad), (1.0, 0.0), (1.0, -9.6), (1.0, 0.05), (1.0, 5.9), (1.0, 13.1)):
        assert c_duties(lib, *args) is None
        assert motor_duties(*args, DUTY_MAX) is None
