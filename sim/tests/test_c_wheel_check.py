"""The left/right wheel comparison (wheel_check.c): against Python, and against the faults it is there for."""

from __future__ import annotations

import ctypes
import math
from dataclasses import replace

import numpy as np
import pytest

from daruma.controllers import WHEEL_CHECK_MAX_COUNTS, WHEEL_CHECK_WINDOW, CascadeGains, WheelCheck, motor_duties
from daruma.model import effective_voltage, motor_torque
from daruma.params import RobotParams
from daruma.simulate import encoder_counts, simulate

P = RobotParams()
DUTY_MAX = 2048


class State(ctypes.Structure):
    _fields_ = [("history", ctypes.c_uint32 * WHEEL_CHECK_WINDOW), ("head", ctypes.c_uint32), ("ok", ctypes.c_bool)]


class CWheelCheck:
    def __init__(self, lib: ctypes.CDLL, left: int = 0, right: int = 0) -> None:
        self.lib, self.s = lib, State()
        lib.wheel_check_init(ctypes.byref(self.s), left, right)

    def step(self, left: int, right: int) -> bool:
        return self.lib.wheel_check_step(ctypes.byref(self.s), left, right)


@pytest.fixture(scope="module")
def lib(build_c_lib) -> ctypes.CDLL:
    library = build_c_lib("daruma_wheel_check", ["control/wheel_check.c"])
    args = [ctypes.POINTER(State), ctypes.c_int32, ctypes.c_int32]
    library.wheel_check_init.argtypes, library.wheel_check_init.restype = args, None
    library.wheel_check_step.argtypes, library.wheel_check_step.restype = args, ctypes.c_bool
    return library


def int32(n: int) -> int:
    return (n + 2**31) % 2**32 - 2**31


@pytest.mark.parametrize("start", [0, 2**31 - 100, -(2**31) + 100])  # the last two wrap around
def test_c_matches_python(lib: ctypes.CDLL, start: int) -> None:
    rng = np.random.default_rng(1)
    trips = 0
    for _ in range(200):
        left, right = start, -start
        c, py = CWheelCheck(lib, left, int32(right)), WheelCheck(left, int32(right))
        for dl, dr in rng.integers(-4, 5, (60, 2)) + rng.integers(-3, 4, 2):
            left, right = left + int(dl), right + int(dr)
            want = py.step(int32(left), int32(right))
            assert c.step(int32(left), int32(right)) == want
        trips += not want
    assert 20 < trips < 180  # both outcomes are compared


def test_limit_and_latch(lib: ctypes.CDLL) -> None:
    c = CWheelCheck(lib, 500, 100)
    assert c.step(500 + WHEEL_CHECK_MAX_COUNTS, 100)
    assert not c.step(500 + WHEEL_CHECK_MAX_COUNTS + 1, 100)
    for _ in range(20):
        assert not c.step(500, 100)  # good readings don't restart it


def wheel_counts(volts: list[float], p: RobotParams) -> list[int]:
    """One wheel off the ground, from rest, one voltage per control period."""
    inertia, speed, angle, counts, sub = (p.j_rotor + p.j_wheels) / 2, 0.0, 0.0, [], 20
    for v in volts:
        for _ in range(sub):
            torque = motor_torque(effective_voltage(v, p), speed * p.r_wheel, 0.0, p) / 2
            speed += torque / inertia * p.dt / sub
            angle += speed * p.dt / sub
        counts.append(math.floor(angle / (2 * math.pi) * p.encoder_counts_per_rev))
    return counts


@pytest.mark.parametrize("j_rotor", [1e-3, 2.5e-3, 5e-3])  # the estimate's plausible range
@pytest.mark.parametrize("v_battery", [9.6, 11.6])
@pytest.mark.parametrize("open_input", [0, 1])
@pytest.mark.parametrize("command", [0.0, 0.5, -0.5])
def test_a_driver_input_wire_that_comes_off_is_caught_with_the_wheels_raised(
    lib: ctypes.CDLL, j_rotor: float, v_battery: float, open_input: int, command: float
) -> None:
    p = replace(P, j_rotor=j_rotor, v_battery=v_battery)
    duties = list(motor_duties(command, v_battery, DUTY_MAX))
    duties[open_input] = 0  # the pull-down holds the loose input low
    broken = v_battery * (duties[0] - duties[1]) / DUTY_MAX
    assert abs(broken) > 0.9 * v_battery  # near full drive, for a command near zero
    good, bad = wheel_counts([command] * 60, p), wheel_counts([broken] * 60, p)
    check = CWheelCheck(lib)
    tripped = next((n for n, (g, b) in enumerate(zip(good, bad, strict=True), 1) if not check.step(g, b)), None)
    assert tripped is not None and tripped * p.dt < 0.11


@pytest.mark.parametrize("push", [0.3, -0.3])
def test_unequal_motors_do_not_trip_it(lib: ctypes.CDLL, push: float) -> None:
    """The design push, centred, with one wheel turning 15 % faster than the other. The model can't turn, so an
    off-centre push isn't covered."""
    r = simulate(P, CascadeGains(), 0.0, 4.0, seed=3, push_impulse_ns=push)
    assert not r.fell
    counts = [encoder_counts(s, P) for s in r.state]
    check = CWheelCheck(lib, counts[0], round(1.15 * counts[0]))
    assert all(check.step(n, round(1.15 * n)) for n in counts)
    assert max(counts) - min(counts) > 200  # the wheels really moved
