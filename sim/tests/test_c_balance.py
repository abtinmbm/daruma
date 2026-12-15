"""The firmware's complete control step (balance.c) against the Python one the simulation runs, bit for bit."""

from __future__ import annotations

import ctypes
import math
from dataclasses import asdict

import numpy as np
import pytest
from test_c_control import PidCtrl, SpeedEst

from daruma.controllers import SPEED_WINDOW, BalanceController, CascadeGains
from daruma.fusion import DEFAULT_TAU_S
from daruma.params import RobotParams
from daruma.simulate import encoder_counts, simulate

P = RobotParams()
RAD_PER_COUNT = float(np.float32(2 * np.pi / P.encoder_counts_per_rev))
GAINS = ("angle_kp", "angle_ki", "angle_kd", "speed_kp", "speed_ki")
FLOATS = (*GAINS, "max_lean", "v_max", "tau_s", "dt", "rad_per_count", "r_wheel")


class Config(ctypes.Structure):
    _fields_ = [*((n, ctypes.c_float) for n in FLOATS), ("speed_window", ctypes.c_uint32)]


class CompFilter(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("alpha", "dt", "angle")]


class Balance(ctypes.Structure):
    _fields_ = [("tilt", CompFilter), ("wheel", SpeedEst), ("speed", PidCtrl), ("angle", PidCtrl),
                ("dt", ctypes.c_float), ("r_wheel", ctypes.c_float),
                ("ground_speed", ctypes.c_float), ("lean_ref", ctypes.c_float), ("ok", ctypes.c_bool)]  # fmt: skip


def config(**changes: float) -> Config:
    base = dict(**asdict(CascadeGains()), v_max=P.v_battery, tau_s=DEFAULT_TAU_S, dt=P.dt,
                rad_per_count=RAD_PER_COUNT, r_wheel=P.r_wheel, speed_window=SPEED_WINDOW)  # fmt: skip
    return Config(**{**base, **changes})


class CBalance:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib, self.b = lib, Balance()

    def init(self, cfg: Config, angle: float = 0.0, counts: int = 0) -> bool:
        return self.lib.balance_init(ctypes.byref(self.b), ctypes.byref(cfg), angle, counts)

    def step(self, gyro: float, acc: float, counts: int = 0, ref: float = 0.0) -> float | None:
        volts = ctypes.c_float(123.0)
        if self.lib.balance_step(ctypes.byref(self.b), gyro, acc, counts, ref, ctypes.byref(volts)):
            return volts.value
        assert volts.value == 0.0  # a refused step never leaves a voltage behind
        return None


@pytest.fixture(scope="module")
def lib(build_c_lib) -> ctypes.CDLL:
    library = build_c_lib(
        "daruma_balance", ["control/balance.c", "control/pid.c", "control/speed_est.c", "fusion/comp_filter.c"]
    )
    f, i32 = ctypes.c_float, ctypes.c_int32
    library.balance_init.argtypes = [ctypes.POINTER(Balance), ctypes.POINTER(Config), f, i32]
    library.balance_init.restype = ctypes.c_bool
    library.balance_fault.argtypes = [ctypes.POINTER(Balance)]
    library.balance_fault.restype = None
    library.balance_step.argtypes = [ctypes.POINTER(Balance), f, f, i32, f, ctypes.POINTER(f)]
    library.balance_step.restype = ctypes.c_bool
    return library


@pytest.fixture
def c(lib: ctypes.CDLL) -> CBalance:
    return CBalance(lib)


@pytest.mark.parametrize(("theta0", "push"), [(10.0, 0.3), (0.0, -0.3), (5.0, 1.0), (0.0, 2.0), (0.0, -2.0)])
def test_c_reproduces_a_simulated_run_bit_for_bit(c: CBalance, theta0: float, push: float) -> None:
    """The last three fall over. At 2 N s the body turns faster than 500 dps: with the gyro set to that range, the tilt
    estimate fell behind, never reached 45 degrees, and the motors stayed on."""
    r = simulate(P, CascadeGains(), theta0, 4.0, seed=8, push_impulse_ns=push)
    counts = [encoder_counts(s, P) for s in r.state[:-1]]  # the last state of a fall is clipped to 90 degrees
    start = float(np.float32(r.acc_angle[0]))
    ref = BalanceController(CascadeGains(), P.v_battery, DEFAULT_TAU_S, P.dt, RAD_PER_COUNT, P.r_wheel, start, counts[0])
    assert c.init(config(), start, counts[0])
    outputs = []
    for g, a, n in zip(r.gyro[:-1], r.acc_angle[:-1], counts, strict=True):
        want, got = ref.step(g, a, n, 0.1), c.step(g, a, n, 0.1)  # a speed command too, so that path is compared
        assert got == want
        outputs.append(got)
    assert (outputs[-1] is None) == r.fell
    assert sum(v is not None and abs(v) > 1.0 for v in outputs) > 10  # a real run, not a trivial one


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("which", [0, 1, 3])
def test_bad_number_latches_motors_off_until_rearmed(c: CBalance, bad: float, which: int) -> None:
    assert c.init(config())
    assert c.step(0.0, 0.01) is not None
    args: list = [0.0, 0.01, 0, 0.0]
    args[which] = bad
    assert c.step(*args) is None
    assert c.step(0.0, 0.01) is None  # good data doesn't restart it
    assert c.init(config())
    first = c.step(0.0, 0.01)
    assert first is not None and abs(first) < 1.0  # and arming clears the old state


def test_falling_past_45_degrees_turns_the_motors_off(c: CBalance) -> None:
    assert c.init(config(), math.radians(44))
    assert c.step(0.0, math.radians(44)) is not None
    assert c.step(math.radians(2) / P.dt, math.radians(46)) is None
    assert c.step(0.0, 0.0) is None


@pytest.mark.parametrize("name", FLOATS)
@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_bad_setting_refuses_to_arm(c: CBalance, name: str, bad: float) -> None:
    assert not c.init(config(**{name: bad}))
    assert c.step(0.0, 0.0) is None


@pytest.mark.parametrize("name", FLOATS)
def test_wrong_signed_setting_refuses_to_arm(c: CBalance, name: str) -> None:
    assert not c.init(config(**{name: -0.1}))


@pytest.mark.parametrize("change", [{"angle_kp": 0.0}, {"max_lean": 0.8}])
def test_setting_that_cannot_balance_refuses_to_arm(c: CBalance, change: dict[str, float]) -> None:
    assert not c.init(config(**change))


def test_encoder_glitch_turns_the_motors_off(c: CBalance) -> None:
    assert c.init(config())
    assert c.step(0.0, 0.0, 5) is not None  # normal motion
    assert c.step(0.0, 0.0, 5 + 32767) is None  # a lost counter overflow
    assert c.step(0.0, 0.0, 5) is None


def test_caller_can_latch_a_fault(c: CBalance) -> None:
    assert c.init(config())
    c.lib.balance_fault(ctypes.byref(c.b))
    assert c.step(0.0, 0.0) is None
    assert c.init(config()) and c.step(0.0, 0.0) is not None


@pytest.mark.parametrize("angle", [math.nan, math.radians(50), math.radians(-50)])
def test_refuses_to_arm_when_not_upright(c: CBalance, angle: float) -> None:
    assert not c.init(config(), angle)
    assert c.step(0.0, 0.0) is None
