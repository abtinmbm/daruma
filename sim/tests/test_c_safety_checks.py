"""The battery, stall and gyro-offset checks in C against the Python ones, and the battery reading on a fake ADC."""

from __future__ import annotations

import ctypes
import math
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from conftest import CFLAGS, COMPONENTS

from daruma.controllers import (
    BATTERY_ARM_MV,
    BATTERY_RUN_MV,
    BATTERY_WINDOW,
    GYRO_OFFSET_PERIODS,
    RUNAWAY_CHECK_PERIODS,
    STALL_CHECK_COUNTS,
    STALL_CHECK_PERIODS,
    BatteryCheck,
    CascadeGains,
    GyroOffset,
    RunawayCheck,
    StallCheck,
)
from daruma.params import RobotParams
from daruma.simulate import encoder_counts, simulate

P = RobotParams()
STUBS = Path(__file__).resolve().parent / "esp_stubs"


class Battery(ctypes.Structure):
    _fields_ = [("history", ctypes.c_uint16 * BATTERY_WINDOW), ("sum", ctypes.c_uint32), ("head", ctypes.c_uint32)]


class Stall(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in ("left", "right", "periods")]


class Offset(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("sum", "lowest", "highest")]
    _fields_ += [("periods", ctypes.c_uint32), ("offset", ctypes.c_float), ("known", ctypes.c_bool)]


@pytest.fixture(scope="module")
def lib(build_c_lib) -> ctypes.CDLL:
    library = build_c_lib(
        "daruma_checks", [f"control/{n}.c" for n in ("battery_check", "stall_check", "runaway_check", "gyro_offset")]
    )
    library.battery_check_may_arm.restype = library.battery_check_may_run.restype = ctypes.c_bool
    library.stall_check_step.argtypes = [ctypes.POINTER(Stall), ctypes.c_float, ctypes.c_int32, ctypes.c_int32]
    library.stall_check_step.restype = ctypes.c_bool
    library.runaway_check_step.argtypes = [ctypes.POINTER(ctypes.c_uint32), ctypes.c_float]
    library.runaway_check_step.restype = ctypes.c_bool
    library.gyro_offset_add.argtypes = [ctypes.POINTER(Offset), ctypes.c_float]
    library.gyro_offset_add.restype = None
    return library


def int32(n: int) -> int:
    return (n + 2**31) % 2**32 - 2**31


# --- battery ---


class CBattery:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib, self.b = lib, Battery()

    def add(self, mv: int, times: int = 1) -> None:
        for _ in range(times):
            self.lib.battery_check_add(ctypes.byref(self.b), ctypes.c_uint32(mv))

    def may(self) -> tuple[bool, bool]:
        return tuple(f(ctypes.byref(self.b)) for f in (self.lib.battery_check_may_arm, self.lib.battery_check_may_run))


def test_battery_matches_python(lib: ctypes.CDLL) -> None:
    rng = np.random.default_rng(2)
    c, py, seen = CBattery(lib), BatteryCheck(), set()
    for level in (9950, 10060, 9000, 8900, 12900, 70000, 8990, 9100):
        for mv in rng.normal(level, 60, 900).astype(int):
            c.add(int(mv))
            py.add(int(mv))
            want = py.above(BATTERY_ARM_MV), py.above(BATTERY_RUN_MV)
            assert c.may() == want
            seen.add(want)
    assert seen == {(False, False), (False, True), (True, True)}


def test_battery_limits(lib: ctypes.CDLL) -> None:
    c = CBattery(lib)
    assert c.may() == (False, False)  # nothing read yet
    c.add(10000, BATTERY_WINDOW - 1)
    assert c.may() == (False, True)  # not yet 2 s at 10.0 V
    c.add(10000)
    assert c.may() == (True, True)
    c.add(7500)  # a dip to 7.5 V, and the next reading below it
    assert c.may() == (False, True)
    c.add(7499)
    assert c.may() == (False, False)
    c.add(11000, BATTERY_WINDOW)
    for wrong in (0, 13001, 2**32 - 1):
        c.add(wrong)
        assert c.may() == (False, False)


def test_a_sagging_battery_stops_within_2_s(lib: ctypes.CDLL) -> None:
    c = CBattery(lib)
    c.add(10000, BATTERY_WINDOW)
    c.add(8000, BATTERY_WINDOW // 2)
    assert c.may()[1]  # mean exactly 9.0 V
    c.add(8000)
    assert not c.may()[1]


# --- stall ---


class CStall:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib, self.s = lib, Stall()
        lib.stall_check_init(ctypes.byref(self.s))

    def step(self, volts: float, left: int, right: int) -> bool:
        return self.lib.stall_check_step(ctypes.byref(self.s), volts, left, right)


@pytest.mark.parametrize("start", [0, 2**31 - 10])  # the second wraps around
def test_stall_matches_python(lib: ctypes.CDLL, start: int) -> None:
    rng = np.random.default_rng(4)
    trips = 0
    for _ in range(100):
        c, py = CStall(lib), StallCheck()
        left, right, want = start, start, True
        chance_l, chance_r, low = *rng.uniform(0, 0.2, 2), rng.uniform(0, 0.01)
        for _ in range(400):
            left, right = left + int(rng.random() < chance_l), right - int(rng.random() < chance_r)
            volts = 1.0 if rng.random() < low else float(rng.choice([-4.0, 5.0]))
            want = py.step(volts, int32(left), int32(right))
            assert c.step(volts, int32(left), int32(right)) == want
            if not want:
                break
        trips += not want
    assert 20 < trips < 80  # both outcomes are compared


@pytest.mark.parametrize("blocked", [(True, True), (True, False), (False, True)])
@pytest.mark.parametrize("volts", [4.0, -9.6])
def test_a_wheel_that_does_not_turn_is_caught_in_half_a_second(
    lib: ctypes.CDLL, blocked: tuple[bool, bool], volts: float
) -> None:
    c = CStall(lib)
    turn = [0 if b else 5 for b in blocked]
    results = [c.step(volts, n * turn[0], n * turn[1]) for n in range(STALL_CHECK_PERIODS)]
    assert all(results[:-1]) and not results[-1]


def test_stall_ignores_low_voltage_and_slow_turning(lib: ctypes.CDLL) -> None:
    c = CStall(lib)
    assert all(c.step(3.9, 0, 0) for _ in range(1000))
    assert all(c.step(5.0, n // 10, n // 10) for n in range(2000))  # 0.2 rad/s
    assert STALL_CHECK_PERIODS / 10 > STALL_CHECK_COUNTS


@pytest.mark.parametrize(("theta0", "push"), [(10.0, 0.0), (-10.0, 0.0), (0.0, 0.3), (0.0, -0.3), (5.0, 0.3)])
def test_normal_balancing_does_not_look_like_a_stall(lib: ctypes.CDLL, theta0: float, push: float) -> None:
    r = simulate(P, CascadeGains(), theta0, 6.0, seed=5, push_impulse_ns=push)
    assert not r.fell
    c = CStall(lib)
    assert all(c.step(v, n, n) for v, n in zip(r.voltage, (encoder_counts(s, P) for s in r.state), strict=True))


# --- runaway ---


def test_runaway_matches_python(lib: ctypes.CDLL) -> None:
    rng = np.random.default_rng(8)
    trips = 0
    for _ in range(60):
        c, py, slow = ctypes.c_uint32(), RunawayCheck(), rng.uniform(0, 0.005)
        lib.runaway_check_init(ctypes.byref(c))
        for _ in range(800):
            speed = 0.5 if rng.random() < slow else float(rng.choice([-0.51, 0.51, math.nan]))
            want = py.step(speed)
            assert lib.runaway_check_step(ctypes.byref(c), speed) == want
            if not want:
                trips += 1
                break
    assert 5 < trips < 55  # both outcomes are compared


@pytest.mark.parametrize("speed", [0.51, -0.9, math.nan])
def test_too_fast_for_a_whole_second_stops(lib: ctypes.CDLL, speed: float) -> None:
    c = ctypes.c_uint32()
    results = [lib.runaway_check_step(ctypes.byref(c), speed) for _ in range(RUNAWAY_CHECK_PERIODS)]
    assert all(results[:-1]) and not results[-1]


@pytest.mark.parametrize(("j_rotor", "push"), [(5e-3, 0.32), (2.5e-3, 0.44), (2.5e-3, -0.4)])
def test_recovering_from_the_hardest_push_is_no_runaway(lib: ctypes.CDLL, j_rotor: float, push: float) -> None:
    r = simulate(replace(P, j_rotor=j_rotor), CascadeGains(), 0.0, 6.0, push_impulse_ns=push)
    assert not r.fell
    c = ctypes.c_uint32()
    assert all(lib.runaway_check_step(ctypes.byref(c), v) for v in r.state[:, 1])


# --- gyro offset ---


class COffset:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib, self.s = lib, Offset()

    def add(self, rate: float) -> None:
        self.lib.gyro_offset_add(ctypes.byref(self.s), rate)

    @property
    def offset(self) -> float | None:
        return self.s.offset if self.s.known else None


def test_offset_matches_python_bit_for_bit(lib: ctypes.CDLL) -> None:
    rng = np.random.default_rng(6)
    c, py, seen = COffset(lib), GyroOffset(), set()
    for _ in range(30):
        mean, noise = math.radians(rng.uniform(-6, 6)), math.radians(rng.uniform(0.05, 0.2))
        for rate in rng.normal(mean, noise, 600):
            c.add(float(rate))
            py.add(float(rate))
            assert c.offset == py.offset
            seen.add(py.offset)
    assert len(seen) > 5


def test_offset_is_the_mean_at_rest(lib: ctypes.CDLL) -> None:
    c = COffset(lib)
    bias, rates = math.radians(1.5), np.random.default_rng(7).normal(0, math.radians(0.06), GYRO_OFFSET_PERIODS)
    for rate in rates[:-1]:
        c.add(bias + rate)
    assert c.offset is None
    c.add(bias + rates[-1])
    assert c.offset == pytest.approx(bias, abs=math.radians(0.02))


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_no_offset_while_moving_or_from_a_bad_number(lib: ctypes.CDLL, bad: float) -> None:
    c = COffset(lib)
    for n in range(3000):
        c.add(math.radians(1.5) * math.sin(2 * math.pi * 2 * n * P.dt))  # held by hand: 2 Hz
    assert c.offset is None
    for _ in range(3000):
        c.add(math.radians(8))  # turning evenly
    assert c.offset is None
    for n in range(3000):
        c.add(bad if n % 300 == 0 else 0.0)
    assert c.offset is None


# --- reading the battery ---


@pytest.fixture
def boot(tmp_path: Path, c_compiler: str):
    """Returns a function that gives a freshly started chip on which the n-th ESP-IDF call fails."""
    suffix = ".dll" if sys.platform == "win32" else ".so"
    built = tmp_path / f"battery{suffix}"
    drivers = COMPONENTS / "drivers"
    sources = [drivers / "battery.c", STUBS / "fake_adc.c"]
    includes = [f"-I{p}" for p in (STUBS, drivers / "include")]
    subprocess.run([c_compiler, *CFLAGS, *includes, *map(str, sources), "-o", str(built)], check=True)
    count = 0

    def start(fail_at: int = 0) -> ctypes.CDLL:
        nonlocal count
        count += 1
        copy = tmp_path / f"{count}{suffix}"
        copy.write_bytes(built.read_bytes())
        library = ctypes.CDLL(str(copy))
        library.battery_init.restype = ctypes.c_bool
        library.battery_read_mv.restype = ctypes.c_uint32
        library.fake_reset(fail_at)
        return library

    return start


def test_battery_voltage_is_the_calibrated_pin_voltage_times_the_divider(boot) -> None:
    chip = boot()
    assert chip.battery_read_mv() == 0  # not set up yet
    assert chip.battery_init() and chip.battery_init()
    for raw, mv in ((1020, 11000), (893, 9603), (20, 0), (5, 0)):  # the fake calibration takes off 20
        chip.fake_raw(raw)
        assert chip.battery_read_mv() == mv


def test_a_failed_battery_setup_or_reading_gives_0(boot) -> None:
    for step in range(1, 6):
        chip = boot(step)
        assert not chip.battery_init()
        assert chip.battery_read_mv() == 0
    for step in (6, 7):  # the first read after the setup: conversion, calibration
        chip = boot(step)
        assert chip.battery_init()
        assert chip.battery_read_mv() == 0
        assert chip.battery_read_mv() > 0
