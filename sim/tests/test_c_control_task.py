"""The firmware's control task (control_task.c with robot.c and everything below it) on fake drivers, some of the time
with the simulated robot behind them."""

from __future__ import annotations

import ctypes
import math
import subprocess
import sys
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
import pytest
from conftest import CFLAGS, COMPONENTS
from test_c_balance import Config

from daruma.controllers import SPEED_WINDOW, BalanceController, CascadeGains
from daruma.fusion import DEFAULT_TAU_S
from daruma.imu import read_imu
from daruma.model import State, derivative, effective_voltage, motor_torque
from daruma.params import RobotParams
from daruma.simulate import SUBSTEPS, apply_push, encoder_counts, rk4_step, simulate

P = RobotParams()
STUBS = Path(__file__).resolve().parent / "esp_stubs"
HALF_COUNT = float(np.float32(2 * np.pi / P.encoder_counts_per_rev)) / 2
PERIOD_US = 2404
HOLD, BOUNCE = 416, 12  # periods; robot.h

# robot_reason_t
(NOT_YET, BUTTON, IMU, MISSED, ENCODERS, BATTERY, WHEELS_APART, BALANCE, STALL, MOTORS, NO_OFFSET, NOT_UPRIGHT, LAPTOP,
 RUNAWAY) = range(14)  # fmt: skip

FULL = "wTebdt"  # a period that drives: wait, timing pin, encoders, battery, drive


class Input(ctypes.Structure):
    _fields_ = [("imu_ok", ctypes.c_bool), ("accel_fwd_g", ctypes.c_float), ("accel_up_g", ctypes.c_float),
                ("gyro_rad_s", ctypes.c_float), ("missed", ctypes.c_uint32), ("time_us", ctypes.c_int64),
                ("counts_ok", ctypes.c_bool), ("left", ctypes.c_int32), ("right", ctypes.c_int32),
                ("battery_mv", ctypes.c_uint32), ("pressed", ctypes.c_bool)]  # fmt: skip


class Status(ctypes.Structure):
    _fields_ = [("running", ctypes.c_bool), ("on", ctypes.c_bool), ("reason", ctypes.c_int), ("events", ctypes.c_uint32),
                ("battery_mv", ctypes.c_uint32), ("gyro_offset_known", ctypes.c_bool),
                ("gyro_offset", ctypes.c_float), ("wheels_apart", ctypes.c_uint32),
                ("gains", ctypes.c_float * 5), ("gain_answers", ctypes.c_uint32), ("gain_answer", ctypes.c_int)]  # fmt: skip


class Task:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib, self.now = lib, 1_000_000
        lib.fake_reset(True)
        assert lib.control_setup()

    def period(self, **changes: float) -> float | None:
        """One period, upright and still with a good battery except for the changes. Returns the voltage the motors
        got, or None if they are off or only just armed."""
        self.now += PERIOD_US
        values = dict(imu_ok=True, accel_up_g=1.0, counts_ok=True, battery_mv=11000, time_us=self.now) | changes
        self.lib.fake_input(ctypes.byref(Input(**values)))
        self.lib.control_period()
        calls = self.calls
        assert calls[:2] == "wT" and calls[-1] == "t"
        assert calls.count("d") + calls.count("a") + calls.count("o") >= 1  # every period commands the motors
        assert self.status.on == self.lib.fake_armed()  # the two never disagree
        if "d" not in calls or not self.status.on:
            return None
        left, right, battery = ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        sample_us = ctypes.c_int64()
        self.lib.fake_drive(*map(ctypes.byref, (left, right, battery, sample_us)))
        assert left.value == right.value and sample_us.value == values["time_us"]
        assert battery.value == pytest.approx(values["battery_mv"] / 1000)
        return left.value

    def periods(self, n: int, **changes: float) -> None:
        for _ in range(n):
            self.period(**changes)

    @property
    def calls(self) -> str:
        return self.lib.fake_calls().decode()

    @property
    def status(self) -> Status:
        return self.lib.control_status()

    def press_and_release(self, **changes: float) -> None:
        self.periods(BOUNCE, **changes)
        self.periods(HOLD, pressed=True, **changes)
        self.periods(BOUNCE, **changes)

    def arm(self, **changes: float) -> None:
        self.periods(900, **changes)  # 2 s of battery readings, and the gyro offset
        self.press_and_release(**changes)
        assert self.status.on
        assert self.calls == "wTebcat"


@pytest.fixture(scope="module")
def lib(tmp_path_factory: pytest.TempPathFactory, c_compiler: str) -> ctypes.CDLL:
    out = tmp_path_factory.mktemp("task") / ("task.dll" if sys.platform == "win32" else "task.so")
    main = COMPONENTS.parent / "main"
    sources = [main / "control_task.c", main / "laptop.c", *(COMPONENTS / "control").glob("*.c"),
               COMPONENTS / "fusion" / "comp_filter.c", STUBS / "fake_drivers.c", STUBS / "fake_link.c"]  # fmt: skip
    includes = [f"-I{p}" for p in (STUBS, main, *(COMPONENTS / c / "include" for c in ("control", "drivers", "fusion")))]
    subprocess.run([c_compiler, *CFLAGS, *includes, *map(str, sources), "-o", str(out), "-lm"], check=True)
    library = ctypes.CDLL(str(out))
    library.control_setup.restype = library.fake_armed.restype = ctypes.c_bool
    library.fake_reset.argtypes = [ctypes.c_bool]
    library.control_status.restype = Status
    library.fake_calls.restype = library.fake_written.restype = ctypes.c_char_p
    library.fake_type.argtypes = [ctypes.c_char_p]
    library.control_request_gain.argtypes = [ctypes.c_int, ctypes.c_float]
    library.comp_filter_accel_angle.argtypes = [ctypes.c_float, ctypes.c_float]
    library.comp_filter_accel_angle.restype = ctypes.c_float
    return library


@pytest.fixture
def task(lib: ctypes.CDLL) -> Task:
    return Task(lib)


# --- balancing ---


def test_settings_are_the_ones_the_simulation_was_tuned_with(lib: ctypes.CDLL) -> None:
    want = Config(**asdict(CascadeGains()), v_max=P.v_battery, tau_s=DEFAULT_TAU_S, dt=P.dt, rad_per_count=HALF_COUNT,
                  r_wheel=P.r_wheel, speed_window=SPEED_WINDOW)  # fmt: skip
    got = Config.in_dll(lib, "ROBOT_BALANCE_CONFIG")
    assert {n: getattr(got, n) for n, _ in Config._fields_} == {n: getattr(want, n) for n, _ in Config._fields_}


def test_the_task_computes_what_the_python_controller_does(task: Task) -> None:
    rng = np.random.default_rng(9)
    r = simulate(P, CascadeGains(), 8.0, 3.0, seed=9, push_impulse_ns=0.3)
    task.periods(900, gyro_rad_s=0.01)
    offset = task.status.gyro_offset
    assert offset == pytest.approx(0.01, abs=1e-6)
    angles = [task.lib.comp_filter_accel_angle(-math.sin(a), math.cos(a)) for a in r.acc_angle]
    inputs = [dict(gyro_rad_s=float(np.float32(g)), accel_fwd_g=-math.sin(a), accel_up_g=math.cos(a))
              for g, a in zip(r.gyro, r.acc_angle, strict=True)]  # fmt: skip
    left = [encoder_counts(s, P) for s in r.state]
    right = [n + int(d) for n, d in zip(left, rng.integers(0, 2, len(left)), strict=True)]  # half counts matter
    task.periods(HOLD, pressed=True)
    task.periods(BOUNCE, **inputs[0], left=left[0], right=right[0])
    assert task.status.on
    ref = BalanceController(CascadeGains(), P.v_battery, DEFAULT_TAU_S, P.dt, HALF_COUNT, P.r_wheel, angles[0],
                            left[0] + right[0])  # fmt: skip
    for x, angle, n, m in zip(inputs, angles, left, right, strict=True):
        gyro = float(np.float32(x["gyro_rad_s"]) - np.float32(offset))
        assert task.period(**x, left=n, right=m) == ref.step(gyro, angle, n + m)


def ride(task: Task, p: RobotParams, theta0_deg: float, push: float, seconds: float) -> State:
    """Rests, arms with the robot held at theta0, then lets go of it: the C code balances the simulated robot."""
    rng = np.random.default_rng(11)
    task.periods(900)
    for rate in rng.normal(p.gyro_bias_rad_s, math.radians(0.06), 2 * HOLD):
        task.period(gyro_rad_s=rate, accel_fwd_g=0.9, accel_up_g=0.3)  # lying against something
    state, volts = np.array([0.0, 0.0, math.radians(theta0_deg), 0.0]), 0.0

    def sensors(**more: float) -> dict:
        _, x_ddot, _, theta_ddot = derivative(state, volts, p)
        imu = read_imu(state, x_ddot, theta_ddot, p, rng)
        counts = encoder_counts(state, p)
        return dict(imu_ok=imu.gyro_ok, accel_fwd_g=imu.accel_fwd_g, accel_up_g=imu.accel_up_g,
                    gyro_rad_s=imu.gyro_rad_s, left=counts, right=counts) | more  # fmt: skip

    task.periods(HOLD, pressed=True)
    for _ in range(BOUNCE):
        task.period(**sensors())
    assert task.status.on, task.status.reason
    for k in range(round(seconds / p.dt)):
        if k == round(1.0 / p.dt) and push:
            state = apply_push(state, push, p)
        command = task.period(**sensors())
        for _ in range(SUBSTEPS):
            state = rk4_step(state, volts, p.dt / SUBSTEPS, p)
        volts = command or 0.0  # off is modelled as 0 V
    return state


@pytest.mark.parametrize(("theta0", "push"), [(0.0, 0.3), (0.0, -0.3), (8.0, 0.0), (-8.0, 0.0)])
def test_the_task_balances_the_simulated_robot(task: Task, theta0: float, push: float) -> None:
    """With 3 deg/s of gyro offset, which it has to find and take off."""
    state = ride(task, replace(P, gyro_bias_rad_s=math.radians(3)), theta0, push, 6.0)
    assert task.status.on
    assert abs(math.degrees(state[2])) < 2
    assert task.status.gyro_offset == pytest.approx(math.radians(3), abs=math.radians(0.02))


def test_a_fall_turns_the_motors_off(task: Task) -> None:
    ride(task, P, 0.0, 2.0, 2.0)
    assert not task.status.on and task.status.reason in (BALANCE, IMU)


# --- arming ---


def test_stays_off_until_the_button(task: Task) -> None:
    task.periods(3000)
    assert task.status.reason == NOT_YET and task.status.events == 0
    task.press_and_release()
    assert task.status.on and task.status.events == 1


def test_arms_on_letting_go_after_a_full_second_only(task: Task) -> None:
    task.periods(900)
    for _ in range(5):
        task.periods(HOLD - 1, pressed=True)
        task.periods(BOUNCE)
        assert not task.status.on
    task.periods(HOLD + 500, pressed=True)
    task.periods(BOUNCE - 1)
    task.period(pressed=True)
    task.periods(BOUNCE - 1)
    assert not task.status.on  # could still be a bouncing contact, with the hand on the robot
    task.period()
    assert task.status.on


def test_a_button_stuck_down_never_arms(task: Task) -> None:
    task.periods(3000, pressed=True)
    task.periods(BOUNCE)
    assert not task.status.on and task.status.events == 0


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"counts_ok": False}, ENCODERS),
        ({"battery_mv": 9999}, BATTERY),
        ({"battery_mv": 0}, BATTERY),
        ({"battery_mv": 13001}, BATTERY),
        ({"gyro_rad_s": math.radians(6)}, NO_OFFSET),
        ({"accel_fwd_g": math.sin(math.radians(11)), "accel_up_g": math.cos(math.radians(11))}, NOT_UPRIGHT),
        ({"accel_fwd_g": -0.5}, NOT_UPRIGHT),
        ({"accel_up_g": -1.0}, NOT_UPRIGHT),
    ],
)
def test_refuses_to_arm(task: Task, change: dict[str, float], reason: int) -> None:
    task.periods(900, **change)
    task.press_and_release(**change)
    assert not task.status.on and task.status.reason == reason and task.status.events == 1
    assert task.calls == "wTebot"
    if reason != NO_OFFSET:
        task.periods(900)
        task.period()
        assert not task.status.on  # the old press doesn't count once the problem is gone
        task.press_and_release()
        assert task.status.on


def test_the_gyro_offset_is_not_measured_with_a_hand_on_the_button(task: Task) -> None:
    task.periods(900, gyro_rad_s=0.01)
    task.periods(900, gyro_rad_s=0.02, pressed=True)
    assert task.status.gyro_offset == pytest.approx(0.01, abs=1e-6)


@pytest.mark.parametrize("change", [{"pressed": True}, {"missed": 1}, {"imu_ok": False}])
def test_the_gyro_offset_needs_one_whole_second(task: Task, change: dict[str, float]) -> None:
    task.periods(415)
    task.period(**change)
    task.periods(415)
    assert not task.status.gyro_offset_known
    task.period()
    assert task.status.gyro_offset_known


def test_losing_the_pack_while_on_usb_takes_a_new_press(task: Task) -> None:
    task.arm()
    assert task.period() is not None
    assert task.period(battery_mv=0) is None
    assert task.status.reason == BATTERY
    task.periods(2000)
    assert not task.status.on
    task.press_and_release()
    assert task.status.on


# --- stopping ---


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"imu_ok": False}, IMU),
        ({"missed": 1}, MISSED),
        ({"counts_ok": False}, ENCODERS),
        ({"battery_mv": 7499}, BATTERY),
        ({"battery_mv": 13001}, BATTERY),
        ({"left": 60, "right": 0}, WHEELS_APART),
        ({"left": 30000, "right": 30000}, BALANCE),
        ({"gyro_rad_s": math.nan}, BALANCE),
        ({"accel_fwd_g": math.nan}, BALANCE),
    ],
)
def test_every_fault_stops_in_the_same_period_and_latches(task: Task, change: dict[str, float], reason: int) -> None:
    task.arm()
    assert task.period() is not None
    assert task.period(**change) is None
    assert task.status.reason == reason and task.status.events == 2
    assert task.calls == ("wTot" if reason == IMU else "wTebot")
    if reason == IMU:
        assert task.status.battery_mv == 11000  # the last one read
    task.periods(1000)
    assert not task.status.on and task.status.reason == reason and task.status.events == 2


def test_a_low_mean_stops_it(task: Task) -> None:
    task.arm()
    running = [task.period(battery_mv=8900) is not None for _ in range(900)]
    assert task.status.reason == BATTERY
    assert 780 < sum(running) < 800  # from a mean of 11.0 V


@pytest.mark.parametrize("wheel", ["left", "right"])
def test_a_wheel_held_still_stops_it(task: Task, wheel: str) -> None:
    """Leaning, so that the voltage builds up, with the other wheel turning slowly."""
    lean = dict(accel_fwd_g=-math.sin(math.radians(9)), accel_up_g=math.cos(math.radians(9)))
    task.arm(**lean)
    other = {"left": "right", "right": "left"}[wheel]
    for n in range(1, 400):
        if task.period(**lean, **{other: n}) is None:
            break
    assert task.status.reason == STALL
    assert n < 230
    task.press_and_release(**lean)
    assert task.status.on
    assert all(task.period(**lean) is not None for _ in range(150))  # the next run gets its own half second


def in_the_air(task: Task, tilts_deg: list[float], seconds: float) -> list[float]:
    """Held in the hands at each tilt in turn, with the wheels free. Returns the last voltage at each tilt."""
    speed = angle = volts = 0.0
    last = []
    for tilt in map(math.radians, tilts_deg):
        for _ in range(round(seconds / P.dt)):
            n = math.floor(angle / (2 * math.pi) * P.encoder_counts_per_rev)
            volts = task.period(accel_fwd_g=-math.sin(tilt), accel_up_g=math.cos(tilt), left=n, right=n) or 0.0
            torque = motor_torque(effective_voltage(volts, P), speed * P.r_wheel, 0.0, P)
            speed += torque / (P.j_rotor + P.j_wheels) * P.dt
            angle += speed * P.dt
        last.append(volts)
    return last


@pytest.mark.parametrize("tilt", [1.0, -1.0, 5.0])
def test_wheels_racing_off_the_ground_are_stopped(task: Task, tilt: float) -> None:
    """The controller alone never slows them down again, even upright."""
    task.arm()
    in_the_air(task, [tilt, 0.0], 3.0)
    assert not task.status.on and task.status.reason == RUNAWAY


def test_the_gains_for_the_first_test_in_the_air_follow_the_tilt(task: Task) -> None:
    """Bring-up test H1: with these the wheels turn the way the robot leans, and stop when it is upright."""
    for gain, value in ((0, 30.0), (1, 0.0), (3, 0.0), (4, 0.0)):  # angle_kp, angle_ki, speed_kp, speed_ki
        task.lib.control_request_gain(gain, value)
        task.period()
    task.arm()
    forward, upright, backward, again = in_the_air(task, [5.0, 0.0, -5.0, 0.0], 4.0)
    assert task.status.on
    assert 1.5 < forward < 4 and -4 < backward < -1.5
    assert abs(upright) < 0.1 and abs(again) < 0.1


def test_a_press_stops_it_and_letting_go_does_not_arm_it(task: Task) -> None:
    task.arm()
    task.periods(BOUNCE - 1, pressed=True)
    assert task.status.on  # could still be a bouncing contact
    task.period(pressed=True)
    assert not task.status.on and task.status.reason == BUTTON
    task.periods(2 * HOLD, pressed=True)
    task.periods(BOUNCE)
    assert not task.status.on


def test_a_press_meant_to_stop_it_does_not_arm_it_after_a_fault(task: Task) -> None:
    task.arm()
    task.periods(3, pressed=True)
    task.period(pressed=True, missed=1)
    task.periods(HOLD * 2, pressed=True)
    task.periods(BOUNCE)
    assert not task.status.on
    task.periods(HOLD // 2, pressed=True)  # or a moment later
    task.periods(BOUNCE)
    assert not task.status.on and task.status.reason == MISSED


def test_the_motor_driver_has_the_last_word(task: Task) -> None:
    task.periods(900)
    task.lib.fake_refuse(True, False)
    task.press_and_release()
    assert task.calls == "wTebcaot" and not task.status.on and task.status.reason == MOTORS
    task.lib.fake_refuse(False, False)
    task.press_and_release()
    assert task.period() is not None
    assert task.calls == FULL
    task.lib.fake_refuse(False, True)
    assert task.period() is None
    assert task.calls == "wTebdot" and task.status.reason == MOTORS
    task.lib.fake_refuse(False, False)
    task.periods(1000)
    assert not task.status.on


def test_each_run_starts_fresh(task: Task) -> None:
    task.arm()
    first = [task.period(gyro_rad_s=0.1, left=n, right=n) for n in range(100)]
    assert task.period(left=99, right=60) is not None
    assert task.status.wheels_apart == 39
    task.period(missed=1)
    task.press_and_release(left=5000, right=7000)
    assert task.status.on and task.status.wheels_apart == 0
    assert [task.period(gyro_rad_s=0.1, left=5000 + n, right=7000 + n) for n in range(100)] == first


def test_runs_on_its_own_core_above_everything_else(lib: ctypes.CDLL) -> None:
    core, priority, stack = ctypes.c_int(), ctypes.c_int(), ctypes.c_int()
    lib.control_start()
    lib.fake_task(*map(ctypes.byref, (core, priority, stack)))
    assert (core.value, priority.value, stack.value) == (1, 23, 4096)  # 24 is for ESP-IDF's own tasks


def test_setup_fails_without_an_imu(lib: ctypes.CDLL) -> None:
    lib.fake_reset(False)
    assert not lib.control_setup()
