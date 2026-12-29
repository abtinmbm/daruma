"""The bench program (firmware/bringup) on fake drivers: what each program drives, and everything that stops it."""

from __future__ import annotations

import ctypes
import itertools
import math
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest
from conftest import CFLAGS, COMPONENTS
from test_c_control_task import Input

STUBS = Path(__file__).resolve().parent / "esp_stubs"
PERIOD_US = 2404
HOLD, BOUNCE = 416, 12
OUTPUTS, BURST, SERIES = range(3)


class Program(ctypes.Structure):
    _fields_ = [("kind", ctypes.c_int), ("left", ctypes.c_bool), ("right", ctypes.c_bool), ("volts", ctypes.c_float),
                ("ms", ctypes.c_uint32)]  # fmt: skip


class Bench:
    """bench_period and, about every 10 ms, screen_period."""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib, self.now, self.n = lib, 1_000_000, 0
        self.left = self.right = 0
        lib.fake_reset(True)
        lib.bench_setup()
        self.type("")
        self.periods(900)  # 2 s of battery readings
        lib.fake_written()

    def period(self, **changes: float) -> tuple[float, float] | None:
        self.now += PERIOD_US
        values = dict(imu_ok=True, accel_up_g=1.0, counts_ok=True, battery_mv=11000, time_us=self.now, left=self.left,
                      right=self.right) | changes  # fmt: skip
        self.lib.fake_input(ctypes.byref(Input(**values)))
        self.lib.bench_period()
        calls = self.lib.fake_calls().decode()
        assert calls.count("d") + calls.count("a") + calls.count("o") >= 1  # every period commands the motors
        self.n += 1
        if self.n % 4 == 0:
            self.lib.screen_period()
        if "d" not in calls or not self.on:
            return None
        left, right, battery = ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        sample_us = ctypes.c_int64()
        self.lib.fake_drive(*map(ctypes.byref, (left, right, battery, sample_us)))
        return left.value, right.value

    def periods(self, n: int, **changes: float) -> list[tuple[float, float] | None]:
        return [self.period(**changes) for _ in range(n)]

    def type(self, text: str, end: str = "\r") -> None:
        self.lib.fake_type((text + end).encode())

    def run(self, command: str, wheels: Callable[[float, float], tuple[int, int]] = lambda a, b: (0, 0)) -> list:
        """The voltages and for how many ms, from typing the command to the end."""
        self.type(command)
        driven = []
        for n in itertools.count():
            assert n < 20_000
            volts = self.period()
            if volts is not None:
                driven.append(volts)
                a, b = wheels(*volts)
                self.left, self.right = self.left + a, self.right + b
            elif driven:
                break
            elif n > 20 and not self.on:
                return []
        self.periods(8)
        return [(v, len(list(g)) * PERIOD_US / 1000) for v, g in itertools.groupby(driven)]

    @property
    def on(self) -> bool:
        return self.lib.fake_armed()

    def written(self) -> str:
        return self.lib.fake_written().decode()


@pytest.fixture(scope="module")
def lib(tmp_path_factory: pytest.TempPathFactory, c_compiler: str) -> ctypes.CDLL:
    out = tmp_path_factory.mktemp("bench") / ("bench.dll" if sys.platform == "win32" else "bench.so")
    main = COMPONENTS.parent / "bringup" / "main"
    sources = [*(main / f"{n}.c" for n in ("bench", "bench_task", "screen")), *(COMPONENTS / "control").glob("*.c"),
               COMPONENTS / "fusion" / "comp_filter.c", STUBS / "fake_drivers.c", STUBS / "fake_link.c"]  # fmt: skip
    includes = [f"-I{p}" for p in (STUBS, main, *(COMPONENTS / c / "include" for c in ("control", "drivers", "fusion")))]
    subprocess.run([c_compiler, *CFLAGS, *includes, *map(str, sources), "-o", str(out), "-lm"], check=True)
    library = ctypes.CDLL(str(out))
    library.fake_armed.restype = ctypes.c_bool
    library.fake_calls.restype = library.fake_written.restype = ctypes.c_char_p
    library.fake_type.argtypes = [ctypes.c_char_p]
    library.bench_parse.argtypes = [ctypes.c_char_p, ctypes.c_void_p]
    return library


@pytest.fixture
def bench(lib: ctypes.CDLL) -> Bench:
    return Bench(lib)


def follow(left: float, right: float) -> tuple[int, int]:
    """Wheels that turn the way they are driven."""
    return round(2 * left), round(2 * right)


def check(got: list, want: list[tuple[tuple[float, float], float]]) -> None:
    assert [v for v, _ in got] == [v for v, _ in want]
    assert all(abs(ms - wanted) < 6 for (_, ms), (_, wanted) in zip(got, want, strict=True))


# --- what is driven ---


@pytest.mark.parametrize(
    ("command", "volts"),
    [("burst left 2 300", (2, 0)), ("burst right -1.5 300", (0, -1.5)), ("burst both 6 300", (6, 6))],
)
def test_a_burst_then_a_brake_then_off(bench: Bench, command: str, volts: tuple[float, float]) -> None:
    check(bench.run(command, follow), [(volts, 300), ((0, 0), 300)])
    assert not bench.on
    text = bench.written()
    assert "Motors off: done" in text and "OPPOSITE" not in text and "DIDN'T" not in text
    assert f"really turn {'FORWARD' if sum(volts) > 0 else 'BACKWARD'}?" in text
    assert text.count("same sign") == sum(v != 0 for v in volts)


@pytest.mark.parametrize(("side", "sign"), [("left", -1), ("right", 1)])
def test_outputs_goes_both_ways_at_full_voltage(bench: Bench, side: str, sign: int) -> None:
    def at(v: float) -> tuple[float, float]:
        return (v, 0) if side == "left" else (0, v)

    check(bench.run(f"outputs {side} unplugged"), [(at(13), 8000), ((0, 0), 8000), (at(-13), 8000), ((0, 0), 8000)])
    reads = [line.split("should read ")[1] for line in bench.written().splitlines() if "should read" in line]
    ways = ["+ pack for 8 s", "0 V for 8 s", "- pack for 8 s", "0 V for 8 s"]
    assert reads == (ways if sign > 0 else [ways[2], ways[1], ways[0], ways[3]])


def series_steps() -> list:
    return [((v, v), 300) for volts in (2, 3, 4, 5, 6) for v in (volts, -volts, 0)]


def test_series(bench: Bench) -> None:
    check(bench.run("series", follow), series_steps())


def test_holding_the_button_starts_the_series_on_letting_go(bench: Bench) -> None:
    bench.periods(HOLD - 1, pressed=True)
    assert bench.periods(BOUNCE + 5) == [None] * (BOUNCE + 5) and not bench.on
    bench.periods(HOLD, pressed=True)
    assert not bench.on
    bench.periods(BOUNCE)
    assert bench.on
    driven = [v for v, _ in itertools.groupby(bench.periods(2000)) if v is not None]
    assert driven == [v for v, _ in series_steps()]


@pytest.mark.parametrize("command", ["sensors", "help", "burst left 2 50"])
def test_the_button_starts_nothing_once_a_command_was_typed(bench: Bench, command: str) -> None:
    """Trying the button while the sensors are shown must not start the motors."""
    bench.type(command)
    bench.periods(400)
    for _ in range(2):
        assert not bench.on
        bench.periods(2 * HOLD, pressed=True)
        assert bench.periods(600) == [None] * 600
    if command == "sensors":
        bench.type(command)  # the tests share one screen: stop showing them
        bench.periods(8)


def test_nonsense_on_the_line_leaves_the_button_working(bench: Bench) -> None:
    bench.type("~?")
    bench.periods(20)
    bench.periods(HOLD, pressed=True)
    bench.periods(BOUNCE)
    assert bench.on


def test_a_button_stuck_down_starts_nothing(lib: ctypes.CDLL) -> None:
    lib.fake_reset(True)
    bench = Bench(lib)
    lib.bench_setup()
    bench.periods(2000, pressed=True)
    bench.periods(20)
    assert not bench.on


def test_works_without_an_imu(bench: Bench) -> None:
    bench.lib.fake_reset(False)
    bench.lib.bench_setup()
    bench.periods(900, imu_ok=False)
    check(bench.run("burst both 2 300", follow), [((2, 2), 300), ((0, 0), 300)])


# --- what stops it ---


def start(bench: Bench, command: str) -> None:
    bench.type(command)
    bench.periods(20)
    assert bench.on
    bench.written()


@pytest.mark.parametrize("command", ["burst both 3 1000", "outputs left unplugged", "series"])
@pytest.mark.parametrize(
    ("change", "why"),
    [
        ({"battery_mv": 7499}, "battery"),
        ({"battery_mv": 0}, "battery"),
        ({"battery_mv": 13001}, "battery"),
        ({"counts_ok": False}, "encoders"),
    ],
)
def test_faults_stop_at_once_and_for_good(bench: Bench, command: str, change: dict, why: str) -> None:
    start(bench, command)
    assert bench.period(**change) is None and not bench.on
    assert bench.periods(3000) == [None] * 3000
    assert f"STOPPED: {why}" in bench.written()


@pytest.mark.parametrize("key", ["x", " ", "\r"])
@pytest.mark.parametrize("command", ["burst both 3 1000", "outputs right unplugged", "series"])
def test_any_key_stops_it(bench: Bench, command: str, key: str) -> None:
    start(bench, command)
    bench.type(key, "")
    bench.periods(5)
    assert not bench.on
    bench.periods(8)
    assert "STOPPED by a key" in bench.written()
    check(bench.run("burst left 2 300", follow), [((2, 0), 300), ((0, 0), 300)])  # the key isn't part of it


def test_a_line_feed_after_enter_does_not_stop_it(bench: Bench) -> None:
    bench.type("burst both 3 1000", "\r\n")
    bench.periods(100)
    assert bench.on
    bench.type("", "\n")  # but one typed later does
    bench.periods(8)
    assert not bench.on


def test_does_not_start_with_the_button_down(bench: Bench) -> None:
    bench.period(pressed=True)
    bench.type("series")
    bench.periods(20, pressed=True)
    assert not bench.on
    text = bench.written()
    assert "the button is down" in text and "at the lowest" not in text


def test_the_button_stops_it_and_letting_go_starts_nothing(bench: Bench) -> None:
    start(bench, "series")
    bench.periods(BOUNCE - 1, pressed=True)
    assert bench.on
    bench.period(pressed=True)
    assert not bench.on
    bench.periods(600, pressed=True)
    bench.periods(600)
    assert not bench.on
    assert "STOPPED by the button" in bench.written()


@pytest.mark.parametrize("wheel", ["left", "right"])
@pytest.mark.parametrize("way", [1, -1])
def test_outputs_stops_when_a_motor_is_still_plugged_in(bench: Bench, wheel: str, way: int) -> None:
    start(bench, "outputs left unplugged")
    assert bench.period(**{wheel: 20 * way}) is not None
    assert bench.period(**{wheel: 21 * way}) is None
    bench.periods(8)
    assert "Unplug BOTH motors" in bench.written()


@pytest.mark.parametrize(("driven", "other"), [("left", "right"), ("right", "left")])
def test_a_burst_stops_when_the_other_wheel_moves(bench: Bench, driven: str, other: str) -> None:
    start(bench, f"burst {driven} 3 1000")
    assert bench.period(**{driven: 500, other: -20}) is not None
    assert bench.period(**{driven: 500, other: -21}) is None
    bench.periods(8)
    assert "the OTHER wheel moved" in bench.written()


@pytest.mark.parametrize("command", ["burst both 2 1000", "series"])
@pytest.mark.parametrize("wheel", ["left", "right"])
def test_a_wheel_running_away_from_the_other_stops_it(bench: Bench, command: str, wheel: str) -> None:
    start(bench, command)
    assert bench.period(**{wheel: 80}) is not None
    assert bench.period(**{wheel: 81}) is None
    bench.periods(8)
    assert "much faster than the other" in bench.written()


def test_the_motor_driver_has_the_last_word(bench: Bench) -> None:
    bench.lib.fake_refuse(True, False)
    assert bench.run("burst both 2 300") == []
    bench.lib.fake_refuse(False, False)
    start(bench, "burst both 2 300")
    bench.lib.fake_refuse(False, True)
    assert bench.period() is None and not bench.on
    assert bench.lib.fake_calls().decode().endswith("do")  # off once more, whatever the driver did
    bench.lib.fake_refuse(False, False)
    assert bench.periods(1000) == [None] * 1000
    assert bench.written().count("driver refused") >= 1


@pytest.mark.parametrize("change", [{"battery_mv": 9900}, {"battery_mv": 0}, {"counts_ok": False}])
def test_does_not_start(bench: Bench, change: dict) -> None:
    bench.periods(900, **change)
    bench.type("series")
    bench.periods(40, **change)
    assert not bench.on and "Motors off: STOPPED:" in bench.written()
    bench.periods(HOLD, pressed=True, **change)
    bench.periods(50, **change)
    assert not bench.on
    bench.periods(2000)
    assert not bench.on


# --- what is typed ---


@pytest.mark.parametrize(
    "text",
    ["", "burst", "burst left", "burst left 2", "burst left 6.01 300", "burst left -6.01 300", "burst left 0 300",
     "burst left 2 49", "burst left 2 1001", "burst left 2 -300", "burst left 2,5 300", "burst left nan 300",
     "burst up 2 300", "burst left 2 300 1", "burst left 2 99999999999999999999", "outputs", "outputs left",
     "outputs both unplugged", "outputs left plugged", "series 6", "go", "x" * 60],
)  # fmt: skip
def test_nonsense_starts_nothing(lib: ctypes.CDLL, text: str) -> None:
    program = Program(kind=77)
    assert lib.bench_parse(text.encode(), ctypes.byref(program)) == 0
    assert program.kind == 77


def test_limits_are_included(lib: ctypes.CDLL) -> None:
    program = Program()
    assert lib.bench_parse(b"burst both -6 1000", ctypes.byref(program)) == 1
    assert (program.kind, program.left, program.right, program.volts, program.ms) == (BURST, True, True, -6, 1000)
    assert lib.bench_parse(b" burst  left .5 50 ", ctypes.byref(program)) == 1
    assert (program.left, program.right, program.volts, program.ms) == (True, False, 0.5, 50)


# --- what is shown ---


def test_says_when_a_counter_goes_the_wrong_way_or_a_wheel_does_not_turn(bench: Bench) -> None:
    bench.run("burst left 3 300", lambda a, b: (round(-2 * a), 0))
    assert "OPPOSITE sign" in bench.written()
    bench.run("burst both -3 300", lambda a, b: (round(2 * a), 0))
    text = bench.written()
    assert "Left: -" in text and "same sign" in text and "Right: +0 counts, DIDN'T TURN" in text


def test_the_lowest_battery_voltage_is_shown(bench: Bench) -> None:
    start(bench, "burst both 3 300")
    bench.period(battery_mv=9200)
    bench.periods(400)
    assert "11000 mV now, 9200 mV at the lowest" in bench.written()


def test_sensors(bench: Bench) -> None:
    bench.left, bench.right = 1320, -660
    bench.type("sensors")
    for n in range(1000):
        bench.period(accel_fwd_g=-math.sin(0.1), accel_up_g=math.cos(0.1), gyro_rad_s=0.01 + 0.001 * (n % 2))
    lines = bench.written().splitlines()
    imu = [x for x in lines if x.startswith("IMU:")][-1]
    assert "416.0 Hz" in imu and "tilt +5.7 deg" in imu and "gyro +0.60 deg/s, spread 0.06" in imu
    assert "left +1320 (+1.00 turns), right -660 (-0.50 turns) | battery 11000 mV | button up" in lines[-1]
    bench.type("sensors")
    bench.periods(8)
    bench.written()
    bench.periods(1000)
    assert "IMU" not in bench.written()


def test_sensors_says_when_the_imu_is_silent_or_missing(bench: Bench) -> None:
    bench.type("sensors")
    bench.periods(1000, imu_ok=False)
    assert "NO SAMPLES" in bench.written()
    bench.lib.fake_reset(False)
    bench.lib.bench_setup()
    bench.periods(1000)
    assert "IMU: setup FAILED" in bench.written()
    bench.type("sensors")
    bench.periods(8)
