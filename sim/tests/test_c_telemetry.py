"""The serial link: the ring of records, the typed commands, and what laptop.c makes of them, up to the CSV file."""

from __future__ import annotations

import ctypes
import math
import re
import sys
import threading
from pathlib import Path

import pytest
from conftest import COMPONENTS
from test_c_control_task import BUTTON, IMU, LAPTOP, MISSED, NOT_UPRIGHT, Task, lib  # noqa: F401  (lib is a fixture)

from daruma import telemetry

GAINS = telemetry.GAINS
TUNED = (100.0, 380.0, 5.3, 0.41, 0.13)


class Record(ctypes.Structure):
    _fields_ = [("time_us", ctypes.c_int64), ("on", ctypes.c_bool), ("reason", ctypes.c_uint8),
                *((n, ctypes.c_float) for n in ("tilt", "lean_ref", "accel_angle", "gyro", "speed", "volts")),
                ("left", ctypes.c_int32), ("right", ctypes.c_int32), ("battery_mv", ctypes.c_uint32),
                ("accel_old", ctypes.c_bool), ("missed", ctypes.c_uint32), ("work_us", ctypes.c_uint32)]  # fmt: skip


RECORDS = 128


class Ring(ctypes.Structure):
    _fields_ = [("records", Record * RECORDS), ("put", ctypes.c_uint32), ("got", ctypes.c_uint32),
                ("lost", ctypes.c_uint32)]  # fmt: skip


class Group(ctypes.Structure):
    _fields_ = [("last", Record), *((n, ctypes.c_uint32) for n in ("periods", "old_accel", "missed", "work_us"))]


class Command(ctypes.Structure):
    _fields_ = [("kind", ctypes.c_int), ("gain", ctypes.c_int), ("value", ctypes.c_float)]


class Line(ctypes.Structure):
    _fields_ = [("text", ctypes.c_char * 48), ("length", ctypes.c_size_t), ("too_long", ctypes.c_bool),
                ("done", ctypes.c_bool)]  # fmt: skip


UNKNOWN, STOP, SHOW, SET, LOG_ALL, LOG_RUNS, HELP = range(7)


@pytest.fixture(scope="module")
def clib(build_c_lib) -> ctypes.CDLL:
    names = [f"control/{p.name}" for p in (COMPONENTS / "control").glob("*.c")]
    library = build_c_lib("daruma_telemetry", [*names, "fusion/comp_filter.c"])
    library.telemetry_put.restype = library.telemetry_line.restype = None
    library.telemetry_get.restype = library.telemetry_add.restype = ctypes.c_bool
    library.telemetry_line.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_size_t]
    library.command_parse.argtypes = [ctypes.c_char_p]
    library.command_parse.restype = Command
    library.command_line_add.argtypes = [ctypes.c_void_p, ctypes.c_char]
    library.command_line_add.restype = ctypes.c_bool
    return library


# --- the ring ---


def test_the_ring_hands_out_in_order_and_drops_the_newest_when_full(clib: ctypes.CDLL) -> None:
    ring, out = Ring(), Record()
    ring.put = ring.got = 2**32 - 5  # the counters wrap after 4 months
    for n in range(RECORDS + 10):
        clib.telemetry_put(ctypes.byref(ring), ctypes.byref(Record(time_us=n)))
    assert ring.lost == 10
    got = []
    while clib.telemetry_get(ctypes.byref(ring), ctypes.byref(out)):
        got.append(out.time_us)
    assert got == list(range(RECORDS))
    clib.telemetry_put(ctypes.byref(ring), ctypes.byref(Record(time_us=999)))
    assert clib.telemetry_get(ctypes.byref(ring), ctypes.byref(out)) and out.time_us == 999


def test_the_ring_between_two_threads(clib: ctypes.CDLL) -> None:
    """ctypes lets go of Python's lock during each call, so the two really overlap."""
    ring, n, got = Ring(), 30_000, []

    def put() -> None:
        for i in range(n):
            clib.telemetry_put(ctypes.byref(ring), ctypes.byref(Record(time_us=i, left=i, work_us=i)))

    writer = threading.Thread(target=put)
    writer.start()
    out = Record()
    while True:
        done = not writer.is_alive()
        if clib.telemetry_get(ctypes.byref(ring), ctypes.byref(out)):
            assert out.time_us == out.left == out.work_us
            got.append(out.time_us)
        elif done:
            break
    assert got == sorted(set(got)) and len(got) + ring.lost == n


# --- the lines ---


def add(clib: ctypes.CDLL, group: Group, **values: float) -> bool:
    return clib.telemetry_add(ctypes.byref(group), ctypes.byref(Record(**values)))


def line(clib: ctypes.CDLL, group: Group, lost: int = 0) -> str:
    out = ctypes.create_string_buffer(256)
    clib.telemetry_line(ctypes.byref(group), lost, out, len(out))
    return out.value.decode()


def test_a_line_has_the_last_values_and_the_totals_of_eight_periods(clib: ctypes.CDLL) -> None:
    g = Group()
    due = [add(clib, g, time_us=n, tilt=n / 8, left=-n, accel_old=n in (2, 3), missed=int(n == 4), work_us=500 - 10 * n)
           for n in range(8)]  # fmt: skip
    assert due == [False] * 7 + [True]
    (row,), damaged = telemetry.parse(line(clib, g, 5))
    assert damaged == 0
    want = dict(time_us=7, periods=8, tilt_rad=0.875, left=-7, old_accel=2, missed=1, work_us=500, lost=5)
    assert {k: row[k] for k in want} == want
    add(clib, g, time_us=8)
    (row,), _ = telemetry.parse(line(clib, g))
    assert (row["periods"], row["old_accel"], row["missed"], row["work_us"]) == (1, 0, 0, 0)


def test_a_line_is_due_at_once_when_the_motors_switch(clib: ctypes.CDLL) -> None:
    g = Group()
    assert [add(clib, g, on=on) for on in (False, True, True, False, False)] == [False, True, False, True, False]


def test_the_longest_line_fits(clib: ctypes.CDLL) -> None:
    g, worst = Group(), -1.2345e-30
    floats = dict.fromkeys(("tilt", "lean_ref", "accel_angle", "gyro", "speed", "volts"), worst)
    add(clib, g, time_us=-(2**63), on=True, reason=255, left=-(2**31), right=-(2**31), battery_mv=2**32 - 1,
        missed=2**32 - 1, work_us=2**32 - 1, **floats)  # fmt: skip
    text = line(clib, g, 2**32 - 1)
    assert len(text) < 255
    assert telemetry.parse(text)[1] == 0


def test_the_columns_are_the_ones_the_script_reads() -> None:
    header = (COMPONENTS / "control" / "include" / "telemetry.h").read_text(encoding="utf-8")
    definition = header[header.index("#define TELEMETRY_COLUMNS") : header.index("/* The records that go into")]
    assert tuple("".join(re.findall(r'"([^"]*)"', definition)).split(",")) == telemetry.COLUMNS


# --- commands ---


@pytest.mark.parametrize(
    ("text", "kind"),
    [("stop", STOP), (" stop ", STOP), ("show", SHOW), ("log all", LOG_ALL), ("log  runs", LOG_RUNS), ("help", HELP),
     ("", UNKNOWN), ("STOP", STOP), ("stop!", STOP), ("stop now", STOP), ("set angle_kp 9stop", STOP),
     ("xststop", STOP), ("x" * 100 + "stop", STOP), ("st op", UNKNOWN), ("sto", UNKNOWN), ("log", UNKNOWN),
     ("arm", UNKNOWN), ("start", UNKNOWN),
     ("x" * 60, UNKNOWN), ("set angle_kp 1 2", UNKNOWN)],
)  # fmt: skip
def test_commands(clib: ctypes.CDLL, text: str, kind: int) -> None:
    assert clib.command_parse(text.encode()).kind == kind


@pytest.mark.parametrize("gain", range(5))
def test_set(clib: ctypes.CDLL, gain: int) -> None:
    c = clib.command_parse(f"set {GAINS[gain]} 5.25".encode())
    assert (c.kind, c.gain, c.value) == (SET, gain, 5.25)


@pytest.mark.parametrize("number", ["-5", "+5", "5,3", "5.3.1", "1e3", "nan", "inf", "0x10", ".", "5x", ""])
def test_set_refuses_a_number_that_is_not_plain(clib: ctypes.CDLL, number: str) -> None:
    assert clib.command_parse(f"set angle_kp {number}".encode()).kind == UNKNOWN


def typed(clib: ctypes.CDLL, text: str) -> list[str]:
    entry, lines = Line(), []
    for c in text:
        if clib.command_line_add(ctypes.byref(entry), c.encode()):
            lines.append(entry.text.decode())
    return lines


def test_typing(clib: ctypes.CDLL) -> None:
    assert typed(clib, "stop\r\n\r\nshow\n") == ["stop", "show"]
    assert typed(clib, "\0stop\r\0\x1bsh\0ow\r") == ["stop", "show"]
    assert typed(clib, "shp\b\x7fhow\r") == ["show"]
    assert typed(clib, "\b\bshow\r") == ["show"]
    assert typed(clib, "a" * 60 + "\b" * 60 + "\r") == ["?"]
    assert typed(clib, "a" * 47 + "\r") == ["a" * 47]
    assert typed(clib, "a" * 48 + "\rshow\r") == ["?", "show"]
    assert typed(clib, "a" * 48 + " " * 40 + "show\r") == ["?"]  # not its last part either
    assert typed(clib, "a" * 300 + "stop\r") == ["stop"]


# --- the control task and the laptop together ---


class Robot(Task):
    """The control task with laptop_period after every fourth period, about 10 ms."""

    def __init__(self, library: ctypes.CDLL) -> None:
        super().__init__(library)
        self.n, self.text = 0, ""
        library.fake_type(b"")
        library.laptop_period()
        library.fake_written()

    def period(self, **changes: float) -> float | None:
        volts = super().period(**changes)
        self.n += 1
        if self.n % 4 == 0:
            self.lib.laptop_period()
        return volts

    def type(self, text: str) -> str:
        """What the robot answers within 20 ms, without the telemetry."""
        self.text += self.lib.fake_written().decode()
        self.lib.fake_type(f"{text}\r".encode())
        self.periods(8)
        new = self.lib.fake_written().decode()
        self.text += new
        return "\n".join(x for x in new.splitlines() if x[:2] not in ("T,", "C,"))

    def log(self) -> str:
        self.text += self.lib.fake_written().decode()
        return self.text

    @property
    def gains(self) -> tuple[float, ...]:
        return tuple(round(g, 5) for g in self.status.gains)


@pytest.fixture
def robot(lib: ctypes.CDLL) -> Robot:  # noqa: F811
    r = Robot(lib)
    r.type("log runs")
    r.periods(300)  # past what the test before this one left behind
    r.log()
    r.text = ""
    return r


def test_a_gain_changes_with_the_motors_off_and_is_used_in_the_next_run(robot: Robot) -> None:
    assert robot.gains == TUNED
    robot.arm()
    tilted = dict(accel_fwd_g=-math.sin(0.02), accel_up_g=math.cos(0.02))
    robot.period()
    before = [robot.period(**tilted) for _ in range(3)]
    robot.period(missed=1)
    assert robot.type("set angle_kp 50").endswith("angle_kp is now 50")
    assert robot.gains == (50.0, *TUNED[1:])
    robot.arm()
    robot.period()
    after = [robot.period(**tilted) for _ in range(3)]
    assert all(0 < a < 0.7 * b for a, b in zip(after, before, strict=True))


def test_a_gain_does_not_change_while_the_motors_are_on(robot: Robot) -> None:
    robot.arm()
    robot.period()
    assert robot.type("set angle_kp 50").endswith("angle_kp NOT changed, the motors are on. Still 100")
    assert robot.gains == TUNED and robot.status.on
    robot.period(missed=1)
    robot.periods(2000)
    assert robot.gains == TUNED  # and not later either


def test_a_gain_the_controller_cannot_use_is_refused(robot: Robot) -> None:
    robot.type("set angle_kd 4")
    assert "angle_kp NOT changed, that value can't be used. Still 100" in robot.type("set angle_kp 0")
    assert robot.gains == (100.0, 380.0, 4.0, 0.41, 0.13)


def test_stop(robot: Robot) -> None:
    robot.arm()
    robot.period()
    assert robot.type("stop").startswith("Stop sent")
    assert not robot.status.on and robot.status.reason == LAPTOP
    assert "Motors off (stopped from the laptop)" in robot.log()
    robot.periods(2000)
    assert not robot.status.on
    robot.press_and_release()
    assert robot.status.on


def test_stop_works_after_forgotten_characters(robot: Robot) -> None:
    robot.lib.fake_type(b"set angle_kp 9")
    robot.periods(8)
    robot.arm()
    assert "Stop sent" in robot.type("stop")
    assert not robot.status.on and robot.gains == TUNED


def test_stop_after_the_run_keeps_the_real_reason(robot: Robot) -> None:
    robot.arm()
    robot.period(missed=1)
    robot.type("stop")
    assert robot.status.reason == MISSED and robot.status.events == 2


def test_an_imu_failure_repeats_the_last_values(robot: Robot) -> None:
    """Zeros would look like a robot standing upright."""
    robot.arm()
    robot.periods(40, left=77, right=88, gyro_rad_s=0.2)
    robot.period(imu_ok=False)
    robot.periods(8)
    rows, _ = telemetry.parse(robot.log())
    assert rows[-1]["on"] == 0
    (stop,) = [b for a, b in zip(rows, rows[1:], strict=False) if a["on"] and not b["on"]]
    assert stop["reason"] == IMU and stop["missed"] == 1 and stop["volts"] == 0
    assert (stop["left"], stop["right"]) == (77, 88)
    assert stop["gyro_rad_s"] == pytest.approx(0.2) and stop["tilt_rad"] != 0


def test_stop_also_ends_a_press_that_was_about_to_arm(robot: Robot) -> None:
    robot.periods(900)
    robot.periods(416, pressed=True)
    robot.lib.control_request_stop()
    robot.period(pressed=True)
    robot.periods(600, pressed=True)
    robot.periods(20)
    assert not robot.status.on


def test_a_stop_is_not_lost_when_the_imu_fails_in_the_same_period(robot: Robot) -> None:
    robot.arm()
    robot.lib.control_request_stop()
    assert robot.period(imu_ok=False) is None
    robot.periods(1000)
    assert not robot.status.on


@pytest.mark.parametrize("text", ["arm", "set angle_kp", "go", "log everything"])
def test_anything_else_changes_nothing(robot: Robot, text: str) -> None:
    robot.periods(900)
    assert "Not a command" in robot.type(text)
    robot.periods(900)
    assert not robot.status.on and robot.gains == TUNED


def test_show(robot: Robot) -> None:
    robot.periods(900)
    answer = robot.type("show")
    assert "G,angle_kp=100,angle_ki=380,angle_kd=5.3,speed_kp=0.41,speed_ki=0.13" in answer
    assert "Motors off, battery 11000 mV, control task running, 1234 bytes of its stack never used" in answer


def test_typing_shows_up_but_never_inside_a_line(robot: Robot) -> None:
    robot.lib.fake_type(b"sho")
    robot.periods(8)
    robot.arm()  # the telemetry starts in the middle of the word
    robot.periods(50)
    robot.type("w")
    log = robot.log()
    assert log.startswith("sho\n")
    assert telemetry.parse(log)[1] == 0
    assert "control task running" in log


def test_a_whole_session_becomes_rows_with_runs_and_gains(robot: Robot) -> None:
    robot.arm()
    robot.periods(800, gyro_rad_s=0.01, left=3, right=5)
    robot.period(missed=1, pressed=True)
    robot.periods(600)
    robot.type("set speed_ki 0.2")
    robot.press_and_release()
    robot.periods(200)
    robot.periods(12, pressed=True)
    robot.periods(900)
    rows, damaged = telemetry.parse(robot.log())
    assert damaged == 0
    assert all(r["lost"] == rows[0]["lost"] for r in rows)
    assert {r["run"] for r in rows} == {1, 2}
    for run, ki, length, reason in ((1, 0.13, 800, 3), (2, 0.2, 212, BUTTON)):
        mine = [r for r in rows if r["run"] == run]
        assert {r["speed_ki"] for r in mine} == {ki}
        on = [r for r in mine if r["on"]]
        assert abs(sum(r["periods"] for r in on) - length) <= 8
        assert mine[len(on)]["reason"] == reason  # the stop has its own line
        assert 20 <= len(mine) - len(on) <= 27  # half a second of the fall
        assert all(b["time_us"] - a["time_us"] == 2404 * b["periods"] for a, b in zip(mine, mine[1:], strict=False))
    moving = rows[50]
    assert moving["gyro_rad_s"] == pytest.approx(0.01) and (moving["left"], moving["right"]) == (3, 5)
    assert moving["volts"] != 0 and moving["tilt_rad"] != 0 and moving["work_us"] == 400
    assert rows[50]["speed_m_s"] != 0 and rows[50]["lean_ref_rad"] != 0


def test_log_all_also_sends_with_the_motors_off(robot: Robot) -> None:
    robot.periods(800)
    assert telemetry.parse(robot.log()) == ([], 0)
    robot.type("log all")
    robot.periods(800, accel_fwd_g=-0.5)
    rows, _ = telemetry.parse(robot.log())
    assert len(rows) >= 100
    assert rows[-1]["tilt_rad"] == rows[-1]["accel_angle_rad"] == pytest.approx(math.atan2(0.5, 1), abs=1e-4)
    assert rows[-1]["volts"] == rows[-1]["speed_m_s"] == 0


def test_says_why_it_did_not_arm(robot: Robot) -> None:
    robot.periods(900, accel_fwd_g=-0.5)
    robot.press_and_release(accel_fwd_g=-0.5)
    robot.periods(8)
    assert robot.status.reason == NOT_UPRIGHT
    assert "Motors off (can't arm: not upright)" in robot.log()


def test_says_so_when_there_is_no_control_task(robot: Robot) -> None:
    robot.lib.fake_type(b"set angle_kp 50\r")
    for _ in range(12):
        robot.lib.laptop_period()  # no control periods in between
    assert "No answer from the control task" in robot.log()
    robot.period()


# --- the script ---

LINE = "T,1000,8,1,0,0.1,0,0.1,0,0,1.5,1,2,11000,0,0,400,0"


@pytest.mark.parametrize("encoding", ["utf-8", "utf-8-sig", "utf-16"])
def test_the_script_writes_a_csv(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys, encoding: str) -> None:
    log = tmp_path / "run.log"
    text = f"I (300) daruma: Encoders ready\r\n\x1b[0;32m{LINE}\x1b[0m\r\nT,1000,8,1\r\n{LINE[:-6]}x00,0\r\n"
    log.write_bytes(text.encode(encoding))
    monkeypatch.setattr(sys, "argv", ["telemetry", str(log)])
    telemetry.main()
    header, row = (tmp_path / "run.csv").read_text(encoding="utf-8").splitlines()
    assert header.split(",") == ["run", *telemetry.COLUMNS, *GAINS]
    assert row.startswith("1,1000,8,1,0,0.1,")
    assert "1 rows, 1 runs, 2 damaged lines" in capsys.readouterr().out


def test_the_script_never_overwrites_the_log(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    log = tmp_path / "run.csv"
    log.write_text(LINE, encoding="utf-8")
    monkeypatch.setattr(sys, "argv", ["telemetry", str(log)])
    with pytest.raises(SystemExit):
        telemetry.main()
    assert log.read_text(encoding="utf-8") == LINE


def test_the_script_refuses_other_columns() -> None:
    with pytest.raises(ValueError, match="other telemetry columns"):
        telemetry.parse("C,time_us,on\n")
