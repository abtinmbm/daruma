"""The firmware's IMU code: the register decoder (imu_regs.c) against the Python one, and the SPI driver (imu.c) on a
fake LSM6DSOX."""

from __future__ import annotations

import ctypes
import math
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from conftest import CFLAGS, COMPONENTS

from daruma.fusion import accel_angle
from daruma.imu import GYRO_MAX_COUNTS, decode_registers
from daruma.params import RobotParams

STUBS = Path(__file__).resolve().parent / "esp_stubs"
PERIOD_US = 2404
READ_US = 34  # 17 bytes at 4 MHz
P = RobotParams()


class Reading(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("accel_fwd_g", "accel_up_g", "gyro_rad_s")] + [("accel_new", ctypes.c_bool)]

    def values(self) -> tuple[float, float, float, bool]:
        return self.accel_fwd_g, self.accel_up_g, self.gyro_rad_s, self.accel_new


class Sample(ctypes.Structure):
    _fields_ = [("reading", Reading), ("time_us", ctypes.c_int64), ("missed", ctypes.c_uint32)]


def axes(gyro: tuple[int, int, int] = (0, 0, 0), accel: tuple[int, int, int] = (0, 0, 8197)) -> bytes:
    return struct.pack("<6h", *gyro, *accel)


def registers(status: int = 0x03, **counts: tuple[int, int, int]) -> bytes:
    return bytes([status, 0, 0x34, 0x12]) + axes(**counts)


# --- decoder ---


@pytest.fixture(scope="module")
def decode(build_c_lib):
    lib = build_c_lib("daruma_imu_regs", ["fusion/imu_regs.c"])
    lib.imu_regs_decode.restype = ctypes.c_bool

    def run(regs: bytes) -> tuple[float, float, float, bool] | None:
        r = Reading(7.0, 8.0, 9.0, False)
        if lib.imu_regs_decode(regs, ctypes.byref(r)):
            return r.values()
        assert r.values() == (7.0, 8.0, 9.0, False)  # untouched when refused
        return None

    return run


def test_decoder_matches_python_bit_for_bit(decode) -> None:
    rng = np.random.default_rng(3)
    refused = 0
    for _ in range(5000):
        regs = bytes([rng.integers(0, 10)]) + rng.bytes(15)
        got = decode(regs)
        assert got == decode_registers(regs)
        refused += got is None
    assert 1000 < refused < 4900


def test_scale_is_the_one_the_simulation_assumes(decode) -> None:
    fwd, up, rate, _ = decode(registers(gyro=(1000, 0, 0), accel=(0, -2000, 8000)))
    assert (fwd, up) == pytest.approx((2000 * P.accel_lsb_g, 8000 * P.accel_lsb_g), rel=1e-6)
    assert rate == pytest.approx(1000 * P.gyro_lsb_rad_s, rel=1e-6)
    assert P.gyro_full_scale_rad_s / P.gyro_lsb_rad_s > GYRO_MAX_COUNTS


@pytest.mark.parametrize("tilt_deg", [-30, 0, 20])
def test_gyro_and_accelerometer_agree_on_forward(decode, tilt_deg: float) -> None:
    """The sensor turning about its own +x axis, worked out in its own axes: the accelerometer angle must change by
    what the gyro says. This checks the two signs against each other, not how the board sits on the robot."""
    a, g, w = math.radians(tilt_deg), 1 / P.accel_lsb_g, 1.0  # gravity in counts; 1 rad/s
    angles = []
    for t in (0.0, 0.1):
        x = a + w * t  # "up" as the sensor sees it turns from +z towards +y when the sensor turns about +x
        regs = registers(gyro=(round(w / P.gyro_lsb_rad_s), 0, 0), accel=(0, round(g * math.sin(x)), round(g * math.cos(x))))
        fwd, up, rate, _ = decode(regs)
        angles.append(accel_angle(fwd, up))
    assert angles[0] == pytest.approx(a, abs=1e-3)
    assert angles[1] - angles[0] == pytest.approx(rate * 0.1, abs=1e-3)


@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("sign", [1, -1])
def test_gyro_at_its_limit_is_refused(decode, axis: int, sign: int) -> None:
    def turning(counts: int) -> bytes:
        gyro = [0, 0, 0]
        gyro[axis] = sign * counts
        return registers(gyro=tuple(gyro))

    assert decode(turning(GYRO_MAX_COUNTS - 1)) is not None
    assert decode(turning(GYRO_MAX_COUNTS)) is None
    assert decode(turning(32767)) is None


def test_accelerometer_at_its_limit_is_accepted(decode) -> None:
    assert decode(registers(accel=(32767, -32768, 32767))) is not None


@pytest.mark.parametrize("status", [0x00, 0x01, 0x05, 0x0B, 0xFF])
def test_no_new_gyro_value_or_an_impossible_status_is_refused(decode, status: int) -> None:
    assert decode(registers(status)) is None


# --- driver ---


class Imu:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        lib.imu_init.restype = lib.imu_wait.restype = ctypes.c_bool
        lib.fake_now.restype = ctypes.c_int64
        lib.fake_advance.argtypes = [ctypes.c_int64]
        lib.fake_interrupt.argtypes = [ctypes.c_bool]
        lib.fake_reset(0)

    def init(self) -> bool:
        self.lib.fake_set_sample(axes())
        return self.lib.imu_init()

    def wait(self) -> Sample | None:
        s = Sample(time_us=-1)
        if self.lib.imu_wait(ctypes.byref(s)):
            return s
        assert s.time_us == -1  # untouched when refused
        return None


@pytest.fixture(scope="module")
def library(tmp_path_factory: pytest.TempPathFactory, c_compiler: str) -> Path:
    out = tmp_path_factory.mktemp("imu") / ("imu.dll" if sys.platform == "win32" else "imu.so")
    drivers, fusion = COMPONENTS / "drivers", COMPONENTS / "fusion"
    sources = [drivers / "imu.c", fusion / "imu_regs.c", STUBS / "fake_lsm6dsox.c"]
    includes = [f"-I{p}" for p in (STUBS, drivers / "include", fusion / "include")]
    subprocess.run([c_compiler, *CFLAGS, *includes, *map(str, sources), "-o", str(out)], check=True)
    return out


@pytest.fixture
def boot(library: Path, tmp_path: Path):
    """Returns a function that gives a freshly started chip (its own copy of the library, with its own state)."""
    count = 0

    def start() -> Imu:
        nonlocal count
        count += 1
        copy = tmp_path / f"{count}{library.suffix}"
        copy.write_bytes(library.read_bytes())
        return Imu(ctypes.CDLL(str(copy)))

    return start


@pytest.fixture
def imu(boot) -> Imu:
    i = boot()
    assert i.init()
    i.lib.imu_wait(ctypes.byref(Sample()))  # whatever came in during setup
    return i


def test_sensor_ends_up_with_the_settings_from_the_datasheet(imu: Imu) -> None:
    assert imu.lib.fake_reg(0x10) == 0x68  # 416 Hz, +-4 g
    assert imu.lib.fake_reg(0x11) == 0x6C  # 416 Hz, +-2000 dps
    assert imu.lib.fake_pull() == 1  # INT1 pulled down: high at power-up would select another interface


def test_every_sample_arrives_once_with_its_own_time(imu: Imu) -> None:
    last = None
    for k in range(50):
        imu.lib.fake_set_sample(axes(gyro=(k, 0, 0), accel=(0, -k, 8197)))
        s = imu.wait()
        assert s is not None and s.missed == 0
        assert s.reading.values() == decode_registers(registers(gyro=(k, 0, 0), accel=(0, -k, 8197)))
        assert s.time_us == imu.lib.fake_now() - READ_US
        assert last is None or s.time_us - last == PERIOD_US
        last = s.time_us
        imu.lib.fake_advance(300)  # the control task works on it


def test_a_late_task_gets_the_newest_sample_and_the_number_it_missed(imu: Imu) -> None:
    assert imu.wait()
    imu.lib.fake_advance(3 * PERIOD_US + 100)
    s = imu.wait()
    assert s is not None and s.missed == 2
    assert s.time_us == imu.lib.fake_now() - 100 - 2 * READ_US  # the last read, and this one
    s = imu.wait()
    assert s is not None and s.missed == 0


def test_a_sample_arriving_during_a_read_is_not_a_fault(boot) -> None:
    """The read then takes the new sample, and leaves a wake-up behind with nothing new to read."""
    i = boot()
    assert i.init()
    assert i.wait()
    missed = set()
    for late in range(PERIOD_US - 60, PERIOD_US + 20):
        samples = [i.wait()]
        i.lib.fake_advance(PERIOD_US - 34 + late)  # back when the next one is due, about a period late
        samples += [i.wait() for _ in range(4)]
        assert all(samples), late
        times = [s.time_us for s in samples]
        assert times == sorted(set(times))
        skipped = sum(s.missed for s in samples[1:])
        assert len(samples) - 1 + skipped == (times[-1] - times[0]) / PERIOD_US  # every sample is accounted for
        missed.add(skipped)
    assert missed == {0, 1}  # the range covers both sides of the moment


@pytest.mark.parametrize("lag", [0, 3, 10, 20, 30, 500, 2400])
def test_accelerometer_may_update_at_any_moment_of_the_read(boot, lag: int) -> None:
    i = boot()
    i.lib.fake_accel_lag(lag)
    assert i.init()
    assert all(i.wait() for _ in range(100))


def test_no_interrupt_times_out_after_two_periods(imu: Imu) -> None:
    assert imu.wait()
    imu.lib.fake_interrupt(False)
    start = imu.lib.fake_now()
    assert imu.wait() is None
    assert imu.lib.fake_now() - start <= 5000
    imu.lib.fake_interrupt(True)
    assert imu.wait()  # a missed pulse doesn't block the next ones


@pytest.mark.parametrize("level", [0x00, 0xFF])
def test_a_loose_data_wire_is_refused(imu: Imu, level: int) -> None:
    """All zeros would otherwise look like a still, upright robot."""
    assert imu.wait()
    imu.lib.fake_wire(level)
    assert imu.wait() is None


def test_a_sensor_that_lost_power_is_refused(imu: Imu) -> None:
    assert imu.wait()
    for reg in (0x0B, 0x0D, 0x10, 0x11):
        imu.lib.fake_set_reg(reg, 0)
    assert imu.wait() is None


def test_gyro_at_its_limit_is_refused_by_the_driver(imu: Imu) -> None:
    imu.lib.fake_set_sample(axes(gyro=(GYRO_MAX_COUNTS, 0, 0)))
    assert imu.wait() is None


def test_accelerometer_may_skip_a_few_samples_but_not_stop(imu: Imu) -> None:
    for _ in range(3):
        imu.lib.fake_old_accel(3)
        assert [imu.wait().reading.accel_new for _ in range(4)] == [False, False, False, True]
    imu.lib.fake_old_accel(10)
    assert [imu.wait() is not None for _ in range(5)] == [True, True, True, False, False]


def test_setup_after_a_restart_of_the_esp32_alone(boot) -> None:
    """The sensor keeps running with its old settings."""
    i = boot()
    i.lib.fake_set_reg(0x11, 0x64)
    i.lib.fake_set_reg(0x19, 0x11)
    assert i.init()
    assert i.lib.fake_reg(0x19) == 0  # reset, not just written over
    assert i.wait()


def test_wrong_sensor_is_refused(boot) -> None:
    i = boot()
    i.lib.fake_set_reg(0x0F, 0x6A)
    assert not i.init()
    assert i.wait() is None


@pytest.mark.parametrize("reg", [0x0B, 0x0D, 0x10, 0x11, 0x12, 0x13, 0x18])
def test_a_setting_that_does_not_take_is_refused(boot, reg: int) -> None:
    i = boot()
    i.lib.fake_stuck_reg(reg)
    assert not i.init()
    assert i.wait() is None


def test_any_failed_setup_step_is_refused(boot) -> None:
    """Except one read while waiting for the reset to finish, which is tried again."""
    survived = []
    for step in range(1, 28):  # 4 setup calls, 3 transfers up to the reset, 7 settings written and read, 3 for INT1
        i = boot()
        i.lib.fake_reset(step)
        if i.init():
            survived.append(step)
        else:
            assert i.wait() is None
    assert survived == [7, 25, 26, 27]  # the last three are past the end
