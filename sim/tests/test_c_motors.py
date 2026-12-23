"""The firmware's motor driver (motors.c) on fake pins, PWM and clock: when it refuses a command, and what the four
driver inputs do while it stops.

Pins are (left IN1, left IN2, right IN1, right IN2), each as the time it is high per PWM period, 0 to 2048.
"""

from __future__ import annotations

import ctypes
import subprocess
import sys
from pathlib import Path

import pytest
from conftest import CFLAGS, COMPONENTS

STUBS = Path(__file__).resolve().parent / "esp_stubs"
PERIOD_US = 2404  # control period, 416 Hz
H = 2048
OFF = (0, 0, 0, 0)
BRAKE = (H, H, H, H)
FULL_FORWARD = (0, H, H, 0)  # the left motor is reversed
ACTION = ctypes.CFUNCTYPE(None)

Pins = tuple[int, int, int, int]


class Motors:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        for name in ("motors_init", "motors_arm", "motors_drive"):
            getattr(lib, name).restype = ctypes.c_bool
        lib.motors_drive.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_int64]
        lib.fake_now.restype = ctypes.c_int64
        lib.fake_advance.argtypes = [ctypes.c_int64]
        lib.fake_log_at.restype = ctypes.c_uint32
        lib.fake_stall_timer.argtypes = [ctypes.c_bool]
        lib.fake_reset(0)

    @property
    def now(self) -> int:
        return self.lib.fake_now()

    def wait(self, us: int) -> None:
        self.lib.fake_advance(us)

    def arm(self) -> bool:
        self.lib.motors_clear_fault()
        return self.lib.motors_arm()

    def drive(self, volts: float = 0.0, *, battery: float = 10.0, sample: int | None = None) -> bool:
        return self.lib.motors_drive(volts, volts, battery, self.now if sample is None else sample)

    def run(self, volts: float, periods: int = 3) -> None:
        """Control periods with a sample taken 300 us before each command."""
        for _ in range(periods):
            self.wait(PERIOD_US)
            assert self.drive(volts, sample=self.now - 300)
        self.wait(100)  # the PWM has loaded it

    def states(self) -> list[Pins]:
        """Every state the pins went through since the log was restarted."""
        n = self.lib.fake_log_size()
        assert 0 < n < 4096
        return [tuple(self.lib.fake_log_at(i, p) for p in range(4)) for i in range(n)]  # type: ignore[misc]

    def pins(self) -> Pins:
        return self.states()[-1]

    def watch(self) -> None:
        self.lib.fake_log_restart()


@pytest.fixture(scope="module")
def library(tmp_path_factory: pytest.TempPathFactory, c_compiler: str) -> Path:
    out = tmp_path_factory.mktemp("motors") / ("motors.dll" if sys.platform == "win32" else "motors.so")
    drivers, control = COMPONENTS / "drivers", COMPONENTS / "control"
    sources = [drivers / "motors.c", control / "motor_pwm.c", STUBS / "fake_motor_pins.c"]
    includes = [f"-I{p}" for p in (STUBS, drivers / "include", control / "include")]
    level = "-DCONFIG_ESP_BROWNOUT_DET_LVL=4"  # from sdkconfig in the real build
    subprocess.run([c_compiler, *CFLAGS, level, *includes, *map(str, sources), "-o", str(out), "-lm"], check=True)
    return out


@pytest.fixture
def boot(library: Path, tmp_path: Path):
    """Returns a function that gives a freshly started chip: the driver's state is inside the library, so each
    one is its own copy."""
    count = 0

    def start() -> Motors:
        nonlocal count
        count += 1
        copy = tmp_path / f"{count}{library.suffix}"
        copy.write_bytes(library.read_bytes())
        return Motors(ctypes.CDLL(str(copy)))

    return start


@pytest.fixture
def motors(boot) -> Motors:
    m = boot()
    assert m.lib.motors_init()
    return m


def assert_latched_off(m: Motors) -> None:
    assert m.pins() == OFF
    assert not m.lib.motors_arm()  # needs motors_clear_fault
    assert not m.drive(5.0)
    m.wait(20_000)
    assert m.pins() == OFF
    assert m.lib.fake_lock_depth() == 0


def test_starts_off_and_drives_only_after_arming(motors: Motors) -> None:
    m = motors
    assert m.states() == [OFF]  # all through motors_init too
    assert [m.lib.fake_pull(i) for i in range(4)] == [1] * 4  # GPIO_PULLDOWN_ONLY
    assert not m.drive(5.0)
    assert not m.lib.motors_arm()
    assert m.arm()
    m.wait(PERIOD_US)
    assert m.states() == [OFF]  # armed, but asleep until the first command
    m.run(5.0)
    assert m.pins() == (H // 2, H, H, H // 2)
    m.run(-12.0)
    assert m.pins() == (H, 0, 0, H)
    m.run(0.0)
    assert m.pins() == BRAKE


def test_each_wheel_gets_its_own_voltage(motors: Motors) -> None:
    m = motors
    assert m.arm()
    for left, right, pins in ((5.0, 0.0, (H // 2, H, H, H)), (0.0, 5.0, (H, H, H, H // 2))):
        for _ in range(3):
            m.wait(PERIOD_US)
            assert m.lib.motors_drive(left, right, 10.0, m.now - 300)
        m.wait(100)
        assert m.pins() == pins


def test_first_command_never_shows_an_old_duty(motors: Motors) -> None:
    """Re-armed and driven as fast as calls allow, the pins must not show the full drive from before the stop."""
    m = motors
    assert m.arm()
    m.run(12.0)
    assert m.pins() == FULL_FORWARD
    m.lib.motors_off()
    m.watch()
    assert m.arm()
    for _ in range(40):
        m.wait(7)
        assert m.drive(0.0)
    m.wait(100)
    assert m.pins() == BRAKE
    assert set(m.states()) == {OFF, BRAKE}


@pytest.mark.parametrize("volts", [0.0, 2.0, -2.0, 12.0, -12.0])
@pytest.mark.parametrize("how", ["off", "bad value", "watchdog", "restart", "crash", "brownout"])
def test_every_stop_takes_all_four_pins_low_at_once(boot, how: str, volts: float) -> None:
    """Wherever a PWM period starts during the stop, no input may be left high on its own: that is full drive."""
    for k in range(20):
        m = boot()
        assert m.lib.motors_init()
        assert m.arm()
        m.run(volts)
        driving = m.pins()
        m.watch()
        m.lib.fake_new_period_at(k)
        match how:
            case "off":
                m.lib.motors_off()
            case "bad value":
                assert not m.drive(float("nan"))
            case "watchdog":
                m.wait(10_000)
            case "restart":
                m.lib.fake_restart()
            case "crash":
                m.lib.__wrap_esp_panic_handler(None)
                assert m.lib.fake_panics() == 1
            case "brownout":
                m.lib.fake_brownout()
        steps = m.lib.fake_steps()
        assert m.states() == [driving, OFF]
        assert_latched_off(m)
        if k > steps:
            break
    assert k > steps >= 1  # tried before every hardware access


@pytest.mark.parametrize("how", ["restart", "crash", "brownout"])
def test_a_crash_after_a_stop_shows_nothing(motors: Motors, how: str) -> None:
    """The PWM still holds the last drive after a stop; taking the pins from it must not let that out."""
    m = motors
    assert m.arm()
    m.run(12.0)
    m.lib.motors_off()
    m.watch()
    m.lib.__wrap_esp_panic_handler(None) if how == "crash" else getattr(m.lib, f"fake_{how}")()
    assert m.states() == [OFF]


@pytest.mark.parametrize("how", ["restart", "crash", "brownout"])
def test_nothing_drives_after_a_crash(motors: Motors, how: str) -> None:
    """The other core may still be running the control task for a moment."""
    m = motors
    assert m.arm()
    m.run(12.0)
    m.lib.__wrap_esp_panic_handler(None) if how == "crash" else getattr(m.lib, f"fake_{how}")()
    m.watch()
    for _ in range(3):
        m.drive(12.0)
        m.wait(PERIOD_US)
    m.lib.motors_off()
    m.arm()
    m.drive(12.0)
    m.wait(PERIOD_US)
    m.drive(12.0)
    assert m.states() == [OFF]


def test_a_restart_cannot_be_interrupted_by_the_control_task(boot) -> None:
    """esp_restart runs the cut in an ordinary task while the control task may still be driving."""
    for k in range(1, 20):
        m = boot()
        assert m.lib.motors_init()
        assert m.arm()
        m.run(12.0)
        m.watch()
        refused = []

        @ACTION
        def control_task(m: Motors = m, refused: list = refused) -> None:
            if m.lib.fake_lock_depth() == 0:  # otherwise it would be waiting for the lock
                refused.append(not m.drive(12.0))

        m.lib.fake_before_step(k, control_task)
        m.lib.fake_restart()
        steps = m.lib.fake_steps()
        refused.append(not m.drive(12.0))
        m.wait(100)
        assert all(refused)
        assert m.states() == [FULL_FORWARD, OFF]
        if k > steps:
            break
    assert k > steps >= 7


@pytest.mark.parametrize("how", ["crash", "brownout"])
def test_a_crash_during_a_command_ends_with_the_pins_low(boot, how: str) -> None:
    """The other core can crash anywhere in motors_drive, lock or not."""
    for k in range(1, 20):
        m = boot()
        assert m.lib.motors_init()
        assert m.arm()
        m.run(12.0)
        cut = ACTION(lambda m=m: m.lib.__wrap_esp_panic_handler(None) if how == "crash" else m.lib.fake_brownout())
        m.lib.fake_before_step(k, cut)
        m.drive(-12.0)
        steps = m.lib.fake_steps()
        if k > steps:
            break
        m.watch()
        for _ in range(3):
            m.wait(PERIOD_US)
            m.drive(12.0)
        assert m.states() == [OFF]
    assert k > 9  # 8 PWM writes and the output enable


def test_pins_can_only_go_high_under_the_lock(motors: Motors) -> None:
    m = motors
    m.lib.fake_unlocked_writes()  # motors_init runs before any other task uses the motors
    assert m.arm()
    m.run(5.0)
    m.lib.motors_off()
    assert m.arm()
    m.run(-5.0)
    m.wait(20_000)
    assert m.lib.fake_unlocked_writes() == 0
    assert m.lib.fake_lock_depth() == 0


def test_watchdog_stops_within_10_ms(motors: Motors) -> None:
    m = motors
    for phase in range(0, 1000, 90):  # against the watchdog's own 1 ms tick
        assert m.arm()
        m.run(12.0)
        m.wait(phase)
        m.wait(50)
        assert m.drive(12.0)
        m.wait(8_900)
        assert m.pins() == FULL_FORWARD
        m.wait(1_100)
        assert m.pins() == OFF
        assert_latched_off(m)


@pytest.mark.parametrize("stalled", [False, True])
def test_a_late_command_stops_even_if_the_watchdog_is_stalled(motors: Motors, stalled: bool) -> None:
    m = motors
    assert m.arm()
    m.run(12.0)
    assert m.drive(12.0)
    m.lib.fake_stall_timer(stalled)
    m.wait(8_999)
    assert m.drive(12.0)  # just in time
    m.wait(9_000)
    assert not m.drive(-12.0)
    assert_latched_off(m)


def test_first_command_too_long_after_arming_is_refused(motors: Motors) -> None:
    m = motors
    m.lib.fake_stall_timer(True)
    assert m.arm()
    m.wait(9_000)
    assert not m.drive(1.0)
    assert_latched_off(m)


def test_a_command_from_before_a_stop_cannot_drive_after_re_arming(motors: Motors) -> None:
    """The control task is held up just before the lock while another task stops and re-arms."""
    m = motors
    assert m.arm()
    m.run(12.0)
    m.watch()

    @ACTION
    def stop_and_re_arm() -> None:
        m.lib.motors_off()
        m.wait(200)
        assert m.arm()
        m.wait(200)

    m.lib.fake_before_lock(stop_and_re_arm)
    assert not m.drive(-12.0, sample=m.now - 300)
    m.wait(100)
    assert m.states() == [FULL_FORWARD, OFF]
    assert_latched_off(m)


def test_a_command_held_up_before_the_lock_is_refused(motors: Motors) -> None:
    m = motors
    assert m.arm()
    m.run(12.0)
    held_up = ACTION(lambda: m.wait(5_001))
    m.lib.fake_before_lock(held_up)
    assert not m.drive(12.0)
    assert_latched_off(m)


@pytest.mark.parametrize(("age", "ok"), [(0, True), (5_000, True), (5_001, False), (-1, False)])
def test_sample_age_limit(motors: Motors, age: int, ok: bool) -> None:
    m = motors
    assert m.arm()
    m.wait(6_000)
    assert m.drive(1.0, sample=m.now - age) == ok
    if not ok:
        assert_latched_off(m)


def test_a_sample_drives_only_once(motors: Motors) -> None:
    """If the IMU stops giving new samples, the old one must not keep the motors on."""
    m = motors
    assert m.arm()
    m.run(1.0)
    sample = m.now
    assert m.drive(1.0, sample=sample)
    m.wait(PERIOD_US)
    assert not m.drive(1.0, sample=sample)
    assert_latched_off(m)


def test_a_stop_between_clearing_and_arming_wins(motors: Motors) -> None:
    m = motors
    m.lib.motors_clear_fault()
    m.lib.motors_off()
    assert not m.lib.motors_arm()


def test_arming_twice_stops(motors: Motors) -> None:
    """Arming again must not feed the watchdog."""
    m = motors
    assert m.arm()
    m.run(1.0)
    assert not m.lib.motors_arm()
    assert_latched_off(m)


@pytest.mark.parametrize("battery", [5.9, 13.1, float("nan")])
def test_an_unusable_battery_reading_stops(motors: Motors, battery: float) -> None:
    m = motors
    assert m.arm()
    m.run(1.0)
    assert not m.drive(1.0, battery=battery)
    assert_latched_off(m)


def test_a_failed_pwm_write_stops(boot) -> None:
    for step in range(1, 9):  # 2 calls for each of 4 channels
        m = boot()
        assert m.lib.motors_init()
        m.lib.fake_fail_at(step)
        assert not m.arm()
        assert_latched_off(m)
        assert m.arm()
        m.run(1.0)
        m.lib.fake_fail_at(step)
        assert not m.drive(1.0)
        assert_latched_off(m)


def test_any_failed_setup_step_keeps_the_motors_off(boot) -> None:
    for step in range(1, 60):
        m = boot()
        m.lib.fake_reset(step)
        if m.lib.motors_init():
            break
        assert not m.arm()
        assert not m.drive(12.0)
        m.wait(20_000)
        assert set(m.states()) == {OFF}
    assert 15 < step < 59  # really went through the whole setup
