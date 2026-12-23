"""The firmware's encoder driver (encoders.c) on a fake pulse counter, fed A/B signals like a turning wheel's."""

from __future__ import annotations

import ctypes
import subprocess
import sys
from pathlib import Path

import pytest
from conftest import CFLAGS, COMPONENTS

STUBS = Path(__file__).resolve().parent / "esp_stubs"
LEFT, RIGHT = (4, 5), (6, 7)  # encoder pins (A, B), docs/wiring.md
A_LEADS_B = [(0, 0), (1, 0), (1, 1), (0, 1)]


class Encoders:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.phase = {LEFT: 0, RIGHT: 0}
        lib.encoders_init.restype = lib.encoders_read.restype = ctypes.c_bool
        lib.fake_reset(0)

    def init(self) -> bool:
        return self.lib.encoders_init()

    def turn(self, pins: tuple[int, int], edges: int) -> None:
        """Turns one wheel by that many signal edges; positive = A leads B."""
        for _ in range(abs(edges)):
            self.phase[pins] += 1 if edges > 0 else -1
            for pin, level in zip(pins, A_LEADS_B[self.phase[pins] % 4], strict=True):
                self.lib.fake_set_pin(pin, level)

    def read(self) -> tuple[int, int] | None:
        left, right = ctypes.c_int32(7), ctypes.c_int32(9)
        if self.lib.encoders_read(ctypes.byref(left), ctypes.byref(right)):
            return left.value, right.value
        assert (left.value, right.value) == (7, 9)  # untouched when refused
        return None


@pytest.fixture
def enc(tmp_path: Path, c_compiler: str) -> Encoders:
    """A fresh library per test, so the driver starts as it does at boot."""
    out = tmp_path / ("encoders.dll" if sys.platform == "win32" else "encoders.so")
    drivers = COMPONENTS / "drivers"
    sources = [drivers / "encoders.c", STUBS / "fake_pcnt.c"]
    cmd = [c_compiler, *CFLAGS, f"-I{STUBS}", f"-I{drivers / 'include'}", *map(str, sources), "-o", str(out)]
    subprocess.run(cmd, check=True)
    return Encoders(ctypes.CDLL(str(out)))


def test_counts_every_edge_of_each_wheel_separately(enc: Encoders) -> None:
    assert enc.init()
    assert enc.read() == (0, 0)
    enc.turn(LEFT, 1320)
    assert enc.read() == (-1320, 0)
    enc.turn(LEFT, -1321)
    assert enc.read() == (1, 0)
    enc.turn(RIGHT, 6)
    assert enc.read() == (1, 6)


def test_rolling_forward_counts_up_on_both_wheels(enc: Encoders) -> None:
    """The motors face opposite ways, so the same motion gives them opposite A/B orders. Which is which was
    measured by turning the real wheels: forward is A before B on the right, B before A on the left."""
    assert enc.init()
    enc.turn(LEFT, -100)
    enc.turn(RIGHT, 100)
    assert enc.read() == (100, 100)


@pytest.mark.parametrize("direction", [1, -1])
def test_count_is_continuous_past_the_hardware_limit(enc: Encoders, direction: int) -> None:
    assert enc.init()
    for k in range(1, 72):
        enc.turn(LEFT, -direction * 1000)
        enc.turn(RIGHT, direction * 1000)
        assert enc.read() == (direction * 1000 * k, direction * 1000 * k)


def test_rocking_at_the_hardware_limit_loses_nothing(enc: Encoders) -> None:
    assert enc.init()
    enc.turn(LEFT, -9999)
    for _ in range(50):
        enc.turn(LEFT, -2)
        assert enc.read() == (10001, 0)
        enc.turn(LEFT, 2)
        assert enc.read() == (9999, 0)


def test_cannot_be_read_before_setup(enc: Encoders) -> None:
    assert enc.read() is None


def test_any_failed_setup_step_refuses_reads(enc: Encoders) -> None:
    for step in range(1, 200):
        enc.lib.fake_reset(step)
        if enc.init():
            break
        assert enc.read() is None
    assert 20 < step < 199  # really went through the setup of both wheels


def test_second_init_keeps_the_counts(enc: Encoders) -> None:
    assert enc.init()
    enc.turn(LEFT, -10)
    assert enc.init()
    assert enc.read() == (10, 0)
