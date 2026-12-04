"""The animation draws the state it is given: geometry checks plus a smoke test of the whole figure."""

import math

import matplotlib
import numpy as np
import pytest

from daruma.animate import BODY_HEIGHT_M, FPS, build_animation, frame_geometry, frame_indices, main
from daruma.controllers import CascadeGains
from daruma.params import RobotParams
from daruma.simulate import simulate

matplotlib.use("Agg")
P = RobotParams()


def test_upright_body_stands_over_the_axle():
    f = frame_geometry(np.array([0.0, 0.0, 0.0, 0.0]), P)
    assert f.axle == pytest.approx((0.0, P.r_wheel))
    assert f.com == pytest.approx((0.0, P.r_wheel + P.l_com))
    top = f.body[2:].mean(axis=0)
    assert top == pytest.approx((0.0, P.r_wheel + BODY_HEIGHT_M))


def test_positive_tilt_leans_forward():
    theta = math.radians(10.0)
    f = frame_geometry(np.array([0.1, 0.0, theta, 0.0]), P)
    assert f.com[0] == pytest.approx(0.1 + P.l_com * math.sin(theta))  # ahead of the axle (+x)
    assert f.com[1] == pytest.approx(P.r_wheel + P.l_com * math.cos(theta))


def test_wheel_mark_rolls_without_slip():
    # After rolling one circumference forward the mark is back on top; after half, at the bottom.
    circ = 2 * math.pi * P.r_wheel
    full = frame_geometry(np.array([circ, 0.0, 0.0, 0.0]), P)
    half = frame_geometry(np.array([circ / 2, 0.0, 0.0, 0.0]), P)
    assert full.spoke_end == pytest.approx((circ, 2 * P.r_wheel), abs=1e-12)
    assert half.spoke_end == pytest.approx((circ / 2, 0.0), abs=1e-12)
    # A quarter turn forward puts the mark ahead of the axle: clockwise, as seen with +x to the right.
    quarter = frame_geometry(np.array([circ / 4, 0.0, 0.0, 0.0]), P)
    assert quarter.spoke_end[0] == pytest.approx(circ / 4 + P.r_wheel)


def test_frames_play_in_real_time():
    t = np.arange(0, 2.0, P.dt)
    idx = frame_indices(t)
    assert len(idx) == pytest.approx(2.0 * FPS, abs=1)
    assert t[idx[FPS]] == pytest.approx(1.0, abs=P.dt)


def test_figure_draws_every_kind_of_frame():
    r = simulate(P, CascadeGains(), theta0_deg=5.0, duration_s=1.5, push_impulse_ns=0.3, push_time_s=0.5)
    fig, anim = build_animation(r, P, push_time_s=0.5)
    draw = anim._func  # the per-frame callback
    for i in (0, FPS // 2 + 2, len(frame_indices(r.t)) - 1):  # start, during the push, end
        draw(i)
    fig.canvas.draw()
    matplotlib.pyplot.close(fig)


def test_cli_writes_a_gif(tmp_path):
    out = tmp_path / "run.gif"
    main(["--theta0", "3", "--duration", "0.5", "--save", str(out)])
    assert out.stat().st_size > 1000
