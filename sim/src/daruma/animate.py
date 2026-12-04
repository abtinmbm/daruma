"""Animates one closed-loop run: a side view of the robot above live plots of tilt and motor voltage.

Usage (from the repo root):
    uv run --project sim python -m daruma.animate                     # 10 deg start, opens a window
    uv run --project sim python -m daruma.animate --theta0 2 --push 0.5
    uv run --project sim python -m daruma.animate --save run.gif      # writes a GIF instead

The run is the reference experiment, simulate.simulate(), with the tuned gains, so what is shown is the
model the gains were designed on (ESTIMATE parameters). The body is drawn as a plain box; its size is
for the picture only and does not enter the physics.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from daruma.controllers import CascadeGains
from daruma.params import RobotParams
from daruma.simulate import SimResult, simulate

BODY_HEIGHT_M = 0.18  # drawing only: same box as the j_body ESTIMATE
BODY_WIDTH_M = 0.08
FPS = 30


@dataclass(frozen=True)
class Frame:
    """Where to draw everything at one instant, in metres (x forward, y up from the floor)."""

    axle: tuple[float, float]
    body: NDArray[np.float64]  # (4, 2) corners of the body box
    com: tuple[float, float]
    spoke_end: tuple[float, float]  # a mark on the wheel rim, so rolling is visible


def frame_geometry(state: NDArray[np.float64], p: RobotParams) -> Frame:
    """Drawing coordinates for one state [x, x_dot, theta, theta_dot] (theta > 0 = leaning forward)."""
    x, _, theta, _ = state
    ax, ay = x, p.r_wheel
    up = np.array([math.sin(theta), math.cos(theta)])  # body axis, axle to top
    side = np.array([math.cos(theta), -math.sin(theta)])  # perpendicular, pointing forward
    a = np.array([ax, ay])
    half = BODY_WIDTH_M / 2
    body = np.array(
        [a - half * side, a + half * side, a + half * side + BODY_HEIGHT_M * up, a - half * side + BODY_HEIGHT_M * up]
    )
    com = a + p.l_com * up
    # Rolling without slip: the wheel turns by x / r clockwise as the robot moves forward (+x).
    phi = x / p.r_wheel
    spoke = (ax + p.r_wheel * math.sin(phi), ay + p.r_wheel * math.cos(phi))
    return Frame((ax, ay), body, (float(com[0]), float(com[1])), spoke)


def frame_indices(t: NDArray[np.float64], fps: int = FPS) -> NDArray[np.int64]:
    """Indices of the samples to draw so playback runs in real time at fps frames per second."""
    times = np.arange(0.0, t[-1] + 1e-12, 1.0 / fps)
    return np.searchsorted(t, times).clip(0, len(t) - 1)


def build_animation(r: SimResult, p: RobotParams, push_time_s: float | None = None, title: str = ""):  # noqa: ANN201
    """Returns (figure, FuncAnimation). matplotlib is imported here so the rest of the package doesn't need it."""
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.patches import Circle, Polygon

    fig = plt.figure(figsize=(9, 7))
    gs = fig.add_gridspec(3, 1, height_ratios=[2.2, 1, 1])
    ax_robot = fig.add_subplot(gs[0])
    ax_theta = fig.add_subplot(gs[1])
    ax_volt = fig.add_subplot(gs[2], sharex=ax_theta)
    fig.suptitle(title or "Daruma simulation (ESTIMATE parameters)")

    x = r.state[:, 0]
    view = 0.6  # m of floor shown, centred on the robot
    ax_robot.set_aspect("equal")
    ax_robot.set_ylim(-0.02, BODY_HEIGHT_M + p.r_wheel + 0.05)
    ax_robot.set_xlabel("floor position (m)")
    ax_robot.axhline(0.0, color="0.3", lw=1.5)  # floor
    ticks = ax_robot.plot([], [], "|", color="0.5", ms=8)[0]
    wheel = Circle((0, 0), p.r_wheel, fc="0.85", ec="0.2", lw=1.5)
    body = Polygon(np.zeros((4, 2)), closed=True, fc="#4a7fb5", ec="0.15", alpha=0.85)
    ax_robot.add_patch(body)
    ax_robot.add_patch(wheel)
    spoke = ax_robot.plot([], [], color="0.2", lw=2)[0]
    com = ax_robot.plot([], [], "o", color="#d9822b", ms=6, label="body centre of mass")[0]
    push_arrow = ax_robot.annotate("", xy=(0, 0), xytext=(0, 0), arrowprops={"arrowstyle": "->", "color": "red", "lw": 2.5})
    push_arrow.set_visible(False)
    ax_robot.legend(loc="upper left", fontsize=8)
    clock = ax_robot.set_title("", family="monospace", fontsize=10)

    ax_theta.plot(r.t, r.theta_deg, color="#4a7fb5", lw=1, label="true tilt")
    ax_theta.plot(r.t, np.degrees(r.theta_est), color="#d9822b", lw=0.8, alpha=0.8, label="estimated tilt (IMU + filter)")
    ax_theta.axhspan(-1, 1, color="0.9", zorder=0)
    ax_theta.set_ylabel("tilt (deg)")
    ax_theta.legend(loc="upper right", fontsize=8)
    ax_volt.plot(r.t, r.voltage, color="#5b8c3a", lw=0.8)
    ax_volt.axhline(p.v_battery, color="0.6", ls="--", lw=0.8)
    ax_volt.axhline(-p.v_battery, color="0.6", ls="--", lw=0.8)
    ax_volt.set_ylabel("motor voltage (V)")
    ax_volt.set_xlabel("time (s)")
    cursors = [a.axvline(0.0, color="red", lw=1) for a in (ax_theta, ax_volt)]
    if push_time_s is not None:
        for a in (ax_theta, ax_volt):
            a.axvline(push_time_s, color="red", ls=":", lw=1)
    fig.tight_layout(rect=(0, 0, 1, 0.95))

    idx = frame_indices(r.t)

    def draw(i: int):  # noqa: ANN202
        k = idx[i]
        f = frame_geometry(r.state[k], p)
        cx = f.axle[0]
        ax_robot.set_xlim(cx - view / 2, cx + view / 2)
        marks = np.arange(math.floor((cx - view) * 20), math.ceil((cx + view) * 20)) / 20  # every 5 cm
        ticks.set_data(marks, np.zeros_like(marks))
        wheel.center = f.axle
        body.set_xy(f.body)
        spoke.set_data([f.axle[0], f.spoke_end[0]], [f.axle[1], f.spoke_end[1]])
        com.set_data([f.com[0]], [f.com[1]])
        pushing = push_time_s is not None and 0.0 <= r.t[k] - push_time_s < 0.3
        push_arrow.set_visible(pushing)
        if pushing:
            push_arrow.set_position((f.com[0] - 0.08, f.com[1]))
            push_arrow.xy = f.com
        clock.set_text(f"t = {r.t[k]:5.2f} s   tilt = {math.degrees(r.state[k, 2]):+6.2f} deg   x = {x[k] * 100:+6.1f} cm")
        for c in cursors:
            c.set_xdata([r.t[k], r.t[k]])
        return body, wheel, spoke, com, clock, ticks, push_arrow, *cursors

    anim = FuncAnimation(fig, draw, frames=len(idx), interval=1000 / FPS, blit=False, repeat=True)
    return fig, anim


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--theta0", type=float, default=10.0, help="starting tilt, deg (default 10)")
    ap.add_argument(
        "--push", type=float, default=0.0, help="push impulse at the body centre of mass, N s (0.5 = tuning case)"
    )
    ap.add_argument("--push-time", type=float, default=1.0, help="when the push happens, s")
    ap.add_argument("--duration", type=float, default=5.0, help="run length, s")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--sensing", choices=["imu", "ideal"], default="imu")
    ap.add_argument("--save", type=Path, help="write a GIF to this path instead of opening a window")
    args = ap.parse_args(argv)

    if args.save:
        import matplotlib

        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    p = RobotParams()
    r = simulate(
        p,
        CascadeGains(),  # the tuned defaults
        theta0_deg=args.theta0,
        duration_s=args.duration,
        seed=args.seed,
        push_impulse_ns=args.push,
        push_time_s=args.push_time,
        sensing=args.sensing,
    )
    push_t = args.push_time if args.push else None
    title = f"start {args.theta0:g} deg" + (f", push {args.push:g} N s at {args.push_time:g} s" if args.push else "")
    title += " (ESTIMATE parameters)" + ("  FELL" if r.fell else "")
    _, anim = build_animation(r, p, push_t, title)
    if args.save:
        from matplotlib.animation import PillowWriter

        anim.save(args.save, writer=PillowWriter(fps=FPS))
        print(f"wrote {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
