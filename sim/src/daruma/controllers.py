"""Controllers, written to mirror the firmware's C code exactly.

`Pid` reproduces `firmware/components/control/pid.c` operation by operation in float32, so the C
library can be checked against it with golden vectors (see tests/test_c_control.py).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from daruma.fusion import ComplementaryFilter

F32 = np.float32


@dataclass
class Pid:
    """PID with the derivative taken from a measured rate and a clamped integrator (anti-windup).

    out = kp*error + integral + kd*rate,  integral += ki*error*dt  (clamped to +-i_limit),
    out clamped to [out_min, out_max]. Mirrors pid_ctrl_update() in pid.c.
    """

    kp: float
    ki: float
    kd: float
    i_limit: float
    out_min: float
    out_max: float
    integral: np.float32 = field(default=F32(0.0))

    def reset(self) -> None:
        self.integral = F32(0.0)

    def update(self, error: float, rate: float, dt: float) -> float:
        e, r, h = F32(error), F32(rate), F32(dt)
        integral = self.integral + F32(self.ki) * e * h
        integral = min(max(integral, F32(-self.i_limit)), F32(self.i_limit))
        self.integral = F32(integral)
        out = F32(self.kp) * e + self.integral + F32(self.kd) * r
        out = min(max(out, F32(self.out_min)), F32(self.out_max))
        return float(out)


SPEED_WINDOW = 8  # control periods the wheel speed is differenced over (19 ms at 416 Hz)
SPEED_EST_MAX_WINDOW = 32  # matches speed_est.h


class WheelSpeedEstimator:
    """Wheel speed relative to the body from encoder counts, differenced over `window` periods.

    Mirrors speed_est_init / speed_est_update in firmware/components/control/speed_est.c, including the int32
    wrap-around of the count difference and the float32 operation order.
    """

    def __init__(self, window: int, rad_per_count: float, dt: float, counts0: int) -> None:
        self.window = min(max(window, 1), SPEED_EST_MAX_WINDOW)
        self.scale = F32(F32(rad_per_count) / (F32(self.window) * F32(dt)))
        self.history = [counts0] * self.window
        self.head = 0

    def update(self, counts: int) -> float:
        delta = (counts - self.history[self.head] + 2**31) % 2**32 - 2**31  # int32 wrap, like the C code
        self.history[self.head] = counts
        self.head = (self.head + 1) % self.window
        return float(F32(delta) * self.scale)


WHEEL_CHECK_WINDOW = 8  # control periods, matches wheel_check.h
WHEEL_CHECK_MAX_COUNTS = 40  # counts the wheels may move apart within the window, matches wheel_check.h


class WheelCheck:
    """Faults when the wheels move apart, which the same voltage on both shouldn't cause. Mirrors wheel_check.c."""

    def __init__(self, left: int, right: int) -> None:
        self.history = [left - right] * WHEEL_CHECK_WINDOW
        self.head = 0
        self.ok = True

    def step(self, left: int, right: int) -> bool:
        """False = motors off, until a new WheelCheck."""
        moved = (left - right - self.history[self.head] + 2**31) % 2**32 - 2**31  # int32 wrap, like the C code
        self.history[self.head] = left - right
        self.head = (self.head + 1) % WHEEL_CHECK_WINDOW
        self.ok = self.ok and abs(moved) <= WHEEL_CHECK_MAX_COUNTS
        return self.ok


@dataclass
class CascadeGains:
    """Gains of the cascaded balance controller (outer speed loop -> inner angle loop).

    Defaults come from a Nelder-Mead search over rotor inertias of 1e-3 to 5e-3 kg m^2 (unmeasured, and the
    parameter the gains depend on most), rounded. Several gain sets scored almost the same; this one, the least
    stiff, was the only one that stayed quiet at every inertia with up to 6 extra periods of delay. The speed
    integral acts on distance, so a level error delta (IMU mounted crooked, centre of mass not over the axle) is
    trimmed out after rolling about delta / speed_ki. Tuned partly on ESTIMATE parameters, so these are a starting
    point for the robot, not final values.
    """

    angle_kp: float = 100.0  # V/rad
    angle_ki: float = 380.0  # V/(rad s)
    angle_kd: float = 5.3  # V/(rad/s)
    speed_kp: float = 0.41  # rad/(m/s)
    speed_ki: float = 0.13  # rad/m (the speed integral acts on distance: lean correction per metre rolled)
    max_lean: float = 0.25  # rad, limit on the angle setpoint


class CascadeController:
    """Outer loop turns a wheel-speed error into a lean setpoint; inner loop turns lean error into volts.

    To slow down from forward motion the robot must lean back, so the lean setpoint is
    -(speed PI output). The inner loop then (correctly) drives the wheels forward first to
    tip the body back: the non-minimum-phase behaviour of any balancing robot.
    """

    def __init__(self, gains: CascadeGains, v_max: float) -> None:
        self.gains = gains
        self.angle = Pid(gains.angle_kp, gains.angle_ki, gains.angle_kd, v_max, -v_max, v_max)
        self.speed = Pid(gains.speed_kp, gains.speed_ki, 0.0, gains.max_lean, -gains.max_lean, gains.max_lean)

    def update(self, theta: float, theta_rate: float, speed: float, speed_ref: float, dt: float) -> float:
        lean_ref = -self.speed.update(speed - speed_ref, 0.0, dt)
        return self.angle.update(theta - lean_ref, theta_rate, dt)


MAX_TILT_RAD = F32(0.7853982)  # 45 degrees, matches BALANCE_MAX_TILT_RAD
MAX_SPEED_M_S = F32(3.0)  # faster than the motors can go: an encoder fault. Matches BALANCE_MAX_SPEED_M_S


class BalanceController:
    """Everything the firmware computes in one control period. Mirrors balance_init / balance_step in balance.c.

    After a fault (non-finite number, or an impossible tilt or speed) `ok` is False and the motors stay off.
    """

    def __init__(
        self, gains: CascadeGains, v_max: float, tau_s: float, dt: float, rad_per_count: float, r_wheel: float,
        accel_angle0: float, counts0: int, window: int = SPEED_WINDOW,
    ) -> None:  # fmt: skip
        self.tilt = ComplementaryFilter(tau_s, dt, accel_angle0)
        self.wheel = WheelSpeedEstimator(window, rad_per_count, dt, counts0)
        self.cascade = CascadeController(gains, v_max)
        self.dt, self.r_wheel = dt, F32(r_wheel)
        self.ok = bool(abs(F32(accel_angle0)) <= MAX_TILT_RAD)

    def step(self, gyro_rate: float, accel_angle: float, counts: int, speed_ref: float = 0.0) -> float | None:
        """Motor voltage, or None for motors off."""
        if not self.ok or not all(map(math.isfinite, (gyro_rate, accel_angle, speed_ref))):
            self.ok = False
            return None
        return self.control(self.tilt.update(gyro_rate, accel_angle), gyro_rate, counts, speed_ref)

    def control(self, tilt: float, rate: float, counts: int, speed_ref: float = 0.0) -> float | None:
        """The same from a known tilt, skipping the filter (the simulation's "ideal" sensing)."""
        speed = F32(F32(self.wheel.update(counts)) + F32(rate)) * self.r_wheel
        self.ok = self.ok and bool(abs(F32(tilt)) <= MAX_TILT_RAD) and bool(abs(speed) <= MAX_SPEED_M_S)
        if not self.ok:
            return None
        out = self.cascade.update(tilt, rate, float(speed), float(F32(speed_ref)), self.dt)
        self.ok = math.isfinite(out)
        return out if self.ok else None


def motor_duties(volts: float, v_battery: float, duty_max: int) -> tuple[int, int] | None:
    """DRV8871 input duties (IN1, IN2) for an average motor voltage; None = motors off. Mirrors motor_pwm.c."""
    if not (math.isfinite(volts) and 6.0 <= v_battery <= 13.0):
        return None
    drive = min(F32(abs(F32(volts)) / F32(v_battery)), F32(1.0))
    braking = duty_max - int(F32(F32(drive * F32(duty_max)) + F32(0.5)))
    return (duty_max, braking) if volts >= 0 else (braking, duty_max)
