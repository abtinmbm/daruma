"""Closed-loop simulation: continuous plant, discrete controller, realistic sensing.

The plant is integrated with fixed-step RK4 (4 sub-steps per control period) so runs are fast and
bit-for-bit repeatable. Sensing mirrors the firmware: the tilt comes from simulated IMU readings
(accelerometer disturbed by the robot's own acceleration, biased noisy gyro, register quantisation)
fused by the same complementary filter as the C code; wheel speed comes from quantised encoder counts
differenced over SPEED_WINDOW periods (the C speed estimator); and there is a one-period actuation delay
(the voltage computed from sample k is applied during period k+1). sensing="ideal" replaces the IMU and
filter with the true tilt plus Gaussian noise, for comparison.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from daruma.controllers import SPEED_WINDOW, BalanceController, CascadeGains
from daruma.fusion import DEFAULT_TAU_S, accel_angle
from daruma.imu import read_imu
from daruma.model import State, derivative, mass_matrix
from daruma.params import RobotParams

SUBSTEPS = 4


@dataclass
class SimResult:
    t: NDArray[np.float64]
    state: NDArray[np.float64]  # shape (n, 4): x, x_dot, theta, theta_dot
    voltage: NDArray[np.float64]
    theta_est: NDArray[np.float64]  # the tilt the controller used at each sample, rad
    gyro: NDArray[np.float64]  # filter input: measured rate, rad/s (NaN in "ideal" mode)
    acc_angle: NDArray[np.float64]  # filter input: accelerometer-only tilt, rad (NaN in "ideal" mode)

    @property
    def estimate_error_rms_deg(self) -> float:
        """RMS of (estimated - true) tilt over the run, in degrees."""
        return float(np.degrees(np.sqrt(np.mean((self.theta_est - self.state[:, 2]) ** 2))))

    @property
    def theta_deg(self) -> NDArray[np.float64]:
        return np.degrees(self.state[:, 2])

    def settling_time(self, band_deg: float = 1.0) -> float:
        """First time after which |theta| stays inside the band for the rest of the run (inf if never)."""
        outside = np.nonzero(np.abs(self.theta_deg) > band_deg)[0]
        if len(outside) == 0:
            return 0.0
        last = outside[-1]
        return math.inf if last == len(self.t) - 1 else float(self.t[last + 1])

    @property
    def fell(self) -> bool:
        return bool(np.any(np.abs(self.state[:, 2]) > math.radians(45.0)))


def rk4_step(state: State, v_cmd: float, h: float, p: RobotParams) -> State:
    k1 = derivative(state, v_cmd, p)
    k2 = derivative(state + 0.5 * h * k1, v_cmd, p)
    k3 = derivative(state + 0.5 * h * k2, v_cmd, p)
    k4 = derivative(state + h * k3, v_cmd, p)
    return state + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


def encoder_counts(state: State, p: RobotParams) -> int:
    """Quantised wheel angle relative to the body (what the quadrature encoders count)."""
    x, _, theta, _ = state
    rel_angle = x / p.r_wheel - theta
    return math.floor(rel_angle / (2 * math.pi) * p.encoder_counts_per_rev)


def simulate(
    p: RobotParams,
    gains: CascadeGains,
    theta0_deg: float = 10.0,
    duration_s: float = 5.0,
    speed_ref: float = 0.0,
    seed: int = 0,
    push_impulse_ns: float = 0.0,
    push_time_s: float = 1.0,
    sensing: Literal["imu", "ideal"] = "imu",
    fusion_tau_s: float = DEFAULT_TAU_S,
    speed_window: int = SPEED_WINDOW,
    extra_delay: int = 0,
) -> SimResult:
    """Runs one closed-loop experiment from rest at an initial tilt.

    push_impulse_ns is a horizontal impulse (N s) applied to the body COM at push_time_s, modelled as
    an instant change of velocity, for push-recovery studies. extra_delay adds control periods to the
    one-period actuation delay (sensor filters, driver and motor lag that aren't modelled).
    """
    rng = np.random.default_rng(seed)
    dt = p.dt
    n = int(round(duration_s / dt))

    state = np.array([0.0, 0.0, math.radians(theta0_deg), 0.0])
    rad_per_count = float(np.float32(2 * math.pi / p.encoder_counts_per_rev))
    v_applied = 0.0
    pending = deque([0.0] * extra_delay)
    push_step = int(round(push_time_s / dt)) if push_impulse_ns else -1
    # The firmware starts the filter from the accelerometer angle when the motors are armed.
    first = read_imu(state, 0.0, 0.0, p, rng)
    angle0 = accel_angle(first.accel_fwd_g, first.accel_up_g)
    counts0 = encoder_counts(state, p)
    ctrl = BalanceController(gains, p.v_battery, fusion_tau_s, dt, rad_per_count, p.r_wheel, angle0, counts0, speed_window)

    t_log = np.empty(n)
    s_log = np.empty((n, 4))
    v_log = np.empty(n)
    e_log = np.empty(n)
    g_log = np.full(n, np.nan)
    a_log = np.full(n, np.nan)
    for k in range(n):
        if k == push_step:
            state = apply_push(state, push_impulse_ns, p)
        # Sample sensors at the start of the period.
        if sensing == "imu":
            _, x_ddot, _, theta_ddot = derivative(state, v_applied, p)
            imu = read_imu(state, x_ddot, theta_ddot, p, rng)
            rate_meas = imu.gyro_rad_s
            ctrl.ok = ctrl.ok and imu.gyro_ok
            acc = accel_angle(imu.accel_fwd_g, imu.accel_up_g)
            v_cmd = ctrl.step(rate_meas, acc, encoder_counts(state, p), speed_ref)
            theta_meas = float(ctrl.tilt.angle)
            g_log[k], a_log[k] = rate_meas, acc
        else:
            theta_meas = state[2] + rng.normal(0.0, p.angle_noise_rad)
            rate_meas = state[3] + rng.normal(0.0, p.rate_noise_rad_s)
            v_cmd = ctrl.control(theta_meas, rate_meas, encoder_counts(state, p), speed_ref)
        v_next = 0.0 if v_cmd is None else v_cmd  # fallen: motors off (modelled as 0 V)

        t_log[k], s_log[k], v_log[k], e_log[k] = k * dt, state, v_applied, theta_meas
        for _ in range(SUBSTEPS):
            state = rk4_step(state, v_applied, dt / SUBSTEPS, p)
        pending.append(v_next)
        v_applied = pending.popleft()  # one-period actuation delay, plus extra_delay
        if abs(state[2]) > math.pi / 2:  # lying on the floor: stop integrating
            t_log, s_log, v_log, e_log = t_log[: k + 1], s_log[: k + 1], v_log[: k + 1], e_log[: k + 1]
            g_log, a_log = g_log[: k + 1], a_log[: k + 1]
            s_log[-1, 2] = math.copysign(math.pi / 2, state[2])
            break
    return SimResult(t_log, s_log, v_log, e_log, g_log, a_log)


def apply_push(state: State, impulse_ns: float, p: RobotParams) -> State:
    """Instantaneous horizontal impulse at the body COM, solved through the mass matrix.

    An impulse J at the COM gives generalised impulses (J, J l cos(theta)) on (x, theta); the
    velocity jump is M(q)^-1 times that vector.
    """
    _, _, theta, _ = state
    c = math.cos(theta)
    a11, a12, a22 = mass_matrix(theta, p)
    m = np.array([[a11, a12], [a12, a22]])
    dv = np.linalg.solve(m, np.array([impulse_ns, impulse_ns * p.l_com * c]))
    new = state.copy()
    new[1] += dv[0]
    new[3] += dv[1]
    return new
