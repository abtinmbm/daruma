"""Physics checks: the model must agree with independent hand calculations, not just run."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from daruma.model import accelerations, derivative, effective_voltage, linearise, motor_torque
from daruma.params import RobotParams

P = RobotParams()


def test_upright_at_rest_is_an_equilibrium() -> None:
    assert np.allclose(derivative(np.zeros(4), 0.0, P), 0.0)


def test_linearisation_matches_hand_derived_matrices() -> None:
    # Independent derivation at theta = 0: M q'' = [tau/r, m g l theta - tau],
    # tau = cv V - cw (x'/r - theta'), cv = 2 kt / R, cw = 2 kt ke / R.
    m_b, lc, r = P.m_body, P.l_com, P.r_wheel
    mass = np.array([[P.m_wheels + P.j_wheels / r**2 + m_b, m_b * lc], [m_b * lc, P.j_body + m_b * lc**2]])
    # The rotors' energy J_r (x'/r - theta')^2 / 2 is a rank-one addition along the direction (1/r, -1).
    mass += P.j_rotor * np.outer([1 / r, -1], [1 / r, -1])
    cv = 2 * P.motor_kt / P.motor_r
    cw = 2 * P.motor_kt * P.motor_ke / P.motor_r
    # Generalised force as a linear function of [x, x', theta, theta', V].
    tau = np.array([0.0, -cw / r, 0.0, cw, cv])
    forces = np.vstack([tau / r, np.array([0.0, 0.0, m_b * P.g * lc, 0.0, 0.0]) - tau])
    acc = np.linalg.solve(mass, forces)
    a_hand = np.array([[0, 1, 0, 0], acc[0, :4], [0, 0, 0, 1], acc[1, :4]])
    b_hand = np.array([0.0, acc[0, 4], 0.0, acc[1, 4]])

    a, b = linearise(P)
    assert np.allclose(a, a_hand, rtol=1e-5, atol=1e-6)
    assert np.allclose(b.ravel(), b_hand, rtol=1e-5, atol=1e-6)


def test_open_loop_has_one_unstable_pole_like_a_pendulum() -> None:
    a, _ = linearise(P)
    eig = np.linalg.eigvals(a)
    unstable = eig[eig.real > 1e-6]
    assert len(unstable) == 1
    # Upper bound: a free pendulum on a frictionless cart; motor damping can only slow the fall.
    assert 0.5 * math.sqrt(P.g / P.l_com) < unstable[0].real < 2 * math.sqrt(P.g / P.l_com)


def test_unpowered_robot_falls_forward_and_wheels_roll_back() -> None:
    # Without rotor inertia the wheels turn freely on the body.
    x_ddot, theta_ddot = accelerations(np.array([0.0, 0.0, 0.05, 0.0]), 0.0, replace(P, j_rotor=0.0))
    assert theta_ddot > 0  # forward tilt grows
    assert x_ddot < 0  # reaction pushes the wheels backward


def test_huge_rotor_inertia_locks_the_wheels_to_the_body() -> None:
    # Rotors too heavy to spin up hold the wheel still relative to the body: the robot tips over as one rigid
    # piece rolling on its wheels, x'' = r theta''.
    p = replace(P, j_rotor=1e4)
    theta = 0.05
    x_ddot, theta_ddot = accelerations(np.array([0.0, 0.0, theta, 0.0]), 0.0, p)
    assert x_ddot == pytest.approx(p.r_wheel * theta_ddot, rel=1e-3)
    # Same answer from a rigid rolling body: gravity torque / inertia about the point of contact.
    m, lc, r = p.m_body, p.l_com, p.r_wheel
    inertia = p.j_wheels + p.j_body + p.m_wheels * r**2 + m * (r**2 + lc**2 + 2 * r * lc * math.cos(theta))
    assert theta_ddot == pytest.approx(m * p.g * lc * math.sin(theta) / inertia, rel=1e-3)


def test_positive_voltage_drives_wheels_forward_and_tips_body_back() -> None:
    d = derivative(np.zeros(4), 5.0, P)
    assert d[1] > 0
    assert d[3] < 0


@pytest.mark.parametrize(("v_cmd", "expected"), [(0.3, 0.0), (-0.3, 0.0), (5.0, 4.6), (-5.0, -4.6), (50.0, 9.2)])
def test_effective_voltage_applies_deadband_and_saturation(v_cmd: float, expected: float) -> None:
    assert effective_voltage(v_cmd, P) == pytest.approx(expected)


def test_driver_current_limit_caps_stall_torque_and_leaves_small_currents_alone() -> None:
    # A lower-resistance motor than ours, so the limit is reached.
    p = replace(P, motor_r=3.43)
    # Stalled at full battery the unlimited current (9.6 V / 3.43 ohm = 2.8 A) exceeds the 2 A regulation.
    assert p.v_battery / p.motor_r > p.driver_current_limit_a
    stall = motor_torque(p.v_battery, 0.0, 0.0, p)
    assert stall == pytest.approx(2 * p.motor_kt * p.driver_current_limit_a)
    assert motor_torque(-p.v_battery, 0.0, 0.0, p) == pytest.approx(-stall)
    # Below the limit the torque is the plain motor law.
    v = 0.5 * p.driver_current_limit_a * p.motor_r
    assert motor_torque(v, 0.0, 0.0, p) == pytest.approx(2 * p.motor_kt * v / p.motor_r)
    # Back-EMF counts: driving against a wheel already spinning forward stays inside the limit.
    omega = p.v_battery / p.motor_ke
    assert motor_torque(p.v_battery, omega * p.r_wheel, 0.0, p) == pytest.approx(0.0, abs=1e-12)


def test_no_load_speed_is_plausible_for_a_333_rpm_motor_on_96_v() -> None:
    assert P.no_load_speed_rpm == pytest.approx(333 * 9.6 / 12, rel=0.01)
