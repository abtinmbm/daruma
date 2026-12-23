"""Physical parameters of the robot.

Every value is either an ESTIMATE (datasheet figure or rough calculation, with its source) or MEASURED
(with the name of its row in results/results.csv). Estimates are replaced only by measurements, never
silently.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

RPM_TO_RAD_S = 2.0 * math.pi / 60.0


@dataclass(frozen=True)
class RobotParams:
    """Lumped parameters of the planar two-wheeled inverted pendulum, in SI units."""

    g: float = 9.81
    # Body: everything except the wheels, lumped at its centre of mass (COM).
    m_body: float = 0.823  # kg
    l_com: float = 0.0432  # m, axle to body COM
    j_body: float = 0.00137  # kg m^2, about the body COM
    # Both wheels together.
    m_wheels: float = 0.066  # kg
    r_wheel: float = 0.033495  # m
    j_wheels: float = 3.70e-5  # kg m^2, about the axle
    # Both motors' rotors, referred to the wheels (gear ratio squared already included).
    j_rotor: float = 2.5e-3  # kg m^2
    # One motor, referred to the gearbox output shaft (gear ratio already included).
    motor_ke: float = 0.344  # V s/rad (back-EMF constant)
    motor_kt: float = 0.213  # N m/A (torque constant x gearbox efficiency)
    motor_r: float = 5.22  # ohm (winding resistance)
    motor_deadband_v: float = 0.4  # V, applied voltage below which the motor doesn't turn
    encoder_counts_per_rev: int = 1320  # quadrature counts per wheel revolution
    driver_current_limit_a: float = 2.0  # A per motor, motor driver current regulation
    # Power.
    v_battery: float = 9.6  # V, 8x AA NiMH nominal
    # Sensing and control.
    loop_hz: float = 416.0  # control rate = IMU output data rate
    angle_noise_rad: float = math.radians(0.2)  # std of the tilt in "ideal" sensing mode only
    rate_noise_rad_s: float = math.radians(0.5)  # std of the gyro rate
    # IMU (LSM6DSOX) as mounted on the body; used by the "imu" sensing mode (see imu.py).
    imu_height: float = 0.0855  # m, axle to IMU along the body axis
    imu_mount_offset_rad: float = 0.0  # IMU axes tilted forward relative to the body (also stands in for a COM offset)
    accel_noise_g: float = 0.03  # std per sample, in g
    gyro_bias_rad_s: float = math.radians(0.5)  # residual bias after the startup calibration
    accel_lsb_g: float = 0.122e-3  # g per count at the +-4 g full scale
    accel_full_scale_g: float = 4.0
    gyro_lsb_rad_s: float = math.radians(70e-3)  # rad/s per count at the +-2000 dps full scale
    gyro_full_scale_rad_s: float = math.radians(2000.0)  # a hard hit turns the body faster than 500 dps
    provenance: dict[str, str] = field(
        default_factory=lambda: {
            "g": "CONSTANT",
            "loop_hz": "CONFIG: IMU output data rate",
            "m_body": "ESTIMATE: parts weighed (hw.mass.*; plates less 1.4 g paper each), plus guessed screws and wire",
            "l_com": "ESTIMATE: two-plate layout; from part masses and CAD heights, motor COM height guessed",
            "j_body": "ESTIMATE: two-plate layout, each part a uniform box, summed about the COM",
            "m_wheels": "MEASURED: 2 x hw.mass.wheel_g",
            "r_wheel": "MEASURED: hw.wheel.outer_diameter_mm (66.99) / 2, wheel unloaded",
            "j_wheels": "ESTIMATE: 2 x uniform disc of the measured mass and radius",
            "j_rotor": "ESTIMATE: guess, 1e-3 to 5e-3 plausible at 30:1; measure from a motor spin-up",
            "motor_ke": "ESTIMATE: JGB37-520 12 V 30:1, 333 rpm no-load at 12 V",
            "motor_kt": "ESTIMATE: listed max torque 5 kg cm / listed stall current 2.3 A, assuming both are at stall",
            "motor_r": "ESTIMATE: 12 V / 2.3 A listed stall current",
            "motor_deadband_v": "ESTIMATE: guess, to be measured with a slow PWM ramp",
            "encoder_counts_per_rev": "MEASURED: hw.encoder.*_ten_turns_counts / 10, both motors; = 11 PPR x 4 x 30",
            "driver_current_limit_a": "ESTIMATE: Adafruit DRV8871, 30 kOhm R_lim 'for a ~2A current limit'",
            "v_battery": "ESTIMATE: 8 x 1.2 V nominal",
            "angle_noise_rad": "ESTIMATE: pessimistic fused-angle noise",
            "rate_noise_rad_s": "ESTIMATE: pessimistic gyro noise incl. vibration",
            "imu_height": "ESTIMATE: two-plate layout, IMU on spacers on the top plate, from the CAD",
            "imu_mount_offset_rad": "ESTIMATE: 0 nominal; tuning and tests use +-2 deg (board mounting, COM not over axle)",
            "accel_noise_g": "ESTIMATE: pessimistic, motor/gearbox vibration dominates the sensor's own noise",
            "gyro_bias_rad_s": "ESTIMATE: datasheet zero-rate level is +-1 dps typ.; assume half remains after calibration",
            "accel_lsb_g": "ESTIMATE: datasheet typ. sensitivity at +-4 g (LSM6DSOX); config choice",
            "accel_full_scale_g": "ESTIMATE: config choice, +-4 g full scale (not a physical estimate)",
            "gyro_lsb_rad_s": "ESTIMATE: datasheet typ. sensitivity at +-2000 dps (LSM6DSOX); config choice",
            "gyro_full_scale_rad_s": "ESTIMATE: config choice, +-2000 dps full scale (not a physical estimate)",
        }
    )

    @property
    def dt(self) -> float:
        return 1.0 / self.loop_hz

    @property
    def no_load_speed_rpm(self) -> float:
        """Wheel speed at full battery voltage with no load, for sanity checks."""
        return self.v_battery / self.motor_ke / RPM_TO_RAD_S


def november_2026_params() -> RobotParams:
    """The all-estimate robot (80 mm wheels, no rotor inertia) behind the sim.* rows of November 2026.

    Only for reproducing those rows: it isn't the robot being built.
    """
    note = "ESTIMATE: November 2026, before the parts were measured"
    old = {
        "m_body": 0.92,
        "l_com": 0.06,
        "j_body": 0.0035,
        "m_wheels": 0.10,
        "r_wheel": 0.040,
        "j_wheels": 8.0e-5,
        "j_rotor": 0.0,
        "motor_kt": 0.172,
        "motor_r": 3.43,
        "imu_height": 0.08,
        "gyro_lsb_rad_s": math.radians(17.5e-3),  # +-500 dps
        "gyro_full_scale_rad_s": math.radians(500.0),
    }
    now = RobotParams()
    return replace(now, **old, provenance={**now.provenance, **dict.fromkeys(old, note)})
