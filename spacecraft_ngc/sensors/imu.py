"""
Inertial measurement unit: a 3-axis gyroscope and a 3-axis accelerometer in one
package, sharing one mount and one sample clock.

Gyroscope error sources (what causes them → what they do to control):
  • Angle random walk (ARW) — thermo-mechanical noise in the MEMS proof mass.
    White rate noise; integrating it makes attitude wander like a random walk.
    Per sample at rate f: σ = ARW·√f (ARW in rad/√s), so a faster gyro is
    noisier per sample but averages to the same attitude error.
  • Turn-on bias — a constant offset that differs every power cycle.  A
    controller that trusts the gyro settles to a residual spin equal to it.
  • Bias instability — the bias wanders slowly with temperature and aging.
    Modeled as a first-order Gauss-Markov process: it drifts around the turn-on
    value with 1σ = the datasheet bias instability and a correlation time τ.
    This is why estimators (e.g. an MEKF) estimate the bias continuously.
  • Range — readings clip at the full-scale rate.
  • Scale-factor error and axis non-orthogonality — each axis reads a slightly
    wrong multiple of the true rate, and the three sensing axes are not quite
    perpendicular: ω_meas = (I + M) R_mis ω + bias.  They are stable for years,
    so they are calibrated on the ground from telemetry (ground/gyro.py), unlike
    the bias, which changes every power cycle and is estimated onboard (MEKF).
    Zero by default: the default suite models calibrated sensors, and the
    calibration scenario turns them on at datasheet size.

Accelerometer: in orbit everything free-falls together, so gravity is NOT
sensed.  It measures only (1) non-gravitational forces on the bus — drag, about
0.1 µg at 400 km, below MEMS noise — and (2) the motion of its own mount point
relative to the center of mass: ω̇ × p (e.g. a reaction wheel spinning the bus
up) and ω × (ω × p) (centripetal, from tumbling).  Mounted off-center, it sees
actuator activity clearly; at the center of mass it sees almost nothing.
"""

from dataclasses import dataclass
from typing import ClassVar

import numpy as np

from ..catalog import datasheet
from ..params import param
from .base import Mount, Reading, Sensor, SensorRun, Truth

DEG = np.pi / 180.0
G0 = 9.80665


@dataclass(frozen=True)
class IMU(Sensor):
    kind = 'imu'
    frame_slot = 'imu'
    label = 'IMU (gyro + accelerometer)'
    topic = 'gyroscopes_imu'
    channels = ('omega', 'accel')
    noise_fields = ('gyro_arw_deg_rthr', 'gyro_bias_instability_deg_hr', 'accel_vrw_mps_rthr')

    gyro_arw_deg_rthr: float = param(0.13, 'Gyro ARW (°/√hr)')
    gyro_bias_instability_deg_hr: float = param(2.3, 'Gyro bias instability (°/hr)')
    gyro_bias_tau_s: float = param(300.0, 'Gyro bias correlation time (s)',
                                   hint='  ← Gauss-Markov time constant; not a datasheet value')
    gyro_turn_on_bias_deg_s: float = param(0.1, 'Gyro turn-on bias 1σ (°/s)')
    gyro_range_deg_s: float = param(125.0, 'Gyro range (±°/s)')
    accel_vrw_mps_rthr: float = param(0.04, 'Accel VRW (m/s/√hr)')
    accel_bias_instability_ug: float = param(26.5, 'Accel bias instability (µg)')
    gyro_scale_factor_pct: float = param(0.0, 'Gyro scale-factor error 1σ (%)',
                                         hint='  ← per axis; 0 = calibrated')
    gyro_nonorthogonality_deg: float = param(0.0, 'Gyro axis non-orthogonality 1σ (°)',
                                             hint='  ← axis-to-axis; 0 = calibrated')

    @classmethod
    def from_datasheet(cls, product: str, mount: Mount, name='IMU', rate_hz=10.0):
        ds = datasheet(product)
        return cls(name=name, product=product, mount=mount, rate_hz=rate_hz,
                   gyro_arw_deg_rthr=ds.value('gyro_arw_deg_rthr'),
                   gyro_bias_instability_deg_hr=ds.value('gyro_bias_instability_deg_hr'),
                   gyro_turn_on_bias_deg_s=ds.value('gyro_turn_on_bias_deg_s'),
                   gyro_range_deg_s=ds.value('gyro_range_deg_s'),
                   accel_vrw_mps_rthr=ds.value('accel_vrw_mps_rthr'),
                   accel_bias_instability_ug=ds.value('accel_bias_instability_ug'))

    def start(self, rng, full_errors, hw=None):
        return _IMURun(self, rng, full_errors, hw)


class _IMURun(SensorRun):
    def __init__(self, s: IMU, rng, full_errors, hw=None):
        super().__init__(s, rng, full_errors, hw)
        self.arw = s.gyro_arw_deg_rthr * DEG / 60.0              # rad/√s
        self.vrw = s.accel_vrw_mps_rthr / 60.0                   # m/s/√s
        self.bias_sigma = s.gyro_bias_instability_deg_hr * DEG / 3600.0
        self.accel_bias_sigma = s.accel_bias_instability_ug * 1e-6 * G0
        if full_errors:
            self.turn_on = rng.normal(0.0, s.gyro_turn_on_bias_deg_s * DEG, 3)
            self.drift = rng.normal(0.0, self.bias_sigma, 3)
            self.accel_bias = rng.normal(0.0, self.accel_bias_sigma, 3)
        else:
            self.turn_on = self.drift = self.accel_bias = np.zeros(3)
        self.M = np.zeros((3, 3))          # scale factor (diagonal) + non-orthogonality (off-diagonal)
        if full_errors and s.gyro_scale_factor_pct:          # scale factor and axes: properties of the unit
            self.M += np.diag(self.hw.normal(0.0, s.gyro_scale_factor_pct / 100.0, 3))
        if full_errors and s.gyro_nonorthogonality_deg:
            self.M += (1 - np.eye(3)) * self.hw.normal(0.0, np.radians(s.gyro_nonorthogonality_deg), (3, 3))
        self.K = (np.eye(3) + self.M) @ self.R_mis    # body rate -> measured rate, before bias and noise

    @property
    def gyro_bias(self) -> np.ndarray:
        return self.turn_on + self.drift

    def measure(self, truth: Truth, dt: float) -> Reading:
        s, rng = self.sensor, self.rng
        if self.full_errors:
            decay = np.exp(-dt / s.gyro_bias_tau_s)
            self.drift = decay * self.drift + self.bias_sigma * np.sqrt(1 - decay**2) * rng.standard_normal(3)
        rate_limit = s.gyro_range_deg_s * DEG
        omega = np.clip(self.K @ truth.omega + self.gyro_bias
                        + self.arw * np.sqrt(s.rate_hz) * rng.standard_normal(3), -rate_limit, rate_limit)

        p = s.mount.position
        f_true = (truth.a_nongrav_body + np.cross(truth.omega_dot, p)
                  + np.cross(truth.omega, np.cross(truth.omega, p)))
        accel = self.R_mis @ f_true + self.accel_bias + self.vrw * np.sqrt(s.rate_hz) * rng.standard_normal(3)
        return Reading(truth.t, {'omega': omega, 'accel': accel})

    def truth_channels(self) -> dict:
        return {'gyro_bias': self.gyro_bias.copy()}

    def constant_errors(self) -> dict:
        return {'gyro_K': self.K.copy(), 'gyro_turn_on_bias': self.turn_on.copy()}
