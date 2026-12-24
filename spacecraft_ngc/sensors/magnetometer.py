"""
Three-axis magnetometer.

Error sources (cause → effect):
  • Noise — sensor electronics; sets how finely B-dot can estimate dB/dt.
  • Hard-iron bias — permanently magnetized parts near the sensor add a constant
    field.  B-dot sees a constant as zero rate, but attitude determination
    (TRIAD/QUEST) points the wrong way.  Installation dependent: calibrate on orbit.
  • Soft iron and gain error — permeable metal nearby bends the field, and each
    axis has its own gain, so the sensor reads (I + S) B with S a symmetric
    matrix.  A full turn of the bus traces an ellipsoid, not a sphere.
  • Misalignment — the sensor axes are not exactly the body axes.
  Hard iron, soft iron and misalignment are stable, so they are calibrated from
  telemetry on the ground (ground/magnetometer.py).  Zero by default: the
  default suite models a calibrated sensor.
  • Magnetorquer interference — an energized rod is a magnet.  Its dipole field
    at the sensor, B = μ0/4π · (3(m·r̂)r̂ − m)/|r|³, can exceed Earth's field
    (≈ 40 µT for a 0.2 A·m² rod 10 cm away vs ≈ 30 µT geomagnetic).  Real
    missions mount the sensor on a boom or turn the rods off while sampling
    ("duty cycling").  `sees_rods=True` models a sensor sampled while rods are
    on, so you can watch B-dot fail.
"""

from dataclasses import dataclass

import numpy as np

from ..catalog import datasheet
from ..params import param
from .base import Mount, Reading, Sensor, SensorRun, Truth

MU0_OVER_4PI = 1e-7


def dipole_field(dipole: np.ndarray, r: np.ndarray) -> np.ndarray:
    """Field (T) of a magnetic dipole (A·m²) at offset r (m) from it."""
    d = np.linalg.norm(r)
    if d < 1e-3:
        return np.zeros(3)
    r_hat = r / d
    return MU0_OVER_4PI * (3 * np.dot(dipole, r_hat) * r_hat - dipole) / d**3


@dataclass(frozen=True)
class Magnetometer(Sensor):
    kind = 'magnetometer'
    frame_slot = 'mag'
    label = 'Magnetometer'
    topic = 'magnetometers'
    channels = ('B',)
    noise_fields = ('noise_nT',)

    noise_nT: float = param(15.0, 'Noise 1σ (nT)')
    hard_iron_nT: float = param(0.0, 'Hard-iron bias (nT)',
                                hint='  ← nearby magnetized parts; installation dependent')
    soft_iron_pct: float = param(0.0, 'Soft-iron and gain error 1σ (%)',
                                 hint='  ← symmetric distortion; installation dependent')
    sees_rods: bool = param(False, 'Sampled while rods are on')

    @classmethod
    def from_datasheet(cls, product: str, mount: Mount, name='Magnetometer', rate_hz=10.0):
        return cls(name=name, product=product, mount=mount, rate_hz=rate_hz,
                   noise_nT=datasheet(product).value('noise_nT'))

    def start(self, rng, full_errors, hw=None):
        return _MagRun(self, rng, full_errors, hw)


class _MagRun(SensorRun):
    def __init__(self, s: Magnetometer, rng, full_errors, hw=None):
        super().__init__(s, rng, full_errors, hw)
        if full_errors and s.hard_iron_nT:                # hard and soft iron: properties of the unit
            direction = self.hw.standard_normal(3)
            self.hard_iron = s.hard_iron_nT * 1e-9 * direction / np.linalg.norm(direction)
        else:
            self.hard_iron = np.zeros(3)
        S = np.zeros((3, 3))
        if full_errors and s.soft_iron_pct:
            S = self.hw.normal(0.0, s.soft_iron_pct / 100.0, (3, 3))
            S = (S + S.T) / 2.0
        self.A = (np.eye(3) + S) @ self.R_mis       # body field -> measured field, before bias and noise

    def measure(self, truth: Truth, dt: float) -> Reading:
        s = self.sensor
        B = truth.B_body
        if s.sees_rods:
            p = s.mount.position
            B = B + sum((dipole_field(m, p - pos) for pos, m in truth.rod_dipoles), np.zeros(3))
        if self.full_errors:
            B = self.A @ B + self.hard_iron
        return Reading(truth.t, {'B': B + self.rng.standard_normal(3) * (s.noise_nT * 1e-9)})

    def constant_errors(self) -> dict:
        return {'mag_A': self.A.copy(), 'mag_hard_iron': self.hard_iron.copy()}
