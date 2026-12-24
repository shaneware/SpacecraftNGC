"""
Optical attitude sensors: sun sensor and star tracker.

Sun sensor — measures the Sun direction in its own frame.
  • Blind in eclipse and when the Sun is outside its field of view, so a sun
    sensor on one face sees the Sun only part of each orbit.
  • Noise rotates the measured direction by a small random angle.

Star tracker — images the star field and matches it to a catalog, giving the
full attitude directly (the most accurate attitude sensor on a CubeSat).
  • Accuracy is anisotropic: a few arcsec across the boresight, several times
    worse about it (roll), because stars move little when you roll about the
    line of sight.
  • Blinded when the Sun or the bright Earth limb is inside its keep-out cone
    (stray light floods the detector).
  • Fails above a maximum rate: stars smear into streaks during fast rotation,
    so it is useless while tumbling and only helps after detumbling.
"""

from dataclasses import dataclass

import numpy as np

from ..catalog import datasheet
from ..control.attitude_determination import noisy_sun_vector
from ..params import param
from ..utils.quaternions import dcm_to_quat, quat_mult, quat_normalize, quat_rotate, quat_rotate_inv
from .base import Mount, Reading, Sensor, SensorRun, Truth, small_rotation

ARCSEC = np.pi / (180.0 * 3600.0)
R_EARTH_M = 6378137.0


def _angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    c = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


@dataclass(frozen=True)
class SunSensor(Sensor):
    kind = 'sun_sensor'
    frame_slot = 'sun'
    label = 'Sun sensor'
    topic = 'state_estimation'
    channels = ('s',)
    noise_fields = ('accuracy_deg',)

    accuracy_deg: float = param(0.1, 'Accuracy 1σ (°)')
    fov_deg: float = param(140.0, 'Field of view, full cone (°)')

    @classmethod
    def from_datasheet(cls, product: str, mount: Mount, name='Sun sensor', rate_hz=5.0):
        ds = datasheet(product)
        return cls(name=name, product=product, mount=mount, rate_hz=rate_hz,
                   accuracy_deg=ds.value('accuracy_deg'), fov_deg=ds.value('fov_deg'))

    def start(self, rng, full_errors, hw=None):
        return _SunRun(self, rng, full_errors, hw)


class _SunRun(SensorRun):
    def measure(self, truth: Truth, dt: float) -> Reading:
        s = self.sensor
        if truth.eclipse:
            return Reading(truth.t, {}, valid=False, reason='eclipse')
        s_body = quat_rotate_inv(truth.q, truth.sun_eci)
        if s.fov_deg < 360.0 and _angle_deg(s_body, s.mount.axis) > s.fov_deg / 2:
            return Reading(truth.t, {}, valid=False, reason='Sun outside field of view')
        return Reading(truth.t, {'s': noisy_sun_vector(self.R_mis @ s_body, sigma_deg=s.accuracy_deg,
                                                       rng=self.rng)})


@dataclass(frozen=True)
class CoarseSunSensors(Sensor):
    """
    Photodiodes on every face.  Each gives a current proportional to the cosine of the
    Sun angle on its face; opposite pairs give one component of the Sun vector each, so
    together they see the Sun from any attitude.  A few degrees accurate: enough for
    sun-safe, not for fine pointing.  Blind in eclipse.  Earth albedo is not modeled.
    """
    kind = 'css'
    frame_slot = 'css'
    label = 'Coarse sun sensors'
    topic = 'sun_safe'
    channels = ('s',)
    noise_fields = ('accuracy_deg',)

    accuracy_deg: float = param(3.0, 'Accuracy 1σ (°)')

    @classmethod
    def from_datasheet(cls, product: str, mount: Mount, name='Coarse sun sensors', rate_hz=None):
        ds = datasheet(product)
        return cls(name=name, product=product, mount=mount, accuracy_deg=ds.value('accuracy_deg'),
                   rate_hz=rate_hz or ds.value('update_rate_hz'))

    def start(self, rng, full_errors, hw=None):
        return _CssRun(self, rng, full_errors, hw)


class _CssRun(SensorRun):
    def measure(self, truth: Truth, dt: float) -> Reading:
        if truth.eclipse:
            return Reading(truth.t, {}, valid=False, reason='eclipse')
        s_body = quat_rotate_inv(truth.q, truth.sun_eci)
        return Reading(truth.t, {'s': noisy_sun_vector(self.R_mis @ s_body, sigma_deg=self.sensor.accuracy_deg,
                                                       rng=self.rng)})


@dataclass(frozen=True)
class StarTracker(Sensor):
    kind = 'star_tracker'
    frame_slot = 'star'
    label = 'Star tracker'
    topic = 'star_trackers'
    channels = ('q',)
    noise_fields = ('cross_boresight_arcsec', 'roll_arcsec')

    cross_boresight_arcsec: float = param(3.0, 'Cross-boresight 1σ (arcsec)')
    roll_arcsec: float = param(20.0, 'Roll 1σ (arcsec)')
    sun_exclusion_deg: float = param(45.0, 'Sun keep-out half-cone (°)')
    earth_exclusion_deg: float = param(25.0, 'Earth-limb keep-out (°)')
    max_rate_deg_s: float = param(1.0, 'Max body rate (°/s)')

    @classmethod
    def from_datasheet(cls, product: str, mount: Mount, name='Star tracker', rate_hz=5.0):
        ds = datasheet(product)
        return cls(name=name, product=product, mount=mount, rate_hz=rate_hz,
                   cross_boresight_arcsec=ds.value('cross_boresight_arcsec'),
                   roll_arcsec=ds.value('roll_arcsec'),
                   sun_exclusion_deg=ds.value('sun_exclusion_deg'),
                   earth_exclusion_deg=ds.value('earth_exclusion_deg'),
                   max_rate_deg_s=ds.value('max_rate_deg_s'))

    def start(self, rng, full_errors, hw=None):
        return _StarRun(self, rng, full_errors, hw)


class _StarRun(SensorRun):
    def __init__(self, sensor, rng, full_errors, hw=None):
        super().__init__(sensor, rng, full_errors, hw)
        self.q_mis = dcm_to_quat(self.R_mis)     # fixed mounting error, applied to every solution

    def measure(self, truth: Truth, dt: float) -> Reading:
        s = self.sensor
        bore_eci = quat_rotate(truth.q, s.mount.axis)
        if _angle_deg(bore_eci, truth.sun_eci) < s.sun_exclusion_deg:
            return Reading(truth.t, {}, valid=False, reason='Sun in keep-out cone')
        earth_radius_deg = np.degrees(np.arcsin(min(1.0, R_EARTH_M / np.linalg.norm(truth.r_eci))))
        if _angle_deg(bore_eci, -truth.r_eci) - earth_radius_deg < s.earth_exclusion_deg:
            return Reading(truth.t, {}, valid=False, reason='Earth limb in keep-out cone')
        if np.degrees(np.linalg.norm(truth.omega)) > s.max_rate_deg_s:
            return Reading(truth.t, {}, valid=False, reason='rate too high (star smear)')

        b = s.mount.axis
        u1 = np.cross(b, [1.0, 0.0, 0.0] if abs(b[0]) < 0.9 else [0.0, 1.0, 0.0])
        u1 /= np.linalg.norm(u1)
        u2 = np.cross(b, u1)
        n = self.rng.standard_normal(3)
        err = (s.cross_boresight_arcsec * ARCSEC * (n[0] * u1 + n[1] * u2)
               + s.roll_arcsec * ARCSEC * n[2] * b)
        q_meas = quat_mult(quat_mult(truth.q, self.q_mis), small_rotation(err))
        return Reading(truth.t, {'q': quat_normalize(q_meas)})
