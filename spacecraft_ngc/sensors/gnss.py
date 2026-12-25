"""
GNSS receiver: position, velocity and time from the navigation satellites.

What a receiver reports.  A fix is the position and velocity of the antenna at one
instant (the fix epoch, on GNSS time) in the Earth-fixed frame (ECEF, WGS-84), not in
ECI.  The message reaches the flight computer a little later (the latency), so the
flight software must carry the fix from its epoch to the present and turn it into ECI.
At 7.6 km/s, 0.1 s of latency ignored is 760 m of error.

Errors.  A single-frequency receiver's position error in low Earth orbit comes mostly
from the ionosphere and the broadcast ephemeris and clocks.  These change over minutes,
so they are modelled as a first-order Gauss-Markov process (a random error that decays
toward zero with time constant τ and is renewed by noise), plus a small white part:

    b(k+1) = e^(−Δt/τ) b(k) + σ_b √(1 − e^(−2Δt/τ)) w,     w ~ N(0, 1)

Errors that are correlated over minutes do not average away inside a filter: ten fixes
in ten seconds carry nearly the same b.  The filter must be told so (its measurement
noise), or it believes itself more accurate than it is.

Geometry.  The antenna is a patch on one face and sees one hemisphere.  The number of
satellites in view falls as the antenna turns away from the zenith, and a fix needs at
least four (three position coordinates and the receiver clock).  Fewer satellites, worse
geometry: the noise grows with the position dilution of precision (PDOP), here
PDOP = PDOP_full · √((n_max − 3)/(n − 3)).  The receiver reports its PDOP with each fix,
so the flight software can weight the fix.  Here PDOP scales the white noise and the
velocity noise; the slow error is left at its full-sky size (a simplification: in a real
receiver PDOP scales every range error).

Acquisition.  From a cold start (no almanac, ephemeris, position or time) the first fix
takes tens of seconds.  A short loss of signal is reacquired in under a second; after a
longer loss the receiver needs a hot start.

Not modelled: the receiver clock and time error (5 ns), multipath, the lever arm from the
centre of mass to the antenna (centimetres here), selective tracking per constellation.
"""

from dataclasses import dataclass

import numpy as np

from ..catalog import datasheet
from ..params import param
from ..physics.orbit import MU_EARTH
from ..utils.quaternions import quat_rotate
from .base import Mount, Reading, Sensor, SensorRun, Truth

OMEGA_EARTH = 7.2921150e-5      # rad/s, sidereal


def eci_to_ecef(r_eci: np.ndarray, v_eci: np.ndarray, earth_angle: float) -> tuple[np.ndarray, np.ndarray]:
    """Position and velocity in the Earth-fixed frame.  The velocity loses the Earth's rotation,
    ω × r (about 500 m/s at the equator at 500 km): a receiver's velocity is relative to the ground."""
    c, s = np.cos(earth_angle), np.sin(earth_angle)
    R = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    w_cross_r = OMEGA_EARTH * np.array([-r_eci[1], r_eci[0], 0.0])
    return R @ r_eci, R @ (v_eci - w_cross_r)


@dataclass(frozen=True)
class GnssReceiver(Sensor):
    kind = 'gnss'
    frame_slot = 'gnss'
    label = 'GNSS receiver'
    topic = 'gnss_errors'
    channels = ('t', 'r', 'v', 'sats', 'pdop')
    noise_fields = ('corr_sigma_m', 'white_sigma_m', 'velocity_sigma_mps')

    rate_hz: float = param(1.0, 'Fix rate (Hz)')
    corr_sigma_m: float = param(1.5, 'Slow position error 1σ per axis (m)',
                                hint='  ← ionosphere, ephemeris: varies over minutes')
    corr_time_s: float = param(600.0, 'Slow error time constant (s)')
    white_sigma_m: float = param(0.5, 'Position noise 1σ per axis (m)')
    velocity_sigma_mps: float = param(0.03, 'Velocity noise 1σ per axis (m/s)')
    latency_s: float = param(0.1, 'Latency, fix epoch to message (s)')
    time_sigma_ns: float = param(5.0, 'PPS timing error 1σ (ns)', hint='  ← the C&DH clock locks to this pulse')
    max_sats: int = param(12, 'Satellites in view, antenna at zenith')
    pdop_full_sky: float = param(1.5, 'PDOP with the antenna at zenith', hint='  ← the noise above is quoted here')
    min_sats: int = param(4, 'Satellites needed for a fix')
    cold_start: bool = param(False, 'Cold start at t = 0', hint='  ← separation: no almanac or position yet')
    ttff_cold_s: float = param(34.0, 'Time to first fix, cold (s)')
    ttff_hot_s: float = param(20.0, 'Time to first fix, hot (s)')
    reacquisition_s: float = param(0.5, 'Reacquisition after a brief loss (s)')
    brief_loss_s: float = param(10.0, 'Longest loss reacquired without a hot start (s)')

    @classmethod
    def from_datasheet(cls, product: str, mount: Mount, name='GNSS receiver', rate_hz=1.0):
        ds = datasheet(product)
        return cls(name=name, product=product, mount=mount, rate_hz=rate_hz,
                   corr_sigma_m=ds.value('position_rms_m'), corr_time_s=ds.value('error_correlation_s'),
                   velocity_sigma_mps=ds.value('velocity_rms_mps'), latency_s=ds.value('latency_s'),
                   time_sigma_ns=ds.value('time_rms_ns'),
                   ttff_cold_s=ds.value('ttff_cold_s'), ttff_hot_s=ds.value('ttff_hot_s'),
                   reacquisition_s=ds.value('reacquisition_s'))

    def satellites(self, off_zenith_rad: float) -> int:
        """Satellites in view with the antenna this far from the zenith: all of them overhead, half
        with the antenna on the horizon, none facing the Earth."""
        return int(np.floor(self.max_sats * (1.0 + np.cos(off_zenith_rad)) / 2.0 + 0.5))

    def start(self, rng, full_errors, hw=None):
        return _GnssRun(self, rng, full_errors, hw)


class _GnssRun(SensorRun):
    def __init__(self, sensor, rng, full_errors, hw=None):
        super().__init__(sensor, rng, full_errors, hw)
        s = sensor
        self.b = rng.normal(0.0, s.corr_sigma_m, 3) if full_errors else np.zeros(3)
        self.locked_at = s.ttff_cold_s if s.cold_start else 0.0     # first fix possible from here
        self.lost_at = None                                         # when the satellites went out of view

    def measure(self, truth: Truth, dt: float) -> Reading:
        s = self.sensor
        zenith = truth.r_eci / np.linalg.norm(truth.r_eci)
        bore = quat_rotate(truth.q, s.mount.axis)
        n = s.satellites(float(np.arccos(np.clip(bore @ zenith, -1.0, 1.0))))
        if self.full_errors:
            a = np.exp(-dt / s.corr_time_s)
            self.b = a * self.b + s.corr_sigma_m * np.sqrt(1.0 - a * a) * self.rng.standard_normal(3)
        if n < s.min_sats:
            if self.lost_at is None:
                self.lost_at = truth.t
            return Reading(truth.t, {'sats': n}, valid=False, reason=f'{n} satellites in view: no fix')
        if self.lost_at is not None:
            outage = truth.t - self.lost_at
            self.lost_at = None
            self.locked_at = max(self.locked_at, truth.t + (s.reacquisition_s if outage <= s.brief_loss_s
                                                            else s.ttff_hot_s))
        if truth.t < self.locked_at:
            return Reading(truth.t, {'sats': n}, valid=False, reason='acquiring')

        # The fix is of the instant `latency` ago: step the truth back (a short Taylor step is
        # exact to millimetres over 0.1 s), and turn the Earth back with it.
        L = s.latency_s
        r, v = truth.r_eci, truth.v_eci
        accel = -MU_EARTH / np.linalg.norm(r) ** 3 * r
        r_fix, v_fix = r - v * L + 0.5 * accel * L * L, v - accel * L
        r_ecef, v_ecef = eci_to_ecef(r_fix, v_fix, truth.earth_angle - OMEGA_EARTH * L)
        dop = np.sqrt((s.max_sats - 3.0) / (n - 3.0))           # noise against the full sky
        r_err = self.b + dop * s.white_sigma_m * self.rng.standard_normal(3)
        v_err = dop * s.velocity_sigma_mps * self.rng.standard_normal(3)
        return Reading(truth.t, {'t': truth.t - L, 'r': r_ecef + r_err, 'v': v_ecef + v_err, 'sats': n,
                                 'pdop': s.pdop_full_sky * dop})

    def truth_channels(self) -> dict:
        return {'slow_error_m': self.b.copy()}
