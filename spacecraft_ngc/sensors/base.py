"""
What every sensor model shares.

The simulation keeps two worlds apart:
  • Truth — the real state of the spacecraft (`Truth`, built by the simulation).
  • Flight software — sees only `Reading`s produced by sensor models.

A sensor is configuration (a frozen dataclass: product, mount, rate, error
parameters).  `start(rng, full_errors, hw)` creates its per-run state and returns a
`SensorRun` whose
`sample(truth)` returns a new Reading when one is due, or None between samples.
A Reading may be invalid (sensor blinded, in eclipse, rate too high); `reason`
says why, so the GUI and the education panel can explain it.

Each sensor draws from its own random stream, so adding a sensor never changes
another sensor's noise.

Two kinds of error, two streams.  Errors fixed when the unit was built and mounted
(misalignment, hard and soft iron, gyro scale factor and axis non-orthogonality) belong
to the hardware: they are the same every time the spacecraft flies, which is what makes
calibrating them worthwhile.  They are drawn from `hw`.  Errors that change at every
power-on or every sample (turn-on bias, bias drift, noise) are drawn from `rng`.  With no
`hw` stream (SimConfig.hardware_seed None) both come from `rng`: a new unit every run.
"""

from dataclasses import dataclass, field
from typing import ClassVar, Optional

import numpy as np

from ..params import param


@dataclass(frozen=True)
class Mount:
    """Where a component sits on the bus and which way it looks (body frame)."""
    location: str = 'Internal'
    position_m: tuple = (0.0, 0.0, 0.0)    # from the center of mass
    boresight: tuple = (0.0, 0.0, 1.0)     # unit vector: sensitive / viewing axis

    @property
    def position(self) -> np.ndarray:
        return np.asarray(self.position_m, float)

    @property
    def axis(self) -> np.ndarray:
        b = np.asarray(self.boresight, float)
        return b / np.linalg.norm(b)


@dataclass(frozen=True)
class Truth:
    """The real state at one instant; only sensor models and logging may read it."""
    t: float
    r_eci: np.ndarray
    v_eci: np.ndarray
    q: np.ndarray               # body → ECI
    omega: np.ndarray           # body rate (rad/s)
    omega_dot: np.ndarray       # body angular acceleration (rad/s²)
    B_body: np.ndarray          # geomagnetic field, body frame (T)
    sun_eci: np.ndarray         # unit vector to the Sun
    eclipse: bool
    a_nongrav_body: np.ndarray  # non-gravitational acceleration of the CoM, body (m/s²)
    rod_dipoles: tuple = ()     # ((position_body, dipole_body), ...) of energized rods
    earth_angle: float = 0.0    # Greenwich sidereal angle (rad): ECI → Earth-fixed is a turn by this about z


@dataclass(frozen=True)
class Reading:
    t: float
    values: dict                # channel -> ndarray
    valid: bool = True
    reason: str = ''            # why invalid


def small_rotation(rotvec: np.ndarray) -> np.ndarray:
    """Quaternion [x,y,z,w] of a rotation vector (rad)."""
    angle = np.linalg.norm(rotvec)
    if angle < 1e-15:
        return np.array([0., 0., 0., 1.])
    axis = rotvec / angle
    return np.concatenate([axis * np.sin(angle / 2), [np.cos(angle / 2)]])


def misalignment_matrix(deg: float, rng: np.random.Generator) -> np.ndarray:
    """Fixed installation misalignment: a rotation of `deg` about a random axis."""
    if deg == 0.0:
        return np.eye(3)
    axis = rng.standard_normal(3)
    axis /= np.linalg.norm(axis)
    a = np.radians(deg)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


@dataclass(frozen=True)
class Sensor:
    kind:  ClassVar[str]           # catalog kind
    label: ClassVar[str]           # GUI type name
    topic: ClassVar[str]           # education topic
    channels: ClassVar[tuple]      # reading channels this sensor produces
    frame_slot: ClassVar[str]      # SensorFrame prefix: channel c travels as f'{frame_slot}_{c}'
    noise_fields: ClassVar[tuple] = ()   # random-error parameters Monte Carlo disperses

    name: str = ''
    product: str = ''
    mount: Mount = field(default_factory=Mount)
    enabled: bool = True
    rate_hz: float = param(10.0, 'Sample rate (Hz)')
    misalignment_deg: float = param(0.0, 'Install misalignment (°)',
                                    hint='  ← mounting error; not a datasheet value')

    def start(self, rng: np.random.Generator, full_errors: bool, hw: np.random.Generator = None) -> 'SensorRun':
        raise NotImplementedError


class SensorRun:
    """Per-run state of one sensor; subclasses implement `measure`."""

    def __init__(self, sensor: Sensor, rng: np.random.Generator, full_errors: bool, hw: np.random.Generator = None):
        self.sensor = sensor
        self.rng = rng                                  # per run: noise, turn-on bias
        self.hw = rng if hw is None else hw             # per unit: errors fixed at build and mounting
        self.full_errors = full_errors
        self.R_mis = misalignment_matrix(sensor.misalignment_deg, self.hw) if full_errors else np.eye(3)
        self._next_t = 0.0
        self._last_t = None

    def sample(self, truth: Truth) -> Optional[Reading]:
        """A new Reading if one is due at truth.t, else None."""
        if truth.t + 1e-9 < self._next_t:
            return None
        dt = (truth.t - self._last_t) if self._last_t is not None else 1.0 / self.sensor.rate_hz
        self._last_t = truth.t
        self._next_t = truth.t + 1.0 / self.sensor.rate_hz
        return self.measure(truth, max(dt, 1e-6))

    def measure(self, truth: Truth, dt: float) -> Reading:
        raise NotImplementedError

    def truth_channels(self) -> dict:
        """Hidden error states worth plotting next to the readings (e.g. the true gyro bias)."""
        return {}

    def constant_errors(self) -> dict:
        """This run's fixed errors (e.g. the gyro's scale and alignment matrix), to grade calibration against."""
        return {'R_mis': self.R_mis.copy()}
