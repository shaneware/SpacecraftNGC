"""
Control laws available to the simulation.

Each law is a frozen dataclass whose fields are its tunable gains.  It knows:
  • its GUI label and the education topic that explains it,
  • how to start a controller for one run (`start` → per-step ActuatorCommand),
  • what "settled" means for it.

A law sees only flight-software knowledge (`ControlInputs`), never truth, and
returns an `ActuatorCommand` (fsw/messages.toml): a magnetic dipole, a wheel
torque, or both.  What the actuators actually deliver (after saturation) is
logged next to the command.  The target attitude arrives every step, so
guidance can move it.

To add a law: subclass ControlLaw, declare gains with `param`, implement
`start`, and append the class to CONTROL_LAWS.
"""

from dataclasses import dataclass
from typing import Callable, ClassVar

import numpy as np

from ..fsw.messages import ActuatorCommand
from ..params import param
from ..utils.quaternions import quat_conj, quat_mult, quat_normalize
from .bdot import BdotController
from .pd_controller import PDController


@dataclass(frozen=True)
class ControlInputs:
    """What the flight software hands the control law each step."""
    q:       np.ndarray   # estimated attitude (body → ECI)
    omega:   np.ndarray   # estimated body rate (rad/s)
    B_body:  np.ndarray   # field estimate (T)
    h_wheels_body: np.ndarray  # stored wheel momentum, body frame (N·m·s); wheel tachometers
    dt:      float        # control period (s)
    q_target: np.ndarray  # commanded attitude (body → ECI)


ControlStep = Callable[[ControlInputs], ActuatorCommand]


def _clip_norm(v: np.ndarray, limit: float) -> np.ndarray:
    n = np.linalg.norm(v)
    return v * (limit / n) if n > limit else v


def _rate_settling(t, omega_hist, threshold):
    hits = np.nonzero(np.linalg.norm(omega_hist, axis=1) < threshold)[0]
    return t[hits[0]] if len(hits) else None


@dataclass(frozen=True)
class ControlLaw:
    key:   ClassVar[str]
    label: ClassVar[str]
    topic: ClassVar[str]

    def start(self, cfg) -> ControlStep:
        """Fresh controller state for one run; returns step(inputs) → ActuatorCommand."""
        raise NotImplementedError

    def settling_time(self, t: np.ndarray, omega_hist: np.ndarray,
                      angle_err_hist: np.ndarray):
        """First time the run counts as settled: attitude error < 5° (t=0 excluded)."""
        hits = np.nonzero(angle_err_hist[1:] < 5.0)[0]
        return t[hits[0] + 1] if len(hits) else None


@dataclass(frozen=True)
class FreeTumble(ControlLaw):
    key = 'none'
    label = 'Free tumble (no control)'
    topic = 'attitude_dynamics'

    def start(self, cfg) -> ControlStep:
        return lambda inputs: ActuatorCommand()


@dataclass(frozen=True)
class BdotDetumble(ControlLaw):
    key = 'bdot'
    label = 'B-dot Detumbling'
    topic = 'bdot_control'

    gain:  float = param(5e4, 'B-dot Gain k (A·m²·s/T)')
    m_max: float = param(0.2, 'B-dot m_max (A·m²)')
    settle_threshold: float = param(0.01, 'B-dot settle |ω| (rad/s)',
                                    hint="  ← threshold for 'detumbled'")

    def start(self, cfg) -> ControlStep:
        ctrl = BdotController(gain=self.gain, m_max=self.m_max)
        return lambda inputs: ActuatorCommand(dipole=ctrl.compute(inputs.B_body, inputs.dt))

    def settling_time(self, t, omega_hist, angle_err_hist):
        """Detumbled: first time |ω| drops below the threshold."""
        return _rate_settling(t, omega_hist, self.settle_threshold)


@dataclass(frozen=True)
class GyroRateDamping(ControlLaw):
    """
    Detumble with a gyro instead of differentiating the field:
        m = k (ω × B) / |B|²   →   τ = m × B = −k ω⊥
    i.e. a damper on the rate component the rods can act on.  Faster and smoother
    than B-dot when the gyro is good; with a biased gyro it settles to a residual
    spin equal to the bias.
    """
    key = 'rate_damping'
    label = 'Gyro Rate Damping'
    topic = 'gyroscopes_imu'

    gain: float = param(1e-4, 'Rate-damping gain k (N·m·s)')
    m_max: float = param(0.2, 'Rate-damping m_max (A·m²)')
    settle_threshold: float = param(0.01, 'Rate-damping settle |ω| (rad/s)')

    def start(self, cfg) -> ControlStep:
        def step(inputs: ControlInputs) -> ActuatorCommand:
            B2 = np.dot(inputs.B_body, inputs.B_body)
            if B2 < 1e-20:
                return ActuatorCommand()
            m = self.gain * np.cross(inputs.omega, inputs.B_body) / B2
            return ActuatorCommand(dipole=_clip_norm(m, self.m_max))
        return step

    def settling_time(self, t, omega_hist, angle_err_hist):
        return _rate_settling(t, omega_hist, self.settle_threshold)


@dataclass(frozen=True)
class PDPointing(ControlLaw):
    key = 'pd'
    label = 'PD Pointing Control'
    topic = 'pd_control'

    kp: float = param(5e-4, 'PD Kp (N·m)')
    kd: float = param(5e-3, 'PD Kd (N·m·s)')

    def start(self, cfg) -> ControlStep:
        ctrl = PDController(Kp=self.kp, Kd=self.kd)

        def step(inputs: ControlInputs) -> ActuatorCommand:
            ctrl.set_target(inputs.q_target)
            m_cmd, _, _, _ = ctrl.compute_command(inputs.q, inputs.omega, inputs.B_body)
            return ActuatorCommand(dipole=m_cmd)
        return step


@dataclass(frozen=True)
class PDWheels(ControlLaw):
    """
    Three-axis pointing with reaction wheels, momentum dumping with magnetorquers.

      τ_wheels = −sat(Kp·q_e,vec) − Kd·ω + ω × (I·ω + h_wheels)
      m_dump   = k_dump (h_wheels × B) / |B|²

    The last torque term cancels gyroscopic coupling.  The dump dipole gives an
    external torque −k_dump·h⊥ that bleeds stored wheel momentum.

    sat() caps the proportional term at Kd·ω_max, so a large error produces a
    steady slew at ω_max instead of a fast spin.  This keeps the rate below the
    star tracker's smear limit, so it keeps its fix while slewing.
    """
    key = 'pd_wheels'
    label = 'PD Pointing (reaction wheels)'
    topic = 'reaction_wheels'

    kp: float = param(2e-3, 'Wheel PD Kp (N·m)')
    kd: float = param(1.2e-2, 'Wheel PD Kd (N·m·s)')
    k_dump: float = param(5e-4, 'Momentum dump gain (1/s)')
    m_max: float = param(0.2, 'Dump m_max (A·m²)')
    max_slew_deg_s: float = param(0.5, 'Max slew rate (°/s)',
                                  hint='  ← keep below the star tracker rate limit')

    def start(self, cfg) -> ControlStep:
        I = cfg.spacecraft.I
        p_limit = self.kd * np.radians(self.max_slew_deg_s)

        def step(inputs: ControlInputs) -> ActuatorCommand:
            q_e = quat_mult(quat_conj(quat_normalize(inputs.q_target)), inputs.q)
            if q_e[3] < 0:
                q_e = -q_e
            w, h = inputs.omega, inputs.h_wheels_body
            tau = -_clip_norm(self.kp * q_e[:3], p_limit) - self.kd * w + np.cross(w, I @ w + h)
            B2 = np.dot(inputs.B_body, inputs.B_body)
            dump = self.k_dump * np.cross(h, inputs.B_body) / B2 if B2 > 1e-20 else np.zeros(3)
            return ActuatorCommand(dipole=_clip_norm(dump, self.m_max), wheel_torque=tau)
        return step


@dataclass(frozen=True)
class CalibrationManeuver(ControlLaw):
    """
    Sinusoidal body rates about all three axes, driven by the reaction wheels:
    the excitation a ground gyro calibration needs (ground/gyro.py).

        ω_cmd,i(t) = A·sin(2π t / P_i + φ_i),   P = (1, 1.37, 1.81) × period

    The three periods share no common multiple, so the rate vector sweeps many
    directions, and it changes faster than the gyro bias drifts, so a fit can
    tell scale factor from bias.  A free tumble slow enough for the star
    tracker changes its rates over tens of minutes: too slow.  The rods stay
    off, so the magnetometer sees only Earth's field.

    Wheel torque: τ = I ω̇_cmd − Kd (ω − ω_cmd) + ω × (Iω + h).
    """
    key = 'cal_maneuver'
    label = 'Calibration maneuver (reaction wheels)'
    topic = 'ground_calibration'

    rate_deg_s: float = param(0.5, 'Rate amplitude per axis (°/s)',
                              hint='  ← peak |ω| = √3 × this: keep below the star tracker limit')
    period_s: float = param(120.0, 'Base period (s)')
    kd: float = param(1.2e-2, 'Rate-tracking Kd (N·m·s)')

    def start(self, cfg) -> ControlStep:
        I = cfg.spacecraft.I
        A = np.radians(self.rate_deg_s)
        w_freq = 2 * np.pi / (self.period_s * np.array([1.0, 1.37, 1.81]))
        phase = np.array([0.0, 1.0, 2.0])
        clock = [0.0]

        def step(inputs: ControlInputs) -> ActuatorCommand:
            t = clock[0]
            clock[0] += inputs.dt
            w_cmd = A * np.sin(w_freq * t + phase)
            w_dot_cmd = A * w_freq * np.cos(w_freq * t + phase)
            w, h = inputs.omega, inputs.h_wheels_body
            tau = I @ w_dot_cmd - self.kd * (w - w_cmd) + np.cross(w, I @ w + h)
            return ActuatorCommand(dipole=np.zeros(3), wheel_torque=tau)
        return step

    def settling_time(self, t, omega_hist, angle_err_hist):
        return None          # a maneuver, not a regulator: nothing settles


CONTROL_LAWS: tuple[type[ControlLaw], ...] = (FreeTumble, BdotDetumble, GyroRateDamping,
                                               PDPointing, PDWheels, CalibrationManeuver)
