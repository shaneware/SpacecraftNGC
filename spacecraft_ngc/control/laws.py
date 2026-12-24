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
from ..utils.quaternions import quat_conj, quat_mult, quat_normalize, quat_rotate_inv
from . import design
from .bdot import BdotController
from .pd_controller import PDController
from .pointing import PointingController


@dataclass(frozen=True)
class ControlInputs:
    """What the flight software hands the control law each step."""
    q:       np.ndarray   # estimated attitude (body → ECI)
    omega:   np.ndarray   # estimated body rate (rad/s)
    B_body:  np.ndarray   # field estimate (T)
    h_wheels_body: np.ndarray  # stored wheel momentum, body frame (N·m·s); wheel tachometers
    dt:      float        # control period (s)
    q_target: np.ndarray  # commanded attitude (body → ECI): the guidance reference in modes
    omega_ref: np.ndarray = None      # reference rate, reference axes (rad/s); None = 0
    omega_dot_ref: np.ndarray = None  # reference acceleration, reference axes (rad/s²); None = 0
    sun_body: np.ndarray = None       # Sun direction, body axes, from the sun sensors; None = not seen
    r_eci: np.ndarray = None          # spacecraft position, ECI (m), from navigation; None = unknown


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

    With guidance (fsw/guidance.py) the target moves: the law then tracks the reference
    rate and adds the torque the reference's acceleration needs (feedforward):

      τ_wheels = −sat(Kp·q_e,vec) − Kd·(ω − ω_ref) + I·ω̇_ref + ω × (I·ω + h_wheels)

    with ω_ref and ω̇_ref rotated from reference axes into body axes.  Feedforward
    supplies the torque a slew needs before any error builds up, so the feedback terms
    only correct what the model got wrong.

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
            if inputs.omega_ref is None:
                tau = -_clip_norm(self.kp * q_e[:3], p_limit) - self.kd * w + np.cross(w, I @ w + h)
            else:
                w_ref = quat_rotate_inv(q_e, inputs.omega_ref)          # reference axes → body axes
                w_dot_ref = quat_rotate_inv(q_e, inputs.omega_dot_ref)
                tau = (-_clip_norm(self.kp * q_e[:3], p_limit) - self.kd * (w - w_ref) + I @ w_dot_ref
                       + np.cross(w, I @ w + h))
            B2 = np.dot(inputs.B_body, inputs.B_body)
            dump = self.k_dump * np.cross(h, inputs.B_body) / B2 if B2 > 1e-20 else np.zeros(3)
            return ActuatorCommand(dipole=_clip_norm(dump, self.m_max), wheel_torque=tau)
        return step


@dataclass(frozen=True)
class WheelPointing(ControlLaw):
    """
    Base of the laws that run the flight software's gain-matrix controller
    (control/pointing.py).  Subclasses differ only in how the ground designs
    Kp, Ki and Kd (control/design.py); the flight code is the same.
    """
    k_dump: float = param(5e-4, 'Momentum dump gain (1/s)')
    m_max: float = param(0.2, 'Dump m_max (A·m²)')
    max_slew_deg_s: float = param(0.5, 'Max slew rate (°/s)',
                                  hint='  ← keep below the star tracker rate limit')
    i_zone_deg: float = param(1.0, 'Integrate errors below (°)', hint='  ← anti-windup: larger errors are not summed')
    i_max_Nm: float = param(1e-4, 'Integral torque limit (N·m)', hint='  ← ~50× the RefSat-6 disturbance')
    ff_gravity: bool = param(False, 'Feedforward: gravity gradient')
    ff_dipole: bool = param(False, 'Feedforward: residual dipole')
    dipole_est_Am2: tuple = param((0.0, 0.0, 0.0), 'Residual dipole estimate (A·m²)',
                                  hint='  ← from a ground magnetic test; used by the feedforward')

    def matrices(self, I: np.ndarray, dt: float):
        """(Kp, Ki, Kd) for this inertia and flight-software step."""
        raise NotImplementedError

    def gains(self, cfg) -> design.PointingGains:
        """The ground design for this run: what the parameter table uplinks."""
        I = np.asarray(cfg.spacecraft.I, float)
        Kp, Ki, Kd = self.matrices(I, cfg.steps()[0])
        tau_sat = min((w.tau_max for w in cfg.wheels.wheels), default=np.inf)
        return design.PointingGains(Kp, Ki, Kd, design.rate_limit(Kd, np.radians(self.max_slew_deg_s)),
                                    np.radians(self.i_zone_deg), self.i_max_Nm, float(tau_sat),
                                    self.k_dump, self.m_max, self.ff_gravity, self.ff_dipole,
                                    np.asarray(self.dipole_est_Am2, float))

    def start(self, cfg) -> ControlStep:
        return PointingController(self.gains(cfg), cfg.spacecraft.I)


@dataclass(frozen=True)
class PIDWheels(WheelPointing):
    """
    PID by pole placement: the closed loop gets a damped pair at ωn (damping ζ)
    and a real pole at p = ratio·ωn for the integral (control/design.pid_gains).

      Kd = I (2ζωn + p),   Kp = I (ωn² + 2ζωn p),   Ki = I ωn² p

    ωn sets how fast errors decay (about 4/(ζωn) seconds to 2%); p sets how fast
    the integral learns a constant disturbance.  Keep p well below ωn, or the
    integral's phase lag erodes the stability margin.
    """
    key = 'pid_wheels'
    label = 'PID Pointing (reaction wheels)'
    topic = 'pid_control'

    # Defaults from the Phase 5 gain trade (analysis/gain_design.py): the most accurate design
    # within 90% of the RPE and smear-rate limits, pooled over noise draws.
    wn_rad_s: float = param(0.11, 'Bandwidth ωn (rad/s)', hint='  ← keep ωn·dt well below 1')
    zeta: float = param(0.5, 'Damping ratio ζ')
    int_ratio: float = param(0.25, 'Integral pole p / ωn', hint='  ← 0 gives PD')

    def matrices(self, I, dt):
        return design.pid_gains(I, self.wn_rad_s, self.zeta, self.int_ratio)


@dataclass(frozen=True)
class PDGainWheels(WheelPointing):
    """The Phase 1 PD gains (τ = −kp·q_vec − kd·ω) run through the gain-matrix controller.
    The mode manager's 'PD' choice; not listed in the GUI, where PDWheels is the PD law."""
    key = 'pd_gain_wheels'
    label = 'PD (gain matrices)'
    topic = 'reaction_wheels'

    kp: float = param(2e-3, 'PD Kp (N·m, on q_vec)')
    kd: float = param(1.2e-2, 'PD Kd (N·m·s)')

    def matrices(self, I, dt):
        return design.pd_gains(self.kp, self.kd)


@dataclass(frozen=True)
class LQRWheels(WheelPointing):
    """
    Linear-quadratic regulator: the ground solves the discrete Riccati equation at
    the flight-software step for gains that minimize Σ xᵀQx + uᵀRu, x = [∫e, e, ω].
    Bryson's rule: each weight is 1/(largest acceptable value)².  Tighter angle →
    stiffer loop; cheaper torque → stiffer loop; the gains follow from the priorities.
    """
    key = 'lqr_wheels'
    label = 'LQR Pointing (reaction wheels)'
    topic = 'lqr_control'

    angle_max_deg: float = param(0.1, 'Acceptable attitude error (°)')
    rate_max_deg_s: float = param(0.02, 'Acceptable rate error (°/s)')
    int_max_deg_s: float = param(3.0, 'Acceptable error integral (°·s)')
    torque_max_Nm: float = param(3e-6, 'Acceptable torque (N·m)', hint='  ← about the disturbance torque')

    def matrices(self, I, dt):
        return design.lqr_gains(I, dt, np.radians(self.angle_max_deg), np.radians(self.rate_max_deg_s),
                                np.radians(self.int_max_deg_s), self.torque_max_Nm)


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

    The maneuver is an attitude profile, not only a rate profile.  The reference
    q_ref starts at the attitude estimate of the first step and is integrated from
    ω_cmd on board; the law tracks it:

        τ = I ω̇_cmd − Kd (ω − ω_cmd) − Kp e + ω × (Iω + h),   e = 2·vec(q_ref⁻¹ ⊗ q)

    Tracking rate alone lets the attitude drift with every rate error (an uncalibrated
    gyro's bias and scale factor), so where the star tracker looks, and how long Earth
    and Sun block it, would differ from pass to pass.  The attitude term makes the
    pass the same each time it is flown, so it can be planned against the keep-out cones.
    """
    key = 'cal_maneuver'
    label = 'Calibration maneuver (reaction wheels)'
    topic = 'ground_calibration'

    rate_deg_s: float = param(0.5, 'Rate amplitude per axis (°/s)',
                              hint='  ← peak |ω| = √3 × this: keep below the star tracker limit')
    period_s: float = param(120.0, 'Base period (s)')
    kd: float = param(1.2e-2, 'Rate-tracking Kd (N·m·s)')
    kp: float = param(1e-3, 'Attitude-tracking Kp (N·m/rad)', hint='  ← 0: rates only, the attitude drifts')

    def start(self, cfg) -> ControlStep:
        I = cfg.spacecraft.I
        A = np.radians(self.rate_deg_s)
        w_freq = 2 * np.pi / (self.period_s * np.array([1.0, 1.37, 1.81]))
        phase = np.array([0.0, 1.0, 2.0])
        state = {'t': 0.0, 'q_ref': None}

        def step(inputs: ControlInputs) -> ActuatorCommand:
            t = state['t']
            state['t'] += inputs.dt
            if state['q_ref'] is None:
                state['q_ref'] = np.asarray(inputs.q, float).copy()
            q_ref = state['q_ref']
            w_cmd = A * np.sin(w_freq * t + phase)
            w_dot_cmd = A * w_freq * np.cos(w_freq * t + phase)
            w, h = inputs.omega, inputs.h_wheels_body
            dq = quat_mult(quat_conj(q_ref), inputs.q)
            e = 2.0 * (dq[:3] if dq[3] >= 0 else -dq[:3])
            tau = I @ w_dot_cmd - self.kd * (w - w_cmd) - self.kp * e + np.cross(w, I @ w + h)
            # advance the reference by the commanded rotation over this step: each axis's
            # exact integral of A·sin(f t + φ), applied as one small rotation
            rot = A / w_freq * (np.cos(w_freq * t + phase) - np.cos(w_freq * (t + inputs.dt) + phase))
            n = np.linalg.norm(rot)
            if n > 0:
                state['q_ref'] = quat_normalize(quat_mult(q_ref, np.r_[np.sin(n / 2) * rot / n, np.cos(n / 2)]))
            return ActuatorCommand(dipole=np.zeros(3), wheel_torque=tau)
        return step

    def settling_time(self, t, omega_hist, angle_err_hist):
        return None          # a maneuver, not a regulator: nothing settles


@dataclass(frozen=True)
class SunSafeSpin(ControlLaw):
    """
    Sun-safe with magnetorquers only: spin about the array normal A and precess the spin
    axis to the Sun.  Needs the magnetometer and sun sensors; no gyro, no wheels, no
    attitude estimate.

      m = −k (Ḃ − B × ω* A)  +  B × τ_p / |B|²,     τ_p = Kp (ŝ − (ŝ·A) A)

    First term: B-dot measured against the field rotation the target spin would cause.
    With ω = ω*·A the body-frame field changes as Ḃ = B × ω, so the term vanishes at the
    target spin and damps every other motion, nutation included.
    Second term: a torque toward the Sun, perpendicular to the spin axis.  A torque on a
    spinning body turns its angular momentum H in the direction of the torque
    (dH/dt = τ), so the spin axis moves toward the Sun at |τ_p|/H.

    Spin gives gyroscopic stiffness: in eclipse, with no Sun to steer by, the axis stays
    fixed in space, so the array faces the Sun again at eclipse exit.  A is the major
    inertia axis, where a spin is stable even with energy dissipation.
    """
    key = 'sun_safe'
    label = 'Sun-safe spin (magnetorquers only)'
    topic = 'sun_safe'

    gain: float = param(1e5, 'Sun-safe spin B-dot gain (A·m²·s/T)')
    kp: float = param(1e-5, 'Precession gain Kp (N·m)')
    spin_deg_s: float = param(3.0, 'Spin rate about the array normal (°/s)')
    m_max: float = param(0.2, 'Sun-safe m_max (A·m²)')

    def start(self, cfg) -> ControlStep:
        A = np.asarray(cfg.solar_panel_normals[0], float)
        return sun_safe_step(A, self.gain, self.kp, np.radians(self.spin_deg_s), self.m_max)

    def settling_time(self, t, omega_hist, angle_err_hist):
        return None


def sun_safe_step(A, gain, kp, spin, m_max) -> ControlStep:
    """The sun-safe law as a step function (shared with the mode manager, fsw/flight.py)."""
    A = A / np.linalg.norm(A)
    prev = [None]

    def step(inputs: ControlInputs) -> ActuatorCommand:
        B = inputs.B_body
        b_prev, prev[0] = prev[0], B.copy()
        B2 = np.dot(B, B)
        if b_prev is None or B2 < 1e-20:
            return ActuatorCommand()
        bdot = (B - b_prev) / inputs.dt
        m = -gain * (bdot - np.cross(B, spin * A))
        if inputs.sun_body is not None:
            s = inputs.sun_body / np.linalg.norm(inputs.sun_body)
            tau = kp * (s - np.dot(s, A) * A)
            m = m + np.cross(B, tau) / B2
        return ActuatorCommand(dipole=_clip_norm(m, m_max))
    return step


CONTROL_LAWS: tuple[type[ControlLaw], ...] = (FreeTumble, BdotDetumble, GyroRateDamping,
                                               PDPointing, PDWheels, PIDWheels, LQRWheels,
                                               CalibrationManeuver, SunSafeSpin)
