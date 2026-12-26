"""
Linear analysis of the wheel pointing loop: margins, frequency response, and a check
that the linear model predicts the full simulation.

The model, per body axis (small angles, principal axes, wheels far from saturation):

    plant       I θ̈ = u + d                      rigid body; d is a disturbance torque
    sampling    u is held constant over each flight-software step (zero-order hold)
    controller  u_k = −(Kp θ_k + Ki z_k + Kd ω_k),   z_{k+1} = z_k + dt·θ_k

Everything is in discrete time at the flight-software step dt, because that is how the
code runs: the hold delays each correction by about dt/2 on average, which costs phase
margin that a continuous-time model would not show.  At ωn·dt = 0.1 the cost is small;
at ωn·dt near 1 it is not (Learn: discrete_control).

The loop is broken at the plant input, the standard place for a state-feedback law:

    L(z) = C(z) · P(z)      where P maps u to [θ, ω], C maps [θ, ω] to u.

From L follow
    S = 1 / (1 + L)          sensitivity: how much a disturbance or model error is amplified
    T = L / (1 + L)          complementary sensitivity: how faithfully commands are followed
    θ/d = P_θ · S            the pointing error a disturbance torque leaves

Margins.  With integral action the loop has three integrators at low frequency, so its
phase starts near −270°: it crosses −180° twice.  Below the low crossing, lowering the
gain destabilizes the loop (a gain-reduction margin); above the high one, raising it
does.  Both are reported.  NASA GSFC practice is at least 6 dB of gain margin each way
and 30° of phase margin; RefSat-6 adopts that as ADCS-014.

Model limits, stated so the reader can judge them: no estimator dynamics (the MEKF is
treated as exact), no sensor delay beyond the hold, no actuator dynamics, no axis
coupling (off-diagonal gains are dropped and reported), no saturation, no anti-windup
action (errors stay inside the integration zone).  The validation run is how a reader
checks that these do not matter for the case at hand.
"""

import warnings
from dataclasses import dataclass, field, replace

import control as ct
import numpy as np

from ..control.laws import PDGainWheels, PDWheels, WheelPointing
from ..estimation import PerfectKnowledge
from ..params import param
from ..simulation import SimConfig, SimResult, run_simulation
from ..utils.quaternions import quat_conj, quat_mult
from .base import Analysis, AnalysisResult, Progress

AXES = ('x', 'y', 'z')
GM_REQUIRED_DB = 6.0
PM_REQUIRED_DEG = 30.0


def pointing_law(cfg: SimConfig) -> WheelPointing:
    """The wheel pointing law whose gains this run flies."""
    if cfg.modes is not None:
        return cfg.modes.pointing()
    if isinstance(cfg.control, WheelPointing):
        return cfg.control
    if isinstance(cfg.control, PDWheels):
        c = cfg.control
        return PDGainWheels(kp=c.kp, kd=c.kd, k_dump=c.k_dump, m_max=c.m_max, max_slew_deg_s=c.max_slew_deg_s)
    raise ValueError('Linear analysis needs a reaction-wheel pointing law (PD, PID or LQR wheels), '
                     'or the mission mode manager.')


def plant(I_axis: float, dt: float) -> ct.StateSpace:
    """One axis, I θ̈ = u, discretized with a zero-order hold: outputs [θ, ω]."""
    A = np.array([[1.0, dt], [0.0, 1.0]])
    B = np.array([[dt * dt / (2.0 * I_axis)], [dt / I_axis]])
    return ct.ss(A, B, np.eye(2), np.zeros((2, 1)), dt)


def controller(Kp: float, Ki: float, Kd: float, dt: float) -> ct.StateSpace:
    """[θ, ω] → u (sign: u = −output).  State z, updated after use (forward Euler).
    PD has no integrator: a z with Ki = 0 would leave an uncontrollable pole at z = 1."""
    if Ki == 0:
        return ct.ss(np.zeros((0, 0)), np.zeros((0, 2)), np.zeros((1, 0)), [[Kp, Kd]], dt)
    return ct.ss([[1.0]], [[dt, 0.0]], [[Ki]], [[Kp, Kd]], dt)


@dataclass
class AxisLoop:
    axis: str
    inertia: float
    Kp: float
    Ki: float
    Kd: float
    gm_upper_db: float      # gain can rise this much before instability (inf: never)
    gm_lower_db: float      # gain can fall this much (negative dB; -inf: never)
    pm_deg: float           # phase margin at crossover
    w_crossover: float      # gain crossover, |L| = 1 (rad/s)
    delay_margin_s: float   # extra delay the loop tolerates: PM / w_crossover
    ms_db: float            # sensitivity peak, max |S|
    bandwidth: float        # where |T| first falls below −3 dB (rad/s)
    dc_error_per_Nm: float  # steady pointing error per N·m of constant disturbance (rad/N·m)
    L: np.ndarray = field(repr=False, default=None)    # L(e^{jωdt}) on the report's grid
    S: np.ndarray = field(repr=False, default=None)
    T: np.ndarray = field(repr=False, default=None)

    def meets(self) -> bool:
        return (self.gm_upper_db >= GM_REQUIRED_DB and self.gm_lower_db <= -GM_REQUIRED_DB
                and self.pm_deg >= PM_REQUIRED_DEG)


def _db(x: float) -> float:
    return 20.0 * np.log10(x) if x > 0 else -np.inf


def axis_loop(axis: str, I_axis: float, Kp: float, Ki: float, Kd: float, dt: float, w: np.ndarray) -> AxisLoop:
    P = plant(I_axis, dt)
    C = controller(Kp, Ki, Kd, dt)
    L = C * P                                                 # series: P first, then C
    with warnings.catch_warnings():
        # It warns when it switches from polynomial roots to the frequency-response method
        # for accuracy; that switch is what we want, and the Nyquist point is checked below.
        warnings.simplefilter('ignore', UserWarning)
        gms, pms, _, wpcs, wgcs, _ = ct.stability_margins(L, returnall=True)
    pms, wgcs = np.atleast_1d(pms), np.atleast_1d(wgcs)
    k = int(np.argmin(pms)) if len(pms) else None
    pm = float(pms[k]) if k is not None else np.inf
    wgc = float(wgcs[k]) if k is not None else np.nan
    # A phase crossing 100× below crossover is the double integrator's −180° asymptote, not a
    # real margin: PD on I θ̈ = u stays stable however far its gain is lowered.
    gms = [g for g, wp in zip(np.atleast_1d(gms), np.atleast_1d(wpcs))
           if np.isfinite(g) and g > 0 and not wp < 1e-2 * wgc]
    # At the Nyquist frequency (z = −1) the zero-order hold makes L real and negative: the
    # sampled loop's −180° crossing, which a continuous model never has.  Some solvers miss it
    # because it sits on the edge of the frequency range, so it is checked directly.
    L_nyq = complex(np.squeeze(L(-1.0 + 0j)))
    if L_nyq.real < 0 and abs(L_nyq.imag) < 1e-9 * abs(L_nyq):
        gms.append(1.0 / abs(L_nyq))
    upper = min((g for g in gms if g > 1.0), default=np.inf)
    lower = max((g for g in gms if g < 1.0), default=0.0)
    z = np.exp(1j * w * dt)
    Lw = np.squeeze(L(z))
    Sw = 1.0 / (1.0 + Lw)
    Tw = Lw * Sw
    below = np.nonzero(np.abs(Tw) < 10 ** (-3 / 20))[0]
    # A constant torque d settles where the spring balances it, Kp·θ = d; an integrator
    # keeps summing until it supplies −d itself, so the steady error is zero.
    dc = 1.0 / Kp if Ki == 0 else 0.0
    return AxisLoop(axis, I_axis, Kp, Ki, Kd, _db(upper), _db(lower), pm, wgc,
                    np.radians(pm) / wgc if wgc and np.isfinite(pm) else np.inf,
                    _db(np.abs(Sw).max()), float(w[below[0]]) if len(below) else np.nan, dc, Lw, Sw, Tw)


@dataclass
class LinearReport:
    law: str
    dt: float
    w: np.ndarray                    # rad/s, up to the Nyquist frequency π/dt
    axes: list
    coupling: float                  # largest off-diagonal gain / its diagonal: what the per-axis model drops
    t: np.ndarray = None             # validation: time (s)
    predicted: np.ndarray = None     # linear model's attitude error (n × 3, rad)
    simulated: np.ndarray = None     # full simulation's attitude error (n × 3, rad)
    validation_error: float = np.nan  # max |simulated − predicted| / step size

    def meets(self) -> bool:
        return all(a.meets() for a in self.axes)

    def summary(self) -> str:
        worst_pm = min(self.axes, key=lambda a: a.pm_deg)
        worst_gm = min(self.axes, key=lambda a: min(a.gm_upper_db, -a.gm_lower_db))
        text = (f'{self.law} at {1 / self.dt:g} Hz: PM {worst_pm.pm_deg:.0f}° ({worst_pm.axis}), '
                f'GM +{worst_gm.gm_upper_db:.1f} / {worst_gm.gm_lower_db:.1f} dB ({worst_gm.axis})')
        if np.isfinite(self.validation_error):
            text += f', linear model within {self.validation_error * 100:.1f}% of the simulation'
        return text


def gains_of(cfg: SimConfig):
    """(law, Kp, Ki, Kd, dt) as the flight software would receive them."""
    law = pointing_law(cfg)
    dt = cfg.steps()[0]
    Kp, Ki, Kd = law.matrices(np.asarray(cfg.spacecraft.I, float), dt)
    return law, np.asarray(Kp), np.asarray(Ki), np.asarray(Kd), dt


def analyze(cfg: SimConfig, n_freq: int = 600) -> LinearReport:
    law, Kp, Ki, Kd, dt = gains_of(cfg)
    I = np.asarray(cfg.spacecraft.I, float)
    w = np.logspace(-4, np.log10(np.pi / dt), n_freq)
    axes = [axis_loop(AXES[a], I[a, a], Kp[a, a], Ki[a, a], Kd[a, a], dt, w) for a in range(3)]
    off = max((abs(K[i, j]) / abs(K[i, i]) for K in (Kp, Ki, Kd) for i in range(3) for j in range(3)
               if i != j and K[i, i] != 0), default=0.0)
    return LinearReport(law.label, dt, w, axes, off)


def predict_response(rep: LinearReport, theta0: np.ndarray, n: int) -> np.ndarray:
    """The linear closed loop from an initial error theta0 (rad per axis), n steps."""
    out = np.zeros((n, 3))
    for a, ax in enumerate(rep.axes):
        theta, w, z = theta0[a], 0.0, 0.0
        for k in range(n):
            out[k, a] = theta
            u = -(ax.Kp * theta + ax.Ki * z + ax.Kd * w)
            z += rep.dt * theta
            acc = u / ax.inertia
            theta, w = theta + w * rep.dt + 0.5 * acc * rep.dt ** 2, w + acc * rep.dt
    return out


def _small_rotation(v: np.ndarray) -> np.ndarray:
    ang = np.linalg.norm(v)
    if ang == 0:
        return np.array([0.0, 0.0, 0.0, 1.0])
    ax = v / ang
    return np.concatenate([np.sin(ang / 2) * ax, [np.cos(ang / 2)]])


def validate(cfg: SimConfig, rep: LinearReport, step_deg: float, duration_s: float) -> SimResult:
    """Fly the step in the full simulation and compare it with the linear prediction: the same
    law and gains, perfect knowledge, no disturbances, step_deg off target on every axis."""
    if not cfg.wheels.wheels:
        raise ValueError('Linear analysis validation needs reaction wheels (Actuators panel).')
    theta0 = np.full(3, np.radians(step_deg))
    law = pointing_law(cfg)
    run = replace(cfg, control=law, estimator=PerfectKnowledge(), modes=None, ground=None, faults=(),
                  disturbances=(), q_desired=np.array([0.0, 0.0, 0.0, 1.0]), q0=_small_rotation(theta0),
                  omega0=np.zeros(3), h_wheels0=None, duration_s=duration_s, dt_out=rep.dt, fsw_target='python')
    r = run_simulation(run, rng=np.random.default_rng(0))
    q_err = np.array([quat_mult(quat_conj(run.q_desired), q) for q in r.q_hist])
    q_err[q_err[:, 3] < 0] *= -1
    sim = 2.0 * q_err[:, :3]
    pred = predict_response(rep, sim[0], len(sim))
    rep.t, rep.predicted, rep.simulated = r.t, pred, sim
    rep.validation_error = float(np.abs(sim - pred).max() / np.abs(sim[0]).max())
    return r


@dataclass(frozen=True)
class LinearAnalysis(Analysis):
    """Margins and frequency response of the wheel pointing loop, then a full-simulation check."""
    name = 'Linear Analysis'
    group = 'Design'
    icon = '∿'
    done_status = 'Linear analysis complete.'

    step_deg: float = param(0.5, 'Validation step (° per axis)', hint='  ← small: the model is linear')
    duration_s: float = param(300.0, 'Validation run length (s)')

    def running_status(self) -> str:
        return 'Linear analysis: margins, then a validation run…'

    def topic(self, cfg: SimConfig) -> str:
        return 'loop_shaping'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        rep = analyze(cfg)
        progress(0.1, 'Linear analysis: validation run…')
        r = validate(cfg, rep, self.step_deg, self.duration_s)
        progress(1.0, None)
        return AnalysisResult(r, summary=f'  |  {rep.summary()}', linear=rep)
