"""
Onboard navigation: the flight software's own position and velocity.

Before Phase 7 the flight software was handed the true orbit.  Now it estimates the orbit
from GNSS fixes with an extended Kalman filter (EKF), and propagates it between fixes.
Everything that needs the position reads this solution: the magnetic-field model (the
field at the estimated position), nadir and target guidance, keep-out predictions, and
the field-strength monitor.  The C++ mirror is fsw_cpp/src/navigation.cpp.

State and models.  x = [r, v, b], ECI: position, velocity, and the receiver's slowly
varying position error b.  Between fixes r and v follow gravity with J2
(guidance.predict, RK4); drag and the higher harmonics are left out and covered by
process noise q (white acceleration, m/s²/√Hz).  b is a first-order Gauss-Markov process
with the receiver's σ_b and τ (sensors/gnss.py).  The covariance follows the linearized
dynamics,

    F_rv = I,  F_vr = G = ∂a/∂r = μ/r³ (3 r̂ r̂ᵀ − I)                (two-body gradient)
    Φ ≈ I + F Δt on [r, v];  Φ_bb = e^(−Δt/τ) I;   P ← Φ P Φᵀ + Q
    Q_rv = q² [[Δt³/3 I, Δt²/2 I], [Δt²/2 I, Δt I]],  Q_bb = σ_b² (1 − e^(−2Δt/τ)) I

Why b is a state.  Fixes a second apart carry nearly the same slow error.  A filter that
treats each fix's error as independent averages them and believes the position known to
centimetres (NEES near 1,000 when it should be 3), then rejects good fixes that disagree
with its false confidence.  With b in the state, the filter knows that b and r cannot be
told apart over minutes, and reports an honest σ of about 1.5 m per axis.

Measurement.  A fix is the Earth-fixed position and velocity at its epoch, which is
earlier than now by the receiver's latency.  It is turned into ECI with the Earth's
rotation angle at the fix epoch (the velocity gets ω × r back), then carried to now with
the same propagator.  It measures r + b and v, with noise R scaled by (PDOP / PDOP_ref)²:
a fix from four satellites low in the sky counts for less than one from twelve.

    H = [[I, 0, I], [0, I, 0]],  y = z − H x,  S = H P Hᵀ + R,  NIS = yᵀ S⁻¹ y
    K = P Hᵀ S⁻¹,  x ← x + K y,  P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ    (Joseph form)

Protection.  A fix whose NIS exceeds the gate (6 degrees of freedom) is not used: a bad
solution must not drag the filter away.  But if fixes keep failing, the filter may be the
one that is wrong (a bad upload, a missed manoeuvre), so after nav_reset_fixes rejections
in a row it restarts from the fix.

Source.  NAV_PRIOR until the first fix is used, NAV_GNSS while fixes are recent, and
NAV_PROPAGATED once none has been used for nav_fix_timeout seconds.
"""

from dataclasses import dataclass

import numpy as np

from ..params import param
from ..utils.frames import gmst_rad
from . import guidance as g
from .messages import FswEvent as E, KnowledgeSource as Src, NavKind

_I3 = np.eye(3)


@dataclass(frozen=True)
class NavConfig:
    """Navigation as the ground sets it up: the filter's tuning and the uploaded state vector."""
    kind: str = param('gnss_ekf', 'Navigation',
                      choices={'gnss_ekf': 'Orbit filter (GNSS EKF)', 'truth': 'True orbit (no navigation)'},
                      hint='The true orbit is how the flight software flew before Phase 7')
    prior_error_m: tuple = (600.0, -300.0, 200.0)       # uploaded position minus truth at t = 0, ECI
    prior_error_mps: tuple = (0.3, 0.2, -0.4)           # uploaded velocity minus truth
    sigma_r0_m: float = param(1000.0, 'Uploaded position 1σ per axis (m)')
    sigma_v0_mps: float = param(1.0, 'Uploaded velocity 1σ per axis (m/s)')
    meas_inflation: float = param(1.0, 'Fix noise × the receiver datasheet',
                                  hint='  ← >1: trust the fixes less than the datasheet says')
    accel_noise: float = param(3e-5, 'Process noise (m/s²/√Hz)',
                               hint='  ← 3e-5: NEES 2.8 with fixes, 3.3 through an outage (ideal 3)')
    gate: float = param(22.5, 'Innovation gate (NIS, 6 dof)', hint='  ← χ² 99.9%')
    fix_timeout_s: float = param(10.0, 'Fix older than this: propagated (s)')
    reset_fixes: int = param(60, 'Rejected fixes in a row before a restart')


@dataclass
class NavSolution:
    r: np.ndarray
    v: np.ndarray
    source: Src
    sigma: np.ndarray       # 1σ of [r, v] per ECI axis
    nis: float = 0.0
    fix_age: float = 0.0
    rejected: int = 0


def fix_to_eci(r_ecef, v_ecef, t_fix: float, epoch_jd: float) -> tuple[np.ndarray, np.ndarray]:
    """Earth-fixed fix → ECI at its epoch: turn back by the Earth's angle, add the Earth's rotation."""
    th = gmst_rad(epoch_jd + t_fix / 86400.0)
    c, s = np.cos(th), np.sin(th)
    r_ecef, v_ecef = np.asarray(r_ecef, float), np.asarray(v_ecef, float)
    r = np.array([c * r_ecef[0] - s * r_ecef[1], s * r_ecef[0] + c * r_ecef[1], r_ecef[2]])
    v = np.array([c * v_ecef[0] - s * v_ecef[1], s * v_ecef[0] + c * v_ecef[1], v_ecef[2]])
    return r, v + g.OMEGA_EARTH * np.array([-r[1], r[0], 0.0])


class Navigator:
    def __init__(self, p):
        self.truth = p.nav_kind == NavKind.TRUTH
        self.epoch_jd = p.epoch_jd
        self.x = np.concatenate([np.asarray(p.nav_r0, float), np.asarray(p.nav_v0, float), np.zeros(3)])
        self.sb2, self.tau = p.nav_sigma_b ** 2, p.nav_tau_b
        self.P = np.diag([p.nav_sigma_r0 ** 2] * 3 + [p.nav_sigma_v0 ** 2] * 3 + [self.sb2] * 3)
        self.R = np.diag([p.nav_sigma_r ** 2] * 3 + [p.nav_sigma_v ** 2] * 3)
        self.H = np.zeros((6, 9))
        self.H[:3, :3] = self.H[:3, 6:] = self.H[3:, 3:6] = _I3
        self.pdop_ref = p.nav_pdop_ref
        self.q2 = p.nav_accel_noise ** 2
        self.gate, self.timeout, self.reset_n = p.nav_gate, p.nav_fix_timeout, int(p.nav_reset_fixes)
        self.t = 0.0
        self.last_fix = None
        self.rejected = 0
        self.source = Src.TRUTH if self.truth else Src.NAV_PRIOR
        self.events = []

    def _propagate(self, t: float):
        dt = t - self.t
        if dt <= 0.0:
            return
        r = self.x[:3]
        rn = np.linalg.norm(r)
        u = r / rn
        G = g.MU_EARTH / (rn * rn * rn) * (3.0 * np.outer(u, u) - _I3)
        a = np.exp(-dt / self.tau)
        Phi = np.eye(9)
        Phi[:3, 3:6] = dt * _I3
        Phi[3:6, :3] = dt * G
        Phi[6:, 6:] = a * _I3
        Q = np.zeros((9, 9))
        Q[:3, :3] = self.q2 * dt * dt * dt / 3.0 * _I3
        Q[:3, 3:6] = Q[3:6, :3] = self.q2 * dt * dt / 2.0 * _I3
        Q[3:6, 3:6] = self.q2 * dt * _I3
        Q[6:, 6:] = self.sb2 * (1.0 - a * a) * _I3
        self.P = Phi @ self.P @ Phi.T + Q
        r1, v1 = g.predict(self.x[:3], self.x[3:6], dt)
        self.x = np.concatenate([r1, v1, a * self.x[6:]])
        self.t = t

    def step(self, f) -> NavSolution:
        """This step's position and velocity, from the raw frame's GNSS fields."""
        self.events = []
        if self.truth:
            return NavSolution(np.array(f.sim_truth_r, float), np.array(f.sim_truth_v, float), Src.TRUTH,
                               np.zeros(6))
        t = f.t
        self._propagate(t)
        nis = 0.0
        if f.gnss_valid and f.gnss_fresh:
            r_fix, v_fix = fix_to_eci(f.gnss_r, f.gnss_v, f.gnss_t, self.epoch_jd)
            r_m, v_m = g.predict(r_fix, v_fix, t - f.gnss_t)        # carry the fix over the latency
            y = np.concatenate([r_m, v_m]) - self.H @ self.x
            PHt = self.P @ self.H.T
            R = self.R * (f.gnss_pdop / self.pdop_ref) ** 2        # weight the fix by its geometry
            S_inv = np.linalg.inv(self.H @ PHt + R)
            nis = float(y @ S_inv @ y)
            if nis <= self.gate:
                K = PHt @ S_inv
                self.x = self.x + K @ y
                IKH = np.eye(9) - K @ self.H
                self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
                self.rejected, self.last_fix = 0, t
            else:
                self.rejected = min(self.rejected + 1, 255)
                if self.rejected == 1:
                    self.events.append((E.NAV_FIX_REJECTED, 1, 0))
                if self.rejected >= self.reset_n:
                    # The fixes agree with each other, not with the filter: believe the receiver.
                    # r = z: its error is b + noise, so r and b errors are anticorrelated by σ_b².
                    self.x = np.concatenate([r_m, v_m, np.zeros(3)])
                    P = np.zeros((9, 9))
                    P[:3, :3] = R[:3, :3] + self.sb2 * _I3
                    P[3:6, 3:6] = R[3:, 3:]
                    P[6:, 6:] = self.sb2 * _I3
                    P[:3, 6:] = P[6:, :3] = -self.sb2 * _I3
                    self.P = P
                    self.rejected, self.last_fix = 0, t
                    self.events.append((E.NAV_RESET, 0, 0))
        source = (Src.NAV_PRIOR if self.last_fix is None else
                  Src.NAV_GNSS if t - self.last_fix <= self.timeout else Src.NAV_PROPAGATED)
        if source != self.source:
            self.source = source
            self.events.append((E.NAV_SOURCE, int(source), 0))
        age = t if self.last_fix is None else t - self.last_fix
        return NavSolution(self.x[:3].copy(), self.x[3:6].copy(), source, np.sqrt(np.diag(self.P)[:6]), nis,
                           age, self.rejected)
