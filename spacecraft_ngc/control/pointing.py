"""
The flight software's wheel pointing controller: one law, gains from the ground.

    e     = 2·vec(q_ref⁻¹ ⊗ q)             attitude error as a rotation vector (rad), small-angle
    τ     = −sat(Kp·e) − Ki·z − Kd·(ω − ω_ref) + I·ω̇_ref + ω × (I·ω + h) + τ_ff
    z_next = z + e·dt                       only while |e| < i_zone and τ is within the wheels' reach
    m     = k_dump (h × B) / |B|²           magnetorquers bleed stored wheel momentum

Terms, in the order a reader meets them:

  • sat(Kp·e) caps the proportional torque at p_limit, so a large error asks for
    a steady slew at the rate limit instead of a fast spin (control/design.rate_limit).
  • Ki·z is integral action.  A constant disturbance torque d needs a constant
    opposing torque; without z the only source is Kp·e, so a steady error
    e = d/Kp remains (the "PD floor": 2τ/Kp ≈ 0.1° on RefSat-6).  With z the
    integral supplies it and e returns to zero.
  • Anti-windup.  While the error is large (a capture or a fault) or the wheels
    are saturated, summing the error only stores a torque that the loop must
    later unwind, which causes overshoot.  The sum therefore pauses outside
    i_zone or when the command exceeds tau_sat, and |Ki·z| is capped at i_max.
  • Kd·(ω − ω_ref), I·ω̇_ref: track the guidance reference's rate and
    acceleration (feedforward), so a slew does not wait for an error to build.
  • ω × (I·ω + h) cancels gyroscopic coupling between the axes.
  • τ_ff cancels disturbances the flight software can predict: gravity gradient
    from the orbit and the inertia, the residual-dipole torque m̂ × B from a
    ground-measured dipole.  Prediction acts at once; the integral only learns
    a disturbance after it has caused an error.

Order of the sum.  The command uses z from earlier steps, then z is updated:
forward Euler.  The ground's LQR design (control/design.py) and the linear
analysis (analysis/linear.py) use the same update, so the model matches the code.
"""

import numpy as np

from ..fsw.messages import ActuatorCommand
from ..utils.quaternions import quat_conj, quat_mult, quat_normalize, quat_rotate_inv
from .design import PointingGains, gravity_gradient_torque


def _clip_norm(v: np.ndarray, limit: float) -> np.ndarray:
    n = np.linalg.norm(v)
    return v * (limit / n) if n > limit else v


class PointingController:
    """Per-run state (the error sum) and the step.  `tau_int` and `tau_ff` are kept for telemetry."""

    def __init__(self, gains: PointingGains, I: np.ndarray):
        self.g = gains
        self.I = np.asarray(I, float)
        self.z = np.zeros(3)
        self.tau_int = np.zeros(3)
        self.tau_ff = np.zeros(3)
        self.dipole_est = np.zeros(3) if gains.dipole_est is None else np.asarray(gains.dipole_est, float)

    def __call__(self, inputs) -> ActuatorCommand:
        g, I = self.g, self.I
        q_e = quat_mult(quat_conj(quat_normalize(inputs.q_target)), inputs.q)
        if q_e[3] < 0:                                   # q and −q are one attitude: take the short way
            q_e = -q_e
        e = 2.0 * q_e[:3]
        w, h, B = inputs.omega, inputs.h_wheels_body, inputs.B_body
        if inputs.omega_ref is None:
            w_ref = w_dot_ref = np.zeros(3)
        else:
            w_ref = quat_rotate_inv(q_e, inputs.omega_ref)            # reference axes → body axes
            w_dot_ref = quat_rotate_inv(q_e, inputs.omega_dot_ref)

        ff = np.zeros(3)
        if g.ff_gravity and inputs.r_eci is not None:
            ff -= gravity_gradient_torque(I, quat_rotate_inv(inputs.q, inputs.r_eci))
        if g.ff_dipole:
            ff -= np.cross(self.dipole_est, B)

        self.tau_int = -(g.Ki @ self.z)
        tau = (-_clip_norm(g.Kp @ e, g.p_limit) + self.tau_int - g.Kd @ (w - w_ref) + I @ w_dot_ref
               + np.cross(w, I @ w + h) + ff)
        self.tau_ff = ff

        # Anti-windup: sum only small errors, and only while the wheels can deliver the command
        if np.linalg.norm(e) < g.i_zone and np.linalg.norm(tau) <= g.tau_sat:
            self.z = self.z + e * inputs.dt
            ki_z = np.linalg.norm(g.Ki @ self.z)
            if ki_z > g.i_max:
                self.z = self.z * (g.i_max / ki_z)

        B2 = np.dot(B, B)
        dump = g.k_dump * np.cross(h, B) / B2 if B2 > 1e-20 else np.zeros(3)
        return ActuatorCommand(dipole=_clip_norm(dump, g.m_max), wheel_torque=tau)
