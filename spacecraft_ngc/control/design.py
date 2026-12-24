"""
Ground-side gain design for the wheel pointing controller (control/pointing.py).

The flight software runs one controller with three gain matrices,

    τ = −sat(Kp·e) − Ki·z − Kd·(ω − ω_ref) + I·ω̇_ref + ω × (I·ω + h) + τ_ff,

where e is the attitude error as a rotation vector (rad), z its running sum
(rad·s) and ω the body rate (rad/s).  How the gains are chosen is a ground
decision, uplinked in the parameter table, as on real missions:

  • PD (the Phase 1 law): Kp and Kd scalars × identity, Ki = 0.
  • PID by pole placement: choose where the closed-loop poles go, solve for gains.
  • LQR: choose how much each error and the torque "cost", solve a Riccati equation.

Pole placement for PID.  Per axis the plant is I·θ̈ = τ.  With
τ = −Kp θ − Ki ∫θ − Kd θ̇ the closed loop is

    I s³ + Kd s² + Kp s + Ki = 0.

Ask for a damped pair (ωn, ζ) and a real pole p for the integral:

    I (s² + 2ζωn s + ωn²)(s + p) = 0
    ⇒ Kd = I (2ζωn + p),   Kp = I (ωn² + 2ζωn p),   Ki = I ωn² p.

Using the inertia matrix (not one number per axis) makes every axis respond
alike, even with products of inertia: I θ̈ = −c I θ  ⇒  θ̈ = −c θ.

LQR.  The state is x = [z, e, ω] (9 numbers), the input u = τ (3).  The ground
discretizes ẋ = A x + B u at the flight-software step with a zero-order hold
(the command is held constant between steps, as the wheels see it) and solves
the discrete Riccati equation for the u = −K x that minimizes

    J = Σ xᵀQ x + uᵀR u.

Bryson's rule sets Q and R: each term's weight is 1 / (largest acceptable
value)², so a 0.01° error and a 1 mN·m torque cost the same.  K splits back
into [Ki | Kp | Kd].  For a rigid body LQR gives a PID; its value is that the
gains come from stated priorities, and it extends to coupled or flexible
models where pole placement by hand does not.
"""

from dataclasses import dataclass

import control as ct
import numpy as np

from ..physics.orbit import MU_EARTH


@dataclass(frozen=True)
class PointingGains:
    """Everything the wheel pointing controller needs; uplinked as FswParams.wp_*."""
    Kp: np.ndarray            # 3 × 3, N·m/rad
    Ki: np.ndarray            # 3 × 3, N·m/(rad·s)
    Kd: np.ndarray            # 3 × 3, N·m·s/rad
    p_limit: float            # cap on |Kp·e| (N·m): limits the rate a large error commands
    i_zone: float             # integrate only while |e| is below this (rad)
    i_max: float              # cap on |Ki·z| (N·m)
    tau_sat: float            # a command above this saturates the wheels: hold the integral (N·m)
    k_dump: float             # momentum-dump gain (1/s)
    m_max: float              # dump dipole limit (A·m²)
    ff_gravity: bool = False  # cancel the predicted gravity-gradient torque
    ff_dipole: bool = False   # cancel the torque on the estimated residual dipole
    dipole_est: np.ndarray = None   # residual dipole estimate from ground test (A·m²)


def rate_limit(Kd: np.ndarray, rate_max: float) -> float:
    """p_limit so that a saturated proportional term asks for at most rate_max on any axis.

    In a steady slew Kd·ω = sat(Kp·e), so |ω| ≤ p_limit / σ_min(Kd)."""
    return float(np.linalg.svd(Kd, compute_uv=False).min() * rate_max)


def pd_gains(kp: float, kd: float):
    """The Phase 1 PD law: τ = −kp·q_vec − kd·ω.  q_vec ≈ e/2, so Kp = kp/2."""
    return 0.5 * kp * np.eye(3), np.zeros((3, 3)), kd * np.eye(3)


def pid_gains(I: np.ndarray, wn: float, zeta: float, int_ratio: float):
    """Gains placing the closed-loop poles at ωn (damping ζ) and p = int_ratio·ωn."""
    I = np.asarray(I, float)
    p = int_ratio * wn
    return I * (wn ** 2 + 2 * zeta * wn * p), I * (wn ** 2 * p), I * (2 * zeta * wn + p)


def augmented_model(I: np.ndarray):
    """Continuous small-angle model, x = [z, e, ω], u = τ:  ż = e,  ė = ω,  ω̇ = I⁻¹ τ."""
    Z, E = np.zeros((3, 3)), np.eye(3)
    A = np.block([[Z, E, Z], [Z, Z, E], [Z, Z, Z]])
    B = np.vstack([Z, Z, np.linalg.inv(np.asarray(I, float))])
    return A, B


def lqr_gains(I: np.ndarray, dt: float, angle_max: float, rate_max: float, int_max: float,
              torque_max: float):
    """Discrete LQR at the flight-software step, Q and R by Bryson's rule (SI units)."""
    A, B = augmented_model(I)
    sys_d = ct.c2d(ct.ss(A, B, np.eye(9), np.zeros((9, 3))), dt, 'zoh')
    # The flight software sums the error as z ← z + e·dt (forward Euler), not the exact
    # integral the zero-order hold gives; use its own update so the design matches the code.
    Ad, Bd = np.array(sys_d.A), np.array(sys_d.B)
    Ad[0:3, :], Bd[0:3, :] = 0.0, 0.0
    Ad[0:3, 0:3], Ad[0:3, 3:6] = np.eye(3), dt * np.eye(3)
    Q = np.diag(np.repeat([1 / int_max ** 2, 1 / angle_max ** 2, 1 / rate_max ** 2], 3))
    R = np.eye(3) / torque_max ** 2
    K, _, _ = ct.dlqr(Ad, Bd, Q, R)
    K = np.asarray(K)
    return K[:, 3:6], K[:, 0:3], K[:, 6:9]           # Kp, Ki, Kd


def gravity_gradient_torque(I: np.ndarray, r_body: np.ndarray) -> np.ndarray:
    """τ_gg = 3μ/|r|³ · r̂ × (I r̂), with r̂ the direction to the spacecraft from Earth's center, body axes."""
    r = np.linalg.norm(r_body)
    if r < 1.0:
        return np.zeros(3)
    u = r_body / r
    return 3.0 * MU_EARTH / (r * r * r) * np.cross(u, I @ u)     # r*r*r, not r**3: as the C++
