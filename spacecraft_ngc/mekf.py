"""
Multiplicative extended Kalman filter (MEKF) for attitude and gyro bias.

The state is the attitude quaternion q (body → ECI) and the gyro bias b.  A
quaternion has four numbers but only three degrees of freedom, so the filter
does not estimate q directly.  It keeps q as its best guess and estimates a
small rotation error δθ on top of it, in body axes:

    q_true = q̂ ⊗ δq(δθ),     b_true = b̂ + δb,     error state x = [δθ, δb]  (6)

After every update the estimated δθ is folded into q̂ ("multiplicative"
update) and reset to zero, so δθ stays small and the linearization stays good.

Propagation, with ω̂ = ω_gyro − b̂:

    q̂ ← q̂ ⊗ exp(ω̂ dt)
    δθ̇ = −ω̂ × δθ − δb − n_v      (gyro noise n_v turns into attitude error)
    δḃ = n_u                       (the bias wanders as a random walk)

Measurements:
  • a full attitude (star tracker):  δθ_meas = 2·vec(q̂⁻¹ ⊗ q_meas),  H = [I 0]
  • a unit vector known in ECI (Sun, field):  b_meas ≈ b̂ + [b̂×] δθ,  H = [[b̂×] 0]
    One vector fixes two of the three attitude axes: rotation about the vector
    itself is invisible to it.

References: Lefferts, Markley & Shuster, "Kalman Filtering for Spacecraft
Attitude Estimation", JGCD 5(5), 1982; Crassidis & Junkins, "Optimal Estimation
of Dynamic Systems", ch. 7 (the discrete process noise below).
"""

import numpy as np

from .sensors.base import small_rotation
from .utils.quaternions import quat_conj, quat_mult, quat_normalize, quat_rotate_inv


def skew(v: np.ndarray) -> np.ndarray:
    """[v×]: skew(v) @ x == cross(v, x)."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


class Mekf:
    """
    sigma_v: gyro rate noise as a spectral density (rad/√s): attitude error grows as σ_v·√t.
    sigma_u: bias random-walk density (rad/s/√s): the bias drifts by σ_u·√t.
    """

    def __init__(self, q: np.ndarray, P: np.ndarray, sigma_v: float, sigma_u: float, b: np.ndarray = None):
        self.q = quat_normalize(np.asarray(q, float))
        self.b = np.zeros(3) if b is None else np.asarray(b, float).copy()
        self.P = np.asarray(P, float).copy()
        self.sigma_v, self.sigma_u = sigma_v, sigma_u

    def propagate(self, omega_meas: np.ndarray, dt: float):
        w = omega_meas - self.b
        self.q = quat_normalize(quat_mult(self.q, small_rotation(w * dt)))
        W = skew(w) * dt
        I3 = np.eye(3)
        Phi = np.eye(6)
        Phi[:3, :3] = I3 - W + 0.5 * W @ W
        Phi[:3, 3:] = -I3 * dt + 0.5 * W * dt
        v2, u2 = self.sigma_v ** 2, self.sigma_u ** 2
        Q = np.block([[(v2 * dt + u2 * dt ** 3 / 3) * I3, -u2 * dt ** 2 / 2 * I3],
                      [-u2 * dt ** 2 / 2 * I3, u2 * dt * I3]])
        P = Phi @ self.P @ Phi.T + Q
        self.P = 0.5 * (P + P.T)

    def _update(self, r: np.ndarray, H: np.ndarray, R: np.ndarray) -> float:
        """One measurement update; returns its normalized innovation squared."""
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T          # P Hᵀ S⁻¹ (S and P symmetric)
        dx = K @ r
        IKH = np.eye(6) - K @ H
        P = IKH @ self.P @ IKH.T + K @ R @ K.T        # Joseph form: stays symmetric positive definite
        self.P = 0.5 * (P + P.T)
        self.q = quat_normalize(quat_mult(self.q, np.concatenate([dx[:3] / 2, [1.0]])))
        self.b = self.b + dx[3:]
        return float(r @ np.linalg.solve(S, r))

    def update_attitude(self, q_meas: np.ndarray, R: np.ndarray) -> float:
        dq = quat_mult(quat_conj(self.q), q_meas)
        if dq[3] < 0:
            dq = -dq
        return self._update(2.0 * dq[:3], np.hstack([np.eye(3), np.zeros((3, 3))]), R)

    def update_vector(self, b_meas: np.ndarray, r_ref: np.ndarray, R: np.ndarray) -> float:
        """b_meas and r_ref are unit vectors: measured in body axes, known in ECI."""
        b_hat = quat_rotate_inv(self.q, r_ref)
        return self._update(b_meas - b_hat, np.hstack([skew(b_hat), np.zeros((3, 3))]), R)


def vector_attitude_covariance(body_vectors, sigmas_rad) -> np.ndarray:
    """Attitude error covariance of a fix from unit vectors (QUEST's): (Σ (I − b bᵀ)/σ²)⁻¹."""
    F = sum((np.eye(3) - np.outer(b, b)) / s ** 2 for b, s in zip(body_vectors, sigmas_rad))
    return np.linalg.inv(F)
