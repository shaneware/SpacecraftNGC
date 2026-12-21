"""
PD Attitude Controller for Magnetorquer-Controlled CubeSat.

Once attitude knowledge is established (via TRIAD/QUEST), a PD controller
drives the spacecraft to a desired attitude.

The control law in quaternion form:

    τ_des = -Kp * q_e_vec - Kd * (ω - ω_des)

where:
    q_e     = q_desired⁻¹ ⊗ q_current  (error quaternion)
    q_e_vec = vector part of q_e = [q_e_x, q_e_y, q_e_z]
    ω       = current body angular velocity (rad/s)
    ω_des   = desired body angular velocity (rad/s), usually 0

Physical intuition:
-------------------
  • The vector part of the error quaternion is proportional to the rotation
    axis scaled by sin(θ/2), where θ is the angular error.  For small errors,
    q_e_vec ≈ (θ/2) * axis — so Kp * q_e_vec acts like a spring restoring
    torque proportional to attitude error.

  • The Kd term acts as damping, opposing angular velocity.  Without it,
    the spacecraft would oscillate forever about the target attitude.

  • Kp and Kd are both 3×3 matrices (or scalars × identity for isotropic design).

Magnetorquer constraint:
------------------------
Magnetorquers cannot produce torque along the local B field direction.
The controller projects τ_des onto the achievable torque space:
    τ_achievable = τ_des - (τ_des · B̂) B̂

This means attitude errors along B̂ cannot be corrected instantaneously —
they must wait until the spacecraft orbits to a position where B̂ rotates.
This is the fundamental "magnetic attitude control" constraint, and it
requires careful gain selection to ensure orbit-averaged stability.

Stability condition (simplified):
----------------------------------
Lyapunov analysis shows the system is stable in an orbit-averaged sense
if Kp and Kd are positive definite and the orbit is not purely polar
(so B̂ sweeps all directions over time).

Gain tuning guide:
------------------
Natural frequency:  ωn = sqrt(Kp / I)
Damping ratio:      ζ  = Kd / (2 * sqrt(Kp * I))
Settling time:      ts ≈ 4 / (ζ * ωn)     (2% criterion)

Rule of thumb: settling within one orbit period T_orbit.
  ωn ≈ 10/T_orbit,  ζ ≈ 0.7 (critical-ish damping)
  Kp ≈ ωn² * I,     Kd ≈ 2*ζ*ωn*I
"""

import numpy as np
from ..utils.quaternions import quat_mult, quat_conj, quat_normalize
from ..physics.magnetorquer import torque_to_dipole


class PDController:
    """
    PD attitude controller with magnetorquer torque allocation.

    Parameters
    ----------
    Kp : float or ndarray (3,3)
        Proportional gain matrix (N·m/rad equivalent).
    Kd : float or ndarray (3,3)
        Derivative gain matrix (N·m·s/rad).
    m_max_per_rod : float
        Maximum dipole moment per rod (A·m²), for saturation limit.
    """

    def __init__(self, Kp=0.001, Kd=0.01, m_max_per_rod: float = 0.2):
        self.Kp = np.eye(3) * Kp if np.isscalar(Kp) else np.array(Kp)
        self.Kd = np.eye(3) * Kd if np.isscalar(Kd) else np.array(Kd)
        self.m_max_per_rod = m_max_per_rod
        self.q_desired = np.array([0., 0., 0., 1.])  # identity (nadir-pointing, set externally)
        self.omega_desired = np.zeros(3)
        self._tau_prev = np.zeros(3)

    def set_target(self, q_desired: np.ndarray, omega_desired: np.ndarray = None):
        self.q_desired = quat_normalize(q_desired)
        self.omega_desired = omega_desired if omega_desired is not None else np.zeros(3)

    def compute_desired_torque(self, q_current: np.ndarray,
                                omega_current: np.ndarray) -> tuple:
        """
        Compute desired torque from PD law.

        Returns
        -------
        tau_des : ndarray (3,)  — desired torque in body frame (N·m)
        q_error : ndarray (4,)  — attitude error quaternion
        angle_error_deg : float — scalar attitude error angle
        """
        # Error quaternion: q_e = q_des⁻¹ ⊗ q_cur
        q_error = quat_mult(quat_conj(self.q_desired), q_current)
        q_error = quat_normalize(q_error)

        # Ensure short-arc error (flip if w < 0 to maintain shortest path)
        if q_error[3] < 0:
            q_error = -q_error

        q_error_vec = q_error[:3]   # vector part

        # Angular velocity error (body frame)
        omega_error = omega_current - self.omega_desired

        # PD control law
        tau_des = -(self.Kp @ q_error_vec) - (self.Kd @ omega_error)

        # Angle error in degrees
        angle_deg = 2.0 * np.degrees(np.arctan2(np.linalg.norm(q_error_vec), q_error[3]))

        return tau_des, q_error, float(angle_deg)

    def compute_command(self, q_current: np.ndarray,
                         omega_current: np.ndarray,
                         B_body: np.ndarray) -> tuple:
        """
        Full control pipeline: PD → torque allocation → dipole command.

        Parameters
        ----------
        q_current  : ndarray (4,)  current quaternion
        omega_current : ndarray (3,)  current angular velocity (rad/s)
        B_body     : ndarray (3,)  magnetic field in body frame (T)

        Returns
        -------
        m_cmd      : ndarray (3,)  commanded dipole moment vector (A·m²)
        tau_des    : ndarray (3,)  desired torque (N·m)
        tau_achievable : ndarray (3,)  torque that will actually be produced (N·m)
        angle_error_deg : float
        """
        tau_des, q_err, angle_deg = self.compute_desired_torque(q_current, omega_current)

        # Project out unachievable component (along B)
        B_norm = np.linalg.norm(B_body)
        if B_norm > 1e-12:
            B_hat = B_body / B_norm
            tau_achievable = tau_des - np.dot(tau_des, B_hat) * B_hat
        else:
            tau_achievable = tau_des.copy()

        # Compute optimal dipole moment
        m_cmd = torque_to_dipole(tau_achievable, B_body)

        # Clip total moment to maximum
        m_norm = np.linalg.norm(m_cmd)
        if m_norm > self.m_max_per_rod:
            m_cmd = m_cmd * (self.m_max_per_rod / m_norm)

        # Recalculate achievable torque with saturated command
        tau_achievable = np.cross(m_cmd, B_body)

        return m_cmd, tau_des, tau_achievable, angle_deg

    def tune_from_orbit(self, I_max: float, T_orbit_s: float,
                         zeta: float = 0.7) -> tuple:
        """
        Recommend Kp, Kd gains for settling within ~1 orbit period.

        Parameters
        ----------
        I_max : float   — maximum principal inertia (kg·m²)
        T_orbit_s : float — orbital period (seconds)
        zeta : float    — desired damping ratio (0.7 = near-critical)

        Returns
        -------
        (Kp_scalar, Kd_scalar)
        """
        omega_n = 10.0 / T_orbit_s   # ~10x faster than orbit
        Kp = omega_n**2 * I_max
        Kd = 2.0 * zeta * omega_n * I_max
        return Kp, Kd
