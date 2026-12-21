"""
Rigid-body attitude dynamics for a 6U CubeSat.

The attitude state is represented by:
  q : quaternion [x, y, z, w] — orientation of body frame relative to ECI
  ω : angular velocity [ωx, ωy, ωz] in body frame (rad/s)

Equations of motion:
  Euler's rotational equation (body frame):
      I·ω̇ = τ_ext - ω × (I·ω)

  Quaternion kinematics:
      q̇ = 0.5 * Ω(ω) * q

where I is the spacecraft inertia tensor (3×3), τ_ext is the sum of all
external torques in the body frame (from magnetorquers, gravity gradient, etc.),
and Ω(ω) is the skew-symmetric kinematic matrix.

6U CubeSat geometry (default):
  Dimensions: 240 mm × 100 mm × 340 mm  (L × W × H)
  Body frame: +X along 240mm axis, +Y along 100mm axis, +Z along 340mm axis

  Inertia (uniform density box, mass m):
    Ixx = m*(b²+c²)/12  where b=0.1m (Y), c=0.34m (Z)
    Iyy = m*(a²+c²)/12  where a=0.24m (X), c=0.34m (Z)
    Izz = m*(a²+b²)/12  where a=0.24m (X), b=0.1m (Y)
"""

import numpy as np
from dataclasses import dataclass, field
from ..utils.quaternions import quat_kinematics_deriv, quat_normalize


# ---------------------------------------------------------------------------
# Bus physical parameters
# ---------------------------------------------------------------------------

@dataclass
class SpacecraftProperties:
    """
    Rigid box bus.  The defaults are a 6U CubeSat; any box-shaped bus is a
    different name, dimensions and mass.
    """

    # Dimensions (meters) — 6U flat format
    length_x: float = 0.240   # along body +X (m)
    length_y: float = 0.100   # along body +Y (m)
    length_z: float = 0.340   # along body +Z (m)

    # Mass properties
    mass_kg:  float = 8.0     # total wet mass (kg)

    # Measured inertia tensor; None → uniform-density box from mass and dimensions
    inertia_tensor: np.ndarray = None

    name: str = '6U CubeSat'

    @property
    def I(self) -> np.ndarray:
        if self.inertia_tensor is not None:
            return self.inertia_tensor
        m = self.mass_kg
        a, b, c = self.length_x, self.length_y, self.length_z
        return np.diag([m * (b**2 + c**2) / 12.0,
                        m * (a**2 + c**2) / 12.0,
                        m * (a**2 + b**2) / 12.0])

    @property
    def I_inv(self) -> np.ndarray:
        return np.linalg.inv(self.I)


# ---------------------------------------------------------------------------
# Equations of motion
# ---------------------------------------------------------------------------

def attitude_eom(t: float,
                 q: np.ndarray,
                 omega: np.ndarray,
                 torque_body: np.ndarray,
                 sc: SpacecraftProperties) -> tuple:
    """
    Compute derivatives of attitude state.

    Parameters
    ----------
    t : float
        Current time (unused in autonomous system, required for signature).
    q : ndarray (4,)
        Current quaternion [x,y,z,w], body → ECI.
    omega : ndarray (3,)
        Angular velocity in body frame (rad/s).
    torque_body : ndarray (3,)
        Net external torque in body frame (N·m).
    sc : SpacecraftProperties

    Returns
    -------
    dq : ndarray (4,)   quaternion derivative
    domega : ndarray (3,)  angular acceleration (rad/s²)
    """
    I     = sc.I
    I_inv = sc.I_inv

    # Euler's equation: I·ω̇ = τ − ω × (I·ω)
    gyroscopic = np.cross(omega, I @ omega)
    domega = I_inv @ (torque_body - gyroscopic)

    # Quaternion kinematics: q̇ = 0.5 * Ω(ω) * q
    dq = quat_kinematics_deriv(q, omega)

    return dq, domega


def full_state_eom(t: float,
                   state: np.ndarray,
                   sc: SpacecraftProperties,
                   torque_func) -> np.ndarray:
    """
    Combined orbital + attitude equations of motion.

    State layout (13 elements):
      [0:3]  r   — ECI position (m)
      [3:6]  v   — ECI velocity (m/s)
      [6:10] q   — quaternion [x,y,z,w]
      [10:13] ω  — body angular velocity (rad/s)

    Parameters
    ----------
    t : float
        Current simulation time (seconds).
    state : ndarray (13,)
    sc : SpacecraftProperties
    torque_func : callable(t, state) → ndarray(3,)
        Returns total external torque in body frame (N·m).

    Returns
    -------
    dstate : ndarray (13,)
    """
    from ..physics.orbit import MU_EARTH

    r = state[0:3]
    v = state[3:6]
    q = state[6:10]
    omega = state[10:13]

    # Normalize quaternion to prevent drift
    q = quat_normalize(q)

    # Orbital EOM
    r_mag = np.linalg.norm(r)
    a_grav = -(MU_EARTH / r_mag**3) * r

    # Attitude EOM
    torque = torque_func(t, state)
    dq, domega = attitude_eom(t, q, omega, torque, sc)

    return np.concatenate([v, a_grav, dq, domega])


# ---------------------------------------------------------------------------
# Gravity gradient torque (small perturbation, educational bonus)
# ---------------------------------------------------------------------------

def gravity_gradient_torque(r_eci: np.ndarray, q_body_to_eci: np.ndarray,
                              sc: SpacecraftProperties) -> np.ndarray:
    """
    Compute gravity gradient torque in body frame.

    τ_gg = (3μ/r⁵) * r̂_body × (I · r̂_body)

    This torque tends to align the minimum inertia axis with the local vertical.
    Typically 10⁻⁸ to 10⁻⁷ N·m for a 6U CubeSat at LEO — small but educational
    to include as an optional perturbation.
    """
    from ..physics.orbit import MU_EARTH
    from ..utils.quaternions import quat_rotate_inv

    r_mag = np.linalg.norm(r_eci)
    r_hat_eci = r_eci / r_mag
    r_hat_body = quat_rotate_inv(q_body_to_eci, r_hat_eci)

    factor = 3.0 * MU_EARTH / r_mag**3
    tau = factor * np.cross(r_hat_body, sc.I @ r_hat_body)
    return tau


# ---------------------------------------------------------------------------
# Initial condition generation (with optional perturbations for Monte Carlo)
# ---------------------------------------------------------------------------

def random_initial_attitude(rng: np.random.Generator = None) -> np.ndarray:
    """Generate a uniformly random unit quaternion."""
    if rng is None:
        rng = np.random.default_rng()
    # Use Shoemake's method for uniform distribution on SO(3)
    u1, u2, u3 = rng.random(3)
    q = np.array([
        np.sqrt(1 - u1) * np.sin(2*np.pi*u2),
        np.sqrt(1 - u1) * np.cos(2*np.pi*u2),
        np.sqrt(u1)     * np.sin(2*np.pi*u3),
        np.sqrt(u1)     * np.cos(2*np.pi*u3),
    ])
    return q


def perturbed_attitude(q_nominal: np.ndarray, sigma_deg: float,
                        rng: np.random.Generator = None) -> np.ndarray:
    """
    Perturb a nominal quaternion by a small random rotation.

    Parameters
    ----------
    q_nominal : ndarray (4,)
    sigma_deg : float  — 1-sigma perturbation angle in degrees
    rng : Generator

    Returns
    -------
    q_perturbed : ndarray (4,)
    """
    from ..utils.quaternions import quat_mult
    if rng is None:
        rng = np.random.default_rng()
    axis = rng.standard_normal(3)
    axis /= np.linalg.norm(axis)
    angle = np.radians(rng.normal(0, sigma_deg))
    q_perturbation = np.array([
        axis[0] * np.sin(angle/2),
        axis[1] * np.sin(angle/2),
        axis[2] * np.sin(angle/2),
        np.cos(angle/2),
    ])
    return quat_normalize(quat_mult(q_perturbation, q_nominal))
