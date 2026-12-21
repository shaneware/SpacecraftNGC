"""
Attitude Determination Algorithms: TRIAD and QUEST.

Both algorithms solve the same fundamental problem (Wahba's Problem):
given two or more vector measurements in body frame and their known
directions in inertial frame, find the rotation (attitude) that best
maps the inertial vectors to the body measurements.

Reference vectors used:
  r1 = Sun direction (from ephemeris)      — measured by sun sensor
  r2 = Magnetic field direction (from model) — measured by magnetometer

TRIAD (Three-Axis Attitude Determination):
------------------------------------------
Simple, algebraic method.  No iteration required.  Uses exactly 2 vectors.
Accurate when measurements are good, but does not optimally handle noise.

Steps:
  1. Form triad of orthonormal vectors in inertial frame from r1, r2:
       t1_I = r̂1
       t2_I = (r1 × r2) / |r1 × r2|
       t3_I = t1_I × t2_I
  2. Repeat with body-frame measurements b1, b2:
       t1_B = b̂1
       t2_B = (b1 × b2) / |b1 × b2|
       t3_B = t1_B × t2_B
  3. Rotation matrix (body → inertial):
       R = [t1_I | t2_I | t3_I] @ [t1_B | t2_B | t3_B]ᵀ
  4. Convert R to quaternion.

QUEST (Quaternion Estimator, Shuster & Oh 1981):
-------------------------------------------------
Solves Wahba's weighted least-squares problem optimally.
More robust than TRIAD when measurements are noisy.

Key insight: The optimal quaternion is the eigenvector corresponding
to the maximum eigenvalue of a special 4×4 matrix K.

Steps:
  1. Form matrix: B = Σ wᵢ bᵢ rᵢᵀ  (weighted sum of outer products)
  2. σ = tr(B),  S = B + Bᵀ,  z = [B₂₃-B₃₂, B₃₁-B₁₃, B₁₂-B₂₁]ᵀ
  3. K = [[σ,  zᵀ],
          [z,  S - σI]]
  4. Largest eigenvalue λ_max → corresponding eigenvector is q_optimal.

Reference: Shuster & Oh, "Three-Axis Attitude Determination from Vector
Observations", Journal of Guidance and Control, 1981.
"""

import numpy as np
from ..utils.quaternions import dcm_to_quat, quat_normalize


# ---------------------------------------------------------------------------
# TRIAD
# ---------------------------------------------------------------------------

def triad(r1_inertial: np.ndarray, r2_inertial: np.ndarray,
          b1_body: np.ndarray,     b2_body: np.ndarray) -> np.ndarray:
    """
    TRIAD attitude determination.

    Parameters
    ----------
    r1_inertial, r2_inertial : ndarray (3,)
        Reference vectors in inertial frame (e.g., sun, mag field).
        r1 should be the more accurate / trusted measurement.
    b1_body, b2_body : ndarray (3,)
        Same vectors measured in body frame.

    Returns
    -------
    q_body_to_inertial : ndarray (4,) = [x,y,z,w]
        Estimated attitude quaternion.
    """
    def _triad_vectors(v1, v2):
        t1 = v1 / (np.linalg.norm(v1) + 1e-20)
        cross = np.cross(v1, v2)
        c_norm = np.linalg.norm(cross)
        if c_norm < 1e-10:
            # Vectors are parallel — TRIAD is degenerate
            return None
        t2 = cross / c_norm
        t3 = np.cross(t1, t2)
        return t1, t2, t3

    triads_I = _triad_vectors(r1_inertial, r2_inertial)
    triads_B = _triad_vectors(b1_body, b2_body)

    if triads_I is None or triads_B is None:
        return np.array([0., 0., 0., 1.])  # identity — degenerate case

    t1_I, t2_I, t3_I = triads_I
    t1_B, t2_B, t3_B = triads_B

    # R maps body → inertial
    M_I = np.column_stack([t1_I, t2_I, t3_I])
    M_B = np.column_stack([t1_B, t2_B, t3_B])
    R = M_I @ M_B.T

    return dcm_to_quat(R)


# ---------------------------------------------------------------------------
# QUEST
# ---------------------------------------------------------------------------

def quest(ref_vectors_inertial: list, body_vectors: list,
          weights: list = None) -> np.ndarray:
    """
    QUEST quaternion estimator (Wahba's problem optimal solution).

    Parameters
    ----------
    ref_vectors_inertial : list of ndarray (3,)
        Unit reference vectors in inertial frame.
    body_vectors : list of ndarray (3,)
        Corresponding unit vectors measured in body frame.
    weights : list of float, optional
        Measurement weights (higher = more trusted).
        Default: equal weights.

    Returns
    -------
    q_body_to_inertial : ndarray (4,) = [x,y,z,w]
    """
    n = len(ref_vectors_inertial)
    if n < 2:
        raise ValueError("QUEST requires at least 2 vector measurements.")

    if weights is None:
        weights = [1.0 / n] * n

    # Normalize weights
    w_sum = sum(weights)
    w = [wi / w_sum for wi in weights]

    # Build B matrix: B = Σ wᵢ bᵢ rᵢᵀ
    B = np.zeros((3, 3))
    for i in range(n):
        b_i = np.array(body_vectors[i]) / (np.linalg.norm(body_vectors[i]) + 1e-20)
        r_i = np.array(ref_vectors_inertial[i]) / (np.linalg.norm(ref_vectors_inertial[i]) + 1e-20)
        B += w[i] * np.outer(b_i, r_i)

    # Scalar and matrix components
    sigma = np.trace(B)
    S = B + B.T
    z = np.array([B[1, 2] - B[2, 1],
                  B[2, 0] - B[0, 2],
                  B[0, 1] - B[1, 0]])

    # 4×4 K matrix (Davenport's K matrix)
    K = np.zeros((4, 4))
    K[0, 0]   = sigma
    K[0, 1:4] = z
    K[1:4, 0] = z
    K[1:4, 1:4] = S - sigma * np.eye(3)

    # Find eigenvector corresponding to maximum eigenvalue
    eigenvalues, eigenvectors = np.linalg.eigh(K)
    idx_max = np.argmax(eigenvalues)
    q_optimal = eigenvectors[:, idx_max]   # [w, x, y, z] from Davenport convention

    # Davenport's convention is [w, x, y, z]; convert to our [x, y, z, w]
    q_xyzw = np.array([q_optimal[1], q_optimal[2], q_optimal[3], q_optimal[0]])

    return quat_normalize(q_xyzw)


# ---------------------------------------------------------------------------
# Attitude error metrics
# ---------------------------------------------------------------------------

def attitude_error(q_estimated: np.ndarray, q_true: np.ndarray) -> dict:
    """
    Compute attitude determination error metrics.

    Returns dict with:
      'angle_deg' : scalar rotation angle error in degrees
      'q_error'   : error quaternion
      'euler_deg' : roll/pitch/yaw error in degrees
    """
    from ..utils.quaternions import quat_mult, quat_conj, quat_to_euler, quat_angle

    q_err = quat_mult(quat_conj(q_true), q_estimated)
    q_err = quat_normalize(q_err)

    angle_deg = np.degrees(quat_angle(q_err))
    euler_deg = np.degrees(quat_to_euler(q_err))

    return {
        'angle_deg': angle_deg,
        'q_error':   q_err,
        'euler_deg': euler_deg,
    }


# ---------------------------------------------------------------------------
# Sun + magnetometer estimators, selectable by name
# ---------------------------------------------------------------------------

def _unit(v: np.ndarray) -> np.ndarray:
    return v / (np.linalg.norm(v) + 1e-30)


def quest_sun_mag(s_eci, B_eci, s_body, B_body) -> np.ndarray:
    """QUEST on the sun and field vectors, trusting the sun sensor more (0.7 / 0.3)."""
    return quest([s_eci, _unit(B_eci)], [s_body, _unit(B_body)], weights=[0.7, 0.3])


# name -> estimator(s_eci, B_eci, s_body, B_body) -> q_body_to_eci
ESTIMATORS = {
    'quest': quest_sun_mag,
    'triad': triad,
}


# ---------------------------------------------------------------------------
# Sensor noise models
# ---------------------------------------------------------------------------

def noisy_sun_vector(s_true_body: np.ndarray, sigma_deg: float,
                      rng: np.random.Generator = None) -> np.ndarray:
    """
    Add pointing noise to sun sensor measurement.
    sigma_deg : 1-sigma angular noise (typical fine sun sensor: 0.1°).
    """
    if rng is None:
        rng = np.random.default_rng()
    perp = np.cross(s_true_body, rng.standard_normal(3))
    if np.linalg.norm(perp) < 1e-10:
        perp = np.array([1., 0., 0.])
    perp /= np.linalg.norm(perp)
    angle = np.radians(rng.normal(0.0, sigma_deg))
    # Rodrigues' rotation
    s_noisy = (s_true_body * np.cos(angle)
               + np.cross(perp, s_true_body) * np.sin(angle)
               + perp * np.dot(perp, s_true_body) * (1 - np.cos(angle)))
    norm = np.linalg.norm(s_noisy)
    return s_noisy / norm if norm > 1e-10 else s_true_body


def noisy_mag_vector(B_true: np.ndarray, sigma_nT: float = 50.0,
                      rng: np.random.Generator = None) -> np.ndarray:
    """
    Add magnetometer noise to magnetic field measurement.
    sigma_nT : 1-sigma noise in nanotesla (typical CubeSat magnetometer: 10-100 nT).
    """
    if rng is None:
        rng = np.random.default_rng()
    noise = rng.standard_normal(3) * (sigma_nT * 1e-9)
    return B_true + noise
