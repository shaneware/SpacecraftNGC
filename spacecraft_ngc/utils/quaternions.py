"""
Quaternion utilities for spacecraft attitude representation.

Convention: q = [q1, q2, q3, q0] where q0 is the scalar part (scalar-last).
This matches scipy.spatial.transform.Rotation and is common in modern aerospace.

A quaternion represents a rotation: if we rotate by angle θ about unit axis n̂,
    q = [n̂ * sin(θ/2), cos(θ/2)]

The Direction Cosine Matrix (DCM) R maps vectors FROM body frame TO inertial frame:
    v_inertial = R @ v_body
"""

import numpy as np


# ---------------------------------------------------------------------------
# Core quaternion operations
# ---------------------------------------------------------------------------

def cross3(a, b) -> np.ndarray:
    """a × b for 3-vectors; several times faster than np.cross inside the integrator."""
    return np.array([a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]])


def quat_mult(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """
    Quaternion multiplication q1 ⊗ q2.  [x,y,z,w] convention.

    Physical meaning: first apply rotation q2, then apply rotation q1.
    """
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    ])


def quat_conj(q: np.ndarray) -> np.ndarray:
    """Return quaternion conjugate (= inverse for unit quaternion)."""
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quat_normalize(q: np.ndarray) -> np.ndarray:
    """Normalize quaternion to unit length."""
    n = np.linalg.norm(q)
    if n < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return q / n


def quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """
    Rotate vector v by quaternion q.
    v_rotated = q ⊗ [v; 0] ⊗ q*
    Rotates a vector FROM body frame TO inertial frame.
    """
    v_q = np.array([v[0], v[1], v[2], 0.0])
    return quat_mult(quat_mult(q, v_q), quat_conj(q))[:3]


def quat_rotate_inv(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """
    Rotate vector v by inverse of quaternion q.
    Transforms a vector FROM inertial frame TO body frame.
    """
    return quat_rotate(quat_conj(q), v)


# ---------------------------------------------------------------------------
# Conversions
# ---------------------------------------------------------------------------

def quat_to_dcm(q: np.ndarray) -> np.ndarray:
    """
    Convert unit quaternion to 3x3 Direction Cosine Matrix.
    R maps body-frame vectors to inertial-frame vectors: v_I = R @ v_B
    q = [x, y, z, w]
    """
    x, y, z, w = q
    R = np.array([
        [1 - 2*(y*y + z*z),   2*(x*y - w*z),       2*(x*z + w*y)],
        [2*(x*y + w*z),       1 - 2*(x*x + z*z),   2*(y*z - w*x)],
        [2*(x*z - w*y),       2*(y*z + w*x),       1 - 2*(x*x + y*y)],
    ])
    return R


def dcm_to_quat(R: np.ndarray) -> np.ndarray:
    """
    Convert 3x3 DCM to unit quaternion using Shepperd's method.
    Returns q = [x, y, z, w].
    """
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return quat_normalize(np.array([x, y, z, w]))


def quat_to_euler(q: np.ndarray) -> np.ndarray:
    """
    Convert quaternion to ZYX Euler angles (roll, pitch, yaw) in radians.
    q = [x, y, z, w]
    """
    x, y, z, w = q
    roll  = np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = np.arcsin(np.clip(2*(w*y - z*x), -1.0, 1.0))
    yaw   = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return np.array([roll, pitch, yaw])


def euler_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert ZYX Euler angles to quaternion q = [x, y, z, w]."""
    cr, sr = np.cos(roll/2),  np.sin(roll/2)
    cp, sp = np.cos(pitch/2), np.sin(pitch/2)
    cy, sy = np.cos(yaw/2),   np.sin(yaw/2)
    w = cr*cp*cy + sr*sp*sy
    x = sr*cp*cy - cr*sp*sy
    y = cr*sp*cy + sr*cp*sy
    z = cr*cp*sy - sr*sp*cy
    return quat_normalize(np.array([x, y, z, w]))


def quat_error(q_current: np.ndarray, q_desired: np.ndarray) -> np.ndarray:
    """
    Compute attitude error quaternion: q_e = q_desired^{-1} ⊗ q_current.
    The vector part of q_e is used in PD control as the attitude error.
    """
    return quat_mult(quat_conj(q_desired), q_current)


# ---------------------------------------------------------------------------
# Kinematics matrix
# ---------------------------------------------------------------------------

def omega_matrix(omega: np.ndarray) -> np.ndarray:
    """
    4x4 skew-symmetric matrix Ω(ω) for quaternion kinematics.
    q̇ = 0.5 * Ω(ω) @ q   (where q = [x,y,z,w])

    This encodes the differential equation relating angular velocity
    in body frame to the rate of change of the orientation quaternion.
    """
    wx, wy, wz = omega
    return 0.5 * np.array([
        [ 0,   wz, -wy,  wx],
        [-wz,  0,   wx,  wy],
        [ wy, -wx,  0,   wz],
        [-wx, -wy, -wz,  0 ],
    ])


def quat_kinematics_deriv(q: np.ndarray, omega_body: np.ndarray) -> np.ndarray:
    """
    Compute quaternion rate from body angular velocity.
    q̇ = 0.5 * Ω(ω) @ q
    """
    return omega_matrix(omega_body) @ q


# ---------------------------------------------------------------------------
# Attitude angle from quaternion
# ---------------------------------------------------------------------------

def quat_angle(q: np.ndarray) -> float:
    """
    Return the rotation angle (radians) represented by quaternion q.

    2·atan2(|v|, |w|), not 2·acos(|w|): near zero angle w ≈ 1 and acos turns a rounding
    error of 1e-16 in w into an angle error of about 1e-8 rad.  atan2 keeps full relative
    precision at every angle.
    """
    return 2.0 * np.arctan2(np.linalg.norm(q[:3]), abs(q[3]))


def attitude_error_angle_deg(q_current: np.ndarray, q_desired: np.ndarray) -> float:
    """Return attitude error angle in degrees between current and desired orientation."""
    q_e = quat_error(q_current, q_desired)
    return np.degrees(quat_angle(q_e))
