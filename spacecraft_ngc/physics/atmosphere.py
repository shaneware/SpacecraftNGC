"""
Atmospheric drag on a box-shaped bus.

Density comes from the piecewise exponential model in Vallado, "Fundamentals of
Astrodynamics and Applications", Table 8-4 (a static, solar-average atmosphere;
real density varies by 10× with solar activity, which this model ignores).

Drag force: F = −½ ρ Cd A |v_rel| v_rel, where v_rel is velocity relative to the
co-rotating atmosphere and A is the box area projected along v_rel, which changes
with attitude.  In 400 km LEO a 6U CubeSat feels ~1e-6 m/s² (≈ 0.1 µg): it slowly
lowers the orbit but is far below what a MEMS accelerometer can resolve.
Drag torque (center of pressure offset) is not modeled yet.
"""

import numpy as np

from ..utils.quaternions import cross3, quat_rotate_inv

R_EARTH_KM = 6378.137
OMEGA_EARTH = np.array([0.0, 0.0, 7.292115e-5])   # rad/s, Earth rotation in ECI

# base altitude (km), base density (kg/m³), scale height (km)
_VALLADO = np.array([
    (0, 1.225, 7.249), (25, 3.899e-2, 6.349), (30, 1.774e-2, 6.682),
    (40, 3.972e-3, 7.554), (50, 1.057e-3, 8.382), (60, 3.206e-4, 7.714),
    (70, 8.770e-5, 6.549), (80, 1.905e-5, 5.799), (90, 3.396e-6, 5.382),
    (100, 5.297e-7, 5.877), (110, 9.661e-8, 7.263), (120, 2.438e-8, 9.473),
    (130, 8.484e-9, 12.636), (140, 3.845e-9, 16.149), (150, 2.070e-9, 22.523),
    (180, 5.464e-10, 29.740), (200, 2.789e-10, 37.105), (250, 7.248e-11, 45.546),
    (300, 2.418e-11, 53.628), (350, 9.518e-12, 53.298), (400, 3.725e-12, 58.515),
    (450, 1.585e-12, 60.828), (500, 6.967e-13, 63.822), (600, 1.454e-13, 71.835),
    (700, 3.614e-14, 88.667), (800, 1.170e-14, 124.64), (900, 5.245e-15, 181.05),
    (1000, 3.019e-15, 268.00),
])

DRAG_COEFFICIENT = 2.2   # typical free-molecular flow value for a flat-faced bus


def density(r_eci: np.ndarray) -> float:
    """Atmospheric density (kg/m³) at a position."""
    h = np.linalg.norm(r_eci) / 1000.0 - R_EARTH_KM
    i = max(0, np.searchsorted(_VALLADO[:, 0], h, side='right') - 1)
    h0, rho0, H = _VALLADO[i]
    return float(rho0 * np.exp(-(h - h0) / H))


def projected_area(v_hat_body: np.ndarray, lengths: tuple) -> float:
    """Area (m²) of a box with edge lengths (x, y, z) seen along a body-frame direction."""
    lx, ly, lz = lengths
    face_areas = np.array([ly * lz, lx * lz, lx * ly])
    return float(np.sum(face_areas * np.abs(v_hat_body)))


def drag_acceleration(r_eci, v_eci, q_body_to_eci, lengths, mass_kg) -> np.ndarray:
    """Drag acceleration (m/s², ECI) on the bus at this attitude."""
    v_rel = v_eci - cross3(OMEGA_EARTH, r_eci)
    speed = np.linalg.norm(v_rel)
    if speed == 0.0:
        return np.zeros(3)
    area = projected_area(quat_rotate_inv(q_body_to_eci, v_rel / speed), lengths)
    return -0.5 * density(r_eci) * DRAG_COEFFICIENT * area * speed * v_rel / mass_kg
