"""
Magnetometer calibration from telemetry, in two steps.

The sensor reads B_meas = A·B + b + noise: A holds soft iron, gain errors and
misalignment, b the hard iron.  The calibration finds T and b so that
B ≈ T (B_meas − b).

Step 1, attitude-independent (an ellipsoid fit, after Alonso & Shuster's
TWOSTEP).  Whatever the attitude, the true field's magnitude at the
spacecraft's position is known from IGRF.  So

    |B_ref|² = (B_meas − b)ᵀ M (B_meas − b),    M = TᵀT

which is linear in the 10 numbers of (M, c = M b, d = bᵀ M b).  One least-squares
solve gives the hard iron and the symmetric part of T.  This needs only the
magnetometer and the orbit, so it works while tumbling, before any other sensor
is trusted.  It cannot see a rotation of the sensor axes, because rotating a
vector does not change its length.

Step 2, attitude-dependent.  With the star tracker's attitude the reference
field is known in body axes, so the remaining rotation (misalignment) is the
rotation that best maps the step-1 vectors onto it: Wahba's problem, solved
with an SVD.
"""

from dataclasses import dataclass

import numpy as np

from ..physics.geomagnetic import field_model
from ..utils.quaternions import quat_rotate_inv
from . import Downlink

UT = 1e-6   # work in µT: squares of 40 µT keep the least-squares problem well scaled


@dataclass(frozen=True)
class MagCalibration:
    T: np.ndarray        # B ≈ T (B_meas − b)
    b: np.ndarray        # hard iron (T)
    n_samples: int
    aligned: bool        # step 2 ran (an attitude reference was available)

    def apply(self, B_meas: np.ndarray) -> np.ndarray:
        return (np.asarray(B_meas) - self.b) @ self.T.T


def fit_magnitude(B_meas: np.ndarray, ref_magnitude: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Step 1: the symmetric T and hard iron b from the measured vectors and the known |B| at each sample."""
    x = B_meas / UT
    X = np.column_stack([x[:, 0] ** 2, x[:, 1] ** 2, x[:, 2] ** 2,
                         2 * x[:, 0] * x[:, 1], 2 * x[:, 0] * x[:, 2], 2 * x[:, 1] * x[:, 2],
                         -2 * x, np.ones(len(x))])
    p = np.linalg.lstsq(X, (ref_magnitude / UT) ** 2, rcond=None)[0]
    M = np.array([[p[0], p[3], p[4]], [p[3], p[1], p[5]], [p[4], p[5], p[2]]])
    b = np.linalg.solve(M, p[6:9])
    w, V = np.linalg.eigh(M)
    if w.min() <= 0:
        raise ValueError('ellipsoid fit failed: the field directions sampled do not span 3D (rotate the bus more)')
    return V @ np.diag(np.sqrt(w)) @ V.T, b * UT


def fit_alignment(B_cal: np.ndarray, B_ref_body: np.ndarray) -> np.ndarray:
    """Step 2: the rotation R minimizing Σ |B_ref_body − R B_cal|² (Wahba's problem)."""
    U, _, Vt = np.linalg.svd(B_ref_body.T @ B_cal)
    return U @ np.diag([1.0, 1.0, np.linalg.det(U) * np.linalg.det(Vt)]) @ Vt


def reference_field_eci(d: Downlink, field: str = 'igrf13') -> np.ndarray:
    """The ground's model of the field at every sample (the full IGRF: the ground can afford it)."""
    model = field_model(field, d.epoch_jd)
    return np.array([model(r, t) for r, t in zip(d.r_eci, d.t)])


def calibrate_magnetometer(d: Downlink, field: str = 'igrf13', mask: np.ndarray = None) -> MagCalibration:
    """Both steps on the samples selected by `mask` (default: every valid one)."""
    ok = ~np.isnan(d.mag_B[:, 0]) if mask is None else mask & ~np.isnan(d.mag_B[:, 0])
    B_ref = reference_field_eci(d, field)
    T_sym, b = fit_magnitude(d.mag_B[ok], np.linalg.norm(B_ref[ok], axis=1))
    T, aligned = T_sym, False
    if d.star_q is not None:
        both = ok & ~np.isnan(d.star_q[:, 0])
        if both.sum() >= 10:
            B_cal = (d.mag_B[both] - b) @ T_sym.T
            B_ref_body = np.array([quat_rotate_inv(q, B) for q, B in zip(d.star_q[both], B_ref[both])])
            T, aligned = fit_alignment(B_cal, B_ref_body) @ T_sym, True
    return MagCalibration(T, b, int(ok.sum()), aligned)
