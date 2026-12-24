"""
Gyro calibration against the star tracker, from telemetry.

The gyro reads ω_meas = K ω + b + noise.  K = I + (scale-factor errors on the
diagonal) + (axis non-orthogonality off it), times the gyro's mounting rotation
relative to the star tracker.  b is the bias.

The star tracker gives the attitude, and the change in attitude between two
solutions gives the rate it actually turned at, in star-tracker axes:

    ω_star ≈ 2·vec(q_k⁻¹ ⊗ q_k+1) / Δt

The gyro's average over the same interval should then equal K ω_star + b,
which is linear in the 12 unknowns of K and b, so one least-squares solve finds
them.  This only works if ω_star points in many directions during the pass.
Spinning about a single axis cannot separate that axis's scale factor from the
other axes' alignment: the problem is unobservable.  Hence calibration passes
are slow tumbles or slews about several axes.

K's polar decomposition K = R·P separates a rotation R, which is the gyro to
star-tracker alignment, from a symmetric P, whose diagonal holds the scale
factors and whose off-diagonal holds the non-orthogonality.  Only the relative
alignment of the two sensors is observable.  The body frame itself is defined
by convention, here by the star tracker.

The bias found here is only the pass average, because the bias changes at every
power cycle.  That is why the MEKF estimates it onboard instead.
"""

from dataclasses import dataclass

import numpy as np

from ..utils.quaternions import quat_conj, quat_mult
from . import Downlink


@dataclass(frozen=True)
class GyroCalibration:
    K: np.ndarray        # ω_meas ≈ K ω + b
    b: np.ndarray        # pass-average bias (rad/s)
    n_pairs: int
    rate_rms: float      # RMS of the star-tracker rates used (rad/s): the excitation

    def apply(self, omega_meas: np.ndarray) -> np.ndarray:
        return np.linalg.solve(self.K, (np.asarray(omega_meas) - self.b).T).T

    def decompose(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(R alignment, scale-factor errors (3,), non-orthogonality (symmetric, zero diagonal))."""
        U, s, Vt = np.linalg.svd(self.K)
        R = U @ Vt
        P = Vt.T @ np.diag(s) @ Vt
        return R, np.diag(P) - 1.0, P - np.diag(np.diag(P))


def star_rates(t: np.ndarray, q: np.ndarray, max_gap_s: float) -> tuple[np.ndarray, np.ndarray]:
    """(k, ω) for each pair of consecutive star solutions at most max_gap_s apart; ω in star-tracker axes."""
    ok = ~np.isnan(q[:, 0])
    k = np.flatnonzero(ok[:-1] & ok[1:] & (np.diff(t) <= max_gap_s))
    rates = np.empty((len(k), 3))
    for j, i in enumerate(k):
        dq = quat_mult(quat_conj(q[i]), q[i + 1])
        if dq[3] < 0:
            dq = -dq
        rates[j] = 2.0 * dq[:3] / (t[i + 1] - t[i])
    return k, rates


def calibrate_gyro(d: Downlink, max_gap_s: float = 5.0, mask: np.ndarray = None) -> GyroCalibration:
    k, w_star = star_rates(d.t, d.star_q, max_gap_s)
    # The gyro's average over the same interval as the star pair.  The telemetry's frame
    # average (delta angle / Δt) covers it exactly.  Two end-point samples are a poor stand-in:
    # they carry the full per-sample noise, and on a sinusoidal maneuver their mean is low by
    # (ωΔt)²/12, which the fit cannot tell from a scale-factor error.
    if d.gyro_mean is not None:
        g = d.gyro_mean[k + 1].copy()
        gap = np.diff(d.t)[k] > max_gap_s
        g[gap] = np.nan
    else:
        g = 0.5 * (d.gyro[k] + d.gyro[k + 1])
    keep = ~np.isnan(g[:, 0])
    if mask is not None:
        keep &= mask[k]
    k, w_star, g = k[keep], w_star[keep], g[keep]
    if len(k) < 12:
        raise ValueError(f'only {len(k)} star-tracker rate samples: need the tracker to see stars during the pass')
    X = np.column_stack([w_star, np.ones(len(k))])
    coef = np.linalg.lstsq(X, g, rcond=None)[0]           # (4, 3): rows are K columns, then b
    return GyroCalibration(coef[:3].T, coef[3], len(k), float(np.sqrt(np.mean(w_star ** 2))))
