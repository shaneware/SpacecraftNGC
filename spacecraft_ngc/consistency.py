"""
Is the filter honest?  Consistency checks for a Kalman filter's covariance.

A Kalman filter reports not only an estimate but how wrong it thinks it is (its
covariance P).  The controller, fault detection and every knowledge budget
trust that number, so it has to be right.  Two standard tests:

  • NEES, normalized estimation error squared: ε = eᵀ P⁻¹ e, with e the TRUE
    error.  Needs truth, so only a simulation can compute it.  If P is right,
    ε is χ²-distributed with as many degrees of freedom as e has (3 for the
    attitude): it averages 3, and 95% of samples fall in [0.22, 9.35].
      mean ≫ dof → overconfident (P too small): the filter ignores measurements
                   it should listen to and can diverge.
      mean ≪ dof → underconfident (P too big): it is more accurate than it
                   claims, and wastes measurements or margin.
  • NIS, normalized innovation squared: ν = rᵀ S⁻¹ r, with r the measurement
    residual and S its predicted covariance.  Needs no truth, so flight software
    and the ground can monitor it in telemetry.  Its mean per degree of
    freedom should be 1.

Samples of one run are correlated in time, so one run's average is a rough
check; Monte Carlo averages over runs (Phase 5) make it rigorous.
"""

from dataclasses import dataclass

import numpy as np
from scipy.stats import chi2

from .utils.quaternions import quat_conj, quat_mult


def attitude_error_vector(q_est: np.ndarray, q_true: np.ndarray) -> np.ndarray:
    """δθ (rad, body axes) with q_true = q_est ⊗ δq(δθ): the filter's own error definition."""
    dq = quat_mult(quat_conj(q_est), q_true)
    if dq[3] < 0:
        dq = -dq
    return 2.0 * dq[:3]


def chi2_band(dof: int, level: float = 0.95) -> tuple[float, float]:
    a = (1.0 - level) / 2.0
    return float(chi2.ppf(a, dof)), float(chi2.ppf(1.0 - a, dof))


@dataclass(frozen=True)
class Consistency:
    t: np.ndarray            # times with a covariance
    nees_attitude: np.ndarray   # 3 dof
    nees_full: np.ndarray       # 6 dof: attitude and gyro bias
    nis_per_dof: float          # mean NIS / dof over every update
    in_band: float              # fraction of attitude NEES samples inside the 95% band

    @property
    def mean_attitude(self) -> float:
        return float(np.mean(self.nees_attitude))

    def verdict(self) -> str:
        m = self.mean_attitude / 3.0
        if m > 2.0:
            return 'overconfident: errors are larger than the covariance admits'
        if m < 0.5:
            return 'underconfident: errors are smaller than the covariance claims'
        return 'consistent'


def consistency(result) -> Consistency | None:
    """NEES and NIS of a run whose estimator reported a covariance; None if it did not."""
    has = ~np.isnan(result.cov_hist[:, 0, 0])
    if not has.any():
        return None
    imu = next((n for n, k in result.sensor_kinds.items() if k == 'imu'), None)
    true_bias = result.sensor_hist.get(f'{imu}.gyro_bias') if imu else None
    if true_bias is None:
        true_bias = np.zeros_like(result.bias_est_hist)
    idx = np.flatnonzero(has)
    att, full = np.empty(len(idx)), np.empty(len(idx))
    for j, i in enumerate(idx):
        P = result.cov_hist[i]
        e = np.concatenate([attitude_error_vector(result.q_est_hist[i], result.q_hist[i]),
                            true_bias[i] - result.bias_est_hist[i]])
        att[j] = e[:3] @ np.linalg.solve(P[:3, :3], e[:3])
        full[j] = e @ np.linalg.solve(P, e)
    lo, hi = chi2_band(3)
    dof = result.nis_dof_hist.sum()
    return Consistency(result.t[idx], att, full,
                       float(result.nis_hist.sum() / dof) if dof else float('nan'),
                       float(np.mean((att >= lo) & (att <= hi))))
