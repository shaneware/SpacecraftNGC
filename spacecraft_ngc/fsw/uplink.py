"""
The flight parameter table: a run's configuration as the FswParams message.

On a real mission the ground builds this table and uplinks it; the flight
software reads its whole configuration from it.  The C++ flight software works
this way: it knows nothing about Python objects, only the bytes of FswParams.
Everything a ground system computes in advance is done here, in Python:
  • filter noise from the sensor datasheets (MekfEstimator.tuning),
  • the onboard IGRF coefficients for the epoch's date,
  • gains in SI units.

    fsw_params(cfg) -> FswParams       raises ValueError for anything not yet ported
"""

import numpy as np

from ..control.laws import (BdotDetumble, CalibrationManeuver, FreeTumble, GyroRateDamping, PDPointing,
                            PDWheels)
from ..estimation import MekfEstimator, PerfectKnowledge, RateFromGyro
from ..physics.geomagnetic import decimal_year, igrf_coefficients
from .messages import (IGRF_NMAX, ControlLawKind, EstimatorKind, FieldModelKind, FswParams, VectorMethod)

# Onboard field-model keys (physics.geomagnetic.FIELD_MODELS) -> IGRF degree; None = fixed dipole.
_FIELD_DEGREE = {'igrf13': 13, 'igrf8': 8, 'igrf1': 1, 'fixed_dipole': None}


def _field(p: FswParams, key: str, epoch_jd: float):
    nmax = _FIELD_DEGREE[key]
    if nmax is None:
        p.field_model = FieldModelKind.FIXED_DIPOLE
        return
    g, h = igrf_coefficients(decimal_year(epoch_jd), nmax)
    size = IGRF_NMAX + 1
    G, H = np.zeros((size, size)), np.zeros((size, size))
    G[:nmax + 1, :nmax + 1], H[:nmax + 1, :nmax + 1] = g, h
    p.field_model, p.igrf_nmax, p.igrf_g, p.igrf_h = FieldModelKind.IGRF, nmax, G.ravel(), H.ravel()


def _estimator(p: FswParams, est, cfg):
    if isinstance(est, PerfectKnowledge):
        p.estimator = EstimatorKind.PERFECT
    elif isinstance(est, RateFromGyro):
        p.estimator = EstimatorKind.RATE_FROM_GYRO
        p.use_gyro, p.use_magnetometer = est.use_gyro, est.use_magnetometer
        p.use_star_tracker, p.use_vector_method = est.use_star_tracker, est.use_vector_method
        p.vector_method = VectorMethod[est.vector_method.upper()]
        _field(p, est.reference_field, cfg.epoch_jd)
    elif isinstance(est, MekfEstimator):
        t = est.tuning(cfg)
        p.estimator = EstimatorKind.MEKF
        p.mekf_use_star, p.mekf_use_sun, p.mekf_use_mag = t.use_star, t.use_sun, t.use_mag
        p.mekf_sigma_v, p.mekf_sigma_u, p.mekf_bias_var0 = t.sigma_v, t.sigma_u, t.bias_var0
        p.mekf_R_star = np.asarray(t.R_star, float).ravel()
        p.mekf_sun_sigma, p.mekf_mag_sigma = t.sun_sigma, t.mag_sigma
        _field(p, est.reference_field, cfg.epoch_jd)
    else:
        raise ValueError(f'The C++ flight software has no {type(est).__name__} estimator yet.')


def _control(p: FswParams, law):
    if isinstance(law, FreeTumble):
        p.control = ControlLawKind.FREE_TUMBLE
    elif isinstance(law, BdotDetumble):
        p.control, p.ctrl_gain, p.ctrl_m_max = ControlLawKind.BDOT, law.gain, law.m_max
    elif isinstance(law, GyroRateDamping):
        p.control, p.ctrl_gain, p.ctrl_m_max = ControlLawKind.RATE_DAMPING, law.gain, law.m_max
    elif isinstance(law, PDPointing):
        # PDController's dipole limit is fixed at 0.2 A·m² (pd_controller.py)
        p.control, p.ctrl_kp, p.ctrl_kd, p.ctrl_m_max = ControlLawKind.PD_MAGNETIC, law.kp, law.kd, 0.2
    elif isinstance(law, PDWheels):
        p.control, p.ctrl_kp, p.ctrl_kd = ControlLawKind.PD_WHEELS, law.kp, law.kd
        p.ctrl_gain, p.ctrl_m_max, p.ctrl_rate = law.k_dump, law.m_max, np.radians(law.max_slew_deg_s)
    elif isinstance(law, CalibrationManeuver):
        p.control, p.ctrl_kd = ControlLawKind.CAL_MANEUVER, law.kd
        p.ctrl_rate, p.ctrl_period = np.radians(law.rate_deg_s), law.period_s
    else:
        raise ValueError(f'The C++ flight software has no {type(law).__name__} control law yet.')


def fsw_params(cfg) -> FswParams:
    """The parameter table for one run."""
    p = FswParams(dt=cfg.steps()[0], epoch_jd=cfg.epoch_jd, inertia=np.asarray(cfg.spacecraft.I, float).ravel())
    axes = cfg.wheels.axes                                   # 3 × n, one column per wheel
    n = axes.shape[1]
    p.n_wheels = n
    p.wheel_axes[:3 * n] = axes.T.ravel()
    _estimator(p, cfg.estimator, cfg)
    _control(p, cfg.control)
    return p
