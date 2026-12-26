"""
The flight parameter table: a run's configuration as the FswParams message.

On a real mission the ground builds this table and uplinks it; the flight
software reads its whole configuration from it.  The C++ flight software works
this way: it knows nothing about Python objects, only the bytes of FswParams.
Everything a ground system computes in advance is done here, in Python:
  • filter noise from the sensor datasheets (MekfEstimator.tuning),
  • the onboard IGRF coefficients for the epoch's date,
  • gains in SI units, and the wheel pointing gain matrices designed from the inertia
    and the flight-software step (control/design.py: PD, PID by pole placement, LQR).

    fsw_params(cfg) -> FswParams       raises ValueError for anything not yet ported
"""

import numpy as np

from ..control.design import PointingGains
from ..control.laws import (BdotDetumble, CalibrationManeuver, FreeTumble, GyroRateDamping, PDPointing,
                            PDWheels, SunSafeSpin, WheelPointing)
from ..estimation import MekfEstimator, PerfectKnowledge, RateFromGyro, primary_sensors
from ..physics.geomagnetic import decimal_year, igrf_coefficients
from .messages import (IGRF_NMAX, MAX_RODS, MAX_WHEELS, AdcsMode, ControlLawKind, EstimatorKind, FieldModelKind,
                       FswParams, SystemMode, VectorMethod)
from .modes import ALLOWED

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


def _wheel_pointing(p: FswParams, g: PointingGains):
    """The gain-matrix pointing controller's table (control/pointing.py)."""
    p.wp_Kp, p.wp_Ki, p.wp_Kd = (np.asarray(K, float).ravel() for K in (g.Kp, g.Ki, g.Kd))
    p.wp_p_limit, p.wp_i_zone, p.wp_i_max, p.wp_tau_sat = g.p_limit, g.i_zone, g.i_max, g.tau_sat
    p.wp_dump, p.wp_m_max = g.k_dump, g.m_max
    p.wp_ff_gravity, p.wp_ff_dipole = g.ff_gravity, g.ff_dipole
    p.wp_dipole_est = np.zeros(3) if g.dipole_est is None else np.asarray(g.dipole_est, float)


def gains_from_params(p: FswParams) -> PointingGains:
    """What the flight software reads back from the table: the inverse of _wheel_pointing."""
    return PointingGains(p.wp_Kp.reshape(3, 3), p.wp_Ki.reshape(3, 3), p.wp_Kd.reshape(3, 3), p.wp_p_limit,
                         p.wp_i_zone, p.wp_i_max, p.wp_tau_sat, p.wp_dump, p.wp_m_max, bool(p.wp_ff_gravity),
                         bool(p.wp_ff_dipole), np.asarray(p.wp_dipole_est, float))


def _control(p: FswParams, law, cfg):
    if isinstance(law, WheelPointing):
        p.control = ControlLawKind.WHEEL_POINTING
        _wheel_pointing(p, law.gains(cfg))
    elif isinstance(law, FreeTumble):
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
        p.control, p.ctrl_kp, p.ctrl_kd = ControlLawKind.CAL_MANEUVER, law.kp, law.kd
        p.ctrl_rate, p.ctrl_period = np.radians(law.rate_deg_s), law.period_s
    elif isinstance(law, SunSafeSpin):
        p.control, p.ctrl_gain, p.ctrl_kp = ControlLawKind.SUN_SAFE, law.gain, law.kp
        p.ctrl_spin, p.ctrl_m_max = np.radians(law.spin_deg_s), law.m_max
    else:
        raise ValueError(f'The C++ flight software has no {type(law).__name__} control law yet.')


def fsw_params(cfg) -> FswParams:
    """The parameter table for one run."""
    p = FswParams(dt=cfg.steps()[0], epoch_jd=cfg.epoch_jd, inertia=np.asarray(cfg.spacecraft.I, float).ravel())
    axes = cfg.wheels.axes                                   # 3 × n, one column per wheel
    n = axes.shape[1]
    if n > MAX_WHEELS:
        raise ValueError(f'{n} reaction wheels fitted; the flight-software interface carries at most {MAX_WHEELS}')
    p.n_wheels = n
    p.wheel_axes[:3 * n] = axes.T.ravel()
    p.wheel_tau_max[:n] = [w.tau_max for w in cfg.wheels.wheels]
    p.wheel_h_max[:n] = [w.h_max for w in cfg.wheels.wheels]
    rods = cfg.magnetorquers.rods
    if len(rods) > MAX_RODS:
        raise ValueError(f'{len(rods)} magnetorquer rods fitted; the flight-software interface carries at most {MAX_RODS}')
    p.n_rods = len(rods)
    p.rod_axes[:3 * len(rods)] = cfg.magnetorquers.axes.ravel()
    p.rod_m_max[:len(rods)] = [rod.m_max for rod in rods]
    _estimator(p, cfg.estimator, cfg)
    _navigation(p, cfg)
    _control(p, cfg.control, cfg)
    _layout(p, cfg)
    if cfg.modes is not None:
        _modes(p, cfg.modes)
        _wheel_pointing(p, cfg.modes.pointing().gains(cfg))
    if cfg.calibration is not None:
        cfg.calibration.write(p)                 # else the zeros: no correction
        from . import calibration
        if not calibration.check(p):
            raise ValueError(f'The uploaded calibration ({cfg.calibration.source or "unnamed"}) is not finite '
                             'or makes a sensor singular.')
    return p


def _navigation(p: FswParams, cfg):
    """The navigation filter's tuning, from the receiver's datasheet, and the uploaded state vector:
    the true starting orbit plus the launch provider's error (NavConfig.prior_error_*)."""
    from ..physics.orbit import elements_to_eci
    from .messages import NavKind
    nav = cfg.navigation
    p.nav_kind = NavKind.TRUTH if nav.kind == 'truth' else NavKind.GNSS_EKF
    r0, v0 = elements_to_eci(cfg.orbital_elements)
    p.nav_r0 = np.asarray(r0, float) + np.asarray(nav.prior_error_m, float)
    p.nav_v0 = np.asarray(v0, float) + np.asarray(nav.prior_error_mps, float)
    p.nav_sigma_r0, p.nav_sigma_v0 = nav.sigma_r0_m, nav.sigma_v0_mps
    rx = next((s for s in cfg.sensors if s.kind == 'gnss' and s.enabled), None)
    # The receiver's position error has a white part and a slow part correlated over minutes.
    # The slow part is a filter state (nav_sigma_b, nav_tau_b): treated as white noise, ten
    # fixes would look ten times better than one, and the filter would believe it knew the
    # position to centimetres.
    if rx is not None:
        p.nav_sigma_r, p.nav_sigma_v = rx.white_sigma_m, rx.velocity_sigma_mps
        p.nav_sigma_b, p.nav_tau_b, p.nav_pdop_ref = rx.corr_sigma_m, rx.corr_time_s, rx.pdop_full_sky
    else:
        p.nav_sigma_r, p.nav_sigma_v, p.nav_sigma_b, p.nav_tau_b, p.nav_pdop_ref = 10.0, 0.1, 10.0, 600.0, 1.5
    p.nav_sigma_r *= nav.meas_inflation
    p.nav_sigma_v *= nav.meas_inflation
    p.nav_accel_noise, p.nav_gate = nav.accel_noise, nav.gate
    p.nav_fix_timeout, p.nav_reset_fixes = nav.fix_timeout_s, int(nav.reset_fixes)


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _layout(p: FswParams, cfg):
    """Where the array, the payload and the star tracker point: guidance and keep-out checks need them."""
    from ..layouts import Payload                    # here: layouts imports the sensors
    if len(cfg.solar_panel_normals):
        p.array_axis = _unit(cfg.solar_panel_normals[0])
    elif cfg.modes is not None or isinstance(cfg.control, SunSafeSpin):
        raise ValueError('sun-safe and sun-point need a solar array to turn to the Sun (Bus panel → Solar arrays)')
    else:
        p.array_axis = np.array([0.0, 0.0, 1.0])     # unused: only the modes and sun-safe point the array
    payload = cfg.payload if cfg.payload is not None else Payload()     # no payload: −Z is the Earth-facing axis
    p.payload_axis, p.payload_track_axis = _unit(payload.boresight), _unit(payload.track_axis)
    p.payload_sun_excl = np.radians(payload.sun_exclusion_deg)
    star = primary_sensors(cfg).get('star_tracker')
    p.has_star_tracker = star is not None
    if star is not None:
        p.star_axis = _unit(star.mount.axis)
        p.star_sun_excl, p.star_earth_excl = np.radians(star.sun_exclusion_deg), np.radians(star.earth_exclusion_deg)


def _modes(p: FswParams, m):
    """ModeConfig (fsw/modes.py) in flight units: angles in radians."""
    rad = np.radians
    p.modes_enabled = True
    p.initial_system_mode, p.initial_adcs_mode = SystemMode[m.initial_system_mode], AdcsMode[m.initial_adcs_mode]
    if p.initial_adcs_mode not in ALLOWED[p.initial_system_mode]:
        raise ValueError(f'{m.initial_adcs_mode} is not allowed in system mode {m.initial_system_mode}')
    p.detumble_exit_rate, p.detumble_exit_time = rad(m.detumble_exit_deg_s), m.detumble_exit_time_s
    p.detumble_entry_rate = rad(m.detumble_entry_deg_s)
    p.soc_safe, p.soc_charge, p.soc_resume, p.soc_imaging = m.soc_safe, m.soc_charge, m.soc_resume, m.soc_imaging
    p.bdot_gain, p.bdot_m_max = m.bdot_gain, m.bdot_m_max
    p.ss_gain, p.ss_kp, p.ss_spin, p.ss_m_max = m.ss_gain, m.ss_kp, rad(m.ss_spin_deg_s), m.ss_m_max
    p.cal_kp, p.cal_kd, p.cal_rate, p.cal_period = m.cal_kp, m.cal_kd, rad(m.cal_rate_deg_s), m.cal_period_s
    p.slew_rate, p.slew_accel = rad(m.slew_rate_deg_s), rad(m.slew_accel_deg_s2)
    p.max_off_nadir, p.imaging_lead = rad(m.max_off_nadir_deg), m.imaging_lead_s
    p.fdir_enabled, p.fdir_imu_time, p.fdir_mag_samples = m.fdir_enabled, m.fdir_imu_time_s, m.fdir_mag_samples
    p.fdir_star_time, p.fdir_wheel_time, p.fdir_wheel_tol = m.fdir_star_time_s, m.fdir_wheel_time_s, m.fdir_wheel_tol_Nm
    p.fdir_rate_limit, p.fdir_pointing_limit = rad(m.fdir_rate_limit_deg_s), rad(m.fdir_pointing_limit_deg)
    p.fdir_pointing_time = m.fdir_pointing_time_s
    p.fdir_rod_tol, p.fdir_rod_time = m.fdir_rod_tol_Am2, m.fdir_rod_time_s
    p.fdir_mag_norm_tol, p.fdir_mag_norm_time = m.fdir_mag_norm_tol, m.fdir_mag_norm_time_s
    p.fdir_star_reset_time, p.fdir_drag_time = m.fdir_star_reset_s, m.fdir_drag_time_s
