"""
Mode management: the flight software's state machine, as tables.

Two levels:
  • the system mode decides which ADCS modes are allowed and whether the payload may be
    powered (SAFE, COMMISSIONING, NOMINAL);
  • the ADCS mode decides which control law and guidance target run.

Leaving SAFE takes a ground command, as on real missions: the spacecraft protects
itself on its own, and people decide when it is healthy again.

ModeConfig is the part of the flight parameter table the user tunes: thresholds, gains,
slew limits, fault-monitor limits.  uplink.py copies it into FswParams; the Python
(flight.py) and C++ (fsw_cpp/src/fsw.cpp) flight software read it from there.
"""

from dataclasses import dataclass

from ..params import param
from .messages import AdcsMode as M, SystemMode as S

# Which ADCS modes each system mode allows (TARGET is entered only by an IMAGE_TARGET command).
ALLOWED = {
    S.SAFE: (M.DETUMBLE, M.SUN_SAFE),
    S.COMMISSIONING: (M.SUN_SAFE, M.SUN_POINT, M.NADIR, M.CALIBRATION, M.INERTIAL),
    S.NOMINAL: (M.SUN_POINT, M.NADIR, M.TARGET, M.INERTIAL),
}
# The ADCS mode a system mode starts in.
ENTRY = {S.COMMISSIONING: M.SUN_POINT, S.NOMINAL: M.NADIR}
# Modes that point with the reaction wheels: they need 3-axis wheel torque, the IMU and
# an attitude estimate.
WHEEL_MODES = (M.SUN_POINT, M.NADIR, M.TARGET, M.CALIBRATION, M.INERTIAL)
POINTING_MODES = (M.SUN_POINT, M.NADIR, M.TARGET, M.INERTIAL)


@dataclass(frozen=True)
class ModeConfig:
    """Autonomous modes: the mode manager, guidance and FDIR, and their parameters."""
    initial_system_mode: str = param('SAFE', 'System mode at boot', choices=tuple(m.name for m in S))
    initial_adcs_mode: str = param('DETUMBLE', 'ADCS mode at boot',
                                   choices=tuple(m.name for m in M if m != M.DIRECT))
    detumble_exit_deg_s: float = param(0.5, 'Detumble → sun-safe below (°/s)', hint='  ← ADCS-001')
    detumble_exit_time_s: float = param(60.0, '… held for (s)')
    detumble_entry_deg_s: float = param(6.0, 'Sun-safe → detumble above (°/s)',
                                        hint='  ← above the sun-safe spin')
    soc_safe: float = param(0.25, 'Safe mode below state of charge')
    soc_charge: float = param(0.40, 'Nadir → sun-point below state of charge')
    soc_resume: float = param(0.60, 'Sun-point → nadir above state of charge')
    soc_imaging: float = param(0.50, 'Imaging needs state of charge')
    bdot_gain: float = param(5e4, 'Detumble B-dot gain (A·m²·s/T)')
    bdot_m_max: float = param(0.2, 'Detumble m_max (A·m²)')
    ss_gain: float = param(1e5, 'Sun-safe spin B-dot gain (A·m²·s/T)')
    ss_kp: float = param(1e-5, 'Sun-safe precession gain (N·m)')
    ss_spin_deg_s: float = param(3.0, 'Sun-safe spin (°/s)')
    ss_m_max: float = param(0.2, 'Sun-safe m_max (A·m²)')
    pt_kp: float = param(2e-3, 'Pointing Kp (N·m)')
    pt_kd: float = param(1.2e-2, 'Pointing Kd (N·m·s)')
    pt_dump: float = param(5e-4, 'Momentum dump gain (1/s)')
    pt_m_max: float = param(0.2, 'Dump m_max (A·m²)')
    pt_rate_deg_s: float = param(0.5, 'Pointing proportional rate cap (°/s)')
    cal_kd: float = param(1.2e-2, 'Calibration rate-tracking Kd (N·m·s)')
    cal_rate_deg_s: float = param(0.5, 'Calibration rate amplitude (°/s)')
    cal_period_s: float = param(120.0, 'Calibration base period (s)')
    slew_rate_deg_s: float = param(0.5, 'Slew rate limit (°/s)', hint='  ← below the star tracker limit')
    slew_accel_deg_s2: float = param(0.05, 'Slew acceleration limit (°/s²)')
    max_off_nadir_deg: float = param(30.0, 'Largest off-nadir angle for a target (°)')
    imaging_lead_s: float = param(180.0, 'Slew time before an imaging window (s)',
                                  hint='  ← slew + settle; the planner checks each fits')
    fdir_enabled: bool = param(True, 'Fault monitors (FDIR) on')
    fdir_imu_time_s: float = param(5.0, 'IMU silent for (s): failed')
    fdir_mag_samples: int = param(10, 'Identical magnetometer samples: frozen')
    fdir_star_time_s: float = param(120.0, 'Star tracker silent while clear for (s): failed')
    fdir_wheel_time_s: float = param(10.0, 'Wheel off its command for (s): failed')
    fdir_wheel_tol_Nm: float = param(5e-5, 'Wheel torque tolerance (N·m)', hint='  ← 0.7% of the RWP050 maximum')
    fdir_rate_limit_deg_s: float = param(2.0, 'Rate limit in pointing modes (°/s)')
    fdir_pointing_limit_deg: float = param(10.0, 'Pointing-error limit (°)')
    fdir_pointing_time_s: float = param(30.0, 'Rate or pointing limit exceeded for (s)')
