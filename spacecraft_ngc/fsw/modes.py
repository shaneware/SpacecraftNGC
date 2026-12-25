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

from dataclasses import dataclass, replace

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
    pointing_law: str = param('PID', 'Pointing law (wheel modes)', choices=('PID', 'LQR', 'PD'),
                              hint='  ← the ground designs the gains; the flight code is one law')
    pid_wn_rad_s: float = param(0.11, 'PID bandwidth ωn (rad/s)', hint='  ← from the gain trade (Gain Design)')
    pid_zeta: float = param(0.5, 'PID damping ratio ζ')
    pid_int_ratio: float = param(0.25, 'PID integral pole p / ωn')
    lqr_angle_deg: float = param(0.1, 'LQR acceptable attitude error (°)')
    lqr_rate_deg_s: float = param(0.02, 'LQR acceptable rate error (°/s)')
    lqr_int_deg_s: float = param(3.0, 'LQR acceptable error integral (°·s)')
    lqr_torque_Nm: float = param(3e-6, 'LQR acceptable torque (N·m)')
    pt_kp: float = param(2e-3, 'PD Kp (N·m, on q_vec)')
    pt_kd: float = param(1.2e-2, 'PD Kd (N·m·s)')
    pt_i_zone_deg: float = param(1.0, 'Integrate errors below (°)')
    pt_i_max_Nm: float = param(1e-4, 'Integral torque limit (N·m)')
    pt_ff_gravity: bool = param(False, 'Feedforward: gravity gradient')
    pt_ff_dipole: bool = param(False, 'Feedforward: residual dipole')
    pt_dipole_est_Am2: tuple = param((0.0, 0.0, 0.0), 'Residual dipole estimate (A·m²)')
    pt_dump: float = param(5e-4, 'Momentum dump gain (1/s)')
    pt_m_max: float = param(0.2, 'Dump m_max (A·m²)')
    pt_rate_deg_s: float = param(0.5, 'Pointing proportional rate cap (°/s)')
    cal_kd: float = param(1.2e-2, 'Calibration rate-tracking Kd (N·m·s)')
    cal_kp: float = param(1e-3, 'Calibration attitude-tracking Kp (N·m/rad)')
    cal_rate_deg_s: float = param(0.5, 'Calibration rate amplitude (°/s)')
    cal_period_s: float = param(120.0, 'Calibration base period (s)')
    slew_rate_deg_s: float = param(0.5, 'Slew rate limit (°/s)', hint='  ← below the star tracker limit')
    slew_accel_deg_s2: float = param(0.05, 'Slew acceleration limit (°/s²)')
    max_off_nadir_deg: float = param(12.0, 'Largest off-nadir angle for a target (°)',
                                     hint='  ← 12.4° keeps the GSD within 5 m (MIS-001)')
    imaging_lead_s: float = param(180.0, 'Slew time before an imaging window (s)',
                                  hint='  ← slew + settle; the planner checks each fits')
    fdir_enabled: bool = param(True, 'Fault monitors (FDIR) on')
    fdir_imu_time_s: float = param(5.0, 'IMU silent for (s): failed')
    fdir_mag_samples: int = param(10, 'Identical magnetometer samples: frozen')
    fdir_star_time_s: float = param(120.0, 'Star tracker silent while clear for (s): failed',
                                    hint='  ← also the wait after a reset: longer than its boot')
    fdir_wheel_time_s: float = param(10.0, 'Wheel off its command for (s): failed')
    fdir_wheel_tol_Nm: float = param(5e-5, 'Wheel torque tolerance (N·m)', hint='  ← 0.7% of the RWP050 maximum')
    fdir_rate_limit_deg_s: float = param(2.0, 'Rate limit in pointing modes (°/s)')
    fdir_pointing_limit_deg: float = param(10.0, 'Pointing-error limit (°)')
    fdir_pointing_time_s: float = param(30.0, 'Rate or pointing limit exceeded for (s)')
    fdir_rod_tol_Am2: float = param(0.02, 'Rod dipole tolerance (A·m²)', hint='  ← 10% of the rod limit')
    fdir_rod_time_s: float = param(10.0, 'Rod off its command for (s): failed')
    fdir_mag_norm_tol: float = param(0.25, 'Field strength tolerance vs model (fraction)',
                                     hint='  ← covers model error, calibration and rod fields')
    fdir_mag_norm_time_s: float = param(30.0, 'Field strength off the model for (s): failed')
    fdir_star_reset_s: float = param(10.0, 'Star tracker power-off for a reset (s)', hint='  ← clears a latch-up')
    fdir_drag_time_s: float = param(300.0, 'Wheel-drag telemetry filter (s)')

    def pointing(self):
        """The wheel pointing law whose ground design gives the pointing modes their gains."""
        from ..control.laws import LQRWheels, PDGainWheels, PIDWheels      # here: laws import the messages
        common = dict(k_dump=self.pt_dump, m_max=self.pt_m_max, max_slew_deg_s=self.pt_rate_deg_s,
                      i_zone_deg=self.pt_i_zone_deg, i_max_Nm=self.pt_i_max_Nm, ff_gravity=self.pt_ff_gravity,
                      ff_dipole=self.pt_ff_dipole, dipole_est_Am2=self.pt_dipole_est_Am2)
        if self.pointing_law == 'PID':
            return PIDWheels(wn_rad_s=self.pid_wn_rad_s, zeta=self.pid_zeta, int_ratio=self.pid_int_ratio, **common)
        if self.pointing_law == 'LQR':
            return LQRWheels(angle_max_deg=self.lqr_angle_deg, rate_max_deg_s=self.lqr_rate_deg_s,
                             int_max_deg_s=self.lqr_int_deg_s, torque_max_Nm=self.lqr_torque_Nm, **common)
        if self.pointing_law == 'PD':
            return PDGainWheels(kp=self.pt_kp, kd=self.pt_kd, **common)
        raise ValueError(f"unknown pointing law '{self.pointing_law}'")

    def with_pointing(self, law) -> 'ModeConfig':
        """This config with the pointing modes flying `law`: the inverse of pointing()."""
        from ..control.laws import LQRWheels, PDGainWheels, PIDWheels
        common = dict(pt_dump=law.k_dump, pt_m_max=law.m_max, pt_rate_deg_s=law.max_slew_deg_s,
                      pt_i_zone_deg=law.i_zone_deg, pt_i_max_Nm=law.i_max_Nm, pt_ff_gravity=law.ff_gravity,
                      pt_ff_dipole=law.ff_dipole, pt_dipole_est_Am2=tuple(law.dipole_est_Am2))
        if isinstance(law, PIDWheels):
            return replace(self, pointing_law='PID', pid_wn_rad_s=law.wn_rad_s, pid_zeta=law.zeta,
                           pid_int_ratio=law.int_ratio, **common)
        if isinstance(law, LQRWheels):
            return replace(self, pointing_law='LQR', lqr_angle_deg=law.angle_max_deg,
                           lqr_rate_deg_s=law.rate_max_deg_s, lqr_int_deg_s=law.int_max_deg_s,
                           lqr_torque_Nm=law.torque_max_Nm, **common)
        if isinstance(law, PDGainWheels):
            return replace(self, pointing_law='PD', pt_kp=law.kp, pt_kd=law.kd, **common)
        raise TypeError(f'{type(law).__name__} is not a wheel pointing law the modes can fly')
