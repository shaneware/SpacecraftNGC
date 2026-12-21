"""
Single-run simulation of the spacecraft attitude control loop.

Integrates orbital mechanics, attitude dynamics, magnetic field model,
magnetorquer actuation, and attitude control into one loop.

Each output step (dt_out) the flight software samples noisy sensors, optionally
estimates attitude, and the configured control law (control/laws.py) requests a
dipole.  The rods realize what they can, and that dipole is held while scipy's
RK45 integrates the coupled orbit + attitude dynamics to the next step.

Output data structure (per time step):
  t, r(3), v(3), q(4), omega(3), B_body(3), m_cmd(3), tau(3),
  angle_error_deg, power_fraction
"""

import numpy as np
from scipy.integrate import solve_ivp
from dataclasses import dataclass, field
from typing import Callable

from .physics.orbit     import OrbitalElements, elements_to_eci
from .physics.attitude  import SpacecraftProperties, full_state_eom
from .physics.magnetic_field  import magnetic_field_body, magnetic_field_eci
from .physics.magnetorquer    import MagnetorquerAssembly
from .control.laws      import ControlLaw, BdotDetumble, Measurements
from .control.attitude_determination import ESTIMATORS, noisy_sun_vector, noisy_mag_vector
from .utils.frames      import sun_vector_eci, solar_power_fraction, in_eclipse
from .utils.quaternions import quat_normalize, quat_rotate_inv, attitude_error_angle_deg


# ---------------------------------------------------------------------------
# Simulation configuration
# ---------------------------------------------------------------------------

@dataclass
class SimConfig:
    """All parameters that define a simulation run."""

    # Spacecraft
    spacecraft:   SpacecraftProperties  = field(default_factory=SpacecraftProperties)
    magnetorquers: MagnetorquerAssembly  = field(default_factory=MagnetorquerAssembly)

    # Orbit
    orbital_elements: OrbitalElements   = field(default_factory=OrbitalElements)
    epoch_jd:    float = 2451545.0    # J2000.0

    # Initial attitude
    q0:    np.ndarray = field(default_factory=lambda: np.array([0., 0., 0., 1.]))
    omega0: np.ndarray = field(default_factory=lambda: np.array([0.05, 0.03, -0.02]))  # rad/s

    # Simulation duration & step
    duration_s:  float = 5400.0    # one orbit (~90 min)
    dt_out:      float = 2.0       # output time step (seconds)

    # Control
    control:   ControlLaw = field(default_factory=BdotDetumble)
    q_desired: np.ndarray = field(default_factory=lambda: np.array([0., 0., 0., 1.]))

    # Sensor noise (std)
    mag_noise_nT:  float = 50.0    # magnetometer noise (nT)
    sun_noise_deg: float = 0.5     # sun sensor noise (deg)
    attitude_det_method: str = 'quest'  # a key of ESTIMATORS

    # Solar panels (face normals in body frame)
    solar_panel_normals: list = field(default_factory=lambda: [
        np.array([0., 0., 1.]),   # +Z face (main panel)
        np.array([0., 0., -1.]),  # -Z face
    ])


# ---------------------------------------------------------------------------
# Simulation result container
# ---------------------------------------------------------------------------

@dataclass
class SimResult:
    """Container for simulation output time series."""
    t:           np.ndarray = field(default_factory=lambda: np.zeros(0))
    r_eci:       np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    v_eci:       np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    q_hist:      np.ndarray = field(default_factory=lambda: np.zeros((0, 4)))
    omega_hist:  np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    B_body_hist: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    m_cmd_hist:  np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    tau_hist:    np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    angle_error_hist: np.ndarray = field(default_factory=lambda: np.zeros(0))
    power_hist:  np.ndarray = field(default_factory=lambda: np.zeros(0))
    eclipse_hist: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))

    settling_time_s: float = None   # first settled time per the control law

    def metrics(self) -> dict:
        n = len(self.t)
        last10 = max(1, n // 10)
        omega_rms = float(np.sqrt(np.mean(self.omega_hist[-last10:]**2)))
        return {
            'settling_time_s': self.settling_time_s,
            'rms_omega_final_rad_s': omega_rms,
            'max_angle_error_deg': float(np.max(np.abs(self.angle_error_hist))),
            'mean_power_fraction': float(np.mean(self.power_hist)),
            'eclipse_fraction': float(np.mean(self.eclipse_hist)),
        }


# ---------------------------------------------------------------------------
# Main simulation runner
# ---------------------------------------------------------------------------

def run_simulation(cfg: SimConfig,
                   progress_callback: Callable[[float], None] = None,
                   rng: np.random.Generator = None) -> SimResult:
    """
    Run a single NGC simulation.

    Parameters
    ----------
    cfg : SimConfig
        Complete simulation configuration.
    progress_callback : callable(fraction) or None
        Called periodically with progress in [0, 1].
    rng : numpy Generator (optional)
        Random number generator for sensor noise (Monte Carlo).

    Returns
    -------
    result : SimResult
    """
    if rng is None:
        rng = np.random.default_rng()

    # --- Initial state ---
    r0, v0 = elements_to_eci(cfg.orbital_elements)
    q0     = quat_normalize(cfg.q0.copy())
    omega0 = cfg.omega0.copy()

    state0 = np.concatenate([r0, v0, q0, omega0])

    control_step = cfg.control.start(cfg)
    asm = cfg.magnetorquers
    sc  = cfg.spacecraft

    # --- Time grid ---
    t_eval = np.arange(0.0, cfg.duration_s, cfg.dt_out)
    n_out  = len(t_eval)

    # --- State storage ---
    r_hist       = np.zeros((n_out, 3))
    v_hist       = np.zeros((n_out, 3))
    q_hist       = np.zeros((n_out, 4))
    omega_hist   = np.zeros((n_out, 3))
    B_body_hist  = np.zeros((n_out, 3))
    m_cmd_hist   = np.zeros((n_out, 3))
    tau_hist     = np.zeros((n_out, 3))
    angle_err_hist = np.zeros(n_out)
    power_hist   = np.zeros(n_out)
    eclipse_hist = np.zeros(n_out, dtype=bool)

    # --- Piecewise integration with control updates ---
    current_state = state0.copy()

    for i, t_now in enumerate(t_eval):
        r    = current_state[0:3]
        v    = current_state[3:6]
        q    = quat_normalize(current_state[6:10])
        omega = current_state[10:13]

        # Sensors (body frame, with noise)
        B_body_true = magnetic_field_body(r, q)
        B_meas = noisy_mag_vector(B_body_true, sigma_nT=cfg.mag_noise_nT, rng=rng)
        s_eci  = sun_vector_eci(t_now, cfg.epoch_jd)
        s_meas = noisy_sun_vector(quat_rotate_inv(q, s_eci), sigma_deg=cfg.sun_noise_deg, rng=rng)

        if cfg.control.needs_attitude_estimate:
            q_est = ESTIMATORS[cfg.attitude_det_method](s_eci, magnetic_field_eci(r), s_meas, B_meas)
        else:
            q_est = q

        # Control law → dipole request → what the rods actually produce
        m_cmd = asm.realize(control_step(Measurements(
            B_meas=B_meas, B_true=B_body_true, q_est=q_est, omega=omega, dt=cfg.dt_out)))
        tau = np.cross(m_cmd, B_body_true)

        angle_err = attitude_error_angle_deg(q, cfg.q_desired)

        eclipse = in_eclipse(r, t_now, cfg.epoch_jd)
        if eclipse:
            power_frac = 0.0
        else:
            fracs = solar_power_fraction(q, t_now, cfg.solar_panel_normals, cfg.epoch_jd)
            power_frac = max(fracs) if fracs else 0.0

        r_hist[i]        = r
        v_hist[i]        = v
        q_hist[i]        = q
        omega_hist[i]    = omega
        B_body_hist[i]   = B_body_true
        m_cmd_hist[i]    = m_cmd
        tau_hist[i]      = tau
        angle_err_hist[i] = angle_err
        power_hist[i]    = power_frac
        eclipse_hist[i]  = eclipse

        if progress_callback and i % 10 == 0:
            progress_callback(i / n_out)

        # Integrate to the next step holding the realized dipole
        if i < n_out - 1:
            t_next = t_eval[i + 1]

            def torque_func(t, state, m=m_cmd):
                return np.cross(m, magnetic_field_body(state[0:3], quat_normalize(state[6:10])))

            sol = solve_ivp(
                fun=lambda t, y: full_state_eom(t, y, sc, torque_func),
                t_span=(t_now, t_next),
                y0=current_state,
                method='RK45',
                rtol=1e-6, atol=1e-8,
                max_step=cfg.dt_out,
            )

            if sol.success:
                current_state = sol.y[:, -1]
                current_state[6:10] = quat_normalize(current_state[6:10])
            else:
                # Integration failed — keep last state
                break

    if progress_callback:
        progress_callback(1.0)

    return SimResult(
        t=t_eval,
        r_eci=r_hist,
        v_eci=v_hist,
        q_hist=q_hist,
        omega_hist=omega_hist,
        B_body_hist=B_body_hist,
        m_cmd_hist=m_cmd_hist,
        tau_hist=tau_hist,
        angle_error_hist=angle_err_hist,
        power_hist=power_hist,
        eclipse_hist=eclipse_hist,
        settling_time_s=cfg.control.settling_time(t_eval, omega_hist, angle_err_hist),
    )
