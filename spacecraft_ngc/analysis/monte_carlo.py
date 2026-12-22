"""
Monte Carlo simulation runner for NGC uncertainty analysis.

Monte Carlo simulation is a powerful tool for understanding how uncertainties
in initial conditions, environment models, and sensor measurements affect
closed-loop performance.  In spacecraft NGC, we use it to answer questions like:

  "Given the launch vehicle's orbit insertion uncertainty of ±10 km altitude
   and ±0.5° inclination, what is the probability that our detumbling algorithm
   will reduce spin below 0.01 rad/s within one orbit?"

  "How does magnetometer noise affect pointing accuracy for a 3-axis
   stabilized 6U CubeSat?"

Parameters perturbed in this implementation:
  1. Initial attitude (q0) — uniform random rotation up to sigma_att_deg
  2. Initial angular rate (omega0) — Gaussian perturbation per axis
  3. Sensors — every run draws its own noise, turn-on biases and misalignments;
     each sensor's datasheet noise terms are also scaled by N(1, σ) to cover
     unit-to-unit variation between flight units of the same product
  4. Orbit insertion error — Gaussian perturbation to SMA and inclination
  5. Magnetic field model uncertainty — sigma_B_frac is collected but not yet
     applied (the dipole field model has no scale input)
"""

import numpy as np
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass, field, replace
from typing import Callable

from ..params import param
from ..simulation import SimConfig, SimResult, run_simulation
from ..physics.attitude import perturbed_attitude
from ..physics.orbit import OrbitalElements
from .base import Analysis, AnalysisResult, Band, Progress


@dataclass(frozen=True)
class MonteCarlo(Analysis):
    """Dispersed runs around the nominal configuration."""
    name = 'Monte Carlo'
    icon = '🎲'
    done_status = 'Monte Carlo complete.'

    n_runs: int = param(100, 'Number of runs')
    # 1. Initial attitude uncertainty (1-sigma)
    sigma_att_deg: float = param(45.0, 'Init. attitude σ (°)')
    # 2. Initial angular rate uncertainty (1-sigma per axis)
    sigma_omega_rad_s: float = param(0.05, 'Init. ω σ (rad/s)')
    # 3. Unit-to-unit variation of every sensor's noise terms (fraction, 1-sigma)
    sigma_sensor_noise_frac: float = param(0.2, 'Sensor noise variation (frac)')
    # 4. Orbit insertion errors
    sigma_sma_km: float = param(5.0, 'SMA error σ (km)')
    sigma_inc_deg: float = param(0.1, 'Inclination error σ (°)')
    # 5. Magnetic field model uncertainty (not yet applied, see module doc)
    sigma_B_frac: float = param(0.05, 'B-field model error (frac)')
    max_workers: int = param(4, 'Parallel workers')

    def running_status(self) -> str:
        return f"Monte Carlo: 0/{self.n_runs} runs…"

    def topic(self, cfg: SimConfig) -> str:
        return 'monte_carlo'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        mc = run_campaign(cfg, self, lambda done, total:
                          progress(done / total, f"Monte Carlo: {done}/{total} runs…"))
        nominal = run_simulation(cfg)
        s = mc.summary()
        bands = {key: mc.percentile_band(key) for key in ('angle_error', 'omega', 'power')}
        return AnalysisResult(
            nominal=nominal,
            bands={k: b for k, b in bands.items() if b is not None},
            summary=(f"  |  MC: {s['convergence_rate_pct']:.0f}% converged, "
                     f"95th%: {s['settling_time_95pct_s']:.0f}s"),
        )


def generate_mc_sample(base_cfg: SimConfig, mc: MonteCarlo,
                       rng: np.random.Generator) -> SimConfig:
    """A perturbed SimConfig for one run (spacecraft and rods are shared, read-only)."""
    q0     = perturbed_attitude(base_cfg.q0, mc.sigma_att_deg, rng)
    omega0 = base_cfg.omega0 + rng.normal(0, mc.sigma_omega_rad_s, 3)
    sensors = tuple(
        replace(s, **{f: getattr(s, f) * max(0.1, 1.0 + rng.normal(0, mc.sigma_sensor_noise_frac))
                      for f in s.noise_fields})
        for s in base_cfg.sensors)
    oe = base_cfg.orbital_elements
    orbit = OrbitalElements(
        sma_km   = oe.sma_km + rng.normal(0, mc.sigma_sma_km),
        ecc      = oe.ecc,
        inc_deg  = oe.inc_deg + rng.normal(0, mc.sigma_inc_deg),
        raan_deg = oe.raan_deg,
        argp_deg = oe.argp_deg,
        nu_deg   = rng.uniform(0, 360),   # random true anomaly at deployment
    )
    return replace(base_cfg, q0=q0, omega0=omega0, sensors=sensors, orbital_elements=orbit)


@dataclass
class MCResult:
    """All runs of one campaign."""
    runs: list[SimResult] = field(default_factory=list)

    def summary(self) -> dict:
        metrics = [r.metrics() for r in self.runs]
        settling = np.array([np.nan if m['settling_time_s'] is None else m['settling_time_s']
                             for m in metrics])
        rms_omega = np.array([m['rms_omega_final_rad_s'] for m in metrics])
        max_angle = np.array([m['max_angle_error_deg'] for m in metrics])
        power     = np.array([m['mean_power_fraction'] for m in metrics])
        settled = settling[~np.isnan(settling)]
        return {
            'n_runs': len(self.runs),
            'convergence_rate_pct': len(settled) / max(len(self.runs), 1) * 100,
            'settling_time_mean_s':  float(np.mean(settled)) if len(settled) else np.nan,
            'settling_time_std_s':   float(np.std(settled)) if len(settled) else np.nan,
            'settling_time_95pct_s': float(np.percentile(settled, 95)) if len(settled) else np.nan,
            'rms_omega_mean':     float(np.nanmean(rms_omega)),
            'rms_omega_std':      float(np.nanstd(rms_omega)),
            'max_angle_mean_deg': float(np.nanmean(max_angle)),
            'mean_power_mean':    float(np.nanmean(power)),
            'mean_power_std':     float(np.nanstd(power)),
        }

    def percentile_band(self, key: str, pct_lo: float = 5.0, pct_hi: float = 95.0):
        """Per-step band of 'angle_error', 'omega' or 'power' across runs, or None."""
        if not self.runs:
            return None
        series = {
            'angle_error': lambda r: r.angle_error_hist,
            'omega':       lambda r: np.linalg.norm(r.omega_hist, axis=1),
            'power':       lambda r: r.power_hist,
        }.get(key)
        if series is None:
            return None
        t = self.runs[0].t
        data = np.array([series(r) for r in self.runs if len(r.t) == len(t)])
        if len(data) == 0:
            return None
        return Band(t,
                    np.percentile(data, pct_lo, axis=0),
                    np.percentile(data, 50, axis=0),
                    np.percentile(data, pct_hi, axis=0))


def run_campaign(base_cfg: SimConfig, mc: MonteCarlo,
                 progress_callback: Callable[[int, int], None] = None) -> MCResult:
    """Run mc.n_runs dispersed simulations in parallel threads."""
    rng_master = np.random.default_rng()
    results = [None] * mc.n_runs
    completed = 0

    def run_one(run_id: int) -> tuple[int, SimResult]:
        rng = np.random.default_rng(rng_master.integers(0, 2**31))
        return run_id, run_simulation(generate_mc_sample(base_cfg, mc, rng), rng=rng)

    with ThreadPoolExecutor(max_workers=mc.max_workers) as executor:
        for future in as_completed([executor.submit(run_one, i) for i in range(mc.n_runs)]):
            run_id, result = future.result()
            results[run_id] = result
            completed += 1
            if progress_callback:
                progress_callback(completed, mc.n_runs)

    return MCResult(runs=results)
