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
  3. Sensors — every run draws its own noise and turn-on biases; each sensor's
     datasheet noise terms are also scaled by N(1, σ) to cover unit-to-unit
     variation between flight units of the same product.  The fixed errors
     (misalignment, hard and soft iron, gyro scale factor) are a new unit each run
     (disperse_hardware), or the configuration's one unit (SimConfig.hardware_seed)
  4. Orbit insertion error — Gaussian perturbation to SMA and inclination, and a
     random point in the orbit at the start
  5. Magnetic field model uncertainty — sigma_B_frac is collected but not yet
     applied (the dipole field model has no scale input)

Runs go to process workers (analysis/campaign.py), seeded from `seed`, so a campaign
repeats exactly.

Filter consistency over the ensemble.  One run's NEES samples are correlated in time,
so their average is a rough check.  Across N independent runs, the average NEES at one
instant is a sum of N independent χ²(3) values divided by N: N·ANEES ~ χ²(3N).  Its 95%
band, χ²(0.025, 3N)/N to χ²(0.975, 3N)/N, narrows as N grows (20 runs: 2.02 to 4.16).
A consistent filter keeps the ensemble average inside the band about 95% of the time.
"""

from dataclasses import dataclass, field, replace

import numpy as np
from scipy.stats import chi2

from ..params import param
from ..simulation import SimConfig, run_simulation
from ..physics.attitude import perturbed_attitude
from ..physics.orbit import OrbitalElements
from .base import Analysis, AnalysisResult, Band, Progress
from .campaign import RunRecord, child_seeds, run_parallel, simulate


@dataclass(frozen=True)
class MonteCarlo(Analysis):
    """Dispersed runs around the nominal configuration."""
    name = 'Monte Carlo'
    group = 'Ensembles'
    icon = '🎲'
    done_status = 'Monte Carlo complete.'

    n_runs: int = param(100, 'Number of runs')
    # 1. Initial attitude uncertainty (1-sigma)
    sigma_att_deg: float = param(45.0, 'Init. attitude σ (°)')
    # 2. Initial angular rate uncertainty (1-sigma per axis)
    sigma_omega_rad_s: float = param(0.05, 'Init. ω σ (rad/s)')
    # 3. Unit-to-unit variation of every sensor's noise terms (fraction, 1-sigma)
    sigma_sensor_noise_frac: float = param(0.2, 'Sensor noise variation (frac)')
    disperse_hardware: bool = param(True, 'A new flight unit each run',
                                    hint='Off: every run flies the flight unit set in the Sensors panel')
    # 4. Orbit insertion errors
    sigma_sma_km: float = param(5.0, 'SMA error σ (km)')
    sigma_inc_deg: float = param(0.1, 'Inclination error σ (°)')
    # 5. Magnetic field model uncertainty (not yet applied, see module doc)
    sigma_B_frac: float = param(0.05, 'B-field model error (frac)')
    seed: int = param(0, 'Campaign seed', hint='  ← the same seed repeats the campaign exactly')
    max_workers: int = param(0, 'Parallel processes', hint='  ← 0: all cores but one')

    def running_status(self) -> str:
        return f"Monte Carlo: 0/{self.n_runs} runs…"

    def topic(self, cfg: SimConfig) -> str:
        return 'monte_carlo'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        mc = run_campaign(cfg, self, lambda done, total:
                          progress(done / total, f"Monte Carlo: {done}/{total} runs…"))
        nominal = run_simulation(cfg, rng=np.random.default_rng(self.seed))
        s = mc.summary()
        bands = {key: mc.percentile_band(key) for key in ('angle_error', 'omega', 'power', 'soc')}
        p95 = s['settling_time_95pct_s']
        settle = f"95th%: {p95:.0f}s" if np.isfinite(p95) else "95th%: not all settled"
        text = (f"  |  MC: {s['convergence_rate_pct']:.0f}% converged, "
                f"{settle}, lowest charge {s['soc_min_pct']:.0f}%")
        nees = mc.ensemble_nees()
        if nees is not None:
            text += f", ensemble NEES {nees.mean:.2f} ({nees.in_band * 100:.0f}% in band)"
        return AnalysisResult(nominal=nominal, bands={k: b for k, b in bands.items() if b is not None},
                              summary=text, nees=nees)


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
    unit = int(rng.integers(0, 2**31)) if mc.disperse_hardware else base_cfg.hardware_seed
    return replace(base_cfg, q0=q0, omega0=omega0, sensors=sensors, orbital_elements=orbit, hardware_seed=unit)


@dataclass(frozen=True)
class EnsembleNees:
    """Attitude NEES averaged across runs at each sample, with its χ² band."""
    t: np.ndarray
    anees: np.ndarray          # mean over the runs with a covariance at that sample
    lo: np.ndarray
    hi: np.ndarray
    n_runs: int

    @property
    def mean(self) -> float:
        return float(np.nanmean(self.anees))

    @property
    def in_band(self) -> float:
        ok = np.isfinite(self.anees)
        return float(np.mean((self.anees[ok] >= self.lo[ok]) & (self.anees[ok] <= self.hi[ok])))


@dataclass
class MCResult:
    """All runs of one campaign."""
    runs: list[RunRecord] = field(default_factory=list)

    def summary(self) -> dict:
        metrics = [r.metrics for r in self.runs]
        settling = np.array([np.nan if m['settling_time_s'] is None else m['settling_time_s']
                             for m in metrics])
        rms_omega = np.array([m['rms_omega_final_rad_s'] for m in metrics])
        max_angle = np.array([m['max_angle_error_deg'] for m in metrics])
        power     = np.array([m['mean_power_fraction'] for m in metrics])
        soc_min   = np.array([np.nanmin(r.soc) if len(r.soc) else np.nan for r in self.runs])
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
            'soc_min_pct':        float(np.nanmin(soc_min) * 100),
            'soc_min_5pct':       float(np.nanpercentile(soc_min, 5) * 100),
        }

    def _stack(self, key: str):
        t = self.runs[0].t
        data = [getattr(r, key) for r in self.runs if len(r.t) == len(t)]
        return t, (np.array(data) if data else None)

    def percentile_band(self, key: str, pct_lo: float = 5.0, pct_hi: float = 95.0):
        """Per-step band of 'angle_error', 'omega', 'power' or 'soc' across runs, or None."""
        if not self.runs or key not in ('angle_error', 'omega', 'power', 'soc'):
            return None
        t, data = self._stack(key)
        if data is None:
            return None
        return Band(t,
                    np.percentile(data, pct_lo, axis=0),
                    np.percentile(data, 50, axis=0),
                    np.percentile(data, pct_hi, axis=0))

    def ensemble_nees(self, level: float = 0.95) -> EnsembleNees | None:
        """Average attitude NEES across runs at each sample (None if no run had a covariance)."""
        if not self.runs:
            return None
        t, data = self._stack('nees')
        if data is None or not np.isfinite(data).any():
            return None
        n = np.sum(np.isfinite(data), axis=0)
        with np.errstate(invalid='ignore'):
            anees = np.where(n > 0, np.nansum(data, axis=0) / np.maximum(n, 1), np.nan)
        a = (1.0 - level) / 2.0
        dof = 3 * np.maximum(n, 1)
        return EnsembleNees(t, anees, chi2.ppf(a, dof) / np.maximum(n, 1), chi2.ppf(1 - a, dof) / np.maximum(n, 1),
                            int(n.max()))


def run_campaign(base_cfg: SimConfig, mc: MonteCarlo,
                 progress_callback=None) -> MCResult:
    """Run mc.n_runs dispersed simulations on process workers, run i from child seed i."""
    jobs = []
    for seed in child_seeds(mc.seed, mc.n_runs):
        rng = np.random.default_rng(seed)
        jobs.append((generate_mc_sample(base_cfg, mc, rng), seed.spawn(1)[0]))
    return MCResult(runs=run_parallel(simulate, jobs, mc.max_workers, progress_callback))
