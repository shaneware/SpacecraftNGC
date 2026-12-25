"""
Tip-off Monte Carlo: separation recovery from every tip-off the deployer can give.

The deployer's springs push the CubeSat out with a body rate no one controls: up to 5 °/s
per axis (ADCS-001), in any direction, at any attitude, at any point in the orbit.  The
flight software must detumble on the magnetorquers, then find the Sun and charge, with no
ground contact (MIS-004).  Until the array faces the Sun the battery only drains, so the
question is not only "does it recover?" but "how low does the battery get first?".

One worst-looking case does not answer that.  The lowest charge depends on things that
combine in ways that are hard to predict:
  • where the tip-off leaves the momentum: detumble removes it fastest about the axis the
    field rotates around, and the spin it leaves last decides where the array ends up;
  • when eclipse comes: deploying just before eclipse means up to 36 minutes of drain
    with no chance to charge;
  • how long sun-safe takes to swing the array round from wherever detumble left it.
So the campaign draws them all and reports the distribution.  The figure of merit is the
lowest charge in each run against the 0.25 safe-mode trip: a run that trips is not a lost
spacecraft (safe mode is the right response), but it means the design has no margin there.

Corners.  Rates drawn uniformly in the ±5 °/s box almost never land near its corners, where
all three axes are at the limit together and |ω| is largest (8.7 °/s).  A requirement
written per axis allows exactly those, so the campaign adds the 8 corners as runs of their
own, each with a random attitude and orbit position.  Random draws give the spread; the
corners make sure the edge of the requirement is flown.
"""

from itertools import product

from dataclasses import dataclass, replace

import numpy as np

from ..params import param
from ..physics.orbit import OrbitalElements
from ..simulation import SimConfig
from .base import Analysis, AnalysisResult, Progress
from .campaign import RunRecord, child_seeds, run_parallel, simulate
from .monte_carlo import MCResult


def random_quaternion(rng: np.random.Generator) -> np.ndarray:
    """A uniformly random rotation: a 4-D Gaussian, normalized (Shoemake)."""
    q = rng.standard_normal(4)
    return q / np.linalg.norm(q)


@dataclass(frozen=True)
class TipOffSummary:
    soc_min: np.ndarray         # lowest charge in each run
    sun_safe_s: np.ndarray      # time to enter SUN_SAFE (NaN: never)
    trip: float                 # the safe-mode threshold
    soc0: float                 # charge at separation

    @property
    def n(self) -> int:
        return len(self.soc_min)

    @property
    def tripped(self) -> int:
        return int(np.sum(self.soc_min < self.trip))

    @property
    def recovered(self) -> int:
        return int(np.sum(np.isfinite(self.sun_safe_s)))

    def text(self) -> str:
        return (f'{self.n} tip-offs: lowest charge {self.soc_min.min():.3f} (5th percentile '
                f'{np.percentile(self.soc_min, 5):.3f}, median {np.median(self.soc_min):.3f}) against the '
                f'{self.trip:.2f} trip; {self.tripped} tripped safe mode; {self.recovered} reached sun-safe, '
                f'95th percentile {np.nanpercentile(self.sun_safe_s, 95) / 60:.0f} min')


CORNERS = np.array(list(product((-1.0, 1.0), repeat=3)))     # the 8 corners of the rate box


def tipoff_sample(cfg: SimConfig, max_rate_deg_s: float, rng: np.random.Generator, corner=None) -> SimConfig:
    """cfg with a dispersed separation: rate uniform in ±max per axis (or at a corner of that box),
    any attitude, any orbit position, a new flight unit."""
    oe = cfg.orbital_elements
    orbit = OrbitalElements(oe.sma_km, oe.ecc, oe.inc_deg, oe.raan_deg, oe.argp_deg, rng.uniform(0, 360))
    direction = rng.uniform(-1, 1, 3) if corner is None else np.asarray(corner, float)
    return replace(cfg, q0=random_quaternion(rng), omega0=np.radians(direction * max_rate_deg_s),
                   orbital_elements=orbit, hardware_seed=int(rng.integers(0, 2**31)))


def tipoff_jobs(cfg: SimConfig, n_runs: int, max_rate_deg_s: float, seed: int, corners: bool) -> list:
    """(config, noise seed) per run: n_runs random draws, then the 8 corners if asked."""
    extra = CORNERS if corners else []
    jobs = []
    for i, s in enumerate(child_seeds(seed, n_runs + len(extra))):
        corner = extra[i - n_runs] if i >= n_runs else None
        jobs.append((tipoff_sample(cfg, max_rate_deg_s, np.random.default_rng(s), corner), s.spawn(1)[0]))
    return jobs


def tipoff_campaign(cfg: SimConfig, n_runs: int, max_rate_deg_s: float = 5.0, seed: int = 0,
                    workers: int = 0, progress=None, corners: bool = True) -> tuple[MCResult, TipOffSummary]:
    """Separations of cfg (already set up for mission phases from 1), on process workers."""
    jobs = tipoff_jobs(cfg, n_runs, max_rate_deg_s, seed, corners)
    runs = run_parallel(simulate, jobs, workers, progress)
    summary = TipOffSummary(np.array([np.nanmin(r.soc) for r in runs]), np.array([r.sun_safe_s for r in runs]),
                            cfg.modes.soc_safe, cfg.power.soc0)
    return MCResult(runs), summary


@dataclass(frozen=True)
class TipOffMonteCarlo(Analysis):
    """Separation recovery from dispersed tip-offs: the battery's lowest charge."""
    name = 'Tip-off MC'
    group = 'Ensembles'
    icon = '🛰'
    done_status = 'Tip-off Monte Carlo complete.'

    n_runs: int = param(19, 'Random separations')
    corners: bool = param(True, 'Also fly the 8 corners of the rate box')
    max_rate_deg_s: float = param(5.0, 'Tip-off rate, each axis up to (°/s)', hint='  ← ADCS-001: 5 °/s')
    orbits: float = param(3.0, 'Orbits to fly after separation')
    seed: int = param(0, 'Campaign seed')
    max_workers: int = param(0, 'Parallel processes', hint='  ← 0: all cores but one')

    def running_status(self) -> str:
        return f'Tip-off Monte Carlo: 0/{self.n_runs} separations…'

    def topic(self, cfg: SimConfig) -> str:
        return 'tipoff_monte_carlo'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        from ..ops.phases import mission_config
        from ..simulation import run_simulation
        from ..verification import orbit_period_s
        base = replace(mission_config(cfg, 1, 2), duration_s=self.orbits * orbit_period_s())
        mc, s = tipoff_campaign(base, self.n_runs, self.max_rate_deg_s, self.seed, self.max_workers,
                                lambda d, n: progress(d / n, f'Tip-off Monte Carlo: {d}/{n} separations…'),
                                self.corners)
        worst = int(np.argmin(s.soc_min))       # replay the run with the lowest charge, in full
        w_cfg, w_seed = tipoff_jobs(base, self.n_runs, self.max_rate_deg_s, self.seed, self.corners)[worst]
        nominal = run_simulation(w_cfg, rng=np.random.default_rng(w_seed))
        bands = {k: mc.percentile_band(k) for k in ('omega', 'power', 'soc')}
        return AnalysisResult(nominal=nominal, bands={k: b for k, b in bands.items() if b is not None},
                              summary=f'  |  {s.text()}.  Shown: the lowest-charge run (#{worst + 1})')
