"""
Gain design for pointing accuracy: search the PID design space for the lowest absolute
pointing error while imaging, inside the stability-margin and image-quality limits.

Why there is an optimum.  A higher-bandwidth loop rejects disturbances harder: the
steady error a torque τ leaves falls as 1/Kp ∝ 1/ωn².  But the loop also follows its
own knowledge error more faithfully.  The estimate is noisy, and the controller cannot
tell a real attitude error from a noisy estimate of one, so above some bandwidth it
turns sensor noise into real motion.  Pointing error falls, then rises.  Stability
margins cap the bandwidth from the other side: at a 1 Hz flight-software rate the
discrete loop runs out of phase margin long before any noise limit.

The search, in order of cost:
  1. Every candidate (ωn, ζ, p/ωn) is designed by pole placement (control/design.py),
     exactly as the ground would design it for upload.
  2. Linear analysis (analysis/linear.py) checks ADCS-014's margins: ≥ 6 dB gain and
     ≥ 30° phase on every axis, in discrete time.  It takes milliseconds; failures stop here.
  3. The rest fly the 12° imaging strip SEARCH_SEEDS times in parallel processes, every
     candidate on the same noise seeds, and are graded on the pooled samples.  The same
     noise for every candidate (common random numbers) means a difference between two comes
     from their gains, not from luck.  Pooling several strips matters because one strip's
     3σ is nearly its largest sample: on one draw, a design can look inside a limit it
     exceeds on the next.
  4. Among those within LIMIT_FRACTION (90%) of the smear-rate limit (ADCS-015) and of
     relative pointing (ADCS-004), the lowest 3σ APE wins: pointing accuracy is the
     priority.  The 10% held back is for noise the search did not see.
  5. The winner and the current design fly CONFIRM_SEEDS more strips with fresh noise.
     A winner picked on some draws is biased toward them (the winner's curse); new draws
     say whether its advantage is real.
"""

from dataclasses import dataclass, replace

import numpy as np

from ..params import param
from ..simulation import SimConfig
from .base import Analysis, AnalysisResult, Progress

LIMIT_FRACTION = 0.9          # of the RPE and LOS-rate requirements
SEARCH_SEEDS = (3, 4, 5, 6)
CONFIRM_SEEDS = tuple(range(100, 108))


@dataclass(frozen=True)
class Candidate:
    wn: float
    zeta: float
    int_ratio: float
    gm_db: float = np.nan           # smallest upper gain margin over the axes
    pm_deg: float = np.nan          # smallest phase margin
    margins_ok: bool = False
    ape_3s_deg: float = np.nan
    control_3s_deg: float = np.nan
    rpe_3s_deg: float = np.nan
    rate_3s_deg_s: float = np.nan
    note: str = ''

    @property
    def flown(self) -> bool:
        return np.isfinite(self.ape_3s_deg)

    def feasible(self) -> bool:
        from .pointing_budget import RATE_REQ_DEG_S, RPE_REQ_DEG
        return (self.margins_ok and self.flown and self.rate_3s_deg_s <= LIMIT_FRACTION * RATE_REQ_DEG_S
                and self.rpe_3s_deg <= LIMIT_FRACTION * RPE_REQ_DEG)

    @property
    def limit(self) -> str:
        """Why a flown candidate is not feasible."""
        from .pointing_budget import RATE_REQ_DEG_S, RPE_REQ_DEG
        out = []
        if self.rpe_3s_deg > LIMIT_FRACTION * RPE_REQ_DEG:
            out.append('RPE')
        if self.rate_3s_deg_s > LIMIT_FRACTION * RATE_REQ_DEG_S:
            out.append('rate')
        return '+'.join(out)


@dataclass(frozen=True)
class GainTrade:
    candidates: tuple[Candidate, ...]
    baseline: Candidate              # the gains the configuration flies now
    off_nadir_deg: float
    confirm_best: object = None      # pointing_budget.Pooled: the winner on fresh noise
    confirm_base: object = None      # the current design on the same fresh noise

    @property
    def best(self) -> Candidate | None:
        """The most accurate feasible design, the current one included: a coarse grid that
        misses the current design must not recommend something worse than it."""
        ok = [c for c in (self.baseline,) + self.candidates if c.feasible()]
        return min(ok, key=lambda c: c.ape_3s_deg) if ok else None

    @property
    def keep_current(self) -> bool:
        return self.best is not None and _same(self.best, self.baseline)

    def markdown(self) -> str:
        b, base = self.best, self.baseline
        head = (f'{len(self.candidates)} PID designs; {sum(c.margins_ok for c in self.candidates)} meet the '
                f'margins; each flown on {len(SEARCH_SEEDS)} {self.off_nadir_deg:g}° strips (the same noise for '
                f'all), samples pooled.  Feasible: within {LIMIT_FRACTION:.0%} of the RPE and LOS-rate limits.')
        rows = ['| ωn (rad/s) | ζ | p/ωn | GM (dB) | PM (°) | APE 3σ (°) | control 3σ (°) | RPE 3σ (°) | '
                'LOS rate 3σ (°/s) | |', '|---|---|---|---|---|---|---|---|---|---|']
        for c in sorted(self.candidates, key=lambda c: (c.zeta, c.int_ratio, c.wn)):
            mark = '**best**' if b is not None and _same(c, b) else ('current' if _same(c, base) else
                                              ('' if c.feasible() else c.note or f'over {LIMIT_FRACTION:.0%} {c.limit}'))
            rows.append(f'| {c.wn:.3f} | {c.zeta:.2f} | {c.int_ratio:.2f} | {c.gm_db:.1f} | {c.pm_deg:.0f} | '
                        f'{_f(c.ape_3s_deg, 4)} | {_f(c.control_3s_deg, 4)} | {_f(c.rpe_3s_deg, 4)} | '
                        f'{_f(c.rate_3s_deg_s, 4)} | {mark} |')
        if b is None:
            verdict = 'No candidate meets every limit.'
        elif self.keep_current:
            verdict = (f'Keep the current design (ωn {base.wn:.3f} rad/s, ζ {base.zeta:.2f}, APE '
                       f'{base.ape_3s_deg:.4f}°): no design on the grid is more accurate within the limits.')
        else:
            verdict = (f'Best: ωn {b.wn:.3f} rad/s, ζ {b.zeta:.2f}: APE {b.ape_3s_deg:.4f}° against '
                       f'{base.ape_3s_deg:.4f}° for the current design (ωn {base.wn:.3f}, ζ {base.zeta:.2f}).')
        confirm = []
        if self.confirm_best is not None:
            confirm = [f'Confirmed on {len(self.confirm_best.strips)} fresh noise draws, samples pooled:', '',
                       '| | APE 3σ (°) | RPE 3σ (°) | LOS rate 3σ (°/s) |', '|---|---|---|---|']
            for name, e in (('best', self.confirm_best), ('current', self.confirm_base)):
                confirm.append(f'| {name} | {e.ape_3s_deg:.4f} | {e.rpe_3s_deg:.4f} | {e.rate_3s_deg_s:.4f} |')
            confirm.append('')
        return '\n'.join([head, '', verdict, ''] + confirm + rows)


def _f(x, n):
    return '–' if not np.isfinite(x) else f'{x:.{n}f}'


def _same(a: Candidate, b: Candidate) -> bool:
    """The same design to within 1%: a default is often a grid point rounded (0.1095 → 0.11)."""
    return all(np.isclose(x, y, rtol=0.01, atol=0.0) for x, y in
               ((a.wn, b.wn), (a.zeta, b.zeta), (a.int_ratio, b.int_ratio)))


def _with_pid(cfg: SimConfig, wn: float, zeta: float, ratio: float) -> SimConfig:
    from ..fsw.modes import ModeConfig
    m = cfg.modes or ModeConfig()
    return replace(cfg, modes=replace(m, pointing_law='PID', pid_wn_rad_s=wn, pid_zeta=zeta, pid_int_ratio=ratio))


def evaluate(job) -> Candidate:
    """Worker: (cfg, ωn, ζ, p/ωn, off-nadir, seeds) → margins, then the strips if they hold, pooled."""
    from .linear import analyze
    from .pointing_budget import Pooled, budget, imaging_pass, three_sigma
    cfg, wn, zeta, ratio, off_nadir, seeds = job
    c = _with_pid(cfg, wn, zeta, ratio)
    rep = analyze(c, n_freq=300)
    gm = min(a.gm_upper_db for a in rep.axes)
    pm = min(a.pm_deg for a in rep.axes)
    cand = Candidate(wn, zeta, ratio, gm, pm, all(a.meets() for a in rep.axes))
    if not cand.margins_ok:
        return replace(cand, note='margins')
    strips = []
    try:
        for seed in seeds:
            run, r, site = imaging_pass(c, off_nadir, seed=seed)
            strips.append(budget(run, r, site))
    except ValueError as e:                   # refused by the keep-outs or never imaged
        return replace(cand, note=str(e).split('.')[0][:40])
    e = Pooled(tuple(strips))
    control = np.concatenate([np.linalg.norm(b.control, axis=1) for b in strips])
    return replace(cand, ape_3s_deg=e.ape_3s_deg, control_3s_deg=float(np.degrees(three_sigma(control))),
                   rpe_3s_deg=e.rpe_3s_deg, rate_3s_deg_s=e.rate_3s_deg_s)


def design_gains(cfg: SimConfig, wn=None, zeta=(0.5, 0.7, 0.9), ratio=None, off_nadir_deg: float = 12.0,
                 workers: int = 0, progress=None) -> GainTrade:
    """Fly every (ωn, ζ, p/ωn) on the grid (and the current design) and pick the most accurate."""
    from ..fsw.modes import ModeConfig
    from .campaign import run_parallel
    m = cfg.modes or ModeConfig()
    wn = tuple(np.geomspace(0.03, 0.4, 9)) if wn is None else tuple(wn)
    ratio = (m.pid_int_ratio,) if ratio is None else tuple(ratio)
    grid = [(w, z, p) for z in zeta for p in ratio for w in wn]
    jobs = [(cfg, m.pid_wn_rad_s, m.pid_zeta, m.pid_int_ratio, off_nadir_deg, SEARCH_SEEDS)]
    jobs += [(cfg, w, z, p, off_nadir_deg, SEARCH_SEEDS) for w, z, p in grid]
    out = run_parallel(evaluate, jobs, workers, progress)
    trade = GainTrade(tuple(out[1:]), out[0], off_nadir_deg)
    best = trade.best
    if best is None or trade.keep_current:
        return trade
    from .pointing_budget import Pooled, _strip_job
    base = trade.baseline
    jobs = [(_with_pid(cfg, c.wn, c.zeta, c.int_ratio), off_nadir_deg, 120.0, s)
            for c in (best, base) for s in CONFIRM_SEEDS]
    conf = run_parallel(_strip_job, jobs, workers)
    n = len(CONFIRM_SEEDS)
    return replace(trade, confirm_best=Pooled(tuple(conf[:n])), confirm_base=Pooled(tuple(conf[n:])))


@dataclass(frozen=True)
class GainDesignAnalysis(Analysis):
    """Search PID bandwidth and damping for the best pointing accuracy while imaging."""
    name = 'Gain Design'
    group = 'Design'
    icon = '🎯'
    done_status = 'Gain design complete.'

    wn_min: float = param(0.03, 'Lowest ωn (rad/s)')
    wn_max: float = param(0.4, 'Highest ωn (rad/s)')
    n_wn: int = param(9, 'Bandwidths to try')
    zetas: str = param('0.5, 0.7, 0.9', 'Damping ratios ζ to try')
    off_nadir_deg: float = param(12.0, 'Strip off-nadir angle (°)')
    max_workers: int = param(0, 'Parallel processes', hint='  ← 0: all cores but one')

    def running_status(self) -> str:
        return 'Gain design: margins, then an imaging strip per design…'

    def topic(self, cfg: SimConfig) -> str:
        return 'gain_design'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        from .pointing_budget import budget, imaging_pass
        zetas = tuple(float(z) for z in self.zetas.replace(';', ',').split(',') if z.strip())
        if not zetas or not all(0 < z < 3 for z in zetas):
            raise ValueError('Damping ratios: a comma-separated list such as 0.5, 0.7, 0.9')
        if not 0 < self.wn_min < self.wn_max or self.n_wn < 2:
            raise ValueError('Bandwidths: need 0 < lowest < highest and at least 2 to try')
        trade = design_gains(cfg, np.geomspace(self.wn_min, self.wn_max, self.n_wn), zetas,
                             off_nadir_deg=self.off_nadir_deg, workers=self.max_workers,
                             progress=lambda d, n: progress(d / n, f'Gain design: {d}/{n} designs…'))
        best = trade.best or trade.baseline
        run, r, site = imaging_pass(_with_pid(cfg, best.wn, best.zeta, best.int_ratio), self.off_nadir_deg)
        if trade.best is None:
            text = '  |  Gain design: no design met every limit'
        elif trade.keep_current:
            text = (f'  |  Gain design: keep the current design (ωn {best.wn:.3f} rad/s, ζ {best.zeta:.2f}, '
                    f'APE {best.ape_3s_deg:.4f}°); nothing on the grid beats it')
        else:
            text = (f'  |  Gain design: ωn {best.wn:.3f} rad/s, ζ {best.zeta:.2f} gives APE {best.ape_3s_deg:.4f}° '
                    f'(current {trade.baseline.ape_3s_deg:.4f}°)')
        return AnalysisResult(nominal=r, gains=trade, budget=budget(run, r, site), summary=text)
