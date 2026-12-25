"""
Actuator sizing: what the requirements demand of the wheels and rods, against what the
datasheets offer, with the margin a design at each phase should keep.

Margin.  margin = capability / demand − 1.  Early in a project the demand is uncertain
(the inertia grows, disturbances are guessed, requirements move), so a design carries
more margin early and spends it as the numbers firm up.  GSFC-STD-1000 rule 1.31 asks for
actuator torque and momentum margins of

    Phase A (concept)            100%
    Phase B (preliminary design)  50%
    Phase C (detailed design)     25%

Demands, and where each comes from:
  wheel momentum, slew          I_max × slew-rate limit: the flight software's slew profile
                                peaks at that rate about the axis of largest inertia
  wheel momentum, disturbance   the largest momentum one wheel stores over one orbit of
                                inertial hold with no dumping (simulated: every disturbance)
  wheel torque, slew            I_max × slew-acceleration limit
  wheel torque, disturbance     the largest disturbance torque in that orbit
  rod dipole, dumping           the secular disturbance torque (what one orbit adds, per
                                orbit) over the field available to cancel it:
                                m = τ_secular / (η · B_min), η = 0.5.  Only the part of m
                                perpendicular to B makes torque, and the field turns over
                                the orbit; η = 0.5 is a common allowance for both, an
                                assumption, not a derivation.
  rod dipole, detumble          B-dot saturates the rods for most of a detumble, so the time
                                scales as 1/m.  The dipole that would just meet ADCS-001's
                                3 orbits is m_max × t_detumble / 3 orbits (simulated).
Combined rows add the slew and disturbance demands: a slew can happen with the wheels
already holding an orbit of disturbance momentum.
"""

from dataclasses import dataclass, replace

import numpy as np

from ..params import param
from ..simulation import SimConfig
from .base import Analysis, AnalysisResult, Progress

PHASE_MARGIN = {'A': 1.00, 'B': 0.50, 'C': 0.25}      # GSFC-STD-1000 rule 1.31
DUMP_EFFICIENCY = 0.5


@dataclass(frozen=True)
class SizingRow:
    item: str
    demand: float
    capability: float
    unit: str
    basis: str

    @property
    def margin(self) -> float:
        return self.capability / self.demand - 1.0 if self.demand > 0 else np.inf

    def meets(self, phase: str) -> bool:
        return self.margin >= PHASE_MARGIN[phase]


@dataclass(frozen=True)
class Sizing:
    rows: tuple[SizingRow, ...]
    phase: str
    wheel: str
    rod: str

    @property
    def ok(self) -> bool:
        return all(r.meets(self.phase) for r in self.rows)

    @property
    def tightest(self) -> SizingRow:
        return min(self.rows, key=lambda r: r.margin)

    def markdown(self) -> str:
        out = [f'Wheels: {self.wheel}.  Rods: {self.rod}.  Margins graded for Phase {self.phase} '
               f'({PHASE_MARGIN[self.phase]:.0%}, GSFC-STD-1000 rule 1.31).', '',
               '| Item | Demand | Capability | Margin | A 100% | B 50% | C 25% | Basis |',
               '|---|---|---|---|---|---|---|---|']
        for r in self.rows:
            marks = ' | '.join('✔' if r.meets(p) else '✘' for p in 'ABC')
            out.append(f'| {r.item} | {r.demand:.3g} {r.unit} | {r.capability:.3g} {r.unit} | '
                       f'{r.margin * 100:.0f}% | {marks} | {r.basis} |')
        return '\n'.join(out)


def axis_capability(axes: np.ndarray, limits: np.ndarray) -> np.ndarray:
    """Largest momentum (or torque) the set can put along each body axis, every unit at its limit
    with the sign that helps: Σ_i limit_i · |a_i · e_k|."""
    return np.abs(axes) @ limits


def _hold_job(cfg):
    from ..control.laws import PDWheels
    from ..estimation import PerfectKnowledge
    from ..physics.reaction_wheel import WheelAssembly, default_wheels
    from ..simulation import run_simulation
    from ..verification import orbit_period_s
    c = replace(cfg, control=PDWheels(k_dump=0.0), estimator=PerfectKnowledge(), modes=None, ground=None, faults=(),
                wheels=cfg.wheels if cfg.wheels and cfg.wheels.wheels else WheelAssembly(default_wheels()),
                omega0=np.zeros(3), duration_s=orbit_period_s(), dt_out=5.0)
    r = run_simulation(c, rng=np.random.default_rng(0))
    tau = sum(v for v in r.disturbance_hist.values())
    return dict(h=r.h_wheels_hist, t=r.t, tau=tau, B=np.linalg.norm(r.B_body_hist, axis=1),
                axes=c.wheels.axes, h_max=np.array([w.h_max for w in c.wheels.wheels]),
                tau_max=np.array([w.tau_max for w in c.wheels.wheels]))


def _detumble_job(cfg):
    from ..control.laws import BdotDetumble
    from ..simulation import run_simulation
    from ..verification import orbit_period_s
    limit = np.radians(0.5)
    c = replace(cfg, control=BdotDetumble(settle_threshold=limit), modes=None, ground=None, faults=(),
                omega0=np.radians([5.0, -5.0, 5.0]), duration_s=3 * orbit_period_s(), dt_out=10.0)
    r = run_simulation(c, rng=np.random.default_rng(0))
    return dict(t=r.settling_time_s)


def size_actuators(cfg: SimConfig, phase: str = 'B', workers: int = 0) -> Sizing:
    """Demand against capability for the wheels and rods of cfg (both simulations in parallel)."""
    from ..fsw.modes import ModeConfig
    from ..verification import orbit_period_s
    from .campaign import run_parallel
    hold, det = run_parallel(_run_job, [('hold', cfg), ('detumble', cfg)], workers)
    m = cfg.modes or ModeConfig()
    I_max = float(np.max(np.linalg.eigvalsh(np.asarray(cfg.spacecraft.I, float))))
    rate, accel = np.radians(m.slew_rate_deg_s), np.radians(m.slew_accel_deg_s2)
    h_cap = axis_capability(hold['axes'], hold['h_max'])
    t_cap = axis_capability(hold['axes'], hold['tau_max'])
    h_dist = float(np.abs(hold['h']).max())
    tau_dist = float(np.linalg.norm(hold['tau'], axis=1).max())
    T = hold['t'][-1] - hold['t'][0]
    h_body = hold['h'] @ hold['axes'].T                       # stored momentum in body axes
    tau_sec = float(np.linalg.norm(h_body[-1] - h_body[0]) / T)
    B_min = float(hold['B'].min())
    rods = cfg.magnetorquers.rods if cfg.magnetorquers is not None else []
    m_cap = float(axis_capability(np.column_stack([r.axis_body for r in rods]),
                                  np.array([r.m_max for r in rods])).min()) if rods else 0.0
    m_rod = max((r.m_max for r in rods), default=0.0)
    t_det, T_req = det['t'], 3 * orbit_period_s()
    h_slew, tau_slew = I_max * rate, I_max * accel
    rows = [
        SizingRow('Wheel momentum: slew', h_slew, float(h_cap.min()), 'N·m·s',
                  f'I_max {I_max:.4f} kg·m² × {m.slew_rate_deg_s:g} °/s slew limit'),
        SizingRow('Wheel momentum: one orbit of disturbance', h_dist, float(hold['h_max'].min()), 'N·m·s',
                  'largest single-wheel momentum, one orbit inertial hold, no dumping (simulated)'),
        SizingRow('Wheel momentum: slew + disturbance', h_slew + h_dist, float(hold['h_max'].min()), 'N·m·s',
                  'a slew with an orbit of disturbance momentum already stored'),
        SizingRow('Wheel torque: slew', tau_slew, float(t_cap.min()), 'N·m',
                  f'I_max × {m.slew_accel_deg_s2:g} °/s² slew acceleration limit'),
        SizingRow('Wheel torque: slew + disturbance', tau_slew + tau_dist, float(hold['tau_max'].min()), 'N·m',
                  f'largest disturbance torque {tau_dist:.2g} N·m (simulated) added'),
        SizingRow('Rod dipole: momentum dumping', tau_sec / (DUMP_EFFICIENCY * B_min) if B_min > 0 else np.inf,
                  m_rod, 'A·m²', f'secular torque {tau_sec:.2g} N·m / ({DUMP_EFFICIENCY} × B_min {B_min * 1e6:.1f} µT)'),
    ]
    if t_det is not None:
        rows.append(SizingRow('Rod dipole: detumble in 3 orbits', m_rod * t_det / T_req, m_rod, 'A·m²',
                              f'B-dot from 5 °/s per axis took {t_det / orbit_period_s():.2f} orbits (simulated); '
                              'time ∝ 1/m'))
    wheel = (cfg.wheels.wheels[0].product if cfg.wheels and cfg.wheels.wheels else 'RWP050 (default)')
    rod = rods[0].product if rods else 'none'
    return Sizing(tuple(rows), phase, f'{len(hold["h_max"])} × {wheel}', f'{len(rods)} × {rod}')


def _run_job(job):
    kind, cfg = job
    return _hold_job(cfg) if kind == 'hold' else _detumble_job(cfg)


@dataclass(frozen=True)
class SizingAnalysis(Analysis):
    """Wheel and rod sizing against the requirements, with GSFC phase margins."""
    name = 'Sizing'
    group = 'Design'
    icon = '⚖'
    done_status = 'Actuator sizing complete.'

    phase: str = param('B', 'Design phase (A, B or C)', hint='  ← margin 100%, 50%, 25%')

    def running_status(self) -> str:
        return 'Sizing: one orbit of disturbances and a detumble…'

    def topic(self, cfg: SimConfig) -> str:
        return 'actuator_sizing'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        from ..simulation import run_simulation
        phase = self.phase.strip().upper()
        if phase not in PHASE_MARGIN:
            raise ValueError(f"design phase must be A, B or C, not '{self.phase}'")
        s = size_actuators(cfg, phase)
        nominal = run_simulation(cfg, rng=np.random.default_rng(0))
        t = s.tightest
        return AnalysisResult(nominal=nominal, sizing=s,
                              summary=f'  |  Sizing (Phase {phase}): {"all margins met" if s.ok else "margin short"}; '
                                      f'tightest {t.item} at {t.margin * 100:.0f}%')
