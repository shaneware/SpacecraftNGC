"""
The verification matrix: run the check behind every requirement that has one.

    python -m spacecraft_ngc.verification                 # every check (a few minutes)
    python -m spacecraft_ngc.verification --fast          # only the checks that take seconds
    python -m spacecraft_ngc.verification ADCS-001 SIM-002
    python -m spacecraft_ngc.verification --markdown verify-artifacts/verification.md

A requirement with no check yet shows the roadmap phase that will verify it.
A check measures, compares against the requirement's number, and says why it
passed or failed.  A failure is a finding, not a bug in the check: ADCS-002
fails today because a PD controller leaves a steady error against a constant
disturbance torque, and fixing that is control design (Phase 5).

Mission checks run single nominal cases of the reference mission; dispersions
(Monte Carlo over tip-off, inertia, sensor errors) arrive with Phase 5.
"""

import sys
import time
from dataclasses import dataclass, replace
from typing import Callable, Optional

import numpy as np

from .buses import bus_preset
from .control.laws import BdotDetumble, PDWheels
from .estimation import PerfectKnowledge, RateFromGyro
from .fidelity import FIDELITIES
from .mission import REFERENCE_MISSION, REQUIREMENTS, REQUIREMENTS_BY_ID, Requirement
from .physics.magnetorquer import MagnetorquerAssembly, default_rods
from .physics.orbit import MU_EARTH
from .physics.reaction_wheel import WheelAssembly, default_wheels
from .sensors import default_sensors
from .simulation import SimConfig, run_simulation


@dataclass(frozen=True)
class CheckResult:
    passed: bool
    measured: str      # the number compared against the requirement
    detail: str = ''   # why, and what to look at


def orbit_period_s(mission=REFERENCE_MISSION) -> float:
    a = mission.orbit.sma_km * 1e3
    return float(2 * np.pi * np.sqrt(a**3 / MU_EARTH))


def reference_config(**overrides) -> SimConfig:
    """The reference mission's spacecraft, orbit and epoch, with overrides."""
    m = REFERENCE_MISSION
    bus = bus_preset(m.bus)
    lengths = (bus.length_x, bus.length_y, bus.length_z)
    base = dict(spacecraft=bus, magnetorquers=MagnetorquerAssembly(default_rods(lengths)),
                sensors=default_sensors(lengths), orbital_elements=m.orbit, epoch_jd=m.epoch_jd)
    base.update(overrides)
    return SimConfig(**base)


def _three_sigma(x: np.ndarray) -> float:
    return float(np.percentile(np.abs(x), 99.73))


def _run(cfg, seed=0):
    return run_simulation(cfg, rng=np.random.default_rng(seed))


# --------------------------------------------------------------------------- mission checks

def check_detumble() -> CheckResult:
    """ADCS-001: B-dot from 5 °/s per axis to below 0.5 °/s within 3 orbits."""
    period = orbit_period_s()
    limit = np.radians(0.5)
    cfg = reference_config(control=BdotDetumble(settle_threshold=limit),
                           omega0=np.radians([5.0, -5.0, 5.0]), duration_s=3 * period, dt_out=10.0)
    r = _run(cfg)
    t = r.settling_time_s
    final = np.degrees(np.linalg.norm(r.omega_hist[-1]))
    if t is None:
        return CheckResult(False, f'not below 0.5 °/s after 3 orbits (final {final:.2f} °/s)')
    return CheckResult(t <= 3 * period, f'{t / period:.2f} orbits ({t / 60:.0f} min)',
                       f'nominal tip-off 8.7 °/s; final rate {final:.3f} °/s')


def _hold(estimator, **kw):
    """One orbit holding the epoch attitude with wheels (inertial hold: nadir tracking is Phase 4)."""
    cfg = reference_config(control=PDWheels(**kw.pop('law', {})), estimator=estimator,
                           wheels=WheelAssembly(default_wheels()), omega0=np.zeros(3),
                           duration_s=kw.pop('duration_s', orbit_period_s()), dt_out=kw.pop('dt_out', 5.0), **kw)
    return cfg, _run(cfg)


def check_pointing_hold() -> CheckResult:
    """ADCS-002 (preliminary): control error alone, with perfect knowledge and every disturbance."""
    cfg, r = _hold(PerfectKnowledge())
    err = _three_sigma(r.angle_error_hist)
    tau = np.sqrt(np.mean(sum(np.linalg.norm(v, axis=1) ** 2 for v in r.disturbance_hist.values())))
    predicted = np.degrees(2 * tau / cfg.control.kp)
    return CheckResult(err <= 0.1, f'{err:.3f}° (3σ control error)',
                       f'PD leaves a steady error ≈ 2τ/Kp = {predicted:.2f}° against the disturbance torque '
                       f'(RMS {tau:.1e} N·m, mostly residual dipole).  Fix with integral action or '
                       'disturbance feedforward (Phase 5); knowledge error adds to this.')


def check_knowledge_hold() -> CheckResult:
    """ADCS-003 (preliminary): knowledge error of rate-from-gyro with the default sensors."""
    cfg, r = _hold(RateFromGyro())
    err = _three_sigma(r.knowledge_error_deg)
    sources = np.array(r.q_source_hist)
    share = ', '.join(f'{src} {np.mean(sources == src) * 100:.0f}% (median {np.median(r.knowledge_error_deg[sources == src]):.2f}°)'
                      for src in sorted(set(sources), key=lambda x: -np.mean(sources == x)))
    blind = ', '.join(f'{name}: {", ".join(reasons)}' for name, reasons in r.unavailable_reasons.items() if reasons)
    return CheckResult(err <= 0.015, f'{err:.3f}° (3σ knowledge error)',
                       f'attitude from {share}.  Unavailable: {blind}.  Dead reckoning integrates the '
                       'uncorrected gyro bias; an MEKF estimates it (Phase 2), and nadir pointing keeps the '
                       'star tracker off the Earth (Phase 4).')


def _peak_fraction(cfg, r) -> tuple[float, int]:
    h_max = np.array([w.h_max for w in cfg.wheels.wheels])
    frac = np.abs(r.h_wheels_hist).max(axis=0) / h_max
    return float(frac.max()), int(frac.argmax())


def check_momentum_one_orbit() -> CheckResult:
    """ADCS-006: one orbit of disturbance momentum with no dumping, within 50% of capacity."""
    cfg, r = _hold(PerfectKnowledge(), law=dict(k_dump=0.0))
    peak, i = _peak_fraction(cfg, r)
    end = np.abs(r.h_wheels_hist[-1]) / np.array([w.h_max for w in cfg.wheels.wheels])
    return CheckResult(peak <= 0.5, f'{peak * 100:.1f}% of capacity (wheel {i + 1})',
                       f'end of orbit {np.round(end * 100, 1)}%: the secular part a whole day would add up')


def check_momentum_dumping() -> CheckResult:
    """ADCS-007: with magnetic dumping, every wheel below 80% of capacity over 6 orbits."""
    fid = replace(FIDELITIES['Quick'], field_model='igrf13')
    cfg, r = _hold(PerfectKnowledge(), fidelity=fid, duration_s=6 * orbit_period_s(), dt_out=20.0)
    peak, i = _peak_fraction(cfg, r)
    return CheckResult(peak <= 0.8, f'{peak * 100:.1f}% of capacity (wheel {i + 1})',
                       'Quick fidelity (2 s steps) with the full IGRF field and every disturbance')


# --------------------------------------------------------------------------- interface and simulation checks

def check_fsw_interface() -> CheckResult:
    """ADCS-009: generated code matches the ICD, and the byte wire format changes no result."""
    from .fsw import generate
    stale = generate.main(['--check']) != 0
    kw = dict(control=PDWheels(), wheels=WheelAssembly(default_wheels()), omega0=np.zeros(3),
              q0=np.array([0.1, 0.0, 0.0, 0.995]), duration_s=120.0, dt_out=5.0)
    a = _run(reference_config(fsw_target='python', **kw))
    b = _run(reference_config(fsw_target='python_wire', **kw))
    identical = all(np.array_equal(getattr(a, k), getattr(b, k))
                    for k in ('q_hist', 'omega_hist', 'm_cmd_hist', 'wheel_tau_hist', 'q_est_hist'))
    ok = identical and not stale
    return CheckResult(ok, 'bit-identical' if identical else 'results differ',
                       'generated code is stale: run python -m spacecraft_ngc.fsw.generate' if stale else
                       'in-process and byte-loopback runs agree to the last bit; '
                       'tests/test_fsw_interface.py also checks C++ reads the same bytes')


def check_sim_igrf() -> CheckResult:
    """SIM-001: IGRF within 1 nT of an independent implementation."""
    from .physics.geomagnetic import reference_errors_nT
    worst = float(reference_errors_nT().max())
    return CheckResult(worst <= 1.0, f'{worst:.1e} nT worst component',
                       'against ppigrf at three LEO points (physics/geomagnetic.py PPIGRF_REFERENCE)')


def check_sim_impulse(duration_s: float = 600.0) -> CheckResult:
    """SIM-002: with no actuators, ΔH (inertial) equals the integrated disturbance torque."""
    from .control.laws import FreeTumble
    from .physics.orbit import OrbitalElements
    from .utils.quaternions import quat_rotate
    cfg = SimConfig(magnetorquers=MagnetorquerAssembly([]), control=FreeTumble(), estimator=PerfectKnowledge(),
                    omega0=np.array([0.002, -0.001, 0.003]), duration_s=duration_s, dt_out=1.0,
                    fidelity=replace(FIDELITIES['Standard'], rtol=1e-9, atol=1e-12),
                    orbital_elements=OrbitalElements(sma_km=6678.0))   # 300 km: strong drag
    r = _run(cfg)
    I = cfg.spacecraft.I
    H = np.array([quat_rotate(q, I @ w) for q, w in zip(r.q_hist, r.omega_hist)])
    tau = np.array([quat_rotate(q, sum(v[i] for v in r.disturbance_hist.values())) for i, q in enumerate(r.q_hist)])
    impulse = np.trapezoid(tau, r.t, axis=0)
    rel = float(np.linalg.norm(H[-1] - H[0] - impulse) / np.linalg.norm(impulse))
    return CheckResult(rel <= 0.005, f'{rel * 100:.3f}% mismatch',
                       f'|impulse| {np.linalg.norm(impulse):.2e} N·m·s over {duration_s:.0f} s at 300 km')


CHECKS: dict[str, Callable[[], CheckResult]] = {
    'detumble': check_detumble,
    'pointing_hold': check_pointing_hold,
    'knowledge_hold': check_knowledge_hold,
    'momentum_one_orbit': check_momentum_one_orbit,
    'momentum_dumping': check_momentum_dumping,
    'fsw_interface': check_fsw_interface,
    'sim_igrf': check_sim_igrf,
    'sim_impulse': check_sim_impulse,
}
FAST_CHECKS = ('fsw_interface', 'sim_igrf', 'sim_impulse')


@dataclass(frozen=True)
class Row:
    requirement: Requirement
    result: Optional[CheckResult]
    seconds: float = 0.0

    @property
    def status(self) -> str:
        if self.result is None:
            return f'Phase {self.requirement.phase}' if self.requirement.check is None else 'not run'
        return 'PASS' if self.result.passed else 'FAIL'


def run_matrix(ids=None, fast=False, progress=print) -> list[Row]:
    rows = []
    for req in REQUIREMENTS:
        selected = (ids is None or req.id in ids) and req.check and (not fast or req.check in FAST_CHECKS)
        if not selected:
            rows.append(Row(req, None))
            continue
        progress(f'{req.id}: running {req.check} ...')
        t0 = time.perf_counter()
        result = CHECKS[req.check]()
        rows.append(Row(req, result, time.perf_counter() - t0))
    return rows


def markdown(rows: list[Row]) -> str:
    out = [f'# {REFERENCE_MISSION.name} verification matrix', '', REFERENCE_MISSION.summary, '',
           '| ID | Requirement | Parent | Method | Status | Measured | Notes |', '|---|---|---|---|---|---|---|']
    for row in rows:
        r, res = row.requirement, row.result
        out.append(f'| {r.id} | {r.text} | {r.parent or ""} | {r.method} | **{row.status}** | '
                   f'{res.measured if res else ""} | {res.detail if res else ""} |')
    return '\n'.join(out) + '\n'


def main(argv) -> int:
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(prog='python -m spacecraft_ngc.verification', description=__doc__.split('\n\n')[0])
    parser.add_argument('ids', nargs='*', help='requirement IDs to check (default: all)')
    parser.add_argument('--fast', action='store_true', help='only the checks that take seconds')
    parser.add_argument('--markdown', metavar='PATH', help='also write the matrix as a Markdown table')
    args = parser.parse_args(argv)
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')   # Windows consoles default to cp1252
    unknown = set(args.ids) - set(REQUIREMENTS_BY_ID)
    if unknown:
        parser.error(f'unknown requirement(s): {sorted(unknown)}')
    rows = run_matrix(set(args.ids) or None, fast=args.fast)
    print()
    for row in rows:
        res = row.result
        line = f'{row.requirement.id:9s} {row.status:8s}'
        if res:
            line += f' {res.measured}  ({row.seconds:.0f} s)\n{"":18s}{res.detail}'
        print(line)
    if args.markdown:
        Path(args.markdown).parent.mkdir(parents=True, exist_ok=True)
        Path(args.markdown).write_text(markdown(rows), encoding='utf-8', newline='\n')
        print(f'\nwrote {args.markdown}')
    return 1 if any(row.status == 'FAIL' for row in rows) else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
