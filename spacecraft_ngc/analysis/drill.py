"""
Anomaly Drill: fly routine operations with a hidden fault; diagnose it from telemetry.

The drill flies RefSat-6's flight layout on the reference mission, whatever the Sim
Config holds: it needs the mission's ground stations, telemetry and operations.  The
fault, its unit and its onset come from the drill number (ops/drills.py).  The GUI hides
every truth plot until the diagnosis is in.
"""

import secrets
from dataclasses import dataclass, replace

import numpy as np

from ..fidelity import FIDELITIES
from ..ops import drills
from ..ops.phases import orbit_period
from ..params import param
from ..simulation import SimConfig, run_simulation
from .base import Analysis, AnalysisResult, Progress


@dataclass(frozen=True)
class AnomalyDrillAnalysis(Analysis):
    name = 'Anomaly Drill'
    group = 'Operations'
    icon = '⚠'
    done_status = 'Drill ready: diagnose it from the Telemetry and Trends pages, then submit on the Anomaly Drill tab.'

    difficulty: str = param('Any fault', 'Faults drawn from', choices=tuple(drills.DIFFICULTIES))
    orbits: float = param(3.0, 'Length (orbits)')
    number: int = param(0, 'Drill number', hint='  ← 0 draws a new drill; a number repeats one')

    def running_status(self) -> str:
        return 'Anomaly drill: flying routine operations…'

    def topic(self, cfg: SimConfig) -> str:
        return 'anomaly_resolution'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        from ..verification import flight_config
        number = self.number or secrets.randbelow(9000) + 1000
        base = flight_config(fidelity=FIDELITIES['Quick'], dt_out=10.0, fsw_target=cfg.fsw_target)
        tol = base.modes.fdir_wheel_tol_Nm if base.modes is not None else 5e-5
        drill = drills.make(number, self.difficulty, self.orbits * orbit_period(base),
                            len(base.wheels.wheels), len(base.magnetorquers.rods), tol)
        run_cfg = drills.config(drill, base)
        result = run_simulation(run_cfg, progress_callback=lambda f: progress(f, None),
                                rng=np.random.default_rng(number))
        return AnalysisResult(nominal=result, drill=drill,
                              summary=f'  |  Drill #{number}: {self.orbits:g} orbits of routine operations')
