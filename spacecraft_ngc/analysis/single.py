"""One nominal simulation run."""

from dataclasses import dataclass

from ..simulation import SimConfig, run_simulation
from .base import Analysis, AnalysisResult, Progress


@dataclass(frozen=True)
class SingleRun(Analysis):
    name = 'Run Simulation'
    group = 'Ensembles'
    icon = '▶'
    done_status = 'Simulation complete.'

    def running_status(self) -> str:
        return 'Simulation running…'

    def topic(self, cfg: SimConfig) -> str:
        return 'modes' if cfg.modes is not None else cfg.control.topic     # a mission flies many laws

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        return AnalysisResult(run_simulation(cfg, progress_callback=lambda f: progress(f, None)))
