"""
What every analysis (single run, Monte Carlo, future sweeps…) hands the GUI.

An analysis is a frozen dataclass whose fields are its tunable parameters
(declared with `params.param`, rendered on its own Sim Config tab).  It turns
the nominal SimConfig into an AnalysisResult: one nominal trace to animate,
optional per-step bands to shade behind it, and a status-bar summary.
"""

from dataclasses import dataclass, field
from typing import Callable, ClassVar, NamedTuple

import numpy as np

from ..simulation import SimConfig, SimResult

# progress(fraction in [0, 1], status-bar text or None to keep the current text)
Progress = Callable[[float, str], None]


class Band(NamedTuple):
    """Per-step spread of a time series across runs."""
    t:   np.ndarray
    lo:  np.ndarray
    med: np.ndarray
    hi:  np.ndarray


@dataclass
class AnalysisResult:
    nominal: SimResult
    # 'angle_error' | 'omega' | 'power' → band drawn behind that plot
    bands:   dict[str, Band] = field(default_factory=dict)
    summary: str = ''        # appended to the status-bar info line
    linear:  object = None   # analysis/linear.LinearReport, for the Frequency Response page
    budget:  object = None   # analysis/pointing_budget.Budget, for the Pointing Budget page
    nees:    object = None   # analysis/monte_carlo.EnsembleNees, drawn on Sensors & Estimation
    sizing:  object = None   # analysis/sizing.Sizing, for the Design page
    gains:   object = None   # analysis/gain_design.GainTrade, for the Design page
    data_budget: object = None   # analysis/data_budget.DataBudget, for the Telemetry page
    drill:   object = None   # ops/drills.Drill: the hidden fault; the GUI hides truth until it is graded
    lifetime: object = None  # analysis/lifetime.Wear, for the Lifetime page


# Sim Config groups for analysis parameter tabs, in tab order
ANALYSIS_GROUPS = ('Ensembles', 'Design', 'Operations')


@dataclass(frozen=True)
class Analysis:
    name: ClassVar[str]          # button / tab text
    group: ClassVar[str]         # Sim Config group its parameter tab sits in: ANALYSIS_GROUPS
    icon: ClassVar[str]
    done_status: ClassVar[str]

    def running_status(self) -> str:
        raise NotImplementedError

    def topic(self, cfg: SimConfig) -> str:
        """Education topic to show while this analysis runs."""
        raise NotImplementedError

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        raise NotImplementedError
