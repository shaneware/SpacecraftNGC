"""
Analyses the GUI can run.  To add one: subclass `base.Analysis` in a new module,
declare its parameters with `params.param`, and append the class to ANALYSES.
The GUI adds a card for it in the Analyses panel, with its parameters, and an entry in the Run menu.
"""

from .base import Analysis, AnalysisResult, Band
from .single import SingleRun
from .monte_carlo import MonteCarlo
from .linear import LinearAnalysis
from .pointing_budget import PointingBudgetAnalysis
from .tipoff import TipOffMonteCarlo
from .sizing import SizingAnalysis
from .gain_design import GainDesignAnalysis
from .data_budget import DataBudgetAnalysis
from .drill import AnomalyDrillAnalysis
from .lifetime import LifetimeAnalysis

ANALYSES: tuple[type[Analysis], ...] = (SingleRun, MonteCarlo, TipOffMonteCarlo, LinearAnalysis,
                                         PointingBudgetAnalysis, GainDesignAnalysis, SizingAnalysis,
                                         DataBudgetAnalysis, AnomalyDrillAnalysis, LifetimeAnalysis)
