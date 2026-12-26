"""
The plot pages: which cards each page shows, in which group, and when it has something to show.

A page is a registry entry, so a new page is one line here plus its builder; the shell, the
tours and the learn layer pick it up.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from . import analysis, flight, operations
from .common import Chart, empty


@dataclass(frozen=True)
class Page:
    key: str
    title: str
    group: str                        # 'Flight' | 'Operations' | 'Analysis'
    icon: str                         # Material icon name
    build: Callable                   # (analysis_result, theme) -> list[Chart]
    has: Callable = lambda ar: True   # does this result have anything for the page?
    truth: bool = True                # shows simulation truth (hidden during a drill)


def _calibration(ar, theme):
    return flight.calibration(ar, theme)[0]


PAGES: tuple[Page, ...] = (
    Page('attitude', 'Attitude & Power', 'Flight', 'explore', flight.attitude),
    Page('estimation', 'Estimation', 'Flight', 'my_location', flight.estimation),
    Page('navigation', 'Navigation', 'Flight', 'satellite_alt', flight.navigation),
    Page('actuators', 'Actuators', 'Flight', 'settings_input_component', flight.actuators),
    Page('disturbances', 'Disturbances', 'Flight', 'air', flight.disturbances),
    Page('calibration', 'Calibration', 'Flight', 'tune', _calibration),
    Page('modes', 'Modes & Ops', 'Operations', 'account_tree', operations.modes),
    Page('telemetry', 'Telemetry', 'Operations', 'cell_tower', None, truth=False),     # built by its view
    Page('trends', 'Trends', 'Operations', 'monitor_heart', None, truth=False),
    Page('drill', 'Drill', 'Operations', 'emergency', None, has=lambda ar: ar.drill is not None, truth=False),
    Page('frequency', 'Frequency Response', 'Analysis', 'graphic_eq',
         lambda ar, th: analysis.frequency(ar.linear, th), has=lambda ar: ar.linear is not None),
    Page('pointing', 'Pointing Budget', 'Analysis', 'center_focus_strong',
         lambda ar, th: analysis.pointing(ar.budget, th), has=lambda ar: ar.budget is not None),
    Page('design', 'Design', 'Analysis', 'architecture',
         lambda ar, th: analysis.design(ar.sizing, ar.gains, th),
         has=lambda ar: ar.sizing is not None or ar.gains is not None),
    Page('lifetime', 'Lifetime', 'Analysis', 'hourglass_bottom',
         lambda ar, th: analysis.lifetime(ar.lifetime, th), has=lambda ar: ar.lifetime is not None),
)
PAGES_BY_KEY = {p.key: p for p in PAGES}
GROUPS = ('Flight', 'Operations', 'Analysis')

__all__ = ['Chart', 'PAGES', 'PAGES_BY_KEY', 'GROUPS', 'Page', 'empty', 'analysis', 'flight', 'operations']
