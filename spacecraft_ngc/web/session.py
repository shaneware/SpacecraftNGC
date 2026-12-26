"""
One browser tab's state: its workspace, its run, the result on screen and where the timeline
is.  Views subscribe to topics and redraw themselves; nothing here builds UI.

    'config'    the workspace changed (any edit, undo, scenario)
    'run'       a run started, progressed, finished or failed
    'result'    a new result is on screen
    'time'      the playback cursor moved
    'view'      panel, page, theme or drawer changed
    'drill'     the drill was graded
"""

from __future__ import annotations

import threading
from collections import defaultdict
from dataclasses import replace

import numpy as np

from ..app import recordings
from ..app.runner import RunManager
from ..app.workspace import ANALYSIS_TYPES, Workspace
from ..fsw.runtime import FSW_TARGETS

DEFAULT_SCENARIO = 'Post-deployment tumble (B-dot)'
HOSTED_LIMITS = dict(n_runs=20, max_workers=2, orbits=3.0, days=2.0, years=3.0)
MAX_HOSTED_RUNS = 2                       # concurrent runs on a hosted server, across all visitors
_running_lock = threading.Lock()
_running = 0


FLIGHT_ANALYSES = ('SingleRun', 'MonteCarlo', 'TipOffMonteCarlo')


def _label(analysis: str, what: str | None) -> str:
    """The result card's title: what was flown, with the analysis named when it isn't a plain run."""
    what = what or 'Custom configuration'
    name = ANALYSIS_TYPES[analysis].name
    return what if analysis == 'SingleRun' or what.startswith(name) else f'{name} · {what}'


class Session:
    def __init__(self, hosted: bool = False):
        self.hosted = hosted
        self.ws = Workspace()
        self.ws.apply_scenario(DEFAULT_SCENARIO)
        self.ws._undo.clear()                   # the starting point is not an undoable edit
        self.ws.on_change(lambda what: self.emit('config', what))
        self.runs = RunManager()
        self.analysis_name = 'SingleRun'
        self.result = None
        self.result_label = ''
        self.result_recipe: str | None = None   # the recipe that made the result on screen, if any
        self.replayed = False                   # the result came from a recording
        self.results: dict = {}                 # recipe key -> result, for the tours' facts
        self._recipe_running: recordings.Recipe | None = None
        self._recipe_revision = -1
        self.error = ''
        self.theme = 'dark'
        self.idx = 0
        self.playing = False
        self.speed = 4                          # playback samples per tick
        self.seeked = False
        self.page = 'attitude'
        self.panel = ''
        self.learn_open = False
        self.drill_grade = None
        self.telemetry_param = 'EPS.soc'
        self.trend_name = None
        self.trend_fit = 'none'
        self.uploaded_note = ''
        self._listeners = defaultdict(list)

    # --- events ------------------------------------------------------------------------

    def on(self, topic: str, fn):
        self._listeners[topic].append(fn)
        return fn

    def emit(self, topic: str, *args):
        for fn in list(self._listeners[topic]):
            fn(*args)

    # --- what is on screen --------------------------------------------------------------

    @property
    def nominal(self):
        return self.result.nominal if self.result is not None else None

    @property
    def drill_open(self) -> bool:
        """A drill is loaded and not yet graded: only ground pages may show."""
        return self.result is not None and self.result.drill is not None and self.drill_grade is None

    @property
    def t(self) -> np.ndarray:
        r = self.nominal
        return r.t if r is not None else np.zeros(0)

    @property
    def now_s(self) -> float:
        t = self.t
        return float(t[min(self.idx, len(t) - 1)]) if len(t) else 0.0

    def seek_s(self, t_s: float, user: bool = True):
        t = self.t
        if not len(t):
            return
        self.idx = int(np.clip(np.searchsorted(t, t_s), 0, len(t) - 1))
        if user:
            self.seeked = True
        self.emit('time')

    def seek_idx(self, i: int, user: bool = True):
        t = self.t
        if not len(t):
            return
        self.idx = int(np.clip(i, 0, len(t) - 1))
        if user:
            self.seeked = True
        self.emit('time')

    def step_play(self):
        if not self.playing or not len(self.t):
            return
        if self.idx >= len(self.t) - 1:
            self.playing = False
            self.emit('view')
            return
        self.seek_idx(self.idx + self.speed, user=False)

    def set_view(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)
        self.emit('view')

    # --- runs ---------------------------------------------------------------------------

    def fsw_targets(self) -> dict:
        """Targets this server offers: no C++ on a hosted demo (it needs the local WSL build)."""
        return {k: v[0] for k, v in FSW_TARGETS.items() if not (self.hosted and k == 'cpp')}

    def _capped(self, analysis):
        if not self.hosted:
            return analysis
        kw = {}
        for name, cap in HOSTED_LIMITS.items():
            if hasattr(analysis, name):
                v = getattr(analysis, name)
                if name == 'max_workers':
                    kw[name] = cap if (v == 0 or v > cap) else v
                elif v > cap:
                    kw[name] = type(v)(cap)
        return replace(analysis, **kw) if kw else analysis

    def start(self, analysis_name: str | None = None) -> str:
        """Fly the workspace now.  Returns '' or why it could not start."""
        global _running
        if self.runs.state.running:
            return 'A run is already in progress.'
        name = analysis_name or self.analysis_name
        try:
            cfg = self.ws.config()
        except ValueError as e:
            return str(e)
        if self.hosted:
            if cfg.fsw_target == 'cpp':
                cfg = replace(cfg, fsw_target='python')
            with _running_lock:
                if _running >= MAX_HOSTED_RUNS:
                    return 'The demo server is busy with other visitors\' runs; try again in a minute.'
                _running += 1
        analysis = self._capped(self.ws.analysis(name))
        self.analysis_name = name
        self.error = ''
        self.runs.start(analysis, cfg, analysis.running_status())
        self.emit('run')
        return ''

    def start_recipe(self, key: str, recipe: recordings.Recipe, live: bool = False) -> str:
        """Configure the workspace for a recipe, then replay its recording (or fly it)."""
        recipe.workspace(self.ws)
        self.analysis_name = recipe.analysis
        if not live:
            rec = recordings.load(recipe)
            if rec is not None:
                self.show(rec, _label(recipe.analysis, recipe.label), key, replayed=True)
                return ''
        self._recipe_running = recipe
        self._recipe_revision = self.ws.revision
        err = self.start(recipe.analysis)
        if err:
            self._recipe_running = None
        return err

    def cancel(self):
        if self.runs.state.running:
            self.runs.cancel()
            self._release()
            self._recipe_running = None
            self.emit('run')

    def _release(self):
        global _running
        if self.hosted:
            with _running_lock:
                _running = max(0, _running - 1)

    def tick(self):
        """Poll the run (called by a page timer)."""
        if not self.runs.state.running:
            return
        status = self.runs.poll()
        if status is None:
            self.emit('run')
            return
        self._release()
        s = self.runs.state
        recipe, self._recipe_running = self._recipe_running, None
        if status == 'done':
            key = recipe.key if recipe is not None else None
            if recipe is not None and self.ws.revision == self._recipe_revision:
                try:
                    recordings.save(recipe, s.result)       # flown as recorded: refresh the recording
                except OSError:
                    pass
            self.show(s.result, _label(self.analysis_name, recipe.label if recipe else self.ws.m.scenario), key)
        else:
            self.error = s.error or 'The run failed.'
        self.emit('run')

    def show(self, result, label: str, recipe_key: str | None = None, replayed: bool = False):
        self.result, self.result_label = result, label
        self.result_recipe, self.replayed = recipe_key, replayed
        if recipe_key:
            self.results[recipe_key] = result
        self.drill_grade = None
        self.idx = 0
        self.playing = False
        self.trend_name = None
        if result.drill is not None:
            self.page = 'drill'
        elif result.linear is not None:
            self.page = 'frequency'
        elif result.sizing is not None or result.gains is not None:
            self.page = 'design'          # before the budget: gain design also carries its best design's budget
        elif result.budget is not None:
            self.page = 'pointing'
        elif result.lifetime is not None:
            self.page = 'lifetime'
        elif result.data_budget is not None:
            self.page = 'telemetry'
        self.emit('result')

    # --- summaries ------------------------------------------------------------------------

    def kpis(self) -> list[tuple[str, str, str]]:
        """(label, value, learn key) for the result strip; nothing that gives a drill away."""
        # Only a flight answers "did it settle, how well did it know its attitude".  The other analyses
        # fly a test case to get their own numbers, which their summary line gives.
        if self.result is None or self.drill_open or self.analysis_name not in FLIGHT_ANALYSES:
            return []
        m = self.nominal.metrics()
        s = m['settling_time_s']
        out = [('settled', f'{s / 60:.0f} min' if s is not None else 'not settled', 'chart.attitude_error'),
               ('final |ω|', f'{np.degrees(m["rms_omega_final_rad_s"]):.3f} °/s', 'chart.body_rates'),
               ('knowledge', f'{m["final_knowledge_error_deg"]:.3f}°', 'chart.knowledge_error'),
               ('power', f'{m["mean_power_fraction"] * 100:.0f}%', 'chart.solar_power')]
        return out
