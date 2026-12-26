"""
Recorded runs: the guided tours replay these so a step never waits on a simulation.

A `Recipe` names a run exactly (a scenario, edits on top of it, an analysis).  Its recording
is the pickled AnalysisResult, filed under the recipe and a fingerprint of the simulation
code: change the physics or the flight software and the old recording no longer matches,
so it is flown again instead of replayed stale.  Recordings are a cache, not source: they
are made on first use, or ahead of time with

    python -m spacecraft_ngc.web record

(the Docker image does this at build time, so the hosted demo starts warm).
"""

from __future__ import annotations

import gzip
import hashlib
import os
import pickle
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

from .workspace import Workspace

PACKAGE = Path(__file__).resolve().parent.parent
DIRECTORY = Path(os.environ.get('NGC_RECORDINGS', PACKAGE / 'web' / 'recordings'))
NOT_PHYSICS = {'app', 'web', 'figures', 'education', '__pycache__',     # folders and files that cannot change
               'report.py', 'verification.py'}                         # a result: the GUI, lessons, reports


@lru_cache(maxsize=1)
def code_fingerprint() -> str:
    """A hash of every source and data file that can change a result."""
    h = hashlib.sha256()
    for p in sorted(PACKAGE.rglob('*')):
        rel = p.relative_to(PACKAGE)
        if not p.is_file() or rel.parts[0] in NOT_PHYSICS or p.suffix not in ('.py', '.json', '.csv', '.txt', '.cof'):
            continue
        h.update(str(rel).replace('\\', '/').encode())
        h.update(p.read_bytes().replace(b'\r\n', b'\n'))
    return h.hexdigest()[:12]


@dataclass(frozen=True)
class Recipe:
    """One run, named exactly: `edits` are (dotted path, value) pairs applied after the scenario."""
    key: str
    scenario: str
    analysis: str = 'SingleRun'
    edits: tuple = ()
    label: str = ''

    def workspace(self, ws: Workspace | None = None) -> Workspace:
        """Configure `ws` (or a new workspace) for this run, as one undo step per change."""
        ws = ws or Workspace()
        ws.apply_scenario(self.scenario)
        for path, value in self.edits:
            ws.set(path, value)
        return ws

    @property
    def path(self) -> Path:
        """Named by the code and by the recipe itself, so editing either makes a new recording."""
        spec = hashlib.sha256(repr((self.scenario, self.analysis, self.edits)).encode()).hexdigest()[:6]
        return DIRECTORY / f'{self.key}-{code_fingerprint()}{spec}.pkl.gz'


def load(recipe: Recipe):
    """The recorded result, or None if this build has not recorded it."""
    try:
        with gzip.open(recipe.path, 'rb') as f:
            return pickle.load(f)
    except (OSError, EOFError, pickle.UnpicklingError, AttributeError, ModuleNotFoundError):
        return None


def save(recipe: Recipe, result) -> Path:
    DIRECTORY.mkdir(parents=True, exist_ok=True)
    tmp = recipe.path.with_suffix('.tmp')
    with gzip.open(tmp, 'wb', compresslevel=6) as f:
        pickle.dump(result, f, protocol=pickle.HIGHEST_PROTOCOL)
    tmp.replace(recipe.path)                       # whole file or nothing: a reader never sees half
    for old in DIRECTORY.glob(f'{recipe.key}-*.pkl.gz'):
        if old != recipe.path:
            old.unlink(missing_ok=True)             # recordings from older code
    return recipe.path


def fly(recipe: Recipe, progress=lambda f, s=None: None):
    """Fly the recipe in this process (the recorder and tests; the GUI uses the run manager)."""
    ws = recipe.workspace()
    return ws.analysis(recipe.analysis).run(ws.config(), progress)


def record(recipes, force: bool = False, log=print):
    """Record every recipe this build has not recorded yet."""
    for r in recipes:
        if not force and r.path.exists():
            log(f'  {r.key}: up to date')
            continue
        log(f'  {r.key}: flying {r.analysis} on "{r.scenario}" ...')
        save(r, fly(r))
        log(f'  {r.key}: {r.path.stat().st_size / 1e6:.1f} MB')
