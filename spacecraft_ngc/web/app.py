"""
The web app: routes, static files and the server.

    /                 home: the tours and the evidence
    /app              the workspace (?tour=detumble|imaging|wheel starts a tour)
    /ngc/hints.json   every hover hint, fetched once by the browser
    /ngc/verify/<id>  read-only state of one tab, only when NGC_VERIFY=1 (the verify skill observes with it)
"""

from __future__ import annotations

import os
from functools import lru_cache
from pathlib import Path

from fastapi.responses import JSONResponse
from nicegui import app, ui

STATIC = Path(__file__).parent / 'static'
HOSTED = {'value': False}
VERIFY = os.environ.get('NGC_VERIFY') == '1'
_SHELLS: dict = {}                       # client id -> Shell, kept only when VERIFY


@lru_cache(maxsize=1)
def _hints() -> dict:
    from ..app.hints import all_browser_hints
    return all_browser_hints()


def setup(hosted: bool = False):
    HOSTED['value'] = hosted
    app.add_static_files('/ngc-static', STATIC)

    @app.get('/ngc/hints.json')
    def hints():
        return JSONResponse(_hints(), headers={'Cache-Control': 'max-age=600'})

    @ui.page('/', title='SpacecraftNGC')
    def home():
        from .home import build
        build(HOSTED['value'])

    @ui.page('/app', title='SpacecraftNGC · workspace')
    def workspace(tour: str | None = None):
        from .session import Session
        from .shell import Shell
        shell = Shell(Session(HOSTED['value']), tour)
        if VERIFY:
            cid = ui.context.client.id
            _SHELLS[cid] = shell
            ui.context.client.on_delete(lambda: _SHELLS.pop(cid, None))

    if VERIFY:
        @app.get('/ngc/verify/{cid}')
        def verify_state(cid: str):
            shell = _SHELLS.get(cid)
            return JSONResponse(_state(shell) if shell else {'error': 'no such tab'})


def _state(shell) -> dict:
    """What a test needs to see behind the page: never used to act."""
    s, m = shell.s, shell.s.ws.m
    r = s.result
    nom = s.nominal
    t = shell.tour
    return {
        'scenario': m.scenario, 'revision': s.ws.revision, 'can_undo': s.ws.can_undo, 'can_redo': s.ws.can_redo,
        'fidelity': m.fidelity, 'duration_s': m.duration_s, 'law': m.control, 'estimator': m.estimator, 'fsw_target': m.fsw_target,
        'rods': len(m.rods), 'wheels': len(m.wheels), 'sensors': [type(x).__name__ for x in m.sensors],
        'solar_faces': list(m.solar_faces), 'faults': sorted(k for k, f in m.faults.items() if f.enabled),
        'mission': m.mission.enabled, 'sma_km': m.orbit.sma_km, 'disturbances': list(m.disturbances),
        'running': s.runs.state.running, 'fraction': s.runs.state.fraction, 'error': s.error,
        'analysis': s.analysis_name, 'result': type(r).__name__ if r is not None else None,
        'result_label': s.result_label, 'replayed': s.replayed, 'recipe': s.result_recipe,
        'samples': int(len(nom.t)) if nom is not None else 0, 'idx': s.idx, 'now_s': s.now_s if nom is not None else 0.0,
        'playing': s.playing, 'page': s.page, 'panel': s.panel, 'learn_open': s.learn_open,
        'theme': s.theme, 'drill_open': s.drill_open, 'drill_grade': s.drill_grade.total if s.drill_grade is not None else None,
        'telemetry_param': s.telemetry_param, 'trend': s.trend_name,
        'tour': t.tour.key if t.active else None, 'tour_step': t.i if t.active else None,
        'learn_topic': shell.learn.topic, 'quiz_i': shell.learn.quiz_i,
        'quiz_score': {k: len(v) for k, v in shell.learn.score.items()},
        'kpis': s.kpis() if r is not None else [],
    }


def serve(port: int = 8080, host: str = '127.0.0.1', hosted: bool = False, show: bool = True):
    setup(hosted)
    ui.run(title='SpacecraftNGC', port=port, host=host, reload=False, show=show, dark=True,
           favicon='🛰️', show_welcome_message=True, reconnect_timeout=30.0)
