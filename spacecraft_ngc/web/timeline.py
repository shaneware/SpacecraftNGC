"""
The shared timeline: one cursor for the 3D view and every time-series chart.

The track under the slider shows what happened when: event diamonds (red faults, blue flight
software, green ground actions), station contacts and eclipses as bands, mission phases as
labels.  Click a diamond to jump to it.
"""

from __future__ import annotations

import html

import numpy as np
from nicegui import ui

from .charts import operations as ops
from .forms import learn, tour

SPEEDS = {1: '1×', 4: '4×', 16: '16×', 64: '64×'}


def _runs(mask: np.ndarray):
    """(start, end) index pairs of the True runs in mask."""
    if not len(mask):
        return []
    m = np.concatenate([[False], mask.astype(bool), [False]])
    d = np.diff(m.astype(int))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1))


class Timeline:
    def __init__(self, session):
        self.s = session
        self._setting = False
        with ui.column().classes('w-full gap-0 q-px-md q-py-xs') as root:
            tour(root, 'timeline')
            with ui.row().classes('w-full items-center no-wrap gap-2'):
                self.play = ui.button(icon='play_arrow', on_click=self.toggle).props(
                    'round dense unelevated color=primary aria-label="Play or pause (Space)"')
                learn(self.play, 'timeline.play')
                self.time = ui.label('—').classes('timeline-time mono')
                with ui.column().classes('flex-1 gap-0'):
                    self.track = ui.element('div').classes('tl-track w-full')
                    learn(self.track, 'timeline.events')
                    self.slider = ui.slider(min=0, max=1, step=1, value=0).props('dense').classes('w-full')
                    learn(self.slider, 'timeline.slider')
                    self.slider.on('update:model-value', self._slid, throttle=0.06)
                self.speed = ui.select(SPEEDS, value=session.speed, on_change=self._speed).props(
                    'dense borderless options-dense').classes('w-16')
                self.total = ui.label('').classes('text-xs faint mono')
        session.on('result', self._result)
        session.on('time', self._time)
        session.on('view', self._view)
        session.on('drill', self._result)
        self._result()

    def toggle(self):
        s = self.s
        if s.result is None or s.drill_open:
            return
        if s.idx >= len(s.t) - 1:
            s.seek_idx(0, user=False)
        s.playing = not s.playing
        s.emit('view')

    def _view(self):
        self.play.props(f'icon={"pause" if self.s.playing else "play_arrow"}')

    def _speed(self, e):
        self.s.speed = int(e.value)

    def _slid(self, e):
        if self._setting:
            return
        v = e.args if not isinstance(e.args, dict) else e.args.get('value', 0)
        try:
            self.s.seek_idx(int(v))
        except (TypeError, ValueError):
            pass

    def _result(self):
        s, r = self.s, self.s.nominal
        self.track.clear()
        enabled = r is not None and len(r.t) > 1 and not s.drill_open
        self.slider.set_enabled(enabled)
        self.play.set_enabled(enabled)
        if not enabled:
            self._setting = True
            self.slider.props('max=1')
            self.slider.value = 0
            self._setting = False
            self.time.set_text('—' if r is None else 'hidden')
            self.total.set_text('drill: truth hidden' if s.drill_open else '')
            return
        n = len(r.t)
        self.slider.props(f'max={n - 1}')
        T = float(r.t[-1]) or 1.0
        pct = lambda t: 100.0 * float(t) / T
        with self.track:
            if len(r.eclipse_hist):
                for a, b in _runs(np.asarray(r.eclipse_hist, bool)):
                    ui.element('div').classes('tl-band').style(
                        f'left:{pct(r.t[a]):.3f}%; width:{max(0.2, pct(r.t[b]) - pct(r.t[a])):.3f}%; '
                        'background: var(--eclipse); opacity:.9').props('title="eclipse"')
            if r.contact_hist:
                c = np.array([bool(x) for x in r.contact_hist])
                for a, b in _runs(c):
                    ui.element('div').classes('tl-band').style(
                        f'left:{pct(r.t[a]):.3f}%; width:{max(0.3, pct(r.t[b]) - pct(r.t[a])):.3f}%; '
                        'background: var(--series-6); opacity:.45; top:9px; height:4px').props(
                        f'title="{html.escape(str(r.contact_hist[a]))} in view"')
            events = [e for e in ops.event_log(r) if e['kind'] != 'nav']
            seen = set()
            for e in events[:300]:
                k = (round(pct(e['t']) * 2), e['kind'])
                if k in seen:
                    continue
                seen.add(k)
                d = ui.element('div').classes(f'tl-event {e["kind"]}').style(f'left:{pct(e["t"]):.3f}%')
                d.props(f'title="{ops.hms(e["t"])}  {html.escape(e["text"])}"')
                d.on('click', lambda t=e['t']: self.s.seek_s(t))
        self.total.set_text(ops.hms(T))
        self._time()

    def _time(self):
        s = self.s
        if s.result is None or s.drill_open:
            return
        self._setting = True
        self.slider.value = s.idx
        self._setting = False
        self.time.set_text(ops.hms(s.now_s))
        ui.run_javascript(f'window.ngc && ngc.cursor({s.now_s / 60.0:.4f})')
