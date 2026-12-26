"""
Runs a guided tour (app/tours.py) on the real page: opens what each step needs, puts the
coach mark on its target, does the step on "Do it for me", and moves on by itself when the
user does the step instead.
"""

from __future__ import annotations

import json

from nicegui import ui

from ..app.tours import TOURS_BY_KEY


class TourRunner:
    def __init__(self, session, shell):
        self.s = session
        self.shell = shell
        self.tour = None
        self.i = 0
        self._advancing = False
        self._last_spec = None
        self._entry_rev = 0
        ui.on('ngc_tour', self._event)
        ui.timer(0.4, self._poll)
        session.on('result', self._refresh)

    @property
    def active(self) -> bool:
        return self.tour is not None

    @property
    def step(self):
        return self.tour.steps[self.i] if self.tour else None

    def pending_recipe(self) -> str | None:
        """The recipe this step runs, if the step is waiting for a run (so Run does the tour's run)."""
        st = self.step
        if st is None or not st.wait or st.wait[0] != 'result' or self.done(st.wait):
            return None
        return st.wait[1]

    # --- control --------------------------------------------------------------------------

    def start(self, key: str):
        self.tour = TOURS_BY_KEY[key]
        self.i = 0
        self.s.results = {}
        self.s.result_recipe = None
        self._enter()

    def exit(self):
        self.tour = None
        self._last_spec = None
        ui.run_javascript('ngc.spotlightOff()')

    def go(self, i: int):
        if not self.tour:
            return
        if i >= len(self.tour.steps):
            name = self.tour.title
            self.exit()
            ui.notify(f'Tour complete: {name}.  Everything stays as the tour left it, so explore.', type='positive')
            return
        self.i = max(0, i)
        self._enter()

    def _enter(self):
        st = self.step
        self.s.seeked = False
        self._entry_rev = self.s.ws.revision
        for action in st.enter:
            self.shell.act(action)
        self._show()

    def _event(self, e):
        a = (e.args or {}).get('action')
        if not self.tour:
            return
        if a == 'next':
            self.go(self.i + 1)
        elif a == 'back':
            self.go(self.i - 1)
        elif a == 'exit':
            self.exit()
        elif a == 'do':
            for action in self.step.do:
                self.shell.act(action, tour_recipes=self.tour.recipes)
            self._show()

    # --- conditions -------------------------------------------------------------------------

    def done(self, wait) -> bool:
        s = self.s
        kind = wait[0]
        if kind == 'scenario':             # loaded during this step, not merely already there
            return s.ws.m.scenario == wait[1] and s.ws.revision > self._entry_rev
        if kind == 'result':
            return s.result is not None and s.result_recipe == wait[1]
        if kind == 'panel':
            return s.panel == wait[1]
        if kind == 'page':
            return s.page == wait[1]
        if kind == 'seeked':
            return s.seeked
        if kind == 'learn':
            return s.learn_open
        if kind == 'graded':
            return s.drill_grade is not None
        return True

    def _poll(self):
        if not self.tour:
            return
        st = self.step
        if st.wait and self.done(st.wait) and not self._advancing:
            if st.wait[0] in ('result', 'graded', 'scenario'):
                self._advancing = True
                ui.timer(0.7, self._auto_next, once=True)
            else:
                self._show()               # e.g. the Next button appears once the user has seeked
        elif self.s.runs.state.running:
            self._show()

    def _auto_next(self):
        self._advancing = False
        if self.tour and self.step.wait and self.done(self.step.wait):
            self.go(self.i + 1)

    def _refresh(self):
        if self.tour:
            self._show()

    # --- the coach mark ---------------------------------------------------------------------

    def _show(self):
        st, t = self.step, self.tour
        if st is None:
            return
        satisfied = not st.wait or self.done(st.wait)
        run = self.s.runs.state
        waiting = ''
        if run.running:
            left = run.remaining()
            waiting = f'Flying it live: {run.fraction * 100:.0f}%' + (f', about {left:.0f} s left' if left else '')
        last = self.i == len(t.steps) - 1
        spec = dict(selector=st.target, chapter=st.chapter, title=t.text(st.title, self.s.results),
                    body=t.text(st.body, self.s.results), demonstrates=t.text(st.demonstrates, self.s.results),
                    step=self.i, total=len(t.steps), canBack=self.i > 0,
                    doLabel=st.do_label if st.do and not (st.wait and self.done(st.wait)) else '',
                    nextLabel=('Finish tour' if last else 'Next') if satisfied or not st.do else '',
                    waiting=waiting)
        if spec == self._last_spec:
            return
        self._last_spec = spec
        ui.run_javascript(f'ngc.spotlight({json.dumps(spec)})')
