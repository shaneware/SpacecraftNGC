"""
The web GUI's model layer and its promises: the workspace builds the same runs as the
scenarios, every chart and control has a hint that leads to a real lesson, every tour step
points at something that exists, runs stream progress and can be cancelled, and recordings
round-trip.  (The pages themselves are driven by the verify skill's Playwright journeys.)

  python -m unittest tests.test_web
"""

import re
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from spacecraft_ngc.app import hints, recordings
from spacecraft_ngc.app.evidence import evidence
from spacecraft_ngc.app.runner import RunManager
from spacecraft_ngc.app.tours import TOURS, all_recipes
from spacecraft_ngc.app.workspace import Workspace
from spacecraft_ngc.education.content import TOPICS
from spacecraft_ngc.scenarios import SCENARIOS
from spacecraft_ngc.simulation import SimConfig

WEB = Path(__file__).resolve().parents[1] / 'spacecraft_ngc' / 'web'
ACTIONS = {'scenario', 'panel', 'page', 'run', 'seek', 'play', 'learn', 'close_learn', 'telemetry', 'trend',
           'drill_answer', 'drill_submit'}
CONDITIONS = {'scenario', 'result', 'panel', 'page', 'seeked', 'learn', 'graded'}


def _quick_result(duration_s=600.0):
    ws = Workspace()
    ws.apply_scenario('Star tracker outages with an MEKF')
    ws.set('fidelity', 'Quick')
    ws.set('duration_s', duration_s)
    return ws.analysis('SingleRun').run(ws.config(), lambda f, s=None: None)


def _source_literals(pattern: str) -> set:
    out = set()
    for p in WEB.rglob('*.py'):
        out |= set(re.findall(pattern, p.read_text(encoding='utf-8')))
    return out


class TestWorkspace(unittest.TestCase):

    def test_scenarios_build_the_same_run(self):
        for name, scn in SCENARIOS.items():
            ws = Workspace()
            ws.apply_scenario(name)
            a, b = ws.config(), scn.to_config(SimConfig())
            with self.subTest(scenario=name):
                self.assertEqual(type(a.control), type(b.control))
                self.assertEqual(type(a.estimator), type(b.estimator))
                self.assertEqual(a.fidelity.name, b.fidelity.name)
                self.assertEqual(a.duration_s, b.duration_s)
                self.assertEqual(len(a.wheels.wheels), len(b.wheels.wheels))
                self.assertEqual([type(s) for s in a.sensors], [type(s) for s in b.sensors])
                self.assertEqual(sorted(f.key for f in a.faults), sorted(f.key for f in b.faults))
                np.testing.assert_allclose(a.omega0, b.omega0)

    def test_undo_redo(self):
        ws = Workspace()
        before = ws.m.orbit.sma_km
        ws.set('orbit.sma_km', 7000.0)
        ws.add_rod('+Y')
        self.assertEqual(ws.m.orbit.sma_km, 7000.0)
        ws.undo()
        ws.undo()
        self.assertEqual(ws.m.orbit.sma_km, before)
        ws.redo()
        self.assertEqual(ws.m.orbit.sma_km, 7000.0)
        self.assertFalse(ws.can_redo is False and ws.can_undo is False)

    def test_failed_edit_changes_nothing(self):
        ws = Workspace()
        n = len(ws.m.rods)
        with self.assertRaises(RuntimeError):
            with ws.edit('rods'):
                ws.m.rods.clear()
                raise RuntimeError('boom')
        self.assertEqual(len(ws.m.rods), n)
        self.assertFalse(ws.can_undo)

    def test_problems_block_a_run(self):
        ws = Workspace()
        ws.m.rods.clear()
        ws.m.wheels.clear()
        self.assertTrue(ws.problems())
        with self.assertRaises(ValueError):
            ws.config()


class TestHints(unittest.TestCase):

    def test_written_hints_point_at_real_lessons(self):
        for key, h in hints.HINTS.items():
            with self.subTest(key=key):
                self.assertTrue(h.title and h.text)
                if h.topic:
                    self.assertIn(h.topic, TOPICS)
                if h.section:
                    self.assertTrue(any(s['heading'].startswith(h.section) for s in TOPICS[h.topic]['sections']),
                                    f'no section starting "{h.section}" in {h.topic}')

    def test_every_key_the_pages_use_resolves(self):
        # The key is learn()'s last argument; the element before it may itself be a call with commas.
        keys = _source_literals(r"learn\(.*?,\s*'([a-z_]+\.[A-Za-z_.]+)'\)")
        keys |= {f'page.{k}' for k in _source_literals(r"Page\('([a-z_]+)'")}
        keys |= {f'panel.{k}' for k in ('bus', 'actuators', 'sensors', 'control', 'orbit', 'mission', 'faults',
                                       'analyses')}
        self.assertGreater(len(keys), 60)
        for key in sorted(keys):
            with self.subTest(key=key):
                self.assertIsNotNone(hints.hint(key), key)

    def test_every_chart_has_a_hint(self):
        from spacecraft_ngc.web.charts import PAGES
        ar = _quick_result()
        for page in PAGES:
            if page.build is None or not page.has(ar):
                continue
            for c in page.build(ar, 'dark'):
                with self.subTest(chart=c.key):
                    self.assertIsNotNone(hints.hint(c.learn or c.key))

    def test_parameter_fields_get_hints(self):
        b = hints.all_browser_hints()
        self.assertIn('field.BdotDetumble.gain', b)
        self.assertGreater(len(b), 400)
        for key, h in b.items():
            self.assertTrue(h['topic'] == '' or h['topic'] in TOPICS, key)


class TestTours(unittest.TestCase):

    def test_steps_are_well_formed(self):
        tour_names = _source_literals(r"tour\([^,]+,\s*'([a-z_.-]+)'\)")
        tour_names |= {f'rail-{k}' for k in ('bus', 'actuators', 'sensors', 'control', 'orbit', 'mission', 'faults',
                                             'analyses')}
        chart_keys = set(hints.HINTS)
        for t in TOURS:
            self.assertGreaterEqual(len(t.steps), 10, t.key)
            self.assertTrue(t.steps[-1].title.startswith('What this tour'), t.key)
            for i, st in enumerate(t.steps):
                with self.subTest(tour=t.key, step=i):
                    for a in st.enter + st.do:
                        self.assertIn(a[0], ACTIONS)
                        if a[0] == 'scenario':
                            self.assertIn(a[1], SCENARIOS)
                        if a[0] == 'run':
                            self.assertIn(a[1], t.recipes)
                        if a[0] == 'learn':
                            self.assertIn(a[1], TOPICS)
                    if st.wait:
                        self.assertIn(st.wait[0], CONDITIONS)
                        if st.wait[0] == 'result':
                            self.assertIn(st.wait[1], t.recipes)
                    m = re.fullmatch(r'(?:#charts-root )?\[data-(tour|learn)="([^"]+)"\]', st.target) if st.target else None
                    if st.target:
                        self.assertIsNotNone(m, st.target)
                        if m.group(1) == 'tour':
                            self.assertIn(m.group(2), tour_names | {'panel'})
                        else:
                            self.assertIn(m.group(2), chart_keys)

    def test_run_steps_do_not_quote_their_own_numbers(self):
        # A step that waits for a result moves on by itself once the result arrives, so any number it
        # quoted would never be read.  Quote results on the step after.
        for t in TOURS:
            for i, st in enumerate(t.steps):
                if st.wait and st.wait[0] == 'result':
                    with self.subTest(tour=t.key, step=i):
                        self.assertFalse(re.findall(r'\{\w+\}', st.title + st.body + (st.demonstrates or '')),
                                         st.title)

    def test_recipes_configure(self):
        for r in all_recipes():
            with self.subTest(recipe=r.key):
                ws = r.workspace()
                ws.config()
                self.assertEqual(ws.m.scenario, r.scenario)
                ws.analysis(r.analysis)

    def test_facts_tolerate_missing_runs(self):
        for t in TOURS:
            for st in t.steps:
                self.assertIsInstance(t.text(st.body, {}), str)


class TestRecordings(unittest.TestCase):

    def test_round_trip_and_replacement(self):
        with tempfile.TemporaryDirectory() as d:
            old = recordings.DIRECTORY
            recordings.DIRECTORY = Path(d)
            try:
                r = recordings.Recipe('demo', 'Post-deployment tumble (B-dot)')
                self.assertIsNone(recordings.load(r))
                (Path(d) / 'demo-oldbuild.pkl.gz').write_bytes(b'stale')
                recordings.save(r, {'answer': 42})
                self.assertEqual(recordings.load(r), {'answer': 42})
                self.assertEqual([p.name for p in Path(d).iterdir()], [r.path.name])
            finally:
                recordings.DIRECTORY = old

    def test_fingerprint_is_stable(self):
        self.assertEqual(recordings.code_fingerprint(), recordings.code_fingerprint())
        self.assertEqual(len(recordings.code_fingerprint()), 12)


class TestRunner(unittest.TestCase):

    def _wait(self, rm, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            status = rm.poll()
            if status:
                return status
            time.sleep(0.2)
        return None

    def test_run_streams_and_returns(self):
        ws = Workspace()
        ws.set('fidelity', 'Quick')
        ws.set('duration_s', 300.0)
        rm = RunManager()
        rm.start(ws.analysis('SingleRun'), ws.config(), 'running')
        self.assertTrue(rm.state.running)
        status = self._wait(rm, 240)
        self.assertEqual(status, 'done', rm.state.error)
        self.assertGreater(len(rm.state.result.nominal.t), 10)

    def test_cancel_stops_the_worker(self):
        ws = Workspace()
        ws.set('fidelity', 'Quick')
        rm = RunManager()
        rm.start(ws.analysis('MonteCarlo'), ws.config(), 'running')
        time.sleep(3.0)
        proc = rm._proc
        rm.cancel()
        self.assertFalse(rm.state.running)
        self.assertFalse(proc.is_alive())


class TestHostedLimits(unittest.TestCase):

    def test_hosted_session_caps_campaigns_and_hides_cpp(self):
        from spacecraft_ngc.web.session import Session
        s = Session(hosted=True)
        self.assertNotIn('cpp', s.fsw_targets())
        capped = s._capped(s.ws.analysis('MonteCarlo').__class__(n_runs=500, max_workers=0))
        self.assertLessEqual(capped.n_runs, 20)
        self.assertLessEqual(capped.max_workers, 2)
        self.assertIn('cpp', Session(hosted=False).fsw_targets())


class TestEvidence(unittest.TestCase):

    def test_counts(self):
        e = evidence()
        self.assertEqual(len(e.rows), 33)
        self.assertGreater(e.unit_tests, 200)
        self.assertGreater(e.cpp_tests, 50)
        self.assertGreater(e.b2b_cases, 20)


if __name__ == '__main__':
    unittest.main()
