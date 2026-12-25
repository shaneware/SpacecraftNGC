"""Anomaly drills: drawing a drill, grading a diagnosis, and a quiet drill that stays quiet."""

import unittest

import numpy as np

from spacecraft_ngc.analysis.drill import AnomalyDrillAnalysis
from spacecraft_ngc.faults import FAULT_TYPES
from spacecraft_ngc.fsw.messages import FswEvent
from spacecraft_ngc.ops import drills
from spacecraft_ngc.simulation import SimConfig

DURATION = 3 * 5677.0


class DrawingDrills(unittest.TestCase):
    def test_the_number_fixes_the_drill(self):
        a, b = (drills.make(4321, 'Any fault', DURATION, 3, 3) for _ in range(2))
        self.assertEqual(a, b)
        self.assertNotEqual(drills.make(4322, 'Any fault', DURATION, 3, 3).fault, a.fault)

    def test_every_fault_can_be_drawn_and_named(self):
        seen = {}
        for n in range(400):
            d = drills.make(n, 'Any fault', DURATION, 3, 3)
            seen[d.fault.key] = d
            self.assertIn(d.unit, drills.unit_choices(3, 3))
            self.assertTrue(0.15 * DURATION <= d.onset_s <= 0.55 * DURATION)
        self.assertEqual(set(seen), {f.key for f in FAULT_TYPES})

    def test_quiet_faults_stay_below_the_wheel_limit(self):
        for n in range(200):
            d = drills.make(n, 'Quiet faults only', DURATION, 3, 3, wheel_tol_Nm=5e-5)
            self.assertIn(d.fault.key, ('wheel_friction', 'gyro_bias_jump'))
            if d.fault.key == 'wheel_friction':
                end = d.fault.growth_Nm_per_h * (DURATION - d.onset_s) / 3600.0
                self.assertLess(end, 0.9 * 5e-5)


class Grading(unittest.TestCase):
    def setUp(self):
        self.d = next(drills.make(n, 'Any fault', DURATION, 3, 3) for n in range(100)
                      if drills.make(n, 'Any fault', DURATION, 3, 3).fault.key == 'star_latchup')

    def score(self, unit, key, onset):
        return drills.grade(self.d, drills.Answer(unit, key, onset))

    def test_a_right_answer_scores_full_marks(self):
        g = self.score(drills.STAR, 'star_latchup', self.d.onset_s + 30)
        self.assertEqual(g.total, 100)

    def test_the_right_kind_on_the_right_unit_earns_part_of_the_fault_points(self):
        g = self.score(drills.STAR, 'star_tracker_loss', self.d.onset_s)
        self.assertEqual((g.unit_points, g.fault_points), (drills.UNIT_POINTS, drills.KIND_POINTS))
        g = self.score(drills.GYRO, 'star_tracker_loss', self.d.onset_s)
        self.assertEqual(g.fault_points, 0)

    def test_onset_points_fall_off_with_the_error(self):
        pts = [self.score(drills.STAR, 'star_latchup', self.d.onset_s + e).onset_points
               for e in (0, 60, 930, 1800, 4000)]
        self.assertEqual(pts, [30, 30, 15, 0, 0])
        self.assertEqual(self.score(drills.STAR, 'star_latchup', np.nan).onset_points, 0)

    def test_the_debrief_names_the_truth_and_the_signature(self):
        text = '\n'.join(self.score(drills.GYRO, 'gyro_failure', np.nan).debrief)
        self.assertIn('star tracker', text)
        self.assertIn(drills.SIGNATURES['star_latchup'], text)
        self.assertIn(drills.RESPONSES['star_latchup'], text)

    def test_times_parse_as_the_logs_and_axes_print_them(self):
        self.assertEqual(drills.parse_time('1:25:45'), 5145.0)
        self.assertEqual(drills.parse_time('85.75'), 5145.0)
        self.assertTrue(np.isnan(drills.parse_time(' ')))
        with self.assertRaises(ValueError):
            drills.parse_time('25:45')


class AQuietDrill(unittest.TestCase):
    def test_wheel_friction_trips_nothing_and_shows_in_the_drag_telemetry(self):
        n = next(n for n in range(100)
                 if drills.make(n, 'Quiet faults only', 5677.0, 3, 3).fault.key == 'wheel_friction')
        res = AnomalyDrillAnalysis(difficulty='Quiet faults only', orbits=1.0, number=n).run(
            SimConfig(), lambda f, s: None)
        d, r = res.drill, res.nominal
        self.assertGreater(r.t[-1], d.duration_s - 10.0)       # routine operations to the end
        faults = [e for e in r.archive.events.values() if e.kind == FswEvent.FAULT]
        self.assertEqual(faults, [])
        drag = np.abs(r.wheel_drag_hist[:, d.fault.wheel - 1])
        before, after = drag[r.t < d.onset_s], drag[r.t > d.duration_s - 60]
        self.assertLess(before.max(), 2e-6)
        self.assertGreater(after.mean(), 1e-5)


if __name__ == '__main__':
    unittest.main()
