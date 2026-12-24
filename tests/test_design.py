"""
Design tools without simulation: sizing margins, the gain trade's feasibility rule, the
tip-off campaign's draws, and the report's HTML conversion.
"""

import unittest

import numpy as np

from spacecraft_ngc.analysis.gain_design import LIMIT_FRACTION, Candidate, GainTrade
from spacecraft_ngc.analysis.pointing_budget import RATE_REQ_DEG_S, RPE_REQ_DEG
from spacecraft_ngc.analysis.sizing import Sizing, SizingRow, axis_capability
from spacecraft_ngc.analysis.tipoff import CORNERS, tipoff_jobs
from spacecraft_ngc.report import to_html
from spacecraft_ngc.verification import reference_config


class SizingMargins(unittest.TestCase):
    def test_margin_is_capability_over_demand_minus_one(self):
        r = SizingRow('x', 0.02, 0.05, 'N·m·s', '')
        self.assertAlmostEqual(r.margin, 1.5)
        self.assertTrue(r.meets('A') and r.meets('B') and r.meets('C'))
        tight = SizingRow('y', 0.04, 0.05, 'N·m·s', '')           # 25%
        self.assertEqual([tight.meets(p) for p in 'ABC'], [False, False, True])

    def test_the_tightest_row_decides(self):
        s = Sizing((SizingRow('a', 1, 10, '', ''), SizingRow('b', 1, 1.3, '', '')), 'B', '', '')
        self.assertEqual(s.tightest.item, 'b')
        self.assertFalse(s.ok)                                    # 30% < Phase B's 50%

    def test_axis_capability_of_orthogonal_and_skewed_sets(self):
        np.testing.assert_allclose(axis_capability(np.eye(3), np.array([0.05, 0.05, 0.05])), [0.05] * 3)
        # four wheels in a pyramid, 54.7° from each axis: each body axis gets 4 × cos 54.7° of one wheel
        c = 1 / np.sqrt(3)
        A = np.array([[c, -c, -c, c], [c, c, -c, -c], [c, c, c, c]])
        np.testing.assert_allclose(axis_capability(A, np.full(4, 0.05)), [4 * c * 0.05] * 3)


class GainFeasibility(unittest.TestCase):
    def _c(self, **kw):
        base = dict(wn=0.1, zeta=0.7, int_ratio=0.25, gm_db=20, pm_deg=50, margins_ok=True,
                    ape_3s_deg=0.05, control_3s_deg=0.05, rpe_3s_deg=0.5 * RPE_REQ_DEG,
                    rate_3s_deg_s=0.5 * RATE_REQ_DEG_S)
        base.update(kw)
        return Candidate(**base)

    def test_inside_the_limit_fraction_is_feasible(self):
        self.assertTrue(self._c().feasible())

    def test_near_a_limit_is_not(self):
        self.assertFalse(self._c(rpe_3s_deg=0.95 * RPE_REQ_DEG).feasible())
        self.assertFalse(self._c(rate_3s_deg_s=(LIMIT_FRACTION + 0.01) * RATE_REQ_DEG_S).feasible())
        self.assertFalse(self._c(margins_ok=False).feasible())

    def test_best_is_the_most_accurate_feasible(self):
        a, b = self._c(ape_3s_deg=0.04), self._c(ape_3s_deg=0.03, rpe_3s_deg=0.95 * RPE_REQ_DEG)
        c = self._c(ape_3s_deg=0.045)
        self.assertIs(GainTrade((a, b, c), c, 12.0).best, a)

    def test_a_coarse_grid_never_recommends_worse_than_the_current_design(self):
        current = self._c(wn=0.11, zeta=0.5, ape_3s_deg=0.042)
        grid = (self._c(wn=0.07, zeta=0.5, ape_3s_deg=0.056), self._c(wn=0.17, ape_3s_deg=0.038,
                                                                       rpe_3s_deg=0.95 * RPE_REQ_DEG))
        trade = GainTrade(grid, current, 12.0)
        self.assertIs(trade.best, current)
        self.assertTrue(trade.keep_current)
        self.assertIn('Keep the current design', trade.markdown())

    def test_a_grid_point_within_one_percent_is_the_current_design(self):
        current = self._c(wn=0.11, zeta=0.5, ape_3s_deg=0.0421)
        twin = self._c(wn=0.10954, zeta=0.5, ape_3s_deg=0.04209)     # geomspace(0.03, 0.4, 9)[4]
        self.assertTrue(GainTrade((twin,), current, 12.0).keep_current)


class TipOffDraws(unittest.TestCase):
    def test_corners_follow_the_random_draws_and_repeat(self):
        cfg = reference_config()
        jobs = tipoff_jobs(cfg, 5, 5.0, seed=2, corners=True)
        self.assertEqual(len(jobs), 5 + len(CORNERS))
        rates = np.degrees([j[0].omega0 for j in jobs])
        self.assertTrue(np.all(np.abs(rates[:5]) <= 5.0))
        np.testing.assert_allclose(np.abs(rates[5:]), 5.0)
        self.assertEqual({tuple(np.sign(r)) for r in rates[5:]}, {tuple(c) for c in CORNERS})
        again = tipoff_jobs(cfg, 5, 5.0, seed=2, corners=True)
        np.testing.assert_array_equal(jobs[3][0].q0, again[3][0].q0)
        for cfg_, _ in jobs:
            self.assertAlmostEqual(np.linalg.norm(cfg_.q0), 1.0)


class ReportHtml(unittest.TestCase):
    def test_headings_tables_images_and_emphasis(self):
        out = to_html('# Title\n\nSome **bold** and *it*.\n\n| a | b |\n|---|---|\n| 1 | 2 |\n\n![cap](figures/x.png)\n',
                      'T')
        self.assertIn('<h1>Title</h1>', out)
        self.assertIn('<b>bold</b>', out)
        self.assertIn('<i>it</i>', out)
        self.assertIn('<th>a</th>', out)
        self.assertIn('<td>2</td>', out)
        self.assertNotIn('---', out)
        self.assertIn('<img src="figures/x.png" alt="cap">', out)

    def test_text_is_escaped(self):
        self.assertIn('a &lt; b', to_html('a < b\n', 'T'))


if __name__ == '__main__':
    unittest.main()
