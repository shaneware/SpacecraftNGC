"""
Campaigns: process workers give the same answers as one process, a campaign repeats
from its seed, and the ensemble NEES band is the χ² band of the mean.
"""

import unittest

import numpy as np
from scipy.stats import chi2

from spacecraft_ngc.analysis.monte_carlo import MCResult, MonteCarlo, run_campaign
from spacecraft_ngc.analysis.campaign import RunRecord, child_seeds
from spacecraft_ngc.control.laws import BdotDetumble
from spacecraft_ngc.verification import reference_config


def _short():
    return reference_config(control=BdotDetumble(), duration_s=120.0, dt_out=10.0)


class Workers(unittest.TestCase):
    def test_processes_match_one_process_run_for_run(self):
        mc = MonteCarlo(n_runs=4, seed=5, max_workers=1)
        serial = run_campaign(_short(), mc)
        parallel = run_campaign(_short(), MonteCarlo(n_runs=4, seed=5, max_workers=4))
        for a, b in zip(serial.runs, parallel.runs):
            np.testing.assert_array_equal(a.omega, b.omega)
            np.testing.assert_array_equal(a.knowledge, b.knowledge)

    def test_runs_differ_and_the_seed_repeats_them(self):
        a = run_campaign(_short(), MonteCarlo(n_runs=2, seed=9, max_workers=1))
        b = run_campaign(_short(), MonteCarlo(n_runs=2, seed=9, max_workers=1))
        self.assertFalse(np.array_equal(a.runs[0].omega, a.runs[1].omega))
        np.testing.assert_array_equal(a.runs[1].omega, b.runs[1].omega)

    def test_adding_runs_keeps_the_earlier_ones(self):
        """SeedSequence.spawn: child i does not depend on how many children there are."""
        self.assertEqual(child_seeds(3, 2)[1].entropy, child_seeds(3, 10)[1].entropy)
        self.assertEqual(child_seeds(3, 2)[1].spawn_key, child_seeds(3, 10)[1].spawn_key)


class EnsembleNees(unittest.TestCase):
    def _records(self, nees):
        n = nees.shape[1]
        z = np.zeros(n)
        return MCResult([RunRecord({}, np.arange(n, dtype=float), z, z, z, z, z, row) for row in nees])

    def test_band_is_chi2_of_3n_over_n(self):
        rng = np.random.default_rng(0)
        N = 20
        e = self._records(rng.chisquare(3, (N, 4000))).ensemble_nees()
        self.assertAlmostEqual(e.lo[0], chi2.ppf(0.025, 3 * N) / N)
        self.assertAlmostEqual(e.hi[0], chi2.ppf(0.975, 3 * N) / N)
        self.assertAlmostEqual(e.mean, 3.0, delta=0.05)
        self.assertAlmostEqual(e.in_band, 0.95, delta=0.015)       # a consistent filter: 95% inside

    def test_an_overconfident_filter_leaves_the_band(self):
        rng = np.random.default_rng(1)
        e = self._records(2.0 * rng.chisquare(3, (20, 2000))).ensemble_nees()   # P half the true error variance
        self.assertLess(e.in_band, 0.05)

    def test_runs_without_a_covariance_are_left_out(self):
        nees = np.full((3, 5), np.nan)
        nees[0] = 3.0
        e = self._records(nees).ensemble_nees()
        self.assertEqual(e.n_runs, 1)
        self.assertAlmostEqual(e.mean, 3.0)


if __name__ == '__main__':
    unittest.main()
