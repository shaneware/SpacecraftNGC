"""
The imager model, strip guidance and the pointing budget.

Geometry is checked against the datasheet and hand formulas; the budget's statistics
against synthetic signals whose answer is known; strip guidance by flying the
reference attitude with no error and watching the site cross the detector line.
"""

import unittest
from types import SimpleNamespace

import numpy as np

from spacecraft_ngc.analysis.pointing_budget import Budget, rss, three_sigma
from spacecraft_ngc.catalog import datasheet
from spacecraft_ngc.fsw import guidance as g
from spacecraft_ngc.imaging import (R_EARTH_M, Imager, ground_intercept, ground_speed, max_off_nadir_for_gsd,
                                    off_nadir_geometry)
from spacecraft_ngc.mission import REFERENCE_MISSION
from spacecraft_ngc.physics.orbit import elements_to_eci
from spacecraft_ngc.utils.quaternions import quat_rotate

ALT = 500e3


class ImagerGeometry(unittest.TestCase):
    def setUp(self):
        self.im = Imager.from_datasheet()

    def test_matches_its_datasheet(self):
        d = datasheet(self.im.product)
        self.assertAlmostEqual(self.im.gsd(ALT)[0], d.value('gsd_500km_m'), delta=0.02)
        self.assertAlmostEqual(self.im.swath_m(ALT) / 1e3, d.value('swath_500km_km'), delta=0.05)
        self.assertAlmostEqual(np.degrees(self.im.fov), d.value('fov_deg'), delta=0.01)

    def test_line_time_moves_the_ground_one_pixel(self):
        self.assertAlmostEqual(self.im.line_time_s(ALT) * ground_speed(ALT), self.im.gsd(ALT)[0], places=9)

    def test_off_nadir_grows_cross_track_pixels_more(self):
        slant, inc = off_nadir_geometry(ALT, np.radians(20.0))
        along, cross = self.im.gsd(slant, inc)
        self.assertGreater(slant, ALT)
        self.assertGreater(inc, np.radians(20.0))        # the ground tilts more than the roll
        self.assertAlmostEqual(cross, along / np.cos(inc))

    def test_off_nadir_limit_meets_the_gsd_exactly(self):
        eta = max_off_nadir_for_gsd(self.im, ALT, 5.0)
        self.assertAlmostEqual(self.im.gsd(*off_nadir_geometry(ALT, eta))[1], 5.0, places=6)
        self.assertAlmostEqual(np.degrees(eta), 12.4, delta=0.05)

    def test_smear_is_rate_times_integration_over_ifov(self):
        rate = self.im.ifov / 3 / self.im.integration_s(ALT, 32)
        self.assertAlmostEqual(self.im.smear_px(rate, ALT, 32), 1 / 3)
        self.assertAlmostEqual(np.degrees(rate), 0.0084, delta=1e-4)        # ADCS-015

    def test_ground_intercept(self):
        r = np.array([R_EARTH_M + ALT, 0.0, 0.0])
        np.testing.assert_allclose(ground_intercept(r, np.array([-1.0, 0, 0])), [R_EARTH_M, 0, 0], atol=1e-6)
        u = np.array([-np.cos(0.1), np.sin(0.1), 0.0])
        p = ground_intercept(r, u)
        self.assertAlmostEqual(np.linalg.norm(p), R_EARTH_M, places=3)
        self.assertAlmostEqual(np.linalg.norm(p - r), off_nadir_geometry(ALT, 0.1)[0], places=3)
        self.assertTrue(np.isnan(ground_intercept(r, np.array([0.0, 1.0, 0.0]))).all())   # misses


class StripGuidance(unittest.TestCase):
    def test_site_crosses_the_detector_line_at_the_roll(self):
        """Hold the strip attitude exactly; the site must pass through the boresight."""
        L = SimpleNamespace(payload=np.array([0.0, 0.0, -1.0]), track=np.array([1.0, 0.0, 0.0]))   # strip() reads only these
        r0, v0 = elements_to_eci(REFERENCE_MISSION.orbit)
        epoch, t_mid = REFERENCE_MISSION.epoch_jd, 300.0
        r_mid, v_mid = g.predict(r0, v0, t_mid)
        n, _, c = g._strip_axes(r_mid, v_mid)
        p = ground_intercept(r_mid, np.cos(0.15) * n + np.sin(0.15) * c)
        lat = np.arcsin(p[2] / np.linalg.norm(p))
        lon = np.arctan2(p[1], p[0]) - g.gmst_rad(epoch + t_mid / 86400.0)
        roll = g.strip_roll(r_mid, v_mid, g.site_eci(lat, lon, 0.0, t_mid, epoch))
        self.assertAlmostEqual(roll, 0.15, places=9)
        misses = []
        for t in np.arange(t_mid - 60.0, t_mid + 61.0, 1.0):
            r, v = g.predict(r0, v0, t)
            q = g.strip(L, r, v, roll, 1.0)
            b = quat_rotate(q, L.payload)
            los = g.site_eci(lat, lon, 0.0, t, epoch) - r
            misses.append((t, np.linalg.norm(np.cross(b, los / np.linalg.norm(los)))))
        t_best, m = min(misses, key=lambda x: x[1])
        self.assertAlmostEqual(t_best, t_mid)
        self.assertLess(m, 1e-6)                   # the site is on the boresight as it crosses
        # A push-broom sweeps: a minute earlier the site is ~420 km ahead, far off the boresight.
        # (Staring at the site, the old law, would keep it on the boresight throughout.)
        self.assertGreater(misses[0][1], 0.5)


def _budget(ape, dt=1.0):
    n = len(ape)
    z = np.zeros(n)
    return Budget(Imager.from_datasheet(), 32, dt, np.arange(n) * dt, np.asarray(ape, float), np.zeros((n, 2)),
                  np.zeros((n, 2)), z, z + ALT, z + ALT, z, np.zeros((n, 2)), z)


class BudgetStatistics(unittest.TestCase):
    def test_rss(self):
        self.assertAlmostEqual(rss([3.0, 4.0]), 5.0)

    def test_three_sigma_of_a_gaussian(self):
        x = np.random.default_rng(0).normal(0.0, 1.0, 200_000)
        self.assertAlmostEqual(three_sigma(x), 3.0, delta=0.05)

    def test_rpe_removes_a_constant_and_a_slow_drift(self):
        t = np.arange(600.0)
        const = np.column_stack([np.full(600, 1e-3), np.zeros(600)])
        self.assertAlmostEqual(_budget(const).rpe_3s_deg(10.0), 0.0)
        # A ramp at rate k: APE − its centred mean is zero for a straight line
        ramp = np.column_stack([1e-6 * t, np.zeros(600)])
        self.assertAlmostEqual(_budget(ramp).rpe_3s_deg(10.0), 0.0, places=12)

    def test_rpe_keeps_fast_wander(self):
        """A sine much faster than the window: RPE ≈ its amplitude; much slower: ≈ 0."""
        t = np.arange(2000.0)
        fast = np.column_stack([1e-4 * np.sin(2 * np.pi * t / 2.5), np.zeros(2000)])
        slow = np.column_stack([1e-4 * np.sin(2 * np.pi * t / 2000.0), np.zeros(2000)])
        self.assertAlmostEqual(_budget(fast).rpe_3s_deg(10.0), np.degrees(1e-4), delta=0.15 * np.degrees(1e-4))
        self.assertLess(_budget(slow).rpe_3s_deg(10.0), 0.01 * np.degrees(1e-4))


class FlownStrip(unittest.TestCase):
    """One strip through the flight software: the budget's parts must add up."""

    @classmethod
    def setUpClass(cls):
        from spacecraft_ngc.verification import _imaging_budget
        cls.b, cls.limit = _imaging_budget()

    def test_ape_is_control_minus_knowledge(self):
        np.testing.assert_allclose(self.b.ape, self.b.control - self.b.ake, atol=1e-6)

    def test_strip_is_imaged_at_the_commanded_roll(self):
        self.assertAlmostEqual(np.degrees(np.mean(self.b.incidence)), 12.9, delta=0.1)
        self.assertLess(self.b.gsd_worst_m, 5.0)

    def test_site_is_found_and_the_miss_is_the_pointing_error(self):
        self.assertTrue(np.isfinite(self.b.miss_m))
        self.assertLess(self.b.miss_m, np.mean(self.b.slant_m) * np.radians(self.b.ape_3s_deg))


if __name__ == '__main__':
    unittest.main()
