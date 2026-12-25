"""Onboard navigation: the GNSS receiver model and the flight software's orbit filter."""
import unittest
from dataclasses import replace

import numpy as np

from spacecraft_ngc.fsw import guidance as g
from spacecraft_ngc.fsw.messages import FswEvent, KnowledgeSource as Src, SensorFrame
from spacecraft_ngc.fsw.navigation import Navigator, fix_to_eci
from spacecraft_ngc.fsw.uplink import fsw_params
from spacecraft_ngc.physics.orbit import elements_to_eci
from spacecraft_ngc.sensors import GnssReceiver, Mount, Truth
from spacecraft_ngc.sensors.gnss import eci_to_ecef
from spacecraft_ngc.utils.frames import gmst_rad
from spacecraft_ngc.verification import flight_config

LATENCY = 0.1


class Orbit:
    """An exact orbit (gravity + J2, the navigator's own model) and fixes of it."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.r, self.v = elements_to_eci(cfg.orbital_elements)
        self.t = 0.0

    def advance(self, dt):
        self.r, self.v = g.predict(self.r, self.v, dt)
        self.t += dt

    def frame(self, offset=np.zeros(3), latency=LATENCY, tag_latency=True) -> SensorFrame:
        r_fix, v_fix = g.predict(self.r, self.v, -latency)
        th = gmst_rad(self.cfg.epoch_jd + (self.t - latency) / 86400.0)
        r_e, v_e = eci_to_ecef(r_fix, v_fix, th)
        return SensorFrame(t=self.t, gnss_valid=True, gnss_fresh=True, gnss_sats=12, gnss_pdop=1.5,
                           gnss_t=self.t - latency if tag_latency else self.t, gnss_r=r_e + offset, gnss_v=v_e)


def converged(seconds=300):
    cfg = flight_config()
    nav, orbit = Navigator(fsw_params(cfg)), Orbit(cfg)
    for _ in range(seconds):
        orbit.advance(1.0)
        sol = nav.step(orbit.frame())
    return nav, orbit, sol


class Frames(unittest.TestCase):
    def test_earth_fixed_and_back(self):
        r, v = elements_to_eci(flight_config().orbital_elements)
        th = gmst_rad(2461406.5 + 1234.5 / 86400.0)
        r_e, v_e = eci_to_ecef(r, v, th)
        r2, v2 = fix_to_eci(r_e, v_e, 1234.5, 2461406.5)
        np.testing.assert_allclose(r2, r, atol=1e-6)
        np.testing.assert_allclose(v2, v, atol=1e-9)
        # The Earth-fixed velocity lacks the ground's own motion: ω × r is about 0.5 km/s
        self.assertGreater(abs(np.linalg.norm(v) - np.linalg.norm(v_e)), 50.0)


class Filter(unittest.TestCase):
    def test_converges_from_the_uploaded_state_vector(self):
        nav, orbit, sol = converged()
        self.assertEqual(sol.source, Src.NAV_GNSS)
        self.assertLess(np.linalg.norm(sol.r - orbit.r), 0.5)     # noise-free fixes: the prior's 700 m is gone
        self.assertLess(np.linalg.norm(sol.v - orbit.v), 1e-3)

    def test_latency_matters(self):
        # A fix tagged as current when it is 0.1 s old is 760 m behind: the filter must carry it forward
        cfg = flight_config()
        nav, orbit = Navigator(fsw_params(cfg)), Orbit(cfg)
        for _ in range(300):
            orbit.advance(1.0)
            sol = nav.step(orbit.frame(tag_latency=False))
        self.assertGreater(np.linalg.norm(sol.r - orbit.r), 500.0)

    def test_gate_rejects_a_bad_fix_then_restarts_on_persistent_ones(self):
        nav, orbit, sol = converged()
        bad = np.array([500.0, 0.0, 0.0])
        orbit.advance(1.0)
        sol = nav.step(orbit.frame(offset=bad))
        self.assertEqual(sol.rejected, 1)
        self.assertIn(FswEvent.NAV_FIX_REJECTED, [e[0] for e in nav.events])
        self.assertLess(np.linalg.norm(sol.r - orbit.r), 1.0)      # the bad fix was not used
        events = []
        for _ in range(int(fsw_params(flight_config()).nav_reset_fixes) - 1):
            orbit.advance(1.0)
            sol = nav.step(orbit.frame(offset=bad))
            events += [e[0] for e in nav.events]
        self.assertIn(FswEvent.NAV_RESET, events)
        self.assertGreater(np.linalg.norm(sol.r - orbit.r), 400.0)   # it now believes the receiver

    def test_propagates_through_an_outage_and_says_so(self):
        nav, orbit, sol = converged()
        sigma0 = sol.sigma[0]
        for k in range(600):
            orbit.advance(1.0)
            sol = nav.step(SensorFrame(t=orbit.t))
            if k == 15:
                self.assertEqual(sol.source, Src.NAV_PROPAGATED)
        self.assertGreater(sol.sigma[0], sigma0)                     # the covariance grows
        self.assertLess(np.linalg.norm(sol.r - orbit.r), 5.0)        # gravity + J2 carry it 10 minutes
        self.assertAlmostEqual(sol.fix_age, 600.0, delta=1.0)

    def test_truth_navigation_reads_the_truth(self):
        cfg = replace(flight_config(), navigation=replace(flight_config().navigation, kind='truth'))
        r = np.array([7e6, 1.0, 2.0])
        sol = Navigator(fsw_params(cfg)).step(SensorFrame(t=5.0, sim_truth_r=r))
        np.testing.assert_array_equal(sol.r, r)
        self.assertEqual(sol.source, Src.TRUTH)


class Receiver(unittest.TestCase):
    def setUp(self):
        self.rx = GnssReceiver.from_datasheet('NovAtel OEM719 (space-licensed firmware)', Mount(boresight=(0, 0, 1)))

    def truth(self, t, q=(0.0, 0.0, 0.0, 1.0)):
        r, v = np.array([7e6, 0.0, 0.0]), np.array([0.0, 7.5e3, 0.0])
        z = np.zeros(3)
        return Truth(t, r, v, np.array(q), z, z, z, z, False, z, earth_angle=0.3)

    def test_satellites_in_view_follow_the_antenna(self):
        self.assertEqual(self.rx.satellites(0.0), 12)
        self.assertEqual(self.rx.satellites(np.pi / 2), 6)
        self.assertEqual(self.rx.satellites(np.pi), 0)

    def test_no_fix_facing_the_earth(self):
        # antenna +Z; turn +Z onto −X (toward the Earth at r = +X): a quarter turn about +Y the other way
        q = np.array([0.0, -np.sin(np.pi / 4), 0.0, np.cos(np.pi / 4)])
        reading = self.rx.start(np.random.default_rng(0), True).measure(self.truth(0.0, q), 1.0)
        self.assertFalse(reading.valid)

    def test_cold_start_waits_for_the_first_fix(self):
        run = replace(self.rx, cold_start=True).start(np.random.default_rng(0), True)
        q = np.array([0.0, np.sin(np.pi / 4), 0.0, np.cos(np.pi / 4)])     # antenna at zenith (+X)
        self.assertFalse(run.measure(self.truth(30.0, q), 1.0).valid)
        self.assertTrue(run.measure(self.truth(35.0, q), 1.0).valid)

    def test_fix_is_earth_fixed_and_of_the_latency_ago(self):
        q = np.array([0.0, np.sin(np.pi / 4), 0.0, np.cos(np.pi / 4)])
        quiet = replace(self.rx, white_sigma_m=0.0, velocity_sigma_mps=0.0)
        reading = quiet.start(np.random.default_rng(0), False).measure(self.truth(100.0, q), 1.0)
        self.assertAlmostEqual(reading.values['t'], 100.0 - quiet.latency_s)
        r_e, v_e = reading.values['r'], reading.values['v']
        self.assertAlmostEqual(np.linalg.norm(r_e), 7e6, delta=1.0)          # a turn keeps the length
        self.assertGreater(abs(r_e[1]), 1e6)                                 # but not the direction
        # Relative to the ground: the Earth's 7e6 × 7.29e-5 = 510 m/s is taken off
        self.assertAlmostEqual(np.linalg.norm(v_e), 7.5e3 - 7e6 * 7.2921150e-5, delta=1.0)


if __name__ == '__main__':
    unittest.main()
