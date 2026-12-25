"""Lifetime analysis: wear arithmetic on synthetic histories with known answers, and orbit decay."""

import unittest
from types import SimpleNamespace

import numpy as np

from spacecraft_ngc.analysis import lifetime as L
from spacecraft_ngc.physics.atmosphere import DRAG_COEFFICIENT, R_EARTH_KM, density
from spacecraft_ngc.physics.orbit import MU_EARTH
from spacecraft_ngc.verification import flight_config


def _rho(alt_km):
    return density(np.array([(R_EARTH_KM + alt_km) * 1e3, 0.0, 0.0]))


class OrbitDecay(unittest.TestCase):
    def test_the_first_day_matches_the_decay_rate(self):
        b = 0.02
        t, alt = L.decay(500.0, b, years=1 / 365.25 + 1e-9)
        a = (R_EARTH_KM + 500.0) * 1e3
        expected_km = _rho(500.0) * b * np.sqrt(MU_EARTH * a) * 86400.0 / 1e3
        self.assertAlmostEqual(alt[0] - alt[1], expected_km, delta=1e-6)

    def test_denser_air_and_more_area_shorten_the_life(self):
        base = L.decay(500.0, 0.02)[0][-1]
        self.assertLess(L.decay(500.0, 0.04)[0][-1], base)
        self.assertLess(L.decay(500.0, 0.02, lambda t: 3.0)[0][-1], base)
        self.assertGreater(L.decay(500.0, 0.02, lambda t: 1 / 3.0)[0][-1], base)

    def test_the_solar_cycle_spans_one_over_f_to_f(self):
        f = L.solar_factor([2024.8, 2024.8 + 5.5, 2024.8 + 11.0], 3.0, 2024.8)
        np.testing.assert_allclose(f, [3.0, 1 / 3.0, 3.0])

    def test_the_floor_is_where_density_reaches_the_ratio(self):
        floor = L._floor_km(500.0, 100.0)
        self.assertAlmostEqual(_rho(floor) / _rho(500.0), 100.0, delta=0.5)


class Wear(unittest.TestCase):
    """Two orbits of made-up telemetry whose wear can be worked out by hand."""

    @classmethod
    def setUpClass(cls):
        cls.cfg = flight_config()
        P = cls.cfg.orbital_elements.period_s
        t = np.arange(0.0, 2 * P + 10.0, 10.0)
        n = len(t)
        h_max = cls.cfg.wheels.wheels[0].h_max
        phase = 2 * np.pi * t / P
        h = np.column_stack([np.full(n, h_max / 2),                 # 3000 rpm, never crossing zero
                             1e-3 * np.sin(2 * phase),               # 4 crossings per orbit
                             np.zeros(n)])
        soc = 0.9 - 0.1 * (np.sin(phase) > 0) * np.sin(phase)        # 10% DoD each orbit
        m_max = cls.cfg.magnetorquers.rods[0].m_max
        cls.res = SimpleNamespace(t=t, soc_hist=soc, h_wheels_hist=h,
                                  m_cmd_hist=np.tile([0.1 * m_max, 0.0, 0.0], (n, 1)),
                                  q_hist=np.tile([1.0, 0.0, 0.0, 0.0], (n, 1)),
                                  disturbance_hist={'aerodynamic': np.tile([1e-7, 0, 0], (n, 1)),
                                                    'gravity_gradient': np.tile([9e-7, 0, 0], (n, 1))})
        cls.w = L.wear(cls.res, cls.cfg, years=3.0, cycles_100=500.0, cycle_exponent=2.0, wheel_rpm=6000.0)

    def test_battery_cycle_life_by_miners_rule(self):
        w = self.w
        np.testing.assert_allclose(w.dod, 0.1, atol=1e-3)
        self.assertAlmostEqual(w.battery_life_used, w.orbits / 50_000.0, delta=0.01)

    def test_wheel_revolutions_and_crossings(self):
        w = self.w
        self.assertAlmostEqual(w.revs_per_orbit[0], 50.0 * w.period_s, delta=0.01 * 50.0 * w.period_s)
        np.testing.assert_allclose(w.crossings_per_orbit[:2], [0.0, 4.0], atol=0.05)
        self.assertEqual(w.revs_per_orbit[2], 0.0)

    def test_rod_duty_and_the_control_floor(self):
        w = self.w
        np.testing.assert_allclose(w.rod_duty, [0.1, 0.0, 0.0], atol=1e-12)
        self.assertAlmostEqual(w.aero_share, 0.1, places=6)
        # duty 0.1·(0.9 + 0.1·R) = 0.5 at R = 41
        self.assertAlmostEqual(_rho(w.floor_km) / _rho(500.0), 41.0, delta=0.3)

    def test_drag_growth_allowance(self):
        self.assertAlmostEqual(self.w.max_growth_Nm_per_h, self.w.drag_tol_Nm / (3 * 8766.0))

    def test_ballistic_coefficient_uses_the_bus_mass(self):
        sc = self.cfg.spacecraft
        self.assertAlmostEqual(self.w.ballistic, DRAG_COEFFICIENT * self.w.area_m2 / sc.mass_kg)
        self.assertGreaterEqual(self.w.area_m2, self.w.min_area_m2)


if __name__ == '__main__':
    unittest.main()
