"""
The space environment: IGRF, Earth rotation, disturbance torques, bus presets.

  python -m unittest tests.test_environment
"""

import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from spacecraft_ngc.buses import BUS_PRESETS, bus_preset
from spacecraft_ngc.control.laws import FreeTumble
from spacecraft_ngc.estimation import PerfectKnowledge
from spacecraft_ngc.fidelity import FIDELITIES
from spacecraft_ngc.physics.atmosphere import drag_acceleration
from spacecraft_ngc.physics.attitude import SpacecraftProperties
from spacecraft_ngc.physics.disturbances import (SOLAR_PRESSURE, BusGeometry, aerodynamic, gravity_gradient,
                                                 residual_dipole, solar_radiation)
from spacecraft_ngc.physics.geomagnetic import field_model, reference_errors_nT
from spacecraft_ngc.physics.orbit import MU_EARTH
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.utils.frames import J2000_JD, gmst_rad
from spacecraft_ngc.utils.quaternions import euler_to_quat, quat_to_dcm
from spacecraft_ngc.verification import check_sim_impulse

R_LEO = np.array([6878e3, 0.0, 0.0])
V_LEO = np.array([0.0, 7612.6, 0.0])


class GeomagneticField(unittest.TestCase):
    def test_igrf_matches_an_independent_implementation(self):
        self.assertLess(reference_errors_nT().max(), 0.01)

    def test_gmst_at_j2000(self):
        # GMST at 2000-01-01 12:00 UT1 is 280.46061837° (IAU-82, Vallado).
        self.assertAlmostEqual(np.degrees(gmst_rad(J2000_JD)), 280.46061837, places=6)

    def test_field_turns_with_earth(self):
        igrf = field_model('igrf13', J2000_JD)
        sidereal_day = 86164.0905
        B0 = igrf(R_LEO, 0.0)
        self.assertGreater(np.linalg.norm(igrf(R_LEO, sidereal_day / 2) - B0), 0.1 * np.linalg.norm(B0))
        np.testing.assert_allclose(igrf(R_LEO, sidereal_day), B0, rtol=1e-6)

    def test_step_interpolation_is_accurate(self):
        igrf = field_model('igrf13', J2000_JD)
        for dt in (0.1, 1.0, 2.0):
            B = igrf.over_step(0.0, R_LEO, V_LEO, dt)
            t = dt / 2
            r_mid = R_LEO + V_LEO * t - 0.5 * MU_EARTH * R_LEO / np.linalg.norm(R_LEO) ** 3 * t * t
            err = np.linalg.norm(B(t, r_mid) - igrf(r_mid, t)) / np.linalg.norm(igrf(r_mid, t))
            self.assertLess(err, 1e-5, dt)

    def test_truncation_changes_the_field_by_tens_of_nt(self):
        full, onboard = field_model('igrf13', J2000_JD), field_model('igrf8', J2000_JD)
        diff_nT = np.linalg.norm(full(R_LEO, 0.0) - onboard(R_LEO, 0.0)) * 1e9
        self.assertTrue(0.1 < diff_nT < 200, diff_nT)


class DisturbanceTorques(unittest.TestCase):
    def setUp(self):
        self.bus = SpacecraftProperties()
        self.geom = BusGeometry(self.bus)
        self.q = euler_to_quat(0.4, -0.3, 1.1)
        self.R = quat_to_dcm(self.q)
        self.B = np.array([2e-5, -1e-5, 3e-5])
        self.sun = np.array([0.3, -0.9, 0.3]) / np.linalg.norm([0.3, -0.9, 0.3])

    def args(self, geom=None, sunlit=True, R=None):
        return (geom or self.geom, R_LEO, V_LEO, self.R if R is None else R, self.B, self.sun, sunlit)

    def test_gravity_gradient_matches_the_textbook_formula(self):
        # Zenith tilted θ from body Z toward body Y: τ_x = (3μ/2r³)(Iz − Iy) sin 2θ, τ_y = τ_z = 0.
        I = self.bus.I
        theta = np.radians(20.0)
        s, c = np.sin(theta), np.cos(theta)
        R = np.array([[0, s, c], [1, 0, 0], [0, c, -s]])          # body → ECI; R.T @ x̂ = (0, s, c)
        tau = gravity_gradient(self.geom, R_LEO, V_LEO, R, None, None, True)
        expected = 1.5 * MU_EARTH / np.linalg.norm(R_LEO) ** 3 * (I[2, 2] - I[1, 1]) * np.sin(2 * theta)
        self.assertAlmostEqual(tau[0], expected, delta=1e-9 * abs(expected))
        np.testing.assert_allclose(tau[1:], 0.0, atol=1e-9 * abs(expected))

    def test_residual_dipole_is_m_cross_b(self):
        np.testing.assert_allclose(residual_dipole(*self.args()),
                                   np.cross(self.bus.residual_dipole_Am2, self.B))

    def test_centred_box_feels_no_aero_or_solar_torque(self):
        centred = BusGeometry(replace(self.bus, cg_offset_m=(0.0, 0.0, 0.0)))
        for R in (self.R, quat_to_dcm(euler_to_quat(1.0, 0.2, -2.0))):
            np.testing.assert_allclose(aerodynamic(*self.args(centred, R=R)), 0.0, atol=1e-20)
            np.testing.assert_allclose(solar_radiation(*self.args(centred, R=R)), 0.0, atol=1e-22)

    def test_aero_torque_is_drag_force_at_the_offset_centre(self):
        """For a box, τ = (−cg) × F_drag, with F_drag from the orbit's drag model (separate code)."""
        F_body = self.R.T @ drag_acceleration(R_LEO, V_LEO, self.q, (self.bus.length_x, self.bus.length_y,
                                                                    self.bus.length_z), 1.0)
        expected = np.cross(-np.asarray(self.bus.cg_offset_m), F_body)
        np.testing.assert_allclose(aerodynamic(*self.args()), expected, rtol=1e-9)

    def test_solar_torque_on_one_absorbing_face(self):
        bus = replace(self.bus, specular=0.0, diffuse=0.0)
        geom = BusGeometry(bus)
        R = np.eye(3)
        self.sun = np.array([1.0, 0.0, 0.0])                     # only the +X face is lit
        F = -SOLAR_PRESSURE * bus.length_y * bus.length_z * self.sun
        lever = np.array([bus.length_x / 2, 0, 0]) - np.asarray(bus.cg_offset_m)
        np.testing.assert_allclose(solar_radiation(*self.args(geom, R=R)), np.cross(lever, F), rtol=1e-12)
        np.testing.assert_allclose(solar_radiation(*self.args(geom, sunlit=False, R=R)), 0.0)

    def test_disturbances_change_angular_momentum_by_their_impulse(self):
        """With no actuators, ΔH (inertial) equals ∫ τ_disturbance dt: they really act on the dynamics (SIM-002)."""
        result = check_sim_impulse()
        self.assertTrue(result.passed, result.measured)


class BusPresets(unittest.TestCase):
    def test_every_preset_is_a_valid_bus_and_flies(self):
        for name in BUS_PRESETS:
            bus = bus_preset(name)
            self.assertEqual(bus.name, name)
            self.assertTrue(np.all(np.linalg.eigvalsh(bus.I) > 0), name)
            normals, areas, centres = bus.facets()
            self.assertEqual(len(normals), len(areas))
            cfg = SimConfig(spacecraft=bus, control=FreeTumble(), estimator=PerfectKnowledge(), duration_s=20.0,
                            dt_out=2.0, fidelity=FIDELITIES['Quick'])
            r = run_simulation(cfg, rng=np.random.default_rng(0))
            self.assertTrue(np.all(np.isfinite(r.omega_hist)), name)

    def test_presets_are_independent_copies(self):
        a = bus_preset('6U CubeSat')
        a.mass_kg = 99.0
        self.assertNotEqual(bus_preset('6U CubeSat').mass_kg, 99.0)


if __name__ == '__main__':
    unittest.main()
