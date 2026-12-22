"""
Physics of the sensor, wheel and drag models, checked against closed-form answers.

  python -m unittest tests.test_sensor_physics
"""

import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from spacecraft_ngc.control.laws import ControlInputs, GyroRateDamping, PDWheels
from spacecraft_ngc.estimation import PerfectKnowledge
from spacecraft_ngc.fidelity import FIDELITIES
from spacecraft_ngc.physics.atmosphere import density, drag_acceleration
from spacecraft_ngc.physics.magnetorquer import MagnetorquerAssembly, default_rods
from spacecraft_ngc.physics.reaction_wheel import WheelAssembly, default_wheels
from spacecraft_ngc.sensors import IMU, Magnetometer, Mount, StarTracker, Truth
from spacecraft_ngc.sensors.magnetometer import dipole_field
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.utils.quaternions import (euler_to_quat, quat_conj,
                                              quat_mult, quat_rotate)

R_LEO = np.array([6778e3, 0.0, 0.0])
V_LEO = np.array([0.0, 7668.0, 0.0])


def truth(**kw):
    base = dict(t=0.0, r_eci=R_LEO, v_eci=V_LEO, q=np.array([0., 0., 0., 1.]), omega=np.zeros(3),
                omega_dot=np.zeros(3), B_body=np.array([2e-5, 0., 0.]),
                sun_eci=np.array([1., 0., 0.]), eclipse=False, a_nongrav_body=np.zeros(3))
    base.update(kw)
    return Truth(**base)


class Wheels(unittest.TestCase):
    def test_total_angular_momentum_is_conserved_without_external_torque(self):
        cfg = SimConfig(magnetorquers=MagnetorquerAssembly([]), wheels=WheelAssembly(default_wheels()),
                        control=PDWheels(k_dump=0.0), estimator=PerfectKnowledge(),
                        fidelity=replace(FIDELITIES['Standard'], drag=False),
                        q0=euler_to_quat(*np.radians([30, 20, 10])), omega0=np.array([0.01, -0.005, 0.005]),
                        h_wheels0=np.array([0.01, 0.0, -0.01]), duration_s=300, dt_out=2,
                        disturbances=())
        r = run_simulation(cfg, rng=np.random.default_rng(0))
        I, A = cfg.spacecraft.I, cfg.wheels.axes
        H = np.array([quat_rotate(q, I @ w + A @ h) for q, w, h in zip(r.q_hist, r.omega_hist, r.h_wheels_hist)])
        self.assertLess(np.ptp(H, axis=0).max(), 1e-10)
        self.assertLess(r.angle_error_hist[-1], 1.0)          # the wheels did the slew

    def test_torque_and_momentum_limits(self):
        wheels = WheelAssembly(default_wheels())
        u = wheels.motor_torques(np.array([1.0, 0.0, 0.0]), np.zeros(3))
        self.assertAlmostEqual(abs(u[0]), wheels.wheels[0].tau_max)      # torque limit
        h_full = np.array([w.h_max for w in wheels.wheels])
        self.assertEqual(wheels.momentum_rate(np.array([1e-3, 1e-3, 1e-3]), h_full).tolist(), [0, 0, 0])
        self.assertEqual(wheels.momentum_rate(np.array([-1e-3, 0, 0]), h_full)[0], -1e-3)  # can unload

    def test_dumping_reduces_wheel_momentum(self):
        cfg = SimConfig(magnetorquers=MagnetorquerAssembly(default_rods()),
                        wheels=WheelAssembly(default_wheels()), control=PDWheels(),
                        estimator=PerfectKnowledge(), omega0=np.zeros(3),
                        h_wheels0=np.array([0.04, -0.04, 0.03]), duration_s=5400, dt_out=10,
                        fidelity=FIDELITIES['Quick'])
        r = run_simulation(cfg, rng=np.random.default_rng(0))
        self.assertLess(np.linalg.norm(r.h_wheels_hist[-1]), 0.8 * np.linalg.norm(r.h_wheels_hist[0]))
        self.assertLess(r.angle_error_hist.max(), 2.0)       # pointing held while dumping


class Gyro(unittest.TestCase):
    def test_white_noise_and_bias_match_the_datasheet(self):
        imu = IMU(rate_hz=10.0, gyro_turn_on_bias_deg_s=0.0, gyro_bias_tau_s=1e9)
        run = imu.start(np.random.default_rng(1), full_errors=True)
        dt = 0.1
        samples, biases = [], []
        for k in range(20000):
            reading = run.measure(truth(t=k * dt), dt)
            samples.append(reading.values['omega'] - run.gyro_bias)
            biases.append(run.gyro_bias.copy())
        arw = np.radians(imu.gyro_arw_deg_rthr) / 60.0
        self.assertAlmostEqual(np.std(samples) / (arw * np.sqrt(imu.rate_hz)), 1.0, delta=0.05)
        bias_sigma = np.radians(imu.gyro_bias_instability_deg_hr) / 3600.0
        self.assertLess(np.abs(biases[0]).max(), 5 * bias_sigma)

    def test_rate_damping_torque_opposes_the_rate_across_the_field(self):
        """m = k(ω×B)/|B|² gives τ = m×B = −k·ω⊥ (no torque is possible along B)."""
        law = GyroRateDamping(gain=1e-4)
        step = law.start(SimConfig())
        B = np.array([2e-5, 1e-5, -3e-5])
        m = step(ControlInputs(np.array([0, 0, 0, 1.]), np.array([0.01, 0.02, -0.01]), B, np.zeros(3), 1.0,
                                    np.array([0, 0, 0, 1.]))).dipole
        tau = np.cross(m, B)
        omega_perp = np.array([0.01, 0.02, -0.01]) - np.dot([0.01, 0.02, -0.01], B) * B / np.dot(B, B)
        np.testing.assert_allclose(tau, -1e-4 * omega_perp, rtol=1e-9, atol=1e-18)


class Accelerometer(unittest.TestCase):
    def test_lever_arm_sees_centripetal_and_tangential_acceleration(self):
        p = np.array([0.1, 0.0, 0.0])
        imu = IMU(mount=Mount(position_m=tuple(p)), accel_vrw_mps_rthr=0.0)
        run = imu.start(np.random.default_rng(0), full_errors=False)
        omega, omega_dot = np.array([0., 0., 0.2]), np.array([0., 0., 0.01])
        a = run.measure(truth(omega=omega, omega_dot=omega_dot), 0.1).values['accel']
        np.testing.assert_allclose(a, np.cross(omega_dot, p) + np.cross(omega, np.cross(omega, p)), atol=1e-15)
        np.testing.assert_allclose(a, [-0.004, 0.001, 0.0], atol=1e-15)

    def test_drag_is_sub_microg_at_400_km(self):
        self.assertAlmostEqual(density(np.array([6378.137e3 + 400e3, 0, 0])) / 3.725e-12, 1.0, places=6)
        a = drag_acceleration(R_LEO, V_LEO, np.array([0., 0., 0., 1.]), (0.24, 0.10, 0.34), 8.0)
        self.assertLess(a[1], 0)                                     # opposes motion
        self.assertTrue(1e-7 < np.linalg.norm(a) < 1e-5, np.linalg.norm(a))


class MagnetometerModel(unittest.TestCase):
    def test_on_axis_dipole_field(self):
        m, r = np.array([0.2, 0, 0]), np.array([0.1, 0, 0])
        np.testing.assert_allclose(dipole_field(m, r), [1e-7 * 2 * 0.2 / 0.1**3, 0, 0])   # 40 µT

    def test_rod_interference_only_when_sampled_with_rods_on(self):
        mag = Magnetometer(noise_nT=0.0, mount=Mount(position_m=(0.0, 0.03, 0.0)))
        rods = ((np.array([0.12, 0.0, 0.0]), np.array([0.2, 0.0, 0.0])),)
        clean = mag.start(np.random.default_rng(0), False).measure(truth(rod_dipoles=rods), 0.1)
        dirty = replace(mag, sees_rods=True).start(np.random.default_rng(0), False).measure(
            truth(rod_dipoles=rods), 0.1)
        np.testing.assert_allclose(clean.values['B'], truth().B_body)
        self.assertGreater(np.linalg.norm(dirty.values['B'] - truth().B_body), 1e-5)


class StarTrackerModel(unittest.TestCase):
    def setUp(self):
        self.st = StarTracker(mount=Mount(boresight=(0.0, 0.0, 1.0)))

    ZENITH = np.array([0.0, 0.0, 6778e3])     # boresight +Z looks straight up: clear sky

    def run_one(self, **kw):
        kw.setdefault('r_eci', self.ZENITH)
        return self.st.start(np.random.default_rng(0), False).measure(truth(**kw), 0.2)

    def test_keep_outs_and_rate_limit(self):
        self.assertEqual(self.run_one(sun_eci=np.array([0., 0., 1.])).reason, 'Sun in keep-out cone')
        self.assertEqual(self.run_one(r_eci=np.array([0., 0., -6778e3])).reason, 'Earth limb in keep-out cone')
        self.assertEqual(self.run_one(omega=np.array([0., 0.05, 0.])).reason, 'rate too high (star smear)')
        self.assertTrue(self.run_one().valid)

    def test_accuracy_is_tighter_across_the_boresight_than_about_it(self):
        run = self.st.start(np.random.default_rng(3), False)
        errs = []
        for _ in range(3000):
            q = run.measure(truth(r_eci=self.ZENITH), 0.2).values['q']
            dq = quat_mult(quat_conj(truth().q), q)
            errs.append(2 * dq[:3] * np.sign(dq[3]))
        arcsec = np.degrees(np.std(errs, axis=0)) * 3600
        np.testing.assert_allclose(arcsec, [3.0, 3.0, 20.0], rtol=0.1)


if __name__ == '__main__':
    unittest.main()
