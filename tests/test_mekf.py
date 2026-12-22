"""
The MEKF: it learns the gyro bias, it beats dead reckoning on the same sensors,
its covariance is honest (and the consistency check catches a dishonest one),
and its covariance crosses the flight-software interface unchanged.
"""

import os
import sys
import unittest
from dataclasses import replace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from spacecraft_ngc.consistency import attitude_error_vector, consistency
from spacecraft_ngc.estimation import MekfEstimator, RateFromGyro
from spacecraft_ngc.mekf import Mekf
from spacecraft_ngc.scenarios import SCENARIOS
from spacecraft_ngc.sensors.base import small_rotation
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.utils.quaternions import quat_mult, quat_normalize
from spacecraft_ngc.verification import _hold, _three_sigma, reference_config


def _run(cfg, seed=0):
    return run_simulation(cfg, rng=np.random.default_rng(seed))


class FilterMath(unittest.TestCase):

    def test_learns_a_constant_bias_from_star_tracker_fixes(self):
        rng = np.random.default_rng(1)
        dt, omega, bias = 1.0, np.radians([0.2, -0.1, 0.05]), np.radians([0.1, -0.08, 0.06])
        sigma_g, sigma_star = 1e-4, 1e-4
        q = np.array([0.0, 0.0, 0.0, 1.0])
        kf = Mekf(q, np.diag([1e-6] * 3 + [np.radians(0.2) ** 2] * 3), sigma_v=sigma_g, sigma_u=1e-7)
        for _ in range(600):
            kf.propagate(omega + bias + sigma_g * rng.standard_normal(3), dt)
            q = quat_normalize(quat_mult(q, small_rotation(omega * dt)))
            kf.update_attitude(quat_mult(q, small_rotation(sigma_star * rng.standard_normal(3))),
                               sigma_star ** 2 * np.eye(3))
        err = kf.b - bias
        self.assertLess(np.linalg.norm(err), np.radians(1e-3))
        self.assertLess(np.abs(err).max(), 4 * np.sqrt(np.diag(kf.P)[3:]).max())      # within its own 4σ
        self.assertLess(np.linalg.norm(attitude_error_vector(kf.q, q)), 3e-4)

    def test_one_vector_cannot_correct_rotation_about_itself(self):
        kf = Mekf(np.array([0.0, 0.0, 0.0, 1.0]), np.eye(6) * 1e-4, sigma_v=0.0, sigma_u=0.0)
        b = np.array([0.0, 1.0, 0.0])
        kf.update_vector(b, b, 1e-8 * np.eye(3))
        self.assertAlmostEqual(kf.P[1, 1], 1e-4, delta=1e-12)      # about the vector: unchanged
        self.assertLess(kf.P[0, 0], 1e-7)                           # across it: corrected
        self.assertLess(kf.P[2, 2], 1e-7)


class InTheSimulation(unittest.TestCase):

    def test_beats_dead_reckoning_on_the_same_sensors(self):
        base = SimConfig()
        dr = _run(replace(SCENARIOS['Star tracker outages (dead reckoning)'].to_config(base), duration_s=3000.0))
        kf = _run(replace(SCENARIOS['Star tracker outages with an MEKF'].to_config(base), duration_s=3000.0))
        self.assertTrue(any(s == 'MEKF: gyro propagation only' for s in kf.q_source_hist), 'no outage happened')
        self.assertLess(_three_sigma(kf.knowledge_error_deg), 0.1 * _three_sigma(dr.knowledge_error_deg))
        imu_bias = kf.sensor_hist['IMU.gyro_bias']
        self.assertLess(np.degrees(np.abs(kf.bias_est_hist[-1] - imu_bias[-1])).max(), 0.005)

    def test_consistency_check_passes_an_honest_filter_and_catches_an_overconfident_one(self):
        _, honest = _hold(MekfEstimator(), duration_s=1500.0)
        _, overconfident = _hold(MekfEstimator(process_noise_scale=0.1), duration_s=1500.0)
        self.assertEqual(consistency(honest).verdict(), 'consistent')
        self.assertTrue(consistency(overconfident).verdict().startswith('overconfident'))

    def test_covariance_crosses_the_wire_unchanged(self):
        kw = dict(estimator=MekfEstimator(), control=SCENARIOS['Star tracker outages with an MEKF'].control_law(),
                  duration_s=120.0, dt_out=5.0, omega0=np.zeros(3))
        from spacecraft_ngc.physics.reaction_wheel import WheelAssembly, default_wheels
        kw['wheels'] = WheelAssembly(default_wheels())
        a = _run(reference_config(fsw_target='python', **kw))
        b = _run(reference_config(fsw_target='python_wire', **kw))
        for key in ('q_est_hist', 'bias_est_hist', 'cov_hist', 'nis_hist', 'nis_dof_hist'):
            self.assertTrue(np.array_equal(getattr(a, key), getattr(b, key), equal_nan=True), key)
        self.assertFalse(np.isnan(a.cov_hist[-1]).any())

    def test_other_estimators_report_no_covariance(self):
        r = _run(reference_config(estimator=RateFromGyro(), duration_s=20.0))
        self.assertIsNone(consistency(r))

    def test_needs_an_imu(self):
        cfg = reference_config(estimator=MekfEstimator())
        cfg.sensors = tuple(replace(s, enabled=False) if s.kind == 'imu' else s for s in cfg.sensors)
        with self.assertRaisesRegex(ValueError, 'IMU'):
            _run(cfg)


if __name__ == '__main__':
    unittest.main()
