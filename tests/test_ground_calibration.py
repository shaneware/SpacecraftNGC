"""
Ground calibration: the fits recover known errors exactly from clean synthetic
data, and on the simulated calibration pass they meet ADCS-011 and ADCS-012.
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from spacecraft_ngc.ground import Downlink
from spacecraft_ngc.ground.gyro import GyroCalibration, calibrate_gyro
from spacecraft_ngc.ground.magnetometer import fit_alignment, fit_magnitude
from spacecraft_ngc.sensors.base import misalignment_matrix, small_rotation
from spacecraft_ngc.utils.quaternions import quat_mult, quat_normalize
from spacecraft_ngc.verification import check_gyro_calibration, check_mag_calibration


class Synthetic(unittest.TestCase):

    def test_magnetometer_two_step_fit_recovers_hard_and_soft_iron_and_rotation(self):
        rng = np.random.default_rng(3)
        B = rng.standard_normal((400, 3))
        B *= (rng.uniform(25e-6, 50e-6, 400) / np.linalg.norm(B, axis=1))[:, None]
        S = np.eye(3) + 0.02 * (lambda m: (m + m.T) / 2)(rng.standard_normal((3, 3)))
        A = S @ misalignment_matrix(1.0, rng)
        b = np.array([2e-6, -1.5e-6, 0.8e-6])
        B_meas = B @ A.T + b
        T_sym, b_fit = fit_magnitude(B_meas, np.linalg.norm(B, axis=1))
        np.testing.assert_allclose(b_fit, b, atol=1e-12)
        R = fit_alignment((B_meas - b_fit) @ T_sym.T, B)
        np.testing.assert_allclose(R @ T_sym @ A, np.eye(3), atol=1e-9)

    def test_gyro_fit_recovers_scale_alignment_and_bias(self):
        rng = np.random.default_rng(4)
        K = (np.eye(3) + np.diag([0.004, -0.006, 0.003]) + 0.002 * (1 - np.eye(3))) @ misalignment_matrix(0.5, rng)
        bias = np.radians([0.1, -0.05, 0.08])
        dt, n = 0.1, 6000
        t = np.arange(n) * dt
        omega = np.radians(0.5) * np.sin(2 * np.pi * t[:, None] / np.array([60.0, 82.0, 109.0]) + [0, 1, 2])
        q = np.zeros((n, 4))
        q[0] = [0, 0, 0, 1]
        for k in range(n - 1):
            q[k + 1] = quat_normalize(quat_mult(q[k], small_rotation(0.5 * (omega[k] + omega[k + 1]) * dt)))
        d = Downlink(t, 2451545.0, np.zeros((n, 3)), gyro=omega @ K.T + bias, star_q=q)
        cal = calibrate_gyro(d, max_gap_s=0.2)
        np.testing.assert_allclose(cal.K, K, atol=1e-5)
        np.testing.assert_allclose(cal.b, bias, atol=1e-7)
        np.testing.assert_allclose(cal.apply(d.gyro), omega, atol=1e-7)

    def test_polar_decomposition_separates_alignment_from_scale(self):
        R0 = misalignment_matrix(0.7, np.random.default_rng(5))
        P0 = np.eye(3) + np.diag([0.005, -0.003, 0.002])
        R, scale, nonortho = GyroCalibration(R0 @ P0, np.zeros(3), 0, 0.0).decompose()
        np.testing.assert_allclose(R, R0, atol=1e-12)
        np.testing.assert_allclose(scale, [0.005, -0.003, 0.002], atol=1e-12)
        np.testing.assert_allclose(nonortho, np.zeros((3, 3)), atol=1e-12)


class CalibrationPass(unittest.TestCase):
    """The simulated pass (one orbit of telemetry) graded against truth: the requirement checks."""

    def test_magnetometer_meets_adcs_011(self):
        result = check_mag_calibration()
        self.assertTrue(result.passed, result.measured)

    def test_gyro_meets_adcs_012(self):
        result = check_gyro_calibration()
        self.assertTrue(result.passed, result.measured)


if __name__ == '__main__':
    unittest.main()
