"""
Flight units and their calibration: fixed errors belong to the unit (hardware_seed), the
uploaded table undoes them, and the table's all-zero default changes nothing.
"""

import unittest
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from spacecraft_ngc.fsw import calibration
from spacecraft_ngc.fsw.calibration import SensorCalibration
from spacecraft_ngc.fsw.messages import FswParams
from spacecraft_ngc.fsw.uplink import fsw_params
from spacecraft_ngc.ground import Downlink
from spacecraft_ngc.ground.gyro import calibrate_gyro
from spacecraft_ngc.scenarios import SCENARIOS
from spacecraft_ngc.simulation import run_simulation
from spacecraft_ngc.verification import reference_config


def _short(unit, seconds=20.0):
    cfg = SCENARIOS['Calibration pass: maneuver for ground calibration'].to_config(reference_config())
    return replace(cfg, duration_s=seconds, hardware_seed=unit, fsw_rate_hz=None)


def _errors(r):
    return {f'{n}.{k}': v for n, e in r.sensor_errors.items() for k, v in e.items()}


class FlightUnit(unittest.TestCase):
    def test_a_unit_keeps_its_fixed_errors_from_run_to_run(self):
        a = _errors(run_simulation(_short(7), rng=np.random.default_rng(1)))
        b = _errors(run_simulation(_short(7), rng=np.random.default_rng(2)))
        for k in ('IMU.gyro_K', 'Magnetometer.mag_A', 'Magnetometer.mag_hard_iron'):
            np.testing.assert_array_equal(a[k], b[k], err_msg=k)
        # the turn-on bias changes at every power-on, whatever the unit
        self.assertFalse(np.array_equal(a['IMU.gyro_turn_on_bias'], b['IMU.gyro_turn_on_bias']))

    def test_another_unit_has_other_errors(self):
        a = _errors(run_simulation(_short(7), rng=np.random.default_rng(1)))
        b = _errors(run_simulation(_short(8), rng=np.random.default_rng(1)))
        self.assertFalse(np.array_equal(a['IMU.gyro_K'], b['IMU.gyro_K']))


def _params(cal=None):
    p = FswParams()
    if cal is not None:
        cal.write(p)
    return p


class UploadedTable(unittest.TestCase):
    def test_all_zero_table_changes_nothing(self):
        f = SimpleNamespace(mag_B=np.array([2e-5, -1e-5, 3e-5]), imu_omega=np.array([0.01, -0.02, 0.003]))
        before = (f.mag_B.copy(), f.imu_omega.copy())
        p = _params()
        self.assertTrue(calibration.check(p))
        calibration.apply(f, p)
        np.testing.assert_array_equal(f.mag_B, before[0])
        np.testing.assert_array_equal(f.imu_omega, before[1])

    def test_table_undoes_the_unit_errors(self):
        rng = np.random.default_rng(4)
        A = np.eye(3) + 0.02 * rng.standard_normal((3, 3))
        b = rng.normal(0, 3e-6, 3)
        K = np.eye(3) + 0.005 * rng.standard_normal((3, 3))
        B, w = rng.normal(0, 3e-5, 3), rng.normal(0, 0.01, 3)
        mag = SimpleNamespace(T=np.linalg.inv(A), b=b)                # the ground's fits
        gyro = SimpleNamespace(K=K)
        p = _params(SensorCalibration.from_fits(mag, gyro))
        f = SimpleNamespace(mag_B=A @ B + b, imu_omega=K @ w)
        calibration.apply(f, p)
        np.testing.assert_allclose(f.mag_B, B, atol=1e-18)
        np.testing.assert_allclose(f.imu_omega, w, atol=1e-15)

    def test_unsafe_tables_are_refused(self):
        p = _params()
        p.cal_mag_b = np.array([np.nan, 0.0, 0.0])
        self.assertFalse(calibration.check(p))
        p = _params()
        p.cal_gyro_dC = -np.eye(3).ravel()                            # C = 0: every rate reads zero
        self.assertFalse(calibration.check(p))

    def test_the_uplink_refuses_a_bad_calibration(self):
        cfg = replace(reference_config(), calibration=SensorCalibration(gyro_C=tuple(np.zeros(9))))
        with self.assertRaises(ValueError):
            fsw_params(cfg)


class GyroFrameAverage(unittest.TestCase):
    """The ground fit uses the gyro averaged over each telemetry frame when telemetry has it."""

    def test_frame_average_removes_the_end_point_bias(self):
        # ω(t) = a sin(2πt/P) sampled every 2 s.  End-point means sit low by (ωΔt)²/12 of the rate;
        # the frame average is the true interval mean, so the fit's scale factor comes out exact.
        from spacecraft_ngc.utils.quaternions import quat_mult
        P = np.array([40.0, 55.0, 73.0])
        a = np.radians(0.5)
        h = 0.01                                                    # integrate the attitude finely
        tf = np.arange(0.0, 2400.0 + h / 2, h)
        q, qs = np.array([0.0, 0.0, 0.0, 1.0]), [np.array([0.0, 0.0, 0.0, 1.0])]
        for k in range(1, len(tf)):
            rot = a * np.sin(2 * np.pi * (tf[k] - h / 2) / P) * h   # midpoint rate × step
            n = np.linalg.norm(rot)
            q = quat_mult(q, np.r_[np.sin(n / 2) * rot / n, np.cos(n / 2)])
            if k % 200 == 0:
                qs.append(q / np.linalg.norm(q))
        t = tf[::200]
        angle = lambda s: a * P / (2 * np.pi) * (1 - np.cos(2 * np.pi * s / P))   # ∫ω dt per axis
        w = a * np.sin(2 * np.pi * t[:, None] / P)
        mean = np.vstack([np.full(3, np.nan), np.diff(angle(t[:, None]), axis=0) / 2.0])
        d = Downlink(t, 2451545.0, np.zeros((len(t), 3)), gyro=w, star_q=np.array(qs), gyro_mean=mean)
        err_mean = np.abs(calibrate_gyro(d).K - np.eye(3)).max()
        err_ends = np.abs(calibrate_gyro(replace(d, gyro_mean=None)).K - np.eye(3)).max()
        self.assertLess(err_mean, 2e-4)
        self.assertGreater(err_ends, 5 * err_mean)


if __name__ == '__main__':
    unittest.main()
