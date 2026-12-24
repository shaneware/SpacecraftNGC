"""
The C++ flight software (fsw_cpp/) against the Python reference.

  python -m unittest tests.test_cpp_fsw

The parameter-table tests always run.  The rest build and run the C++ (natively on
Linux, inside WSL on Windows) and are skipped when that is not possible.  The first
build downloads Eigen and GoogleTest and takes a few minutes.
"""

import sys
import unittest
from dataclasses import dataclass, replace
from pathlib import Path
from unittest import mock

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from spacecraft_ngc.control.laws import BdotDetumble, PDWheels
from spacecraft_ngc.estimation import Estimator, MekfEstimator
from spacecraft_ngc.fsw import back_to_back as bb, cpp, uplink
from spacecraft_ngc.fsw.messages import IGRF_NMAX, ControlLawKind, EstimatorKind
from spacecraft_ngc.physics.geomagnetic import decimal_year, igrf_coefficients
from spacecraft_ngc.physics.reaction_wheel import WheelAssembly, default_wheels
from spacecraft_ngc.simulation import run_simulation
from spacecraft_ngc.verification import reference_config


class ParameterTable(unittest.TestCase):
    """fsw_params: the run's configuration as the uplinked table, in the ICD's layouts."""

    def setUp(self):
        self.cfg = reference_config(estimator=MekfEstimator(), control=PDWheels(), wheels=WheelAssembly(default_wheels()))
        self.p = uplink.fsw_params(self.cfg)

    def test_kinds_and_tuning(self):
        self.assertEqual(self.p.estimator, EstimatorKind.MEKF)
        self.assertEqual(self.p.control, ControlLawKind.PD_WHEELS)
        t = MekfEstimator().tuning(self.cfg)
        self.assertEqual(self.p.mekf_sigma_v, t.sigma_v)
        self.assertTrue(np.array_equal(self.p.mekf_R_star.reshape(3, 3), t.R_star))   # row by row

    def test_wheel_axes_are_listed_wheel_by_wheel(self):
        axes = self.cfg.wheels.axes                      # 3 × n, a column per wheel
        n = axes.shape[1]
        self.assertEqual(self.p.n_wheels, n)
        for i in range(n):
            self.assertTrue(np.array_equal(self.p.wheel_axes[3 * i:3 * i + 3], axes[:, i]))
        self.assertFalse(self.p.wheel_axes[3 * n:].any())

    def test_igrf_coefficients_sit_at_n_times_14_plus_m(self):
        g, h = igrf_coefficients(decimal_year(self.cfg.epoch_jd), 8)
        self.assertEqual(self.p.igrf_nmax, 8)
        G = self.p.igrf_g.reshape(IGRF_NMAX + 1, IGRF_NMAX + 1)
        H = self.p.igrf_h.reshape(IGRF_NMAX + 1, IGRF_NMAX + 1)
        self.assertEqual(G[1, 0], g[1, 0])                # the dipole term g10
        self.assertEqual(H[2, 1], h[2, 1])
        self.assertFalse(G[9:].any())                     # nothing above the onboard degree

    def test_unported_estimator_is_refused(self):
        @dataclass(frozen=True)
        class Unported(Estimator):
            key, label = 'unported', 'Unported'
        with self.assertRaisesRegex(ValueError, 'no Unported estimator'):
            uplink.fsw_params(replace(self.cfg, estimator=Unported()))


def _cpp_or_skip(test: unittest.TestCase):
    try:
        cpp.executable()
    except cpp.CppUnavailable as e:
        test.skipTest(str(e).splitlines()[0])


def _case(name):
    return dict(bb.cases())[name]


class CppFlightSoftware(unittest.TestCase):

    def setUp(self):
        _cpp_or_skip(self)

    def test_cpp_unit_tests_pass(self):
        cpp.build(test=True)                              # ctest; raises CppUnavailable on any failure

    def test_matches_python_on_replayed_inputs(self):
        """The back-to-back gate on an MEKF case and a rate-from-gyro B-dot case."""
        for name in ('PD wheels, MEKF', 'B-dot, rate from gyro'):
            with self.subTest(name):
                c = bb.back_to_back(_case(name))
                self.assertTrue(c.passed, c.summary())

    def test_gate_catches_a_one_part_per_million_error(self):
        """A comparison that cannot fail proves nothing: the C++ gets a B-dot gain 1e-6 too large."""
        cfg = _case('B-dot, rate from gyro')
        _, rec = bb.record_python(cfg)
        real = uplink.fsw_params

        def skewed(cfg_):
            p = real(cfg_)
            p.ctrl_gain *= 1 + 1e-6
            return p
        with mock.patch.object(uplink, 'fsw_params', skewed):
            c = bb.compare(rec.outputs, bb.replay(cfg, rec.inputs))
        self.assertFalse(c.passed)
        self.assertGreater(c.worst['dipole'], 1e-7)

    def test_mode_manager_matches_python(self):
        """Guidance, commands and FDIR responses: same modes, events and outputs."""
        for name in ('Modes: slews, a ground target, an inertial hold',
                     'Modes: stuck magnetometer, then a seized wheel (safe mode, spin-down)'):
            with self.subTest(name):
                c = bb.back_to_back(_case(name))
                self.assertTrue(c.passed, c.summary())

    def test_gate_catches_a_different_mode_decision(self):
        """The C++ waits one second longer before declaring a wheel failed: events differ."""
        cfg = _case('Modes: stuck magnetometer, then a seized wheel (safe mode, spin-down)')
        _, rec = bb.record_python(cfg)
        real = uplink.fsw_params

        def slower(cfg_):
            p = real(cfg_)
            p.fdir_wheel_time += 1.0
            return p
        with mock.patch.object(uplink, 'fsw_params', slower):
            c = bb.compare(rec.outputs, bb.replay(cfg, rec.inputs))
        self.assertFalse(c.passed)
        self.assertGreater(c.mismatches['event_kind'], 0)

    def test_closed_loop_run_follows_the_python_run(self):
        cfg = replace(_case('B-dot, rate from gyro'), duration_s=300.0)
        a = run_simulation(replace(cfg, fsw_target='python'), rng=np.random.default_rng(4))
        b = run_simulation(replace(cfg, fsw_target='cpp'), rng=np.random.default_rng(4))
        dq = np.minimum(np.linalg.norm(a.q_hist - b.q_hist, axis=1), np.linalg.norm(a.q_hist + b.q_hist, axis=1))
        self.assertLess(dq.max(), 1e-9)
        self.assertEqual(a.q_source_hist, b.q_source_hist)

    def test_a_rejected_table_raises_with_the_reason(self):
        real = uplink.fsw_params

        def bad(cfg_):
            p = real(cfg_)
            p.igrf_nmax = IGRF_NMAX + 5
            return p
        with mock.patch.object(uplink, 'fsw_params', bad):
            with self.assertRaisesRegex(ValueError, 'IGRF degree'):
                cpp.CppProcess(reference_config(control=BdotDetumble()))


if __name__ == '__main__':
    unittest.main()
