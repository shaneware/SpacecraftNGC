"""
Phase 6 faults: their hardware models, the monitors that catch them, and the responses.

  python -m unittest tests.test_faults
"""

import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from spacecraft_ngc.faults import fault
from spacecraft_ngc.fsw.fdir import Fdir
from spacecraft_ngc.fsw.messages import UNITS, FswEvent, Monitor, SensorFrame, Unit
from spacecraft_ngc.fsw.modes import ModeConfig
from spacecraft_ngc.fsw.uplink import fsw_params
from spacecraft_ngc.sensors.base import Reading
from tests.test_modes import events, modes_run, refsat


class Monitors(unittest.TestCase):
    def setUp(self):
        self.p = fsw_params(replace(refsat(), modes=ModeConfig()))
        self.fdir = Fdir(self.p)
        self.failed = np.zeros(UNITS, dtype=bool)
        self.k = 0

    def frame(self, **kw):
        self.k += 1
        B = np.array([1e-5 + 1e-9 * self.k, 2e-5, -3e-5])          # changes every sample: not frozen
        return SensorFrame(t=float(self.k), imu_valid=True, eps_soc=0.8, mag_valid=True, mag_fresh=True,
                           mag_B=B, **kw)

    def step(self, f, **kw):
        return self.fdir.update(f, self.p.dt, self.failed, False, 0.0, 0.0, False, kw.get('u_prev'),
                                kw.get('h_prev'), kw.get('rod_prev'), kw.get('field_norm'))

    def test_field_strength_check_catches_a_saturated_axis(self):
        norm = float(np.linalg.norm([1e-5, 2e-5, -3e-5]))
        for _ in range(100):                                          # agreeing with the model: silent
            self.assertEqual(self.step(self.frame(), field_norm=norm), [])
        n = int(np.ceil(self.p.fdir_mag_norm_time / self.p.dt))
        trips = []
        for _ in range(n):
            f = self.frame()
            f.mag_B[2] = 1e-4                                         # pinned at full scale
            trips.append(self.step(f, field_norm=norm))
        self.assertEqual(trips[-1], [(Monitor.MAG_FIELD_NORM, Unit.MAGNETOMETER)])
        self.assertTrue(all(t == [] for t in trips[:-1]))

    def test_field_strength_check_needs_a_model(self):
        for _ in range(100):
            f = self.frame()
            f.mag_B[2] = 1e-4
            self.assertEqual(self.step(f), [])                        # perfect knowledge: no field model

    def test_stuck_rod(self):
        cmd = np.array([0.05, -0.1, 0.0])
        n = int(np.ceil(self.p.fdir_rod_time / self.p.dt))
        meas = np.r_[0.05, -0.1, 0.2, np.zeros(3)]                   # rod 3 stuck on at its limit
        trips = [self.step(self.frame(rod_valid=True, rod_m_meas=meas), rod_prev=cmd) for _ in range(n + 1)]
        flat = [t for step in trips for t in step]
        self.assertEqual(flat, [(Monitor.ROD_MISMATCH, Unit.ROD_3)])

    def test_drag_filter_settles_on_the_missing_torque(self):
        n = int(self.p.n_wheels)
        u, h = np.array([1e-3, 1e-3, -1e-3]), np.array([0.01, 0.01, -0.01])
        delivered = np.array([1e-3 - 2e-5, 1e-3, -(1e-3 - 2e-5)])   # wheels 1 and 3 lose 2e-5 N·m to drag
        f = self.frame(n_wheels=n, wheel_h=np.r_[h + delivered * self.p.dt, np.zeros(3)])
        for _ in range(int(10 * self.p.fdir_drag_time / self.p.dt)):
            self.fdir.update(f, self.p.dt, self.failed, False, 0, 0, False, u, h)
        np.testing.assert_allclose(self.fdir.drag, [2e-5, 0.0, 2e-5], atol=1e-9)


class FaultModels(unittest.TestCase):
    def setUp(self):
        self.cfg = refsat()

    def test_friction_grows_and_opposes_the_spin(self):
        run = fault('wheel_friction', wheel=2, start_s=0.0, growth_Nm_per_h=3.6e-5).start(self.cfg)
        u = np.array([1e-4, 1e-4, 1e-4])
        out = run.wheels(1000.0, u, np.array([0.0, -0.01, 0.0]))     # 1e-5 N·m of drag after 1000 s
        np.testing.assert_allclose(out, [1e-4, 1.1e-4, 1e-4])
        at_rest = run.wheels(10000.0, np.array([0.0, 5e-5, 0.0]), np.zeros(3))
        self.assertEqual(at_rest[1], 0.0)                             # drag cannot turn a wheel at rest

    def test_bias_jump(self):
        run = fault('gyro_bias_jump', axis='y', jump_deg_s=0.02, start_s=5.0).start(self.cfg)
        r = Reading(10.0, {'omega': np.zeros(3), 'accel': np.zeros(3)})
        np.testing.assert_allclose(run.reading('imu', r).values['omega'], [0.0, np.radians(0.02), 0.0])
        self.assertIs(run.reading('imu', Reading(1.0, r.values)).values['omega'], r.values['omega'])

    def test_stuck_rod_ignores_its_command(self):
        on = fault('rod_stuck', rod=1, start_s=0.0, level=-0.5).start(self.cfg)
        m_max = self.cfg.magnetorquers.rods[0].m_max
        np.testing.assert_allclose(on.rods(1.0, np.array([0.1, 0.1, 0.1])), [-0.5 * m_max, 0.1, 0.1])
        open_ = fault('rod_stuck', rod=3, start_s=0.0, mode='open').start(self.cfg)
        np.testing.assert_allclose(open_.rods(1.0, np.array([0.1, 0.1, 0.1])), [0.1, 0.1, 0.0])

    def test_saturated_axis_reads_full_scale(self):
        run = fault('mag_saturation', axis='x', full_scale_uT=100.0, start_s=0.0).start(self.cfg)
        out = run.reading('magnetometer', Reading(1.0, {'B': np.array([2e-5, 3e-5, 4e-5])}))
        np.testing.assert_allclose(out.values['B'], [1e-4, 3e-5, 4e-5])

    def test_latchup_clears_only_with_power_off(self):
        run = fault('star_latchup', start_s=10.0, excess_W=1.5).start(self.cfg)
        q = Reading(20.0, {'q': np.array([0.0, 0.0, 0.0, 1.0])})
        self.assertFalse(run.reading('star_tracker', q).valid)
        self.assertEqual(run.load_W(20.0), 1.5)
        off = np.zeros(UNITS, dtype=bool)
        run.power(20.0, off)
        self.assertFalse(run.reading('star_tracker', q).valid)        # still latched
        off[Unit.STAR_TRACKER] = True
        run.power(21.0, off)
        self.assertTrue(run.reading('star_tracker', Reading(60.0, q.values)).valid)
        self.assertEqual(run.load_W(60.0), 0.0)


class Responses(unittest.TestCase):
    """Closed loop: the hardware fault, the monitor, and what the flight software does."""

    def test_latchup_is_reset_and_recovers(self):
        _, r = modes_run(4, 240.0, faults=(fault('star_latchup', start_s=40.0),),
                         modes=replace(ModeConfig(), fdir_star_time_s=60.0))     # longer than the 20 s boot
        trips = events(r, FswEvent.FAULT)
        self.assertEqual([(a, d) for _, a, d in trips], [(Monitor.STAR_NO_SOLUTION, Unit.STAR_TRACKER)])
        (t_reset, unit, _), = events(r, FswEvent.UNIT_RESET)
        (t_back, _, _), = events(r, FswEvent.UNIT_RECOVERED)
        self.assertEqual(unit, Unit.STAR_TRACKER)
        # 10 s off, then the tracker boots (20 s) before its first solution
        self.assertGreaterEqual(t_back - t_reset, 30.0)
        self.assertLess(t_back - t_reset, 40.0)
        self.assertFalse(r.unit_failed_hist[-1, Unit.STAR_TRACKER])
        latched = (r.t > 45.0) & (r.t < t_reset)
        self.assertGreater(r.load_hist[latched].mean() - r.load_hist[r.t > t_back + 5].mean(), 1.0)

    def test_dead_tracker_stays_isolated_after_its_reset(self):
        _, r = modes_run(4, 300.0, faults=(fault('star_tracker_loss', start_s=40.0),),
                         modes=replace(ModeConfig(), fdir_star_time_s=60.0))
        self.assertEqual(len(events(r, FswEvent.UNIT_RESET)), 1)
        self.assertEqual(events(r, FswEvent.UNIT_RECOVERED), [])
        self.assertTrue(r.unit_failed_hist[-1, Unit.STAR_TRACKER])

    def test_stuck_rod_is_isolated_and_switched_off(self):
        _, r = modes_run(4, 120.0, faults=(fault('rod_stuck', rod=2, start_s=20.0),))
        trips = [(a, d) for _, a, d in events(r, FswEvent.FAULT)]
        self.assertEqual(trips, [(Monitor.ROD_MISMATCH, Unit.ROD_2)])
        after = r.t > events(r, FswEvent.FAULT)[0][0] + 2.0
        self.assertTrue(r.unit_failed_hist[after, Unit.ROD_2].all())
        self.assertLess(np.abs(r.m_cmd_hist[after, 1]).max(), 1e-12)   # rod 2 is the y rod: switched off

    def test_drag_telemetry_tracks_growing_friction(self):
        growth = 2e-4                                                 # N·m per hour
        _, r = modes_run(4, 600.0, faults=(fault('wheel_friction', wheel=1, start_s=0.0, growth_Nm_per_h=growth),),
                         modes=replace(ModeConfig(), fdir_drag_time_s=30.0))
        self.assertEqual(events(r, FswEvent.FAULT), [])              # 3.3e-5 N·m at the end: below 5e-5
        late = r.t > 300.0
        # The filter lags a ramp by its time constant: drag(t − τ)
        expected = growth * (r.t[late] - 30.0) / 3600.0
        np.testing.assert_allclose(r.wheel_drag_hist[late, 0], expected, atol=3e-6)
        self.assertLess(np.abs(r.wheel_drag_hist[late, 1:]).max(), 3e-6)


if __name__ == '__main__':
    unittest.main()
