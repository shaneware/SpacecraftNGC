"""
Modes, guidance, commanding, FDIR, power, faults and ground operations (Phase 4).

  python -m unittest tests.test_modes
"""

import sys
import unittest
from dataclasses import fields, replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from spacecraft_ngc.faults import FAULT_TYPES, FAULTS_BY_KEY, fault
from spacecraft_ngc.fidelity import FIDELITIES
from spacecraft_ngc.fsw import guidance as g
from spacecraft_ngc.fsw.commands import CommandQueue
from spacecraft_ngc.fsw.fdir import Fdir
from spacecraft_ngc.fsw.messages import (COMMAND_QUEUE, UNITS, AdcsMode, CommandStatus, FswEvent, Monitor, Opcode,
                                         Reason, SensorFrame, SystemMode, Unit)
from spacecraft_ngc.fsw.modes import ModeConfig
from spacecraft_ngc.fsw.uplink import fsw_params
from spacecraft_ngc.layouts import apply_layout
from spacecraft_ngc.mission import REFERENCE_MISSION
from spacecraft_ngc.ops.ground import GroundStation, elevation_deg, site_eci
from spacecraft_ngc.ops.phases import PHASES, mission_config, orbit_period
from spacecraft_ngc.ops.segment import Scripted, ScriptedGround, ground_command
from spacecraft_ngc.physics.power import PowerSystem
from spacecraft_ngc.sensors.base import Reading
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.utils.quaternions import attitude_error_angle_deg, quat_rotate

DEG = np.pi / 180.0


def refsat(**kw) -> SimConfig:
    """The RefSat-6 flight layout on the reference orbit, Quick fidelity."""
    cfg = apply_layout(SimConfig(), 'RefSat-6 flight layout')
    return replace(cfg, orbital_elements=REFERENCE_MISSION.orbit, epoch_jd=REFERENCE_MISSION.epoch_jd,
                   fidelity=FIDELITIES['Quick'], dt_out=2.0, **kw)


def modes_run(first_phase: int, duration_s: float, script=(), faults=(), seed=1, **kw):
    """A run starting in a phase's state, driven by a script sent regardless of contact."""
    cfg = mission_config(refsat(faults=faults, **kw), first_phase, first_phase)
    cfg = replace(cfg, duration_s=duration_s, ground=ScriptedGround(script, need_contact=False))
    return cfg, run_simulation(cfg, rng=np.random.default_rng(seed))


def events(r, kind):
    return [(t, a, d) for t, k, a, d in r.events if k == kind]


class Guidance(unittest.TestCase):
    def test_two_vector_attitude(self):
        rng = np.random.default_rng(3)
        for _ in range(20):
            b1, e1, b2, e2 = (rng.normal(size=3) for _ in range(4))
            q = g.two_vector_attitude(b1, e1, b2, e2)
            np.testing.assert_allclose(quat_rotate(q, g.unit(b1)), g.unit(e1), atol=1e-12)
            # b2 lands in the plane of e1 and e2, on e2's side
            b2e = quat_rotate(q, g.unit(b2))
            self.assertAlmostEqual(b2e @ g.unit(np.cross(e1, e2)), 0.0, places=12)
            self.assertGreater(b2e @ (e2 - (e2 @ g.unit(e1)) * g.unit(e1)), 0.0)

    def test_nadir_puts_imager_down_and_array_sunward(self):
        cfg = refsat()
        L = g.Layout(fsw_params(cfg))
        r = np.array([7e6, 1e5, -2e5])
        sun = g.unit(np.array([0.3, -0.9, 0.2]))
        q = g.nadir(L, r, sun)
        np.testing.assert_allclose(quat_rotate(q, L.payload), -r / np.linalg.norm(r), atol=1e-12)
        # no yaw about the boresight gets the array closer to the Sun
        best = quat_rotate(q, L.array) @ sun
        for yaw in np.linspace(0, 2 * np.pi, 73):          # the array axis turned about the boresight
            k = np.cos(yaw) * L.array + np.sin(yaw) * np.cross(L.payload, L.array)
            self.assertLessEqual(quat_rotate(q, k) @ sun, best + 1e-9)

    def test_slew_respects_limits_and_settles(self):
        rate, accel, dt = 0.5 * DEG, 0.05 * DEG, 1.0
        slew = g.Slew(rate, accel)
        slew.reset(np.array([0.0, 0.0, 0.0, 1.0]), np.zeros(3))
        target = g.two_vector_attitude([1, 0, 0], [np.cos(30 * DEG), np.sin(30 * DEG), 0], [0, 0, 1], [0, 0, 1])
        w_prev, settled = np.zeros(3), None
        for k in range(200):
            q_ref, w_ref, _ = slew.step(target, np.zeros(3), dt)
            self.assertLessEqual(np.linalg.norm(w_ref), rate * (1 + 1e-9))
            self.assertLessEqual(np.linalg.norm(w_ref - w_prev), accel * dt * (1 + 1e-9))
            w_prev = w_ref
            if settled is None and attitude_error_angle_deg(q_ref, target) < 0.01:
                settled = k * dt
        # 30° at 0.5°/s after a 10 s ramp, plus the final approach: about 70–90 s
        self.assertIsNotNone(settled)
        self.assertLess(settled, 100.0)
        # slew_time, which the planner uses, predicts the profile to within the final approach
        predicted = g.slew_time(30 * DEG, rate, accel)
        self.assertAlmostEqual(predicted, 70.0, places=9)
        self.assertTrue(predicted <= settled <= predicted + 5 * g.LINEAR_ZONE_S, settled)
        self.assertAlmostEqual(g.slew_time(1 * DEG, rate, accel), 2 * np.sqrt(1 / 0.05))   # triangle: 8.9 s

    def test_keep_out_margins(self):
        cfg = refsat()
        L = g.Layout(fsw_params(cfg))
        r = np.array([6.878e6, 0.0, 0.0])
        sun = np.array([0.0, 1.0, 0.0])
        q = g.nadir(L, r, sun)
        star_sun, star_earth, imager_sun = g.keep_out_margins(L, q, r, sun)
        # star tracker on +Z canted 40° toward −Y: 140° from nadir, so far above the Earth limb
        limb = np.arcsin(g.R_EARTH_M / 6.878e6)
        self.assertAlmostEqual(star_earth, 140 * DEG - limb - 25 * DEG, places=9)
        self.assertGreater(star_sun, 0.0)
        self.assertAlmostEqual(imager_sun, 90 * DEG - 30 * DEG, places=9)


class Commands(unittest.TestCase):
    def cmd(self, seq, op=Opcode.SET_ADCS_MODE, t=0.0, arg=(0, 0, 0, 0)):
        return ground_command(seq, op, exec_time=t, adcs_mode=AdcsMode.NADIR, arg=arg)

    def test_receipt_checks(self):
        q = CommandQueue()
        self.assertEqual(q.receive(self.cmd(1, t=50.0), 100.0), CommandStatus.REJECTED_IN_PAST)
        self.assertEqual(q.receive(self.cmd(2, Opcode.IMAGE_TARGET, 200.0, (95, 0, 0, 60)), 100.0),
                         CommandStatus.REJECTED_BAD_ARGUMENT)
        self.assertEqual(q.receive(self.cmd(3, Opcode.START_CALIBRATION, 0.0, (0, 0, 0, 0)), 100.0),
                         CommandStatus.REJECTED_BAD_ARGUMENT)
        for i in range(COMMAND_QUEUE):
            self.assertEqual(q.receive(self.cmd(10 + i, t=500.0), 100.0), CommandStatus.ACCEPTED)
        self.assertEqual(q.receive(self.cmd(99, t=500.0), 100.0), CommandStatus.REJECTED_QUEUE_FULL)

    def test_due_order(self):
        q = CommandQueue()
        for seq, t in ((1, 300.0), (2, 200.0), (3, 300.0), (4, 0.0)):
            q.receive(self.cmd(seq, t=t), 100.0)
        self.assertEqual(q.pop_due(100.0).seq, 4)          # exec_time 0: on receipt
        self.assertIsNone(q.pop_due(150.0))
        self.assertEqual([q.pop_due(400.0).seq for _ in range(3)], [2, 1, 3])   # time, then arrival
        self.assertEqual(len(q), 0)


class Monitors(unittest.TestCase):
    def setUp(self):
        self.p = fsw_params(replace(refsat(), modes=ModeConfig()))
        self.fdir = Fdir(self.p)
        self.failed = np.zeros(UNITS, dtype=bool)

    def step(self, f, **kw):
        args = dict(pointing=False, omega_norm=0.0, pointing_error=0.0, star_predicted_clear=False,
                    u_prev=None, h_prev=None)
        args.update(kw)
        return self.fdir.update(f, self.p.dt, self.failed, args['pointing'], args['omega_norm'],
                                args['pointing_error'], args['star_predicted_clear'], args['u_prev'], args['h_prev'])

    def frame(self, **kw):
        return SensorFrame(t=0.0, imu_valid=True, eps_soc=0.8, **kw)

    def test_frozen_magnetometer(self):
        B = np.array([1e-5, 2e-5, -3e-5])
        trips = []
        for _ in range(self.p.fdir_mag_samples + 1):
            trips += self.step(self.frame(mag_valid=True, mag_fresh=True, mag_B=B))
        self.assertEqual(trips, [(Monitor.MAG_FROZEN, Unit.MAGNETOMETER)])

    def test_noisy_magnetometer_never_trips(self):
        rng = np.random.default_rng(0)
        for _ in range(200):
            B = np.array([1e-5, 2e-5, -3e-5]) + rng.normal(scale=1e-8, size=3)
            self.assertEqual(self.step(self.frame(mag_valid=True, mag_fresh=True, mag_B=B)), [])

    def test_imu_silence(self):
        self.step(self.frame())
        n = int(np.ceil(self.p.fdir_imu_time / self.p.dt))
        trips = [self.step(SensorFrame(eps_soc=0.8)) for _ in range(n)]
        self.assertEqual(trips[-1], [(Monitor.IMU_NO_DATA, Unit.IMU)])
        self.assertTrue(all(t == [] for t in trips[:-1]))

    def test_wheel_mismatch_and_saturation(self):
        n = int(self.p.n_wheels)
        h = np.zeros(n)
        u = np.array([1e-3, 0.0, 0.0])
        trips = []
        for _ in range(int(self.p.fdir_wheel_time / self.p.dt) + 1):     # wheel 1 does not respond
            trips += self.step(self.frame(n_wheels=n), u_prev=u, h_prev=h)
        self.assertIn((Monitor.WHEEL_MISMATCH, Unit.WHEEL_1), trips)
        fdir = Fdir(self.p)                                              # a saturated wheel is expected to stop
        h_sat = np.array([self.p.wheel_h_max[0], 0.0, 0.0])
        frame = SensorFrame(imu_valid=True, eps_soc=0.8, n_wheels=n, wheel_h=np.r_[h_sat, np.zeros(3)])
        for _ in range(20):
            self.assertEqual(fdir.update(frame, self.p.dt, self.failed, False, 0, 0, False, u, h_sat), [])

    def test_low_power_trips_once(self):
        trips = [self.step(SensorFrame(imu_valid=True, eps_soc=soc)) for soc in (0.3, 0.2, 0.1, 0.2, 0.28, 0.32, 0.2)]
        flat = [t for step in trips for t in step]
        self.assertEqual(flat, [(Monitor.LOW_POWER, 255)] * 2)          # re-armed only above soc_safe + 5%


class Power(unittest.TestCase):
    def test_energy_balance(self):
        b = PowerSystem(capacity_Wh=10.0, soc0=0.5, array_W=20.0).start()
        load = b.loads_W(n_wheels=0, rod_fraction=0.0, payload_on=False, transmitting=False)
        p_in = b.step(0.5, load, 3600.0)
        self.assertAlmostEqual(p_in, 10.0)
        self.assertAlmostEqual(b.energy_Wh, 5.0 + 10.0 - load)
        b.step(1.0, 0.0, 36000.0)
        self.assertEqual(b.soc, 1.0)                                    # full battery stops charging
        b.step(0.0, 1000.0, 36000.0)
        self.assertEqual(b.soc, 0.0)


class Faults(unittest.TestCase):
    def test_registry(self):
        self.assertEqual(set(FAULTS_BY_KEY), {f.key for f in FAULT_TYPES})
        for cls in FAULT_TYPES:
            self.assertFalse(cls().enabled, cls.key)                     # every fault is off by default
            self.assertTrue(fault(cls.key).enabled)

    def test_sensor_faults(self):
        cfg = refsat()
        good = Reading(10.0, {'B': np.array([1.0, 2.0, 3.0])})
        dead = fault('star_tracker_loss', start_s=5.0).start(cfg)
        self.assertFalse(dead.reading('star_tracker', Reading(10.0, {'q': np.zeros(4)})).valid)
        self.assertTrue(dead.reading('star_tracker', Reading(1.0, {'q': np.zeros(4)})).valid)
        self.assertIs(dead.reading('magnetometer', good), good)
        stuck = fault('mag_stuck', start_s=5.0).start(cfg)
        stuck.reading('magnetometer', good)
        later = stuck.reading('magnetometer', Reading(11.0, {'B': np.array([9.0, 9.0, 9.0])}))
        self.assertTrue(later.valid)
        np.testing.assert_array_equal(later.values['B'], good.values['B'])

    def test_seized_wheel_brakes_against_the_bus(self):
        run = fault('wheel_failure', wheel=2, start_s=0.0, seize_time_s=4.0).start(refsat())
        u = run.wheels(1.0, np.array([1e-3, 1e-3, 1e-3]), np.array([0.0, 0.02, 0.0]))
        np.testing.assert_allclose(u, [1e-3, -0.005, 1e-3])


class Planner(unittest.TestCase):
    def test_windows_leave_time_to_slew_and_settle(self):
        from spacecraft_ngc.ops.ground import IMAGING_TARGETS
        from spacecraft_ngc.ops.planner import SETTLE_S, find_windows, slew_angle
        from spacecraft_ngc.physics.orbit import elements_to_eci
        cfg = refsat(modes=ModeConfig())
        p = fsw_params(cfg)
        L = g.Layout(p)
        r, v = elements_to_eci(cfg.orbital_elements)

        def plan(lead):
            return find_windows(r, v, 0.0, 3 * 3600.0, IMAGING_TARGETS.values(), cfg.epoch_jd, L, 30.0, 60.0, lead,
                                p.slew_rate, p.slew_accel)
        windows = plan(p.imaging_lead)
        self.assertTrue(windows)
        for w in windows:
            t_start = w.t_mid - 30.0
            r1, v1 = g.predict(r, v, w.exec_time)
            r_mid, v_mid = g.predict(r, v, w.t_mid)         # the strip's roll, set from mid-window
            site = g.site_eci(w.target.lat_deg * DEG, w.target.lon_deg * DEG, w.target.alt_m, w.t_mid, cfg.epoch_jd)
            roll = g.strip_roll(r_mid, v_mid, site)
            theta = slew_angle(L, r1, v1, w.exec_time, t_start, roll, cfg.epoch_jd)
            self.assertLessEqual(g.slew_time(theta, p.slew_rate, p.slew_accel) + SETTLE_S, p.imaging_lead)
        # replanning from a later orbit state finds the same passes a few seconds apart: never
        # chosen twice, and never overlapping what is already uplinked
        from spacecraft_ngc.ops.planner import choose
        first = choose(windows, 0.0, 2)
        moved = [replace(w, t_mid=w.t_mid + 4.0, exec_time=w.exec_time + 4.0) for w in windows]
        second = choose(moved, 0.0, 2, taken=first)
        self.assertTrue(first)
        for w in second:
            self.assertFalse(any(w.overlaps(x) for x in first), w)
        # a lead too short for the slews: fewer windows, never more
        short = plan(60.0)
        self.assertLess(len(short), len(windows))
        self.assertTrue({(w.target.name, w.t_mid) for w in short} <= {(w.target.name, w.t_mid) for w in windows})


class GroundGeometry(unittest.TestCase):
    def test_overhead_and_horizon(self):
        st = GroundStation('test', 45.0, 10.0)
        site = site_eci(45.0, 10.0, 0.0, 1000.0, 2451545.0)
        up = site / np.linalg.norm(site)
        self.assertAlmostEqual(elevation_deg(site, site + 5e5 * up), 90.0, places=9)
        east = g.unit(np.cross([0, 0, 1], up))
        self.assertAlmostEqual(elevation_deg(site, site + 1e6 * east), 0.0, places=9)
        self.assertTrue(st.in_view(site + 5e5 * up, 1000.0, 2451545.0))
        self.assertFalse(st.in_view(-site, 1000.0, 2451545.0))


class ParameterTable(unittest.TestCase):
    def test_every_mode_parameter_reaches_the_flight_software(self):
        base = replace(refsat(), modes=ModeConfig())
        p0 = fsw_params(base).pack()
        # initial modes change as a pair the tables allow (SAFE allows only DETUMBLE and SUN_SAFE)
        pairs = {'initial_system_mode': dict(initial_system_mode='COMMISSIONING', initial_adcs_mode='SUN_SAFE'),
                 'initial_adcs_mode': dict(initial_adcs_mode='SUN_SAFE')}
        # a law's design parameters reach the table only when that law is chosen
        law_of = {'lqr_': 'LQR', 'pt_kp': 'PD', 'pt_kd': 'PD'}
        for f in fields(ModeConfig):
            v = getattr(ModeConfig(), f.name)
            if f.name in pairs:
                kw = pairs[f.name]
            elif isinstance(v, bool):
                kw = {f.name: not v}
            elif isinstance(v, str):
                kw = {f.name: next(c for c in f.metadata['choices'] if c != v)}
            elif isinstance(v, tuple):
                kw = {f.name: tuple(x * 2 + 1 for x in v)}
            else:
                kw = {f.name: type(v)(v * 2 + 1)}
            law = next((name for prefix, name in law_of.items() if f.name.startswith(prefix)), None)
            if law:
                kw['pointing_law'] = law
                base_law = fsw_params(replace(base, modes=ModeConfig(pointing_law=law))).pack()
                p = fsw_params(replace(base, modes=replace(ModeConfig(), **kw))).pack()
                self.assertNotEqual(p, base_law, f.name)
                continue
            p = fsw_params(replace(base, modes=replace(ModeConfig(), **kw))).pack()
            self.assertNotEqual(p, p0, f.name)
        with self.assertRaisesRegex(ValueError, 'not allowed'):
            fsw_params(replace(base, modes=ModeConfig(initial_system_mode='NOMINAL')))


class ClosedLoop(unittest.TestCase):
    """Short runs through the mode manager."""

    def test_commanded_slew_and_sun_point(self):
        script = (Scripted(10.0, Opcode.SET_ADCS_MODE, adcs_mode=AdcsMode.SUN_POINT),)
        cfg, r = modes_run(4, 400.0, script)
        self.assertIn((10.0, AdcsMode.SUN_POINT, Reason.GROUND_COMMAND), events(r, FswEvent.ADCS_MODE))
        self.assertIn((10.0, 1, CommandStatus.EXECUTED), events(r, FswEvent.COMMAND))
        # in sun-point the array normal ends on the Sun
        from spacecraft_ngc.utils.frames import sun_vector_eci
        a = quat_rotate(r.q_hist[-1], np.array(cfg.solar_panel_normals[0]))
        self.assertLess(np.degrees(np.arccos(a @ sun_vector_eci(r.t[-1], cfg.epoch_jd))), 0.5)

    def test_commands_checked_against_mode(self):
        script = (Scripted(4.0, Opcode.IMAGE_TARGET, arg=(40.0, 10.0, 0.0, 60.0)),
                  Scripted(6.0, Opcode.SET_ADCS_MODE, adcs_mode=AdcsMode.DETUMBLE))
        _, r = modes_run(3, 20.0, script)            # COMMISSIONING: no imaging, no detumble
        statuses = [d for _, a, d in events(r, FswEvent.COMMAND) if d != CommandStatus.ACCEPTED]
        self.assertEqual(statuses, [CommandStatus.SKIPPED_NOT_ALLOWED] * 2)

    def test_gyro_failure_goes_safe(self):
        cfg, r = modes_run(4, 200.0, faults=(fault('gyro_failure', start_s=100.0),))
        trips = events(r, FswEvent.FAULT)
        self.assertEqual([(a, d) for _, a, d in trips], [(Monitor.IMU_NO_DATA, Unit.IMU)])
        self.assertLessEqual(trips[0][0], 100.0 + cfg.modes.fdir_imu_time_s + 2 * cfg.fidelity.control_dt_s)
        self.assertEqual(r.system_mode_hist[-1], SystemMode.SAFE)
        self.assertEqual(r.adcs_mode_hist[-1], AdcsMode.SUN_SAFE)
        self.assertTrue(r.unit_failed_hist[-1, Unit.IMU])

    def test_safe_flushes_the_queue(self):
        script = (Scripted(2.0, Opcode.SET_ADCS_MODE, exec_time=150.0, adcs_mode=AdcsMode.SUN_POINT),)
        _, r = modes_run(4, 200.0, script, faults=(fault('gyro_failure', start_s=50.0),))
        self.assertEqual([d for _, a, d in events(r, FswEvent.COMMAND)], [CommandStatus.ACCEPTED])

    def test_wire_format_carries_the_mode_manager(self):
        cfg = mission_config(refsat(), 4, 4)
        cfg = replace(cfg, duration_s=60.0, ground=ScriptedGround(
            (Scripted(10.0, Opcode.SET_ADCS_MODE, adcs_mode=AdcsMode.SUN_POINT),), need_contact=False))
        a = run_simulation(cfg, rng=np.random.default_rng(2))
        b = run_simulation(replace(cfg, fsw_target='python_wire'), rng=np.random.default_rng(2))
        np.testing.assert_array_equal(a.q_hist, b.q_hist)
        self.assertEqual(a.events, b.events)


class Operator(unittest.TestCase):
    def test_recovers_from_safe_only_when_the_hardware_allows(self):
        from spacecraft_ngc.fsw.messages import Telemetry
        from spacecraft_ngc.ops.segment import Downlink
        cfg = mission_config(refsat(), 4, 4)

        def contact(failed=()):
            ops = cfg.ground.start(cfg)
            tlm = Telemetry()
            tlm.system_mode, tlm.adcs_mode = SystemMode.SAFE, AdcsMode.SUN_SAFE
            for u in failed:
                tlm.unit_failed[u] = True
            ops.operate(Downlink(100.0, 'Svalbard', tlm, 0.8, np.array([6.878e6, 0, 0]), np.zeros(3)))
            return ops
        ops = contact()
        self.assertEqual([c.opcode for c in ops.outbox], [Opcode.SET_SYSTEM_MODE])
        self.assertEqual(ops.outbox[0].system_mode, SystemMode.NOMINAL)
        for failed, why in (((Unit.WHEEL_1,), 'three axes'), ((Unit.IMU,), 'gyro')):
            ops = contact(failed)
            self.assertEqual(ops.outbox, [], failed)
            self.assertIn(why, ops.log[-1][1])


class Phases(unittest.TestCase):
    def test_start_states_and_duration(self):
        base = refsat()
        cfg = mission_config(base, 1, 5)
        np.testing.assert_array_equal(cfg.q0, base.q0)                 # phase 1 keeps the tip-off state
        self.assertEqual((cfg.modes.initial_system_mode, cfg.modes.initial_adcs_mode), ('SAFE', 'DETUMBLE'))
        self.assertAlmostEqual(cfg.duration_s, sum(p.cap_orbits for p in PHASES) * orbit_period(cfg))
        cfg4 = mission_config(base, 4, 4)
        L = g.Layout(fsw_params(cfg4))
        from spacecraft_ngc.physics.orbit import elements_to_eci
        r0, _ = elements_to_eci(cfg4.orbital_elements)
        np.testing.assert_allclose(quat_rotate(cfg4.q0, L.payload), -r0 / np.linalg.norm(r0), atol=1e-12)
        with self.assertRaises(ValueError):
            mission_config(base, 3, 2)


if __name__ == '__main__':
    unittest.main()
