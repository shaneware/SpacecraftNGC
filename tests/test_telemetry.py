"""
Telemetry: packets, quantization, the clock, the link, the recorder and the ground archive,
then the whole chain in a flown contact.
"""

import os
import unittest
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from spacecraft_ngc.comms import ccsds
from spacecraft_ngc.comms.archive import Archive
from spacecraft_ngc.comms.cdh import Onboard, Recorder
from spacecraft_ngc.comms.clock import OnboardClock, TimeCorrelation
from spacecraft_ngc.comms.housekeeping import EVENTS, STORED_BIT, Field, packet_set
from spacecraft_ngc.comms.link import RadioLink
from spacecraft_ngc.fsw.messages import (UNITS, ActuatorCommand, AdcsMode, SensorFrame, SystemMode, Telemetry,
                                         Unit)


class Packets(unittest.TestCase):
    def test_crc_matches_the_published_check_value_and_the_definition(self):
        self.assertEqual(ccsds.crc16_ccitt(b'123456789'), 0x29B1)      # CRC-16/CCITT-FALSE
        data = np.random.default_rng(0).bytes(200)
        self.assertEqual(ccsds.crc16_ccitt(data), ccsds.crc16_ccitt_bitwise(data))

    def test_round_trip_and_rejection(self):
        raw = ccsds.encode(0x13 | STORED_BIT, 16385, 1234.5, b'\x01\x02\x03')
        p = ccsds.decode(raw)
        self.assertEqual((p.apid, p.seq, p.coarse, p.data), (0x413, 1, 1234, b'\x01\x02\x03'))
        self.assertAlmostEqual(p.obt, 1234.5)
        self.assertEqual(len(raw), ccsds.OVERHEAD_BYTES + 3)
        for bit in range(8 * len(raw)):                     # every single-bit error is caught
            b = bytearray(raw)
            b[bit // 8] ^= 1 << (bit % 8)
            with self.assertRaises(ccsds.PacketError):
                ccsds.decode(bytes(b))
        with self.assertRaises(ccsds.PacketError):
            ccsds.decode(raw[:-1])

    def test_the_learn_topics_worked_packet_decodes_as_it_says(self):
        # The bytes printed in the 'Telemetry Packets' topic, so the lesson cannot drift from the code
        raw = bytes.fromhex('0C20C029000F 0000 04D2 8000 BB21 04E2 03CF 00 05 C730')
        p = ccsds.decode(raw)
        self.assertEqual((p.apid, p.seq, p.obt), (0x20 | STORED_BIT, 41, 1234.5))
        eps = next(d for d in packet_set(3, 3) if d.apid == 0x20)
        v = eps.unpack(p.data)
        self.assertAlmostEqual(v['soc'], 0.731, places=3)
        self.assertAlmostEqual(v['array_W'], 12.50)
        self.assertAlmostEqual(v['load_W'], 9.75)
        self.assertEqual(v['tx_on'], 0.0)
        self.assertEqual(int(v['wheels_on']), 0b101)            # wheels 1 and 3 switched on

    def test_sequence_gaps_allow_for_the_wrap(self):
        self.assertEqual(ccsds.seq_gap(41, 44), 2)
        self.assertEqual(ccsds.seq_gap(16383, 0), 0)
        self.assertEqual(ccsds.seq_gap(16382, 1), 2)


class Quantization(unittest.TestCase):
    def test_resolution_range_and_missing_values(self):
        f = Field('h', 'mN·m·s', 'h', 'x', 3, 1e3, 0.002)
        self.assertAlmostEqual(f.range[1], 65.534)
        v = f.value(f.counts([0.0123456, 0.1, np.nan]))
        self.assertLessEqual(abs(v[0] - 12.3456), 0.001)    # within half an LSB
        self.assertAlmostEqual(v[1], 65.534)                # saturates at the top of the range
        self.assertTrue(np.isnan(v[2]))                     # reserved code, not zero
        with self.assertRaises(ValueError):
            f.counts([1.0, 2.0])

    def test_housekeeping_round_trip_from_flight_software_messages(self):
        defs = packet_set(4, 3)
        tlm, frame, cmd = Telemetry(), SensorFrame(), ActuatorCommand()
        tlm.q_est = np.array([0.1, -0.2, 0.3, np.sqrt(0.86)])
        tlm.system_mode, tlm.adcs_mode = SystemMode.NOMINAL, AdcsMode.NADIR
        tlm.unit_failed[[Unit.MAGNETOMETER, Unit.WHEEL_3]] = True
        tlm.pointing_error = np.radians(0.0421)
        frame.mag_valid, frame.mag_B = True, np.array([21.3e-6, -4.07e-6, 33.0e-6])
        frame.wheel_h[:4] = [0.01, -0.02, 0.0301, 0.0]
        cmd.rod_dipole[:3] = [0.05, -0.1, 0.0]
        tlm.r_est, tlm.nav_sigma[:3], tlm.nav_fix_age = np.array([6.9e6, -1.2e6, 0.3e6]), 1.0, 12.4
        frame.gnss_valid, frame.gnss_sats, frame.gnss_pdop = True, 9, 1.84

        class _Cdh:
            recorder, events = Recorder(1000), 7
            time = SimpleNamespace(state=1, offset=12.3e-9)
        snap = Onboard(tlm, frame, cmd, 4, 3, 0.731, 12.5, 9.75, [0.05, -0.1, 0.0], _Cdh)
        got = {d.name: d.unpack(d.pack(snap)) for d in defs}
        np.testing.assert_allclose(got['ADCS_ATTITUDE']['q_est'], tlm.q_est, atol=1e-7)   # float32
        self.assertEqual(got['ADCS_STATUS']['adcs_mode'], AdcsMode.NADIR)
        self.assertEqual(int(got['ADCS_STATUS']['unit_failed']), (1 << Unit.MAGNETOMETER) | (1 << Unit.WHEEL_3))
        self.assertAlmostEqual(got['ADCS_STATUS']['pointing_error'], 0.0421, delta=0.0015)
        np.testing.assert_allclose(got['ADCS_SENSORS']['mag'], [21300, -4070, 33000], atol=1.0)
        self.assertTrue(np.isnan(got['ADCS_SENSORS']['sun']).all())      # sun sensor invalid
        np.testing.assert_allclose(got['ADCS_ACTUATORS']['wheel_h'], [10, -20, 30.1, 0], atol=0.001)
        self.assertAlmostEqual(got['EPS']['soc'], 0.731, delta=1e-5)
        self.assertTrue(np.isnan(got['ADCS_ESTIMATOR']['sigma_att']).all())   # no covariance
        nav = got['NAV']
        np.testing.assert_allclose(nav['r_est'], [6900.0, -1200.0, 300.0], atol=5e-4)   # km, float32: 0.5 m
        self.assertAlmostEqual(nav['sigma_r'], 3.0 * np.sqrt(3.0), delta=0.05)          # 3σ of 1 m per axis
        self.assertEqual((nav['sats'], nav['fix_age'], nav['time_state']), (9, 12.0, 1))
        self.assertAlmostEqual(nav['pdop'], 1.84, delta=0.005)
        self.assertAlmostEqual(nav['pps_offset'], 12.3, delta=1e-3)


class Clock(unittest.TestCase):
    def test_correlation_recovers_drift_and_reports_the_jitter(self):
        clock, rng = OnboardClock(drift_ppm=20.0, offset_s=3.0), np.random.default_rng(1)
        corr = TimeCorrelation.empty()
        for t in np.r_[np.arange(1000, 1600), np.arange(7000, 7600)]:
            corr.add(clock.obt(t), t + rng.uniform(-0.02, 0.02))
        # slope σ = jitter σ / (√n · spread of t) = 0.0115 / (√1200 · 3000 s) = 0.11 ppm
        self.assertAlmostEqual(corr.drift_ppm, 20.0, delta=0.4)
        self.assertAlmostEqual(corr.residual_s, 0.04 / np.sqrt(12), delta=0.001)   # uniform jitter σ
        self.assertAlmostEqual(float(corr.to_time(clock.obt(20000.0))), 20000.0, delta=0.01)


class Link(unittest.TestCase):
    def test_budget_terms(self):
        link = RadioLink()
        rows = dict(link.budget(500e3, 0.0))
        self.assertAlmostEqual(rows['Free-space loss'], -139.24, delta=0.01)   # 20·log10(4π·500 km / λ)
        self.assertAlmostEqual(link.antenna_gain_db(np.pi / 2) - link.antenna_gain_db(0.0), -3.01, delta=0.01)
        self.assertAlmostEqual(link.antenna_gain_db(np.pi), link.antenna_gain_dbi + link.antenna_floor_db)
        self.assertAlmostEqual(rows['Eb/N0'], sum(v for k, v in rows.items() if k != 'Eb/N0'))

    def test_margin_sets_the_packet_loss(self):
        link = replace(RadioLink(), random_loss=0.0)
        fail = [1 - link.packet_success(link.required_ebn0_db + m, 60) for m in (3, 0, -3)]
        self.assertLess(fail[0], 1e-6)
        self.assertAlmostEqual(fail[1], 1 - (1 - 1e-5) ** 480, delta=5e-4)
        self.assertGreater(fail[2], 0.3)


class RecorderAndArchive(unittest.TestCase):
    def test_recorder_overwrites_the_oldest_housekeeping_and_keeps_events(self):
        rec = Recorder(100)
        for k in range(6):
            rec.store(bytes([k]) * 20)
        rec.store(b'E' * 20, event=True)
        self.assertEqual((rec.used, rec.overwritten), (100, 2))
        self.assertEqual(rec.pop(), b'E' * 20)                 # events play back first
        self.assertEqual(rec.pop(), bytes([2]) * 20)           # then the oldest housekeeping left

    def _archive(self):
        defs = packet_set(4, 3)
        return defs, Archive(defs)

    def test_gaps_duplicates_and_the_current_state(self):
        defs, arch = self._archive()
        status = defs[0]
        tlm = Telemetry()
        tlm.system_mode, tlm.adcs_mode = SystemMode.NOMINAL, AdcsMode.NADIR

        class _Cdh:
            recorder, events = Recorder(1000), 0
            time = SimpleNamespace(state=0, offset=np.nan)
        snap = Onboard(tlm, SensorFrame(), ActuatorCommand(), 4, 3, 0.5, 0.0, 0.0, [0, 0, 0], _Cdh)
        for seq in (0, 1, 4, 5):                               # 2 and 3 lost
            arch.receive(ccsds.encode(status.apid, seq, 100.0 + seq, status.pack(snap)), 100.0 + seq, 5e5)
        self.assertEqual(arch.missing[('ADCS_STATUS', 'rt')], 2)
        self.assertEqual(arch.status.adcs_mode, AdcsMode.NADIR)
        tlm.adcs_mode = AdcsMode.SUN_SAFE                      # an old packet played back later
        arch.receive(ccsds.encode(status.apid | STORED_BIT, 0, 50.0, status.pack(snap)), 106.0, 5e5)
        self.assertEqual(arch.status.adcs_mode, AdcsMode.NADIR)   # does not overwrite "now"
        for apid in (EVENTS.apid, EVENTS.apid | STORED_BIT):    # one event, real time and playback
            data = EVENTS.struct.pack(9, 3, 4, 2)
            arch.receive(ccsds.encode(apid, 0, 101.0, data), 107.0, 5e5)
        self.assertEqual(len(arch.events), 1)
        d = arch.downlink(108.0, 'Svalbard', 99.0, np.zeros(3), np.zeros(3))
        self.assertEqual([e.counter for e in d.events], [9])
        self.assertTrue(np.isnan(d.status.soc))                # no power packet this contact
        self.assertIsNone(arch.downlink(108.0, 'Svalbard', 107.5, np.zeros(3), np.zeros(3)))  # no status yet

    def test_a_corrupted_packet_is_counted_not_decoded(self):
        _, arch = self._archive()
        raw = bytearray(ccsds.encode(0x20, 0, 1.0, bytes(6)))
        raw[8] ^= 0x10
        arch.receive(bytes(raw), 1.0, 5e5)
        self.assertEqual((arch.rejected, len(arch.rows['EPS'])), (1, 0))


@unittest.skipIf(os.environ.get('NGC_QUICK'), 'flies a contact')
class FlownContact(unittest.TestCase):
    """The chain in a run: phase 4 from the start of the reference orbit reaches Svalbard."""

    @classmethod
    def setUpClass(cls):
        from spacecraft_ngc.ops.phases import mission_config
        from spacecraft_ngc.simulation import run_simulation
        from spacecraft_ngc.verification import flight_config
        cfg = replace(mission_config(flight_config(), 4, 4), duration_s=1700.0)
        cls.r = run_simulation(cfg, rng=np.random.default_rng(3))
        cls.cfg, cls.r_cfg_drift = cfg, cfg.cdh.clock_drift_ppm

    def test_the_ground_sees_what_the_spacecraft_did(self):
        r, a = self.r, self.r.archive
        self.assertTrue(any('AOS Svalbard' in text for _, text in r.ops_log))
        t, soc, rt = a.series('EPS', 'soc')
        self.assertGreater(rt.sum(), 200)                      # a contact of real time at 1 Hz
        self.assertGreater((~rt).sum(), 100)                   # and the recording played back
        truth = np.interp(t, r.t, r.soc_hist)
        self.assertLess(np.max(np.abs(soc - truth)), 2e-4)
        t, mode, _ = a.series('ADCS_STATUS', 'adcs_mode')
        logged = np.searchsorted(r.t, t + 1e-3) - 1              # the last logged step at or before t
        np.testing.assert_array_equal(mode, r.adcs_mode_hist[logged.clip(0)])

    def test_counts_close(self):
        s, tot = self.r.cdh_stats, self.r.archive.totals()
        arrived = s['sent_rt'] + s['sent_playback'] - s.get('lost_rt', 0) - s.get('lost_playback', 0)
        self.assertEqual(tot['rt'] + tot['playback'] + tot['rejected'], arrived)
        self.assertEqual(s['recorded'], s['sent_playback'] + s['backlog_packets'] + s['overwritten'])

    def test_time_tags_are_dated_to_the_jitter(self):
        # One pass fixes the drift only to a few ppm (slope σ ≈ 0.0115 s / (√420 · 121 s) ≈ 4.6 ppm),
        # but inside and near the pass the fitted line still dates packets to about the jitter.
        a = self.r.archive
        obt = np.array([row[0] for rows in a.rows.values() for row in rows])
        t_true = obt / (1.0 + self.r_cfg_drift * 1e-6)
        self.assertLess(np.max(np.abs(a.to_time(obt) - t_true)), 0.05)

    def test_the_data_budget_predicts_the_flown_recorder(self):
        from spacecraft_ngc.analysis.data_budget import STEP_S, data_budget
        b = data_budget(self.cfg, days=0.05)
        diff = self.r.recorder_hist - np.interp(self.r.t, b.t, b.fill)
        # The budget's 10 s step can start playback up to one step early or late: 10 s × 720 B/s.
        self.assertLess(np.max(np.abs(diff)), STEP_S * (b.link_Bps - b.rt_Bps) + 1024)
        self.assertLess(np.sqrt(np.mean(diff ** 2)), 1536)



class NoStation(unittest.TestCase):
    def test_a_run_without_stations_has_nothing_to_trend(self):
        # Every plain run (no mission) reaches the Trends page with an empty archive
        from spacecraft_ngc.ops.trending import trends
        from spacecraft_ngc.simulation import SimConfig, run_simulation
        r = run_simulation(replace(SimConfig(), duration_s=120.0, dt_out=5.0), rng=np.random.default_rng(0))
        self.assertFalse(any(r.archive.rows.values()))
        self.assertEqual(trends(r), [])


if __name__ == '__main__':
    unittest.main()
