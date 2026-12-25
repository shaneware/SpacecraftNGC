"""
Command and data handling (C&DH): the on-board computer that turns the flight software's
state into packets, records them, and hands them to the radio.

Every step:

  1. Sample.  Every `stored_period_s` the C&DH builds one of each housekeeping packet and
     writes it to the recorder.  While a station is in view it also builds a real-time set
     every `rt_period_s`.  Each flight-software event becomes an event packet, recorded and,
     in contact, also sent at once.
  2. Transmit.  The radio sends what the link rate allows this step: real-time packets
     first, then playback of the recorder (events before housekeeping, oldest first).
     Playback starts once the station is above `playback_min_elevation_deg`: below that the
     margin is thin (link.py) and a lost playback packet is lost for good, because the
     recorder deletes what it has sent.
  3. Each packet crosses the link: lost outright (interference, fades), received with bit
     errors (the ground's CRC check rejects it), or received intact.

The recorder is a fixed amount of memory.  When it is full the oldest housekeeping is
overwritten.  Events are kept in preference: they are small, and they are what the ground
most needs after a gap.

Sizing (CDH-001, analysis/data_budget.py): the recorder must hold the data of the longest
gap between contacts, and the contacts must carry a day's recording.
"""

from collections import Counter, deque
from dataclasses import dataclass, field

import numpy as np

from ..fsw.messages import FswEvent
from ..ops.ground import elevation_deg, site_eci
from ..params import param
from ..utils.quaternions import quat_rotate
from . import ccsds
from .clock import C_M_S, OnboardClock, TimeService, TimeServiceConfig
from .housekeeping import EVENTS, STORED_BIT, packet_set
from .link import RadioLink


@dataclass(frozen=True)
class CdhConfig:
    rt_period_s: float = param(1.0, 'Real-time housekeeping every (s)')
    stored_period_s: float = param(10.0, 'Recorded housekeeping every (s)')
    recorder_kib: float = param(2048.0, 'Recorder size (KiB)')
    playback_min_elevation_deg: float = param(10.0, 'Play back above elevation (deg)')
    clock_drift_ppm: float = param(20.0, 'On-board clock drift (ppm)')
    tx_latency_s: float = param(0.02, 'Mean time-stamp-to-transmit delay (s)',
                                'uniform from 0 to twice this; the ground removes the mean')
    link: RadioLink = field(default_factory=RadioLink)
    time_service: TimeServiceConfig = field(default_factory=TimeServiceConfig)   # GNSS-disciplined time
    antenna_axis: tuple = None   # body axis of the antenna; None: the payload boresight (nadir face)


def antenna_axis(cfg) -> np.ndarray:
    """Unit body axis of the telemetry antenna: by default on the imager's (nadir) face."""
    c = cfg.cdh
    axis = c.antenna_axis if c.antenna_axis is not None else (
        cfg.payload.boresight if cfg.payload is not None else (0.0, 0.0, -1.0))
    return np.asarray(axis, float) / np.linalg.norm(axis)


def data_rates(defs, c: CdhConfig) -> tuple[float, float]:
    """(recorded, real-time) housekeeping bytes per second, headers included."""
    set_bytes = sum(d.size + ccsds.OVERHEAD_BYTES for d in defs)
    return set_bytes / c.stored_period_s, set_bytes / c.rt_period_s


class Onboard:
    """What the C&DH can read when it builds a packet.  Housekeeping fields name these
    attributes (housekeeping.Field.source)."""

    def __init__(self, tlm, frame, cmd, n_wheels, n_rods, soc, p_in, load, rod_meas, cdh, transmitting=False,
                 wheel_on=()):
        self.tlm, self.frame, self.cmd = tlm, frame, cmd
        self.transmitting = int(transmitting)
        self.wheel_switch_mask = sum(1 << i for i, on in enumerate(wheel_on) if on)
        self.soc, self.p_in, self.load, self.rod_meas = soc, p_in, load, rod_meas
        self.wheel_h = frame.wheel_h[:n_wheels]
        self.wheel_torque_cmd = cmd.wheel_motor_torque[:n_wheels]
        self.wheel_drag = tlm.wheel_drag[:n_wheels]
        self.rod_cmd = cmd.rod_dipole[:n_rods]
        self.recorder_used = cdh.recorder.used
        self.overwritten = cdh.recorder.overwritten % 65535
        self.event_count = cdh.events % 65535
        self.time_state, self.pps_offset = cdh.time.state, cdh.time.offset

    @property
    def unit_failed_mask(self) -> int:
        return sum(1 << u for u, failed in enumerate(self.tlm.unit_failed) if failed)

    @property
    def power_off_mask(self) -> int:
        return sum(1 << u for u, off in enumerate(self.cmd.unit_power_off) if off)

    @property
    def valid_mask(self) -> int:
        f = self.frame
        return sum(1 << k for k, ok in enumerate((f.imu_valid, f.mag_valid, f.sun_valid, f.star_valid, f.css_valid))
                   if ok)

    def _valid(self, value, ok):
        return np.asarray(value, float) if ok else np.full(len(value), np.nan)

    @property
    def mag_B(self):
        return self._valid(self.frame.mag_B, self.frame.mag_valid)

    @property
    def sun_s(self):
        return self._valid(self.frame.sun_s, self.frame.sun_valid)

    @property
    def star_q(self):
        return self._valid(self.frame.star_q, self.frame.star_valid)

    def _sigma(self, first):
        """1σ of three error-state elements from the covariance's diagonal.  The covariance
        is sent as the upper triangle row by row: element (i, i) is at 6i − i(i−1)/2."""
        if not self.tlm.has_cov:
            return np.full(3, np.nan)
        return np.sqrt([self.tlm.cov[6 * i - i * (i - 1) // 2] for i in range(first, first + 3)])

    @property
    def gnss_pdop(self) -> float:
        return float(self.frame.gnss_pdop) if self.frame.gnss_valid else np.nan

    @property
    def nav_sigma_r3(self) -> float:
        return 3.0 * float(np.linalg.norm(self.tlm.nav_sigma[:3]))

    @property
    def sigma_att(self):
        return self._sigma(0)

    @property
    def sigma_bias(self):
        return self._sigma(3)


class _Event:
    def __init__(self, counter, kind, arg, detail):
        self.counter, self.kind, self.arg, self.detail = counter, kind, arg, detail


class Recorder:
    """On-board packet store: two first-in, first-out queues sharing one memory."""

    def __init__(self, capacity_bytes: int):
        self.capacity = int(capacity_bytes)
        self.events, self.hk = deque(), deque()
        self.used = 0
        self.overwritten = 0
        self.peak = 0

    def store(self, raw: bytes, event: bool = False):
        (self.events if event else self.hk).append(raw)
        self.used += len(raw)
        while self.used > self.capacity:
            victim = self.hk if self.hk else self.events
            self.used -= len(victim.popleft())
            self.overwritten += 1
        self.peak = max(self.peak, self.used)

    def peek(self) -> bytes | None:
        q = self.events or self.hk
        return q[0] if q else None

    def pop(self) -> bytes:
        raw = (self.events or self.hk).popleft()
        self.used -= len(raw)
        return raw

    def __len__(self):
        return len(self.events) + len(self.hk)


@dataclass(frozen=True)
class Received:
    """One packet as it reaches the ground antenna."""
    raw: bytes
    t_rx: float          # arrival time, ground clock (true time here)
    range_m: float       # spacecraft to station, from orbit determination


class Cdh:
    def __init__(self, cfg, rng: np.random.Generator):
        c = cfg.cdh
        self.c, self.link, self.rng, self.epoch_jd = c, c.link, rng, cfg.epoch_jd
        self.n_wheels, self.n_rods = len(cfg.wheels.wheels), len(cfg.magnetorquers.rods)
        self.defs = packet_set(self.n_wheels, self.n_rods)
        self.clock = OnboardClock(c.clock_drift_ppm)
        # Beside the free-running counter that tags packets (Phase 6), a time service locked
        # to the GNSS receiver's pulse: one run compares ground correlation with GNSS time.
        rx = next((s for s in cfg.sensors if s.kind == 'gnss' and s.enabled), None)
        a = cfg.orbital_elements.sma_km * 1e3
        self.time = TimeService(c.time_service, c.clock_drift_ppm, 2.0 * np.pi * np.sqrt(a ** 3 / 3.986004418e14),
                                rx.time_sigma_ns * 1e-9 if rx is not None else None, rng.spawn(1)[0])
        self.axis = antenna_axis(cfg)
        self.recorder = Recorder(c.recorder_kib * 1024)
        self.seq: Counter = Counter()
        self.rt_queue: deque = deque()
        self.events = 0
        self.stats: Counter = Counter()
        self.margin_db = np.nan          # last step in contact; NaN out of contact
        self.elevation_deg = np.nan
        self._next_rt = 0.0
        self._next_stored = 0.0
        self._credit = 0.0

    # ---- 1. sample
    def _packet(self, apid: int, t: float, data: bytes) -> bytes:
        seq = self.seq[apid]
        self.seq[apid] += 1
        return ccsds.encode(apid, seq, self.clock.obt(t), data)

    @staticmethod
    def _due(t, next_t, period):
        """(due now, next time): sample on a fixed grid, whatever the control step."""
        if t + 1e-9 < next_t:
            return False, next_t
        while next_t <= t + 1e-9:
            next_t += period
        return True, next_t

    def sample(self, t, transmitting, tlm, frame, cmd, soc, p_in, load, rod_meas, wheel_on=()):
        self.time.step(t, bool(frame.gnss_valid), bool(frame.gnss_fresh))
        stored, self._next_stored = self._due(t, self._next_stored, self.c.stored_period_s)
        rt, self._next_rt = self._due(t, self._next_rt, self.c.rt_period_s)
        rt = rt and transmitting
        if stored or rt:
            snap = Onboard(tlm, frame, cmd, self.n_wheels, self.n_rods, soc, p_in, load, rod_meas, self, transmitting,
                           wheel_on)
            for d in self.defs:
                data = d.pack(snap)
                if stored:
                    self.recorder.store(self._packet(d.apid | STORED_BIT, t, data))
                    self.stats['recorded'] += 1
                if rt:
                    self.rt_queue.append(self._packet(d.apid, t, data))
        for kind, arg, detail in zip(tlm.event_kind, tlm.event_arg, tlm.event_detail):
            if kind == FswEvent.NONE:
                continue
            self.events += 1
            data = EVENTS.pack(_Event(self.events % 65536, int(kind), int(arg), int(detail)))
            self.recorder.store(self._packet(EVENTS.apid | STORED_BIT, t, data), event=True)
            self.stats['recorded'] += 1
            if transmitting:
                self.rt_queue.append(self._packet(EVENTS.apid, t, data))

    # ---- 2, 3. transmit and cross the link
    def transmit(self, t, dt, station, r, q) -> list[Received]:
        if station is None:
            self.rt_queue.clear()
            self._credit, self.margin_db, self.elevation_deg = 0.0, np.nan, np.nan
            return []
        site = site_eci(station.lat_deg, station.lon_deg, station.alt_m, t, self.epoch_jd)
        los = site - r
        range_m = float(np.linalg.norm(los))
        off_axis = float(np.arccos(np.clip(quat_rotate(q, self.axis) @ los / range_m, -1.0, 1.0)))
        ebn0 = self.link.ebn0_db(range_m, off_axis)
        self.margin_db = ebn0 - self.link.required_ebn0_db
        self.elevation_deg = elevation_deg(site, r)
        rate = self.link.bytes_per_s
        self._credit = min(self._credit + rate * dt, rate * max(dt, 1.0))   # unused time is not saved up
        out = []
        while self.rt_queue and self._credit >= len(self.rt_queue[0]):
            raw = self.rt_queue.popleft()
            self._credit -= len(raw)
            out.append(self._cross(raw, t, ebn0, range_m, 'rt'))
        if self.elevation_deg >= self.c.playback_min_elevation_deg:
            while self.recorder.peek() is not None and self._credit >= len(self.recorder.peek()):
                raw = self.recorder.pop()
                self._credit -= len(raw)
                out.append(self._cross(raw, t, ebn0, range_m, 'playback'))
        return [x for x in out if x is not None]

    def _cross(self, raw, t, ebn0, range_m, kind) -> Received | None:
        self.stats[f'sent_{kind}'] += 1
        if self.rng.random() < self.link.random_loss:
            self.stats[f'lost_{kind}'] += 1
            return None
        n_bits = 8 * len(raw)
        flips = int(self.rng.binomial(n_bits, self.link.ber(ebn0)))
        if flips:
            self.stats[f'corrupted_{kind}'] += 1
            b = bytearray(raw)
            for bit in self.rng.choice(n_bits, size=min(flips, n_bits), replace=False):
                b[bit // 8] ^= 1 << (bit % 8)
            raw = bytes(b)
        latency = self.rng.uniform(0.0, 2.0 * self.c.tx_latency_s)
        return Received(raw, t + latency + range_m / C_M_S, range_m)
