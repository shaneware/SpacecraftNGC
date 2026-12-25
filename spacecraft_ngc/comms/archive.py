"""
The ground's telemetry archive: everything mission control has received, decoded and dated.

For each packet that reaches a station the ground:

  1. checks it (ccsds.decode): a packet with a bad CRC is counted and dropped, never decoded;
  2. finds gaps: per APID, a jump in the sequence count means packets were lost;
  3. dates it: real-time packets give (on-board time, transmit time) pairs, and a line fitted
     through them converts any on-board time to UTC (clock.py);
  4. files it by packet and field, marked real time or playback.

Operators work from two views of it:

  • The current state (`status`): only from real-time packets.  A playback packet can be
    hours old, so letting it overwrite "now" would show the spacecraft as it was.
  • The record (`series`): every packet, both streams merged in time order, for trending.

Events carry an on-board counter, so the same event received in real time and again in
playback is filed once.
"""

from collections import Counter
from dataclasses import dataclass, replace

import numpy as np

from ..fsw.messages import UNITS, AdcsMode, SystemMode
from . import ccsds
from .clock import C_M_S, TimeCorrelation
from .housekeeping import EVENTS, STORED_BIT


@dataclass(frozen=True)
class Status:
    """The spacecraft's state as the latest real-time packets report it."""
    t: float                     # when it was received
    system_mode: SystemMode
    adcs_mode: AdcsMode
    unit_failed: np.ndarray      # (UNITS,) bool
    soc: float                   # NaN until a power packet has been received in this contact


@dataclass(frozen=True)
class Event:
    counter: int
    obt: float                   # on-board time it was raised
    kind: int
    arg: int
    detail: int


@dataclass(frozen=True)
class Downlink:
    """What the operator has to work with during a contact."""
    t: float
    station: str
    status: Status
    events: tuple                # Events first received since the last Downlink
    r: np.ndarray                # orbit determination (here, the true state)
    v: np.ndarray


class Archive:
    def __init__(self, defs, tx_latency_s: float = 0.0):
        self.defs = {d.apid: d for d in (*defs, EVENTS)}
        self.rows = {d.name: [] for d in self.defs.values()}    # name -> [(obt, realtime, values)]
        self.received: Counter = Counter()        # (name, 'rt' | 'playback') -> packets
        self.missing: Counter = Counter()         # (name, 'rt' | 'playback') -> packets found missing
        self.rejected = 0                         # failed the CRC or the header checks
        self.correlation = TimeCorrelation.empty()
        self.latency = tx_latency_s
        self.status: Status | None = None
        self.events: dict[int, Event] = {}
        self._last_seq: dict[int, int] = {}
        self._eps = (-np.inf, np.nan)             # (received, state of charge)
        self._fresh: list[Event] = []

    def receive(self, raw: bytes, t_rx: float, range_m: float):
        try:
            p = ccsds.decode(raw)
        except ccsds.PacketError:
            self.rejected += 1
            return
        d = self.defs.get(p.apid & ~STORED_BIT)
        if d is None:
            self.rejected += 1
            return
        stream = 'playback' if p.apid & STORED_BIT else 'rt'
        key = (d.name, stream)
        self.received[key] += 1
        if p.apid in self._last_seq:
            self.missing[key] += ccsds.seq_gap(self._last_seq[p.apid], p.seq)
        self._last_seq[p.apid] = p.seq
        values = d.unpack(p.data)
        self.rows[d.name].append((p.obt, stream == 'rt', values))
        if stream == 'rt':
            self.correlation.add(p.obt, t_rx - range_m / C_M_S - self.latency)
        if d is EVENTS:
            n = int(values['counter'])
            if n not in self.events:
                e = Event(n, p.obt, int(values['kind']), int(values['arg']), int(values['detail']))
                self.events[n] = e
                self._fresh.append(e)
        elif stream == 'rt' and d.name == 'EPS':
            self._eps = (t_rx, values['soc'])
        elif stream == 'rt' and d.name == 'ADCS_STATUS':
            mask = int(values['unit_failed'])
            self.status = Status(t_rx, SystemMode(int(values['system_mode'])), AdcsMode(int(values['adcs_mode'])),
                                 np.array([bool(mask >> u & 1) for u in range(UNITS)]), np.nan)

    def downlink(self, t, station, aos_t, r, v) -> Downlink | None:
        """The operator's view, once a real-time status has arrived in this contact.  Values
        from an earlier contact are hours old, so a power reading counts only if it came in
        this contact."""
        if station is None or self.status is None or self.status.t < aos_t:
            return None
        t_eps, soc = self._eps
        status = replace(self.status, soc=soc if t_eps >= aos_t else np.nan)
        events, self._fresh = tuple(sorted(self._fresh, key=lambda e: e.counter)), []
        return Downlink(t, station, status, events, r.copy(), v.copy())

    # ---- the record
    def to_time(self, obt):
        return self.correlation.to_time(obt)

    def series(self, name: str, field: str):
        """(t, values, realtime) of one field, both streams in time order.  t is UTC (s from
        the epoch) by the current time correlation; values is (n,) or (n, k)."""
        rows = sorted(self.rows[name], key=lambda x: x[0])
        if not rows:
            k = self.packet(name).field(field).n
            return np.zeros(0), (np.zeros((0, k)) if k > 1 else np.zeros(0)), np.zeros(0, bool)
        obt = np.array([x[0] for x in rows])
        return (self.to_time(obt), np.array([x[2][field] for x in rows]), np.array([x[1] for x in rows]))

    def packet(self, name: str):
        return next(d for d in self.defs.values() if d.name == name)

    def totals(self) -> dict:
        def total(c, stream):
            return sum(n for (_, s), n in c.items() if s == stream)
        return {'rt': total(self.received, 'rt'), 'playback': total(self.received, 'playback'),
                'rt_missing': total(self.missing, 'rt'), 'playback_missing': total(self.missing, 'playback'),
                'rejected': self.rejected, 'events': len(self.events)}
