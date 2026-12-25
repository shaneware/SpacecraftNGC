"""
Data budget: does the recorder hold what the spacecraft records between contacts, and do the
contacts carry it all home?  (MIS-006, CDH-001, CDH-002)

The analysis needs only geometry, not a full simulation:

  1. Predict the orbit for two days and find every contact with the mission's stations.
  2. At each step of a contact, assume the spacecraft points at nadir (its attitude for most
     of the mission) and compute the link margin from the range and the antenna's angle to
     the station (comms/link.py).
  3. Run the recorder as a queue.  It fills at the recorded rate all the time.  In contact,
     above the playback elevation, it drains at the link rate minus the real-time stream.
  4. From the queue, find how long each byte waits before it reaches the ground: the byte
     recorded at time t, when R(t) bytes had been recorded, arrives when the played-back
     total P reaches R(t).  First in, first out.

What it reports:

  • The largest backlog: the recorder must hold it with margin (CDH-001), or the oldest data
    are overwritten before a station sees them.  It is larger than the recording of the
    longest gap between contacts, because passes too low to play back let data pile up
    across several gaps.
  • The daily recording against the daily playback capacity.  If the recording is larger,
    the backlog grows without limit, however large the recorder.
  • The worst wait from recording to the ground (MIS-006).
  • The lowest margin above the playback elevation (CDH-002).

It leaves out events (a few bytes each), packets lost on the link (0.2%, recovered by no one:
gaps in the record), and attitudes other than nadir (sun-safe: link.py).  The flown run on
the Telemetry page checks those.
"""

from dataclasses import dataclass, field

import numpy as np

from ..comms import ccsds
from ..comms.cdh import antenna_axis, data_rates
from ..comms.housekeeping import packet_set
from ..fsw import guidance as g
from ..fsw.uplink import fsw_params
from ..ops.ground import GROUND_STATIONS, elevation_deg, site_eci
from ..params import param
from ..physics.orbit import elements_to_eci
from ..simulation import SimConfig
from ..utils.frames import sun_vector_eci
from ..utils.quaternions import quat_rotate
from .base import Analysis, AnalysisResult, Progress

STEP_S = 10.0
MARGIN_REQ_DB = 3.0            # CDH-002
RECORDER_MARGIN = 2.0          # CDH-001: hold twice the longest gap's recording
LATENCY_REQ_S = 86400.0        # MIS-006


@dataclass(frozen=True)
class Contact:
    station: str
    aos: float
    los: float
    max_elevation_deg: float
    playback_s: float          # time above the playback elevation
    min_margin_db: float       # lowest margin above the playback elevation (NaN: never above it)

    @property
    def duration_s(self) -> float:
        return self.los - self.aos


@dataclass(frozen=True)
class DataBudget:
    t: np.ndarray              # s from the epoch
    fill: np.ndarray           # recorder bytes in use
    elevation: np.ndarray      # deg; NaN out of contact
    margin_db: np.ndarray      # nadir pointing; NaN out of contact
    latency_s: np.ndarray      # wait from recording to the ground of data recorded at t (inf: not delivered)
    contacts: tuple
    capacity_bytes: float
    recorded_Bps: float
    rt_Bps: float
    link_Bps: float
    playback_min_elevation_deg: float
    overwritten_bytes: float
    days: float

    @property
    def gaps(self) -> list[tuple[float, float]]:
        """(start, length) of each gap between contacts."""
        c = self.contacts
        return [(a.los, b.aos - a.los) for a, b in zip(c, c[1:])]

    @property
    def longest_gap_s(self) -> float:
        return max((length for _, length in self.gaps), default=np.inf)

    @property
    def gap_bytes(self) -> float:
        """Recorded over the longest gap."""
        return self.longest_gap_s * self.recorded_Bps

    @property
    def peak_backlog_bytes(self) -> float:
        return float(self.fill.max())

    @property
    def recorder_margin(self) -> float:
        """Capacity over the largest backlog (CDH-001)."""
        return self.capacity_bytes / self.peak_backlog_bytes

    @property
    def daily_recorded_bytes(self) -> float:
        return self.recorded_Bps * 86400.0

    @property
    def daily_playback_bytes(self) -> float:
        """What the link can play back in a day's contacts above the playback elevation."""
        return sum(c.playback_s for c in self.contacts) / self.days * (self.link_Bps - self.rt_Bps)

    @property
    def max_latency_s(self) -> float:
        """Worst wait for data recorded in the first half of the span (the rest has had less
        time to come down)."""
        first = self.t <= self.t[-1] / 2.0
        return float(np.max(self.latency_s[first]))

    @property
    def min_margin_db(self) -> float:
        return float(np.nanmin([c.min_margin_db for c in self.contacts]))

    def summary(self) -> str:
        return (f'largest backlog {self.peak_backlog_bytes / 1024:.0f} KiB (recorder {self.recorder_margin:.1f}×), '
                f'longest gap {self.longest_gap_s / 3600:.1f} h; daily {self.daily_recorded_bytes / 2**20:.1f} MiB recorded, '
                f'{self.daily_playback_bytes / 2**20:.1f} MiB playback; worst wait '
                f'{self.max_latency_s / 3600:.1f} h; lowest margin {self.min_margin_db:.1f} dB')


def data_budget(cfg: SimConfig, stations=None, days: float = 2.0) -> DataBudget:
    c, link = cfg.cdh, cfg.cdh.link
    if stations is None:
        stations = getattr(cfg.ground, 'stations', ()) or tuple(GROUND_STATIONS.values())[:2]
    defs = packet_set(len(cfg.wheels.wheels), len(cfg.magnetorquers.rods))
    rec_Bps, rt_Bps = data_rates(defs, c)
    play_Bps = link.bytes_per_s - rt_Bps
    if play_Bps <= 0:
        raise ValueError(f'the real-time stream ({rt_Bps:.0f} B/s) fills the link ({link.bytes_per_s:.0f} B/s)')
    layout = g.Layout(fsw_params(cfg))
    axis = antenna_axis(cfg)
    capacity = c.recorder_kib * 1024.0

    n = int(days * 86400.0 / STEP_S) + 1
    t = np.arange(n) * STEP_S
    elev, margin, fill = np.full(n, np.nan), np.full(n, np.nan), np.zeros(n)
    where = [''] * n
    played = np.zeros(n)                     # cumulative bytes played back
    r, v = elements_to_eci(cfg.orbital_elements)
    level = drained = lost = 0.0
    for k in range(n):
        tk = t[k]
        for st in stations:
            site = site_eci(st.lat_deg, st.lon_deg, st.alt_m, tk, cfg.epoch_jd)
            e = elevation_deg(site, r)
            if e >= st.min_elevation_deg:
                los = site - r
                q = g.nadir(layout, r, sun_vector_eci(tk, cfg.epoch_jd))
                off = np.arccos(np.clip(quat_rotate(q, axis) @ los / np.linalg.norm(los), -1.0, 1.0))
                elev[k], margin[k], where[k] = e, link.margin_db(float(np.linalg.norm(los)), off), st.name
                break
        if k:
            level += rec_Bps * STEP_S
            if elev[k] >= c.playback_min_elevation_deg:
                out = min(level, play_Bps * STEP_S)
                level -= out
                drained += out
            if level > capacity:
                lost += level - capacity
                level = capacity
        fill[k], played[k] = level, drained
        r, v = g.predict(r, v, STEP_S)

    contacts = []
    k = 0
    while k < n:
        if not where[k]:
            k += 1
            continue
        j = k
        while j + 1 < n and where[j + 1] == where[k]:
            j += 1
        e, m = elev[k:j + 1], margin[k:j + 1]
        above = e >= c.playback_min_elevation_deg
        contacts.append(Contact(where[k], t[k], t[j] + STEP_S, float(e.max()), float(above.sum() * STEP_S),
                                float(m[above].min()) if above.any() else np.nan))
        k = j + 1

    # First in, first out: the byte recorded at t arrives at the first step whose played-back
    # total reaches the total recorded by t.  `played` only grows, so a binary search finds it.
    recorded = rec_Bps * t
    first = np.searchsorted(played, recorded - 1e-6, side='left')
    delivered_at = np.where(first < n, t[np.minimum(first, n - 1)], np.inf)
    latency = delivered_at - t if not lost else np.full(n, np.inf)
    return DataBudget(t, fill, elev, margin, latency, tuple(contacts), capacity, rec_Bps, rt_Bps,
                      link.bytes_per_s, c.playback_min_elevation_deg, lost, days)


@dataclass(frozen=True)
class DataBudgetAnalysis(Analysis):
    """Recorder and downlink over two days of contacts."""
    name = 'Data Budget'
    group = 'Operations'
    icon = '⇅'
    done_status = 'Data budget complete.'

    days: float = param(2.0, 'Days of contacts')

    def running_status(self) -> str:
        return 'Data budget: predicting contacts…'

    def topic(self, cfg: SimConfig) -> str:
        return 'data_budget'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        from ..simulation import run_simulation
        b = data_budget(cfg, days=self.days)
        progress(0.5, 'Data budget: flying the configured run…')
        nominal = run_simulation(cfg, rng=np.random.default_rng(0))
        return AnalysisResult(nominal=nominal, data_budget=b, summary=f'  |  Data budget: {b.summary()}')
