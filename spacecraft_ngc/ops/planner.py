"""
Imaging pass planning: which targets the spacecraft can image, and when.

The ground predicts the orbit forward from its latest orbit determination (here, the
state at the contact; a real ground uses tracking or downlinked GNSS) and searches for
moments where a target is
  • within reach: off-nadir angle ≤ the agility limit, less a margin for prediction error;
  • lit: the Sun at least min_sun_elev above the target's horizon (optical imaging);
  • clear of the keep-outs: star tracker away from the Sun and Earth, imager away from
    the Sun, at the attitude the flight software will choose;
  • reachable in time: the slew from nadir, plus settling, fits in imaging_lead.

Each candidate's midpoint is the time of closest approach to the ground track.  The
command is time-tagged to start the slew imaging_lead seconds before the window, so the
attitude has settled when the payload turns on.  The slew is often larger than the
off-nadir angle: the yaw changes too, from 'array toward the Sun' to 'track axis along
the ground track'.

The flight software checks the same conditions again when the command runs (flight.py):
the ground plans, the spacecraft protects itself.
"""

from dataclasses import dataclass

import numpy as np

from ..fsw import guidance as g
from ..utils.frames import sun_vector_eci
from .ground import ImagingTarget

PLAN_STEP_S = 10.0
OFF_NADIR_MARGIN_DEG = 2.0       # planning margin for orbit-prediction error
MIN_SUN_ELEVATION_DEG = 15.0
SEPARATION_S = 300.0             # between windows: time to settle back to nadir
# Settling after the slew's braking, to within the 0.1° of ADCS-002.  Measured on RefSat-6
# (Standard fidelity): 20 s after a 48° slew.  10 s of margin on top.
SETTLE_S = 30.0


@dataclass(frozen=True)
class Window:
    target: ImagingTarget
    t_mid: float
    off_nadir_deg: float
    duration_s: float
    exec_time: float             # slew start: t_mid − duration/2 − lead

    @property
    def t_end(self) -> float:
        return self.t_mid + 0.5 * self.duration_s

    def overlaps(self, other: 'Window') -> bool:
        """True if the two need the spacecraft at once: slew start to window end, plus the separation."""
        return self.exec_time < other.t_end + SEPARATION_S and other.exec_time < self.t_end + SEPARATION_S


def _sites(targets, t, epoch_jd) -> np.ndarray:
    return np.array([g.site_eci(np.radians(x.lat_deg), np.radians(x.lon_deg), x.alt_m, t, epoch_jd)
                     for x in targets])


def slew_angle(layout: g.Layout, r, v, t_exec, t_start, site_start, epoch_jd) -> float:
    """Angle (rad) from the nadir attitude at the slew start to the target attitude at the window start."""
    q0 = g.nadir(layout, r, sun_vector_eci(t_exec, epoch_jd))
    r1, v1 = g.predict(r, v, t_start - t_exec)
    q1, _ = g.sunward_ground_target(layout, r1, v1, site_start, sun_vector_eci(t_start, epoch_jd))
    return 2.0 * float(np.arccos(min(1.0, abs(float(q0 @ q1)))))     # |q0·q1| = cos(θ/2); q and −q alike


def find_windows(r, v, t0, horizon_s, targets, epoch_jd, layout: g.Layout, max_off_nadir_deg,
                 duration_s, lead_s, slew_rate, slew_accel) -> list[Window]:
    """Every feasible window in [t0, t0 + horizon], earliest first.  Slew limits in rad/s and rad/s²."""
    targets = list(targets)
    n = int(horizon_s / PLAN_STEP_S)
    times, states = [], []
    for _ in range(n + 1):
        times.append(t0)
        states.append((r, v))
        r, v = g.predict(r, v, PLAN_STEP_S)
        t0 += PLAN_STEP_S
    angles = np.zeros((len(times), len(targets)))
    for i, (t, (ri, _)) in enumerate(zip(times, states)):
        los = _sites(targets, t, epoch_jd) - ri
        nadir = -ri / np.linalg.norm(ri)
        angles[i] = np.degrees(np.arccos(np.clip(los @ nadir / np.linalg.norm(los, axis=1), -1.0, 1.0)))
    limit = max_off_nadir_deg - OFF_NADIR_MARGIN_DEG
    out = []
    for j, target in enumerate(targets):
        a = angles[:, j]
        for i in range(1, len(times) - 1):
            if not (a[i] <= a[i - 1] and a[i] < a[i + 1] and a[i] <= limit):
                continue
            t, (ri, vi) = times[i], states[i]
            site = _sites([target], t, epoch_jd)[0]
            sun = sun_vector_eci(t, epoch_jd)
            if np.degrees(np.arcsin(site @ sun / np.linalg.norm(site))) < MIN_SUN_ELEVATION_DEG:
                continue
            q, _ = g.sunward_ground_target(layout, ri, vi, site, sun)
            if min(g.keep_out_margins(layout, q, ri, sun)) < 0.0:
                continue
            t_start = t - 0.5 * duration_s
            t_exec = t_start - lead_s
            r_exec, v_exec = g.predict(ri, vi, t_exec - t)
            theta = slew_angle(layout, r_exec, v_exec, t_exec, t_start,
                               _sites([target], t_start, epoch_jd)[0], epoch_jd)
            if g.slew_time(theta, slew_rate, slew_accel) + SETTLE_S > lead_s:
                continue
            out.append(Window(target, t, float(a[i]), duration_s, t_exec))
    return sorted(out, key=lambda w: w.t_mid)


def choose(windows, earliest_exec: float, most: int, taken=()) -> list[Window]:
    """
    Greedy: the earliest windows that start after earliest_exec and overlap neither each
    other nor a window already uplinked (`taken`).  Replanning from a newer orbit moves a
    window's predicted time by a few seconds, so the same pass is recognized by overlap,
    not by an exact time.
    """
    chosen = []
    for w in windows:
        if len(chosen) >= most:
            break
        if w.exec_time >= earliest_exec and not any(w.overlaps(x) for x in (*taken, *chosen)):
            chosen.append(w)
    return chosen
