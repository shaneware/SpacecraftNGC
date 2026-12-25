"""
Trending: what an operations team watches between anomalies, from received telemetry only.

Three tools, each answering a different question:

  Limit checks — is anything out of family now?  Each parameter has a caution (yellow)
  and an action (red) limit.  Yellow means look at it today; red means act now.  Limits
  sit inside the flight software's own fault thresholds, so the ground sees a problem
  before FDIR acts on it.

  Expected against measured — is a value what the design predicts?  The ground
  computes what a parameter should be from other telemetry and trends the residual.
  The load residual is the measured load minus the load the power budget gives for the
  switch states reported (wheels, rods, payload, transmitter).  A unit drawing current
  it should not, such as a latched-up star tracker, shows as unexplained watts.

  Fits — where is a trend going, and when did it start?  Three models:
    line:  v = a + b t                      steady drift
    ramp:  v = a + b · max(t − t0, 0)        flat, then a drift from t0 (wear starting)
    step:  v = a before t0, a + d after      a sudden change at t0 (a bias jump)
  The ramp and the step search t0 for the smallest squared error (change-point
  detection).  A ramp's rate and the red limit give the time left before the limit.

Samples come from both streams.  A sample taken in contact exists twice, as a real-time
packet and as its recorded copy, so samples are merged by on-board time.
"""

from dataclasses import dataclass

import numpy as np

INF = float('inf')
OK, YELLOW, RED = 'OK', 'YELLOW', 'RED'
_ORDER = {OK: 0, YELLOW: 1, RED: 2}


@dataclass(frozen=True)
class Limit:
    yellow: tuple = (-INF, INF)     # (low, high): outside is caution
    red: tuple = (-INF, INF)        # outside is action

    def status(self, v: float) -> str:
        if not np.isfinite(v):
            return OK
        if not self.red[0] <= v <= self.red[1]:
            return RED
        if not self.yellow[0] <= v <= self.yellow[1]:
            return YELLOW
        return OK

    @property
    def checked(self) -> bool:
        return any(np.isfinite(x) for x in (*self.yellow, *self.red))


@dataclass(frozen=True)
class Trend:
    """One parameter as the ground has it: time-ordered samples, one per on-board time."""
    name: str
    unit: str
    t: np.ndarray           # UTC from the time correlation (s since the epoch)
    v: np.ndarray
    limit: Limit
    why: str                # where the limits come from

    @property
    def latest(self) -> float:
        return float(self.v[-1]) if len(self.v) else np.nan

    @property
    def worst(self) -> float:
        """The sample furthest outside its limits, or furthest from the middle when none are crossed."""
        if not len(self.v):
            return np.nan
        lo, hi = self.limit.red
        if np.isfinite(hi) and not np.isfinite(lo):
            return float(np.max(self.v))
        if np.isfinite(lo) and not np.isfinite(hi):
            return float(np.min(self.v))
        return float(self.v[np.argmax(np.abs(self.v))])

    def counts(self) -> dict:
        return {s: sum(self.limit.status(x) == s for x in self.v) for s in (YELLOW, RED)}

    @property
    def first_out(self) -> float:
        """Time of the first sample outside the yellow limits (nan if none): the onset of a
        short excursion, which a single-step fit cannot date."""
        out = [i for i, x in enumerate(self.v) if self.limit.status(x) != OK]
        return float(self.t[out[0]]) if out else np.nan

    @property
    def status(self) -> str:
        return self.limit.status(self.latest)

    @property
    def worst_status(self) -> str:
        return max((self.limit.status(x) for x in self.v), key=_ORDER.get, default=OK)


def _series(archive, packet: str, field: str):
    """(t, values) of one field, merged by on-board time: a contact sample's real-time and
    recorded copies carry the same values."""
    rows = archive.rows.get(packet, [])
    if not rows:
        return np.zeros(0), np.zeros(0)
    seen = {}
    for obt, _, values in rows:
        seen.setdefault(obt, values[field])
    obt = np.array(sorted(seen))
    return archive.to_time(obt), np.array([seen[o] for o in obt])


def _merged(archive, fields):
    """Fields from several packets at the on-board times every one of them has (all
    housekeeping is sampled together)."""
    columns = {}
    for packet, field in fields:
        rows = archive.rows.get(packet, [])
        columns[(packet, field)] = {obt: values[field] for obt, _, values in rows}
    common = sorted(set.intersection(*(set(c) for c in columns.values()))) if columns else []
    obt = np.array(common)
    t = archive.to_time(obt) if len(obt) else np.zeros(0)
    return t, {k: np.array([c[o] for o in common]) for k, c in columns.items()}


def expected_load(power, wheels_on, rod_fraction, payload_on, tx_on):
    """The load the power budget predicts (W): the same terms the design sums."""
    return (power.base_W + power.adcs_W + wheels_on * power.wheel_W + rod_fraction * power.rod_W
            + payload_on * power.payload_W + tx_on * power.transmitter_W)


def load_residual(archive, cfg):
    """(t, measured − expected load in W) from the EPS and actuator housekeeping.

    Switch states come from the EPS's own report (wheels_on, tx_on, payload_on), never from
    an analog value: a wheel commanded a torque below one telemetry step reads 0 but is on."""
    rods = [rod.m_max for rod in cfg.magnetorquers.rods]
    fields = [('EPS', 'load_W'), ('EPS', 'tx_on'), ('EPS', 'wheels_on'), ('ADCS_STATUS', 'payload_on')]
    if rods:
        fields.append(('ADCS_ACTUATORS', 'rod_meas'))
    t, c = _merged(archive, fields)
    if not len(t):
        return t, np.zeros(0)
    mask = c[('EPS', 'wheels_on')].astype(np.int64)
    wheels_on = np.array([bin(m).count('1') for m in mask], dtype=float)
    rod_fraction = np.zeros(len(t))
    if rods:
        m = np.reshape(c[('ADCS_ACTUATORS', 'rod_meas')], (len(t), -1))
        rod_fraction = np.sum(np.abs(m) / np.array(rods), axis=1)
    expected = expected_load(cfg.power, wheels_on, rod_fraction, c[('ADCS_STATUS', 'payload_on')],
                             c[('EPS', 'tx_on')])
    return t, c[('EPS', 'load_W')] - expected


def trends(result) -> list[Trend]:
    """Every trended parameter of a run, from its ground archive and the spacecraft's design."""
    arch, cfg = result.archive, result.config
    if arch is None or cfg is None or not any(arch.rows.values()):
        return []                           # no station, or nothing reached the ground
    out = []
    n_wheels = len(cfg.wheels.wheels)
    if n_wheels:
        tol = cfg.modes.fdir_wheel_tol_Nm * 1e6 if cfg.modes is not None else 50.0
        t, drag = _series(arch, 'ADCS_ACTUATORS', 'wheel_drag')
        t2, h = _series(arch, 'ADCS_ACTUATORS', 'wheel_h')
        # Explicit widths: an empty series cannot infer its column count
        drag, h = np.reshape(drag, (len(t), n_wheels)), np.reshape(h, (len(t2), n_wheels))
        for i, w in enumerate(cfg.wheels.wheels):
            out.append(Trend(f'wheel {i + 1} drag', 'µN·m', t, drag[:, i],
                             Limit(yellow=(-INF, 0.4 * tol), red=(-INF, 0.8 * tol)),
                             f'40% and 80% of the FDIR wheel tolerance ({tol:.0f} µN·m)'))
        for i, w in enumerate(cfg.wheels.wheels):
            hm = w.h_max * 1e3
            out.append(Trend(f'wheel {i + 1} momentum', 'mN·m·s', t2, h[:, i],
                             Limit(yellow=(-0.7 * hm, 0.7 * hm), red=(-0.9 * hm, 0.9 * hm)),
                             f'70% and 90% of the wheel limit ({hm:.0f} mN·m·s): room to absorb disturbances'))
    t, soc = _series(arch, 'EPS', 'soc')
    m = cfg.modes
    out.append(Trend('battery charge', '', t, soc,
                     Limit(yellow=(m.soc_charge if m else 0.4, INF), red=(m.soc_safe if m else 0.25, INF)),
                     'the flight software turns to the Sun below the yellow line and goes SAFE below the red'))
    t, res = load_residual(arch, cfg)
    out.append(Trend('load residual', 'W', t, res, Limit(yellow=(-0.5, 0.5), red=(-1.0, 1.0)),
                     'measured load minus the power budget for the reported switch states'))
    t, rec = _series(arch, 'CDH', 'recorder_kib')
    cap = cfg.cdh.recorder_kib
    out.append(Trend('recorder', 'KiB', t, rec, Limit(yellow=(-INF, 0.5 * cap), red=(-INF, 0.8 * cap)),
                     f'50% and 80% of {cap:.0f} KiB: CDH-001 sizes it at twice the largest backlog'))
    t, b = _series(arch, 'ADCS_ESTIMATOR', 'bias_est')
    b = np.reshape(b, (len(t), 3))
    for k, axis in enumerate('xyz'):
        out.append(Trend(f'gyro bias {axis}', '°/h', t, b[:, k], Limit(),
                         'trend only: a step marks a bias jump; the MEKF follows it'))
    t, nis = _series(arch, 'ADCS_ESTIMATOR', 'nis')
    out.append(Trend('NIS', '', t, nis, Limit(), 'trend only: bursts mark measurements the filter did not expect'))
    t, sig = _series(arch, 'NAV', 'sigma_r')
    if len(t):
        # NAV-001 asks for 10 m with fixes, NAV-002 for 100 m through a one-orbit outage
        out.append(Trend('navigation 3σ', 'm', t, sig, Limit(yellow=(-INF, 10.0), red=(-INF, 100.0)),
                         'the filter\'s own 3σ: above 10 m it is propagating (NAV-001), above 100 m an outage '
                         'has lasted longer than NAV-002 allows'))
        t, sats = _series(arch, 'NAV', 'sats')
        out.append(Trend('GNSS satellites', '', t, sats, Limit(yellow=(6.0, INF), red=(4.0, INF)),
                         'below 4 there is no fix; few satellites mean poor geometry (high PDOP)'))
    return out


# ---------------------------------------------------------------- per orbit

def orbit_stats(t, v, period_s: float):
    """(orbit start time, min, mean, max) per orbit with samples."""
    if not len(t):
        return (np.zeros(0),) * 4
    k = np.floor(np.asarray(t) / period_s).astype(int)
    starts, lo, mean, hi = [], [], [], []
    for orbit in np.unique(k):
        x = np.asarray(v)[k == orbit]
        starts.append(orbit * period_s)
        lo.append(np.min(x))
        mean.append(np.mean(x))
        hi.append(np.max(x))
    return np.array(starts), np.array(lo), np.array(mean), np.array(hi)


# ---------------------------------------------------------------- fits

@dataclass(frozen=True)
class Fit:
    kind: str               # 'line', 'ramp', 'step'
    a: float                # level before t0 (ramp, step) or intercept at t = 0 (line)
    b: float                # rate (per s) for line and ramp; size of the step for step
    t0: float               # where the change starts (ramp, step); nan for line
    rms: float              # residual RMS

    def __call__(self, t):
        t = np.asarray(t, float)
        if self.kind == 'line':
            return self.a + self.b * t
        if self.kind == 'ramp':
            return self.a + self.b * np.maximum(t - self.t0, 0.0)
        return np.where(t < self.t0, self.a, self.a + self.b)

    def time_to(self, level: float, t_now: float) -> float:
        """Seconds after t_now until the fitted drift reaches `level`, the limit it is heading
        for (the high one for a rising trend); 0 once past it, inf for a step or no drift."""
        if self.kind == 'step' or self.b == 0.0:
            return INF
        return max((level - float(self(t_now))) / self.b, 0.0)

    def heading_for(self, limit: Limit, side: str = 'red') -> float:
        """The limit on the side this fit drifts toward (nan without one)."""
        lo, hi = getattr(limit, side)
        level = hi if self.b > 0 else lo
        return level if np.isfinite(level) else np.nan


def _candidates(t, n=300):
    """Change-point times to try: sample times, thinned, leaving a few samples on each side."""
    inner = t[3:-3] if len(t) > 8 else t
    return inner[np.linspace(0, len(inner) - 1, min(n, len(inner))).astype(int)] if len(inner) else inner


def fit(t, v, kind: str) -> Fit:
    """Least-squares fit of one model (module docstring).  Needs at least 3 finite samples."""
    t, v = np.asarray(t, float), np.asarray(v, float)
    ok = np.isfinite(t) & np.isfinite(v)
    t, v = t[ok], v[ok]
    if len(t) < 3:
        raise ValueError('too few samples to fit')
    if kind == 'line':
        b, a = np.polyfit(t, v, 1)
        return Fit('line', float(a), float(b), np.nan, float(np.sqrt(np.mean((v - a - b * t) ** 2))))
    best = None
    for t0 in _candidates(t):
        if kind == 'ramp':
            A = np.column_stack([np.ones_like(t), np.maximum(t - t0, 0.0)])
        elif kind == 'step':
            A = np.column_stack([np.ones_like(t), (t >= t0).astype(float)])
        else:
            raise ValueError(f'unknown fit {kind!r}')
        coef, *_ = np.linalg.lstsq(A, v, rcond=None)
        sse = float(np.sum((A @ coef - v) ** 2))
        if best is None or sse < best[0]:
            best = (sse, float(coef[0]), float(coef[1]), float(t0))
    sse, a, b, t0 = best
    return Fit(kind, a, b, t0, float(np.sqrt(sse / len(t))))
