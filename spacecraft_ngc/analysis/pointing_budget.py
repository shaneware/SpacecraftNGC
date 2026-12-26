"""
The pointing budget: how far the imager's line of sight is from where it should be,
where that error comes from, and what it does to the image.

Error indices (ESA ECSS-E-ST-60-10C, the usual vocabulary):

    APE  absolute pointing error: true line of sight minus the commanded one
    AKE  absolute knowledge error: estimated line of sight minus the true one
    RPE  relative pointing error: APE minus its mean over a window (here 10 s): how much
         the line of sight wanders during one stretch of strip

Each is taken on the line of sight, the imager's boresight, not on the whole attitude:
rotation about the boresight moves the image far less (it turns the detector row).
The error vector is split into its along-track and cross-track parts, in radians.

Contributors are of two kinds, and the table says which:

    simulated   measured in this run: control error, knowledge error, wander, smear
    allocation  not modelled here; a value the design sets aside, with its basis:
                payload-to-star-tracker alignment, thermal distortion, timing, GNSS
                position, terrain height

Combining.  Independent errors add as a root sum of squares: √(a² + b² + …), because
their variances add.  A bias (an error the same in every image) would add linearly
instead; none is modelled here, and a real budget lists them in their own column.  The
allocations are 3σ values and treated as independent.

The angle budget decomposes APE: true LOS − commanded = (estimated − commanded) −
(estimated − true), the control error minus the knowledge error.  The controller can
only drive the first to zero; the second it cannot see.

The run is one strip: the flight software in nadir pointing, then an IMAGE_TARGET for a
site `off_nadir_deg` across the track, flown with the configured law and estimator.
One strip gives one sample of the miss distance and ~120 samples of each error.  Their
99.73rd percentile is nearly the strip's largest sample, so it is biased high and varies
a lot between noise draws (0.0044 to 0.0086 °/s for the LOS rate over 8 draws).  Checks
near a limit therefore pool several strips flown with independent noise (Pooled,
imaging_strips): ADCS-004 and ADCS-015 use 8, and the gain trade grades each design on 4.
"""

from dataclasses import dataclass, field, replace

import numpy as np

from ..control.laws import WheelPointing
from ..fsw import guidance as g
from ..fsw.modes import ModeConfig
from ..fsw.messages import Opcode
from ..imaging import Imager, ground_intercept, ground_speed, off_nadir_geometry, R_EARTH_M
from ..params import param
from ..physics.orbit import elements_to_eci
from ..simulation import SimConfig, SimResult, run_simulation
from ..utils.frames import gmst_rad
from ..utils.quaternions import quat_rotate
from .base import Analysis, AnalysisResult, Progress

# Allocations (3σ): not simulated.  Each carries the reason for its size.
ALLOCATIONS = {
    'alignment_deg': (0.005, 'payload-to-star-tracker alignment after on-orbit calibration against ground '
                             'control points during commissioning'),
    'thermal_deg': (0.003, 'orbital thermal distortion between the star tracker and imager mounts'),
    'timing_s': (1e-3, 'image time-tag error: on-board time through a one-orbit GNSS outage (CDH-004); far '
                       'less while locked to GNSS.  Moves the image along the track'),
    'gnss_m': (10.0, 'onboard navigation position error with GNSS fixes (NAV-001, verified by its own check: '
                     'one 2-minute strip cannot sample the receiver error, which changes over 10 minutes)'),
    'terrain_m': (30.0, 'terrain height error of the elevation model used to map each pixel'),
}

GEOLOCATION_REQ_M = 150.0      # MIS-002
MISS_REQ_M = 2000.0            # MIS-003
GSD_REQ_M = 5.0                # MIS-001
RPE_REQ_DEG = 0.01             # ADCS-004, over RPE_WINDOW_S
RPE_WINDOW_S = 10.0
RATE_REQ_DEG_S = 0.008         # ADCS-015
APE_REQ_DEG = 0.1              # ADCS-002


def three_sigma(x) -> float:
    x = np.abs(np.asarray(x, float))
    x = x[np.isfinite(x)]
    return float(np.percentile(x, 99.73)) if len(x) else float('nan')


def rss(values) -> float:
    return float(np.sqrt(sum(v * v for v in values)))


@dataclass(frozen=True)
class Row:
    contributor: str
    kind: str          # 'simulated' | 'allocation'
    value: float       # 3σ, in the table's unit
    basis: str = ''


@dataclass
class Budget:
    imager: Imager
    tdi: int
    dt: float
    t: np.ndarray                 # imaging samples (s)
    ape: np.ndarray               # (n, 2) true LOS − commanded LOS: [along, cross] (rad)
    ake: np.ndarray               # (n, 2) estimated LOS − true LOS (rad)
    control: np.ndarray           # (n, 2) estimated LOS − commanded LOS: what the controller sees (rad)
    los_rate: np.ndarray          # (n,) |d APE/dt| (rad/s)
    altitude_m: np.ndarray
    slant_m: np.ndarray
    incidence: np.ndarray
    gsd_m: np.ndarray             # (n, 2) [along, cross]
    geo_knowledge_m: np.ndarray   # (n,) ground point from the estimate minus from truth
    miss_m: float = np.nan        # the site's distance from the strip centre line as it crossed the row
    angle_rows: list = field(default_factory=list)   # (deg)
    geo_rows: list = field(default_factory=list)     # (m)

    # ---- the numbers each requirement checks
    @property
    def ape_3s_deg(self) -> float:
        return np.degrees(three_sigma(np.linalg.norm(self.ape, axis=1)))

    @property
    def ake_3s_deg(self) -> float:
        return np.degrees(three_sigma(np.linalg.norm(self.ake, axis=1)))

    @property
    def gsd_worst_m(self) -> float:
        return float(np.nanmax(self.gsd_m))

    @property
    def rate_3s_deg_s(self) -> float:
        return np.degrees(three_sigma(self.los_rate))

    @property
    def integration_s(self) -> float:
        return self.imager.integration_s(float(np.mean(self.altitude_m)), self.tdi, float(np.mean(self.slant_m)))

    @property
    def smear_3s_px(self) -> float:
        return np.radians(self.rate_3s_deg_s) * self.integration_s / self.imager.ifov

    def rpe_samples(self, window_s: float = RPE_WINDOW_S) -> np.ndarray:
        """|APE(t) − mean APE over the window centred on t| (rad), at every t the window fits."""
        half = int(round(0.5 * window_s / self.dt))
        return np.array([np.linalg.norm(self.ape[k] - self.ape[k - half:k + half + 1].mean(axis=0))
                         for k in range(half, len(self.t) - half)])

    def rpe_3s_deg(self, window_s: float = RPE_WINDOW_S) -> float:
        """3σ over the strip of |APE(t) − mean APE over the window centred on t| (deg)."""
        out = self.rpe_samples(window_s)
        return np.degrees(three_sigma(out)) if len(out) else float('nan')

    @property
    def geolocation_3s_m(self) -> float:
        return rss(r.value for r in self.geo_rows)

    @property
    def angle_3s_deg(self) -> float:
        """Line-of-sight error with the allocations: RSS of the angle rows (deg)."""
        return rss(r.value for r in self.angle_rows)

    @property
    def miss_budget_m(self) -> float:
        """3σ distance of a target from the strip's centre line: the LOS error on the ground,
        and the GNSS error, which moves the whole strip."""
        return rss([float(np.mean(self.slant_m)) * np.radians(self.angle_3s_deg), ALLOCATIONS['gnss_m'][0]])

    def summary(self) -> str:
        return (f'APE {self.ape_3s_deg:.3f}°, RPE(10 s) {self.rpe_3s_deg():.4f}°, geolocation '
                f'{self.geolocation_3s_m:.0f} m, smear {self.smear_3s_px:.2f} px, GSD {self.gsd_worst_m:.2f} m (3σ)')

    def markdown(self) -> str:
        """The budget as Markdown tables: for reports and the GUI's text box."""
        lines = [f'Imager {self.imager.product}, {self.tdi} TDI stages; {len(self.t)} samples at {self.dt:g} s.', '',
                 '| Line-of-sight error (3σ) | kind | ° | basis |', '|---|---|---:|---|']
        lines += [f'| {r.contributor} | {r.kind} | {r.value:.4f} | {r.basis} |' for r in self.angle_rows]
        lines += [f'| **Root sum of squares** | | **{self.angle_3s_deg:.4f}** | |']
        lines += ['', '| Geolocation (3σ) | kind | m | basis |', '|---|---|---:|---|']
        lines += [f'| {r.contributor} | {r.kind} | {r.value:.1f} | {r.basis} |' for r in self.geo_rows]
        lines += [f'| **Root sum of squares** | | **{self.geolocation_3s_m:.1f}** | MIS-002 ≤ {GEOLOCATION_REQ_M:.0f} m |',
                  '', '| Image quality | value | requirement |', '|---|---:|---|',
                  f'| APE (3σ) | {self.ape_3s_deg:.4f}° | ADCS-002 ≤ {APE_REQ_DEG}° |',
                  f'| RPE over {RPE_WINDOW_S:g} s (3σ) | {self.rpe_3s_deg():.4f}° | ADCS-004 ≤ {RPE_REQ_DEG}° |',
                  f'| LOS rate error (3σ) | {self.rate_3s_deg_s:.4f} °/s | ADCS-015 ≤ {RATE_REQ_DEG_S} °/s |',
                  f'| Smear in one integration | {self.smear_3s_px:.3f} px | ≤ 0.33 px |',
                  f'| GSD, worst | {self.gsd_worst_m:.2f} m | MIS-001 ≤ {GSD_REQ_M} m |',
                  f'| Target miss, this strip | {self.miss_m:.0f} m | MIS-003 ≤ {MISS_REQ_M:.0f} m |',
                  f'| Target miss, budget (3σ) | {self.miss_budget_m:.0f} m | MIS-003 ≤ {MISS_REQ_M:.0f} m |']
        return '\n'.join(lines)


# --------------------------------------------------------------------------- the run

def site_off_nadir(cfg: SimConfig, t: float, off_nadir_deg: float) -> tuple[float, float]:
    """(lat, lon) in degrees of the ground point `off_nadir_deg` across the track at time t
    (positive: toward the cross-track axis, along × nadir)."""
    r, v = elements_to_eci(cfg.orbital_elements)
    r, v = g.predict(r, v, t)
    n, _, c = g._strip_axes(r, v)
    eta = np.radians(off_nadir_deg)
    p = ground_intercept(r, np.cos(eta) * n + np.sin(eta) * c)
    lat = np.degrees(np.arcsin(p[2] / np.linalg.norm(p)))
    lon = np.degrees(np.arctan2(p[1], p[0]) - gmst_rad(cfg.epoch_jd + t / 86400.0))
    return float(lat), float((lon + 180.0) % 360.0 - 180.0)


def imaging_pass(cfg: SimConfig, off_nadir_deg: float = 8.0, duration_s: float = 120.0,
                 t_cmd: float = 60.0, seed: int = 3) -> tuple[SimConfig, SimResult, tuple]:
    """
    One strip: nadir pointing (mission phase 4), then an IMAGE_TARGET for a site
    off_nadir_deg across the track.  If the keep-outs refuse that side, the other side
    is tried.  Returns (config, result, (lat, lon) of the site).
    """
    from ..ops.phases import mission_config
    from ..ops.segment import Scripted, ScriptedGround
    if cfg.payload is None:
        raise ValueError('The pointing budget needs an imager: Bus panel → Hardware layout '
                         '"RefSat-6 flight layout".')
    if not cfg.wheels.wheels:
        raise ValueError('The pointing budget needs reaction wheels (the flight layout has them).')
    if cfg.modes is None and isinstance(cfg.control, WheelPointing):      # fly the law chosen in the Control panel
        cfg = replace(cfg, modes=ModeConfig().with_pointing(cfg.control))
    base = mission_config(cfg, 4, 4)
    limit = base.modes.max_off_nadir_deg
    if abs(off_nadir_deg) > limit + 1e-9:
        raise ValueError(f'{off_nadir_deg:g}° is beyond the flight software\'s off-nadir limit of {limit:g}° '
                         '(Mission → Mode Manager → Largest off-nadir angle).')
    # The limit is inclusive.  At exactly the limit, the flight software's roll (from its own
    # orbit prediction) can land a few nanoradians over it; aim one microdegree inside.
    off_nadir_deg = min(abs(off_nadir_deg), limit - 1e-6)
    dt = base.steps()[0]
    exec_t = t_cmd + 10.0
    t_mid = exec_t + base.modes.imaging_lead_s + 0.5 * duration_s
    for sign in (1.0, -1.0):
        site = site_off_nadir(base, t_mid, sign * off_nadir_deg)
        script = (Scripted(t_cmd, Opcode.IMAGE_TARGET, exec_time=exec_t, arg=(*site, 0.0, duration_s)),)
        run = replace(base, duration_s=t_mid + 0.5 * duration_s + 30.0, dt_out=dt,
                      ground=ScriptedGround(script, stations=(), need_contact=False))
        r = run_simulation(run, rng=np.random.default_rng(seed))
        if r.payload_on_hist.any():
            return run, r, site
    raise ValueError(f'The flight software refused a strip {off_nadir_deg:.2f}° off nadir on both sides: the '
                     'attitude breaks a keep-out (star tracker or imager toward the Sun or Earth), or the '
                     'battery is below the imaging charge.  Try another angle.')


# --------------------------------------------------------------------------- the budget

def _los_errors(r, v, q_true, q_ref, q_est, boresight):
    b_t, b_r, b_e = (quat_rotate(q, boresight) for q in (q_true, q_ref, q_est))
    _, a, _ = g._strip_axes(r, v)
    x = a - (a @ b_r) * b_r
    x /= np.linalg.norm(x)                      # along track, perpendicular to the commanded LOS
    y = np.cross(b_r, x)                         # across track
    split = lambda d: np.array([d @ x, d @ y])
    return b_t, b_e, split(b_t - b_r), split(b_e - b_t), split(b_e - b_r), x, y


@dataclass(frozen=True)
class Pooled:
    """
    Statistics over the samples of several strips flown with independent noise.

    The 99.73rd percentile of one 120 s strip is close to that strip's largest sample: it
    is biased high and changes a lot from draw to draw.  A requirement's 3σ is over every
    imaging sample the mission will take, so the estimate pools many strips first.
    """
    strips: tuple           # Budgets
    window_s: float = RPE_WINDOW_S

    @property
    def ape_3s_deg(self) -> float:
        return np.degrees(three_sigma(np.concatenate([np.linalg.norm(b.ape, axis=1) for b in self.strips])))

    @property
    def rpe_3s_deg(self) -> float:
        return np.degrees(three_sigma(np.concatenate([b.rpe_samples(self.window_s) for b in self.strips])))

    @property
    def rate_3s_deg_s(self) -> float:
        return np.degrees(three_sigma(np.concatenate([b.los_rate for b in self.strips])))

    @property
    def smear_3s_px(self) -> float:
        b = self.strips[0]
        return np.radians(self.rate_3s_deg_s) * b.integration_s / b.imager.ifov

    @property
    def n_samples(self) -> int:
        return sum(len(b.t) for b in self.strips)

    def spread(self, f) -> tuple[float, float]:
        """(lowest, highest) of a per-strip statistic f(budget)."""
        v = [f(b) for b in self.strips]
        return float(min(v)), float(max(v))


def _strip_job(job) -> Budget:
    cfg, off_nadir_deg, duration_s, seed = job
    run, r, site = imaging_pass(cfg, off_nadir_deg, duration_s, seed=seed)
    return budget(run, r, site)


def imaging_strips(cfg: SimConfig, off_nadir_deg: float, seeds, duration_s: float = 120.0,
                   workers: int = 0) -> Pooled:
    """The same strip flown once per noise seed, in parallel processes, pooled."""
    from .campaign import run_parallel
    return Pooled(tuple(run_parallel(_strip_job, [(cfg, off_nadir_deg, duration_s, s) for s in seeds], workers)))


def budget(cfg: SimConfig, r: SimResult, site=None) -> Budget:
    """The pointing budget of every payload-on sample in r."""
    on = np.flatnonzero(r.payload_on_hist)
    if not len(on):
        raise ValueError('No imaging in this run: the payload was never on.')
    imager = Imager.from_datasheet(cfg.payload.imager)
    boresight = np.asarray(cfg.payload.boresight, float)
    dt = float(r.t[1] - r.t[0])
    n = len(on)
    ape, ake, ctrl, gsd = (np.zeros((n, 2)) for _ in range(4))
    alt, slant, inc, geo = np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n)
    cross_to_site, along_to_site = np.full(n, np.nan), np.full(n, np.nan)
    for k, i in enumerate(on):
        ri, vi = r.r_eci[i], r.v_eci[i]
        b_t, b_e, ape[k], ake[k], ctrl[k], x, y = _los_errors(ri, vi, r.q_hist[i], r.q_ref_hist[i],
                                                              r.q_est_hist[i], boresight)
        nadir = -ri / np.linalg.norm(ri)
        alt[k] = np.linalg.norm(ri) - R_EARTH_M
        slant[k], inc[k] = off_nadir_geometry(alt[k], np.arccos(np.clip(b_t @ nadir, -1.0, 1.0)))
        gsd[k] = imager.gsd(slant[k], inc[k])
        geo[k] = np.linalg.norm(ground_intercept(ri, b_e) - ground_intercept(ri, b_t))
        if site is not None:
            los = g.site_eci(np.radians(site[0]), np.radians(site[1]), 0.0, r.t[i], cfg.epoch_jd) - ri
            los /= np.linalg.norm(los)
            along_to_site[k], cross_to_site[k] = (los - b_t) @ x, (los - b_t) @ y
    rate = np.linalg.norm(np.gradient(ape, dt, axis=0), axis=1) if n > 2 else np.zeros(n)
    b = Budget(imager, cfg.payload.tdi_stages, dt, r.t[on], ape, ake, ctrl, rate, alt, slant, inc, gsd, geo)

    # The miss: the site's cross-track offset from the boresight when it crosses the detector row
    crossing = np.flatnonzero(np.diff(np.sign(along_to_site)) != 0)
    if len(crossing):
        k = crossing[0]
        f = along_to_site[k] / (along_to_site[k] - along_to_site[k + 1])
        b.miss_m = abs(cross_to_site[k] + f * (cross_to_site[k + 1] - cross_to_site[k])) * slant[k]

    al = {key: val for key, (val, _) in ALLOCATIONS.items()}
    basis = {key: why for key, (_, why) in ALLOCATIONS.items()}
    mean_slant, mean_inc = float(np.mean(slant)), float(np.mean(inc))
    b.angle_rows = [
        Row('Control error (estimated LOS from commanded)', 'simulated',
            np.degrees(three_sigma(np.linalg.norm(ctrl, axis=1))), 'this run'),
        Row('Knowledge error (AKE)', 'simulated', b.ake_3s_deg, 'this run: the estimator'),
        Row('Alignment, payload to star tracker', 'allocation', al['alignment_deg'], basis['alignment_deg']),
        Row('Thermal distortion', 'allocation', al['thermal_deg'], basis['thermal_deg']),
    ]
    b.geo_rows = [
        Row('Attitude knowledge × slant range', 'simulated', three_sigma(geo), 'this run'),
        Row('Alignment × slant range', 'allocation', mean_slant * np.radians(al['alignment_deg']),
            basis['alignment_deg']),
        Row('Thermal distortion × slant range', 'allocation', mean_slant * np.radians(al['thermal_deg']),
            basis['thermal_deg']),
        Row('Timing × ground speed', 'allocation', al['timing_s'] * ground_speed(float(np.mean(alt))),
            basis['timing_s']),
        Row('GNSS position', 'allocation', al['gnss_m'], basis['gnss_m']),
        Row('Terrain height × tan(incidence)', 'allocation', al['terrain_m'] * np.tan(mean_inc),
            basis['terrain_m']),
    ]
    return b


@dataclass(frozen=True)
class PointingBudgetAnalysis(Analysis):
    """Fly one imaging strip and build its pointing and geolocation budget."""
    name = 'Pointing Budget'
    group = 'Design'
    icon = '⊕'
    done_status = 'Pointing budget complete.'

    off_nadir_deg: float = param(8.0, 'Target off-nadir angle (°)', hint='  ← the strip roll; ≤ 12° for 5 m GSD')
    imaging_s: float = param(120.0, 'Strip length (s)')

    def running_status(self) -> str:
        return 'Pointing budget: flying one imaging strip…'

    def topic(self, cfg: SimConfig) -> str:
        return 'pointing_budget'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        run, r, site = imaging_pass(cfg, self.off_nadir_deg, self.imaging_s)
        progress(0.9, 'Pointing budget: computing…')
        b = budget(run, r, site)
        progress(1.0, None)
        return AnalysisResult(r, summary=f'  |  {b.summary()}', budget=b)
