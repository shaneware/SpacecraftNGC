"""
Lifetime: will RefSat-6 last its 3 years (MIS-005)?

A test cannot run for 3 years, so lifetime is verified by analysis: fly a few orbits of
routine operations, measure the wear per orbit, and multiply by the orbits in the mission.

    battery     depth of discharge (DoD) each orbit, against the cell's cycle life
                N(DoD) = N₁₀₀ · DoD^−k.  Each orbit uses 1/N(DoD) of the life (Miner's rule:
                damage from cycles of different depths adds).  Capacity fades to 80% at the
                end of cycle life; the eclipse then takes a larger share of a smaller battery.
    wheels      revolutions against the bearing's rated life, and zero-speed crossings: near
                zero speed the bearing's oil film thins, friction rises and the wheel's torque
                is least predictable.
    rods        duty: no moving parts and no wear, but the duty sets their power and heat.
    friction    the drag growth the wheel monitor tolerates for 3 years: a trend steeper than
                this will trip FDIR before the end of the mission.
    orbit       the semi-major axis decays as da/dt = −ρ(h) · (Cd·A/m) · √(μ·a) for a
                circular orbit, with the mean drag area of the flown attitude.  The density
                model is a static solar average, so it is scaled by the solar cycle:
                F(t) = F_max^cos(2π (year − year of maximum) / 11), from 1/F_max at solar
                minimum to F_max at maximum.  When in the cycle the mission flies matters.
    control     the orbit is not the limit: the ADCS is.  Aerodynamic torque grows with
                density, and the rods must dump the momentum it adds.  The control floor is
                the altitude where the rods' projected duty reaches 50% (ADCS-006's margin);
                below it, momentum management fails before the orbit decays.

Every wear figure that is not from a datasheet is an analysis parameter, marked assumed.
"""

from dataclasses import dataclass, replace

import numpy as np

from ..fidelity import FIDELITIES
from ..params import param
from ..physics.atmosphere import DRAG_COEFFICIENT, OMEGA_EARTH, R_EARTH_KM, density, projected_area
from ..physics.orbit import MU_EARTH, elements_to_eci
from ..simulation import SimConfig, run_simulation
from ..utils.quaternions import quat_rotate_inv
from .base import Analysis, AnalysisResult, Progress

YEAR_S = 365.25 * 86400.0
REENTRY_KM = 150.0          # below this the orbit decays in days
CYCLE_YEARS = 11.0          # solar cycle
ROD_DUTY_LIMIT = 0.5        # ADCS-006: momentum management within half the actuators' capacity


@dataclass(frozen=True)
class Wear:
    """What the mission's years add up to, from the orbits flown."""
    years: float
    period_s: float
    orbits: float                   # in the mission
    # battery
    dod: np.ndarray                 # each orbit flown
    cycle_life: np.ndarray          # N(DoD) for each orbit flown
    battery_life_used: float        # Miner's sum over the mission (1 = end of cycle life)
    eol_capacity: float             # fraction of the original capacity at the end
    eol_min_soc: float              # lowest charge per orbit at the end, same orbits
    soc_floor: float                # the charge below which operations stop imaging
    # wheels
    revs_per_orbit: np.ndarray      # per wheel
    crossings_per_orbit: np.ndarray # per wheel
    mean_rpm: np.ndarray            # per wheel
    rated_revs: float
    # rods
    rod_duty: np.ndarray            # mean |m| / m_max, per body axis
    # friction
    drag_tol_Nm: float
    max_growth_Nm_per_h: float      # growth that reaches the tolerance at the end of the mission
    # orbit
    area_m2: float                  # mean drag area of the flown attitude
    min_area_m2: float              # the bus's smallest face: a low-drag attitude
    ballistic: float                # Cd·A/m (m²/kg)
    epoch_year: float
    t_years: np.ndarray             # decay curves, years from the epoch
    alt_cycle_km: np.ndarray        # through the solar cycle from the epoch
    alt_max_km: np.ndarray          # starting at solar maximum (worst launch date)
    alt_low_drag_km: np.ndarray     # through the cycle, smallest face forward
    life_cycle_years: float         # to re-entry (capped at the curve's end)
    life_max_years: float
    life_low_drag_years: float
    # control
    aero_share: float               # aerodynamic share of the disturbance torque at the start
    floor_km: float                 # control floor: rods at 50% duty

    @property
    def revs_mission(self) -> np.ndarray:
        return self.revs_per_orbit * self.orbits

    @property
    def alt_end_km(self) -> float:
        """Altitude at the end of the mission, through the solar cycle (nan: re-entered)."""
        return float(np.interp(self.years, self.t_years, self.alt_cycle_km, right=np.nan))

    def checks(self) -> list[tuple[str, bool, str]]:
        """(item, passed, measured) for each wear limit."""
        return [
            ('battery cycle life', self.battery_life_used <= 1.0,
             f'{self.battery_life_used:.0%} used (worst DoD {self.dod.max():.0%})'),
            ('battery at end of life', self.eol_min_soc >= self.soc_floor,
             f'lowest charge {self.eol_min_soc:.0%} at {self.eol_capacity:.0%} capacity; floor {self.soc_floor:.0%}'),
            ('wheel bearings', bool(np.all(self.revs_mission <= self.rated_revs)),
             f'{self.revs_mission.max():.2g} of {self.rated_revs:.2g} rated revolutions'),
            ('altitude above the control floor', bool(self.alt_end_km >= self.floor_km),
             f'{self.alt_end_km:.0f} km after {self.years:g} y; floor {self.floor_km:.0f} km'),
        ]

    @property
    def passed(self) -> bool:
        return all(ok for _, ok, _ in self.checks())

    def summary(self) -> str:
        bad = [name for name, ok, _ in self.checks() if not ok]
        return (f'{self.years:g}-year life ' + ('closes' if not bad else 'fails: ' + ', '.join(bad)) +
                f'; battery {self.battery_life_used:.0%} of cycle life, {self.alt_end_km:.0f} km at the end, '
                f're-entry after {_years(self.life_cycle_years)}')


def _years(y: float) -> str:
    return f'over {y:.0f} y' if y >= 25 else f'{y:.1f} y'


def solar_factor(year, f_max: float, max_year: float):
    """Density multiplier through the solar cycle: f_max at maximum, 1/f_max at minimum."""
    return f_max ** np.cos(2.0 * np.pi * (np.asarray(year) - max_year) / CYCLE_YEARS)


def decay(alt0_km: float, ballistic: float, factor=lambda t: 1.0, years: float = 30.0, dt_days: float = 1.0):
    """Altitude (km) against time (years) for a circular orbit, until re-entry or `years`.
    factor(t): the density multiplier t years from the start."""
    t, a = [0.0], [(R_EARTH_KM + alt0_km) * 1e3]
    dt = dt_days * 86400.0
    while t[-1] < years and a[-1] / 1e3 - R_EARTH_KM > REENTRY_KM:
        r = np.array([a[-1], 0.0, 0.0])
        rho = factor(t[-1]) * density(r)
        # Shorten the step so no step lowers the orbit by more than 1 km: decay speeds up near the end
        rate = rho * ballistic * np.sqrt(MU_EARTH * a[-1])        # m/s
        step = min(dt, 1e3 / rate)
        a.append(a[-1] - rate * step)
        t.append(t[-1] + step / YEAR_S)
    return np.array(t), np.array(a) / 1e3 - R_EARTH_KM


def _per_orbit(t, period):
    """Index slices of each orbit in t that was flown (nearly) whole."""
    k = np.floor((t - t[0]) / period).astype(int)
    slices = [np.flatnonzero(k == i) for i in range(k.max() + 1)]
    return [s for s in slices if len(s) and t[s[-1]] - t[s[0]] >= 0.95 * period] or [np.arange(len(t))]


def _mean_area(result, cfg) -> float:
    """Mean area the bus presents to the flow, from the flown attitude (circular orbit)."""
    oe, sc = cfg.orbital_elements, cfg.spacecraft
    n = 2 * np.pi / oe.period_s
    idx = np.arange(0, len(result.t), max(1, len(result.t) // 400))
    areas = []
    for i in idx:
        r, v = elements_to_eci(replace(oe, nu_deg=oe.nu_deg + np.degrees(n * result.t[i])))
        v_rel = v - np.cross(OMEGA_EARTH, r)
        v_body = quat_rotate_inv(result.q_hist[i], v_rel / np.linalg.norm(v_rel))
        areas.append(projected_area(v_body, (sc.length_x, sc.length_y, sc.length_z)))
    return float(np.mean(areas))


def _floor_km(alt0_km: float, density_ratio: float) -> float:
    """Altitude where the density is `density_ratio` times that at alt0 (bisection)."""
    target = density_ratio * density(np.array([(R_EARTH_KM + alt0_km) * 1e3, 0.0, 0.0]))
    lo, hi = REENTRY_KM, alt0_km
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        # Denser than the target at mid: the floor is higher up
        lo, hi = (mid, hi) if density(np.array([(R_EARTH_KM + mid) * 1e3, 0.0, 0.0])) > target else (lo, mid)
    return 0.5 * (lo + hi)


def wear(result, cfg, years=3.0, cycles_100=500.0, cycle_exponent=2.0, eol_fade=0.8, wheel_rpm=6000.0,
         rated_revs=5e9, solar_max_factor=3.0, solar_max_year=2024.8) -> Wear:
    period = cfg.orbital_elements.period_s
    orbits = years * YEAR_S / period
    soc_floor = cfg.modes.soc_charge if cfg.modes is not None else 0.4
    tol = cfg.modes.fdir_wheel_tol_Nm if cfg.modes is not None else 5e-5
    t = result.t
    slices = _per_orbit(t, period)

    # Battery: each orbit's depth of discharge and its share of the cycle life
    soc = result.soc_hist
    dod = np.array([soc[s].max() - soc[s].min() for s in slices])
    life = cycles_100 * np.maximum(dod, 1e-4) ** -cycle_exponent
    used = float(np.mean(1.0 / life) * orbits)
    capacity = 1.0 - (1.0 - eol_fade) * min(used, 1.0)
    # The same energy drawn from a smaller battery, charged to the same top
    top = np.array([soc[s].max() for s in slices])
    eol_min = float(np.min(top - dod / capacity))

    # Wheels: speed from momentum (top speed at h_max), revolutions, and zero crossings
    wheels = cfg.wheels.wheels
    h = result.h_wheels_hist
    revs, crossings, rpm = [], [], []
    dt = np.diff(t, prepend=t[0])
    flown = (t[-1] - t[0]) / period                                # orbits in the run
    for j, w in enumerate(wheels):
        omega = h[:, j] / w.h_max * wheel_rpm / 60.0               # rev/s
        revs.append(np.sum(np.abs(omega) * dt) / flown)
        sign = np.sign(h[np.abs(h[:, j]) > 1e-7, j])
        crossings.append(np.count_nonzero(np.diff(sign)) / flown)
        rpm.append(np.mean(np.abs(omega)) * 60.0)

    # Rods: duty per body axis
    m_max = max((rod.m_max for rod in cfg.magnetorquers.rods), default=1.0)
    duty = np.mean(np.abs(result.m_cmd_hist), axis=0) / m_max if len(result.m_cmd_hist) else np.zeros(3)

    # Orbit decay through the solar cycle from the epoch; from solar maximum; and in a low-drag attitude
    sc = cfg.spacecraft
    area = _mean_area(result, cfg)
    min_area = min(sc.length_y * sc.length_z, sc.length_x * sc.length_z, sc.length_x * sc.length_y)
    ballistic = DRAG_COEFFICIENT * area / sc.mass_kg
    alt0 = cfg.orbital_elements.altitude_km
    epoch_year = 2000.0 + (cfg.epoch_jd - 2451545.0) / 365.25
    cycle = lambda t: solar_factor(epoch_year + t, solar_max_factor, solar_max_year)
    worst = lambda t: solar_factor(solar_max_year + t, solar_max_factor, solar_max_year)
    curves = [decay(alt0, ballistic, cycle), decay(alt0, ballistic, worst),
              decay(alt0, DRAG_COEFFICIENT * min_area / sc.mass_kg, cycle)]
    grid = np.unique(np.concatenate([c[0] for c in curves]))      # every curve's own steps, to its re-entry
    alt_cycle, alt_max, alt_low = (np.interp(grid, tc, ac, right=np.nan) for tc, ac in curves)

    # Control floor: rod duty grows with the aerodynamic share of the disturbance torque
    dist = result.disturbance_hist
    total = np.mean(np.linalg.norm(sum(dist.values()), axis=1)) if dist else 0.0
    aero = np.mean(np.linalg.norm(dist['aerodynamic'], axis=1)) if 'aerodynamic' in dist else 0.0
    share = aero / total if total > 0 else 0.0
    d0 = float(np.max(duty))
    # duty(R) = d0 · ((1 − share) + share · R) reaches the limit at R = ((limit / d0) − (1 − share)) / share
    ratio = ((ROD_DUTY_LIMIT / d0) - (1.0 - share)) / share if share > 0 and d0 > 0 else np.inf
    floor = _floor_km(alt0, ratio) if np.isfinite(ratio) and ratio > 1.0 else (alt0 if ratio <= 1.0 else REENTRY_KM)

    return Wear(years, period, orbits, dod, life, used, capacity, eol_min, soc_floor,
                np.array(revs), np.array(crossings), np.array(rpm), rated_revs, duty,
                tol, tol / (years * 8766.0), area, min_area, ballistic, epoch_year, grid, alt_cycle, alt_max,
                alt_low, *(float(c[0][-1]) for c in curves), float(share), float(floor))


def routine_config(base: SimConfig, orbits: float) -> SimConfig:
    """Routine imaging operations from nominal nadir, for `orbits` orbits."""
    from ..ops.phases import mission_config
    cfg = mission_config(base, 5, 5, routine=True)
    return replace(cfg, duration_s=orbits * cfg.orbital_elements.period_s)


@dataclass(frozen=True)
class LifetimeAnalysis(Analysis):
    """Wear over the mission, from a few orbits of routine operations."""
    name = 'Lifetime'
    group = 'Operations'
    icon = '⏳'
    done_status = 'Lifetime analysis complete.'

    years: float = param(3.0, 'Mission length (years)', hint='  ← MIS-005')
    orbits: float = param(3.0, 'Routine orbits flown')
    cycles_100: float = param(500.0, 'Battery cycle life at 100% DoD', hint='  ← assumed: 18650 Li-ion class')
    cycle_exponent: float = param(2.0, 'Cycle-life exponent k', hint='  ← assumed: N = N₁₀₀·DoD^−k')
    wheel_rpm: float = param(6000.0, 'Wheel speed at full momentum (rpm)', hint='  ← assumed: class-typical')
    rated_revs: float = param(5e9, 'Wheel bearing life (revolutions)', hint='  ← assumed: set from qualification')
    solar_max_factor: float = param(3.0, 'Density at solar maximum (× average)', hint='  ← assumed; 1/F at minimum')
    solar_max_year: float = param(2024.8, 'Year of solar maximum', hint='  ← cycle 25 peaked late 2024')

    def running_status(self) -> str:
        return 'Lifetime: flying routine operations…'

    def topic(self, cfg: SimConfig) -> str:
        return 'lifetime'

    def run(self, cfg: SimConfig, progress: Progress) -> AnalysisResult:
        from ..verification import flight_config
        base = flight_config(fidelity=FIDELITIES['Quick'], dt_out=10.0, fsw_target=cfg.fsw_target)
        run_cfg = routine_config(base, self.orbits)
        result = run_simulation(run_cfg, progress_callback=lambda f: progress(0.95 * f, None),
                                rng=np.random.default_rng(0))
        progress(0.97, 'Lifetime: adding up the wear…')
        w = wear(result, run_cfg, self.years, self.cycles_100, self.cycle_exponent, wheel_rpm=self.wheel_rpm,
                 rated_revs=self.rated_revs, solar_max_factor=self.solar_max_factor,
                 solar_max_year=self.solar_max_year)
        return AnalysisResult(nominal=result, lifetime=w, summary=f'  |  {w.summary()}')
