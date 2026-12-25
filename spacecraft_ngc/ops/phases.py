"""
Mission phases: early operations to routine imaging, as a sequence a run can cover in part.

    1  Separation and detumble     B-dot from the tip-off rates; then sun-safe on its own
    2  Sun-safe and first contact  power-positive spin; operators commission when the battery allows
    3  Commissioning               a calibration maneuver for the gyro bias; then NOMINAL
    4  Nominal nadir               imager at nadir, array yawed to the Sun, for one orbit
    5  Imaging                     operators plan passes and uplink time-tagged IMAGE_TARGET loads

A run covers phases first..last.  Starting after phase 1 places the spacecraft in that
phase's start state (attitude, rate, modes), as if the earlier phases had gone to plan.
The run stops when the last phase completes, or when a phase overruns its time cap: an
overrun is a result in itself (the phase did not go to plan).  With `routine` set, the
team carries on after the last phase instead (routine imaging) until the run's duration
ends: the anomaly drills fly that.

Phase progress is judged from the flight software's telemetry at every step: the
simulation's bookkeeping.  The operator acts only on what reaches the ground in contact:
the received status and events (comms/archive.py), with a power reading from this pass.

    mission_config(cfg, first, last) -> the SimConfig for those phases
"""

from dataclasses import dataclass, field, replace

import numpy as np

from ..fsw import allocation
from ..fsw import guidance as g
from ..fsw.messages import AdcsMode as M, FswEvent, Opcode, Reason, SystemMode as S, Unit
from ..fsw.modes import ModeConfig
from ..params import param
from ..physics.orbit import MU_EARTH, elements_to_eci
from ..utils.frames import sun_vector_eci
from .ground import GROUND_STATIONS, IMAGING_TARGETS
from .planner import choose, find_windows
from .segment import GroundRun


@dataclass(frozen=True)
class Phase:
    number: int
    name: str
    goal: str                    # exit criterion, as operators state it
    cap_orbits: float            # time allowed
    system: S                    # start state when a run begins in this phase
    adcs: M


PHASES = (
    Phase(1, 'Separation and detumble', 'sun-safe reached on board', 4, S.SAFE, M.DETUMBLE),
    Phase(2, 'Sun-safe and first contact', 'COMMISSIONING commanded', 6, S.SAFE, M.SUN_SAFE),
    Phase(3, 'Commissioning', 'gyro calibration done, NOMINAL commanded', 4, S.COMMISSIONING, M.SUN_POINT),
    Phase(4, 'Nominal nadir', 'nadir held for one orbit', 2, S.NOMINAL, M.NADIR),
    Phase(5, 'Imaging', 'one imaging window completed', 8, S.NOMINAL, M.NADIR),
)
PHASE_BY_NUMBER = {p.number: p for p in PHASES}


def orbit_period(cfg) -> float:
    a = cfg.orbital_elements.sma_km * 1000.0
    return 2.0 * np.pi * np.sqrt(a ** 3 / MU_EARTH)


@dataclass(frozen=True)
class MissionOperations:
    """The operations team, following the phase procedures."""
    first: int = 1
    last: int = 5
    stations: tuple = field(default_factory=lambda: tuple(GROUND_STATIONS.values())[:2])
    targets: tuple = field(default_factory=lambda: tuple(IMAGING_TARGETS.values()))
    commission_soc: float = param(0.6, 'Commission at state of charge ≥')
    calibration_s: float = param(1200.0, 'Gyro calibration (s)')
    imaging_duration_s: float = param(60.0, 'Imaging window (s)')
    plan_horizon_s: float = param(3 * 3600.0, 'Planning horizon (s)')
    windows_per_contact: int = param(2, 'Windows uplinked per contact')
    routine: bool = param(False, 'Carry on with routine operations after the last phase')

    def start(self, cfg) -> GroundRun:
        return _OperationsRun(cfg, self)


class _OperationsRun(GroundRun):
    def __init__(self, cfg, ops: MissionOperations):
        super().__init__(cfg)
        from ..fsw.uplink import fsw_params             # here: uplink imports the estimators
        self.ops = ops
        self.params = fsw_params(cfg)
        self.layout = g.Layout(self.params)
        n = self.params.n_wheels
        self.wheel_axes = np.asarray(self.params.wheel_axes[:3 * n], float).reshape(n, 3).T
        self.period = orbit_period(cfg)
        self.phase = ops.first
        self.phase_start = 0.0
        self.phases: list[tuple[int, float, float, bool]] = []    # (phase, start, end, completed)
        self.nadir_since = None
        self.calibrated = ops.first > 3
        self.calibration_seen = False
        self.acted_contact: dict = {}                  # action -> contact number it was last sent in
        self.planned: list = []          # windows already uplinked
        self.routine = False             # the last phase is complete and the team carries on
        self.log.append((0.0, f'phase {self.phase}: {PHASE_BY_NUMBER[self.phase].name}'))

    # ---- bookkeeping: every step, from on-board telemetry
    def observe(self, t, tlm):
        if self.done or self.routine:
            return
        p = self.phase
        if tlm.adcs_mode == M.CALIBRATION:
            self.calibration_seen = True
        if self.calibration_seen and tlm.adcs_mode != M.CALIBRATION:
            self.calibrated = True
        if tlm.system_mode == S.NOMINAL and tlm.adcs_mode == M.NADIR:
            self.nadir_since = t if self.nadir_since is None else self.nadir_since
        else:
            self.nadir_since = None
        imaged = any(k == FswEvent.ADCS_MODE and d == Reason.IMAGING_END
                     for k, d in zip(tlm.event_kind, tlm.event_detail))
        complete = {1: tlm.adcs_mode == M.SUN_SAFE,
                    2: tlm.system_mode in (S.COMMISSIONING, S.NOMINAL),
                    3: tlm.system_mode == S.NOMINAL,
                    4: self.nadir_since is not None and t - self.nadir_since >= self.period,
                    5: imaged}[p]
        if complete:
            self.phases.append((p, self.phase_start, t, True))
            self.log.append((t, f'phase {p} complete: {PHASE_BY_NUMBER[p].goal}'))
            if p >= self.ops.last:
                if self.ops.routine:
                    self.routine = True
                    self.log.append((t, 'routine operations'))
                else:
                    self.done = True
                return
            self.phase, self.phase_start = p + 1, t
            self.log.append((t, f'phase {self.phase}: {PHASE_BY_NUMBER[self.phase].name}'))
        elif t - self.phase_start > PHASE_BY_NUMBER[p].cap_orbits * self.period:
            self.phases.append((p, self.phase_start, t, False))
            self.log.append((t, f'phase {p} overran its {PHASE_BY_NUMBER[p].cap_orbits:g}-orbit cap: stopping'))
            self.done = True

    # ---- the operator: in contact only
    def _once(self, action: str) -> bool:
        """True the first time an action is due in this contact."""
        if self.acted_contact.get(action) == self.contacts:
            return False
        self.acted_contact[action] = self.contacts
        return True

    def operate(self, d):
        st, ops, p = d.status, self.ops, self.phase
        healthy = not any(st.unit_failed)
        if p >= 2 and st.system_mode == S.SAFE:
            # Commissioning (phase 2) and anomaly recovery (later phases) are the same procedure:
            # in a stable sun-safe spin, with charge to spare, command the phase's system mode.
            target = S.COMMISSIONING if p <= 3 else S.NOMINAL
            # The team knows the hardware: without the gyro, or with too few healthy wheels for
            # three-axis control, the flight software refuses wheel modes, so recovery waits for
            # a new plan.
            wheel_ok = ~np.asarray(st.unit_failed[Unit.WHEEL_1:Unit.WHEEL_1 + self.wheel_axes.shape[1]], bool)
            lost = ('the gyro is isolated' if st.unit_failed[Unit.IMU] else
                    'the healthy wheels cannot control three axes'
                    if not allocation.wheels_span(self.wheel_axes, wheel_ok.astype(float)) else None)
            if lost:
                if self._once('hold'):
                    self.log.append((d.t, f'recovery held: {lost}; staying in sun-safe'))
                return
            if st.adcs_mode == M.SUN_SAFE and st.soc >= ops.commission_soc and self._once('recover'):
                why = 'commissioning' if p == 2 else 'recovery from safe mode'
                if not healthy:
                    failed = ', '.join(Unit(i).name for i, f in enumerate(st.unit_failed) if f)
                    why += f' (isolated units: {failed})'
                self.send(Opcode.SET_SYSTEM_MODE, d.t, why, system_mode=target)
            return
        if p == 3 and st.system_mode == S.COMMISSIONING:
            if not self.calibrated and st.adcs_mode != M.CALIBRATION and self._once('calibrate'):
                self.send(Opcode.START_CALIBRATION, d.t, 'gyro bias calibration', arg=(ops.calibration_s, 0, 0, 0))
            elif self.calibrated and self._once('nominal'):
                self.send(Opcode.SET_SYSTEM_MODE, d.t, 'commissioning complete', system_mode=S.NOMINAL)
            return
        if p == 5 and st.system_mode == S.NOMINAL and self._once('plan'):
            self._plan(d)

    def _plan(self, d):
        ops, prm = self.ops, self.params
        if not self.layout.has_star or d.status.unit_failed[Unit.STAR_TRACKER]:
            self.log.append((d.t, 'no imaging: star tracker unavailable'))
            return
        windows = find_windows(d.r, d.v, d.t, ops.plan_horizon_s, ops.targets, self.cfg.epoch_jd, self.layout,
                               np.degrees(prm.max_off_nadir), ops.imaging_duration_s, prm.imaging_lead,
                               prm.slew_rate, prm.slew_accel)
        chosen = choose(windows, d.t + 120.0, ops.windows_per_contact, self.planned)
        if not chosen:
            self.log.append((d.t, f'no imaging windows in the next {ops.plan_horizon_s / 3600:.0f} h'))
        for w in chosen:
            self.planned.append(w)
            x = w.target
            self.send(Opcode.IMAGE_TARGET, d.t, f'{x.name}, {w.off_nadir_deg:.1f}° off nadir at t = {w.t_mid:.0f} s',
                      exec_time=w.exec_time, arg=(x.lat_deg, x.lon_deg, x.alt_m, w.duration_s))


def start_state(cfg, phase: int):
    """(q0, ω0) for a run that begins in `phase`: the attitude the earlier phases leave behind."""
    from ..fsw.uplink import fsw_params
    if phase == 1:
        return cfg.q0, cfg.omega0
    L = g.Layout(fsw_params(cfg))
    r, v = elements_to_eci(cfg.orbital_elements)
    sun = sun_vector_eci(0.0, cfg.epoch_jd)
    if phase == 2:
        spin = np.radians((cfg.modes or ModeConfig()).ss_spin_deg_s)
        return g.sun_point(L, r, sun), spin * L.array / np.linalg.norm(L.array)
    if phase == 3:
        return g.sun_point(L, r, sun), np.zeros(3)
    q0 = g.nadir(L, r, sun)
    a = g.accel_two_body(r)
    q1 = g.nadir(L, r + v + 0.5 * a, sun)
    return q0, g.rate_between(q0, q1, 1.0)


def mission_config(cfg, first: int = 1, last: int = 5, **ops_kw):
    """cfg set up to fly phases first..last under MissionOperations."""
    if not 1 <= first <= last <= len(PHASES):
        raise ValueError(f'phases must satisfy 1 ≤ first ≤ last ≤ {len(PHASES)}')
    ph = PHASE_BY_NUMBER[first]
    modes = replace(cfg.modes or ModeConfig(), initial_system_mode=ph.system.name, initial_adcs_mode=ph.adcs.name)
    cfg = replace(cfg, modes=modes, ground=MissionOperations(first, last, **ops_kw))
    if first == 1:
        # Separation: the receiver was off through launch, so it starts cold (no almanac, no
        # time, no position) and navigation runs on the uploaded state vector until its first fix.
        cfg = replace(cfg, sensors=tuple(replace(s, cold_start=True) if s.kind == 'gnss' else s
                                         for s in cfg.sensors))
    q0, omega0 = start_state(cfg, first)
    caps = sum(PHASE_BY_NUMBER[n].cap_orbits for n in range(first, last + 1))
    return replace(cfg, q0=np.asarray(q0, float), omega0=np.asarray(omega0, float),
                   duration_s=caps * orbit_period(cfg))
