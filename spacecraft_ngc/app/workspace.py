"""
Everything the user has configured, with no GUI code: the web pages, the guided tours and
the tests all drive this one model.

A `Workspace` holds the spacecraft (bus, rods, wheels, sensors, solar faces) and every
setting a run needs, as the dataclasses the simulation already uses.  `config()` builds the
SimConfig a run flies; `apply_scenario()` loads a named scenario.  Each change made through
`edit()` is undoable.
"""

from __future__ import annotations

import copy
from contextlib import contextmanager
from dataclasses import dataclass, field, replace

import numpy as np

from ..analysis import ANALYSES
from ..buses import apply_preset
from ..comms.cdh import CdhConfig
from ..comms.link import RadioLink
from ..control.laws import CONTROL_LAWS
from ..estimation import ESTIMATORS
from ..faults import FAULT_TYPES
from ..fidelity import FIDELITIES
from ..fsw.modes import ModeConfig
from ..fsw.navigation import NavConfig
from ..layouts import LAYOUTS
from ..ops.ground import GROUND_STATIONS, IMAGING_TARGETS
from ..ops.phases import PHASES, MissionOperations, mission_config
from ..params import tunable_fields
from ..physics.attitude import SpacecraftProperties
from ..physics.disturbances import DISTURBANCES
from ..physics.magnetorquer import FACE_NORMALS, MagnetorquerAssembly, TorqueRod
from ..physics.orbit import OrbitalElements
from ..physics.power import PowerSystem
from ..physics.reaction_wheel import ReactionWheel, WheelAssembly, default_wheels
from ..physics.magnetorquer import default_rods
from ..scenarios import SCENARIOS
from ..sensors import default_sensors
from ..simulation import SimConfig
from ..utils.quaternions import euler_to_quat

LAWS = {c.key: c for c in CONTROL_LAWS}
ESTIMATOR_TYPES = {c.key: c for c in ESTIMATORS}
FAULTS = {c.key: c for c in FAULT_TYPES}
ANALYSIS_TYPES = {c.__name__: c for c in ANALYSES}
FACES = tuple(FACE_NORMALS)                       # '+X', '-X', ...
UNDO_DEPTH = 50


@dataclass
class Mission:
    """Fly mission phases with the mode manager and a ground team (off: one control law)."""
    enabled: bool = False
    first: int = 1
    last: int = len(PHASES)
    stations: list = field(default_factory=lambda: list(GROUND_STATIONS)[:2])
    targets: list = field(default_factory=lambda: list(IMAGING_TARGETS))
    operations: MissionOperations = field(default_factory=MissionOperations)
    modes: ModeConfig = field(default_factory=ModeConfig)
    layout: str = next(iter(LAYOUTS))


@dataclass
class Model:
    """The configuration itself: what an undo snapshot copies."""
    spacecraft: SpacecraftProperties = field(default_factory=SpacecraftProperties)
    rods: list = field(default_factory=lambda: list(default_rods()))
    wheels: list = field(default_factory=list)
    sensors: list = field(default_factory=lambda: list(default_sensors()))
    solar_faces: list = field(default_factory=lambda: ['+Z', '-Z'])
    orbit: OrbitalElements = field(default_factory=OrbitalElements)
    epoch_jd: float = 2451545.0
    duration_s: float = 5400.0
    dt_out: float = 2.0
    fidelity: str = 'Standard'
    fsw_rate_hz: float | None = None
    fsw_target: str = 'python'
    control: str = 'bdot'
    laws: dict = field(default_factory=lambda: {k: c() for k, c in LAWS.items()})
    estimator: str = 'gyro'
    estimators: dict = field(default_factory=lambda: {k: c() for k, c in ESTIMATOR_TYPES.items()})
    navigation: NavConfig = field(default_factory=NavConfig)
    power: PowerSystem = field(default_factory=PowerSystem)
    cdh: CdhConfig = field(default_factory=CdhConfig)
    link: RadioLink = field(default_factory=RadioLink)
    euler0_deg: tuple = (0.0, 0.0, 0.0)
    omega0: tuple = (0.05, 0.03, -0.02)
    target_euler_deg: tuple = (0.0, 0.0, 0.0)
    h_wheels0: tuple | None = None
    disturbances: list = field(default_factory=lambda: [d.key for d in DISTURBANCES])
    mission: Mission = field(default_factory=Mission)
    payload: object = None
    faults: dict = field(default_factory=lambda: {k: c() for k, c in FAULTS.items()})
    analyses: dict = field(default_factory=lambda: {k: c() for k, c in ANALYSIS_TYPES.items()})
    hardware_seed: int | None = None
    calibration: object = None
    scenario: str | None = None


class Workspace:
    """A user's configuration, its undo history, and listeners told of each change."""

    def __init__(self, model: Model | None = None):
        self.m = model or Model()
        self._undo: list[Model] = []
        self._redo: list[Model] = []
        self._listeners = []
        self.revision = 0                     # bumps on every change; pages compare it

    # --- change tracking -------------------------------------------------------------

    def on_change(self, fn):
        self._listeners.append(fn)
        return fn

    def _changed(self, what: str):
        self.revision += 1
        for fn in list(self._listeners):
            fn(what)

    @contextmanager
    def edit(self, what: str = 'config'):
        """Change the model inside this block; the state before it is one undo step."""
        before = copy.deepcopy(self.m)
        try:
            yield self.m
        except Exception:
            self.m = before                   # a failed edit leaves nothing half-done
            raise
        self._undo.append(before)
        del self._undo[:-UNDO_DEPTH]
        self._redo.clear()
        self._changed(what)

    def set(self, path: str, value, what: str = None):
        """Set a dotted attribute (`'orbit.sma_km'`, `'laws.bdot.gain'`) as one undo step."""
        with self.edit(what or path.split('.')[0]):
            _set_path(self.m, path, value)

    def get(self, path: str):
        return _get_path(self.m, path)

    @property
    def can_undo(self) -> bool:
        return bool(self._undo)

    @property
    def can_redo(self) -> bool:
        return bool(self._redo)

    def undo(self):
        if self._undo:
            self._redo.append(self.m)
            self.m = self._undo.pop()
            self._changed('undo')

    def redo(self):
        if self._redo:
            self._undo.append(self.m)
            self.m = self._redo.pop()
            self._changed('redo')

    def reset(self):
        with self.edit('reset'):
            self.m.__dict__.update(Model().__dict__)

    # --- the spacecraft --------------------------------------------------------------

    @property
    def lengths(self) -> tuple:
        sc = self.m.spacecraft
        return sc.length_x, sc.length_y, sc.length_z

    def apply_bus(self, name: str):
        with self.edit('spacecraft'):
            apply_preset(self.m.spacecraft, name)

    def add_rod(self, place: str, m_max: float = 0.2):
        """A rod on a face ('+X') or along an internal axis ('X')."""
        if place in FACE_NORMALS:
            rod = TorqueRod(location=f'{place} face', axis_body=FACE_NORMALS[place].copy(), m_max=m_max)
        else:
            rod = TorqueRod(location=f'Internal {place}-axis', axis_body=np.eye(3)['XYZ'.index(place)],
                            m_max=m_max)
        with self.edit('rods'):
            self.m.rods.append(rod)

    def remove_rod(self, i: int):
        with self.edit('rods'):
            del self.m.rods[i]

    def add_wheel(self, axis: str, product: str):
        with self.edit('wheels'):
            self.m.wheels.append(ReactionWheel.from_datasheet(product, f'Internal {axis}-axis',
                                                              np.eye(3)['XYZ'.index(axis)]))

    def remove_wheel(self, i: int):
        with self.edit('wheels'):
            del self.m.wheels[i]

    def add_sensor(self, sensor):
        with self.edit('sensors'):
            self.m.sensors.append(sensor)

    def replace_sensor(self, i: int, sensor):
        with self.edit('sensors'):
            self.m.sensors[i] = sensor

    def remove_sensor(self, i: int):
        with self.edit('sensors'):
            del self.m.sensors[i]

    def toggle_solar_face(self, face: str):
        with self.edit('spacecraft'):
            faces = self.m.solar_faces
            faces.remove(face) if face in faces else faces.append(face)

    def apply_layout(self, name: str):
        """Install a hardware layout: sensors, solar array, payload, rods and wheels."""
        with self.edit('layout'):
            self._install_layout(name)

    def _install_layout(self, name: str):
        layout = LAYOUTS[name](self.lengths)
        self.m.sensors = list(layout.sensors)
        if layout.rods is not None:
            self.m.rods = list(layout.rods)
        if layout.wheels is not None:
            self.m.wheels = list(layout.wheels)
        self.m.solar_faces = [f for f, n in FACE_NORMALS.items()
                              if any(np.allclose(n, x) for x in layout.solar_panel_normals)]
        self.m.payload = layout.payload
        self.m.mission.layout = name

    # --- scenarios ---------------------------------------------------------------------

    def apply_scenario(self, name: str):
        """Every input set to the scenario (sensors return to their default placement)."""
        scn = SCENARIOS[name]
        with self.edit('scenario'):
            m = self.m
            if scn.bus:
                apply_preset(m.spacecraft, scn.bus)
            m.sensors = list(scn.apply_sensors(default_sensors(self.lengths)))
            m.wheels = list(default_wheels()) if scn.wheels else []
            m.control = scn.control
            m.laws[scn.control] = scn.control_law()
            m.estimator = scn.estimator
            m.estimators[scn.estimator] = scn.state_estimator()
            m.fidelity, m.fsw_rate_hz, m.hardware_seed = scn.fidelity, scn.fsw_rate_hz, scn.hardware_seed
            m.euler0_deg, m.omega0 = tuple(scn.euler0_deg), tuple(scn.omega0_rad_s)
            m.target_euler_deg = tuple(scn.target_euler_deg)
            m.h_wheels0 = None if scn.h_wheels0_Nms is None else tuple(scn.h_wheels0_Nms)
            m.orbit = replace(OrbitalElements(), **scn.orbit)
            m.epoch_jd = scn.epoch_jd
            m.disturbances = [d.key for d in DISTURBANCES
                              if scn.disturbances is None or d.key in scn.disturbances]
            m.duration_s, m.dt_out = scn.duration_s, scn.dt_out
            if scn.layout:
                self._install_layout(scn.layout)
                m.sensors = list(scn.apply_sensors(m.sensors))
            m.mission.enabled = scn.mission is not None
            if scn.mission is not None:
                m.mission.first, m.mission.last = scn.mission
            m.faults = {k: (c(enabled=True, **scn.faults[k]) if k in scn.faults else c())
                        for k, c in FAULTS.items()}
            m.scenario = name

    # --- building a run ----------------------------------------------------------------

    def problems(self) -> list[str]:
        """What stops a run, in words the user can act on (empty: ready)."""
        m, out = self.m, []
        if not m.rods and not m.wheels:
            out.append('Add at least one torque rod or reaction wheel.')
        if m.h_wheels0 is not None and len(m.h_wheels0) != len(m.wheels):
            out.append(f'Initial wheel momentum lists {len(m.h_wheels0)} values for {len(m.wheels)} wheels.')
        if m.mission.enabled and m.mission.first > m.mission.last:
            out.append('The first mission phase comes after the last.')
        if m.fsw_rate_hz is not None and not m.fsw_rate_hz > 0:
            out.append('The flight-software rate must be positive.')
        return out

    def config(self) -> SimConfig:
        """The SimConfig a run flies (ValueError when `problems()` is not empty)."""
        bad = self.problems()
        if bad:
            raise ValueError(' '.join(bad))
        m = self.m
        cfg = SimConfig(
            spacecraft=copy.deepcopy(m.spacecraft),
            magnetorquers=MagnetorquerAssembly(copy.deepcopy(m.rods)),
            wheels=WheelAssembly(copy.deepcopy(m.wheels)),
            sensors=tuple(m.sensors),
            orbital_elements=m.orbit,
            epoch_jd=m.epoch_jd,
            q0=euler_to_quat(*np.radians(m.euler0_deg)),
            omega0=np.array(m.omega0, float),
            h_wheels0=None if m.h_wheels0 is None else np.array(m.h_wheels0, float),
            duration_s=m.duration_s,
            dt_out=m.dt_out,
            fidelity=FIDELITIES[m.fidelity],
            fsw_rate_hz=m.fsw_rate_hz,
            control=m.laws[m.control],
            estimator=m.estimators[m.estimator],
            q_desired=euler_to_quat(*np.radians(m.target_euler_deg)),
            fsw_target=m.fsw_target,
            disturbances=tuple(m.disturbances),
            solar_panel_normals=[FACE_NORMALS[f].copy() for f in m.solar_faces],
            power=m.power,
            cdh=replace(m.cdh, link=m.link),
            navigation=m.navigation,
            payload=m.payload,
            faults=tuple(f for f in m.faults.values() if f.enabled),
            hardware_seed=m.hardware_seed,
            calibration=m.calibration,
        )
        if not m.mission.enabled:
            return cfg
        mi = m.mission
        ops = {f.name: getattr(mi.operations, f.name) for f in tunable_fields(MissionOperations)}
        return mission_config(replace(cfg, modes=mi.modes), mi.first, mi.last,
                              stations=tuple(GROUND_STATIONS[s] for s in mi.stations),
                              targets=tuple(IMAGING_TARGETS[t] for t in mi.targets), **ops)

    def analysis(self, name: str):
        """The analysis with the parameters the user set (by class name, e.g. 'MonteCarlo')."""
        return self.m.analyses[name]


def _get_path(obj, path: str):
    for part in path.split('.'):
        obj = obj[part] if isinstance(obj, dict) else getattr(obj, part)
    return obj


def _set_path(obj, path: str, value):
    """Set a dotted path; frozen dataclasses on the way are rebuilt with `replace`."""
    head, _, rest = path.partition('.')
    if not rest:
        if isinstance(obj, dict):
            obj[head] = value
        else:
            setattr(obj, head, value)
        return
    child = obj[head] if isinstance(obj, dict) else getattr(obj, head)
    if _frozen(child):
        child = _replaced(child, rest, value)
        if isinstance(obj, dict):
            obj[head] = child
        else:
            setattr(obj, head, child)
    else:
        _set_path(child, rest, value)


def _frozen(obj) -> bool:
    params = getattr(type(obj), '__dataclass_params__', None)
    return bool(params and params.frozen)


def _replaced(obj, path: str, value):
    head, _, rest = path.partition('.')
    if not rest:
        return replace(obj, **{head: value})
    return replace(obj, **{head: _replaced(getattr(obj, head), rest, value)})
