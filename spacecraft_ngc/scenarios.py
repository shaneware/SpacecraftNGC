"""
Named scenarios: a complete starting point for a run, stored as plain data.

A Scenario holds only JSON types (str, float, bool, list, dict) so it can be
saved, loaded, diffed, or written by a tool, e.g. an LLM that turns a mission
ConOps into initial conditions.  `Scenario.from_dict(json.load(f))` parses it;
`to_config(base)` applies it to the current spacecraft (bus, rods and sensor
placement come from `base`; the scenario overrides what it names, and a
scenario that names a `bus` preset replaces the bus).

A scenario can also name a hardware `layout` (layouts.py: sensors, array, payload,
actuators), inject `faults` (faults.py, by key, with their parameters), and fly
`mission` phases [first, last] under the mode manager and ground operations
(ops/phases.py), which then set the initial state and the duration.

To add a scenario: append a Scenario to SCENARIOS.  Unknown keys in a dict are
rejected so a typo cannot silently fall back to a default.
"""

from dataclasses import asdict, dataclass, field, fields, replace

import numpy as np

from .control.laws import CONTROL_LAWS
from .estimation import ESTIMATORS
from .buses import BUS_PRESETS, bus_preset
from .catalog import datasheet
from .faults import FAULTS_BY_KEY, fault
from .fidelity import FIDELITIES
from .layouts import LAYOUTS, apply_layout
from .mission import REFERENCE_MISSION, sun_synchronous_inclination
from .physics.disturbances import DISTURBANCE_KEYS
from .physics.orbit import OrbitalElements
from .physics.reaction_wheel import WheelAssembly, default_wheels
from .utils.quaternions import euler_to_quat

_LAWS = {law.key: law for law in CONTROL_LAWS}
_ESTIMATORS = {e.key: e for e in ESTIMATORS}


@dataclass(frozen=True)
class Scenario:
    name: str
    description: str                        # what happens and what to look for
    control: str = 'bdot'                   # a ControlLaw key
    control_params: dict = field(default_factory=dict)
    estimator: str = 'gyro'                 # an Estimator key
    estimator_params: dict = field(default_factory=dict)
    fidelity: str = 'Standard'              # a FIDELITIES name
    fsw_rate_hz: float = None               # flight-software rate; None = the fidelity's step
    euler0_deg: list = field(default_factory=lambda: [0.0, 0.0, 0.0])        # roll, pitch, yaw
    omega0_rad_s: list = field(default_factory=lambda: [0.05, 0.03, -0.02])
    target_euler_deg: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    wheels: bool = False                    # fit three RWP050 reaction wheels
    h_wheels0_Nms: list = None              # initial momentum per wheel
    sensors: dict = field(default_factory=dict)   # sensor name -> {field: value}, e.g. {'Star tracker': {'enabled': False}}
    orbit: dict = field(default_factory=dict)     # OrbitalElements fields
    epoch_jd: float = 2451545.0                   # J2000.0
    bus: str = None                               # a BUS_PRESETS name; None keeps the current bus
    disturbances: list = None                     # disturbance keys; None = all of them
    duration_s: float = 5400.0
    dt_out: float = 2.0
    layout: str = None                            # a LAYOUTS name; None keeps the current hardware
    faults: dict = field(default_factory=dict)    # fault key -> {field: value}, e.g. {'gyro_failure': {'start_s': 600}}
    mission: list = None                          # [first, last] mission phases; None = one control law
    hardware_seed: int = None                     # one flight unit (fixed sensor errors repeat); None = new each run

    def __post_init__(self):
        if self.control not in _LAWS:
            raise ValueError(f"unknown control law '{self.control}'")
        if self.estimator not in _ESTIMATORS:
            raise ValueError(f"unknown estimator '{self.estimator}'")
        if self.fidelity not in FIDELITIES:
            raise ValueError(f"unknown fidelity '{self.fidelity}'")
        _check_keys(_LAWS[self.control], self.control_params)
        _check_keys(_ESTIMATORS[self.estimator], self.estimator_params)
        _check_keys(OrbitalElements, self.orbit)
        if self.bus is not None and self.bus not in BUS_PRESETS:
            raise ValueError(f"unknown bus preset '{self.bus}'")
        unknown = set(self.disturbances or ()) - set(DISTURBANCE_KEYS)
        if unknown:
            raise ValueError(f"unknown disturbance(s) {sorted(unknown)}")
        if self.layout is not None and self.layout not in LAYOUTS:
            raise ValueError(f"unknown layout '{self.layout}'")
        for key, kw in self.faults.items():
            if key not in FAULTS_BY_KEY:
                raise ValueError(f"unknown fault '{key}'")
            _check_keys(FAULTS_BY_KEY[key], kw)
        if self.mission is not None:
            from .ops.phases import PHASES
            first, last = self.mission
            if not 1 <= first <= last <= len(PHASES):
                raise ValueError(f"mission phases must satisfy 1 ≤ first ≤ last ≤ {len(PHASES)}")

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict) -> 'Scenario':
        _check_keys(cls, d)
        return cls(**d)

    def control_law(self):
        return _LAWS[self.control](**self.control_params)

    def state_estimator(self):
        return _ESTIMATORS[self.estimator](**self.estimator_params)

    def apply_sensors(self, sensors) -> tuple:
        """`sensors` with this scenario's per-sensor overrides applied (matched by name)."""
        unknown = set(self.sensors) - {s.name for s in sensors}
        if unknown:
            raise ValueError(f"scenario names sensors not on this spacecraft: {sorted(unknown)}")
        out = []
        for s in sensors:
            overrides = self.sensors.get(s.name, {})
            _check_keys(type(s), overrides)
            out.append(replace(s, **overrides))
        return tuple(out)

    def injected_faults(self) -> tuple:
        return tuple(fault(key, **kw) for key, kw in self.faults.items())

    def to_config(self, base):
        """The SimConfig this scenario describes, on the spacecraft in `base`."""
        if self.bus:
            base = replace(base, spacecraft=bus_preset(self.bus))
        if self.layout:
            base = apply_layout(base, self.layout)          # sensors, array, payload, rods, wheels
        sensors = self.apply_sensors(base.sensors)
        wheels = (base.wheels if self.layout else
                  WheelAssembly(default_wheels()) if self.wheels else WheelAssembly())
        cfg = replace(
            base,
            epoch_jd=self.epoch_jd,
            disturbances=DISTURBANCE_KEYS if self.disturbances is None else tuple(self.disturbances),
            control=self.control_law(), estimator=self.state_estimator(),
            fidelity=FIDELITIES[self.fidelity], fsw_rate_hz=self.fsw_rate_hz,
            q0=euler_to_quat(*np.radians(self.euler0_deg)),
            omega0=np.asarray(self.omega0_rad_s, float),
            q_desired=euler_to_quat(*np.radians(self.target_euler_deg)),
            wheels=wheels,
            h_wheels0=None if self.h_wheels0_Nms is None else np.asarray(self.h_wheels0_Nms, float),
            sensors=tuple(sensors),
            orbital_elements=replace(base.orbital_elements, **self.orbit),
            duration_s=self.duration_s, dt_out=self.dt_out,
            faults=self.injected_faults(),
            hardware_seed=self.hardware_seed,
        )
        if self.mission is not None:
            from .ops.phases import mission_config
            cfg = mission_config(cfg, *self.mission)
        return cfg


def _check_keys(cls, d: dict):
    allowed = {f.name for f in fields(cls)}
    unknown = set(d) - allowed
    if unknown:
        raise ValueError(f"{cls.__name__} has no field(s) {sorted(unknown)}")


TUMBLE = [0.10, -0.08, 0.06]   # rad/s, ≈ 8 °/s: a typical post-separation tip-off rate

_REF = REFERENCE_MISSION
REF_ORBIT = {k: getattr(_REF.orbit, k) for k in ('sma_km', 'ecc', 'inc_deg', 'raan_deg', 'argp_deg', 'nu_deg')}
TIPOFF = [0.0873, -0.0873, 0.0873]     # 5 °/s per axis: the ADCS-001 requirement case

_IMU, _MAG = datasheet('Analog Devices ADIS16505-1'), datasheet('PNI RM3100')
UNCALIBRATED = {                       # stable errors at datasheet size, as delivered and installed
    'IMU': {'gyro_scale_factor_pct': _IMU.value('gyro_scale_factor_pct'),
            'gyro_nonorthogonality_deg': _IMU.value('gyro_nonorthogonality_deg'), 'misalignment_deg': 0.5},
    'Magnetometer': {'hard_iron_nT': _MAG.value('hard_iron_nT'), 'soft_iron_pct': _MAG.value('soft_iron_pct'),
                     'misalignment_deg': 1.0},
}

SCENARIOS: dict[str, Scenario] = {s.name: s for s in [
    Scenario(
        'Post-deployment tumble (B-dot)',
        'Fresh off the deployer at ~8 °/s.  B-dot uses only the magnetometer.  Watch |ω| fall '
        'over two orbits while the star tracker stays blind (stars smear above 1 °/s).',
        control='bdot', omega0_rad_s=TUMBLE, duration_s=10800.0),
    Scenario(
        'Gyro rate damping',
        'Same tumble, damped with the IMU gyro instead of differentiating B.  The rate settles '
        'to the gyro\'s bias, not to zero: the controller cannot cancel spin it cannot see.',
        control='rate_damping', omega0_rad_s=TUMBLE, duration_s=10800.0),
    Scenario(
        'Magnetometer next to the torque rods',
        'B-dot with the magnetometer sampled while the rods are energized.  The rods\' own '
        'field swamps Earth\'s and detumbling stalls.  Real missions use a boom or duty-cycle '
        'the rods.',
        control='bdot', omega0_rad_s=TUMBLE,
        sensors={'Magnetometer': {'sees_rods': True}}),
    Scenario(
        'Fine pointing with reaction wheels',
        'Slew 30° to the target with wheels, star tracker in the loop.  Compare requested and '
        'delivered wheel torque, and attitude knowledge error vs pointing error.',
        control='pd_wheels', wheels=True, euler0_deg=[30.0, 20.0, 10.0],
        omega0_rad_s=[0.002, -0.001, 0.001], duration_s=1800.0, dt_out=1.0),
    Scenario(
        'Star tracker outages (dead reckoning)',
        'Wheel pointing with the star tracker as the only attitude sensor.  When the Earth '
        'limb enters its keep-out cone the estimate is propagated with the gyro, which drifts '
        'at the gyro bias; the controller "corrects" the drift and drags the real attitude '
        'with it, so the tracker may never reacquire.  This is why flight software estimates '
        'gyro bias (an MEKF).',
        control='pd_wheels', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0],
        estimator_params={'use_vector_method': False}, orbit={'nu_deg': 30.0}),
    Scenario(
        'Star tracker outages with an MEKF',
        'The same outages, now with an MEKF on the same two sensors (gyro and star tracker).  '
        'While the tracker sees stars the filter learns the gyro bias, so during outages the '
        'estimate drifts by noise, not by bias.  Compare knowledge error with the dead-reckoning '
        'scenario, then turn on the sun-sensor and magnetometer updates (Control panel).',
        control='pd_wheels', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0], estimator='mekf',
        estimator_params={'use_sun_sensor': False, 'use_magnetometer': False}, orbit={'nu_deg': 30.0}),
    Scenario(
        'Wheel saturation and momentum dumping',
        'Wheels start near their 0.05 N·m·s limit.  The magnetorquers dump momentum through '
        'Earth\'s field; watch wheel momentum fall while pointing holds.',
        control='pd_wheels', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0],
        h_wheels0_Nms=[0.045, -0.04, 0.03]),
    Scenario(
        f'{_REF.name}: detumble (ADCS-001)',
        'The reference mission\'s requirement case: 5 °/s per axis after separation, B-dot only, '
        'full IGRF and every disturbance torque.  ADCS-001 asks for < 0.5 °/s within 3 orbits.',
        control='bdot', control_params={'settle_threshold': 0.00873}, omega0_rad_s=TIPOFF,
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus, duration_s=17100.0, dt_out=10.0),
    Scenario(
        f'{_REF.name}: which disturbance dominates?',
        'Inertial hold with wheels and perfect knowledge, so every bit of motion is disturbance.  '
        'Open the Disturbances plots: the residual dipole is largest but mostly cyclic; '
        'gravity gradient and drag store momentum steadily.  Turn torques off in the Bus panel to compare.',
        control='pd_wheels', control_params={'k_dump': 0.0}, estimator='perfect', wheels=True,
        omega0_rad_s=[0.0, 0.0, 0.0], orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus,
        duration_s=5680.0, dt_out=5.0),
    Scenario(
        f'{_REF.name}: low orbit, drag dominates',
        'The same hold at 350 km, where the atmosphere is ~10× denser than at 500 km and the '
        'aerodynamic torque from the CG offset grows to match the residual dipole.',
        control='pd_wheels', control_params={'k_dump': 0.0}, estimator='perfect', wheels=True,
        omega0_rad_s=[0.0, 0.0, 0.0], orbit={**REF_ORBIT, 'sma_km': 6728.137, 'inc_deg': round(sun_synchronous_inclination(6728.137), 3)},
        epoch_jd=_REF.epoch_jd, bus=_REF.bus, duration_s=5480.0, dt_out=5.0),
    Scenario(
        f'{_REF.name}: PID pointing hold (ADCS-002)',
        'The ADCS-002 case: one orbit of inertial hold, perfect knowledge, every disturbance, on the '
        'flight default law.  PID holds 0.03° where PD leaves its 0.1° floor (switch the law in the '
        'Control panel to compare).  Then click Linear Analysis for the loop\'s margins, Bode, '
        'Nichols and Nyquist plots, and change the flight-software rate (Control panel) to see them move.',
        control='pid_wheels', estimator='perfect', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0],
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus, duration_s=5680.0, dt_out=5.0),
    Scenario(
        f'{_REF.name}: LQR with disturbance feedforward',
        'The same hold with gains from an LQR and the two predictable torques cancelled in advance: '
        'gravity gradient from the orbit and inertia, and the residual dipole as measured on the '
        'ground.  About 0.0004° (3σ): what is left is drag and solar pressure, which nothing here '
        'predicts.  Watch Actuators: the integral torque shrinks because the '
        'feedforward already supplies most of it.  Spoil the dipole estimate to see the integral '
        'take the difference.',
        control='lqr_wheels', control_params={'ff_gravity': True, 'ff_dipole': True,
                                              'dipole_est_Am2': [0.03, -0.02, 0.04]},
        estimator='perfect', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0],
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus, duration_s=5680.0, dt_out=5.0),
    Scenario(
        f'{_REF.name}: imaging strip and pointing budget (MIS-001..003)',
        'The flight hardware and the MEKF, ready for the Pointing Budget analysis: press '
        '⊕ Pointing Budget to fly one 120 s strip 8° across the track with the MultiScape100 imager.  '
        'The Pointing Budget page shows where the line of sight fell, the geolocation budget '
        '(simulated terms in green, allocations in grey) and RPE against window length.  Try 12° '
        '(the limit for 5 m GSD) on the Pointing Budget card (Analyses panel), or the LQR law, and compare the budget.',
        control='pid_wheels', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0], estimator='mekf',
        layout='RefSat-6 flight layout', orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus,
        duration_s=600.0, dt_out=1.0),
    Scenario(
        f'{_REF.name}: attitude knowledge with an MEKF (ADCS-003)',
        'The ADCS-003 case: one orbit of inertial hold with the MEKF on every sensor.  The '
        'Estimation page shades the error by which update the filter last used and '
        'plots NEES and NIS: is the filter as accurate as it claims?  Lower the process-noise '
        'scale to 0.1 (Control panel) to see an overconfident filter.',
        control='pd_wheels', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0], estimator='mekf',
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus, duration_s=5680.0, dt_out=5.0),
    Scenario(
        'Calibration pass: maneuver for ground calibration',
        'Uncalibrated sensors at datasheet size (magnetometer hard and soft iron, gyro scale '
        'factor and axis errors) and a calibration maneuver: the wheels swing the body rates '
        'about every axis, below the star tracker\'s rate limit.  Open the Calibration '
        'page: the ground tools fit the magnetometer and gyro from the logged telemetry alone, '
        'and the plots grade the fit against truth (ADCS-011, ADCS-012).  The sensors are flight '
        'unit 7 (Sensors panel), so their fixed errors repeat in every run: press Upload on the '
        'Calibration page, then fly the star-tracker outage scenario on the same unit.  The flight '
        'software runs at 10 Hz so the gyro telemetry averages 20 samples per frame: at 1 Hz the gyro '
        'fit is noise-limited at 0.1–0.3% (about 3 minutes to run).',
        control='cal_maneuver', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0], sensors=UNCALIBRATED,
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus, duration_s=5680.0, dt_out=2.0,
        hardware_seed=7, fsw_rate_hz=10.0),
    Scenario(
        f'{_REF.name}: star-tracker outage on unit 7 (ADCS-016)',
        'One orbit of pointing with the star tracker off: the MEKF has only the sun sensor, the '
        'magnetometer and the gyro, on flight unit 7 with its sensors as delivered.  Fly it twice: '
        'once with no calibration (about 13° knowledge error, 3σ), and once after uploading the '
        'calibration pass\'s fit from the Calibration page (under 1°).  Change the hardware unit to '
        '8 with the calibration still uploaded to see another unit\'s corrections make it worse.',
        control='pid_wheels', wheels=True, omega0_rad_s=[0.0, 0.0, 0.0], sensors=dict(UNCALIBRATED, **{
            'Star tracker': {'enabled': False}}),
        estimator='mekf', estimator_params={'use_star_tracker': False},
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus, duration_s=5680.0, dt_out=5.0, hardware_seed=7),
    Scenario(
        'Larger bus: ESPA-class microsat with CubeSat actuators',
        'A 150 kg bus has ~100× the inertia of the 6U but the same 0.2 A·m² rods: B-dot still '
        'works, just far slower.  Sizing actuators to the bus is an ADCS design task.',
        control='bdot', omega0_rad_s=[0.02, -0.02, 0.02], bus='ESPA-class microsat',
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, duration_s=10800.0, dt_out=10.0),
    Scenario(
        f'{_REF.name} mission: separation to first image',
        'The whole ConOps on the flight layout, flown by the mode manager and a ground team: '
        'detumble from a 5 °/s tip-off, sun-safe until the battery charges, commissioning and '
        'gyro calibration, nominal nadir pointing, then one imaging pass planned at a ground '
        'contact.  About 6 orbits (several minutes to run).  Open Modes & Operations: the mode '
        'timeline, the battery, the contacts, and the operations log.',
        estimator='mekf', layout='RefSat-6 flight layout', mission=[1, 5], omega0_rad_s=TIPOFF,
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus),
    Scenario(
        f'{_REF.name} mission: one imaging pass',
        'Phase 5 alone: from nadir pointing, the ground plans a window at the next contact '
        'and uplinks a time-tagged IMAGE_TARGET.  The spacecraft slews 180 s before the window, '
        'tracks the site while the payload is on, and returns to nadir.  Pointing error while '
        'imaging is the ADCS-002 number.',
        estimator='mekf', layout='RefSat-6 flight layout', mission=[5, 5],
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus),
    Scenario(
        f'{_REF.name} mission: a wheel seizes in nadir pointing',
        'Phase 4 with wheel 1 seizing after 10 minutes.  FDIR sees the wheel off its command, '
        'isolates it and goes SAFE: two wheels cannot control three axes.  Safe mode spins the '
        'other wheels down with the rods and points the array at the Sun.  At the next contact '
        'the ground reads the event log and holds the recovery: two wheels cannot leave SAFE.',
        estimator='mekf', layout='RefSat-6 flight layout', mission=[4, 4],
        faults={'wheel_failure': {'start_s': 600.0}},
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus),
    Scenario(
        f'{_REF.name} mission: a GNSS outage in nadir pointing',
        'Phase 4 with the receiver giving no fix for 40 minutes from t = 10 min.  Nothing trips: '
        'navigation propagates its orbit with gravity and J2 and says so (NAV_SOURCE), its 3σ '
        'grows, and the C&DH clock holds GNSS time on its learned crystal rate.  Open Flight → '
        'Navigation: the orbit error against the reported 3σ, the satellites, and the clock error '
        'in holdover.  The ground sees it in the NAV packet and on the Trends page.',
        estimator='mekf', layout='RefSat-6 flight layout', mission=[4, 4],
        faults={'gnss_outage': {'start_s': 600.0, 'duration_s': 2400.0}},
        orbit=REF_ORBIT, epoch_jd=_REF.epoch_jd, bus=_REF.bus),
    Scenario(
        'ConOps quick look (perfect knowledge)',
        'Quick fidelity, ideal knowledge: a fast first answer to "how long does detumbling '
        'take?" before adding sensor realism.',
        control='bdot', estimator='perfect', fidelity='Quick', omega0_rad_s=TUMBLE,
        duration_s=10800.0),
]}
