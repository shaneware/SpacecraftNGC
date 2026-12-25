"""
Back-to-back test: the C++ flight software against the Python reference.

    python -m spacecraft_ngc.fsw.back_to_back        # every estimator × control-law pairing

Method: run a simulation on the Python flight software and record every message it
received and sent.  Then feed the same SensorFrames and GroundCommands, in order,
into the C++ flight software and compare its outputs with Python's, step by step.

Why replay instead of two closed-loop runs: in closed loop a difference in the last
bit changes the next actuator command, then the dynamics, then every later sensor
reading, so two correct implementations drift apart and a comparison cannot tell a
bug from rounding.  Replaying the same inputs isolates the flight software: what is
left is the arithmetic of the two languages.

Tolerances (TOLERANCE): Python and C++ do the same operations, but numpy and Eigen
sum in different orders and the C++ libm can round sin/cos/pow differently, so
results differ by a few units in the last place (~1e-16 relative) per operation.  A
stable estimator and controller do not grow those differences, so 1e-9 is a margin of
about a million over rounding and still catches any wrong term, sign or index.
Enums (knowledge sources, modes, command status, events), flags and counts must match
exactly: a mode manager that takes a different branch is a bug, not rounding.
"""

import sys
from dataclasses import dataclass, field, replace

import numpy as np

from ..utils.quaternions import quat_conj, quat_mult
from .runtime import InProcess, python_fsw

# Relative tolerance on every real-valued output; attitude in radians.
TOLERANCE = 1e-9

_REAL = {'ActuatorCommand': ('dipole', 'wheel_torque', 'rod_dipole', 'wheel_motor_torque'),
         'Telemetry': ('omega_est', 'B_est', 'bias_est', 'cov', 'nis', 'omega_ref', 'pointing_error',
                       'star_sun_margin', 'star_earth_margin', 'tau_int', 'tau_ff', 'wheel_drag',
                       'r_est', 'v_est', 'nav_sigma', 'nav_nis', 'nav_fix_age')}
_EXACT = {'ActuatorCommand': ('payload_on', 'unit_power_off'),
          'Telemetry': ('q_source', 'omega_source', 'B_source', 'has_cov', 'nis_dof', 'system_mode', 'adcs_mode',
                        'payload_on', 'unit_failed', 'cmd_last_seq', 'cmd_last_status', 'queue_depth',
                        'event_kind', 'event_arg', 'event_detail', 'nav_source', 'nav_rejected')}
# Smallest scale a field is judged on.  A healthy wheel's drag is the difference of two
# nearly equal torques, so its own size (about 1e-19 N·m) is rounding noise; 1 µN·m is 2% of
# the FDIR wheel tolerance and 100 counts of its telemetry field.
# The navigation NIS comes from the innovation z − Hx: two 7,000 km positions that agree to
# about a metre.  The two sides' positions differ by one unit in the last place of 7e6 m
# (9.3e-10 m, measured), which moves a NIS of 4 by 6e-9.  So the NIS is judged on the gate
# it is compared with (22.5), not its own size.
_FLOOR = {'wheel_drag': 1e-6, 'nav_nis': 22.5}
_ATTITUDES = ('q_est', 'q_ref')     # compared as rotations: q and −q are the same attitude
_UPPER = np.triu_indices(6)                                  # Telemetry.cov order
_UPPER_INDEX = {(i, j): k for k, (i, j) in enumerate(zip(*_UPPER))}


class Recorder:
    """An FswTarget that passes every step through and keeps a copy of the messages."""

    def __init__(self, target):
        self.target, self.inputs, self.outputs = target, [], []

    def step(self, frame, command):
        cmd, tlm = self.target.step(frame, command)
        self.inputs.append((frame, command))
        self.outputs.append((cmd, tlm))
        return cmd, tlm

    def close(self):
        self.target.close()


@dataclass
class Comparison:
    steps: int
    worst: dict = field(default_factory=dict)         # field -> worst relative difference
    attitude_rad: float = 0.0                         # worst angle between q_est or q_ref (up to sign)
    mismatches: dict = field(default_factory=dict)    # exact field -> number of steps that differ

    @property
    def passed(self) -> bool:
        return (self.attitude_rad <= TOLERANCE and all(v <= TOLERANCE for v in self.worst.values())
                and not any(self.mismatches.values()))

    @property
    def worst_relative(self) -> float:
        return max([self.attitude_rad, *self.worst.values()])

    def summary(self) -> str:
        bad = {k: v for k, v in self.mismatches.items() if v}
        exact = 'enums and counts identical' if not bad else f'mismatched steps: {bad}'
        return (f'{self.steps} steps: worst relative difference {self.worst_relative:.1e} '
                f'(attitude {self.attitude_rad:.1e} rad); {exact}')


def _angle(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """
    Rotation angle between unit quaternions, row by row: 2·asin|vec(q1⁻¹ ⊗ q2)|.
    q and −q give the same |vec|.  Not 2·acos(q1·q2): near 1 the dot product rounds
    to exactly 1 and every angle below ~1e-8 rad would read as zero.
    """
    return np.array([2 * np.arcsin(min(1.0, np.linalg.norm(quat_mult(quat_conj(a), b)[:3]))) for a, b in zip(q1, q2)])


def compare(py_outputs, cpp_outputs) -> Comparison:
    """Python outputs against C++ outputs, step by step."""
    out = Comparison(len(py_outputs))
    for i, name in enumerate(('ActuatorCommand', 'Telemetry')):
        for f in _REAL[name]:
            a = np.array([np.atleast_1d(getattr(o[i], f)) for o in py_outputs], float)
            b = np.array([np.atleast_1d(getattr(o[i], f)) for o in cpp_outputs], float)
            # Per element: the difference over that element's own scale across the run, so a
            # small block is judged on its own size, not the largest one's.  A covariance
            # element P_ij is judged on σ_i·σ_j instead: an off-diagonal term that should be
            # zero is itself rounding noise, and its own size is no scale.
            scale = np.maximum(np.abs(a).max(axis=0), _FLOOR.get(f, 0.0))
            if f == 'cov':
                diag = scale[[_UPPER_INDEX[(i, i)] for i in range(6)]]
                scale = np.array([np.sqrt(diag[i] * diag[j]) for i, j in zip(*_UPPER)])
            used = scale > 0
            diff = np.abs(a - b).max(axis=0)
            rel = np.where(used, diff / np.where(used, scale, 1.0), diff)
            out.worst[f] = float(rel.max()) if rel.size else 0.0
    # The estimators may start from q or −q (both are right); the guidance reference
    # inherits that sign, and everything after it takes the short arc.
    for f in _ATTITUDES:
        q_py = np.array([getattr(o[1], f) for o in py_outputs])
        q_cpp = np.array([getattr(o[1], f) for o in cpp_outputs])
        if np.abs(q_py).sum() == 0.0 and np.abs(q_cpp).sum() == 0.0:
            continue                                         # direct runs leave q_ref empty
        out.attitude_rad = max(out.attitude_rad, float(_angle(q_py, q_cpp).max()))
    for i, name in enumerate(('ActuatorCommand', 'Telemetry')):
        for f in _EXACT[name]:
            out.mismatches[f] = sum(bool(np.any(np.asarray(getattr(a[i], f)) != np.asarray(getattr(b[i], f))))
                                    for a, b in zip(py_outputs, cpp_outputs))
    return out


def record_python(cfg, seed: int = 0):
    """A simulation on the Python flight software, with every message it saw."""
    from ..simulation import run_simulation
    rec = Recorder(InProcess(python_fsw(cfg)))
    result = run_simulation(cfg, rng=np.random.default_rng(seed), fsw=rec)
    return result, rec


def replay(cfg, inputs):
    """The same inputs through the C++ flight software."""
    from .cpp import CppProcess
    target = CppProcess(cfg)
    try:
        return [target.step(frame, command) for frame, command in inputs]
    finally:
        target.close()


def back_to_back(cfg, seed: int = 0) -> Comparison:
    _, rec = record_python(cfg, seed)
    return compare(rec.outputs, replay(cfg, rec.inputs))


def cases():
    """
    (name, config): every estimator and every control law, on the reference mission.

    The pointing cases start 80° along the orbit, where the inertial hold sees, within
    2400 s: the first fix from Sun + field, eclipse entry (field only), star-tracker
    fixes, and eclipse exit.  So every measurement update and knowledge source runs.
    """
    from ..control.laws import (BdotDetumble, CalibrationManeuver, FreeTumble, GyroRateDamping, LQRWheels,
                                PDPointing, PDWheels, PIDWheels, SunSafeSpin)
    from ..estimation import MekfEstimator, PerfectKnowledge, RateFromGyro
    from .calibration import SensorCalibration
    from ..mission import REFERENCE_MISSION
    from ..physics.reaction_wheel import WheelAssembly, default_wheels
    from ..verification import reference_config
    orbit = REFERENCE_MISSION.orbit
    window = dict(orbital_elements=replace(orbit, nu_deg=orbit.nu_deg + 80.0), duration_s=2400.0)
    wheels = dict(wheels=WheelAssembly(default_wheels()), omega0=np.zeros(3), **window)
    tumble = dict(omega0=np.radians([3.0, -2.0, 2.5]), duration_s=600.0)
    return [
        ('B-dot, rate from gyro', reference_config(control=BdotDetumble(), **tumble)),
        ('Rate damping, rate from gyro', reference_config(control=GyroRateDamping(), **tumble)),
        ('Free tumble, rate from gyro (TRIAD)',
         reference_config(control=FreeTumble(), estimator=RateFromGyro(vector_method='triad'), **tumble)),
        ('PD magnetic, perfect knowledge',
         reference_config(control=PDPointing(), estimator=PerfectKnowledge(), duration_s=600.0)),
        ('PD wheels, rate from gyro (QUEST)', reference_config(control=PDWheels(), **wheels)),
        ('PD wheels, MEKF', reference_config(control=PDWheels(), estimator=MekfEstimator(), **wheels)),
        ('PD wheels, MEKF without star tracker',
         reference_config(control=PDWheels(), estimator=MekfEstimator(use_star_tracker=False), **wheels)),
        ('PD wheels, MEKF on star tracker only (waits for a fix, then an outage)',
         reference_config(control=PDWheels(), estimator=MekfEstimator(use_sun_sensor=False, use_magnetometer=False),
                          **{**wheels, 'duration_s': 3300.0})),
        ('PID wheels, MEKF', reference_config(control=PIDWheels(), estimator=MekfEstimator(), **wheels)),
        # Corrections of the size a calibration pass finds (ADCS-011/012), on a fixed unit: both
        # sides must apply T (B − b) and C ω to every reading before the filter sees it.
        ('PID wheels, MEKF, uploaded calibration on hardware unit 7',
         reference_config(control=PIDWheels(), estimator=MekfEstimator(), hardware_seed=7,
                          calibration=SensorCalibration(
                              mag_T=(1.02, 0.004, -0.002, 0.004, 0.985, 0.003, -0.002, 0.003, 1.01),
                              mag_b=(3e-7, -2e-7, 1.5e-7),
                              gyro_C=(0.997, 0.0008, -0.0004, -0.0006, 1.004, 0.0002, 0.0003, -0.0001, 0.999),
                              source='back-to-back test'), **wheels)),
        # Feedforward on, and anti-windup limits tight enough that the zone (~1,650 steps) and the
        # cap (~500 steps) both act.  The saturation pause needs torques the rate cap never allows
        # here; tests/test_modes.py and test_control_laws.cpp cover it.
        ('LQR wheels with feedforward and tight anti-windup, MEKF',
         reference_config(control=LQRWheels(ff_gravity=True, ff_dipole=True, dipole_est_Am2=(0.03, -0.02, 0.04),
                                            i_zone_deg=0.02, i_max_Nm=1e-7),
                          estimator=MekfEstimator(), **wheels)),
        ('Calibration maneuver, MEKF',
         reference_config(control=CalibrationManeuver(), estimator=MekfEstimator(), **wheels)),
        ('Sun-safe spin, rate from gyro', reference_config(control=SunSafeSpin(), **tumble)),
        *mode_cases(),
    ]


def _site_below(cfg, t: float, dlat_deg: float):
    """(lat, lon) in degrees dlat_deg north of the point below the spacecraft at time t."""
    from ..physics.orbit import elements_to_eci
    from ..utils.frames import gmst_rad
    from .guidance import predict
    r, v = elements_to_eci(cfg.orbital_elements)
    r, _ = predict(r, v, t)
    lat = np.degrees(np.arcsin(r[2] / np.linalg.norm(r)))
    lon = np.degrees(np.arctan2(r[1], r[0]) - gmst_rad(cfg.epoch_jd + t / 86400.0))
    return lat + dlat_deg, (lon + 180.0) % 360.0 - 180.0


def mode_cases():
    """
    (name, config) through the mode manager: commanded modes, a ground target, a
    calibration, autonomous transitions and every FDIR response.  Each starts in a mission
    phase's state with a scripted ground, so the commands arrive at set times.
    """
    from ..faults import fault
    from ..ops.phases import mission_config
    from ..ops.segment import Scripted, ScriptedGround
    from ..verification import flight_config
    from .messages import AdcsMode, Opcode, SystemMode

    def case(phase, duration, script=(), faults=(), **kw):
        cfg = mission_config(flight_config(faults=faults, **kw), phase, phase)
        return replace(cfg, duration_s=duration, ground=ScriptedGround(tuple(script), need_contact=False))

    nominal = case(4, 10.0)
    lat, lon = _site_below(nominal, 700.0, 1.5)
    imaging = [Scripted(20.0, Opcode.SET_ADCS_MODE, adcs_mode=AdcsMode.SUN_POINT),
               Scripted(300.0, Opcode.SET_ADCS_MODE, adcs_mode=AdcsMode.NADIR),
               Scripted(400.0, Opcode.IMAGE_TARGET, exec_time=550.0, arg=(lat, lon, 100.0, 60.0)),
               Scripted(410.0, Opcode.IMAGE_TARGET, exec_time=100.0, arg=(lat, lon, 100.0, 60.0)),   # in the past
               Scripted(900.0, Opcode.SET_INERTIAL_TARGET, arg=(0.0, 0.0, 0.0, 1.0))]
    commissioning = [Scripted(10.0, Opcode.START_CALIBRATION, arg=(300.0, 0.0, 0.0, 0.0)),
                     Scripted(400.0, Opcode.SET_SYSTEM_MODE, system_mode=SystemMode.NOMINAL)]
    return [
        ('Modes: slews, a ground target, an inertial hold', case(4, 1100.0, imaging)),
        ('Modes: calibration, then NOMINAL', case(3, 500.0, commissioning)),
        ('Modes: detumble from tip-off, then sun-safe', case(1, 4000.0, omega0=np.radians([1.5, -1.0, 1.0]))),
        ('Modes: stuck magnetometer, then a seized wheel (safe mode, spin-down)',
         case(4, 900.0, faults=(fault('mag_stuck', start_s=100.0), fault('wheel_failure', start_s=400.0)))),
        ('Modes: gyro failure', case(4, 300.0, faults=(fault('gyro_failure', start_s=100.0),))),
        ('Modes: LQR pointing with feedforward, slews',
         case(4, 600.0, imaging[:2], modes=replace(nominal.modes, pointing_law='LQR', pt_ff_gravity=True,
                                                   pt_ff_dipole=True, pt_dipole_est_Am2=(0.03, -0.02, 0.04)))),
        ('Modes: star-tracker loss while imaging',
         case(4, 1000.0, imaging[2:3], faults=(fault('star_tracker_loss', start_s=560.0),),
              modes=replace(nominal.modes, fdir_star_time_s=20.0))),
        ('Modes: stuck rod, then a saturated magnetometer',
         case(4, 300.0, faults=(fault('rod_stuck', start_s=50.0), fault('mag_saturation', start_s=120.0)))),
        ('Modes: star-tracker latch-up, reset and recovery',
         case(4, 200.0, faults=(fault('star_latchup', start_s=40.0),),
              modes=replace(nominal.modes, fdir_star_time_s=60.0))),
        ('Modes: wheel drag grows until FDIR trips; a gyro bias jump',
         case(4, 400.0, faults=(fault('wheel_friction', start_s=20.0, growth_Nm_per_h=2.2e-3),   # trips off-grid
                                fault('gyro_bias_jump', start_s=100.0)),
              modes=replace(nominal.modes, fdir_drag_time_s=30.0))),
        # Every navigation path: fixes, propagation through an outage, rejected fixes, and a
        # bad solution long enough (90 fixes) for a reset onto it and a second reset off it.
        ('Navigation: a GNSS outage, then a bad solution (rejections, two resets)',
         case(4, 700.0, faults=(fault('gnss_outage', start_s=100.0, duration_s=200.0),
                                fault('gnss_position_jump', start_s=400.0, duration_s=90.0)))),
    ]


def sources(rec: Recorder) -> set[str]:
    """Knowledge sources the run used: shows which code paths the comparison covered."""
    return {o[1].q_source.label for o in rec.outputs}


def nav_seen(rec: Recorder) -> set[str]:
    """Navigation sources and events the run produced."""
    from .messages import FswEvent
    seen = {o[1].nav_source.name for o in rec.outputs}
    return seen | {FswEvent(k).name for o in rec.outputs for k in o[1].event_kind
                   if FswEvent(k).name in ('NAV_FIX_REJECTED', 'NAV_RESET')}


def modes_seen(rec: Recorder) -> set[str]:
    """ADCS modes the run passed through."""
    return {o[1].adcs_mode.name for o in rec.outputs}


def main(argv) -> int:
    failed = 0
    for name, cfg in cases():
        _, rec = record_python(cfg)
        c = compare(rec.outputs, replay(cfg, rec.inputs))
        failed += not c.passed
        print(f'{"PASS" if c.passed else "FAIL"}  {name}: {c.summary()}')
        print(f'      attitude from: {", ".join(sorted(sources(rec)))}')
        print(f'      navigation: {", ".join(sorted(nav_seen(rec)))}')
        if cfg.modes is not None:
            print(f'      modes: {", ".join(sorted(modes_seen(rec)))}')
        if not c.passed:
            print('      ', {k: f'{v:.1e}' for k, v in c.worst.items()})
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
