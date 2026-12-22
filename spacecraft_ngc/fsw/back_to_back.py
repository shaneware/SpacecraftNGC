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
Enums (knowledge sources) and counts (nis_dof) must match exactly.
"""

import sys
from dataclasses import dataclass, field, replace

import numpy as np

from ..utils.quaternions import quat_conj, quat_mult
from .runtime import InProcess, PythonFsw

# Relative tolerance on every real-valued output; attitude in radians.
TOLERANCE = 1e-9

_REAL = {'ActuatorCommand': ('dipole', 'wheel_torque'),
         'Telemetry': ('omega_est', 'B_est', 'bias_est', 'cov', 'nis')}
_EXACT = ('q_source', 'omega_source', 'B_source', 'has_cov', 'nis_dof')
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
    attitude_rad: float = 0.0                         # worst angle between q_est (up to sign)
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
            scale = np.abs(a).max(axis=0)
            if f == 'cov':
                diag = scale[[_UPPER_INDEX[(i, i)] for i in range(6)]]
                scale = np.array([np.sqrt(diag[i] * diag[j]) for i, j in zip(*_UPPER)])
            used = scale > 0
            diff = np.abs(a - b).max(axis=0)
            rel = np.where(used, diff / np.where(used, scale, 1.0), diff)
            out.worst[f] = float(rel.max()) if rel.size else 0.0
    q_py = np.array([o[1].q_est for o in py_outputs])
    q_cpp = np.array([o[1].q_est for o in cpp_outputs])
    out.attitude_rad = float(_angle(q_py, q_cpp).max())
    for f in _EXACT:
        out.mismatches[f] = sum(getattr(a[1], f) != getattr(b[1], f) for a, b in zip(py_outputs, cpp_outputs))
    return out


def record_python(cfg, seed: int = 0):
    """A simulation on the Python flight software, with every message it saw."""
    from ..simulation import run_simulation
    rec = Recorder(InProcess(PythonFsw(cfg)))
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
    from ..control.laws import (BdotDetumble, CalibrationManeuver, FreeTumble, GyroRateDamping, PDPointing,
                                PDWheels)
    from ..estimation import MekfEstimator, PerfectKnowledge, RateFromGyro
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
        ('Calibration maneuver, MEKF',
         reference_config(control=CalibrationManeuver(), estimator=MekfEstimator(), **wheels)),
    ]


def sources(rec: Recorder) -> set[str]:
    """Knowledge sources the run used: shows which code paths the comparison covered."""
    return {o[1].q_source.label for o in rec.outputs}


def main(argv) -> int:
    failed = 0
    for name, cfg in cases():
        _, rec = record_python(cfg)
        c = compare(rec.outputs, replay(cfg, rec.inputs))
        failed += not c.passed
        print(f'{"PASS" if c.passed else "FAIL"}  {name}: {c.summary()}')
        print(f'      attitude from: {", ".join(sorted(sources(rec)))}')
        if not c.passed:
            print('      ', {k: f'{v:.1e}' for k, v in c.worst.items()})
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
