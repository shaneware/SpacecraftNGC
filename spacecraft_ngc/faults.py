"""
Fault injection: hardware failures the simulation imposes on the spacecraft.

A fault changes what the hardware does, not what the flight software believes.  The
flight software must notice the symptoms itself (fsw/fdir.py): a gyro that stops
reporting, a magnetometer whose output freezes, a wheel whose speed no longer follows
its motor command.  That separation is the point: an injected fault tests detection,
isolation and recovery end to end.

Every fault is off unless enabled for a run (SimConfig.faults holds the ones to apply).
Each starts at `start_s` and stays for the rest of the run, as hardware failures do;
ExternalTorque also has a duration.

Hooks, called by the simulation loop (simulation.py):
  reading(kind, reading)   a sensor reading, before the flight software sees it
  wheels(u, h)             per-wheel motor torques after the hardware limits (ḣ = u)
  torque(t)                an external torque on the bus (N·m, body axes)

To add a fault: subclass Fault, declare its parameters with `param`, implement
`start` returning a FaultRun that overrides the hooks it needs, and append the class
to FAULT_TYPES.  The GUI's Faults tab and scenarios pick it up.
"""

from dataclasses import dataclass, replace
from typing import ClassVar

import numpy as np

from .params import param
from .sensors.base import Reading


class FaultRun:
    """Per-run state of one fault; the default hooks change nothing."""

    def __init__(self, fault: 'Fault'):
        self.fault = fault

    def active(self, t: float) -> bool:
        return t >= self.fault.start_s

    def reading(self, kind: str, reading: Reading) -> Reading:
        return reading

    def wheels(self, t: float, u: np.ndarray, h: np.ndarray) -> np.ndarray:
        return u

    def torque(self, t: float) -> np.ndarray:
        return np.zeros(3)


@dataclass(frozen=True)
class Fault:
    key: ClassVar[str]
    label: ClassVar[str]
    detail: ClassVar[str]           # what fails, and what the flight software should see
    topic: ClassVar[str] = 'fdir'

    enabled: bool = param(False, 'Inject this fault')
    start_s: float = param(1800.0, 'Starts at (s)')

    def start(self, cfg) -> FaultRun:
        raise NotImplementedError


class _SensorDead(FaultRun):
    kind = ''

    def reading(self, kind, reading):
        if kind == self.kind and self.active(reading.t):
            return Reading(reading.t, {}, valid=False, reason='failed (injected fault)')
        return reading


@dataclass(frozen=True)
class GyroFailure(Fault):
    key = 'gyro_failure'
    label = 'Gyro failure'
    detail = 'The IMU stops reporting.  FDIR should see no gyro data, isolate the IMU and go to safe mode.'

    def start(self, cfg):
        run = _SensorDead(self)
        run.kind = 'imu'
        return run


@dataclass(frozen=True)
class StarTrackerLoss(Fault):
    key = 'star_tracker_loss'
    label = 'Star-tracker loss'
    detail = ('The star tracker gives no solution.  FDIR should notice it while the tracker is predicted clear '
              'of the Sun and Earth, isolate it and stop imaging; the MEKF continues on sun sensor and magnetometer.')

    def start(self, cfg):
        run = _SensorDead(self)
        run.kind = 'star_tracker'
        return run


class _FrozenRun(FaultRun):
    def __init__(self, fault):
        super().__init__(fault)
        self.frozen = None

    def reading(self, kind, reading):
        if kind != 'magnetometer' or not self.active(reading.t):
            return reading
        if self.frozen is None:
            if not reading.valid:
                return reading
            self.frozen = {k: v.copy() for k, v in reading.values.items()}
        return Reading(reading.t, {k: v.copy() for k, v in self.frozen.items()})


@dataclass(frozen=True)
class MagnetometerStuck(Fault):
    key = 'mag_stuck'
    label = 'Stuck magnetometer'
    detail = ('The magnetometer output freezes at its last value and still reports valid.  FDIR should see '
              'identical samples, isolate it, and use the onboard field model with the attitude estimate.')

    def start(self, cfg):
        return _FrozenRun(self)


class _WheelRun(FaultRun):
    def wheels(self, t, u, h):
        f = self.fault
        i = f.wheel - 1
        if not self.active(t) or i >= len(u):
            return u
        u = u.copy()
        # 'off': the motor driver loses power and the rotor coasts.  'seized': a bearing seizes and
        # friction brings the rotor to rest against the bus; its momentum goes into the bus.
        u[i] = 0.0 if f.mode == 'off' else -h[i] / f.seize_time_s
        return u


@dataclass(frozen=True)
class WheelFailure(Fault):
    key = 'wheel_failure'
    label = 'Reaction-wheel failure'
    detail = ('One wheel stops following its command: its driver is off, or its bearing seizes.  FDIR should '
              'see the tachometer disagree with the command, isolate the wheel and reallocate; with only three '
              'wheels, 3-axis control is lost and the spacecraft goes to safe mode.')

    wheel: int = param(1, 'Wheel number (1 = first)')
    mode: str = param('seized', 'Failure', choices=('seized', 'off'))
    seize_time_s: float = param(5.0, 'Seizure time constant (s)')

    def start(self, cfg):
        return _WheelRun(self)


class _TorqueRun(FaultRun):
    def torque(self, t):
        f = self.fault
        on = f.start_s <= t < f.start_s + f.duration_s
        return np.array([f.torque_x_Nm, f.torque_y_Nm, f.torque_z_Nm]) if on else np.zeros(3)


@dataclass(frozen=True)
class ExternalTorque(Fault):
    key = 'external_torque'
    label = 'External torque (stuck thruster, impact)'
    detail = ('A torque the actuators did not command, larger than the wheels can hold: the rate and pointing '
              'error grow.  FDIR should trip the rate or pointing-error monitor and go to safe mode.')

    torque_x_Nm: float = param(0.0, 'Torque x (N·m)')
    torque_y_Nm: float = param(0.0, 'Torque y (N·m)')
    torque_z_Nm: float = param(0.01, 'Torque z (N·m)', hint='  ← wheels give at most 0.007 N·m')
    duration_s: float = param(6.0, 'Duration (s)', hint='  ← 0.06 N·m·s: more than one wheel stores')

    def start(self, cfg):
        return _TorqueRun(self)


FAULT_TYPES: tuple[type[Fault], ...] = (WheelFailure, StarTrackerLoss, GyroFailure, MagnetometerStuck,
                                        ExternalTorque)
FAULTS_BY_KEY = {f.key: f for f in FAULT_TYPES}


def fault(key: str, **kw) -> Fault:
    """An enabled fault by key, e.g. fault('wheel_failure', wheel=2, start_s=600)."""
    return replace(FAULTS_BY_KEY[key](), enabled=True, **kw)
