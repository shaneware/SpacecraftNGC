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
  wheels(t, u, h)          per-wheel motor torques after the hardware limits (ḣ = u)
  rods(t, d)               per-rod dipoles (A·m² along each axis) after the hardware limits
  torque(t)                an external torque on the bus (N·m, body axes)
  power(t, off)            the power switches this step (off[Unit]: opened by the flight software)
  load_W(t)                extra electrical load (W)

Faults differ in how they show.  Some cross a monitor's limit within seconds (a seized
wheel); some are absorbed by the estimator and show only as a step in a telemetry trend
(a gyro bias jump); some grow for weeks before any limit trips (bearing drag).  Which
signature a fault leaves in telemetry is what the anomaly drills test.

To add a fault: subclass Fault, declare its parameters with `param`, implement
`start` returning a FaultRun that overrides the hooks it needs, and append the class
to FAULT_TYPES.  The GUI's Faults panel and scenarios pick it up.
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

    def rods(self, t: float, d: np.ndarray) -> np.ndarray:
        return d

    def torque(self, t: float) -> np.ndarray:
        return np.zeros(3)

    def power(self, t: float, off: np.ndarray) -> None:
        pass

    def load_W(self, t: float) -> float:
        return 0.0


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


class _FrictionRun(FaultRun):
    def wheels(self, t, u, h):
        f = self.fault
        i = f.wheel - 1
        if not self.active(t) or i >= len(u):
            return u
        u = u.copy()
        drag = f.initial_Nm + f.growth_Nm_per_h * (t - f.start_s) / 3600.0
        # Coulomb drag opposes the spin.  At rest it opposes the motor instead, and cannot
        # turn the rotor backwards: it only takes away up to its own size.
        if h[i] != 0.0:
            u[i] -= drag * np.sign(h[i])
        else:
            u[i] = np.sign(u[i]) * max(abs(u[i]) - drag, 0.0)
        return u


@dataclass(frozen=True)
class WheelFriction(Fault):
    key = 'wheel_friction'
    topic = 'fault_signatures'
    label = 'Wheel friction growth'
    detail = ('A bearing\'s lubricant degrades and its drag grows steadily.  The wheel delivers less torque than '
              'commanded; the pointing loop makes up the difference, so pointing stays good.  Telemetry\'s wheel '
              'drag rises long before the drag reaches the wheel monitor\'s tolerance and FDIR isolates the wheel.')

    wheel: int = param(1, 'Wheel number (1 = first)')
    initial_Nm: float = param(0.0, 'Drag at the start (N·m)')
    growth_Nm_per_h: float = param(2e-5, 'Drag growth (N·m per hour)', hint='  ← FDIR trips at 5e-5 N·m')

    def start(self, cfg):
        return _FrictionRun(self)


class _BiasJumpRun(FaultRun):
    def reading(self, kind, reading):
        if kind != 'imu' or not reading.valid or not self.active(reading.t):
            return reading
        f = self.fault
        values = dict(reading.values)
        omega = values['omega'].copy()
        omega['xyz'.index(f.axis)] += np.radians(f.jump_deg_s)
        values['omega'] = omega
        return Reading(reading.t, values)


@dataclass(frozen=True)
class GyroBiasJump(Fault):
    key = 'gyro_bias_jump'
    topic = 'fault_signatures'
    label = 'Gyro bias jump'
    detail = ('One gyro axis\'s bias steps to a new value (a radiation hit or a mechanical shock).  No monitor '
              'trips: the MEKF estimates the new bias from the star tracker within minutes.  The signature is a '
              'step in the estimated bias and a burst of large innovations (NIS) as the filter catches up.')

    axis: str = param('x', 'Axis', choices=('x', 'y', 'z'))
    jump_deg_s: float = param(0.02, 'Bias step (°/s)', hint='  ← 72°/h; in-run stability is 8°/h')

    def start(self, cfg):
        return _BiasJumpRun(self)


class _StuckRodRun(FaultRun):
    def __init__(self, fault, m_max):
        super().__init__(fault)
        self.m_max = m_max

    def rods(self, t, d):
        f = self.fault
        i = f.rod - 1
        if not self.active(t) or i >= len(d):
            return d
        d = d.copy()
        d[i] = f.level * self.m_max[i] if f.mode == 'on' else 0.0
        return d


@dataclass(frozen=True)
class StuckRod(Fault):
    key = 'rod_stuck'
    topic = 'fault_signatures'
    label = 'Stuck magnetorquer rod'
    detail = ('A rod\'s driver stops following its command: a switch fails closed and holds a fixed dipole, or '
              'fails open.  The driver\'s current sense shows the difference; FDIR isolates the rod and opens its '
              'power switch, and the other rods carry on dumping momentum without that axis.')

    rod: int = param(1, 'Rod number (1 = first)')
    mode: str = param('on', 'Failure', choices=('on', 'open'))
    level: float = param(1.0, 'Stuck dipole (fraction of the limit)', hint='  ← "on" only; −1 to 1')

    def start(self, cfg):
        return _StuckRodRun(self, [rod.m_max for rod in cfg.magnetorquers.rods])


class _SaturatedRun(FaultRun):
    def reading(self, kind, reading):
        if kind != 'magnetometer' or not reading.valid or not self.active(reading.t):
            return reading
        f = self.fault
        B = reading.values['B'].copy()
        B['xyz'.index(f.axis)] = f.full_scale_uT * 1e-6       # pinned at the rail: no noise
        return Reading(reading.t, {**reading.values, 'B': B})


@dataclass(frozen=True)
class MagnetometerSaturation(Fault):
    key = 'mag_saturation'
    topic = 'fault_signatures'
    label = 'Magnetometer saturation'
    detail = ('One axis\'s front end saturates and reads its full-scale value.  The samples still look fresh and '
              'valid and the other axes still change, so the frozen check misses it.  The measured field strength '
              'no longer matches the onboard model\'s, and that check isolates the magnetometer.')

    axis: str = param('z', 'Axis', choices=('x', 'y', 'z'))
    full_scale_uT: float = param(100.0, 'Full-scale reading (µT)', hint="  ← the LEO field is 20-50 µT")

    def start(self, cfg):
        return _SaturatedRun(self)


class _LatchupRun(FaultRun):
    def __init__(self, fault):
        super().__init__(fault)
        self.cleared = False

    def latched(self, t):
        return self.active(t) and not self.cleared

    def reading(self, kind, reading):
        if kind == 'star_tracker' and self.latched(reading.t):
            return Reading(reading.t, {}, valid=False, reason='latched up (injected fault)')
        return reading

    def power(self, t, off):
        from .fsw.messages import Unit
        if self.latched(t) and off[Unit.STAR_TRACKER]:
            self.cleared = True                     # removing power clears a latch-up

    def load_W(self, t):
        return self.fault.excess_W if self.latched(t) else 0.0


@dataclass(frozen=True)
class StarTrackerLatchup(Fault):
    key = 'star_latchup'
    topic = 'fault_signatures'
    label = 'Star-tracker latch-up'
    detail = ('A heavy ion latches the tracker\'s electronics into a short: no solutions, and extra current until '
              'the power is removed.  FDIR isolates it as for a loss, then power-cycles it; the tracker boots and '
              'returns to use.  The extra load in the power telemetry tells a latch-up from a dead unit.')

    excess_W: float = param(1.5, 'Extra load while latched (W)')

    def start(self, cfg):
        return _LatchupRun(self)


class _WindowRun(FaultRun):
    """A fault that ends: active from start_s for duration_s."""

    def active(self, t):
        return self.fault.start_s <= t < self.fault.start_s + self.fault.duration_s


class _GnssOutageRun(_WindowRun):
    def reading(self, kind, reading):
        if kind == 'gnss' and self.active(reading.t):
            return Reading(reading.t, {'sats': 0}, valid=False, reason='no fix (injected outage)')
        return reading


@dataclass(frozen=True)
class GnssOutage(Fault):
    key = 'gnss_outage'
    topic = 'orbit_propagation'
    label = 'GNSS outage'
    detail = ('The receiver gives no fix for a while (a receiver reset, interference, a firmware hang).  No monitor '
              'trips: navigation propagates its last estimate with gravity and J2, reports itself as propagated, '
              'and its covariance grows.  When fixes return the filter takes them in.')

    duration_s: float = param(5700.0, 'Duration (s)', hint='  ← one orbit is 5,677 s')

    def start(self, cfg):
        return _GnssOutageRun(self)


class _GnssJumpRun(_WindowRun):
    def reading(self, kind, reading):
        if kind != 'gnss' or not reading.valid or not self.active(reading.t):
            return reading
        f = self.fault
        values = dict(reading.values)
        values['r'] = values['r'] + f.jump_m * np.asarray(f.direction, float) / np.linalg.norm(f.direction)
        return Reading(reading.t, values)


@dataclass(frozen=True)
class GnssPositionJump(Fault):
    key = 'gnss_position_jump'
    topic = 'onboard_navigation'
    label = 'GNSS bad solution'
    detail = ('Every fix is offset by a fixed vector for a while (a bad ephemeris upload, a satellite with a clock '
              'fault, multipath).  The innovation gate should reject the fixes, so navigation propagates and '
              'reports NAV_FIX_REJECTED; after nav_reset_fixes rejections in a row it restarts from the fixes.')

    jump_m: float = param(500.0, 'Offset (m)')
    direction: tuple = (1.0, 0.0, 0.0)           # Earth-fixed
    duration_s: float = param(30.0, 'Duration (s)',
                              hint='  ← past 60 fixes the filter restarts on the bad fixes, then again after')

    def start(self, cfg):
        return _GnssJumpRun(self)


FAULT_TYPES: tuple[type[Fault], ...] = (WheelFailure, StarTrackerLoss, GyroFailure, MagnetometerStuck,
                                        ExternalTorque, WheelFriction, GyroBiasJump, StuckRod,
                                        MagnetometerSaturation, StarTrackerLatchup, GnssOutage, GnssPositionJump)
FAULTS_BY_KEY = {f.key: f for f in FAULT_TYPES}


def fault(key: str, **kw) -> Fault:
    """An enabled fault by key, e.g. fault('wheel_failure', wheel=2, start_s=600)."""
    return replace(FAULTS_BY_KEY[key](), enabled=True, **kw)
