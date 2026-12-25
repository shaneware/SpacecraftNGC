"""Where the flight software runs: the Python FSW and the targets that carry messages to it (see __init__)."""


from typing import Callable, Protocol

import numpy as np

from ..control.laws import ControlInputs
from ..control.pointing import PointingController
from . import allocation, calibration
from .navigation import Navigator
from .messages import ActuatorCommand, GroundCommand, SensorFrame, Telemetry


_UPPER = np.triu_indices(6)       # Telemetry.cov carries the covariance's upper triangle


def unpack_covariance(cov21: np.ndarray) -> np.ndarray:
    """Telemetry.cov (upper triangle, row by row) back to the symmetric 6×6 matrix."""
    P = np.zeros((6, 6))
    P[_UPPER] = cov21
    return P + np.triu(P, 1).T


class FswTarget(Protocol):
    def step(self, frame: SensorFrame, command: GroundCommand) -> tuple[ActuatorCommand, Telemetry]: ...

    def close(self) -> None: ...          # release the target (a C++ process); called once after the run


def fill_navigation(tlm: Telemetry, nav, events: list):
    """The navigation solution and its events, into Telemetry (both flight softwares)."""
    tlm.r_est, tlm.v_est, tlm.nav_source, tlm.nav_sigma = nav.r, nav.v, nav.source, nav.sigma
    tlm.nav_nis, tlm.nav_fix_age, tlm.nav_rejected = nav.nis, nav.fix_age, nav.rejected
    for i, (kind, arg, detail) in enumerate(events[:len(tlm.event_kind)]):
        tlm.event_kind[i], tlm.event_arg[i], tlm.event_detail[i] = kind, arg, detail


def python_fsw(cfg):
    """The Python flight software for a run: the mode manager when modes are on, else the one law."""
    from .uplink import fsw_params              # here: uplink imports the estimators
    p = fsw_params(cfg)                          # the same table the C++ reads
    if p.modes_enabled:
        from .flight import ModeFsw
        return ModeFsw(cfg, p)
    return PythonFsw(cfg, p)


class PythonFsw:
    """Reference flight software without modes: the run's estimator and one control law, at a fixed period."""

    def __init__(self, cfg, p):
        self.estimate = cfg.estimator.start(cfg)
        self.navigate = Navigator(p)
        self.control = cfg.control.start(cfg)
        n, k = p.n_wheels, p.n_rods
        self.wheel_axes = p.wheel_axes[:3 * n].reshape(n, 3).T      # 3 × n spin axes
        self.wheel_tau_max = p.wheel_tau_max[:n]
        self.wheel_healthy = np.ones(n)
        self.rod_axes = p.rod_axes[:3 * k].reshape(k, 3)              # k × 3 dipole axes
        self.rod_m_max = p.rod_m_max[:k]
        self.dt = p.dt
        self.p = p

    def step(self, frame: SensorFrame, command: GroundCommand) -> tuple[ActuatorCommand, Telemetry]:
        frame = SensorFrame.unpack(frame.pack())          # a copy: the caller's frame stays raw
        calibration.apply(frame, self.p)
        nav = self.navigate.step(frame)
        know = self.estimate(frame, self.dt, nav.r)
        n = frame.n_wheels
        h_body = self.wheel_axes @ frame.wheel_h[:n] if n else np.zeros(3)
        sun = frame.css_s if frame.css_valid else frame.sun_s if frame.sun_valid else None
        cmd = self.control(ControlInputs(know.q, know.omega, know.B_body, h_body, self.dt, command.q_target,
                                         sun_body=sun, r_eci=nav.r))
        cmd.rod_dipole[:len(self.rod_m_max)] = allocation.rod_dipoles(self.rod_axes, self.rod_m_max, cmd.dipole)
        cmd.wheel_motor_torque[:n] = allocation.wheel_motor_torques(self.wheel_axes, self.wheel_healthy,
                                                                     cmd.wheel_torque, self.wheel_tau_max)
        tlm = Telemetry(know.q, know.omega, know.B_body, know.q_source, know.omega_source, know.B_source,
                        nis=know.nis, nis_dof=know.nis_dof)
        if know.bias is not None:
            tlm.bias_est = know.bias
        if know.P is not None:
            tlm.has_cov, tlm.cov = True, know.P[_UPPER]
        if isinstance(self.control, PointingController):
            tlm.tau_int, tlm.tau_ff = self.control.tau_int, self.control.tau_ff
        fill_navigation(tlm, nav, self.navigate.events)
        return cmd, tlm


class InProcess:
    """Messages passed as Python objects."""

    def __init__(self, fsw):
        self.fsw = fsw

    def step(self, frame, command):
        return self.fsw.step(frame, command)

    def close(self):
        pass


class WireLoopback:
    """Every message packed to bytes and unpacked on the far side, as on a serial or UDP link."""

    def __init__(self, fsw):
        self.fsw = fsw

    def step(self, frame, command):
        actuators, telemetry = self.fsw.step(SensorFrame.unpack(frame.pack()),
                                             GroundCommand.unpack(command.pack()))
        return ActuatorCommand.unpack(actuators.pack()), Telemetry.unpack(telemetry.pack())

    def close(self):
        pass


def _cpp(cfg):
    from .cpp import CppProcess         # here: cpp imports the uplink, which imports the estimators
    return CppProcess(cfg)


# key -> (label, factory(cfg) -> FswTarget)
FSW_TARGETS: dict[str, tuple[str, Callable]] = {
    'python': ('Python, in process', lambda cfg: InProcess(python_fsw(cfg))),
    'python_wire': ('Python, through the wire format (byte loopback)', lambda cfg: WireLoopback(python_fsw(cfg))),
    'cpp': ('C++, separate process over pipes (WSL on Windows)', _cpp),
}


def start_fsw(cfg) -> FswTarget:
    return FSW_TARGETS[cfg.fsw_target][1](cfg)

