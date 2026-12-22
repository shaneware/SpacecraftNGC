"""Where the flight software runs: the Python FSW and the targets that carry messages to it (see __init__)."""


from typing import Callable, Protocol

import numpy as np

from ..control.laws import ControlInputs
from .messages import MAX_WHEELS, ActuatorCommand, GroundCommand, SensorFrame, Telemetry


_UPPER = np.triu_indices(6)       # Telemetry.cov carries the covariance's upper triangle


def unpack_covariance(cov21: np.ndarray) -> np.ndarray:
    """Telemetry.cov (upper triangle, row by row) back to the symmetric 6×6 matrix."""
    P = np.zeros((6, 6))
    P[_UPPER] = cov21
    return P + np.triu(P, 1).T


class FswTarget(Protocol):
    def step(self, frame: SensorFrame, command: GroundCommand) -> tuple[ActuatorCommand, Telemetry]: ...

    def close(self) -> None: ...          # release the target (a C++ process); called once after the run


class PythonFsw:
    """Reference flight software: the run's estimator and control law, at a fixed period."""

    def __init__(self, cfg):
        self.estimate = cfg.estimator.start(cfg)
        self.control = cfg.control.start(cfg)
        self.wheel_axes = cfg.wheels.axes            # flight configuration table: 3 × n spin axes
        self.dt = cfg.steps()[0]

    def step(self, frame: SensorFrame, command: GroundCommand) -> tuple[ActuatorCommand, Telemetry]:
        know = self.estimate(frame, self.dt)
        n = frame.n_wheels
        h_body = self.wheel_axes @ frame.wheel_h[:n] if n else np.zeros(3)
        cmd = self.control(ControlInputs(know.q, know.omega, know.B_body, h_body, self.dt, command.q_target))
        tlm = Telemetry(know.q, know.omega, know.B_body, know.q_source, know.omega_source, know.B_source,
                        nis=know.nis, nis_dof=know.nis_dof)
        if know.bias is not None:
            tlm.bias_est = know.bias
        if know.P is not None:
            tlm.has_cov, tlm.cov = True, know.P[_UPPER]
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
    'python': ('Python, in process', lambda cfg: InProcess(PythonFsw(cfg))),
    'python_wire': ('Python, through the wire format (byte loopback)', lambda cfg: WireLoopback(PythonFsw(cfg))),
    'cpp': ('C++, separate process over pipes (WSL on Windows)', _cpp),
}


def start_fsw(cfg) -> FswTarget:
    n = len(cfg.wheels.wheels)
    if n > MAX_WHEELS:
        raise ValueError(f'{n} reaction wheels fitted; the flight-software interface carries at most {MAX_WHEELS}')
    return FSW_TARGETS[cfg.fsw_target][1](cfg)

