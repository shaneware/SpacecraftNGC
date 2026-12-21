"""
Control laws available to the simulation.

Each law is a frozen dataclass whose fields are its tunable gains.  It knows:
  • its GUI label and the education topic that explains it,
  • whether it needs an attitude estimate (TRIAD/QUEST) each step,
  • how to start a controller for one run (`start` → per-step dipole command),
  • what "settled" means for it.

To add a law: subclass ControlLaw, declare gains with `param`, implement
`start`, and append the class to CONTROL_LAWS.  The simulation loop, the GUI
radio buttons and gain entries, and the Learn-panel topic switch pick it up.
"""

from dataclasses import dataclass
from typing import Callable, ClassVar

import numpy as np

from ..params import param
from .bdot import BdotController
from .pd_controller import PDController


@dataclass(frozen=True)
class Measurements:
    """What the flight software sees at one control step."""
    B_meas: np.ndarray   # magnetometer reading, body frame (T), noisy
    B_true: np.ndarray   # true body-frame field (T); used for torque allocation
    q_est:  np.ndarray   # attitude estimate (truth when the law needs none)
    omega:  np.ndarray   # body rate (rad/s), no gyro model yet
    dt:     float        # control period (s)


DipoleLaw = Callable[[Measurements], np.ndarray]


@dataclass(frozen=True)
class ControlLaw:
    key:   ClassVar[str]
    label: ClassVar[str]
    topic: ClassVar[str]
    needs_attitude_estimate: ClassVar[bool] = False

    def start(self, cfg) -> DipoleLaw:
        """Fresh controller state for one run; returns step(meas) → desired dipole (A·m²)."""
        raise NotImplementedError

    def settling_time(self, t: np.ndarray, omega_hist: np.ndarray,
                      angle_err_hist: np.ndarray):
        """First time the run counts as settled: attitude error < 5° (t=0 excluded)."""
        hits = np.nonzero(angle_err_hist[1:] < 5.0)[0]
        return t[hits[0] + 1] if len(hits) else None


@dataclass(frozen=True)
class FreeTumble(ControlLaw):
    key = 'none'
    label = 'Free tumble (no control)'
    topic = 'attitude_dynamics'

    def start(self, cfg) -> DipoleLaw:
        return lambda meas: np.zeros(3)


@dataclass(frozen=True)
class BdotDetumble(ControlLaw):
    key = 'bdot'
    label = 'B-dot Detumbling'
    topic = 'bdot_control'

    gain:  float = param(5e4, 'B-dot Gain k (A·m²·s/T)')
    m_max: float = param(0.2, 'B-dot m_max (A·m²)')
    settle_threshold: float = param(0.01, 'B-dot settle |ω| (rad/s)',
                                    hint="  ← threshold for 'detumbled'")

    def start(self, cfg) -> DipoleLaw:
        ctrl = BdotController(gain=self.gain, m_max=self.m_max)
        return lambda meas: ctrl.compute(meas.B_meas, meas.dt)

    def settling_time(self, t, omega_hist, angle_err_hist):
        """Detumbled: first time |ω| drops below the threshold."""
        hits = np.nonzero(np.linalg.norm(omega_hist, axis=1) < self.settle_threshold)[0]
        return t[hits[0]] if len(hits) else None


@dataclass(frozen=True)
class PDPointing(ControlLaw):
    key = 'pd'
    label = 'PD Pointing Control'
    topic = 'pd_control'
    needs_attitude_estimate = True

    kp: float = param(5e-4, 'PD Kp (N·m)')
    kd: float = param(5e-3, 'PD Kd (N·m·s)')

    def start(self, cfg) -> DipoleLaw:
        ctrl = PDController(Kp=self.kp, Kd=self.kd)
        ctrl.set_target(cfg.q_desired)

        def step(meas: Measurements) -> np.ndarray:
            m_cmd, _, _, _ = ctrl.compute_command(meas.q_est, meas.omega, meas.B_true)
            return m_cmd
        return step


CONTROL_LAWS: tuple[type[ControlLaw], ...] = (FreeTumble, BdotDetumble, PDPointing)
