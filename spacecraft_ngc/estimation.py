"""
State estimation: turn sensor readings into what the flight software believes.

Estimators run inside the flight software, so they see only a `SensorFrame`
(fsw/messages.toml), never the simulation's truth.  They return a `Knowledge`
(attitude, rate, field) with the source of each quantity, so plots can show
where every value came from and how far it was from the real state.

Reference vectors are computed onboard, as flight software does: the Sun from
an onboard ephemeris and the flight-computer clock, the field from an onboard
geomagnetic model at the navigation position.  A truncated onboard model (IGRF
degree 8 by default) differs from the real field by tens of nT, a small but
real source of attitude error.

Estimators:
  • PerfectKnowledge — the flight software is told the truth (through the
    frame's simulation-only truth fields).  The baseline that shows what the
    controller could do with ideal sensors.
  • RateFromGyro — sensor feedback.  Each quantity has its own feedback switch:
      rate      ← gyro (raw: its bias is NOT removed, so the controller acts on
                  bias as if it were real spin)
      field     ← magnetometer
      attitude  ← star tracker when it has a solution, else TRIAD/QUEST from the
                  sun sensor + magnetometer, else dead reckoning (integrating the
                  estimated rate from the last fix — errors grow with gyro bias)
    A switch turned off feeds truth for that quantity instead, so you can add
    sensors to the loop one at a time and see what each costs.

To add an estimator (e.g. an MEKF that also estimates gyro bias): subclass
Estimator, implement `start`, append to ESTIMATORS.
"""

from dataclasses import dataclass
from typing import Callable, ClassVar

import numpy as np

from .control.attitude_determination import ATTITUDE_METHODS
from .fsw.messages import KnowledgeSource as Src, SensorFrame
from .params import param
from .physics.geomagnetic import FIELD_MODELS, field_model
from .sensors.base import small_rotation
from .utils.frames import sun_vector_eci
from .utils.quaternions import quat_mult, quat_normalize


@dataclass(frozen=True)
class Knowledge:
    q: np.ndarray            # estimated body → ECI attitude
    omega: np.ndarray        # estimated body rate (rad/s)
    B_body: np.ndarray       # field used by the controller (T)
    q_source: Src = Src.TRUTH
    omega_source: Src = Src.TRUTH
    B_source: Src = Src.TRUTH


# step(frame, dt) -> Knowledge
EstimatorStep = Callable[[SensorFrame, float], Knowledge]


@dataclass(frozen=True)
class Estimator:
    key:   ClassVar[str]
    label: ClassVar[str]
    topic: ClassVar[str] = 'state_estimation'

    def start(self, cfg) -> EstimatorStep:
        raise NotImplementedError


@dataclass(frozen=True)
class PerfectKnowledge(Estimator):
    key = 'perfect'
    label = 'Perfect knowledge (no sensor feedback)'

    def start(self, cfg) -> EstimatorStep:
        return lambda f, dt: Knowledge(f.sim_truth_q, f.sim_truth_omega, f.sim_truth_B)


@dataclass(frozen=True)
class RateFromGyro(Estimator):
    key = 'gyro'
    label = 'Sensor feedback (rate from gyro)'

    use_gyro: bool = param(True, 'Rate from gyro')
    use_magnetometer: bool = param(True, 'Field from magnetometer')
    use_star_tracker: bool = param(True, 'Attitude from star tracker')
    use_vector_method: bool = param(True, 'Attitude from sun + magnetometer')
    vector_method: str = param('quest', 'Vector method', choices=tuple(ATTITUDE_METHODS))
    reference_field: str = param('igrf8', 'Onboard field model', choices=tuple(FIELD_MODELS),
                                 hint='  ← reference for sun + magnetometer attitude')

    def start(self, cfg) -> EstimatorStep:
        attitude_feedback = self.use_star_tracker or self.use_vector_method
        method = ATTITUDE_METHODS[self.vector_method]
        method_src = Src[self.vector_method.upper()]
        onboard_field = field_model(self.reference_field, cfg.epoch_jd)
        epoch_jd = cfg.epoch_jd
        q_prev = [None]

        def step(f: SensorFrame, dt: float) -> Knowledge:
            if self.use_gyro and f.imu_valid:
                omega, omega_src = f.imu_omega, Src.GYRO
            else:
                omega, omega_src = f.sim_truth_omega, Src.TRUTH_NO_GYRO if self.use_gyro else Src.TRUTH
            if self.use_magnetometer and f.mag_valid:
                B, B_src = f.mag_B, Src.MAGNETOMETER
            else:
                B, B_src = f.sim_truth_B, Src.TRUTH_NO_MAGNETOMETER if self.use_magnetometer else Src.TRUTH

            if not attitude_feedback:
                q, q_src = f.sim_truth_q, Src.TRUTH
            elif self.use_star_tracker and f.star_fresh and f.star_valid:
                q, q_src = f.star_q, Src.STAR_TRACKER
            elif self.use_vector_method and f.sun_fresh and f.sun_valid:
                q = method(sun_vector_eci(f.t, epoch_jd), onboard_field(f.gnss_r, f.t), f.sun_s, B)
                q_src = method_src
            elif q_prev[0] is not None:
                q, q_src = quat_normalize(quat_mult(q_prev[0], small_rotation(omega * dt))), Src.DEAD_RECKONING
            else:
                q, q_src = f.sim_truth_q, Src.INITIALIZED_FROM_TRUTH
            q_prev[0] = q
            return Knowledge(q, omega, B, q_src, omega_src, B_src)

        return step


ESTIMATORS: tuple[type[Estimator], ...] = (RateFromGyro, PerfectKnowledge)
