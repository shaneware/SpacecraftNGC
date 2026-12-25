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
  • MekfEstimator — a multiplicative extended Kalman filter (mekf.py) that
    estimates attitude and gyro bias together.  It propagates with the gyro and
    corrects with every star-tracker, sun-sensor and magnetometer sample, each
    weighted by its datasheet noise.  The bias it learns while the star tracker
    sees is removed from the gyro, so outages drift far more slowly, and the
    controller gets the bias-free rate.  It reports its covariance, so its
    honesty can be checked (consistency.py: NEES and NIS).

To add an estimator: subclass Estimator, implement `start`, append to ESTIMATORS.
"""

from dataclasses import dataclass
from typing import Callable, ClassVar

import numpy as np

from .control.attitude_determination import ATTITUDE_METHODS, quest_sun_mag
from .fsw.messages import KnowledgeSource as Src, SensorFrame
from .mekf import Mekf, vector_attitude_covariance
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
    bias: np.ndarray = None  # estimated gyro bias (rad/s), if the estimator estimates it
    P: np.ndarray = None     # 6×6 covariance of [attitude error, bias error], if it keeps one
    nis: float = 0.0         # normalized innovation squared over this step's updates
    nis_dof: int = 0


# step(frame, dt, r_eci) -> Knowledge.  r_eci is the navigation solution's position: the
# onboard field model is evaluated there, never at the true position.
EstimatorStep = Callable[[SensorFrame, float, np.ndarray], Knowledge]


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
        return lambda f, dt, r: Knowledge(f.sim_truth_q, f.sim_truth_omega, f.sim_truth_B)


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

        def step(f: SensorFrame, dt: float, r: np.ndarray) -> Knowledge:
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
                q = method(sun_vector_eci(f.t, epoch_jd), onboard_field(r, f.t), f.sun_s, B)
                q_src = method_src
            elif q_prev[0] is not None:
                q, q_src = quat_normalize(quat_mult(q_prev[0], small_rotation(omega * dt))), Src.DEAD_RECKONING
            else:
                q, q_src = f.sim_truth_q, Src.INITIALIZED_FROM_TRUTH
            q_prev[0] = q
            return Knowledge(q, omega, B, q_src, omega_src, B_src)

        return step


DEG = np.pi / 180.0
ARCSEC = DEG / 3600.0


def primary_sensors(cfg) -> dict:
    """kind -> the first enabled sensor of that kind: the one the simulation puts in the SensorFrame."""
    out = {}
    for s in cfg.sensors:
        if s.enabled:
            out.setdefault(s.kind, s)
    return out


@dataclass(frozen=True)
class MekfTuning:
    sigma_v: float           # gyro rate-noise density (rad/√s)
    sigma_u: float           # bias random-walk density (rad/s/√s)
    bias_var0: float         # initial bias variance per axis (rad²/s²)
    R_star: np.ndarray       # star-tracker attitude noise covariance (rad²); zeros if none is fitted
    sun_sigma: float         # sun direction 1σ (rad)
    mag_sigma: float         # field direction 1σ per axis (rad)
    use_star: bool
    use_sun: bool
    use_mag: bool


@dataclass(frozen=True)
class MekfEstimator(Estimator):
    key = 'mekf'
    label = 'MEKF (attitude + gyro bias)'
    topic = 'kalman_filtering'

    use_star_tracker: bool = param(True, 'Update from star tracker')
    use_sun_sensor: bool = param(True, 'Update from sun sensor')
    use_magnetometer: bool = param(True, 'Update from magnetometer')
    # The onboard field model's error is ~0.08° per axis, but it changes over minutes, not per
    # sample.  Treated as white at 1 Hz it would count as thousands of independent looks, so it
    # is inflated: 0.5–1° gives the best knowledge and an honest NEES on the reference hold.
    mag_sigma_deg: float = param(0.5, 'Magnetometer direction 1σ per axis (°)',
                                 hint='  ← inflated: the field-model error is correlated in time')
    process_noise_scale: float = param(1.0, 'Process-noise scale (× σ)',
                                       hint='  ← 1 = gyro datasheet; 0.1 makes the filter overconfident')
    measurement_noise_scale: float = param(1.0, 'Measurement-noise scale (× σ)',
                                           hint='  ← 1 = sensor datasheets')
    reference_field: str = param('igrf8', 'Onboard field model', choices=tuple(FIELD_MODELS))

    def tuning(self, cfg) -> 'MekfTuning':
        """Filter noise from the sensor datasheets: the numbers both the Python and C++ filters use."""
        sensors = primary_sensors(cfg)
        imu = sensors.get('imu')
        if imu is None:
            raise ValueError('The MEKF needs an enabled IMU: it propagates the attitude with the gyro.')
        dt_ctrl = cfg.steps()[0]
        # The flight software reads one gyro sample per step, and a sample's noise is ARW·√f,
        # so over a step the attitude error grows by ARW·√f·dt.
        arw = imu.gyro_arw_deg_rthr * DEG / 60.0
        sigma_v = arw * np.sqrt(imu.rate_hz * max(dt_ctrl, 1.0 / imu.rate_hz)) * self.process_noise_scale
        bias_sigma = imu.gyro_bias_instability_deg_hr * DEG / 3600.0
        sigma_u = bias_sigma * np.sqrt(2.0 / imu.gyro_bias_tau_s) * self.process_noise_scale
        m = self.measurement_noise_scale
        star, sun = sensors.get('star_tracker'), sensors.get('sun_sensor')
        R_star = np.zeros((3, 3))
        if star is not None:
            bore = star.mount.axis
            R_star = m ** 2 * ((star.cross_boresight_arcsec * ARCSEC) ** 2 * (np.eye(3) - np.outer(bore, bore))
                               + (star.roll_arcsec * ARCSEC) ** 2 * np.outer(bore, bore))
        return MekfTuning(
            sigma_v=sigma_v, sigma_u=sigma_u,
            bias_var0=(imu.gyro_turn_on_bias_deg_s * DEG) ** 2 + bias_sigma ** 2,
            R_star=R_star,
            sun_sigma=m * (sun.accuracy_deg if sun is not None else 1.0) * DEG,
            mag_sigma=m * self.mag_sigma_deg * DEG,
            use_star=self.use_star_tracker and star is not None,
            use_sun=self.use_sun_sensor and sun is not None,
            use_mag=self.use_magnetometer and 'magnetometer' in sensors)

    def start(self, cfg) -> EstimatorStep:
        tune = self.tuning(cfg)
        sigma_v, sigma_u, R_star = tune.sigma_v, tune.sigma_u, tune.R_star
        P_bias0 = tune.bias_var0 * np.eye(3)
        sun_sigma, mag_sigma = tune.sun_sigma, tune.mag_sigma
        R_sun = sun_sigma ** 2 / 2 * np.eye(3)          # the sun model's error angle splits over two axes
        R_mag = mag_sigma ** 2 * np.eye(3)
        onboard_field = field_model(self.reference_field, cfg.epoch_jd)
        epoch_jd = cfg.epoch_jd
        use_star, use_sun, use_mag = tune.use_star, tune.use_sun, tune.use_mag
        state = {'filter': None, 'omega': None}

        def unit(v):
            return v / np.linalg.norm(v)

        def step(f: SensorFrame, dt: float, r: np.ndarray) -> Knowledge:
            if f.imu_valid:
                state['omega'] = f.imu_omega.copy()
            omega_g = state['omega'] if state['omega'] is not None else np.zeros(3)
            if f.mag_valid:
                B, B_src = f.mag_B, Src.MAGNETOMETER
            else:
                B, B_src = f.sim_truth_B, Src.TRUTH_NO_MAGNETOMETER
            star_ok = use_star and f.star_fresh and f.star_valid
            sun_ok = use_sun and f.sun_fresh and f.sun_valid
            mag_ok = use_mag and f.mag_fresh and f.mag_valid
            kf = state['filter']

            if kf is None:                                  # wait for a first fix
                if star_ok:
                    q0, P_att, src = f.star_q, R_star, Src.MEKF_STAR
                elif sun_ok and mag_ok:
                    q0 = quest_sun_mag(sun_vector_eci(f.t, epoch_jd), onboard_field(r, f.t), f.sun_s, B)
                    P_att, src = vector_attitude_covariance([f.sun_s, unit(B)], [sun_sigma, mag_sigma]), Src.MEKF_SUN
                else:
                    return Knowledge(f.sim_truth_q, omega_g, B, Src.INITIALIZED_FROM_TRUTH, Src.GYRO, B_src)
                P0 = np.zeros((6, 6))
                P0[:3, :3], P0[3:, 3:] = P_att, P_bias0
                kf = state['filter'] = Mekf(q0, P0, sigma_v, sigma_u)
                return Knowledge(kf.q.copy(), omega_g - kf.b, B, src, Src.GYRO_BIAS_REMOVED, B_src,
                                 kf.b.copy(), kf.P.copy())

            omega_prev = state.get('omega_prev')
            kf.propagate(omega_g if omega_prev is None else omega_prev, dt)
            nis, dof, src = 0.0, 0, Src.MEKF_GYRO
            if mag_ok:
                nis += kf.update_vector(unit(f.mag_B), unit(onboard_field(r, f.t)), R_mag)
                dof, src = dof + 2, Src.MEKF_MAG
            if sun_ok:
                nis += kf.update_vector(unit(f.sun_s), sun_vector_eci(f.t, epoch_jd), R_sun)
                dof, src = dof + 2, Src.MEKF_SUN
            if star_ok:
                nis += kf.update_attitude(f.star_q, R_star)
                dof, src = dof + 3, Src.MEKF_STAR
            return Knowledge(kf.q.copy(), omega_g - kf.b, B, src, Src.GYRO_BIAS_REMOVED, B_src,
                             kf.b.copy(), kf.P.copy(), nis, dof)

        def stepper(f: SensorFrame, dt: float, r: np.ndarray) -> Knowledge:
            know = step(f, dt, r)
            state['omega_prev'] = state['omega']           # held over the next step, as the actuators are
            return know

        return stepper


ESTIMATORS: tuple[type[Estimator], ...] = (RateFromGyro, MekfEstimator, PerfectKnowledge)
