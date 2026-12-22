# GENERATED from spacecraft_ngc/fsw/messages.toml by spacecraft_ngc/fsw/generate.py. Do not edit.
"""Flight-software messages.  Schema and wire format: messages.toml; field tables: ICD.md."""

import struct
from dataclasses import dataclass, field
from enum import IntEnum
from typing import ClassVar

import numpy as np


MAX_WHEELS = 6   # Most reaction wheels the interface can carry


class KnowledgeSource(IntEnum):
    """Where an estimated quantity came from"""
    TRUTH = 0
    TRUTH_NO_GYRO = 1
    TRUTH_NO_MAGNETOMETER = 2
    INITIALIZED_FROM_TRUTH = 3
    GYRO = 4
    MAGNETOMETER = 5
    STAR_TRACKER = 6
    TRIAD = 7
    QUEST = 8
    DEAD_RECKONING = 9
    GYRO_BIAS_REMOVED = 10
    MEKF_STAR = 11
    MEKF_SUN = 12
    MEKF_MAG = 13
    MEKF_GYRO = 14

    @property
    def label(self) -> str:
        return _KNOWLEDGESOURCE_LABELS[self]


_KNOWLEDGESOURCE_LABELS = ('truth', 'truth (no gyro)', 'truth (no magnetometer)', 'initialized from truth', 'gyro', 'magnetometer', 'star tracker', 'TRIAD', 'QUEST', 'dead reckoning', 'gyro, estimated bias removed', 'MEKF: star tracker update', 'MEKF: sun sensor update', 'MEKF: magnetometer only', 'MEKF: gyro propagation only')


_SENSORFRAME = struct.Struct('<d??dddddd??ddd??ddd??ddddBdddddddddddddddddddddd')


@dataclass
class SensorFrame:
    """Everything the flight computer reads in one step: the latest sample from each sensor, wheel tachometers, navigation."""
    MSG_ID: ClassVar[int] = 1
    WIRE_SIZE: ClassVar[int] = 321

    t: float = 0.0   # Flight-computer time since the epoch [s]
    imu_valid: bool = False   # IMU sample usable
    imu_fresh: bool = False   # A new IMU sample arrived since the last step
    imu_omega: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Gyro rate, body axes (bias and noise included) [rad/s]
    imu_accel: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Specific force at the IMU, body axes [m/s²]
    mag_valid: bool = False   # Magnetometer sample usable
    mag_fresh: bool = False   # A new magnetometer sample arrived since the last step
    mag_B: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Measured field, body axes [T]
    sun_valid: bool = False   # Sun sensor has the Sun (false in eclipse or outside its field of view)
    sun_fresh: bool = False   # A new sun-sensor sample arrived since the last step
    sun_s: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Unit vector to the Sun, body axes
    star_valid: bool = False   # Star tracker has an attitude solution
    star_fresh: bool = False   # A new star-tracker solution arrived since the last step
    star_q: np.ndarray = field(default_factory=lambda: np.zeros(4))   # Measured attitude, body to ECI, [x y z w]
    n_wheels: int = 0   # Wheels fitted; only the first n_wheels entries of wheel_h are meaningful
    wheel_h: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Momentum of each wheel from its tachometer [N·m·s]
    gnss_r: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Position, ECI.  No GNSS receiver model yet: the true orbit is passed (a receiver's ~10 m error is negligible here) [m]
    gnss_v: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Velocity, ECI (true orbit, as gnss_r) [m/s]
    sim_truth_q: np.ndarray = field(default_factory=lambda: np.zeros(4))   # SIMULATION ONLY: true attitude.  Lets 'perfect knowledge' and per-sensor feedback switches run behind this interface; flight builds never read it
    sim_truth_omega: np.ndarray = field(default_factory=lambda: np.zeros(3))   # SIMULATION ONLY: true body rate [rad/s]
    sim_truth_B: np.ndarray = field(default_factory=lambda: np.zeros(3))   # SIMULATION ONLY: true field, body axes [T]

    def pack(self) -> bytes:
        return _SENSORFRAME.pack(
            self.t,
            self.imu_valid,
            self.imu_fresh,
            *self.imu_omega,
            *self.imu_accel,
            self.mag_valid,
            self.mag_fresh,
            *self.mag_B,
            self.sun_valid,
            self.sun_fresh,
            *self.sun_s,
            self.star_valid,
            self.star_fresh,
            *self.star_q,
            self.n_wheels,
            *self.wheel_h,
            *self.gnss_r,
            *self.gnss_v,
            *self.sim_truth_q,
            *self.sim_truth_omega,
            *self.sim_truth_B,
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'SensorFrame':
        v = _SENSORFRAME.unpack(data)
        return cls(
            t=v[0],
            imu_valid=v[1],
            imu_fresh=v[2],
            imu_omega=np.array(v[3:6]),
            imu_accel=np.array(v[6:9]),
            mag_valid=v[9],
            mag_fresh=v[10],
            mag_B=np.array(v[11:14]),
            sun_valid=v[14],
            sun_fresh=v[15],
            sun_s=np.array(v[16:19]),
            star_valid=v[19],
            star_fresh=v[20],
            star_q=np.array(v[21:25]),
            n_wheels=v[25],
            wheel_h=np.array(v[26:32]),
            gnss_r=np.array(v[32:35]),
            gnss_v=np.array(v[35:38]),
            sim_truth_q=np.array(v[38:42]),
            sim_truth_omega=np.array(v[42:45]),
            sim_truth_B=np.array(v[45:48]),
        )


_GROUNDCOMMAND = struct.Struct('<dddd')


@dataclass
class GroundCommand:
    """What the ground (or onboard guidance, later) asks the flight software to do."""
    MSG_ID: ClassVar[int] = 2
    WIRE_SIZE: ClassVar[int] = 32

    q_target: np.ndarray = field(default_factory=lambda: np.zeros(4))   # Target attitude, body to ECI, [x y z w]

    def pack(self) -> bytes:
        return _GROUNDCOMMAND.pack(
            *self.q_target,
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'GroundCommand':
        v = _GROUNDCOMMAND.unpack(data)
        return cls(
            q_target=np.array(v[0:4]),
        )


_ACTUATORCOMMAND = struct.Struct('<dddddd')


@dataclass
class ActuatorCommand:
    """What the flight software asks of the actuators this step, body axes.  Hardware models allocate it to rods and wheels and apply their limits."""
    MSG_ID: ClassVar[int] = 3
    WIRE_SIZE: ClassVar[int] = 48

    dipole: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Magnetic dipole requested from the magnetorquers [A·m²]
    wheel_torque: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Torque on the bus requested from the reaction wheels [N·m]

    def pack(self) -> bytes:
        return _ACTUATORCOMMAND.pack(
            *self.dipole,
            *self.wheel_torque,
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'ActuatorCommand':
        v = _ACTUATORCOMMAND.unpack(data)
        return cls(
            dipole=np.array(v[0:3]),
            wheel_torque=np.array(v[3:6]),
        )


_TELEMETRY = struct.Struct('<ddddddddddBBBddd?ddddddddddddddddddddddB')


@dataclass
class Telemetry:
    """What the flight software believes, and where each belief came from."""
    MSG_ID: ClassVar[int] = 4
    WIRE_SIZE: ClassVar[int] = 285

    q_est: np.ndarray = field(default_factory=lambda: np.zeros(4))   # Estimated attitude, body to ECI, [x y z w]
    omega_est: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Estimated body rate [rad/s]
    B_est: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Field the controller used, body axes [T]
    q_source: KnowledgeSource = KnowledgeSource.TRUTH   # Source of q_est
    omega_source: KnowledgeSource = KnowledgeSource.TRUTH   # Source of omega_est
    B_source: KnowledgeSource = KnowledgeSource.TRUTH   # Source of B_est
    bias_est: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Estimated gyro bias (zero if the estimator does not estimate it) [rad/s]
    has_cov: bool = False   # cov and nis are meaningful (the estimator is a Kalman filter)
    cov: np.ndarray = field(default_factory=lambda: np.zeros(21))   # Error-state covariance of [attitude error (3), gyro bias error (3)], upper triangle row by row [rad², rad²/s, rad²/s²]
    nis: float = 0.0   # Normalized innovation squared, summed over this step's measurement updates
    nis_dof: int = 0   # Degrees of freedom of nis (0: no update this step)

    def pack(self) -> bytes:
        return _TELEMETRY.pack(
            *self.q_est,
            *self.omega_est,
            *self.B_est,
            int(self.q_source),
            int(self.omega_source),
            int(self.B_source),
            *self.bias_est,
            self.has_cov,
            *self.cov,
            self.nis,
            self.nis_dof,
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'Telemetry':
        v = _TELEMETRY.unpack(data)
        return cls(
            q_est=np.array(v[0:4]),
            omega_est=np.array(v[4:7]),
            B_est=np.array(v[7:10]),
            q_source=KnowledgeSource(v[10]),
            omega_source=KnowledgeSource(v[11]),
            B_source=KnowledgeSource(v[12]),
            bias_est=np.array(v[13:16]),
            has_cov=v[16],
            cov=np.array(v[17:38]),
            nis=v[38],
            nis_dof=v[39],
        )
