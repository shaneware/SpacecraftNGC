# GENERATED from spacecraft_ngc/fsw/messages.toml by spacecraft_ngc/fsw/generate.py. Do not edit.
"""Flight-software messages.  Schema and wire format: messages.toml; field tables: ICD.md."""

import struct
from dataclasses import dataclass, field
from enum import IntEnum
from typing import ClassVar

import numpy as np


MAX_WHEELS = 6   # Most reaction wheels the interface can carry
WHEEL_AXES = 18   # 3 × MAX_WHEELS: one spin axis (x y z) per wheel
IGRF_NMAX = 13   # Highest degree of the onboard geomagnetic model
IGRF_COEFFS = 196   # (IGRF_NMAX + 1)²: one slot per (n, m), index n·(IGRF_NMAX + 1) + m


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


class EstimatorKind(IntEnum):
    """Which estimator the flight software runs"""
    PERFECT = 0
    RATE_FROM_GYRO = 1
    MEKF = 2

    @property
    def label(self) -> str:
        return _ESTIMATORKIND_LABELS[self]


_ESTIMATORKIND_LABELS = ('perfect knowledge (simulation truth)', 'sensor feedback, rate from gyro', 'MEKF: attitude and gyro bias')


class VectorMethod(IntEnum):
    """How rate-from-gyro turns the Sun and field vectors into an attitude"""
    QUEST = 0
    TRIAD = 1

    @property
    def label(self) -> str:
        return _VECTORMETHOD_LABELS[self]


_VECTORMETHOD_LABELS = ('QUEST', 'TRIAD')


class FieldModelKind(IntEnum):
    """The onboard geomagnetic model the estimators use as a reference"""
    IGRF = 0
    FIXED_DIPOLE = 1

    @property
    def label(self) -> str:
        return _FIELDMODELKIND_LABELS[self]


_FIELDMODELKIND_LABELS = ('IGRF from the uplinked coefficients', 'tilted dipole fixed in ECI (legacy)')


class ControlLawKind(IntEnum):
    """Which control law the flight software runs"""
    FREE_TUMBLE = 0
    BDOT = 1
    RATE_DAMPING = 2
    PD_MAGNETIC = 3
    PD_WHEELS = 4
    CAL_MANEUVER = 5

    @property
    def label(self) -> str:
        return _CONTROLLAWKIND_LABELS[self]


_CONTROLLAWKIND_LABELS = ('no control', 'B-dot detumbling', 'gyro rate damping', 'PD pointing, magnetorquers', 'PD pointing, reaction wheels, magnetic momentum dumping', 'calibration maneuver, reaction wheels')


class InitStatus(IntEnum):
    """Result of loading a flight parameter table"""
    OK = 0
    BAD_PERIOD = 1
    BAD_ENUM = 2
    TOO_MANY_WHEELS = 3
    BAD_IGRF_DEGREE = 4

    @property
    def label(self) -> str:
        return _INITSTATUS_LABELS[self]


_INITSTATUS_LABELS = ('accepted', 'control period not positive', 'an enum byte outside its range', 'more wheels than MAX_WHEELS', 'IGRF degree outside 1 to IGRF_NMAX')


_FSWPARAMS = struct.Struct('<dddddddddddBddddddddddddddddddB????B???ddddddddddddddBBddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddBdddddd')


@dataclass
class FswParams:
    """The flight parameter table, sent once before the first step.  The flight software reads its whole configuration from it: estimator, filter tuning, onboard field model, control law and gains."""
    MSG_ID: ClassVar[int] = 5
    WIRE_SIZE: ClassVar[int] = 3541

    dt: float = 0.0   # Control period: time between steps [s]
    epoch_jd: float = 0.0   # Julian date at t = 0: sets the onboard Sun ephemeris and Earth's rotation angle [day]
    inertia: np.ndarray = field(default_factory=lambda: np.zeros(9))   # Spacecraft inertia, body axes, row by row [kg·m²]
    n_wheels: int = 0   # Wheels fitted
    wheel_axes: np.ndarray = field(default_factory=lambda: np.zeros(18))   # Unit spin axis of each wheel, body axes, wheel by wheel
    estimator: EstimatorKind = EstimatorKind.PERFECT   # Estimator to run
    use_gyro: bool = False   # Rate from gyro: rate feedback from the gyro (else truth)
    use_magnetometer: bool = False   # Rate from gyro: field feedback from the magnetometer (else truth)
    use_star_tracker: bool = False   # Rate from gyro: attitude from the star tracker
    use_vector_method: bool = False   # Rate from gyro: attitude from the Sun and field vectors
    vector_method: VectorMethod = VectorMethod.QUEST   # Rate from gyro: vector attitude method
    mekf_use_star: bool = False   # MEKF: update from the star tracker (false also when none is fitted)
    mekf_use_sun: bool = False   # MEKF: update from the sun sensor
    mekf_use_mag: bool = False   # MEKF: update from the magnetometer
    mekf_sigma_v: float = 0.0   # MEKF: gyro rate-noise density [rad/√s]
    mekf_sigma_u: float = 0.0   # MEKF: gyro bias random-walk density [rad/s/√s]
    mekf_bias_var0: float = 0.0   # MEKF: initial bias variance per axis [rad²/s²]
    mekf_R_star: np.ndarray = field(default_factory=lambda: np.zeros(9))   # MEKF: star-tracker attitude noise covariance, body axes, row by row [rad²]
    mekf_sun_sigma: float = 0.0   # MEKF: sun-sensor direction error, 1σ [rad]
    mekf_mag_sigma: float = 0.0   # MEKF: magnetometer direction error per axis, 1σ [rad]
    field_model: FieldModelKind = FieldModelKind.IGRF   # Onboard reference field model
    igrf_nmax: int = 0   # Degree of the onboard IGRF (at most IGRF_NMAX)
    igrf_g: np.ndarray = field(default_factory=lambda: np.zeros(196))   # Schmidt semi-normalized g(n, m) at the epoch [nT]
    igrf_h: np.ndarray = field(default_factory=lambda: np.zeros(196))   # Schmidt semi-normalized h(n, m) at the epoch [nT]
    control: ControlLawKind = ControlLawKind.FREE_TUMBLE   # Control law to run
    ctrl_kp: float = 0.0   # Proportional gain (PD laws) [N·m]
    ctrl_kd: float = 0.0   # Derivative gain (PD laws, calibration maneuver) [N·m·s]
    ctrl_gain: float = 0.0   # B-dot k (A·m²·s/T), rate-damping k (N·m·s) or momentum-dump k (1/s) [law-specific]
    ctrl_m_max: float = 0.0   # Dipole limit [A·m²]
    ctrl_rate: float = 0.0   # Wheel PD slew-rate limit, or calibration-maneuver rate amplitude [rad/s]
    ctrl_period: float = 0.0   # Calibration-maneuver base period [s]

    def pack(self) -> bytes:
        return _FSWPARAMS.pack(
            self.dt,
            self.epoch_jd,
            *self.inertia,
            self.n_wheels,
            *self.wheel_axes,
            int(self.estimator),
            self.use_gyro,
            self.use_magnetometer,
            self.use_star_tracker,
            self.use_vector_method,
            int(self.vector_method),
            self.mekf_use_star,
            self.mekf_use_sun,
            self.mekf_use_mag,
            self.mekf_sigma_v,
            self.mekf_sigma_u,
            self.mekf_bias_var0,
            *self.mekf_R_star,
            self.mekf_sun_sigma,
            self.mekf_mag_sigma,
            int(self.field_model),
            self.igrf_nmax,
            *self.igrf_g,
            *self.igrf_h,
            int(self.control),
            self.ctrl_kp,
            self.ctrl_kd,
            self.ctrl_gain,
            self.ctrl_m_max,
            self.ctrl_rate,
            self.ctrl_period,
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'FswParams':
        v = _FSWPARAMS.unpack(data)
        return cls(
            dt=v[0],
            epoch_jd=v[1],
            inertia=np.array(v[2:11]),
            n_wheels=v[11],
            wheel_axes=np.array(v[12:30]),
            estimator=EstimatorKind(v[30]),
            use_gyro=v[31],
            use_magnetometer=v[32],
            use_star_tracker=v[33],
            use_vector_method=v[34],
            vector_method=VectorMethod(v[35]),
            mekf_use_star=v[36],
            mekf_use_sun=v[37],
            mekf_use_mag=v[38],
            mekf_sigma_v=v[39],
            mekf_sigma_u=v[40],
            mekf_bias_var0=v[41],
            mekf_R_star=np.array(v[42:51]),
            mekf_sun_sigma=v[51],
            mekf_mag_sigma=v[52],
            field_model=FieldModelKind(v[53]),
            igrf_nmax=v[54],
            igrf_g=np.array(v[55:251]),
            igrf_h=np.array(v[251:447]),
            control=ControlLawKind(v[447]),
            ctrl_kp=v[448],
            ctrl_kd=v[449],
            ctrl_gain=v[450],
            ctrl_m_max=v[451],
            ctrl_rate=v[452],
            ctrl_period=v[453],
        )


_FSWINITRESULT = struct.Struct('<B')


@dataclass
class FswInitResult:
    """The flight software's answer to FswParams: whether it accepted the table."""
    MSG_ID: ClassVar[int] = 6
    WIRE_SIZE: ClassVar[int] = 1

    status: InitStatus = InitStatus.OK   # OK, or the first problem found in the table

    def pack(self) -> bytes:
        return _FSWINITRESULT.pack(
            int(self.status),
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'FswInitResult':
        v = _FSWINITRESULT.unpack(data)
        return cls(
            status=InitStatus(v[0]),
        )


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
