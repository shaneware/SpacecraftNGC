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
MAX_RODS = 6   # Most magnetorquer rods the interface can carry
ROD_AXES = 18   # 3 × MAX_RODS: one dipole axis (x y z) per rod
UNITS = 17   # Units the flight software tracks the health of: one per value of Unit
EVENTS = 4   # Event slots in one Telemetry message
COMMAND_QUEUE = 16   # Time-tagged commands the flight software can hold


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
    MODEL_FIELD = 15
    NAV_PRIOR = 16
    NAV_GNSS = 17
    NAV_PROPAGATED = 18

    @property
    def label(self) -> str:
        return _KNOWLEDGESOURCE_LABELS[self]


_KNOWLEDGESOURCE_LABELS = ('truth', 'truth (no gyro)', 'truth (no magnetometer)', 'initialized from truth', 'gyro', 'magnetometer', 'star tracker', 'TRIAD', 'QUEST', 'dead reckoning', 'gyro, estimated bias removed', 'MEKF: star tracker update', 'MEKF: sun sensor update', 'MEKF: magnetometer only', 'MEKF: gyro propagation only', 'onboard field model at the estimated attitude', 'navigation: the uploaded state vector, no GNSS fix yet', 'navigation: filter on recent GNSS fixes', 'navigation: propagated, no recent GNSS fix')


class EstimatorKind(IntEnum):
    """Which estimator the flight software runs"""
    PERFECT = 0
    RATE_FROM_GYRO = 1
    MEKF = 2

    @property
    def label(self) -> str:
        return _ESTIMATORKIND_LABELS[self]


_ESTIMATORKIND_LABELS = ('perfect knowledge (simulation truth)', 'sensor feedback, rate from gyro', 'MEKF: attitude and gyro bias')


class NavKind(IntEnum):
    """Where the flight software's position and velocity come from"""
    TRUTH = 0
    GNSS_EKF = 1

    @property
    def label(self) -> str:
        return _NAVKIND_LABELS[self]


_NAVKIND_LABELS = ('simulation truth (the orbit handed over, as before Phase 7)', 'an extended Kalman filter on GNSS fixes, propagated with gravity and J2 between fixes')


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
    SUN_SAFE = 6
    WHEEL_POINTING = 7

    @property
    def label(self) -> str:
        return _CONTROLLAWKIND_LABELS[self]


_CONTROLLAWKIND_LABELS = ('no control', 'B-dot detumbling', 'gyro rate damping', 'PD pointing, magnetorquers', 'PD pointing, reaction wheels, magnetic momentum dumping', 'calibration maneuver, reaction wheels', 'sun-safe spin, magnetorquers only', 'gain-matrix pointing, reaction wheels (PID or LQR gains designed on the ground: wp_*)')


class SystemMode(IntEnum):
    """Spacecraft-level mode: which ADCS modes are allowed and whether the payload may be powered"""
    SAFE = 0
    COMMISSIONING = 1
    NOMINAL = 2

    @property
    def label(self) -> str:
        return _SYSTEMMODE_LABELS[self]


_SYSTEMMODE_LABELS = ('safe', 'commissioning', 'nominal')


class AdcsMode(IntEnum):
    """What the attitude control system is doing"""
    DIRECT = 0
    DETUMBLE = 1
    SUN_SAFE = 2
    SUN_POINT = 3
    NADIR = 4
    TARGET = 5
    CALIBRATION = 6
    INERTIAL = 7

    @property
    def label(self) -> str:
        return _ADCSMODE_LABELS[self]


_ADCSMODE_LABELS = ('direct: one control law, no mode manager', 'detumble', 'sun-safe', 'sun-point', 'nadir', 'ground target', 'calibration maneuver', 'inertial hold')


class Opcode(IntEnum):
    """Ground command type.  Arguments travel in GroundCommand: exec_time, system_mode, adcs_mode and arg[4]"""
    NONE = 0
    SET_SYSTEM_MODE = 1
    SET_ADCS_MODE = 2
    IMAGE_TARGET = 3
    START_CALIBRATION = 4
    SET_INERTIAL_TARGET = 5
    CLEAR_FAULTS = 6

    @property
    def label(self) -> str:
        return _OPCODE_LABELS[self]


_OPCODE_LABELS = ('no command', 'set the system mode (system_mode)', 'set the ADCS mode (adcs_mode)', 'image a ground target: arg = latitude (°), longitude (°), altitude (m), imaging duration (s)', 'run the calibration maneuver: arg[0] = duration (s)', 'hold an inertial attitude: arg = quaternion, body to ECI, [x y z w]', 'clear every latched fault and return isolated units to use')


class CommandStatus(IntEnum):
    """What the flight software did with a command"""
    NONE = 0
    ACCEPTED = 1
    EXECUTED = 2
    REJECTED_QUEUE_FULL = 3
    REJECTED_IN_PAST = 4
    REJECTED_BAD_ARGUMENT = 5
    SKIPPED_NOT_ALLOWED = 6
    SKIPPED_LOW_POWER = 7
    SKIPPED_NO_STAR_TRACKER = 8
    SKIPPED_OUT_OF_REACH = 9
    SKIPPED_KEEP_OUT = 10

    @property
    def label(self) -> str:
        return _COMMANDSTATUS_LABELS[self]


_COMMANDSTATUS_LABELS = ('none yet', 'accepted into the queue', 'executed', 'rejected: queue full', 'rejected: execution time already passed', 'rejected: argument out of range', 'skipped: not allowed in this mode', 'skipped: battery too low', 'skipped: star tracker not available', 'skipped: target beyond the off-nadir limit', 'skipped: attitude would violate a keep-out constraint')


class Unit(IntEnum):
    """Sensors and actuators whose health the flight software tracks; index into Telemetry.unit_failed"""
    IMU = 0
    MAGNETOMETER = 1
    STAR_TRACKER = 2
    CSS = 3
    SUN_SENSOR = 4
    WHEEL_1 = 5
    WHEEL_2 = 6
    WHEEL_3 = 7
    WHEEL_4 = 8
    WHEEL_5 = 9
    WHEEL_6 = 10
    ROD_1 = 11
    ROD_2 = 12
    ROD_3 = 13
    ROD_4 = 14
    ROD_5 = 15
    ROD_6 = 16

    @property
    def label(self) -> str:
        return _UNIT_LABELS[self]


_UNIT_LABELS = ('IMU', 'magnetometer', 'star tracker', 'coarse sun sensors', 'fine sun sensor', 'wheel 1', 'wheel 2', 'wheel 3', 'wheel 4', 'wheel 5', 'wheel 6', 'magnetorquer rod 1', 'magnetorquer rod 2', 'magnetorquer rod 3', 'magnetorquer rod 4', 'magnetorquer rod 5', 'magnetorquer rod 6')


class Monitor(IntEnum):
    """Fault-detection monitors"""
    IMU_NO_DATA = 0
    MAG_FROZEN = 1
    STAR_NO_SOLUTION = 2
    WHEEL_MISMATCH = 3
    RATE_LIMIT = 4
    POINTING_ERROR = 5
    LOW_POWER = 6
    ROD_MISMATCH = 7
    MAG_FIELD_NORM = 8

    @property
    def label(self) -> str:
        return _MONITOR_LABELS[self]


_MONITOR_LABELS = ('IMU gives no data', 'magnetometer output frozen', 'star tracker has no solution while predicted clear', 'wheel momentum does not follow the motor command', 'body rate above the pointing-mode limit', 'pointing error above the limit', 'battery below the safe threshold', 'rod dipole does not follow its command', 'measured field strength disagrees with the onboard model')


class Reason(IntEnum):
    """Why a mode changed"""
    NONE = 0
    BOOT = 1
    RATE_LOW = 2
    RATE_HIGH = 3
    GROUND_COMMAND = 4
    FAULT = 5
    LOW_POWER = 6
    POWER_RECOVERED = 7
    IMAGING_START = 8
    IMAGING_END = 9
    CALIBRATION_END = 10
    NOT_SUPPORTED = 11

    @property
    def label(self) -> str:
        return _REASON_LABELS[self]


_REASON_LABELS = ('-', 'boot', 'rate below the detumble exit threshold', 'rate above the detumble entry threshold', 'ground command', 'fault', 'battery low', 'battery recovered', 'imaging window', 'imaging window ended', 'calibration maneuver ended', 'required units unavailable')


class FswEvent(IntEnum):
    """Events reported in Telemetry: kind, then arg and detail as noted"""
    NONE = 0
    SYSTEM_MODE = 1
    ADCS_MODE = 2
    COMMAND = 3
    FAULT = 4
    FAULTS_CLEARED = 5
    PAYLOAD = 6
    UNIT_RESET = 7
    UNIT_RECOVERED = 8
    NAV_SOURCE = 9
    NAV_FIX_REJECTED = 10
    NAV_RESET = 11

    @property
    def label(self) -> str:
        return _FSWEVENT_LABELS[self]


_FSWEVENT_LABELS = ('none', 'system mode changed: arg = SystemMode, detail = Reason', 'ADCS mode changed: arg = AdcsMode, detail = Reason', 'command handled: arg = cmd_seq, detail = CommandStatus', 'fault detected: arg = Monitor, detail = Unit', 'faults cleared by ground command', 'payload power switched: arg = 1 on, 0 off', 'unit power-cycled by FDIR: arg = Unit', 'unit returned to use after its power cycle: arg = Unit', 'navigation source changed: arg = KnowledgeSource', 'a GNSS fix failed the innovation gate (first of a run of rejections): arg = rejections so far, saturating at 255', 'navigation restarted from the GNSS fix after nav_reset_fixes rejections in a row')


class InitStatus(IntEnum):
    """Result of loading a flight parameter table"""
    OK = 0
    BAD_PERIOD = 1
    BAD_ENUM = 2
    TOO_MANY_WHEELS = 3
    BAD_IGRF_DEGREE = 4
    TOO_MANY_RODS = 5
    BAD_LIMIT = 6
    BAD_MODE = 7
    BAD_CALIBRATION = 8

    @property
    def label(self) -> str:
        return _INITSTATUS_LABELS[self]


_INITSTATUS_LABELS = ('accepted', 'control period not positive', 'an enum byte outside its range', 'more wheels than MAX_WHEELS', 'IGRF degree outside 1 to IGRF_NMAX', 'more rods than MAX_RODS', 'a limit, gain or threshold not positive where it must be', 'the initial ADCS mode is not allowed in the initial system mode', 'a sensor correction is not finite, or would make a sensor singular')


_FSWPARAMS = struct.Struct('<dddddddddddBddddddddddddddddddB????B???dddddddddddddddddddddddddddddddddddBBddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddBdddddddBdddddddddddddddddddddddddddddddddddd?BBddddddddd?dddddddddddddddddddddddddddddddddddddddddddddddddddd??ddddddddddd?dBddddddddddddBddddddddddddddddB')


@dataclass
class FswParams:
    """The flight parameter table, sent once before the first step.  The flight software reads its whole configuration from it: estimator, filter tuning, onboard field model, control law and gains."""
    MSG_ID: ClassVar[int] = 5
    WIRE_SIZE: ClassVar[int] = 4824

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
    cal_mag_dT: np.ndarray = field(default_factory=lambda: np.zeros(9))   # Magnetometer correction T − I, row by row: B = T (B_meas − cal_mag_b).  All zero: no correction
    cal_mag_b: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Magnetometer hard-iron bias, removed before T [T]
    cal_gyro_dC: np.ndarray = field(default_factory=lambda: np.zeros(9))   # Gyro correction C − I, row by row: ω = C ω_meas (C = K⁻¹, scale factor and axes).  All zero: no correction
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
    ctrl_spin: float = 0.0   # Sun-safe spin rate about the array normal [rad/s]
    n_rods: int = 0   # Magnetorquer rods fitted
    rod_axes: np.ndarray = field(default_factory=lambda: np.zeros(18))   # Unit dipole axis of each rod, body axes, rod by rod
    rod_m_max: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Dipole limit of each rod [A·m²]
    wheel_tau_max: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Motor torque limit of each wheel [N·m]
    wheel_h_max: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Momentum limit of each wheel [N·m·s]
    modes_enabled: bool = False   # Run the mode manager, guidance and FDIR; false runs the one control law in `control`
    initial_system_mode: SystemMode = SystemMode.SAFE   # System mode at boot (SAFE at separation; a later phase may start elsewhere)
    initial_adcs_mode: AdcsMode = AdcsMode.DIRECT   # ADCS mode at boot
    array_axis: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Solar-array normal, body axes
    payload_axis: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Imager boresight, body axes
    payload_track_axis: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Imager along-track direction (detector lines across it), body axes, perpendicular to payload_axis
    has_star_tracker: bool = False   # A star tracker is fitted
    star_axis: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Star-tracker boresight, body axes
    star_sun_excl: float = 0.0   # Star-tracker Sun keep-out half-cone [rad]
    star_earth_excl: float = 0.0   # Star-tracker keep-out from the Earth limb [rad]
    payload_sun_excl: float = 0.0   # Imager Sun keep-out half-cone [rad]
    detumble_exit_rate: float = 0.0   # DETUMBLE → SUN_SAFE below this rate [rad/s]
    detumble_exit_time: float = 0.0   # … held for this long [s]
    detumble_entry_rate: float = 0.0   # SUN_SAFE → DETUMBLE above this rate (set above the sun-safe spin) [rad/s]
    soc_safe: float = 0.0   # State of charge below which the spacecraft goes SAFE
    soc_charge: float = 0.0   # Nominal NADIR → SUN_POINT below this state of charge
    soc_resume: float = 0.0   # SUN_POINT → NADIR above this state of charge
    soc_imaging: float = 0.0   # Imaging allowed at or above this state of charge
    bdot_gain: float = 0.0   # Modes: DETUMBLE B-dot gain [A·m²·s/T]
    bdot_m_max: float = 0.0   # Modes: DETUMBLE dipole limit [A·m²]
    ss_gain: float = 0.0   # Modes: SUN_SAFE spin B-dot gain [A·m²·s/T]
    ss_kp: float = 0.0   # Modes: SUN_SAFE precession gain [N·m]
    ss_spin: float = 0.0   # Modes: SUN_SAFE spin rate about the array normal [rad/s]
    ss_m_max: float = 0.0   # Modes: SUN_SAFE dipole limit [A·m²]
    wp_Kp: np.ndarray = field(default_factory=lambda: np.zeros(9))   # Wheel pointing (WHEEL_POINTING law and the mode manager's pointing modes): proportional gain matrix, row by row [N·m/rad]
    wp_Ki: np.ndarray = field(default_factory=lambda: np.zeros(9))   # Wheel pointing: integral gain matrix, row by row [N·m/(rad·s)]
    wp_Kd: np.ndarray = field(default_factory=lambda: np.zeros(9))   # Wheel pointing: derivative (rate) gain matrix, row by row [N·m·s/rad]
    wp_p_limit: float = 0.0   # Wheel pointing: cap on the proportional torque, which limits the commanded slew rate [N·m]
    wp_i_zone: float = 0.0   # Wheel pointing: errors at or above this are not summed (anti-windup) [rad]
    wp_i_max: float = 0.0   # Wheel pointing: cap on the integral torque [N·m]
    wp_tau_sat: float = 0.0   # Wheel pointing: a command above this saturates the wheels; the sum pauses (anti-windup) [N·m]
    wp_dump: float = 0.0   # Wheel pointing: momentum-dump gain [1/s]
    wp_m_max: float = 0.0   # Wheel pointing: momentum-dump dipole limit [A·m²]
    wp_ff_gravity: bool = False   # Wheel pointing: cancel the predicted gravity-gradient torque
    wp_ff_dipole: bool = False   # Wheel pointing: cancel the torque on the estimated residual dipole
    wp_dipole_est: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Wheel pointing: residual dipole measured in ground test, body axes [A·m²]
    cal_kd: float = 0.0   # Modes: calibration-maneuver rate-tracking gain [N·m·s]
    cal_kp: float = 0.0   # Modes: calibration-maneuver attitude-tracking gain [N·m/rad]
    cal_rate: float = 0.0   # Modes: calibration-maneuver rate amplitude [rad/s]
    cal_period: float = 0.0   # Modes: calibration-maneuver base period [s]
    slew_rate: float = 0.0   # Guidance: slew rate limit [rad/s]
    slew_accel: float = 0.0   # Guidance: slew acceleration limit [rad/s²]
    max_off_nadir: float = 0.0   # Guidance: largest off-nadir angle for a ground target [rad]
    imaging_lead: float = 0.0   # Guidance: slew time allowed before an imaging window starts [s]
    fdir_enabled: bool = False   # Run the fault monitors
    fdir_imu_time: float = 0.0   # IMU without data for this long: failed [s]
    fdir_mag_samples: int = 0   # This many identical magnetometer samples in a row: frozen
    fdir_star_time: float = 0.0   # Star tracker without a solution, while predicted clear, for this long: failed [s]
    fdir_wheel_time: float = 0.0   # Wheel momentum off its command for this long: failed [s]
    fdir_wheel_tol: float = 0.0   # Allowed difference between commanded and measured wheel torque [N·m]
    fdir_rate_limit: float = 0.0   # Body-rate limit in wheel pointing modes [rad/s]
    fdir_pointing_limit: float = 0.0   # Pointing-error limit in wheel pointing modes [rad]
    fdir_pointing_time: float = 0.0   # … exceeded for this long [s]
    fdir_rod_tol: float = 0.0   # Allowed difference between commanded and measured rod dipole [A·m²]
    fdir_rod_time: float = 0.0   # Rod dipole off its command for this long: failed [s]
    fdir_mag_norm_tol: float = 0.0   # Allowed fractional difference between measured and model field strength
    fdir_mag_norm_time: float = 0.0   # Field strength off the model for this long: failed [s]
    fdir_star_reset_time: float = 0.0   # Star tracker isolated: hold its power off this long, then watch for solutions (clears a latch-up) [s]
    fdir_drag_time: float = 0.0   # Time constant of the wheel-drag filter reported in telemetry [s]
    nav_kind: NavKind = NavKind.TRUTH   # Navigation: where position and velocity come from
    nav_r0: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Navigation: uploaded position at t = 0, ECI (the launch provider's state vector) [m]
    nav_v0: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Navigation: uploaded velocity at t = 0, ECI [m/s]
    nav_sigma_r0: float = 0.0   # Navigation: 1σ per axis of nav_r0 [m]
    nav_sigma_v0: float = 0.0   # Navigation: 1σ per axis of nav_v0 [m/s]
    nav_sigma_r: float = 0.0   # Navigation: GNSS position noise (white part) assumed by the filter, 1σ per axis [m]
    nav_sigma_b: float = 0.0   # Navigation: GNSS slowly varying position error, 1σ per axis (a filter state) [m]
    nav_tau_b: float = 0.0   # Navigation: time constant of that error [s]
    nav_pdop_ref: float = 0.0   # Navigation: PDOP at which nav_sigma_r and nav_sigma_v hold; a fix's noise is scaled by its PDOP over this
    nav_sigma_v: float = 0.0   # Navigation: GNSS velocity noise assumed by the filter, 1σ per axis [m/s]
    nav_accel_noise: float = 0.0   # Navigation: process noise, unmodelled acceleration (drag, higher harmonics) [m/s²/√Hz]
    nav_gate: float = 0.0   # Navigation: largest NIS (6 dof) a fix may have and be used
    nav_fix_timeout: float = 0.0   # Navigation: no fix used for this long and the solution is reported as propagated [s]
    nav_reset_fixes: int = 0   # Navigation: this many rejected fixes in a row and the filter restarts from the fix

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
            *self.cal_mag_dT,
            *self.cal_mag_b,
            *self.cal_gyro_dC,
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
            self.ctrl_spin,
            self.n_rods,
            *self.rod_axes,
            *self.rod_m_max,
            *self.wheel_tau_max,
            *self.wheel_h_max,
            self.modes_enabled,
            int(self.initial_system_mode),
            int(self.initial_adcs_mode),
            *self.array_axis,
            *self.payload_axis,
            *self.payload_track_axis,
            self.has_star_tracker,
            *self.star_axis,
            self.star_sun_excl,
            self.star_earth_excl,
            self.payload_sun_excl,
            self.detumble_exit_rate,
            self.detumble_exit_time,
            self.detumble_entry_rate,
            self.soc_safe,
            self.soc_charge,
            self.soc_resume,
            self.soc_imaging,
            self.bdot_gain,
            self.bdot_m_max,
            self.ss_gain,
            self.ss_kp,
            self.ss_spin,
            self.ss_m_max,
            *self.wp_Kp,
            *self.wp_Ki,
            *self.wp_Kd,
            self.wp_p_limit,
            self.wp_i_zone,
            self.wp_i_max,
            self.wp_tau_sat,
            self.wp_dump,
            self.wp_m_max,
            self.wp_ff_gravity,
            self.wp_ff_dipole,
            *self.wp_dipole_est,
            self.cal_kd,
            self.cal_kp,
            self.cal_rate,
            self.cal_period,
            self.slew_rate,
            self.slew_accel,
            self.max_off_nadir,
            self.imaging_lead,
            self.fdir_enabled,
            self.fdir_imu_time,
            self.fdir_mag_samples,
            self.fdir_star_time,
            self.fdir_wheel_time,
            self.fdir_wheel_tol,
            self.fdir_rate_limit,
            self.fdir_pointing_limit,
            self.fdir_pointing_time,
            self.fdir_rod_tol,
            self.fdir_rod_time,
            self.fdir_mag_norm_tol,
            self.fdir_mag_norm_time,
            self.fdir_star_reset_time,
            self.fdir_drag_time,
            int(self.nav_kind),
            *self.nav_r0,
            *self.nav_v0,
            self.nav_sigma_r0,
            self.nav_sigma_v0,
            self.nav_sigma_r,
            self.nav_sigma_b,
            self.nav_tau_b,
            self.nav_pdop_ref,
            self.nav_sigma_v,
            self.nav_accel_noise,
            self.nav_gate,
            self.nav_fix_timeout,
            self.nav_reset_fixes,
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
            cal_mag_dT=np.array(v[53:62]),
            cal_mag_b=np.array(v[62:65]),
            cal_gyro_dC=np.array(v[65:74]),
            field_model=FieldModelKind(v[74]),
            igrf_nmax=v[75],
            igrf_g=np.array(v[76:272]),
            igrf_h=np.array(v[272:468]),
            control=ControlLawKind(v[468]),
            ctrl_kp=v[469],
            ctrl_kd=v[470],
            ctrl_gain=v[471],
            ctrl_m_max=v[472],
            ctrl_rate=v[473],
            ctrl_period=v[474],
            ctrl_spin=v[475],
            n_rods=v[476],
            rod_axes=np.array(v[477:495]),
            rod_m_max=np.array(v[495:501]),
            wheel_tau_max=np.array(v[501:507]),
            wheel_h_max=np.array(v[507:513]),
            modes_enabled=v[513],
            initial_system_mode=SystemMode(v[514]),
            initial_adcs_mode=AdcsMode(v[515]),
            array_axis=np.array(v[516:519]),
            payload_axis=np.array(v[519:522]),
            payload_track_axis=np.array(v[522:525]),
            has_star_tracker=v[525],
            star_axis=np.array(v[526:529]),
            star_sun_excl=v[529],
            star_earth_excl=v[530],
            payload_sun_excl=v[531],
            detumble_exit_rate=v[532],
            detumble_exit_time=v[533],
            detumble_entry_rate=v[534],
            soc_safe=v[535],
            soc_charge=v[536],
            soc_resume=v[537],
            soc_imaging=v[538],
            bdot_gain=v[539],
            bdot_m_max=v[540],
            ss_gain=v[541],
            ss_kp=v[542],
            ss_spin=v[543],
            ss_m_max=v[544],
            wp_Kp=np.array(v[545:554]),
            wp_Ki=np.array(v[554:563]),
            wp_Kd=np.array(v[563:572]),
            wp_p_limit=v[572],
            wp_i_zone=v[573],
            wp_i_max=v[574],
            wp_tau_sat=v[575],
            wp_dump=v[576],
            wp_m_max=v[577],
            wp_ff_gravity=v[578],
            wp_ff_dipole=v[579],
            wp_dipole_est=np.array(v[580:583]),
            cal_kd=v[583],
            cal_kp=v[584],
            cal_rate=v[585],
            cal_period=v[586],
            slew_rate=v[587],
            slew_accel=v[588],
            max_off_nadir=v[589],
            imaging_lead=v[590],
            fdir_enabled=v[591],
            fdir_imu_time=v[592],
            fdir_mag_samples=v[593],
            fdir_star_time=v[594],
            fdir_wheel_time=v[595],
            fdir_wheel_tol=v[596],
            fdir_rate_limit=v[597],
            fdir_pointing_limit=v[598],
            fdir_pointing_time=v[599],
            fdir_rod_tol=v[600],
            fdir_rod_time=v[601],
            fdir_mag_norm_tol=v[602],
            fdir_mag_norm_time=v[603],
            fdir_star_reset_time=v[604],
            fdir_drag_time=v[605],
            nav_kind=NavKind(v[606]),
            nav_r0=np.array(v[607:610]),
            nav_v0=np.array(v[610:613]),
            nav_sigma_r0=v[613],
            nav_sigma_v0=v[614],
            nav_sigma_r=v[615],
            nav_sigma_b=v[616],
            nav_tau_b=v[617],
            nav_pdop_ref=v[618],
            nav_sigma_v=v[619],
            nav_accel_noise=v[620],
            nav_gate=v[621],
            nav_fix_timeout=v[622],
            nav_reset_fixes=v[623],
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


_SENSORFRAME = struct.Struct('<d??dddddd??ddd??ddd??dddd??dddBdddddd?ddddddd??dddddddBddddddddddddddddd')


@dataclass
class SensorFrame:
    """Everything the flight computer reads in one step: the latest sample from each sensor, wheel tachometers, navigation."""
    MSG_ID: ClassVar[int] = 1
    WIRE_SIZE: ClassVar[int] = 471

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
    css_valid: bool = False   # Coarse sun sensors see the Sun (false in eclipse)
    css_fresh: bool = False   # A new coarse-sun-sensor sample arrived since the last step
    css_s: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Unit vector to the Sun from the coarse sun sensors, body axes
    n_wheels: int = 0   # Wheels fitted; only the first n_wheels entries of wheel_h are meaningful
    wheel_h: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Momentum of each wheel from its tachometer [N·m·s]
    rod_valid: bool = False   # Rod current-sense readings usable
    rod_m_meas: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Dipole of each rod along its axis, from its driver's current sense (last step's output) [A·m²]
    eps_soc: float = 0.0   # Battery state of charge, 0 to 1, from the power system
    gnss_valid: bool = False   # GNSS receiver has a fix
    gnss_fresh: bool = False   # A new fix arrived since the last step
    gnss_t: float = 0.0   # Fix epoch, GNSS time since the epoch: earlier than t by the receiver's latency [s]
    gnss_r: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Antenna position at the fix epoch, Earth-fixed (ECEF) [m]
    gnss_v: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Antenna velocity at the fix epoch, Earth-fixed (relative to the rotating Earth) [m/s]
    gnss_sats: int = 0   # Satellites used in the fix
    gnss_pdop: float = 0.0   # Position dilution of precision of the fix: the noise grows in proportion
    sim_truth_q: np.ndarray = field(default_factory=lambda: np.zeros(4))   # SIMULATION ONLY: true attitude.  Lets 'perfect knowledge' and per-sensor feedback switches run behind this interface; flight builds never read it
    sim_truth_omega: np.ndarray = field(default_factory=lambda: np.zeros(3))   # SIMULATION ONLY: true body rate [rad/s]
    sim_truth_B: np.ndarray = field(default_factory=lambda: np.zeros(3))   # SIMULATION ONLY: true field, body axes [T]
    sim_truth_r: np.ndarray = field(default_factory=lambda: np.zeros(3))   # SIMULATION ONLY: true position, ECI.  Read only with nav_kind TRUTH [m]
    sim_truth_v: np.ndarray = field(default_factory=lambda: np.zeros(3))   # SIMULATION ONLY: true velocity, ECI [m/s]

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
            self.css_valid,
            self.css_fresh,
            *self.css_s,
            self.n_wheels,
            *self.wheel_h,
            self.rod_valid,
            *self.rod_m_meas,
            self.eps_soc,
            self.gnss_valid,
            self.gnss_fresh,
            self.gnss_t,
            *self.gnss_r,
            *self.gnss_v,
            self.gnss_sats,
            self.gnss_pdop,
            *self.sim_truth_q,
            *self.sim_truth_omega,
            *self.sim_truth_B,
            *self.sim_truth_r,
            *self.sim_truth_v,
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
            css_valid=v[25],
            css_fresh=v[26],
            css_s=np.array(v[27:30]),
            n_wheels=v[30],
            wheel_h=np.array(v[31:37]),
            rod_valid=v[37],
            rod_m_meas=np.array(v[38:44]),
            eps_soc=v[44],
            gnss_valid=v[45],
            gnss_fresh=v[46],
            gnss_t=v[47],
            gnss_r=np.array(v[48:51]),
            gnss_v=np.array(v[51:54]),
            gnss_sats=v[54],
            gnss_pdop=v[55],
            sim_truth_q=np.array(v[56:60]),
            sim_truth_omega=np.array(v[60:63]),
            sim_truth_B=np.array(v[63:66]),
            sim_truth_r=np.array(v[66:69]),
            sim_truth_v=np.array(v[69:72]),
        )


_GROUNDCOMMAND = struct.Struct('<dddd??BBdBBdddd')


@dataclass
class GroundCommand:
    """The uplink: the radio's contact state, and at most one command per step.  In direct runs (no mode manager) q_target is the attitude to hold."""
    MSG_ID: ClassVar[int] = 2
    WIRE_SIZE: ClassVar[int] = 78

    q_target: np.ndarray = field(default_factory=lambda: np.zeros(4))   # Direct runs: target attitude, body to ECI, [x y z w]
    in_contact: bool = False   # The receiver has lock on a ground station
    has_command: bool = False   # This step carries a command
    cmd_seq: int = 0   # Command sequence number, echoed in the acknowledgement
    opcode: Opcode = Opcode.NONE   # Command type
    exec_time: float = 0.0   # When to execute, flight time; 0 = on receipt [s]
    system_mode: SystemMode = SystemMode.SAFE   # SET_SYSTEM_MODE argument
    adcs_mode: AdcsMode = AdcsMode.DIRECT   # SET_ADCS_MODE argument
    arg: np.ndarray = field(default_factory=lambda: np.zeros(4))   # Arguments, see Opcode [per opcode]

    def pack(self) -> bytes:
        return _GROUNDCOMMAND.pack(
            *self.q_target,
            self.in_contact,
            self.has_command,
            self.cmd_seq,
            int(self.opcode),
            self.exec_time,
            int(self.system_mode),
            int(self.adcs_mode),
            *self.arg,
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'GroundCommand':
        v = _GROUNDCOMMAND.unpack(data)
        return cls(
            q_target=np.array(v[0:4]),
            in_contact=v[4],
            has_command=v[5],
            cmd_seq=v[6],
            opcode=Opcode(v[7]),
            exec_time=v[8],
            system_mode=SystemMode(v[9]),
            adcs_mode=AdcsMode(v[10]),
            arg=np.array(v[11:15]),
        )


_ACTUATORCOMMAND = struct.Struct('<dddddddddddddddddd??????????????????')


@dataclass
class ActuatorCommand:
    """What the flight software asks of the actuators this step: the body-axis requests of the control law, and their allocation to each rod and wheel.  Hardware models apply only their physical limits."""
    MSG_ID: ClassVar[int] = 3
    WIRE_SIZE: ClassVar[int] = 162

    dipole: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Magnetic dipole requested from the magnetorquers [A·m²]
    wheel_torque: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Torque on the bus requested from the reaction wheels [N·m]
    rod_dipole: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Dipole commanded from each rod along its axis (allocation of `dipole`) [A·m²]
    wheel_motor_torque: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Motor torque commanded on each wheel's rotor; the bus feels the opposite (allocation of `wheel_torque`) [N·m]
    payload_on: bool = False   # Payload power switch
    unit_power_off: np.ndarray = field(default_factory=lambda: np.zeros(17, dtype=bool))   # Power switch opened by FDIR, indexed by Unit (star tracker during a reset, isolated rods)

    def pack(self) -> bytes:
        return _ACTUATORCOMMAND.pack(
            *self.dipole,
            *self.wheel_torque,
            *self.rod_dipole,
            *self.wheel_motor_torque,
            self.payload_on,
            *self.unit_power_off,
        )

    @classmethod
    def unpack(cls, data: bytes) -> 'ActuatorCommand':
        v = _ACTUATORCOMMAND.unpack(data)
        return cls(
            dipole=np.array(v[0:3]),
            wheel_torque=np.array(v[3:6]),
            rod_dipole=np.array(v[6:12]),
            wheel_motor_torque=np.array(v[12:18]),
            payload_on=v[18],
            unit_power_off=np.array(v[19:36], dtype=bool),
        )


_TELEMETRY = struct.Struct('<ddddddddddBBBddd?ddddddddddddddddddddddBBBdddddddddddddddd??????????????????ddddddddddddBddddddddBBBBBBBBBBBBBBBB')


@dataclass
class Telemetry:
    """What the flight software believes, and where each belief came from."""
    MSG_ID: ClassVar[int] = 4
    WIRE_SIZE: ClassVar[int] = 610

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
    system_mode: SystemMode = SystemMode.SAFE   # System mode
    adcs_mode: AdcsMode = AdcsMode.DIRECT   # ADCS mode
    q_ref: np.ndarray = field(default_factory=lambda: np.zeros(4))   # Guidance reference attitude, body to ECI, [x y z w]
    omega_ref: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Guidance reference rate, reference axes (body axes once the reference is tracked) [rad/s]
    pointing_error: float = 0.0   # Angle between the estimated attitude and the reference [rad]
    tau_int: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Wheel pointing: integral torque this step, body axes (zero for other laws) [N·m]
    tau_ff: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Wheel pointing: disturbance feedforward torque this step, body axes [N·m]
    star_sun_margin: float = 0.0   # Predicted Sun angle from the star-tracker boresight minus its keep-out [rad]
    star_earth_margin: float = 0.0   # Predicted Earth-limb angle from the star-tracker boresight minus its keep-out [rad]
    payload_on: bool = False   # Payload powered
    unit_failed: np.ndarray = field(default_factory=lambda: np.zeros(17, dtype=bool))   # Unit isolated by FDIR, indexed by Unit
    wheel_drag: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Torque each wheel fails to deliver, against its spin, low-pass filtered: bearing drag for trending [N·m]
    r_est: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Navigation: estimated position, ECI [m]
    v_est: np.ndarray = field(default_factory=lambda: np.zeros(3))   # Navigation: estimated velocity, ECI [m/s]
    nav_source: KnowledgeSource = KnowledgeSource.TRUTH   # Source of r_est and v_est
    nav_sigma: np.ndarray = field(default_factory=lambda: np.zeros(6))   # Navigation: 1σ of [position (3), velocity (3)] from the filter covariance, ECI axes [m, m/s]
    nav_nis: float = 0.0   # Navigation: NIS of this step's fix (6 dof; 0 if none)
    nav_fix_age: float = 0.0   # Navigation: time since the last fix the filter used [s]
    nav_rejected: int = 0   # Navigation: fixes rejected in a row, saturating at 255
    cmd_last_seq: int = 0   # Sequence number of the last command handled
    cmd_last_status: CommandStatus = CommandStatus.NONE   # What happened to it
    queue_depth: int = 0   # Commands waiting in the onboard queue
    event_kind: np.ndarray = field(default_factory=lambda: np.zeros(4, dtype=int))   # Events this step
    event_arg: np.ndarray = field(default_factory=lambda: np.zeros(4, dtype=int))   # Event argument (see FswEvent)
    event_detail: np.ndarray = field(default_factory=lambda: np.zeros(4, dtype=int))   # Event detail (see FswEvent)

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
            int(self.system_mode),
            int(self.adcs_mode),
            *self.q_ref,
            *self.omega_ref,
            self.pointing_error,
            *self.tau_int,
            *self.tau_ff,
            self.star_sun_margin,
            self.star_earth_margin,
            self.payload_on,
            *self.unit_failed,
            *self.wheel_drag,
            *self.r_est,
            *self.v_est,
            int(self.nav_source),
            *self.nav_sigma,
            self.nav_nis,
            self.nav_fix_age,
            self.nav_rejected,
            self.cmd_last_seq,
            int(self.cmd_last_status),
            self.queue_depth,
            *self.event_kind,
            *self.event_arg,
            *self.event_detail,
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
            system_mode=SystemMode(v[40]),
            adcs_mode=AdcsMode(v[41]),
            q_ref=np.array(v[42:46]),
            omega_ref=np.array(v[46:49]),
            pointing_error=v[49],
            tau_int=np.array(v[50:53]),
            tau_ff=np.array(v[53:56]),
            star_sun_margin=v[56],
            star_earth_margin=v[57],
            payload_on=v[58],
            unit_failed=np.array(v[59:76], dtype=bool),
            wheel_drag=np.array(v[76:82]),
            r_est=np.array(v[82:85]),
            v_est=np.array(v[85:88]),
            nav_source=KnowledgeSource(v[88]),
            nav_sigma=np.array(v[89:95]),
            nav_nis=v[95],
            nav_fix_age=v[96],
            nav_rejected=v[97],
            cmd_last_seq=v[98],
            cmd_last_status=CommandStatus(v[99]),
            queue_depth=v[100],
            event_kind=np.array(v[101:105], dtype=int),
            event_arg=np.array(v[105:109], dtype=int),
            event_detail=np.array(v[109:113], dtype=int),
        )
