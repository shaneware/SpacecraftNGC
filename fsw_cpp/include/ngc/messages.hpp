// GENERATED from spacecraft_ngc/fsw/messages.toml by spacecraft_ngc/fsw/generate.py. Do not edit.
// Flight-software messages.  Schema and wire format: spacecraft_ngc/fsw/messages.toml.
#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace ngc {

static_assert(std::endian::native == std::endian::little,
              "the wire format is little-endian; add byte swapping for this target");

constexpr std::size_t MAX_WHEELS = 6;  // Most reaction wheels the interface can carry
constexpr std::size_t WHEEL_AXES = 18;  // 3 × MAX_WHEELS: one spin axis (x y z) per wheel
constexpr std::size_t IGRF_NMAX = 13;  // Highest degree of the onboard geomagnetic model
constexpr std::size_t IGRF_COEFFS = 196;  // (IGRF_NMAX + 1)²: one slot per (n, m), index n·(IGRF_NMAX + 1) + m
constexpr std::size_t MAX_RODS = 6;  // Most magnetorquer rods the interface can carry
constexpr std::size_t ROD_AXES = 18;  // 3 × MAX_RODS: one dipole axis (x y z) per rod
constexpr std::size_t UNITS = 17;  // Units the flight software tracks the health of: one per value of Unit
constexpr std::size_t EVENTS = 4;  // Event slots in one Telemetry message
constexpr std::size_t COMMAND_QUEUE = 16;  // Time-tagged commands the flight software can hold

// Where an estimated quantity came from
enum class KnowledgeSource : std::uint8_t {
    TRUTH = 0,  // truth
    TRUTH_NO_GYRO = 1,  // truth (no gyro)
    TRUTH_NO_MAGNETOMETER = 2,  // truth (no magnetometer)
    INITIALIZED_FROM_TRUTH = 3,  // initialized from truth
    GYRO = 4,  // gyro
    MAGNETOMETER = 5,  // magnetometer
    STAR_TRACKER = 6,  // star tracker
    TRIAD = 7,  // TRIAD
    QUEST = 8,  // QUEST
    DEAD_RECKONING = 9,  // dead reckoning
    GYRO_BIAS_REMOVED = 10,  // gyro, estimated bias removed
    MEKF_STAR = 11,  // MEKF: star tracker update
    MEKF_SUN = 12,  // MEKF: sun sensor update
    MEKF_MAG = 13,  // MEKF: magnetometer only
    MEKF_GYRO = 14,  // MEKF: gyro propagation only
    MODEL_FIELD = 15,  // onboard field model at the estimated attitude
    NAV_PRIOR = 16,  // navigation: the uploaded state vector, no GNSS fix yet
    NAV_GNSS = 17,  // navigation: filter on recent GNSS fixes
    NAV_PROPAGATED = 18,  // navigation: propagated, no recent GNSS fix
};

// Which estimator the flight software runs
enum class EstimatorKind : std::uint8_t {
    PERFECT = 0,  // perfect knowledge (simulation truth)
    RATE_FROM_GYRO = 1,  // sensor feedback, rate from gyro
    MEKF = 2,  // MEKF: attitude and gyro bias
};

// Where the flight software's position and velocity come from
enum class NavKind : std::uint8_t {
    TRUTH = 0,  // simulation truth (the orbit handed over, as before Phase 7)
    GNSS_EKF = 1,  // an extended Kalman filter on GNSS fixes, propagated with gravity and J2 between fixes
};

// How rate-from-gyro turns the Sun and field vectors into an attitude
enum class VectorMethod : std::uint8_t {
    QUEST = 0,  // QUEST
    TRIAD = 1,  // TRIAD
};

// The onboard geomagnetic model the estimators use as a reference
enum class FieldModelKind : std::uint8_t {
    IGRF = 0,  // IGRF from the uplinked coefficients
    FIXED_DIPOLE = 1,  // tilted dipole fixed in ECI (legacy)
};

// Which control law the flight software runs
enum class ControlLawKind : std::uint8_t {
    FREE_TUMBLE = 0,  // no control
    BDOT = 1,  // B-dot detumbling
    RATE_DAMPING = 2,  // gyro rate damping
    PD_MAGNETIC = 3,  // PD pointing, magnetorquers
    PD_WHEELS = 4,  // PD pointing, reaction wheels, magnetic momentum dumping
    CAL_MANEUVER = 5,  // calibration maneuver, reaction wheels
    SUN_SAFE = 6,  // sun-safe spin, magnetorquers only
    WHEEL_POINTING = 7,  // gain-matrix pointing, reaction wheels (PID or LQR gains designed on the ground: wp_*)
};

// Spacecraft-level mode: which ADCS modes are allowed and whether the payload may be powered
enum class SystemMode : std::uint8_t {
    SAFE = 0,  // safe
    COMMISSIONING = 1,  // commissioning
    NOMINAL = 2,  // nominal
};

// What the attitude control system is doing
enum class AdcsMode : std::uint8_t {
    DIRECT = 0,  // direct: one control law, no mode manager
    DETUMBLE = 1,  // detumble
    SUN_SAFE = 2,  // sun-safe
    SUN_POINT = 3,  // sun-point
    NADIR = 4,  // nadir
    TARGET = 5,  // ground target
    CALIBRATION = 6,  // calibration maneuver
    INERTIAL = 7,  // inertial hold
};

// Ground command type.  Arguments travel in GroundCommand: exec_time, system_mode, adcs_mode and arg[4]
enum class Opcode : std::uint8_t {
    NONE = 0,  // no command
    SET_SYSTEM_MODE = 1,  // set the system mode (system_mode)
    SET_ADCS_MODE = 2,  // set the ADCS mode (adcs_mode)
    IMAGE_TARGET = 3,  // image a ground target: arg = latitude (°), longitude (°), altitude (m), imaging duration (s)
    START_CALIBRATION = 4,  // run the calibration maneuver: arg[0] = duration (s)
    SET_INERTIAL_TARGET = 5,  // hold an inertial attitude: arg = quaternion, body to ECI, [x y z w]
    CLEAR_FAULTS = 6,  // clear every latched fault and return isolated units to use
};

// What the flight software did with a command
enum class CommandStatus : std::uint8_t {
    NONE = 0,  // none yet
    ACCEPTED = 1,  // accepted into the queue
    EXECUTED = 2,  // executed
    REJECTED_QUEUE_FULL = 3,  // rejected: queue full
    REJECTED_IN_PAST = 4,  // rejected: execution time already passed
    REJECTED_BAD_ARGUMENT = 5,  // rejected: argument out of range
    SKIPPED_NOT_ALLOWED = 6,  // skipped: not allowed in this mode
    SKIPPED_LOW_POWER = 7,  // skipped: battery too low
    SKIPPED_NO_STAR_TRACKER = 8,  // skipped: star tracker not available
    SKIPPED_OUT_OF_REACH = 9,  // skipped: target beyond the off-nadir limit
    SKIPPED_KEEP_OUT = 10,  // skipped: attitude would violate a keep-out constraint
};

// Sensors and actuators whose health the flight software tracks; index into Telemetry.unit_failed
enum class Unit : std::uint8_t {
    IMU = 0,  // IMU
    MAGNETOMETER = 1,  // magnetometer
    STAR_TRACKER = 2,  // star tracker
    CSS = 3,  // coarse sun sensors
    SUN_SENSOR = 4,  // fine sun sensor
    WHEEL_1 = 5,  // wheel 1
    WHEEL_2 = 6,  // wheel 2
    WHEEL_3 = 7,  // wheel 3
    WHEEL_4 = 8,  // wheel 4
    WHEEL_5 = 9,  // wheel 5
    WHEEL_6 = 10,  // wheel 6
    ROD_1 = 11,  // magnetorquer rod 1
    ROD_2 = 12,  // magnetorquer rod 2
    ROD_3 = 13,  // magnetorquer rod 3
    ROD_4 = 14,  // magnetorquer rod 4
    ROD_5 = 15,  // magnetorquer rod 5
    ROD_6 = 16,  // magnetorquer rod 6
};

// Fault-detection monitors
enum class Monitor : std::uint8_t {
    IMU_NO_DATA = 0,  // IMU gives no data
    MAG_FROZEN = 1,  // magnetometer output frozen
    STAR_NO_SOLUTION = 2,  // star tracker has no solution while predicted clear
    WHEEL_MISMATCH = 3,  // wheel momentum does not follow the motor command
    RATE_LIMIT = 4,  // body rate above the pointing-mode limit
    POINTING_ERROR = 5,  // pointing error above the limit
    LOW_POWER = 6,  // battery below the safe threshold
    ROD_MISMATCH = 7,  // rod dipole does not follow its command
    MAG_FIELD_NORM = 8,  // measured field strength disagrees with the onboard model
};

// Why a mode changed
enum class Reason : std::uint8_t {
    NONE = 0,  // -
    BOOT = 1,  // boot
    RATE_LOW = 2,  // rate below the detumble exit threshold
    RATE_HIGH = 3,  // rate above the detumble entry threshold
    GROUND_COMMAND = 4,  // ground command
    FAULT = 5,  // fault
    LOW_POWER = 6,  // battery low
    POWER_RECOVERED = 7,  // battery recovered
    IMAGING_START = 8,  // imaging window
    IMAGING_END = 9,  // imaging window ended
    CALIBRATION_END = 10,  // calibration maneuver ended
    NOT_SUPPORTED = 11,  // required units unavailable
};

// Events reported in Telemetry: kind, then arg and detail as noted
enum class FswEvent : std::uint8_t {
    NONE = 0,  // none
    SYSTEM_MODE = 1,  // system mode changed: arg = SystemMode, detail = Reason
    ADCS_MODE = 2,  // ADCS mode changed: arg = AdcsMode, detail = Reason
    COMMAND = 3,  // command handled: arg = cmd_seq, detail = CommandStatus
    FAULT = 4,  // fault detected: arg = Monitor, detail = Unit
    FAULTS_CLEARED = 5,  // faults cleared by ground command
    PAYLOAD = 6,  // payload power switched: arg = 1 on, 0 off
    UNIT_RESET = 7,  // unit power-cycled by FDIR: arg = Unit
    UNIT_RECOVERED = 8,  // unit returned to use after its power cycle: arg = Unit
    NAV_SOURCE = 9,  // navigation source changed: arg = KnowledgeSource
    NAV_FIX_REJECTED = 10,  // a GNSS fix failed the innovation gate (first of a run of rejections): arg = rejections so far, saturating at 255
    NAV_RESET = 11,  // navigation restarted from the GNSS fix after nav_reset_fixes rejections in a row
};

// Result of loading a flight parameter table
enum class InitStatus : std::uint8_t {
    OK = 0,  // accepted
    BAD_PERIOD = 1,  // control period not positive
    BAD_ENUM = 2,  // an enum byte outside its range
    TOO_MANY_WHEELS = 3,  // more wheels than MAX_WHEELS
    BAD_IGRF_DEGREE = 4,  // IGRF degree outside 1 to IGRF_NMAX
    TOO_MANY_RODS = 5,  // more rods than MAX_RODS
    BAD_LIMIT = 6,  // a limit, gain or threshold not positive where it must be
    BAD_MODE = 7,  // the initial ADCS mode is not allowed in the initial system mode
    BAD_CALIBRATION = 8,  // a sensor correction is not finite, or would make a sensor singular
};

namespace wire {
template <typename T>
inline void put(std::uint8_t*& p, const T& v) { std::memcpy(p, &v, sizeof(T)); p += sizeof(T); }
template <typename T>
inline void get(const std::uint8_t*& p, T& v) { std::memcpy(&v, p, sizeof(T)); p += sizeof(T); }
inline void put(std::uint8_t*& p, bool v) { *p++ = v ? 1 : 0; }
inline void get(const std::uint8_t*& p, bool& v) { v = *p++ != 0; }
}  // namespace wire

// The flight parameter table, sent once before the first step.  The flight software reads its whole configuration from it: estimator, filter tuning, onboard field model, control law and gains.
struct FswParams {
    static constexpr std::uint16_t kMsgId = 5;
    static constexpr std::size_t kWireSize = 4824;
    double dt{};  // Control period: time between steps [s]
    double epoch_jd{};  // Julian date at t = 0: sets the onboard Sun ephemeris and Earth's rotation angle [day]
    std::array<double, 9> inertia{};  // Spacecraft inertia, body axes, row by row [kg·m²]
    std::uint8_t n_wheels{};  // Wheels fitted
    std::array<double, WHEEL_AXES> wheel_axes{};  // Unit spin axis of each wheel, body axes, wheel by wheel
    EstimatorKind estimator{};  // Estimator to run
    bool use_gyro{};  // Rate from gyro: rate feedback from the gyro (else truth)
    bool use_magnetometer{};  // Rate from gyro: field feedback from the magnetometer (else truth)
    bool use_star_tracker{};  // Rate from gyro: attitude from the star tracker
    bool use_vector_method{};  // Rate from gyro: attitude from the Sun and field vectors
    VectorMethod vector_method{};  // Rate from gyro: vector attitude method
    bool mekf_use_star{};  // MEKF: update from the star tracker (false also when none is fitted)
    bool mekf_use_sun{};  // MEKF: update from the sun sensor
    bool mekf_use_mag{};  // MEKF: update from the magnetometer
    double mekf_sigma_v{};  // MEKF: gyro rate-noise density [rad/√s]
    double mekf_sigma_u{};  // MEKF: gyro bias random-walk density [rad/s/√s]
    double mekf_bias_var0{};  // MEKF: initial bias variance per axis [rad²/s²]
    std::array<double, 9> mekf_R_star{};  // MEKF: star-tracker attitude noise covariance, body axes, row by row [rad²]
    double mekf_sun_sigma{};  // MEKF: sun-sensor direction error, 1σ [rad]
    double mekf_mag_sigma{};  // MEKF: magnetometer direction error per axis, 1σ [rad]
    std::array<double, 9> cal_mag_dT{};  // Magnetometer correction T − I, row by row: B = T (B_meas − cal_mag_b).  All zero: no correction
    std::array<double, 3> cal_mag_b{};  // Magnetometer hard-iron bias, removed before T [T]
    std::array<double, 9> cal_gyro_dC{};  // Gyro correction C − I, row by row: ω = C ω_meas (C = K⁻¹, scale factor and axes).  All zero: no correction
    FieldModelKind field_model{};  // Onboard reference field model
    std::uint8_t igrf_nmax{};  // Degree of the onboard IGRF (at most IGRF_NMAX)
    std::array<double, IGRF_COEFFS> igrf_g{};  // Schmidt semi-normalized g(n, m) at the epoch [nT]
    std::array<double, IGRF_COEFFS> igrf_h{};  // Schmidt semi-normalized h(n, m) at the epoch [nT]
    ControlLawKind control{};  // Control law to run
    double ctrl_kp{};  // Proportional gain (PD laws) [N·m]
    double ctrl_kd{};  // Derivative gain (PD laws, calibration maneuver) [N·m·s]
    double ctrl_gain{};  // B-dot k (A·m²·s/T), rate-damping k (N·m·s) or momentum-dump k (1/s) [law-specific]
    double ctrl_m_max{};  // Dipole limit [A·m²]
    double ctrl_rate{};  // Wheel PD slew-rate limit, or calibration-maneuver rate amplitude [rad/s]
    double ctrl_period{};  // Calibration-maneuver base period [s]
    double ctrl_spin{};  // Sun-safe spin rate about the array normal [rad/s]
    std::uint8_t n_rods{};  // Magnetorquer rods fitted
    std::array<double, ROD_AXES> rod_axes{};  // Unit dipole axis of each rod, body axes, rod by rod
    std::array<double, MAX_RODS> rod_m_max{};  // Dipole limit of each rod [A·m²]
    std::array<double, MAX_WHEELS> wheel_tau_max{};  // Motor torque limit of each wheel [N·m]
    std::array<double, MAX_WHEELS> wheel_h_max{};  // Momentum limit of each wheel [N·m·s]
    bool modes_enabled{};  // Run the mode manager, guidance and FDIR; false runs the one control law in `control`
    SystemMode initial_system_mode{};  // System mode at boot (SAFE at separation; a later phase may start elsewhere)
    AdcsMode initial_adcs_mode{};  // ADCS mode at boot
    std::array<double, 3> array_axis{};  // Solar-array normal, body axes
    std::array<double, 3> payload_axis{};  // Imager boresight, body axes
    std::array<double, 3> payload_track_axis{};  // Imager along-track direction (detector lines across it), body axes, perpendicular to payload_axis
    bool has_star_tracker{};  // A star tracker is fitted
    std::array<double, 3> star_axis{};  // Star-tracker boresight, body axes
    double star_sun_excl{};  // Star-tracker Sun keep-out half-cone [rad]
    double star_earth_excl{};  // Star-tracker keep-out from the Earth limb [rad]
    double payload_sun_excl{};  // Imager Sun keep-out half-cone [rad]
    double detumble_exit_rate{};  // DETUMBLE → SUN_SAFE below this rate [rad/s]
    double detumble_exit_time{};  // … held for this long [s]
    double detumble_entry_rate{};  // SUN_SAFE → DETUMBLE above this rate (set above the sun-safe spin) [rad/s]
    double soc_safe{};  // State of charge below which the spacecraft goes SAFE
    double soc_charge{};  // Nominal NADIR → SUN_POINT below this state of charge
    double soc_resume{};  // SUN_POINT → NADIR above this state of charge
    double soc_imaging{};  // Imaging allowed at or above this state of charge
    double bdot_gain{};  // Modes: DETUMBLE B-dot gain [A·m²·s/T]
    double bdot_m_max{};  // Modes: DETUMBLE dipole limit [A·m²]
    double ss_gain{};  // Modes: SUN_SAFE spin B-dot gain [A·m²·s/T]
    double ss_kp{};  // Modes: SUN_SAFE precession gain [N·m]
    double ss_spin{};  // Modes: SUN_SAFE spin rate about the array normal [rad/s]
    double ss_m_max{};  // Modes: SUN_SAFE dipole limit [A·m²]
    std::array<double, 9> wp_Kp{};  // Wheel pointing (WHEEL_POINTING law and the mode manager's pointing modes): proportional gain matrix, row by row [N·m/rad]
    std::array<double, 9> wp_Ki{};  // Wheel pointing: integral gain matrix, row by row [N·m/(rad·s)]
    std::array<double, 9> wp_Kd{};  // Wheel pointing: derivative (rate) gain matrix, row by row [N·m·s/rad]
    double wp_p_limit{};  // Wheel pointing: cap on the proportional torque, which limits the commanded slew rate [N·m]
    double wp_i_zone{};  // Wheel pointing: errors at or above this are not summed (anti-windup) [rad]
    double wp_i_max{};  // Wheel pointing: cap on the integral torque [N·m]
    double wp_tau_sat{};  // Wheel pointing: a command above this saturates the wheels; the sum pauses (anti-windup) [N·m]
    double wp_dump{};  // Wheel pointing: momentum-dump gain [1/s]
    double wp_m_max{};  // Wheel pointing: momentum-dump dipole limit [A·m²]
    bool wp_ff_gravity{};  // Wheel pointing: cancel the predicted gravity-gradient torque
    bool wp_ff_dipole{};  // Wheel pointing: cancel the torque on the estimated residual dipole
    std::array<double, 3> wp_dipole_est{};  // Wheel pointing: residual dipole measured in ground test, body axes [A·m²]
    double cal_kd{};  // Modes: calibration-maneuver rate-tracking gain [N·m·s]
    double cal_kp{};  // Modes: calibration-maneuver attitude-tracking gain [N·m/rad]
    double cal_rate{};  // Modes: calibration-maneuver rate amplitude [rad/s]
    double cal_period{};  // Modes: calibration-maneuver base period [s]
    double slew_rate{};  // Guidance: slew rate limit [rad/s]
    double slew_accel{};  // Guidance: slew acceleration limit [rad/s²]
    double max_off_nadir{};  // Guidance: largest off-nadir angle for a ground target [rad]
    double imaging_lead{};  // Guidance: slew time allowed before an imaging window starts [s]
    bool fdir_enabled{};  // Run the fault monitors
    double fdir_imu_time{};  // IMU without data for this long: failed [s]
    std::uint8_t fdir_mag_samples{};  // This many identical magnetometer samples in a row: frozen
    double fdir_star_time{};  // Star tracker without a solution, while predicted clear, for this long: failed [s]
    double fdir_wheel_time{};  // Wheel momentum off its command for this long: failed [s]
    double fdir_wheel_tol{};  // Allowed difference between commanded and measured wheel torque [N·m]
    double fdir_rate_limit{};  // Body-rate limit in wheel pointing modes [rad/s]
    double fdir_pointing_limit{};  // Pointing-error limit in wheel pointing modes [rad]
    double fdir_pointing_time{};  // … exceeded for this long [s]
    double fdir_rod_tol{};  // Allowed difference between commanded and measured rod dipole [A·m²]
    double fdir_rod_time{};  // Rod dipole off its command for this long: failed [s]
    double fdir_mag_norm_tol{};  // Allowed fractional difference between measured and model field strength
    double fdir_mag_norm_time{};  // Field strength off the model for this long: failed [s]
    double fdir_star_reset_time{};  // Star tracker isolated: hold its power off this long, then watch for solutions (clears a latch-up) [s]
    double fdir_drag_time{};  // Time constant of the wheel-drag filter reported in telemetry [s]
    NavKind nav_kind{};  // Navigation: where position and velocity come from
    std::array<double, 3> nav_r0{};  // Navigation: uploaded position at t = 0, ECI (the launch provider's state vector) [m]
    std::array<double, 3> nav_v0{};  // Navigation: uploaded velocity at t = 0, ECI [m/s]
    double nav_sigma_r0{};  // Navigation: 1σ per axis of nav_r0 [m]
    double nav_sigma_v0{};  // Navigation: 1σ per axis of nav_v0 [m/s]
    double nav_sigma_r{};  // Navigation: GNSS position noise (white part) assumed by the filter, 1σ per axis [m]
    double nav_sigma_b{};  // Navigation: GNSS slowly varying position error, 1σ per axis (a filter state) [m]
    double nav_tau_b{};  // Navigation: time constant of that error [s]
    double nav_pdop_ref{};  // Navigation: PDOP at which nav_sigma_r and nav_sigma_v hold; a fix's noise is scaled by its PDOP over this
    double nav_sigma_v{};  // Navigation: GNSS velocity noise assumed by the filter, 1σ per axis [m/s]
    double nav_accel_noise{};  // Navigation: process noise, unmodelled acceleration (drag, higher harmonics) [m/s²/√Hz]
    double nav_gate{};  // Navigation: largest NIS (6 dof) a fix may have and be used
    double nav_fix_timeout{};  // Navigation: no fix used for this long and the solution is reported as propagated [s]
    std::uint8_t nav_reset_fixes{};  // Navigation: this many rejected fixes in a row and the filter restarts from the fix
};

inline void pack(const FswParams& m, std::uint8_t* out) {
    wire::put(out, m.dt);
    wire::put(out, m.epoch_jd);
    for (const auto& x : m.inertia) wire::put(out, x);
    wire::put(out, m.n_wheels);
    for (const auto& x : m.wheel_axes) wire::put(out, x);
    wire::put(out, static_cast<std::uint8_t>(m.estimator));
    wire::put(out, m.use_gyro);
    wire::put(out, m.use_magnetometer);
    wire::put(out, m.use_star_tracker);
    wire::put(out, m.use_vector_method);
    wire::put(out, static_cast<std::uint8_t>(m.vector_method));
    wire::put(out, m.mekf_use_star);
    wire::put(out, m.mekf_use_sun);
    wire::put(out, m.mekf_use_mag);
    wire::put(out, m.mekf_sigma_v);
    wire::put(out, m.mekf_sigma_u);
    wire::put(out, m.mekf_bias_var0);
    for (const auto& x : m.mekf_R_star) wire::put(out, x);
    wire::put(out, m.mekf_sun_sigma);
    wire::put(out, m.mekf_mag_sigma);
    for (const auto& x : m.cal_mag_dT) wire::put(out, x);
    for (const auto& x : m.cal_mag_b) wire::put(out, x);
    for (const auto& x : m.cal_gyro_dC) wire::put(out, x);
    wire::put(out, static_cast<std::uint8_t>(m.field_model));
    wire::put(out, m.igrf_nmax);
    for (const auto& x : m.igrf_g) wire::put(out, x);
    for (const auto& x : m.igrf_h) wire::put(out, x);
    wire::put(out, static_cast<std::uint8_t>(m.control));
    wire::put(out, m.ctrl_kp);
    wire::put(out, m.ctrl_kd);
    wire::put(out, m.ctrl_gain);
    wire::put(out, m.ctrl_m_max);
    wire::put(out, m.ctrl_rate);
    wire::put(out, m.ctrl_period);
    wire::put(out, m.ctrl_spin);
    wire::put(out, m.n_rods);
    for (const auto& x : m.rod_axes) wire::put(out, x);
    for (const auto& x : m.rod_m_max) wire::put(out, x);
    for (const auto& x : m.wheel_tau_max) wire::put(out, x);
    for (const auto& x : m.wheel_h_max) wire::put(out, x);
    wire::put(out, m.modes_enabled);
    wire::put(out, static_cast<std::uint8_t>(m.initial_system_mode));
    wire::put(out, static_cast<std::uint8_t>(m.initial_adcs_mode));
    for (const auto& x : m.array_axis) wire::put(out, x);
    for (const auto& x : m.payload_axis) wire::put(out, x);
    for (const auto& x : m.payload_track_axis) wire::put(out, x);
    wire::put(out, m.has_star_tracker);
    for (const auto& x : m.star_axis) wire::put(out, x);
    wire::put(out, m.star_sun_excl);
    wire::put(out, m.star_earth_excl);
    wire::put(out, m.payload_sun_excl);
    wire::put(out, m.detumble_exit_rate);
    wire::put(out, m.detumble_exit_time);
    wire::put(out, m.detumble_entry_rate);
    wire::put(out, m.soc_safe);
    wire::put(out, m.soc_charge);
    wire::put(out, m.soc_resume);
    wire::put(out, m.soc_imaging);
    wire::put(out, m.bdot_gain);
    wire::put(out, m.bdot_m_max);
    wire::put(out, m.ss_gain);
    wire::put(out, m.ss_kp);
    wire::put(out, m.ss_spin);
    wire::put(out, m.ss_m_max);
    for (const auto& x : m.wp_Kp) wire::put(out, x);
    for (const auto& x : m.wp_Ki) wire::put(out, x);
    for (const auto& x : m.wp_Kd) wire::put(out, x);
    wire::put(out, m.wp_p_limit);
    wire::put(out, m.wp_i_zone);
    wire::put(out, m.wp_i_max);
    wire::put(out, m.wp_tau_sat);
    wire::put(out, m.wp_dump);
    wire::put(out, m.wp_m_max);
    wire::put(out, m.wp_ff_gravity);
    wire::put(out, m.wp_ff_dipole);
    for (const auto& x : m.wp_dipole_est) wire::put(out, x);
    wire::put(out, m.cal_kd);
    wire::put(out, m.cal_kp);
    wire::put(out, m.cal_rate);
    wire::put(out, m.cal_period);
    wire::put(out, m.slew_rate);
    wire::put(out, m.slew_accel);
    wire::put(out, m.max_off_nadir);
    wire::put(out, m.imaging_lead);
    wire::put(out, m.fdir_enabled);
    wire::put(out, m.fdir_imu_time);
    wire::put(out, m.fdir_mag_samples);
    wire::put(out, m.fdir_star_time);
    wire::put(out, m.fdir_wheel_time);
    wire::put(out, m.fdir_wheel_tol);
    wire::put(out, m.fdir_rate_limit);
    wire::put(out, m.fdir_pointing_limit);
    wire::put(out, m.fdir_pointing_time);
    wire::put(out, m.fdir_rod_tol);
    wire::put(out, m.fdir_rod_time);
    wire::put(out, m.fdir_mag_norm_tol);
    wire::put(out, m.fdir_mag_norm_time);
    wire::put(out, m.fdir_star_reset_time);
    wire::put(out, m.fdir_drag_time);
    wire::put(out, static_cast<std::uint8_t>(m.nav_kind));
    for (const auto& x : m.nav_r0) wire::put(out, x);
    for (const auto& x : m.nav_v0) wire::put(out, x);
    wire::put(out, m.nav_sigma_r0);
    wire::put(out, m.nav_sigma_v0);
    wire::put(out, m.nav_sigma_r);
    wire::put(out, m.nav_sigma_b);
    wire::put(out, m.nav_tau_b);
    wire::put(out, m.nav_pdop_ref);
    wire::put(out, m.nav_sigma_v);
    wire::put(out, m.nav_accel_noise);
    wire::put(out, m.nav_gate);
    wire::put(out, m.nav_fix_timeout);
    wire::put(out, m.nav_reset_fixes);
}

inline bool unpack(const std::uint8_t* in, std::size_t len, FswParams& m) {
    if (len < FswParams::kWireSize) return false;
    wire::get(in, m.dt);
    wire::get(in, m.epoch_jd);
    for (auto& x : m.inertia) wire::get(in, x);
    wire::get(in, m.n_wheels);
    for (auto& x : m.wheel_axes) wire::get(in, x);
    { std::uint8_t e; wire::get(in, e); m.estimator = static_cast<EstimatorKind>(e); }
    wire::get(in, m.use_gyro);
    wire::get(in, m.use_magnetometer);
    wire::get(in, m.use_star_tracker);
    wire::get(in, m.use_vector_method);
    { std::uint8_t e; wire::get(in, e); m.vector_method = static_cast<VectorMethod>(e); }
    wire::get(in, m.mekf_use_star);
    wire::get(in, m.mekf_use_sun);
    wire::get(in, m.mekf_use_mag);
    wire::get(in, m.mekf_sigma_v);
    wire::get(in, m.mekf_sigma_u);
    wire::get(in, m.mekf_bias_var0);
    for (auto& x : m.mekf_R_star) wire::get(in, x);
    wire::get(in, m.mekf_sun_sigma);
    wire::get(in, m.mekf_mag_sigma);
    for (auto& x : m.cal_mag_dT) wire::get(in, x);
    for (auto& x : m.cal_mag_b) wire::get(in, x);
    for (auto& x : m.cal_gyro_dC) wire::get(in, x);
    { std::uint8_t e; wire::get(in, e); m.field_model = static_cast<FieldModelKind>(e); }
    wire::get(in, m.igrf_nmax);
    for (auto& x : m.igrf_g) wire::get(in, x);
    for (auto& x : m.igrf_h) wire::get(in, x);
    { std::uint8_t e; wire::get(in, e); m.control = static_cast<ControlLawKind>(e); }
    wire::get(in, m.ctrl_kp);
    wire::get(in, m.ctrl_kd);
    wire::get(in, m.ctrl_gain);
    wire::get(in, m.ctrl_m_max);
    wire::get(in, m.ctrl_rate);
    wire::get(in, m.ctrl_period);
    wire::get(in, m.ctrl_spin);
    wire::get(in, m.n_rods);
    for (auto& x : m.rod_axes) wire::get(in, x);
    for (auto& x : m.rod_m_max) wire::get(in, x);
    for (auto& x : m.wheel_tau_max) wire::get(in, x);
    for (auto& x : m.wheel_h_max) wire::get(in, x);
    wire::get(in, m.modes_enabled);
    { std::uint8_t e; wire::get(in, e); m.initial_system_mode = static_cast<SystemMode>(e); }
    { std::uint8_t e; wire::get(in, e); m.initial_adcs_mode = static_cast<AdcsMode>(e); }
    for (auto& x : m.array_axis) wire::get(in, x);
    for (auto& x : m.payload_axis) wire::get(in, x);
    for (auto& x : m.payload_track_axis) wire::get(in, x);
    wire::get(in, m.has_star_tracker);
    for (auto& x : m.star_axis) wire::get(in, x);
    wire::get(in, m.star_sun_excl);
    wire::get(in, m.star_earth_excl);
    wire::get(in, m.payload_sun_excl);
    wire::get(in, m.detumble_exit_rate);
    wire::get(in, m.detumble_exit_time);
    wire::get(in, m.detumble_entry_rate);
    wire::get(in, m.soc_safe);
    wire::get(in, m.soc_charge);
    wire::get(in, m.soc_resume);
    wire::get(in, m.soc_imaging);
    wire::get(in, m.bdot_gain);
    wire::get(in, m.bdot_m_max);
    wire::get(in, m.ss_gain);
    wire::get(in, m.ss_kp);
    wire::get(in, m.ss_spin);
    wire::get(in, m.ss_m_max);
    for (auto& x : m.wp_Kp) wire::get(in, x);
    for (auto& x : m.wp_Ki) wire::get(in, x);
    for (auto& x : m.wp_Kd) wire::get(in, x);
    wire::get(in, m.wp_p_limit);
    wire::get(in, m.wp_i_zone);
    wire::get(in, m.wp_i_max);
    wire::get(in, m.wp_tau_sat);
    wire::get(in, m.wp_dump);
    wire::get(in, m.wp_m_max);
    wire::get(in, m.wp_ff_gravity);
    wire::get(in, m.wp_ff_dipole);
    for (auto& x : m.wp_dipole_est) wire::get(in, x);
    wire::get(in, m.cal_kd);
    wire::get(in, m.cal_kp);
    wire::get(in, m.cal_rate);
    wire::get(in, m.cal_period);
    wire::get(in, m.slew_rate);
    wire::get(in, m.slew_accel);
    wire::get(in, m.max_off_nadir);
    wire::get(in, m.imaging_lead);
    wire::get(in, m.fdir_enabled);
    wire::get(in, m.fdir_imu_time);
    wire::get(in, m.fdir_mag_samples);
    wire::get(in, m.fdir_star_time);
    wire::get(in, m.fdir_wheel_time);
    wire::get(in, m.fdir_wheel_tol);
    wire::get(in, m.fdir_rate_limit);
    wire::get(in, m.fdir_pointing_limit);
    wire::get(in, m.fdir_pointing_time);
    wire::get(in, m.fdir_rod_tol);
    wire::get(in, m.fdir_rod_time);
    wire::get(in, m.fdir_mag_norm_tol);
    wire::get(in, m.fdir_mag_norm_time);
    wire::get(in, m.fdir_star_reset_time);
    wire::get(in, m.fdir_drag_time);
    { std::uint8_t e; wire::get(in, e); m.nav_kind = static_cast<NavKind>(e); }
    for (auto& x : m.nav_r0) wire::get(in, x);
    for (auto& x : m.nav_v0) wire::get(in, x);
    wire::get(in, m.nav_sigma_r0);
    wire::get(in, m.nav_sigma_v0);
    wire::get(in, m.nav_sigma_r);
    wire::get(in, m.nav_sigma_b);
    wire::get(in, m.nav_tau_b);
    wire::get(in, m.nav_pdop_ref);
    wire::get(in, m.nav_sigma_v);
    wire::get(in, m.nav_accel_noise);
    wire::get(in, m.nav_gate);
    wire::get(in, m.nav_fix_timeout);
    wire::get(in, m.nav_reset_fixes);
    return true;
}

// The flight software's answer to FswParams: whether it accepted the table.
struct FswInitResult {
    static constexpr std::uint16_t kMsgId = 6;
    static constexpr std::size_t kWireSize = 1;
    InitStatus status{};  // OK, or the first problem found in the table
};

inline void pack(const FswInitResult& m, std::uint8_t* out) {
    wire::put(out, static_cast<std::uint8_t>(m.status));
}

inline bool unpack(const std::uint8_t* in, std::size_t len, FswInitResult& m) {
    if (len < FswInitResult::kWireSize) return false;
    { std::uint8_t e; wire::get(in, e); m.status = static_cast<InitStatus>(e); }
    return true;
}

// Everything the flight computer reads in one step: the latest sample from each sensor, wheel tachometers, navigation.
struct SensorFrame {
    static constexpr std::uint16_t kMsgId = 1;
    static constexpr std::size_t kWireSize = 471;
    double t{};  // Flight-computer time since the epoch [s]
    bool imu_valid{};  // IMU sample usable
    bool imu_fresh{};  // A new IMU sample arrived since the last step
    std::array<double, 3> imu_omega{};  // Gyro rate, body axes (bias and noise included) [rad/s]
    std::array<double, 3> imu_accel{};  // Specific force at the IMU, body axes [m/s²]
    bool mag_valid{};  // Magnetometer sample usable
    bool mag_fresh{};  // A new magnetometer sample arrived since the last step
    std::array<double, 3> mag_B{};  // Measured field, body axes [T]
    bool sun_valid{};  // Sun sensor has the Sun (false in eclipse or outside its field of view)
    bool sun_fresh{};  // A new sun-sensor sample arrived since the last step
    std::array<double, 3> sun_s{};  // Unit vector to the Sun, body axes
    bool star_valid{};  // Star tracker has an attitude solution
    bool star_fresh{};  // A new star-tracker solution arrived since the last step
    std::array<double, 4> star_q{};  // Measured attitude, body to ECI, [x y z w]
    bool css_valid{};  // Coarse sun sensors see the Sun (false in eclipse)
    bool css_fresh{};  // A new coarse-sun-sensor sample arrived since the last step
    std::array<double, 3> css_s{};  // Unit vector to the Sun from the coarse sun sensors, body axes
    std::uint8_t n_wheels{};  // Wheels fitted; only the first n_wheels entries of wheel_h are meaningful
    std::array<double, MAX_WHEELS> wheel_h{};  // Momentum of each wheel from its tachometer [N·m·s]
    bool rod_valid{};  // Rod current-sense readings usable
    std::array<double, MAX_RODS> rod_m_meas{};  // Dipole of each rod along its axis, from its driver's current sense (last step's output) [A·m²]
    double eps_soc{};  // Battery state of charge, 0 to 1, from the power system
    bool gnss_valid{};  // GNSS receiver has a fix
    bool gnss_fresh{};  // A new fix arrived since the last step
    double gnss_t{};  // Fix epoch, GNSS time since the epoch: earlier than t by the receiver's latency [s]
    std::array<double, 3> gnss_r{};  // Antenna position at the fix epoch, Earth-fixed (ECEF) [m]
    std::array<double, 3> gnss_v{};  // Antenna velocity at the fix epoch, Earth-fixed (relative to the rotating Earth) [m/s]
    std::uint8_t gnss_sats{};  // Satellites used in the fix
    double gnss_pdop{};  // Position dilution of precision of the fix: the noise grows in proportion
    std::array<double, 4> sim_truth_q{};  // SIMULATION ONLY: true attitude.  Lets 'perfect knowledge' and per-sensor feedback switches run behind this interface; flight builds never read it
    std::array<double, 3> sim_truth_omega{};  // SIMULATION ONLY: true body rate [rad/s]
    std::array<double, 3> sim_truth_B{};  // SIMULATION ONLY: true field, body axes [T]
    std::array<double, 3> sim_truth_r{};  // SIMULATION ONLY: true position, ECI.  Read only with nav_kind TRUTH [m]
    std::array<double, 3> sim_truth_v{};  // SIMULATION ONLY: true velocity, ECI [m/s]
};

inline void pack(const SensorFrame& m, std::uint8_t* out) {
    wire::put(out, m.t);
    wire::put(out, m.imu_valid);
    wire::put(out, m.imu_fresh);
    for (const auto& x : m.imu_omega) wire::put(out, x);
    for (const auto& x : m.imu_accel) wire::put(out, x);
    wire::put(out, m.mag_valid);
    wire::put(out, m.mag_fresh);
    for (const auto& x : m.mag_B) wire::put(out, x);
    wire::put(out, m.sun_valid);
    wire::put(out, m.sun_fresh);
    for (const auto& x : m.sun_s) wire::put(out, x);
    wire::put(out, m.star_valid);
    wire::put(out, m.star_fresh);
    for (const auto& x : m.star_q) wire::put(out, x);
    wire::put(out, m.css_valid);
    wire::put(out, m.css_fresh);
    for (const auto& x : m.css_s) wire::put(out, x);
    wire::put(out, m.n_wheels);
    for (const auto& x : m.wheel_h) wire::put(out, x);
    wire::put(out, m.rod_valid);
    for (const auto& x : m.rod_m_meas) wire::put(out, x);
    wire::put(out, m.eps_soc);
    wire::put(out, m.gnss_valid);
    wire::put(out, m.gnss_fresh);
    wire::put(out, m.gnss_t);
    for (const auto& x : m.gnss_r) wire::put(out, x);
    for (const auto& x : m.gnss_v) wire::put(out, x);
    wire::put(out, m.gnss_sats);
    wire::put(out, m.gnss_pdop);
    for (const auto& x : m.sim_truth_q) wire::put(out, x);
    for (const auto& x : m.sim_truth_omega) wire::put(out, x);
    for (const auto& x : m.sim_truth_B) wire::put(out, x);
    for (const auto& x : m.sim_truth_r) wire::put(out, x);
    for (const auto& x : m.sim_truth_v) wire::put(out, x);
}

inline bool unpack(const std::uint8_t* in, std::size_t len, SensorFrame& m) {
    if (len < SensorFrame::kWireSize) return false;
    wire::get(in, m.t);
    wire::get(in, m.imu_valid);
    wire::get(in, m.imu_fresh);
    for (auto& x : m.imu_omega) wire::get(in, x);
    for (auto& x : m.imu_accel) wire::get(in, x);
    wire::get(in, m.mag_valid);
    wire::get(in, m.mag_fresh);
    for (auto& x : m.mag_B) wire::get(in, x);
    wire::get(in, m.sun_valid);
    wire::get(in, m.sun_fresh);
    for (auto& x : m.sun_s) wire::get(in, x);
    wire::get(in, m.star_valid);
    wire::get(in, m.star_fresh);
    for (auto& x : m.star_q) wire::get(in, x);
    wire::get(in, m.css_valid);
    wire::get(in, m.css_fresh);
    for (auto& x : m.css_s) wire::get(in, x);
    wire::get(in, m.n_wheels);
    for (auto& x : m.wheel_h) wire::get(in, x);
    wire::get(in, m.rod_valid);
    for (auto& x : m.rod_m_meas) wire::get(in, x);
    wire::get(in, m.eps_soc);
    wire::get(in, m.gnss_valid);
    wire::get(in, m.gnss_fresh);
    wire::get(in, m.gnss_t);
    for (auto& x : m.gnss_r) wire::get(in, x);
    for (auto& x : m.gnss_v) wire::get(in, x);
    wire::get(in, m.gnss_sats);
    wire::get(in, m.gnss_pdop);
    for (auto& x : m.sim_truth_q) wire::get(in, x);
    for (auto& x : m.sim_truth_omega) wire::get(in, x);
    for (auto& x : m.sim_truth_B) wire::get(in, x);
    for (auto& x : m.sim_truth_r) wire::get(in, x);
    for (auto& x : m.sim_truth_v) wire::get(in, x);
    return true;
}

// The uplink: the radio's contact state, and at most one command per step.  In direct runs (no mode manager) q_target is the attitude to hold.
struct GroundCommand {
    static constexpr std::uint16_t kMsgId = 2;
    static constexpr std::size_t kWireSize = 78;
    std::array<double, 4> q_target{};  // Direct runs: target attitude, body to ECI, [x y z w]
    bool in_contact{};  // The receiver has lock on a ground station
    bool has_command{};  // This step carries a command
    std::uint8_t cmd_seq{};  // Command sequence number, echoed in the acknowledgement
    Opcode opcode{};  // Command type
    double exec_time{};  // When to execute, flight time; 0 = on receipt [s]
    SystemMode system_mode{};  // SET_SYSTEM_MODE argument
    AdcsMode adcs_mode{};  // SET_ADCS_MODE argument
    std::array<double, 4> arg{};  // Arguments, see Opcode [per opcode]
};

inline void pack(const GroundCommand& m, std::uint8_t* out) {
    for (const auto& x : m.q_target) wire::put(out, x);
    wire::put(out, m.in_contact);
    wire::put(out, m.has_command);
    wire::put(out, m.cmd_seq);
    wire::put(out, static_cast<std::uint8_t>(m.opcode));
    wire::put(out, m.exec_time);
    wire::put(out, static_cast<std::uint8_t>(m.system_mode));
    wire::put(out, static_cast<std::uint8_t>(m.adcs_mode));
    for (const auto& x : m.arg) wire::put(out, x);
}

inline bool unpack(const std::uint8_t* in, std::size_t len, GroundCommand& m) {
    if (len < GroundCommand::kWireSize) return false;
    for (auto& x : m.q_target) wire::get(in, x);
    wire::get(in, m.in_contact);
    wire::get(in, m.has_command);
    wire::get(in, m.cmd_seq);
    { std::uint8_t e; wire::get(in, e); m.opcode = static_cast<Opcode>(e); }
    wire::get(in, m.exec_time);
    { std::uint8_t e; wire::get(in, e); m.system_mode = static_cast<SystemMode>(e); }
    { std::uint8_t e; wire::get(in, e); m.adcs_mode = static_cast<AdcsMode>(e); }
    for (auto& x : m.arg) wire::get(in, x);
    return true;
}

// What the flight software asks of the actuators this step: the body-axis requests of the control law, and their allocation to each rod and wheel.  Hardware models apply only their physical limits.
struct ActuatorCommand {
    static constexpr std::uint16_t kMsgId = 3;
    static constexpr std::size_t kWireSize = 162;
    std::array<double, 3> dipole{};  // Magnetic dipole requested from the magnetorquers [A·m²]
    std::array<double, 3> wheel_torque{};  // Torque on the bus requested from the reaction wheels [N·m]
    std::array<double, MAX_RODS> rod_dipole{};  // Dipole commanded from each rod along its axis (allocation of `dipole`) [A·m²]
    std::array<double, MAX_WHEELS> wheel_motor_torque{};  // Motor torque commanded on each wheel's rotor; the bus feels the opposite (allocation of `wheel_torque`) [N·m]
    bool payload_on{};  // Payload power switch
    std::array<bool, UNITS> unit_power_off{};  // Power switch opened by FDIR, indexed by Unit (star tracker during a reset, isolated rods)
};

inline void pack(const ActuatorCommand& m, std::uint8_t* out) {
    for (const auto& x : m.dipole) wire::put(out, x);
    for (const auto& x : m.wheel_torque) wire::put(out, x);
    for (const auto& x : m.rod_dipole) wire::put(out, x);
    for (const auto& x : m.wheel_motor_torque) wire::put(out, x);
    wire::put(out, m.payload_on);
    for (const auto& x : m.unit_power_off) wire::put(out, x);
}

inline bool unpack(const std::uint8_t* in, std::size_t len, ActuatorCommand& m) {
    if (len < ActuatorCommand::kWireSize) return false;
    for (auto& x : m.dipole) wire::get(in, x);
    for (auto& x : m.wheel_torque) wire::get(in, x);
    for (auto& x : m.rod_dipole) wire::get(in, x);
    for (auto& x : m.wheel_motor_torque) wire::get(in, x);
    wire::get(in, m.payload_on);
    for (auto& x : m.unit_power_off) wire::get(in, x);
    return true;
}

// What the flight software believes, and where each belief came from.
struct Telemetry {
    static constexpr std::uint16_t kMsgId = 4;
    static constexpr std::size_t kWireSize = 610;
    std::array<double, 4> q_est{};  // Estimated attitude, body to ECI, [x y z w]
    std::array<double, 3> omega_est{};  // Estimated body rate [rad/s]
    std::array<double, 3> B_est{};  // Field the controller used, body axes [T]
    KnowledgeSource q_source{};  // Source of q_est
    KnowledgeSource omega_source{};  // Source of omega_est
    KnowledgeSource B_source{};  // Source of B_est
    std::array<double, 3> bias_est{};  // Estimated gyro bias (zero if the estimator does not estimate it) [rad/s]
    bool has_cov{};  // cov and nis are meaningful (the estimator is a Kalman filter)
    std::array<double, 21> cov{};  // Error-state covariance of [attitude error (3), gyro bias error (3)], upper triangle row by row [rad², rad²/s, rad²/s²]
    double nis{};  // Normalized innovation squared, summed over this step's measurement updates
    std::uint8_t nis_dof{};  // Degrees of freedom of nis (0: no update this step)
    SystemMode system_mode{};  // System mode
    AdcsMode adcs_mode{};  // ADCS mode
    std::array<double, 4> q_ref{};  // Guidance reference attitude, body to ECI, [x y z w]
    std::array<double, 3> omega_ref{};  // Guidance reference rate, reference axes (body axes once the reference is tracked) [rad/s]
    double pointing_error{};  // Angle between the estimated attitude and the reference [rad]
    std::array<double, 3> tau_int{};  // Wheel pointing: integral torque this step, body axes (zero for other laws) [N·m]
    std::array<double, 3> tau_ff{};  // Wheel pointing: disturbance feedforward torque this step, body axes [N·m]
    double star_sun_margin{};  // Predicted Sun angle from the star-tracker boresight minus its keep-out [rad]
    double star_earth_margin{};  // Predicted Earth-limb angle from the star-tracker boresight minus its keep-out [rad]
    bool payload_on{};  // Payload powered
    std::array<bool, UNITS> unit_failed{};  // Unit isolated by FDIR, indexed by Unit
    std::array<double, MAX_WHEELS> wheel_drag{};  // Torque each wheel fails to deliver, against its spin, low-pass filtered: bearing drag for trending [N·m]
    std::array<double, 3> r_est{};  // Navigation: estimated position, ECI [m]
    std::array<double, 3> v_est{};  // Navigation: estimated velocity, ECI [m/s]
    KnowledgeSource nav_source{};  // Source of r_est and v_est
    std::array<double, 6> nav_sigma{};  // Navigation: 1σ of [position (3), velocity (3)] from the filter covariance, ECI axes [m, m/s]
    double nav_nis{};  // Navigation: NIS of this step's fix (6 dof; 0 if none)
    double nav_fix_age{};  // Navigation: time since the last fix the filter used [s]
    std::uint8_t nav_rejected{};  // Navigation: fixes rejected in a row, saturating at 255
    std::uint8_t cmd_last_seq{};  // Sequence number of the last command handled
    CommandStatus cmd_last_status{};  // What happened to it
    std::uint8_t queue_depth{};  // Commands waiting in the onboard queue
    std::array<FswEvent, EVENTS> event_kind{};  // Events this step
    std::array<std::uint8_t, EVENTS> event_arg{};  // Event argument (see FswEvent)
    std::array<std::uint8_t, EVENTS> event_detail{};  // Event detail (see FswEvent)
};

inline void pack(const Telemetry& m, std::uint8_t* out) {
    for (const auto& x : m.q_est) wire::put(out, x);
    for (const auto& x : m.omega_est) wire::put(out, x);
    for (const auto& x : m.B_est) wire::put(out, x);
    wire::put(out, static_cast<std::uint8_t>(m.q_source));
    wire::put(out, static_cast<std::uint8_t>(m.omega_source));
    wire::put(out, static_cast<std::uint8_t>(m.B_source));
    for (const auto& x : m.bias_est) wire::put(out, x);
    wire::put(out, m.has_cov);
    for (const auto& x : m.cov) wire::put(out, x);
    wire::put(out, m.nis);
    wire::put(out, m.nis_dof);
    wire::put(out, static_cast<std::uint8_t>(m.system_mode));
    wire::put(out, static_cast<std::uint8_t>(m.adcs_mode));
    for (const auto& x : m.q_ref) wire::put(out, x);
    for (const auto& x : m.omega_ref) wire::put(out, x);
    wire::put(out, m.pointing_error);
    for (const auto& x : m.tau_int) wire::put(out, x);
    for (const auto& x : m.tau_ff) wire::put(out, x);
    wire::put(out, m.star_sun_margin);
    wire::put(out, m.star_earth_margin);
    wire::put(out, m.payload_on);
    for (const auto& x : m.unit_failed) wire::put(out, x);
    for (const auto& x : m.wheel_drag) wire::put(out, x);
    for (const auto& x : m.r_est) wire::put(out, x);
    for (const auto& x : m.v_est) wire::put(out, x);
    wire::put(out, static_cast<std::uint8_t>(m.nav_source));
    for (const auto& x : m.nav_sigma) wire::put(out, x);
    wire::put(out, m.nav_nis);
    wire::put(out, m.nav_fix_age);
    wire::put(out, m.nav_rejected);
    wire::put(out, m.cmd_last_seq);
    wire::put(out, static_cast<std::uint8_t>(m.cmd_last_status));
    wire::put(out, m.queue_depth);
    for (const auto& x : m.event_kind) wire::put(out, static_cast<std::uint8_t>(x));
    for (const auto& x : m.event_arg) wire::put(out, x);
    for (const auto& x : m.event_detail) wire::put(out, x);
}

inline bool unpack(const std::uint8_t* in, std::size_t len, Telemetry& m) {
    if (len < Telemetry::kWireSize) return false;
    for (auto& x : m.q_est) wire::get(in, x);
    for (auto& x : m.omega_est) wire::get(in, x);
    for (auto& x : m.B_est) wire::get(in, x);
    { std::uint8_t e; wire::get(in, e); m.q_source = static_cast<KnowledgeSource>(e); }
    { std::uint8_t e; wire::get(in, e); m.omega_source = static_cast<KnowledgeSource>(e); }
    { std::uint8_t e; wire::get(in, e); m.B_source = static_cast<KnowledgeSource>(e); }
    for (auto& x : m.bias_est) wire::get(in, x);
    wire::get(in, m.has_cov);
    for (auto& x : m.cov) wire::get(in, x);
    wire::get(in, m.nis);
    wire::get(in, m.nis_dof);
    { std::uint8_t e; wire::get(in, e); m.system_mode = static_cast<SystemMode>(e); }
    { std::uint8_t e; wire::get(in, e); m.adcs_mode = static_cast<AdcsMode>(e); }
    for (auto& x : m.q_ref) wire::get(in, x);
    for (auto& x : m.omega_ref) wire::get(in, x);
    wire::get(in, m.pointing_error);
    for (auto& x : m.tau_int) wire::get(in, x);
    for (auto& x : m.tau_ff) wire::get(in, x);
    wire::get(in, m.star_sun_margin);
    wire::get(in, m.star_earth_margin);
    wire::get(in, m.payload_on);
    for (auto& x : m.unit_failed) wire::get(in, x);
    for (auto& x : m.wheel_drag) wire::get(in, x);
    for (auto& x : m.r_est) wire::get(in, x);
    for (auto& x : m.v_est) wire::get(in, x);
    { std::uint8_t e; wire::get(in, e); m.nav_source = static_cast<KnowledgeSource>(e); }
    for (auto& x : m.nav_sigma) wire::get(in, x);
    wire::get(in, m.nav_nis);
    wire::get(in, m.nav_fix_age);
    wire::get(in, m.nav_rejected);
    wire::get(in, m.cmd_last_seq);
    { std::uint8_t e; wire::get(in, e); m.cmd_last_status = static_cast<CommandStatus>(e); }
    wire::get(in, m.queue_depth);
    for (auto& x : m.event_kind) { std::uint8_t e; wire::get(in, e); x = static_cast<FswEvent>(e); }
    for (auto& x : m.event_arg) wire::get(in, x);
    for (auto& x : m.event_detail) wire::get(in, x);
    return true;
}

}  // namespace ngc
