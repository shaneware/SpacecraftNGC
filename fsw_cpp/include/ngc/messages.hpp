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
};

// Which estimator the flight software runs
enum class EstimatorKind : std::uint8_t {
    PERFECT = 0,  // perfect knowledge (simulation truth)
    RATE_FROM_GYRO = 1,  // sensor feedback, rate from gyro
    MEKF = 2,  // MEKF: attitude and gyro bias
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
};

// Result of loading a flight parameter table
enum class InitStatus : std::uint8_t {
    OK = 0,  // accepted
    BAD_PERIOD = 1,  // control period not positive
    BAD_ENUM = 2,  // an enum byte outside its range
    TOO_MANY_WHEELS = 3,  // more wheels than MAX_WHEELS
    BAD_IGRF_DEGREE = 4,  // IGRF degree outside 1 to IGRF_NMAX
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
    static constexpr std::size_t kWireSize = 3541;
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
    static constexpr std::size_t kWireSize = 321;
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
    std::uint8_t n_wheels{};  // Wheels fitted; only the first n_wheels entries of wheel_h are meaningful
    std::array<double, MAX_WHEELS> wheel_h{};  // Momentum of each wheel from its tachometer [N·m·s]
    std::array<double, 3> gnss_r{};  // Position, ECI.  No GNSS receiver model yet: the true orbit is passed (a receiver's ~10 m error is negligible here) [m]
    std::array<double, 3> gnss_v{};  // Velocity, ECI (true orbit, as gnss_r) [m/s]
    std::array<double, 4> sim_truth_q{};  // SIMULATION ONLY: true attitude.  Lets 'perfect knowledge' and per-sensor feedback switches run behind this interface; flight builds never read it
    std::array<double, 3> sim_truth_omega{};  // SIMULATION ONLY: true body rate [rad/s]
    std::array<double, 3> sim_truth_B{};  // SIMULATION ONLY: true field, body axes [T]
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
    wire::put(out, m.n_wheels);
    for (const auto& x : m.wheel_h) wire::put(out, x);
    for (const auto& x : m.gnss_r) wire::put(out, x);
    for (const auto& x : m.gnss_v) wire::put(out, x);
    for (const auto& x : m.sim_truth_q) wire::put(out, x);
    for (const auto& x : m.sim_truth_omega) wire::put(out, x);
    for (const auto& x : m.sim_truth_B) wire::put(out, x);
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
    wire::get(in, m.n_wheels);
    for (auto& x : m.wheel_h) wire::get(in, x);
    for (auto& x : m.gnss_r) wire::get(in, x);
    for (auto& x : m.gnss_v) wire::get(in, x);
    for (auto& x : m.sim_truth_q) wire::get(in, x);
    for (auto& x : m.sim_truth_omega) wire::get(in, x);
    for (auto& x : m.sim_truth_B) wire::get(in, x);
    return true;
}

// What the ground (or onboard guidance, later) asks the flight software to do.
struct GroundCommand {
    static constexpr std::uint16_t kMsgId = 2;
    static constexpr std::size_t kWireSize = 32;
    std::array<double, 4> q_target{};  // Target attitude, body to ECI, [x y z w]
};

inline void pack(const GroundCommand& m, std::uint8_t* out) {
    for (const auto& x : m.q_target) wire::put(out, x);
}

inline bool unpack(const std::uint8_t* in, std::size_t len, GroundCommand& m) {
    if (len < GroundCommand::kWireSize) return false;
    for (auto& x : m.q_target) wire::get(in, x);
    return true;
}

// What the flight software asks of the actuators this step, body axes.  Hardware models allocate it to rods and wheels and apply their limits.
struct ActuatorCommand {
    static constexpr std::uint16_t kMsgId = 3;
    static constexpr std::size_t kWireSize = 48;
    std::array<double, 3> dipole{};  // Magnetic dipole requested from the magnetorquers [A·m²]
    std::array<double, 3> wheel_torque{};  // Torque on the bus requested from the reaction wheels [N·m]
};

inline void pack(const ActuatorCommand& m, std::uint8_t* out) {
    for (const auto& x : m.dipole) wire::put(out, x);
    for (const auto& x : m.wheel_torque) wire::put(out, x);
}

inline bool unpack(const std::uint8_t* in, std::size_t len, ActuatorCommand& m) {
    if (len < ActuatorCommand::kWireSize) return false;
    for (auto& x : m.dipole) wire::get(in, x);
    for (auto& x : m.wheel_torque) wire::get(in, x);
    return true;
}

// What the flight software believes, and where each belief came from.
struct Telemetry {
    static constexpr std::uint16_t kMsgId = 4;
    static constexpr std::size_t kWireSize = 285;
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
    return true;
}

}  // namespace ngc
