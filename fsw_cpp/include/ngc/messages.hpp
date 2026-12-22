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

namespace wire {
template <typename T>
inline void put(std::uint8_t*& p, const T& v) { std::memcpy(p, &v, sizeof(T)); p += sizeof(T); }
template <typename T>
inline void get(const std::uint8_t*& p, T& v) { std::memcpy(&v, p, sizeof(T)); p += sizeof(T); }
inline void put(std::uint8_t*& p, bool v) { *p++ = v ? 1 : 0; }
inline void get(const std::uint8_t*& p, bool& v) { v = *p++ != 0; }
}  // namespace wire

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
