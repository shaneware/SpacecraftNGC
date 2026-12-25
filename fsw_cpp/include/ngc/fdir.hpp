// Fault detection: monitors that watch for the symptoms of a failure.
// Mirrors spacecraft_ngc/fsw/fdir.py.
//
// Each monitor needs its symptom to persist (a time, or a count of samples) before it
// trips, so one bad sample causes no response.  A monitor arms only after its unit has
// reported once, and skips units already isolated.  Responses (isolate, reallocate,
// reset, safe mode) belong to the mode manager.
//
// FDIR also keeps a filtered wheel-drag estimate for telemetry: slow wear stays inside
// every limit for weeks, and only a trend on the ground shows it.
#pragma once

#include <array>
#include <cstdint>

#include "ngc/allocation.hpp"
#include "ngc/math.hpp"
#include "ngc/messages.hpp"

namespace ngc {

constexpr std::uint8_t kNoUnit = 255;   // event detail for monitors that watch the whole spacecraft

struct Trip {
    Monitor monitor{Monitor::IMU_NO_DATA};
    std::uint8_t unit{kNoUnit};
};

// The trips of one step.  At most one per whole-spacecraft or sensor monitor, one per
// wheel and one per rod, so the size is bounded and known at compile time.
struct Trips {
    std::array<Trip, 7 + MAX_WHEELS + MAX_RODS> items{};
    std::size_t count{0};
    void add(Monitor m, std::uint8_t unit) { items[count++] = Trip{m, unit}; }
};

using UnitHealth = std::array<bool, UNITS>;   // true: isolated

struct FdirInputs {
    bool pointing{false};               // a wheel pointing mode with an attitude estimate
    double omega_norm{0.0};             // estimated body rate (rad/s)
    double pointing_error{0.0};         // last step's estimated pointing error (rad)
    bool star_predicted_clear{false};   // the star tracker should have a solution
    bool has_u_prev{false};             // a previous step exists
    std::array<double, MAX_WHEELS> u_prev{};   // last step's motor torques
    std::array<double, MAX_WHEELS> h_prev{};   // last step's tachometer momentum
    std::array<double, MAX_RODS> rod_prev{};   // last step's rod commands (A·m²)
    bool has_field_norm{false};         // field_norm holds the model's |B| this step
    double field_norm{0.0};             // onboard model |B| at the GNSS position (T)
};

class Fdir {
public:
    void init(const FswParams& p, const Actuators& act);
    void reset();   // forget every counter (CLEAR_FAULTS)
    Trips update(const SensorFrame& f, double dt, const UnitHealth& failed, const FdirInputs& in);
    // Returning a const reference gives read access without a copy.  The caller must not
    // keep it beyond the life of this object.
    const std::array<double, MAX_WHEELS>& drag() const { return drag_; }

private:
    FswParams const* p_{nullptr};   // the owner's table; lives as long as the owner
    const Actuators* act_{nullptr};
    bool imu_seen_{false}, star_seen_{false}, low_power_{false};
    double imu_time_{0.0}, star_time_{0.0}, rate_time_{0.0}, point_time_{0.0};
    bool has_mag_last_{false};
    std::array<double, 3> mag_last_{};
    std::uint32_t mag_same_{0};
    std::array<double, MAX_WHEELS> wheel_time_{};
    std::array<double, MAX_RODS> rod_time_{};
    double norm_time_{0.0};
    std::array<double, MAX_WHEELS> drag_{};   // filtered wheel drag (N·m); not cleared by reset()
};

}  // namespace ngc
