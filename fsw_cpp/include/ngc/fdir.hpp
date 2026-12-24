// Fault detection: monitors that watch for the symptoms of a failure.
// Mirrors spacecraft_ngc/fsw/fdir.py.
//
// Each monitor needs its symptom to persist (a time, or a count of samples) before it
// trips, so one bad sample causes no response.  A monitor arms only after its unit has
// reported once, and skips units already isolated.  Responses (isolate, reallocate,
// safe mode) belong to the mode manager.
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

// The trips of one step.  At most one per monitor and one per wheel, so the size is
// bounded and known at compile time.
struct Trips {
    std::array<Trip, 6 + MAX_WHEELS> items{};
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
};

class Fdir {
public:
    void init(const FswParams& p, const Actuators& act);
    void reset();   // forget every counter (CLEAR_FAULTS)
    Trips update(const SensorFrame& f, double dt, const UnitHealth& failed, const FdirInputs& in);

private:
    FswParams const* p_{nullptr};   // the owner's table; lives as long as the owner
    const Actuators* act_{nullptr};
    bool imu_seen_{false}, star_seen_{false}, low_power_{false};
    double imu_time_{0.0}, star_time_{0.0}, rate_time_{0.0}, point_time_{0.0};
    bool has_mag_last_{false};
    std::array<double, 3> mag_last_{};
    std::uint32_t mag_same_{0};
    std::array<double, MAX_WHEELS> wheel_time_{};
};

}  // namespace ngc
