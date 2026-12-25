// Onboard navigation: the flight software's own orbit, from GNSS fixes.
// Mirrors spacecraft_ngc/fsw/navigation.py; read its module docstring for the equations.
//
// The filter is an extended Kalman filter (EKF) with 9 states, all in ECI:
//   x = [r, v, b]   position (m), velocity (m/s), the receiver's slowly varying position error (m)
// Between fixes r and v follow gravity with J2 (guidance predict); b decays toward zero.
// A fix measures r + b and v.  Without b, the filter would average fixes whose errors are
// nearly the same and believe it knew the position to centimetres.
#pragma once

#include <array>
#include <cstdint>

#include "ngc/math.hpp"
#include "ngc/messages.hpp"

namespace ngc {

using Vec9 = Eigen::Matrix<double, 9, 1>;
using Mat9 = Eigen::Matrix<double, 9, 9>;
using Mat69 = Eigen::Matrix<double, 6, 9>;   // H: 6 measurements of 9 states
using Mat96 = Eigen::Matrix<double, 9, 6>;   // K

// What navigation tells the rest of the flight software each step.
struct NavSolution {
    Vec3 r{Vec3::Zero()};                       // ECI position (m)
    Vec3 v{Vec3::Zero()};                       // ECI velocity (m/s)
    KnowledgeSource source{KnowledgeSource::NAV_PRIOR};
    std::array<double, 6> sigma{};              // 1σ of r then v, per ECI axis
    double nis{0.0};                            // the last fix's normalized innovation squared
    double fix_age{0.0};                        // time since the last fix the filter used (s)
    std::uint8_t rejected{0};                   // fixes rejected in a row
};

// One event the navigator raised this step.  The caller copies these into Telemetry.
struct NavEvent {
    FswEvent kind{FswEvent::NONE};
    std::uint8_t arg{0};
};

// Fixed-size Eigen members (Vec9, Mat9) are stored inside the object, not on the heap.  That
// keeps navigation free of allocation after init, a flight rule.  The cost is size: a Mat9
// is 648 bytes, and Navigator holds two of them.
class Navigator {
public:
    void init(const FswParams& p);
    NavSolution step(const SensorFrame& f);

    // At most three events per step: NAV_FIX_REJECTED, NAV_RESET, NAV_SOURCE.
    // std::array has a fixed size, so the count travels with it.
    const std::array<NavEvent, 3>& events() const { return events_; }
    std::size_t n_events() const { return n_events_; }

private:
    void propagate(double t);
    void event(FswEvent kind, std::uint8_t arg);

    bool truth_{false};
    double epoch_jd_{0.0};
    Vec9 x_{Vec9::Zero()};
    Mat9 P_{Mat9::Zero()};
    Mat6 R_{Mat6::Zero()};
    Mat69 H_{Mat69::Zero()};
    double sb2_{0.0}, tau_{1.0}, pdop_ref_{1.0}, q2_{0.0};
    double gate_{0.0}, timeout_{0.0};
    std::uint8_t reset_n_{0};
    double t_{0.0};
    bool has_fix_{false};
    double last_fix_{0.0};
    std::uint8_t rejected_{0};
    KnowledgeSource source_{KnowledgeSource::NAV_PRIOR};
    std::array<NavEvent, 3> events_{};
    std::size_t n_events_{0};
};

// Earth-fixed fix → ECI at its epoch t_fix: turn back by the Earth's rotation angle, then add
// the Earth's rotation ω × r to the velocity (an Earth-fixed velocity is relative to the
// rotating ground; inertial velocity is not).
void fix_to_eci(const Vec3& r_ecef, const Vec3& v_ecef, double t_fix, double epoch_jd, Vec3& r, Vec3& v);

}  // namespace ngc
