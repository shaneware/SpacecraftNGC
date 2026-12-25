// Guidance: target attitudes, the slew that reaches them, and keep-out geometry.
// Mirrors spacecraft_ngc/fsw/guidance.py operation by operation.
//
// A target attitude fixes a primary body axis on a direction in space; rotation about
// that axis is then free, and a secondary axis is pointed as close as it allows to a
// second direction (two_vector_attitude, the TRIAD construction).
//
// The slew shapes the reference toward the target about the eigenaxis with
//     speed = min(ω_max, √(2 α_max θ), θ / T)
// √(2αθ) is the speed from which constant deceleration α stops exactly at the target;
// θ/T is a linear final approach, so the reference settles without chatter.  The change
// in rate is limited to α_max·dt per step.  A moving target's own rate is added.
#pragma once

#include "ngc/ephemeris.hpp"
#include "ngc/math.hpp"
#include "ngc/messages.hpp"

namespace ngc {

constexpr double kMuEarth = 3.986004418e14;     // m³/s²
constexpr double kEarthRadius = 6378137.0;      // m, spherical Earth (as ops/ground.py)
constexpr double kEarthRate = 7.2921150e-5;     // rad/s, sidereal
constexpr double kJ2 = 1.08262668e-3;           // Earth's oblateness, defined with kEarthRadius
constexpr double kLinearZone = 4.0;             // s, T in the speed rule
constexpr double kTargetRateStep = 1.0;         // s, finite difference for a moving target's rate

// The body axes guidance works with, from the parameter table.
struct GuidanceLayout {
    Vec3 array{Vec3::UnitY()};
    Vec3 payload{-Vec3::UnitZ()};
    Vec3 track{Vec3::UnitX()};
    Vec3 star{Vec3::UnitZ()};
    bool has_star{false};
    double star_sun_excl{0.0}, star_earth_excl{0.0}, payload_sun_excl{0.0};

    void init(const FswParams& p);
};

// Angle between two vectors (rad).  atan2(|a×b|, a·b) is accurate at every angle;
// acos(a·b) loses precision near 0 and 180°, where its slope is infinite.
double angle_between(const Vec3& a, const Vec3& b);

// Body → ECI quaternion putting body b1 on e1 exactly and body b2 as close to e2 as b1 allows.
Quat two_vector_attitude(const Vec3& b1, const Vec3& e1, const Vec3& b2, const Vec3& e2);

// Earth-fixed site (lat, lon in rad, alt in m) in ECI at flight time t.
Vec3 site_eci(double lat, double lon, double alt, double t, double epoch_jd);

Vec3 accel_two_body(const Vec3& r);
// Oblateness acceleration (ECI, z along the spin axis), and the central term plus it.
Vec3 accel_j2(const Vec3& r);
Vec3 accel_gravity(const Vec3& r);

// Position and velocity dt seconds ahead: RK4 under gravity with J2, steps of at most 10 s.
void predict(Vec3& r, Vec3& v, double dt);

Quat sun_point(const GuidanceLayout& L, const Vec3& r, const Vec3& sun);
Quat nadir(const GuidanceLayout& L, const Vec3& r, const Vec3& sun);
// Push-broom strip: roll (rad) from nadir across the track that puts the strip over a site,
// and the attitude flying that strip with the track axis along ±the ground track.
double strip_roll(const Vec3& r, const Vec3& v, const Vec3& site);
Quat strip(const GuidanceLayout& L, const Vec3& r, const Vec3& v, double roll, double sign);

// Angles minus keep-outs (rad); negative means violated.  Without a star tracker its two
// margins stay at π: never violated.
struct Margins {
    double star_sun{kPi}, star_earth{kPi}, payload_sun{kPi};
    double min() const;
};
Margins keep_out_margins(const GuidanceLayout& L, const Quat& q, const Vec3& r, const Vec3& sun);

// Body rate (q0's axes) that turns q0 into q1 in dt: 2·vec(q0⁻¹ ⊗ q1)/dt.
// Fastest end-of-step rate from which braking still stops within theta (rad), in steps of dt.
double brake_speed(double theta, double w_along, double accel, double dt);

Vec3 rate_between(const Quat& q0, const Quat& q1, double dt);

struct Reference {
    Quat q{identity_quat()};
    Vec3 omega{Vec3::Zero()};       // reference axes
    Vec3 omega_dot{Vec3::Zero()};   // reference axes
};

class Slew {
public:
    void init(double rate_max, double accel_max);
    void reset(const Quat& q, const Vec3& omega);
    // This step's reference; then advances the stored reference by one step.
    Reference step(const Quat& q_target, const Vec3& w_target, double dt);

private:
    double rate_max_{0.0}, accel_max_{0.0};
    Quat q_ref_{identity_quat()};
    Vec3 w_ref_{Vec3::Zero()};
};

}  // namespace ngc
