// Onboard ephemeris: where the Sun is, and how far Earth has turned.
// Mirrors spacecraft_ngc/utils/frames.py.
#pragma once

#include "ngc/math.hpp"

namespace ngc {

// constexpr: a compile-time constant with a type, unlike a #define, which is only text.
constexpr double kJ2000Jd = 2451545.0;          // Julian date of J2000.0 (2000-01-01 12:00 TT)
constexpr double kPi = 3.14159265358979323846;  // std::numbers::pi in <numbers> is the C++20 spelling
constexpr double kDeg = kPi / 180.0;

// Greenwich mean sidereal time (rad): the angle from ECI +X to the Greenwich meridian.
// IAU-82 (Vallado eq. 3-45).  It converts Earth-fixed positions to ECI and back.
double gmst_rad(double jd_ut1);

// Unit vector from Earth to the Sun, ECI, t_s seconds after epoch_jd.  Low-precision
// solar ephemeris (Astronomical Almanac): about 0.01° error, far below sun-sensor error.
Vec3 sun_vector_eci(double t_s, double epoch_jd);

// x mod m with a result in [0, m).  std::fmod keeps the sign of x, so fmod(-1, 360) is
// -1; Python's % gives 359.  This helper matches Python.
double positive_mod(double x, double m);

}  // namespace ngc
