#include "ngc/ephemeris.hpp"

#include <cmath>

namespace ngc {

double positive_mod(double x, double m) {
    const double r = std::fmod(x, m);
    return r < 0.0 ? r + m : r;
}

double gmst_rad(double jd_ut1) {
    // T: Julian centuries since J2000.  GMST in seconds of time is a polynomial in T.
    const double T = (jd_ut1 - kJ2000Jd) / 36525.0;
    const double seconds = 67310.54841 + (876600.0 * 3600.0 + 8640184.812866) * T +
                           0.093104 * T * T - 6.2e-6 * T * T * T;
    // 86400 s of sidereal time is one turn; 240 s of time is one degree.
    return positive_mod(seconds, 86400.0) / 240.0 * kDeg;
}

Vec3 sun_vector_eci(double t_s, double epoch_jd) {
    const double d = (epoch_jd - kJ2000Jd) + t_s / 86400.0;        // days since J2000
    const double L = positive_mod(280.460 + 0.9856474 * d, 360.0);  // mean longitude (deg)
    const double g = positive_mod(357.528 + 0.9856003 * d, 360.0) * kDeg;  // mean anomaly
    // Ecliptic longitude: mean longitude plus the equation of center (the orbit's
    // eccentricity makes the Sun run ahead of or behind its mean position).
    const double lam = (L + 1.915 * std::sin(g) + 0.020 * std::sin(2.0 * g)) * kDeg;
    const double eps = 23.4393 * kDeg;   // obliquity: the tilt of Earth's equator to the ecliptic
    // The Sun lies in the ecliptic plane; tilting that plane by eps gives ECI.
    const Vec3 s(std::cos(lam), std::sin(lam) * std::cos(eps), std::sin(lam) * std::sin(eps));
    return s / s.norm();
}

}  // namespace ngc
