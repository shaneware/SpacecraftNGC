#include "ngc/geomagnetic.hpp"

#include <algorithm>
#include <cmath>

#include "ngc/ephemeris.hpp"

namespace ngc {

namespace {   // An unnamed namespace makes these names private to this file.

constexpr double kRefRadius = 6371.2e3;   // IGRF reference radius a (m)

// Legacy tilted dipole fixed in ECI (spacecraft_ngc/physics/magnetic_field.py):
//   B = (μ0/4π)(M/r³)(3(m̂·r̂)r̂ − m̂)
constexpr double kMu0Over4Pi = 1e-7;   // T·m/A
constexpr double kEarthDipole = 7.94e22;   // A·m²

Vec3 fixed_dipole_eci(const Vec3& r) {
    const double tilt = 11.5 * kDeg, lon = 291.6 * kDeg;
    const Vec3 m_hat(std::sin(tilt) * std::cos(lon), std::sin(tilt) * std::sin(lon), std::cos(tilt));
    const double r_mag = r.norm();
    const Vec3 r_hat = r / r_mag;
    const double m_dot_r = m_hat.dot(r_hat);
    return (kMu0Over4Pi * kEarthDipole / (r_mag * r_mag * r_mag)) * (3.0 * m_dot_r * r_hat - m_hat);
}

// ECI → ECEF: a rotation by GMST about the Z axis (Earth's spin axis).
Mat3 rot_z(double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    Mat3 R;
    R << c, s, 0.0,
         -s, c, 0.0,
         0.0, 0.0, 1.0;
    return R;
}

}  // namespace

bool OnboardField::init(const FswParams& p) {
    kind_ = p.field_model;
    epoch_jd_ = p.epoch_jd;
    if (kind_ == FieldModelKind::FIXED_DIPOLE) return true;
    if (p.igrf_nmax < 1 || p.igrf_nmax > IGRF_NMAX) return false;
    nmax_ = p.igrf_nmax;
    g_ = p.igrf_g;   // std::array assignment copies every element: arrays are values
    h_ = p.igrf_h;
    for (std::size_t n = 0; n < kSize; ++n) {
        // static_cast makes each integer → double conversion visible (-Wconversion).
        const double dn = static_cast<double>(n);
        k_[n] = std::sqrt(std::max(2.0 * dn - 1.0, 0.0) / std::max(2.0 * dn, 1.0));   // √((2n−1)/2n)
        for (std::size_t m = 0; m < n; ++m) {
            const double dm = static_cast<double>(m);
            a_inv_[at(n, m)] = 1.0 / std::sqrt(dn * dn - dm * dm);                             // 1/√(n²−m²)
            b_[at(n, m)] = std::sqrt(std::max((dn - 1.0) * (dn - 1.0) - dm * dm, 0.0));        // √((n−1)²−m²)
        }
    }
    return true;
}

// Schmidt semi-normalized P_nm(cos θ) and dP_nm/dθ.  The diagonal (m = n) comes from
// P_{n−1,n−1}; the rest of row n from rows n−1 and n−2.  A recursion, because evaluating
// each P_nm from its closed form would repeat most of the work.
void OnboardField::legendre(double theta, Table& P, Table& dP) const {
    const double c = std::cos(theta), s = std::sin(theta);
    P.fill(0.0);
    dP.fill(0.0);
    P[at(0, 0)] = 1.0;
    P[at(1, 0)] = c;
    dP[at(1, 0)] = -s;
    P[at(1, 1)] = s;
    dP[at(1, 1)] = c;
    for (std::size_t n = 2; n <= nmax_; ++n) {
        P[at(n, n)] = k_[n] * s * P[at(n - 1, n - 1)];
        dP[at(n, n)] = k_[n] * (c * P[at(n - 1, n - 1)] + s * dP[at(n - 1, n - 1)]);
        const double k = static_cast<double>(2 * n - 1);
        for (std::size_t m = 0; m < n; ++m) {
            // Trap: n − 2 is unsigned.  It is safe here only because n ≥ 2; for n = 1 it would
            // wrap to a huge number instead of −1.
            P[at(n, m)] = (k * c * P[at(n - 1, m)] - b_[at(n, m)] * P[at(n - 2, m)]) * a_inv_[at(n, m)];
            dP[at(n, m)] = (k * (c * dP[at(n - 1, m)] - s * P[at(n - 1, m)]) - b_[at(n, m)] * dP[at(n - 2, m)]) *
                           a_inv_[at(n, m)];
        }
    }
}

Vec3 OnboardField::ecef(const Vec3& r_ecef) const {
    const double r = r_ecef.norm();
    const double theta = std::acos(r_ecef.z() / r);   // colatitude
    const double phi = std::atan2(r_ecef.y(), r_ecef.x());   // east longitude
    // Local, not static: a static table would be shared by every OnboardField and by
    // every thread.  Two 196-double tables (3 KB) fit on the stack.
    Table P, dP;
    legendre(theta, P, dP);
    const double st = std::sin(theta), ct = std::cos(theta);
    // −∇V in spherical components: radial, colatitude, longitude.
    double Br = 0.0, Bt = 0.0, Bp = 0.0;
    for (std::size_t n = 0; n <= nmax_; ++n) {
        const double dn = static_cast<double>(n);
        // (a/r)^(n+2): each degree falls off one power of r faster.  std::pow, as in the
        // Python model; repeated multiplication would round differently in the last bit.
        const double F = std::pow(kRefRadius / r, dn + 2.0);
        for (std::size_t m = 0; m <= n; ++m) {
            const double dm = static_cast<double>(m);
            const double cos_m = std::cos(dm * phi), sin_m = std::sin(dm * phi);
            const double g = g_[at(n, m)], h = h_[at(n, m)];
            const double gc = g * cos_m + h * sin_m;
            const double gs = (h * cos_m - g * sin_m) * dm;
            Br += F * (dn + 1.0) * gc * P[at(n, m)];
            Bt -= F * gc * dP[at(n, m)];
            Bp -= F * gs * P[at(n, m)];
        }
    }
    Bp /= std::max(st, 1e-12);   // 1/sin θ is singular over the poles
    const double cp = std::cos(phi), sp = std::sin(phi);
    const Vec3 B = Br * Vec3(st * cp, st * sp, ct) + Bt * Vec3(ct * cp, ct * sp, -st) + Bp * Vec3(-sp, cp, 0.0);
    return B * 1e-9;   // nT → T
}

Vec3 OnboardField::eci(const Vec3& r_eci, double t) const {
    if (kind_ == FieldModelKind::FIXED_DIPOLE) return fixed_dipole_eci(r_eci);
    const Mat3 R = rot_z(gmst_rad(epoch_jd_ + t / 86400.0));
    // R is a rotation, so its inverse is its transpose.
    return R.transpose() * ecef(R * r_eci);
}

}  // namespace ngc
