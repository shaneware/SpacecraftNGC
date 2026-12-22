// Onboard geomagnetic model: the reference field the estimators compare the
// magnetometer against.  Mirrors spacecraft_ngc/physics/geomagnetic.py.
//
// The field is the gradient of a scalar potential expanded in spherical harmonics:
//
//   V(r, θ, φ) = a Σ_n Σ_m (a/r)^(n+1) [g_nm cos(mφ) + h_nm sin(mφ)] P_nm(cos θ)
//   B = −∇V
//
// with a = 6371.2 km, θ colatitude, φ east longitude, P_nm the Schmidt semi-normalized
// associated Legendre functions, and g, h the IGRF coefficients (nT).  The ground
// computes g and h for the epoch's date and uplinks them (FswParams), so the flight
// software needs no coefficient file and no date arithmetic.
#pragma once

#include <array>

#include "ngc/math.hpp"
#include "ngc/messages.hpp"

namespace ngc {

class OnboardField {
public:
    // Loads the model from the parameter table.  Returns false for an IGRF degree outside
    // 1..IGRF_NMAX.  A bool return value instead of an exception: the caller must handle
    // it.  [[nodiscard]] makes the compiler warn when a caller ignores the result.
    [[nodiscard]] bool init(const FswParams& p);

    // Field (T, ECI) at r_eci (m), t seconds after the epoch.
    Vec3 eci(const Vec3& r_eci, double t) const;

private:
    static constexpr std::size_t kSize = IGRF_NMAX + 1;  // rows and columns of every n, m table
    // A 2-D table stored flat, row by row: entry (n, m) is at n·kSize + m.  std::array
    // has a fixed size, so it never allocates; operator[] does no bounds check, at()
    // does (and throws, which this build forbids), so indices must be right by design.
    using Table = std::array<double, IGRF_COEFFS>;
    static constexpr std::size_t at(std::size_t n, std::size_t m) { return n * kSize + m; }

    Vec3 ecef(const Vec3& r_ecef) const;
    void legendre(double theta, Table& P, Table& dP) const;

    FieldModelKind kind_{FieldModelKind::IGRF};
    std::size_t nmax_{0};
    double epoch_jd_{0.0};
    Table g_{}, h_{};
    // Recursion constants, computed once in init(): sqrt() is not constexpr before C++26.
    Table a_inv_{}, b_{};
    std::array<double, kSize> k_{};
};

}  // namespace ngc
