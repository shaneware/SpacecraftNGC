#include "ngc/allocation.hpp"

#include <algorithm>
#include <cmath>

namespace ngc {

namespace {

constexpr double kSingular = 1e-9;   // |det(A Aᵀ)| at or below this: the wheels do not span 3 axes

// A Aᵀ = Σ a_i a_iᵀ over the healthy wheels.  A 3 × 3 sum of outer products: the size is
// fixed whatever the wheel count, so Eigen never allocates.
Mat3 gram(const Actuators& act, const WheelHealth& healthy) {
    Mat3 M = Mat3::Zero();
    for (std::size_t i = 0; i < act.n_wheels; ++i)
        if (healthy[i]) M += act.wheel_axis[i] * act.wheel_axis[i].transpose();
    return M;
}

Vec3 axis_at(const std::array<double, WHEEL_AXES>& flat, std::size_t i) {
    return Vec3(flat[3 * i], flat[3 * i + 1], flat[3 * i + 2]);
}

}  // namespace

void Actuators::init(const FswParams& p) {
    n_wheels = std::min<std::size_t>(p.n_wheels, MAX_WHEELS);
    n_rods = std::min<std::size_t>(p.n_rods, MAX_RODS);
    for (std::size_t i = 0; i < n_wheels; ++i) {
        wheel_axis[i] = axis_at(p.wheel_axes, i);
        wheel_tau_max[i] = p.wheel_tau_max[i];
        wheel_h_max[i] = p.wheel_h_max[i];
    }
    for (std::size_t i = 0; i < n_rods; ++i) {
        rod_axis[i] = Vec3(p.rod_axes[3 * i], p.rod_axes[3 * i + 1], p.rod_axes[3 * i + 2]);
        rod_m_max[i] = p.rod_m_max[i];
    }
}

bool wheels_span(const Actuators& act, const WheelHealth& healthy) {
    return std::abs(gram(act, healthy).determinant()) > kSingular;
}

void wheel_motor_torques(const Actuators& act, const WheelHealth& healthy, const Vec3& tau,
                         std::array<double, MAX_WHEELS>& u) {
    u.fill(0.0);
    const Mat3 M = gram(act, healthy);
    if (act.n_wheels == 0 || std::abs(M.determinant()) <= kSingular) return;
    // Solve M x = τ by LU with partial pivoting (numpy's solve uses the same method)
    // instead of forming M⁻¹: fewer operations and smaller rounding error.
    const Vec3 x = M.partialPivLu().solve(tau);
    for (std::size_t i = 0; i < act.n_wheels; ++i) {
        if (!healthy[i]) continue;
        u[i] = std::clamp(-act.wheel_axis[i].dot(x), -act.wheel_tau_max[i], act.wheel_tau_max[i]);
    }
}

void rod_dipoles(const Actuators& act, const Vec3& m, const RodHealth& healthy, std::array<double, MAX_RODS>& d) {
    d.fill(0.0);
    for (std::size_t i = 0; i < act.n_rods; ++i)
        if (healthy[i]) d[i] = std::clamp(act.rod_axis[i].dot(m), -act.rod_m_max[i], act.rod_m_max[i]);
}

void rod_dipoles(const Actuators& act, const Vec3& m, std::array<double, MAX_RODS>& d) {
    RodHealth all{};
    all.fill(true);
    rod_dipoles(act, m, all, d);
}

}  // namespace ngc
