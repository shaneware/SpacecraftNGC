// Multiplicative extended Kalman filter (MEKF): attitude and gyro bias.
// Mirrors spacecraft_ngc/mekf.py; see that file for the full derivation.
//
// State: attitude q (body → ECI) and gyro bias b.  A quaternion has 4 numbers but 3
// degrees of freedom, so the filter estimates a small rotation error δθ on top of its
// best guess q̂ instead of q itself:
//
//   q_true = q̂ ⊗ δq(δθ),   b_true = b̂ + δb,   error state x = [δθ, δb]   (6 numbers)
//
// After each update δθ is folded into q̂ and reset to zero, so it stays small and the
// linearization stays accurate.
#pragma once

#include "ngc/math.hpp"

namespace ngc {

class Mekf {
public:
    // sigma_v: gyro rate-noise density (rad/√s): attitude error grows as σ_v·√t.
    // sigma_u: bias random-walk density (rad/s/√s): the bias drifts by σ_u·√t.
    void reset(const Quat& q, const Mat6& P, double sigma_v, double sigma_u);

    // Advance q̂ and P by dt using the measured rate.
    void propagate(const Vec3& omega_meas, double dt);

    // Measurement updates.  Each returns its normalized innovation squared (NIS):
    // rᵀS⁻¹r, the innovation r measured in units of its own predicted covariance S.
    double update_attitude(const Quat& q_meas, const Mat3& R);
    // b_meas, r_ref: unit vectors, measured in body axes and known in ECI.
    double update_vector(const Vec3& b_meas, const Vec3& r_ref, const Mat3& R);

    // Accessors return const references: the caller reads the state without a copy and
    // cannot change it.  A const member function promises not to change the object.
    const Quat& q() const { return q_; }
    const Vec3& b() const { return b_; }
    const Mat6& P() const { return P_; }

private:
    double update(const Vec3& r, const Mat36& H, const Mat3& R);

    // Every member has a default value, so a Mekf is never half-initialized.
    Quat q_{identity_quat()};
    Vec3 b_{Vec3::Zero()};
    Mat6 P_{Mat6::Identity()};
    double sigma_v_{0.0};
    double sigma_u_{0.0};
};

}  // namespace ngc
