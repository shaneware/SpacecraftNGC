#include "ngc/mekf.hpp"

namespace ngc {

namespace {

// Make P exactly symmetric: P ← ½(P + Pᵀ).  Rounding makes P drift from symmetry over
// many steps, and a non-symmetric covariance can lose positive definiteness.
//
// Aliasing trap: the line `P = 0.5 * (P + P.transpose());` reads P while it writes P.
// Eigen evaluates coefficient-wise expressions in place, element by element, so element
// (j, i) is read after (i, j) has already been overwritten.  The result is wrong, with
// no error in a release build.  Evaluating into a separate matrix first avoids it.
// (Matrix products are different: Eigen evaluates `P = A * P` into a temporary on its
// own, because a product almost always aliases.)
void symmetrize(Mat6& P) {
    const Mat6 sym = 0.5 * (P + P.transpose());
    P = sym;
}

}  // namespace

void Mekf::reset(const Quat& q, const Mat6& P, double sigma_v, double sigma_u) {
    q_ = quat_normalize(q);
    b_.setZero();
    P_ = P;
    sigma_v_ = sigma_v;
    sigma_u_ = sigma_u;
}

void Mekf::propagate(const Vec3& omega_meas, double dt) {
    const Vec3 w = omega_meas - b_;   // bias-corrected rate ω̂
    q_ = quat_normalize(quat_mult(q_, small_rotation(w * dt)));

    // Error dynamics:  δθ̇ = −[ω̂×] δθ − δb − n_v,   δḃ = n_u.
    // Discrete transition matrix over dt, to second order in W = [ω̂×] dt:
    //   Φ = [ I − W + ½W²    −I dt + ½W dt ]
    //       [ 0               I            ]
    const Mat3 W = skew(w) * dt;
    const Mat3 I3 = Mat3::Identity();
    Mat6 Phi = Mat6::Identity();
    // .block<rows, cols>(row, col) is a writable view of part of the matrix.
    Phi.block<3, 3>(0, 0) = I3 - W + 0.5 * W * W;
    Phi.block<3, 3>(0, 3) = -I3 * dt + 0.5 * W * dt;

    // Process noise over dt from integrating the two white noises (Crassidis & Junkins):
    //   Q11 = (σv² dt + σu² dt³/3) I,   Q12 = −σu² dt²/2 I,   Q22 = σu² dt I
    // The bias noise reaches the attitude through −δb, hence the dt³ and dt² terms.
    const double v2 = sigma_v_ * sigma_v_, u2 = sigma_u_ * sigma_u_;
    Mat6 Q;
    Q.block<3, 3>(0, 0) = (v2 * dt + u2 * dt * dt * dt / 3.0) * I3;
    Q.block<3, 3>(0, 3) = -u2 * dt * dt / 2.0 * I3;
    Q.block<3, 3>(3, 0) = -u2 * dt * dt / 2.0 * I3;
    Q.block<3, 3>(3, 3) = u2 * dt * I3;

    // Explicit type, not `auto`: with auto, P_new would hold an unevaluated expression
    // that refers to P_, not a matrix.  Reading it after P_ changes gives wrong numbers.
    const Mat6 P_new = Phi * P_ * Phi.transpose() + Q;
    P_ = P_new;
    symmetrize(P_);
}

double Mekf::update(const Vec3& r, const Mat36& H, const Mat3& R) {
    // Innovation covariance: what the residual r should scatter by, if the filter is right.
    const Mat3 S = H * P_ * H.transpose() + R;
    // Kalman gain K = P Hᵀ S⁻¹, computed as (S⁻¹ H P)ᵀ by solving with S instead of
    // inverting it: a solve is more accurate.  S and P are symmetric, so the two forms
    // are equal.  partialPivLu is an LU factorization, as numpy's solve uses.
    const Eigen::PartialPivLU<Mat3> lu(S);
    const Mat63 K = lu.solve(H * P_).transpose();
    const Vec6 dx = K * r;
    // Joseph form: P = (I − KH) P (I − KH)ᵀ + K R Kᵀ.  The shorter (I − KH) P gives the
    // same value in exact arithmetic, but rounding can make it lose symmetry or positive
    // definiteness.  The Joseph form is a sum of two positive semi-definite terms.
    const Mat6 IKH = Mat6::Identity() - K * H;
    const Mat6 P_new = IKH * P_ * IKH.transpose() + K * R * K.transpose();
    P_ = P_new;
    symmetrize(P_);
    // Multiplicative reset: fold δθ into q̂ as the small rotation [δθ/2, 1], then normalize.
    const Vec3 dtheta = dx.head<3>();
    q_ = quat_normalize(quat_mult(q_, Quat(dtheta.x() / 2.0, dtheta.y() / 2.0, dtheta.z() / 2.0, 1.0)));
    b_ += dx.tail<3>();
    return r.dot(lu.solve(r));
}

double Mekf::update_attitude(const Quat& q_meas, const Mat3& R) {
    // Residual: the rotation from q̂ to the measurement, as a rotation vector
    // δθ ≈ 2·vec(q̂⁻¹ ⊗ q_meas).  Measurement matrix H = [I 0].
    Quat dq = quat_mult(quat_conj(q_), q_meas);
    if (dq(3) < 0.0) dq = -dq;   // q and −q are the same rotation: take the short way
    Mat36 H = Mat36::Zero();
    H.block<3, 3>(0, 0).setIdentity();
    return update(2.0 * dq.head<3>(), H, R);
}

double Mekf::update_vector(const Vec3& b_meas, const Vec3& r_ref, const Mat3& R) {
    // Predicted body vector b̂ = A(q̂)ᵀ r.  A small rotation error δθ changes it by
    // [b̂×] δθ, so H = [[b̂×] 0].  Rotation about b̂ itself does not change b̂: that row
    // of information is missing, and a single vector fixes only two attitude axes.
    const Vec3 b_hat = quat_rotate_inv(q_, r_ref);
    Mat36 H = Mat36::Zero();
    H.block<3, 3>(0, 0) = skew(b_hat);
    return update(b_meas - b_hat, H, R);
}

}  // namespace ngc
