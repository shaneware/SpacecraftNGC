#include "ngc/pointing.hpp"

#include "ngc/control_laws.hpp"
#include "ngc/guidance.hpp"

namespace ngc {

namespace {

// A 3×3 matrix from 9 numbers stored row by row on the wire.
Mat3 matrix_rows(const std::array<double, 9>& a) {
    Mat3 M;
    for (Eigen::Index i = 0; i < 3; ++i)
        for (Eigen::Index j = 0; j < 3; ++j) M(i, j) = a[static_cast<std::size_t>(3 * i + j)];
    return M;
}

}  // namespace

PointingGains gains_from_params(const FswParams& p) {
    PointingGains g;
    g.Kp = matrix_rows(p.wp_Kp);
    g.Ki = matrix_rows(p.wp_Ki);
    g.Kd = matrix_rows(p.wp_Kd);
    g.p_limit = p.wp_p_limit;
    g.i_zone = p.wp_i_zone;
    g.i_max = p.wp_i_max;
    g.tau_sat = p.wp_tau_sat;
    g.k_dump = p.wp_dump;
    g.m_max = p.wp_m_max;
    g.ff_gravity = p.wp_ff_gravity;
    g.ff_dipole = p.wp_ff_dipole;
    g.dipole_est = vec3(p.wp_dipole_est);
    return g;
}

Vec3 gravity_gradient_torque(const Mat3& I, const Vec3& r_body) {
    const double r = r_body.norm();
    if (r < 1.0) return Vec3::Zero();   // no position: no prediction
    const Vec3 u = r_body / r;
    // r*r*r in both languages, not std::pow(r, 3) here and r**3 in Python: pow() may round
    // differently from two multiplications, and the back-to-back test compares the two
    // languages step by step.
    return 3.0 * kMuEarth / (r * r * r) * u.cross(I * u);
}

void PointingController::configure(const PointingGains& g, const Mat3& inertia) {
    g_ = g;
    I_ = inertia;
    z_ = Vec3::Zero();
}

PointingOutput PointingController::step(const ControlInputs& in) {
    PointingOutput out;
    // Error quaternion q_e = q_ref⁻¹ ⊗ q on the short arc.  q and −q are the same attitude;
    // w < 0 is the long way round, so flip it.  For small angles vec(q_e) ≈ θ/2, so
    // e = 2·vec(q_e) is the rotation vector in radians: the unit the gains are designed in.
    Quat q_e = quat_mult(quat_conj(quat_normalize(in.q_target)), in.q);
    if (q_e(3) < 0.0) q_e = -q_e;
    const Vec3 e = 2.0 * q_e.head<3>();

    const Vec3& w = in.omega;   // const references: names for existing vectors, no copies
    const Vec3& h = in.h_wheels;
    const Vec3& B = in.B;
    Vec3 w_ref = Vec3::Zero(), w_dot_ref = Vec3::Zero();
    if (in.has_ref) {
        // q_e maps body to reference axes; its inverse rotation brings the reference's
        // rate and acceleration into body axes.
        w_ref = quat_rotate_inv(q_e, in.omega_ref);
        w_dot_ref = quat_rotate_inv(q_e, in.omega_dot_ref);
    }

    // Feedforward: subtract the disturbances the flight software can predict, so the
    // feedback only corrects what the prediction misses.
    Vec3 ff = Vec3::Zero();
    if (g_.ff_gravity && in.has_r) ff -= gravity_gradient_torque(I_, quat_rotate_inv(in.q, in.r));
    if (g_.ff_dipole) ff -= g_.dipole_est.cross(B);

    // The integral torque uses the sum from earlier steps (forward Euler).  The ground's
    // LQR design and the linear analysis model the same order.
    out.tau_int = -(g_.Ki * z_);
    // Each term is a named Vec3 before the sum.  Summing Eigen expressions directly is
    // also correct, but the evaluation order then depends on how Eigen builds the
    // expression tree; named terms add left to right, as the Python does.
    const Vec3 p_term = -clip_norm(g_.Kp * e, g_.p_limit);
    const Vec3 d_term = g_.Kd * (w - w_ref);
    const Vec3 Iw = I_ * w;
    const Vec3 gyro = w.cross(Iw + h);   // cancels the coupling of body and wheel momentum
    const Vec3 tau = p_term + out.tau_int - d_term + I_ * w_dot_ref + gyro + ff;
    out.tau_ff = ff;
    out.wheel_torque = tau;

    // Anti-windup.  Summing a large error (a capture, a fault) or summing while the wheels
    // cannot deliver the command stores torque the loop must later unwind: overshoot.
    if (e.norm() < g_.i_zone && tau.norm() <= g_.tau_sat) {
        z_ = z_ + e * in.dt;
        const double ki_z = (g_.Ki * z_).norm();
        if (ki_z > g_.i_max) z_ = z_ * (g_.i_max / ki_z);   // scale back: keep the direction
    }

    // Momentum dumping: m = k (h × B)/|B|² gives the external torque m × B = −k h⊥, which
    // bleeds the momentum the wheels have stored while absorbing disturbances.
    const double B2 = B.squaredNorm();
    const Vec3 dump = B2 > 1e-20 ? Vec3(g_.k_dump * h.cross(B) / B2) : Vec3::Zero();
    out.dipole = clip_norm(dump, g_.m_max);
    return out;
}

}  // namespace ngc
